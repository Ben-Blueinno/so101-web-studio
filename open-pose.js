"use strict";

function validateOpenPoseDirections(profile, directions) {
  for (const joint of SERIAL_JOINTS) {
    const configured = profile?.[joint];
    const blank = configured === undefined || configured === null || configured === "";
    const resolved = configured === "-1" ? -1 : 1;
    if ((!blank && !["1", "-1"].includes(configured)) || ![1, -1].includes(directions?.[joint]) || directions[joint] !== resolved) {
      throw new Error("Motor directions are invalid or differ from the connected arm. Review Settings before reaching the open pose.");
    }
  }
}

async function buildOpenPosePlan(input, startRaw, bench, options) {
  const configuration = validateArmConfig(input);
  if (!configuration.directions) throw new Error("Complete all six motor directions before reaching the open pose.");
  const start_raw = {...startRaw};
  const {unreached} = checkMidpointReference(start_raw, configuration.calibration);
  const reference_raw = Object.fromEntries(SERIAL_JOINTS.map(j=>[j,2047]));
  const targets_raw = {...start_raw};
  for (const j of unreached) targets_raw[j] = reference_raw[j];
  const checked = await buildBenchPlan(configuration, start_raw, targets_raw, bench.registration, bench.geometry, options);
  return {...checked, start_raw, reference_raw, targets_raw, commanded_joints:unreached, total_count:checked.steps.length,
    criteria:{max_step:3, tolerance:.5, hold_ms:500, band_percent:.5}};
}

async function runOpenPosePlan({arm, configuration, plan, validated, benchConfig, stopped = () => false,
  onWarning = () => {}, onProgress = () => {}, delay = ms => new Promise(resolve => setTimeout(resolve, ms)), now = () => Date.now(), monotonic = () => performance.now()}) {
  const copy = value => JSON.parse(JSON.stringify(value));
  if (!Object.isFrozen(validated) || validated?.outcome !== "checked" || !Object.isFrozen(validated.steps))
    throw new Error("Preview the validated bench route again.");
  const report = {schema_version: 1, operation: "reach_open_pose", outcome: "failed", steps: [], final_pose: null, started_at: now()};
  const isStopped = () => stopped() || arm.stopped;
  const requireRunning = () => { if (isStopped()) throw new Error("Open-pose movement stopped."); };
  const recoveryState = {};
  arm.motionFailure = undefined;
  let lastSample;
  const read = async (recovery, window) => {
    arm.current = await arm.bus.positions();
    const readAt = monotonic();
    recoveryState.watch?.observe(arm.current);
    lastSample = arm.bench.readSample(arm.current, window);
    lastSample.read_at = readAt;
    arm.bench.checkPose(arm.current, recovery);
    return {...arm.current};
  };
  const movedJoints = new Set(validated.steps.map(s=>s.joint));
  const requireExpected = (actual, expected, step) => {
    if (checkMidpointReference(actual, configuration.calibration).unreached.some(j=>!movedJoints.has(j)))
      throw new Error("An initially aligned joint left the midpoint band. Preview again.");
    if (SERIAL_JOINTS.some(joint => Math.abs(actual[joint] - expected[joint]) * arm.scale(joint) > .5 + 1e-9)) {
      throw new Error("The arm left the reviewed intermediate open-pose position. Preview again.");
    }
    if (step && Math.abs(actual[step.joint] - step.raw_target) * arm.scale(step.joint) > step.max_fresh_units + 1e-9) {
      throw new Error("A fresh position would exceed the reviewed step ceiling. Preview again.");
    }
  };
  let active;
  try {
    for (const step of validated.steps) {
      requireRunning();
      const recovery = step.kind === "lift_away";
      const before = await read(recovery);
      requireRunning(); requireExpected(before, step.expected_raw, step);
      await onWarning(copy(step));
      requireRunning();
      for (let elapsed = 0; elapsed < 1000; elapsed += 100) {
        await delay(100);
        requireRunning();
        const actual = await read(recovery);
        requireRunning(); requireExpected(actual, step.expected_raw, step);
      }
      active = {...copy(step), outcome: "pending", started_at: now()};
      report.steps.push(active);
      const [movement] = await arm.moveTogether({[step.joint]: step.raw_target}, step.expected_raw,
        {tolerance: .5, hold_ms: 500, stationary_raw: {...step.expected_raw}, stationary_reference: "reviewed_intermediate_pose", bench_step:step, bench_config:benchConfig, recovery_state:recoveryState});
      active.no_write = movement.no_write;
      active.command_start_raw = movement.command_start_raw;
      active.actual_command_units = movement.no_write ? 0 :
        Math.abs(step.raw_target - movement.command_start_raw[step.joint]) * arm.scale(step.joint);
      requireRunning();
      const measured = await read(recovery);
      requireRunning();
      const reached = {...step.expected_raw, [step.joint]: step.raw_target};
      requireExpected(measured, reached);
      Object.assign(active, {measured_raw: measured, snapshot: copy(arm.snapshot()), outcome: "completed", ended_at: now()});
      await onProgress(copy(active), report.steps.length);
      active = undefined;
    }
    const verificationStartedAt = monotonic();
    const finalWindow = arm.bench.startFeedbackWindow(verificationStartedAt, lastSample);
    const verificationDeadline = verificationStartedAt + 10000;
    let heldSince;
    while (true) {
      requireRunning();
      const final = await read(false, finalWindow);
      requireRunning(); requireExpected(final, plan.targets_raw);
      report.comparison = checkMidpointReference(final, configuration.calibration);
      if (!report.comparison.matched) throw new Error("The arm did not reach the captured midpoint band.");
      heldSince ??= monotonic();
      if (finalWindow.observed_through - heldSince >= 500) {
        report.final_pose = final;
        report.final_read_at = lastSample.read_at;
        report.outcome = "completed";
        break;
      }
      if (monotonic() >= verificationDeadline) throw new Error("Final open-pose holding verification timed out.");
      await delay(100);
    }
  } catch (error) {
    // The controller's safety latch does not imply that the user pressed Stop.
    report.outcome = stopped() ? "stopped" : "failed";
    report.error = String(error.message ?? error);
    const watch = recoveryState.watch;
    arm.recordMotionFailure(error, watch ? {[watch.joint]:watch.target} : active ? {[active.joint]:active.raw_target} : plan.targets_raw);
    if (active) Object.assign(active, {outcome: report.outcome, error: report.error,
      measured_raw: {...arm.motionFailure.actual_raw}, measurement_source:arm.motionFailure.measurement_source,
      snapshot: copy(arm.snapshot()), ended_at: now()});
    for (let depth = 0, cause = error; cause && depth < 8; depth++, cause = cause.cause) {
      if (cause.code === "JOINT_OUT_OF_RANGE" && cause.range_fault) { report.range_fault = copy(cause.range_fault); break; }
    }
    arm.stopped = true;
    if (watch?.issued) {
      try { await arm.holdAfterFailure([watch.joint], error); }
      catch (holdError) { report.error = holdError.message; }
    }
  } finally {
    if (!report.final_pose) {
      try { arm.current = await arm.bus.positions(); arm.validatePositions(arm.current); report.final_pose = {...arm.current}; report.final_read_at = monotonic(); }
      catch (error) { report.final_read_error = String(error.message ?? error); }
    }
    report.final_snapshot = copy(arm.snapshot());
    report.unrun_count = plan.total_count - report.steps.length;
    report.ended_at = now();
  }
  return report;
}
