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

function buildOpenPosePlan(input, start_raw) {
  const configuration = validateArmConfig(input);
  if (!configuration.directions) throw new Error("Complete all six motor directions before reaching the open pose.");
  const reference_raw = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, 2047]));
  const initial = checkMidpointReference(start_raw, configuration.calibration);
  const expected = {...start_raw}, steps = [];
  const criteria = {max_step: 3, tolerance: .5, hold_ms: 500, band_percent: .5};
  for (const joint of [...SERIAL_JOINTS].reverse()) {
    const cal = configuration.calibration[joint];
    if (start_raw[joint] < cal.range_min || start_raw[joint] > cal.range_max) throw new Error(`${joint}: current position is outside calibration.`);
    if (!initial.unreached.includes(joint)) continue;
    const scale = joint === "gripper" ? 100 / (cal.range_max - cal.range_min) : 360 / 4095;
    const origin = joint === "gripper" ? cal.range_min : (cal.range_min + cal.range_max) / 2;
    // Reserve the 0.5-unit reviewed-start tolerance inside the 3-unit ceiling.
    const increment = Math.floor((criteria.max_step - criteria.tolerance) / scale);
    if (increment < 1 && expected[joint] !== 2047) throw new Error(`${joint}: calibration resolution cannot represent a bounded open-pose step.`);
    while (expected[joint] !== 2047) {
      const raw_target = expected[joint] + Math.sign(2047 - expected[joint]) * Math.min(increment, Math.abs(2047 - expected[joint]));
      steps.push({joint, raw_target, target: (raw_target - origin) * scale, expected_raw: {...expected}});
      if (steps.length > 2048) throw new Error("The open-pose route exceeds 2048 steps.");
      expected[joint] = raw_target;
    }
  }
  return {schema_version: 1, start_raw: {...start_raw}, reference_raw, targets_raw: expected, commanded_joints: [...initial.unreached], steps, total_count: steps.length, criteria};
}

async function runOpenPosePlan({arm, configuration, plan, stopped = () => false,
  onWarning = () => {}, onProgress = () => {}, delay = ms => new Promise(resolve => setTimeout(resolve, ms)), now = () => Date.now()}) {
  const copy = value => JSON.parse(JSON.stringify(value));
  const regenerated = buildOpenPosePlan(configuration, plan.start_raw);
  if (JSON.stringify(regenerated) !== JSON.stringify(plan)) throw new Error("Preview the unchanged open-pose route again.");
  const report = {schema_version: 1, operation: "reach_open_pose", outcome: "failed", steps: [], final_pose: null, started_at: now()};
  const isStopped = () => stopped() || arm.stopped;
  const requireRunning = () => { if (isStopped()) throw new Error("Open-pose movement stopped."); };
  const read = async () => {
    arm.current = await arm.bus.positions();
    arm.validatePositions(arm.current);
    return {...arm.current};
  };
  const requireExpected = (actual, expected, step) => {
    const outside = checkMidpointReference(actual, configuration.calibration).unreached;
    if (outside.some(joint => !plan.commanded_joints.includes(joint))) throw new Error("An initially aligned joint left the midpoint band. Preview again.");
    if (SERIAL_JOINTS.some(joint => Math.abs(actual[joint] - expected[joint]) * arm.scale(joint) > .5 + 1e-9)) {
      throw new Error("The arm left the reviewed intermediate open-pose position. Preview again.");
    }
    if (step && Math.abs(actual[step.joint] - step.raw_target) * arm.scale(step.joint) > 3 + 1e-9) {
      throw new Error("A fresh position would exceed the reviewed 3-unit step ceiling. Preview again.");
    }
  };
  let active;
  try {
    for (const step of plan.steps) {
      requireRunning();
      const before = await read();
      requireRunning(); requireExpected(before, step.expected_raw, step);
      await onWarning(copy(step));
      requireRunning();
      await delay(1000);
      requireRunning();
      const actual = await read();
      requireRunning(); requireExpected(actual, step.expected_raw, step);
      active = {...copy(step), outcome: "pending", started_at: now()};
      report.steps.push(active);
      await arm.moveTogether({[step.joint]: step.raw_target}, step.expected_raw,
        {tolerance: .5, hold_ms: 500, stationary_raw: {...step.expected_raw}});
      requireRunning();
      const measured = await read();
      requireRunning();
      const reached = {...step.expected_raw, [step.joint]: step.raw_target};
      requireExpected(measured, reached);
      Object.assign(active, {measured_raw: measured, snapshot: copy(arm.snapshot()), outcome: "completed", ended_at: now()});
      await onProgress(copy(active), report.steps.length);
      active = undefined;
    }
    const verificationDeadline = now() + 10000;
    let heldSince;
    while (true) {
      requireRunning();
      const final = await read();
      requireRunning(); requireExpected(final, plan.targets_raw);
      report.comparison = checkMidpointReference(final, configuration.calibration);
      if (!report.comparison.matched) throw new Error("The arm did not reach the captured midpoint band.");
      heldSince ??= now();
      if (now() - heldSince >= 500) {
        report.final_pose = final;
        report.outcome = "completed";
        break;
      }
      if (now() >= verificationDeadline) throw new Error("Final open-pose holding verification timed out.");
      await delay(100);
    }
  } catch (error) {
    // The controller's safety latch does not imply that the user pressed Stop.
    report.outcome = stopped() ? "stopped" : "failed";
    report.error = String(error.message ?? error);
    if (active) Object.assign(active, {outcome: report.outcome, error: report.error,
      measured_raw: {...arm.current}, snapshot: copy(arm.snapshot()), ended_at: now()});
    for (let depth = 0, cause = error; cause && depth < 8; depth++, cause = cause.cause) {
      if (cause.code === "JOINT_OUT_OF_RANGE" && cause.range_fault) { report.range_fault = copy(cause.range_fault); break; }
    }
    arm.stopped = true;
  } finally {
    if (!report.final_pose) {
      try { report.final_pose = await read(); }
      catch (error) { report.final_read_error = String(error.message ?? error); }
    }
    report.final_snapshot = copy(arm.snapshot());
    report.unrun_count = plan.total_count - report.steps.length;
    report.ended_at = now();
  }
  return report;
}
