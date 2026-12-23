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
  const droopBands = typeof DROOP_BAND_DEG === "object" && DROOP_BAND_DEG ? DROOP_BAND_DEG : undefined;
  const checked = await buildBenchPlan(configuration, start_raw, targets_raw, bench.registration, bench.geometry,
    droopBands ? {...options, droop_bands: droopBands} : options);
  return {...checked, start_raw, reference_raw, targets_raw, commanded_joints:unreached, total_count:checked.steps.length,
    criteria:{max_step:3, tolerance:.5, hold_ms:500, band_percent:.5, ...(droopBands ? {droop_bands: droopBands} : {})}};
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
    arm.pushTelemetrySamples?.(SERIAL_JOINTS);
    if (!recovery && arm.hasArmedWatches?.()) {
      const breaches = arm.evaluateWatchProtection?.(arm.armedWatchJoints?.() ?? []) ?? [];
      if (breaches.length) {
        const err = new Error(breaches[0].reason);
        err.watchBreach = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint: breaches[0].joint, reason: breaches[0].reason};
        throw err;
      }
    }
    const readAt = monotonic();
    recoveryState.watch?.observe(arm.current);
    lastSample = arm.bench.readSample(arm.current, window);
    lastSample.read_at = readAt;
    arm.bench.checkPose(arm.current, recovery);
    return {...arm.current};
  };
  const movedJoints = new Set(validated.steps.map(s=>s.joint));
  const requireExpected = (actual, expected, step, recovery = false, frozenTargets = null, allowIdleArm = false) => {
    if (checkMidpointReference(actual, configuration.calibration).unreached.some(j=>!movedJoints.has(j)))
      throw new Error("An initially aligned joint left the midpoint band. Preview again.");
    for (const joint of SERIAL_JOINTS) {
      const scale = arm.scale(joint), errTicks = Math.abs(actual[joint] - expected[joint]);
      if (frozenTargets && Object.hasOwn(frozenTargets, joint)) {
        const slip = Math.abs(actual[joint] - frozenTargets[joint]) * scale;
        const w = arm.watches?.[joint];
        const bandTicks = w?.band_ticks ?? (typeof droopBandTicks === "function" ? droopBandTicks(joint) : 0);
        const bandDeg = w?.band_deg ?? (typeof droopBandDeg === "function" ? droopBandDeg(joint) : 0);
        if (slip > .5 + 1e-9 || errTicks > bandTicks || errTicks * scale > bandDeg + 1e-9) {
          const reason = slip > .5 + 1e-9
            ? `${JOINTS[joint] ?? joint} slipped more than 0.5° after open-pose settle freeze.`
            : `${JOINTS[joint] ?? joint} drifted beyond its ${bandDeg.toFixed(1)}° watch band.`;
          const err = new Error(reason);
          err.watchBreach = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint, reason, postFreezeSlip: true};
          throw err;
        }
        continue;
      }
      const w = !recovery && validated.droop_bands && arm.watches?.[joint]?.state === "armed" &&
        arm.watches[joint].target_raw === expected[joint] &&
        (arm.watches[joint].expected_raw === undefined || arm.watches[joint].expected_raw === expected[joint])
        ? arm.watches[joint] : null;
      if (w) {
        if (errTicks > w.band_ticks || errTicks * scale > w.band_deg + 1e-9) {
          const reason = `${JOINTS[joint] ?? joint} drifted beyond its ${w.band_deg.toFixed(1)}° watch band.`;
          const err = new Error(reason);
          err.watchBreach = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint, reason};
          throw err;
        }
        continue;
      }
      if (errTicks * scale > .5 + 1e-9) {
        const allowThisJoint = allowIdleArm && !recovery && !frozenTargets && (!step || joint !== step.joint) && validated.droop_bands;
        const bandDeg = allowThisJoint && typeof droopBandDeg === "function" ? droopBandDeg(joint) : 0;
        const bandTicks = bandDeg > 0 && typeof droopBandTicks === "function" ? droopBandTicks(joint) : 0;
        if (allowThisJoint &&
            arm.watches && typeof arm.armedWatchOptions === "function" &&
            bandDeg > 0 && bandTicks > 0 && errTicks <= bandTicks && errTicks * scale <= bandDeg + 1e-9) {
          const prevWatch = arm.watches[joint];
          arm.watches[joint] = {
            state: "armed",
            target_raw: expected[joint],
            expected_raw: expected[joint],
            band_deg: bandDeg,
            band_ticks: bandTicks,
            s_eff: Math.sign(actual[joint] - expected[joint]) || 1,
            alerted: false,
          };
          let certified = false;
          try {
            const candOpts = arm.armedWatchOptions(actual, {droopActive: true, expected, exactExpected: true});
            if (step) {
              if (typeof arm.bench?.checkEdge !== "function") throw new Error("Missing bench.checkEdge.");
              arm.bench.checkEdge(actual, {[step.joint]: step.raw_target}, step, candOpts);
            } else {
              if (typeof arm.bench?.pose !== "function") throw new Error("Missing bench.pose.");
              const poseBound = arm.bench.pose(actual, {start_box_rad: candOpts.start_box_rad});
              if (!poseBound?.valid) throw new Error("Tabletop clearance lost for droop band.");
              const cal = configuration.calibration?.[joint];
              const baseDrift = Math.floor((.5 + 1e-9) / scale);
              if (!cal || expected[joint] - baseDrift - bandTicks < cal.range_min ||
                  expected[joint] + baseDrift + bandTicks > cal.range_max) {
                throw new Error("Idle droop band outside raw calibration.");
              }
            }
            certified = true;
          } catch {
            arm.watches[joint] = prevWatch;
          }
          if (certified) {
            arm.resetWatchTimers?.([joint]);
            const breaches = arm.evaluateWatchProtection?.([joint]) ?? [];
            if (breaches.length) {
              const err = new Error(breaches[0].reason);
              err.watchBreach = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint: breaches[0].joint, reason: breaches[0].reason};
              throw err;
            }
            continue;
          }
        }
        throw new Error("The arm left the reviewed intermediate open-pose position. Preview again.");
      }
    }
    if (step && Math.abs(actual[step.joint] - step.raw_target) * arm.scale(step.joint) > step.max_fresh_units + 1e-9) {
      throw new Error("A fresh position would exceed the reviewed step ceiling. Preview again.");
    }
  };
  let active;
  const stepDir = s => Math.sign(s.raw_target - s.expected_raw[s.joint]);
  const sameOrdinaryRun = (a, b) => Boolean(
    a && b && a.kind === "ordinary" && b.kind === "ordinary" &&
    a.joint === b.joint && stepDir(a) !== 0 && stepDir(a) === stepDir(b)
  );
  try {
    for (let idx = 0; idx < validated.steps.length; idx++) {
      const step = validated.steps[idx];
      const isContinuation = sameOrdinaryRun(validated.steps[idx - 1], step);
      const hasContinuation = sameOrdinaryRun(step, validated.steps[idx + 1]);
      requireRunning();
      const recovery = step.kind === "lift_away";
      const before = await read(recovery);
      requireRunning(); requireExpected(before, step.expected_raw, step, recovery, null, !recovery);
      if (!isContinuation) {
        await onWarning(copy(step));
        requireRunning();
        for (let elapsed = 0; elapsed < 1000; elapsed += 100) {
          await delay(100);
          requireRunning();
          const actual = await read(recovery);
          requireRunning(); requireExpected(actual, step.expected_raw, step, recovery, null, !recovery);
        }
      }
      active = {...copy(step), outcome: "pending", started_at: now()};
      report.steps.push(active);
      const [movement] = await arm.moveTogether({[step.joint]: step.raw_target}, step.expected_raw,
        {tolerance: .5, hold_ms: hasContinuation ? 0 : 500, ...(hasContinuation ? {continuous: true} : {}),
          stationary_raw: {...step.expected_raw}, stationary_reference: "reviewed_intermediate_pose", bench_step:step, bench_config:benchConfig, recovery_state:recoveryState,
          ...(!recovery && validated.droop_bands ? {droop_bands: validated.droop_bands} : {})});
      active.no_write = movement.no_write;
      active.command_start_raw = movement.command_start_raw;
      active.actual_command_units = movement.no_write ? 0 :
        Math.abs(step.raw_target - movement.command_start_raw[step.joint]) * arm.scale(step.joint);
      requireRunning();
      const measured = await read(recovery);
      requireRunning();
      const reached = {...step.expected_raw, [step.joint]: step.raw_target};
      requireExpected(measured, reached, undefined, recovery, null, !recovery);
      Object.assign(active, {measured_raw: measured, snapshot: copy(arm.snapshot()), outcome: "completed", ended_at: now()});
      await onProgress(copy(active), report.steps.length);
      active = undefined;
    }
    let frozenTargets = null, frozenJoints = [];
    if (arm.hasArmedWatches?.()) {
      const preFreeze = await read(false);
      requireRunning();
      requireExpected(preFreeze, plan.targets_raw, undefined, false, null, true);
      if (!checkMidpointReference(preFreeze, configuration.calibration).matched) {
        throw new Error("The arm did not reach the captured midpoint band.");
      }
      const armedJoints = arm.armedWatchJoints();
      const holdErr = await arm.freezeHealthyWatches(armedJoints, preFreeze);
      if (holdErr) {
        arm.invalidateHold?.();
        arm.resetWatchTimers?.(armedJoints);
        for (const j of armedJoints) arm.watches[j] = {state: "faulted", alerted: true};
        const msg = `Could not freeze droop-band hold at open pose: ${holdErr.message} Keep the arm supported and use the power cutoff if motion continues.`;
        arm.watchAlert = {code: "SETTLE_WATCH_CHECK_FAILED", joint: armedJoints[0], message: msg, at: now()};
        const err = new Error(msg);
        err.watchHandled = true;
        throw err;
      }
      frozenJoints = armedJoints;
      frozenTargets = Object.fromEntries(armedJoints.map(j => [j, preFreeze[j]]));
    }
    const verificationStartedAt = monotonic();
    const finalWindow = arm.bench.startFeedbackWindow(verificationStartedAt, lastSample);
    const verificationDeadline = verificationStartedAt + 10000;
    let heldSince;
    while (true) {
      requireRunning();
      const final = await read(false, finalWindow);
      requireRunning(); requireExpected(final, plan.targets_raw, undefined, false, frozenTargets);
      report.comparison = checkMidpointReference(final, configuration.calibration);
      if (!report.comparison.matched) throw new Error("The arm did not reach the captured midpoint band.");
      heldSince ??= monotonic();
      if (finalWindow.observed_through - heldSince >= 500) {
        if (frozenJoints.length) {
          for (const j of frozenJoints) arm.watches[j] = {state: "idle"};
          arm.resetWatchTimers?.(frozenJoints);
        }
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
    if (!error?.watchHandled && arm.hasArmedWatches?.()) {
      if (stopped() && !error?.watchBreach && typeof arm.releaseOrAlert === "function") {
        const res = await arm.releaseOrAlert("stop");
        if (res?.alert?.message) report.error = `${report.error} ${res.alert.message}`;
      } else {
        const armedJoints = arm.armedWatchJoints();
        let cleaned = false;
        try {
          let scanErr = null;
          try {
            arm.current = await arm.bus.positions({allowFaults: true});
            arm.pushTelemetrySamples?.(SERIAL_JOINTS);
          } catch (e) {
            scanErr = e instanceof Error ? e : new Error(String(e));
          }
          const sinkRaw = {...arm.current, ...(scanErr?.incomplete_scan?.actual_raw ?? {})};
          const holdErr = await arm.freezeHealthyWatches(armedJoints, sinkRaw);
          let globalFault = null;
          if (!scanErr) {
            for (const j of SERIAL_JOINTS) {
              const st = arm.bus.feedback?.[j]?.status ?? 0;
              if (st !== 0) {
                globalFault = `${JOINTS[j] ?? j} reported status 0x${st.toString(16)}.`;
                break;
              }
            }
            if (!globalFault) {
              try {
                arm.validatePositions(sinkRaw);
                const poseBound = arm.bench?.pose?.(sinkRaw);
                if (poseBound && !poseBound.valid) {
                  globalFault = `Tabletop clearance lost: ${poseBound.reasons?.join(", ") || "invalid pose"}.`;
                }
              } catch (e) {
                globalFault = String(e.message ?? e);
              }
            }
          }
          arm.resetWatchTimers?.();
          const unverified = Boolean(scanErr || holdErr || globalFault || error?.watchBreach?.postFreezeSlip);
          if (unverified) arm.invalidateHold?.();
          for (const j of armedJoints) {
            arm.watches[j] = {state: unverified ? "faulted" : "idle", alerted: Boolean(error?.watchBreach || unverified)};
          }
          const cutoff = " Keep the arm supported and use the power cutoff if motion continues.";
          if (error?.watchBreach || unverified) {
            const baseMsg = error?.watchBreach?.reason ??
              (scanErr ? `Watch freeze scan failed: ${scanErr.message}.` :
                globalFault ? `Watch freeze detected fault: ${globalFault}` :
                  holdErr ? `Watch freeze failed: ${holdErr.message}` : report.error);
            arm.watchAlert = {
              code: error?.watchBreach?.code ?? "SETTLE_WATCH_CHECK_FAILED",
              joint: error?.watchBreach?.joint ?? armedJoints[0],
              message: baseMsg + (unverified ? cutoff : ""),
              at: now(),
            };
          }
          if (unverified) report.error = `${report.error}${cutoff}`;
          cleaned = true;
        } finally {
          if (!cleaned) {
            arm.invalidateHold?.();
            arm.resetWatchTimers?.();
            for (const j of armedJoints) arm.watches[j] = {state: "faulted", alerted: true};
            arm.watchAlert ??= {
              code: "SETTLE_WATCH_CHECK_FAILED",
              joint: armedJoints[0],
              message: "Watch cleanup failed unexpectedly. Keep the arm supported and use the power cutoff if motion continues.",
              at: now(),
            };
          }
        }
      }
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
