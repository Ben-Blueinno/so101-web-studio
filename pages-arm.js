"use strict";

const STUDIO_RELEASE = Object.freeze({
  channel: "dev",
  modes: Object.freeze(["single", "dual", "lekiwi"]),
});

const hostedArm = (() => {
  const address = "http://127.0.0.1:8765";
  const storageKey = "so101-web-studio:usb-setup:v1";
  const emptyProfile = () => Object.fromEntries([
    ["port", ""], ["id", ""], ["calibration_file", ""], ...SERIAL_JOINTS.map(joint => [joint, ""]),
  ]);
  const emptyLeKiwi = () => (typeof defaultLeKiwiBuild === "function" ? defaultLeKiwiBuild() : undefined);
  const emptySetup = () => ({
    profiles: {A: emptyProfile(), B: emptyProfile()}, files: {}, rests: {}, configurations: {}, verifications: {},
    ...(emptyLeKiwi() ? {lekiwi_build: emptyLeKiwi()} : {}),
  });
  function readSetup() {
    const previous = localStorage.getItem(storageKey);
    const setup = previous ? JSON.parse(previous) : emptySetup();
    setup.configurations ??= {};
    setup.verifications ??= {};
    setup.bench_maps ??= {};
    if (typeof normalizeLeKiwiBuild === "function") {
      setup.lekiwi_build = normalizeLeKiwiBuild(setup.lekiwi_build);
    }
    return setup;
  }
  let stored = emptySetup();
  try { stored = readSetup(); }
  catch { /* A new profile can still be used for this session. */ }

  const measuredConfigs = {};
  const benchDrafts = {}, benchRevisions = {}, benchReviewed = {};

  let code, follower, preview, replay, offer, scan, selectedUSB, calibrationSession, busy = false;
  let busyPromise = null, resolveBusy = null, busyAction = null, pendingStopRelease = false;
  const followers = new Map();
  let lekiwiBase = null;
  let verificationOffer, verificationRun, motionRequest, referenceRead, stopRevision = 0, baseStopRevision = 0;
  let openOffer, openRun;
  function lekiwiBuildCheck(build = stored.lekiwi_build) {
    if (typeof validateLeKiwiBuild !== "function") throw new Error("LeKiwi build validator is unavailable.");
    return validateLeKiwiBuild(build);
  }
  function stopBaseSafe(reason = "stop") {
    return lekiwiBase ? lekiwiBase.stop(reason).catch(() => lekiwiBase?.snapshot() ?? null) : Promise.resolve(null);
  }
  function ensureBaseStoppedForArmMove() {
    if (lekiwiBase?.driving) throw new Error("Stop the LeKiwi base before moving the arm.");
  }
  function acquireBusy(action) {
    pendingStopRelease = false;
    busy = true;
    busyAction = action;
    let res;
    busyPromise = new Promise(resolve => { res = resolve; });
    resolveBusy = res;
  }
  async function drainArmedStopReleases() {
    const alerts = [];
    for (const arm of followers.values()) {
      if (!arm.hasArmedWatches?.()) continue;
      try {
        const res = await arm.releaseOrAlert("stop");
        if (res?.alert) alerts.push({label: arm.label, ...res.alert});
      } catch (err) {
        alerts.push({label: arm.label, code: "SETTLE_WATCH_CHECK_FAILED",
          message: `Stop watch release failed: ${err.message}`, at: Date.now()});
      }
    }
    return alerts;
  }
  async function releaseBusy(directAlerts = null) {
    let alerts = directAlerts ?? [];
    const done = resolveBusy;
    try {
      if (directAlerts === null && pendingStopRelease) {
        pendingStopRelease = false;
        busyAction = "stop";
        if (scan) await scan.catch(() => {});
        alerts = await drainArmedStopReleases();
      }
    } finally {
      pendingStopRelease = false;
      busy = false;
      busyAction = null;
      busyPromise = null;
      resolveBusy = null;
      done?.(alerts);
    }
    return alerts;
  }
  const openReports = {}, openRevisions = {};
  const verifiedSession = {}, verificationRevisions = {};
  const detached = value => JSON.parse(JSON.stringify(value));
  function verificationIdentity(label) {
    return JSON.stringify([stored.verifications[label]?.name, stored.profiles[label]]);
  }
  function verificationConfig(label, measured = measuredConfigs[label]) {
    const arm = followers.get(label), rest = arm && stored.rests[restKey(arm)];
    if (!arm || !rest) throw new Error("Connect this arm and explicitly save its rest pose first.");
    if (!stored.verifications[label]?.name?.trim()) throw new Error("Name this physical arm before previewing.");
    if (arm.tuningUnsafe) throw new Error("Check unsafe motor tuning before testing.");
    return validateArmConfig({...measured, directions: {...arm.directions}, rest_raw: {...rest}});
  }
  function verificationStatus(label) {
    const entry = stored.verifications[label] ?? {}, display = detached(entry);
    let current = false;
    try {
      const config = verificationConfig(label);
      display.defaults = defaultVerificationSettings(config);
      if (entry.settings) {
        try { validateVerificationSettings(entry.settings, config); }
        catch {
          display.settings = defaultVerificationSettings(config);
          display.settings_need_save = true;
        }
      }
      current = !display.settings_need_save && Boolean(verifiedSession[label] && verifiedSession[label] === JSON.stringify([
        verificationFingerprint(config, verificationIdentity(label)), entry.settings, verificationRevisions[label] ?? 0]));
    } catch { /* Disconnected/unknown profiles never claim current verification. */ }
    const arm = followers.get(label);
    let atOpen = false;
    try { if (arm) atOpen = checkMidpointReference(arm.current, arm.calibration).matched; }
    catch { /* Unavailable feedback or calibration cannot establish the midpoint. */ }
    return {...display, current, running: verificationRun?.label === label,
      warning: verificationRun?.label === label ? verificationRun.warning : undefined,
      progress: verificationRun?.label === label ? verificationRun.progress : undefined,
      arm: followers.get(label)?.snapshot(), phase: followers.get(label)?.moving ? "moving" : "warning",
      prerequisites: {at_open_reference:atOpen, connected: followers.has(label), saved_rest: Boolean(followers.has(label) && stored.rests[restKey(followers.get(label))]), tuning_read: Boolean(measuredConfigs[label]), holding: Boolean(followers.get(label)?.holding), unsafe: Boolean(followers.get(label)?.tuningUnsafe)},
      persistence_error: entry.persistence_error};
  }
  function openPoseStatus(label) {
    const arm = followers.get(label), active = openRun?.label === label ? openRun : undefined;
    let model_pose;
    try { if (arm) model_pose = arm.model(arm.current); } catch { /* Cached invalid samples remain diagnostic only. */ }
    return {running: Boolean(active), phase: arm?.moving ? "moving" : active?.phase ?? "idle",
      bench: arm?.bench.status(arm.current), warning: active?.warning, progress: active?.progress, arm: arm?.snapshot(), model_pose, report: openReports[label]};
  }
  function reviewedPoseDrift(arm, reviewed, actual, phase, {allowDroop = false} = {}) {
    const joints = SERIAL_JOINTS.flatMap(joint => {
      const band = allowDroop && typeof droopBandDeg === "function" ? droopBandDeg(joint) : 0;
      const bandTicks = allowDroop && typeof droopBandTicks === "function" ? droopBandTicks(joint) : 0;
      const tolerance = Math.max(0.5, band);
      const errTicks = Math.abs(actual[joint] - reviewed[joint]);
      const difference = errTicks * arm.scale(joint);
      if (difference <= tolerance + 1e-9 && !(band > 0 && errTicks > bandTicks)) return [];
      return [{joint, reviewed_raw:reviewed[joint], actual_raw:actual[joint],
        reviewed:arm.units(joint,reviewed[joint]), measured:arm.units(joint,actual[joint]),
        error:difference, tolerance, unit:joint === "gripper" ? "%" : "°"}];
    });
    if (!joints.length) return;
    const label = {before_holding:"Before holding", preparing_hold:"While preparing hold", holding_countdown:"During holding countdown"}[phase];
    const details = joints.map(item => `${JOINTS[item.joint]} measured ${item.measured.toFixed(2)}${item.unit} (${item.actual_raw} ticks), reviewed ${item.reviewed.toFixed(2)}${item.unit} (${item.reviewed_raw} ticks), error ${item.error.toFixed(2)}${item.unit}, tolerance ${item.tolerance.toFixed(2)}${item.unit}${item.unit === "%" ? " (percentage points)" : ""}`).join(" · ");
    const error = new Error(`${label}: the arm moved after the open-pose review. ${details}. Keep the arm supported and preview again. If it keeps drifting, stop and inspect the arm before retrying.`);
    error.review_drift = {phase, joints};
    throw error;
  }
  async function openPoseAction(action, data) {
    const label = data.label, arm = followers.get(label);
    if (!["A", "B"].includes(label) || !arm) throw new Error("Connect this arm by USB before reaching the open pose.");
    if (arm.hasArmedWatches?.()) throw new Error("Active droop-band hold watches are armed. Press Stop to settle and clear watches before continuing.");
    if (replay || calibrationSession || verificationRun || arm.tuningUnsafe) throw new Error("Finish the active route or review unsafe motor/hold settings first.");
    if (arm.holdUnverified) throw new Error("Torque hold is not verified. Support the arm and release torque before preparing another movement.");
    const revision = openRevisions[label] ?? 0, setupRevision = verificationRevisions[label] ?? 0;
    const stopEpoch = stopRevision, profile = JSON.stringify(stored.profiles[label]);
    const unchanged = () => {
      if (stopEpoch !== stopRevision || openRun?.stopRequested) throw new Error("Open-pose operation stopped.");
      if (revision !== (openRevisions[label] ?? 0) || setupRevision !== (verificationRevisions[label] ?? 0) || profile !== JSON.stringify(stored.profiles[label])) throw new Error("Open-pose setup changed or was cancelled. Preview again.");
    };
    const requireDirections = () => validateOpenPoseDirections(stored.profiles[label], arm.directions);
    if (action === "open-pose-previewed") {
      if (!openOffer || openOffer.arm !== arm || openOffer.token !== data.token || openOffer.revision !== revision) throw new Error("The open-pose preview is missing or stale.");
      openOffer.previewed = true;
      return {previewed: true};
    }
    requireDirections();
    const reviewed = action === "open-pose-run" ? openOffer : undefined;
    if (action === "open-pose-run") {
      ensureBaseStoppedForArmMove();
      if (!reviewed || reviewed.arm !== arm || reviewed.token !== data.token || !reviewed.previewed || reviewed.revision !== revision) throw new Error("Complete a fresh open-pose preview first.");
      if (data.confirmed !== true) throw new Error("Confirm holding torque and the entire open-pose path before running.");
      openOffer = undefined;
      preview = offer = verificationOffer = undefined;
    } else if (action === "open-pose-prepare") openOffer = undefined;
    else throw new Error("Unknown open-pose action.");
    const actual = await readArmConfig(arm.bus);
    unchanged();
    arm.bench.checkCalibration(actual.calibration);
    const requireOutput = () => {
      if (SERIAL_JOINTS.some(joint => actual.motors[joint].active_cap === 0 || actual.motors[joint].power_on_cap === 0)) throw new Error("A motor output cap is zero. Open Motor tuning and arm profile before enabling holding torque.");
    };
    const configuration = validateArmConfig({...actual, directions: {...arm.directions}});
    const fingerprint = JSON.stringify([profile, configuration]);
    arm.current = await arm.bus.positions();
    unchanged(); arm.validatePositions(arm.current);
    arm.validatePositions(Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, 2047])), "reference");
    const bench = arm.bench, identity = bench.configIdentity(actual);
    const planningOptions = {signal:{get aborted() {
      return stopEpoch !== stopRevision || revision !== (openRevisions[label] ?? 0);
    }}};
    if (action === "open-pose-prepare") {
      const plan = await buildOpenPosePlan(configuration,arm.current,bench,planningOptions);
      unchanged();
      const start = plan.start_raw;
      const poses = [arm.model(start), ...plan.steps.map(s=>arm.model({...s.expected_raw,[s.joint]:s.raw_target}))];
      const state = bench.status(start), ordinary = plan.steps.filter(s=>s.kind==="ordinary");
      const summary = {contract:plan.contract, profile_fingerprint:plan.profile_fingerprint,
        full_envelope_certified:plan.full_envelope_certified, minimum_clearance_m:plan.minimum_clearance_m,
        minimum_clearance_basis:plan.minimum_clearance_basis, closest_link:plan.closest_link,
        nominal_initial_clearance_m:state.nominal_clearance_m,
        ordinary_minimum_m:ordinary.length ? Math.min(...ordinary.map(s=>s.bounds.minimum_m)) :
          (plan.full_envelope_certified ? plan.minimum_clearance_m : null),
        recovery_label:plan.contract === "nominal_supervised_then_full_envelope" ? "Recovery under supervision" : null};
      const response = {...summary, plan, model_poses:poses, bench:state, registration:bench.registration,
        requires_model_match:state.model_match !== "confirmed",
        token:null, review_token:null, already_reached:false};
      if (plan.outcome !== "checked") return detached(response);
      response.already_reached = !plan.steps.length;
      if (plan.steps.length) requireOutput();
      const token = crypto.randomUUID();
      if (plan.steps.length) response.token = token;
      else if (response.requires_model_match) response.review_token = token;
      if (response.token || response.review_token) openOffer = {token,label,arm,revision,fingerprint,identity,
        summary:benchFreeze(summary), plan:benchFreeze(plan),previewed:false};
      return detached(response);
    }
    if (reviewed.fingerprint !== fingerprint) throw new Error("Motor settings, directions or calibration changed. Preview the open pose again.");
    if (data.profile_fingerprint !== reviewed.plan.profile_fingerprint) throw new Error("Bench profile fingerprint changed or missing. Preview again.");
    if (bench.status(arm.current).model_match !== "confirmed" && data.model_match_confirmed !== true)
      throw new Error("Confirm that the measured model, jaw and mounting match the physical arm.");
    if (reviewed.plan.steps.length) requireOutput();
    const requireReviewedPose = (phase = "before_holding", {allowDroop = false} = {}) => {
      reviewedPoseDrift(arm, reviewed.plan.start_raw, arm.current, phase, {allowDroop});
      const outside = checkMidpointReference(arm.current, configuration.calibration).unreached;
      if (outside.some(joint => !reviewed.plan.commanded_joints.includes(joint))) throw new Error("An initially aligned joint left the midpoint band. Preview again.");
    };
    requireReviewedPose();
    const validation = await validateBenchPlan(configuration,reviewed.plan.start_raw,reviewed.plan.targets_raw,
      bench.registration,bench.geometry,reviewed.plan,{...planningOptions, ...(typeof DROOP_BAND_DEG === "object" && DROOP_BAND_DEG ? {droop_bands: DROOP_BAND_DEG} : {})});
    unchanged();
    if (!validation.valid) throw new Error("Invalid reviewed bench route: " + validation.reason);
    const validated = validation.validated_plan;
    await bench.checkConfig(identity, Boolean(validated.steps.length));
    arm.current = await arm.bus.positions();
    arm.pushTelemetrySamples?.(SERIAL_JOINTS);
    unchanged(); bench.readSample(arm.current); requireReviewedPose();
    if (validated.steps.length) {
      const first = validated.steps[0];
      bench.checkEdge(arm.current,{[first.joint]:first.raw_target},first,
        first.kind === "ordinary" && validated.droop_bands ? {droop_active: true} : undefined);
    } else bench.checkPose(arm.current);
    bench.confirmMatch();
    arm.resetMotionEvidence();
    if (!validated.steps.length) {
      openRun = undefined;
      return {...openPoseStatus(label),already_reached:true};
    }
    const run = openRun;
    const holdingEvidence = {stationary_preload:null};
    run.progress = {completed: 0, total: reviewed.plan.total_count};
    delete openReports[label];
    if (!run.stopRequested) arm.stopped = false;
    try {
      run.phase = "holding";
      const wasHolding = arm.holding;
      arm.torqueReleased = false;
      arm.torqueState = "unknown";
      arm.holding = false;
      arm.holdUnverified = true;
      let allTorqueOn = true;
      for (const joint of SERIAL_JOINTS) {
        const enabled = (await arm.bus.read(SERVO_ID[joint], SERIAL_REG.torque, 1))[0];
        unchanged();
        allTorqueOn &&= enabled === 1;
      }
      if (wasHolding && allTorqueOn) {
        // Torque-on alone does not establish that the old goals match the
        // reviewed pose. Never rewrite goals while reusing a live hold.
        arm.torqueState = "on";
        const goals = {};
        for (const joint of SERIAL_JOINTS) {
          let bytes;
          try { bytes = await arm.bus.read(SERVO_ID[joint], SERIAL_REG.goal, 2); }
          catch (cause) { throw new Error(`Cannot read ${JOINTS[joint]} holding goal. Support the arm, release torque, verify all six motors off, then preview again.`, {cause}); }
          unchanged();
          if (!bytes || bytes.length !== 2 || [...bytes].some(value => !Number.isInteger(value) || value < 0 || value > 255))
            throw new Error(`Cannot read ${JOINTS[joint]} holding goal. Support the arm, release torque, verify all six motors off, then preview again.`);
          goals[joint] = word(bytes);
        }
        arm.current = await arm.bus.positions();
        arm.pushTelemetrySamples?.(SERIAL_JOINTS);
        unchanged(); arm.validatePositions(arm.current); bench.readSample(arm.current);
        requireReviewedPose("preparing_hold");
        const mismatch = SERIAL_JOINTS.find(joint =>
          Math.abs(goals[joint] - arm.current[joint]) * arm.scale(joint) > .5 + 1e-9 ||
          Math.abs(goals[joint] - reviewed.plan.start_raw[joint]) * arm.scale(joint) > .5 + 1e-9);
        if (mismatch) {
          const unit = mismatch === "gripper" ? "%" : "°";
          const currentError = Math.abs(goals[mismatch] - arm.current[mismatch]) * arm.scale(mismatch);
          const reviewError = Math.abs(goals[mismatch] - reviewed.plan.start_raw[mismatch]) * arm.scale(mismatch);
          throw new Error(`${JOINTS[mismatch]} holding goal ${arm.units(mismatch, goals[mismatch]).toFixed(2)}${unit} (${goals[mismatch]} ticks) differs from current ${arm.units(mismatch, arm.current[mismatch]).toFixed(2)}${unit} (${arm.current[mismatch]} ticks) or reviewed ${arm.units(mismatch, reviewed.plan.start_raw[mismatch]).toFixed(2)}${unit} (${reviewed.plan.start_raw[mismatch]} ticks); errors ${currentError.toFixed(2)}${unit} current, ${reviewError.toFixed(2)}${unit} reviewed, allowed 0.50${unit}. Support the arm, release torque, verify all six motors off, then preview again.`);
        }
        // The existing hold may have changed during the position/goal scan.
        // Recheck all six enables before treating it as reusable.
        arm.torqueState = "unknown";
        for (const joint of SERIAL_JOINTS) {
          let bytes;
          try { bytes = await arm.bus.read(SERVO_ID[joint], SERIAL_REG.torque, 1); }
          catch (cause) { throw new Error(`Cannot verify ${JOINTS[joint]} torque. Support the arm, release torque, verify all six motors off, then preview again.`, {cause}); }
          unchanged();
          if (!bytes || bytes.length !== 1 || bytes[0] !== 1)
            throw new Error(`${JOINTS[joint]} torque hold is not verified. Support the arm, release torque, verify all six motors off, then preview again.`);
        }
        arm.torqueState = "on";
        arm.holding = true;
      }
      arm.holdUnverified = false;
      const first = validated.steps[0];
      const allowHoldingDroop = Boolean(first.kind === "ordinary" && validated.droop_bands);
      const syncHoldingWatches = raw => {
        if (!allowHoldingDroop) return;
        for (const j of SERIAL_JOINTS) {
          const band = typeof droopBandDeg === "function" ? droopBandDeg(j) : 0;
          if (!(band > 0)) continue;
          const target = reviewed.plan.start_raw[j];
          const errTicks = Math.abs(raw[j] - target);
          const errDeg = errTicks * arm.scale(j);
          const bandTicks = typeof droopBandTicks === "function" ? droopBandTicks(j) : 0;
          const prev = arm.watches?.[j];
          if (errDeg > 0.5 + 1e-9 && errDeg <= band + 1e-9 && errTicks <= bandTicks) {
            const same = prev?.state === "armed" && prev.target_raw === target && prev.expected_raw === target;
            arm.watches[j] = {state: "armed", target_raw: target, expected_raw: target,
              band_deg: band, band_ticks: bandTicks, s_eff: Math.sign(raw[j] - target), alerted: false};
            if (!same) arm.resetWatchTimers?.([j]);
          } else if (errDeg <= 0.5 + 1e-9 && prev?.state === "armed") {
            arm.watches[j] = {state: "idle"};
            if (!arm.hasArmedWatches?.()) arm.resetWatchTimers?.();
            else arm.resetWatchTimers?.([j]);
          }
        }
      };
      const guardHolding = raw => {
        if (!allowHoldingDroop) return bench.checkEdge(raw, {[first.joint]: first.raw_target}, first);
        const opts = arm.armedWatchOptions(raw, {droopActive: true, expected: first.expected_raw, exactExpected: true});
        return bench.checkEdge(raw, {[first.joint]: first.raw_target}, first, opts);
      };
      const verifyHoldingPostTorque = phase => {
        unchanged();
        bench.readSample(arm.current);
        requireReviewedPose(phase, {allowDroop: allowHoldingDroop});
        syncHoldingWatches(arm.current);
        if (arm.hasArmedWatches?.()) {
          const breaches = arm.evaluateWatchProtection?.(arm.armedWatchJoints()) ?? [];
          if (breaches.length) {
            const err = new Error(breaches[0].reason);
            err.watchBreach = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint: breaches[0].joint, reason: breaches[0].reason};
            throw err;
          }
        }
        guardHolding(arm.current);
      };
      await holdSupportedPose(arm, reviewed.plan.start_raw, identity, guardHolding, holdingEvidence);
      unchanged();
      arm.current = await arm.bus.positions();
      arm.pushTelemetrySamples?.(SERIAL_JOINTS);
      verifyHoldingPostTorque("preparing_hold");
      run.phase = "holding_countdown";
      const deadline = Date.now() + 5000;
      run.warning = {holding: true, delay_ms: 5000, deadline_ms: deadline};
      while (Date.now() < deadline) {
        unchanged();
        await serialDelay(Math.min(500, deadline - Date.now()));
        unchanged();
        arm.current = await arm.bus.positions();
        arm.pushTelemetrySamples?.(SERIAL_JOINTS);
        verifyHoldingPostTorque("holding_countdown");
      }
      run.warning = undefined;
      run.phase = "warning";
      const report = await runOpenPosePlan({arm, configuration, plan: reviewed.plan, validated, benchConfig:identity,
        stopped: () => run.stopRequested === true,
        delay: serialDelay,
        onWarning: step => { run.phase = "warning"; run.warning = {...step, delay_ms: 1000, deadline_ms: Date.now() + 1000}; },
        onProgress: (step, completed) => { run.phase = "verifying"; run.warning = undefined; run.progress = {completed, total: reviewed.plan.total_count, step}; }});
      openReports[label] = {...reviewed.summary,registration:bench.registration,...report};
    } catch (error) {
      arm.stopped = true;
      let errText = String(error.message ?? error);
      if (["holding", "holding_countdown"].includes(run.phase) && (!run.stopRequested || error.incomplete_scan)) {
        arm.recordMotionFailure(error, {}, {phase:run.phase, ...holdingEvidence});
        if (error.review_drift) arm.motionFailure.review_drift = error.review_drift;
      }
      if (arm.hasArmedWatches?.()) {
        if (run.stopRequested && !error?.watchBreach && typeof arm.releaseOrAlert === "function") {
          const res = await arm.releaseOrAlert("stop");
          if (res?.alert?.message) errText = `${errText} ${res.alert.message}`;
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
                  const poseBound = arm.bench.pose(sinkRaw);
                  if (!poseBound?.valid) {
                    globalFault = `Tabletop clearance lost: ${poseBound?.reasons?.join(", ") || "invalid pose"}.`;
                  }
                } catch (e) { globalFault = String(e.message ?? e); }
              }
            }
            const driftBreach = Boolean(error?.review_drift);
            const isBreach = Boolean(error?.watchBreach || driftBreach);
            const unverified = Boolean(scanErr || holdErr || globalFault);
            if (unverified || driftBreach) arm.invalidateHold?.();
            arm.resetWatchTimers?.();
            for (const j of armedJoints) {
              arm.watches[j] = {state: unverified ? "faulted" : "idle", alerted: Boolean(isBreach || unverified)};
            }
            const cutoff = " Keep the arm supported and use the power cutoff if motion continues.";
            if (isBreach || unverified) {
              const baseMsg = error?.watchBreach?.reason ??
                (scanErr ? `Watch freeze scan failed: ${scanErr.message}.` :
                  globalFault ? `Watch freeze detected fault: ${globalFault}` :
                    holdErr ? `Watch freeze failed: ${holdErr.message}` : errText);
              arm.watchAlert = {
                code: error?.watchBreach?.code ?? (driftBreach ? "SETTLE_WATCH_DROOP_EXCEEDED" : "SETTLE_WATCH_CHECK_FAILED"),
                joint: error?.watchBreach?.joint ?? error?.review_drift?.joints?.[0]?.joint ?? armedJoints[0],
                message: baseMsg + (unverified ? cutoff : ""),
                at: Date.now(),
              };
            }
            if (unverified) errText = `${errText}${cutoff}`;
            cleaned = true;
          } finally {
            if (!cleaned) {
              arm.invalidateHold?.();
              arm.resetWatchTimers?.();
              for (const j of armedJoints) arm.watches[j] = {state: "faulted", alerted: true};
            }
          }
        }
      }
      const report = {schema_version: 1, operation: "reach_open_pose", outcome: run.stopRequested ? "stopped" : "failed", steps: [], error: errText, final_pose: null, unrun_count: reviewed.plan.total_count};
      try {
        arm.current = await arm.bus.positions(); arm.validatePositions(arm.current);
        report.final_pose = {...arm.current};
        report.final_read_at = performance.now();
      } catch (finalError) { report.final_read_error = String(finalError.message ?? finalError); }
      report.final_snapshot = detached(arm.snapshot());
      for (let depth = 0, cause = error; cause && depth < 8; depth++, cause = cause.cause) if (cause.range_fault) { report.range_fault = detached(cause.range_fault); break; }
      openReports[label] = {...reviewed.summary,registration:bench.registration,...report};
    }
    openRun = undefined;
    return openPoseStatus(label);
  }
  // A quota-failed report remains exportable, but it never became the durable
  // baseline for comparing the next run against other tabs.
  const unsavedReportBases = new WeakMap();
  async function persistVerification(label, entry, changes, previousReport) {
    const durableBase = unsavedReportBases.has(previousReport) ? unsavedReportBases.get(previousReport) : previousReport;
    const pendingError = entry.persistence_error;
    let reportConflict = false;
    try {
      const committed = await save(setup => {
        const latest = setup.verifications[label] ?? {};
        if (changes.report && JSON.stringify(latest.report) !== JSON.stringify(durableBase)) {
          reportConflict = true;
          throw new Error("The stored verification report changed in another tab.");
        }
        const merged = {name:entry.name, settings:entry.settings, ...latest, ...changes};
        setup.verifications[label] = merged;
        return merged;
      });
      if (!changes.report && pendingError && JSON.stringify(entry.report) !== JSON.stringify(committed.report)) {
        stored.verifications[label] = {...committed, report:entry.report, persistence_error:pendingError};
      } else {
        stored.verifications[label] = committed;
      }
    } catch {
      if (changes.report) unsavedReportBases.set(changes.report, durableBase);
      if (reportConflict) delete verifiedSession[label];
      entry.persistence_error = reportConflict
        ? "Another tab changed the stored report. This result is available in this session. Export JSON before closing."
        : "Report retained in this session only: browser storage is full or unavailable. Export JSON before closing.";
    }
  }
  async function verificationAction(action, data) {
    const epoch = stopRevision;
    const label = data.label;
    if (!["A", "B"].includes(label)) throw new Error("Choose arm A or B.");
    const entry = stored.verifications[label] ??= {};
    if (action === "verification-save") {
      const name = String(data.name ?? entry.name ?? "").trim();
      if (!name || name.length > 80) throw new Error("Enter a physical arm name (1–80 characters).");
      // Explicit name is independent of the optional LeRobot software ID.
      entry.name = name;
      const config = verificationConfig(label);
      entry.settings = validateVerificationSettings(data.settings ?? entry.settings ?? defaultVerificationSettings(config), config);
      verificationOffer = undefined;
      delete verifiedSession[label];
      await persistVerification(label, entry, {
        ...(data.name !== undefined ? {name:entry.name} : {}),
        ...(data.settings !== undefined ? {settings:entry.settings} : {}),
      });
      return verificationStatus(label);
    }
    if (replay || calibrationSession) throw new Error("Finish the active route or calibration before testing.");
    const arm = followers.get(label);
    const actual = await readArmConfig(arm?.bus ?? (() => { throw new Error("Connect this arm by USB first."); })());
    arm.bench.checkCalibration(actual.calibration);
    measuredConfigs[label] = actual;
    const config = verificationConfig(label, actual);
    const fingerprint = verificationFingerprint(config, verificationIdentity(label));
    const criteria = validateVerificationSettings(entry.settings ?? defaultVerificationSettings(config), config);
    if (action === "verification-prepare") {
      if (arm.hasArmedWatches?.()) throw new Error("Active droop-band hold watches are armed. Press Stop to settle and clear watches before continuing.");
      verificationOffer = undefined;
      if (!arm.holding) throw new Error("Support the arm and confirm Hold current pose in Prepare before clearing supports from the test path.");
      arm.current = await arm.bus.positions();
      arm.validatePositions(arm.current);
      if (SERIAL_JOINTS.some(joint => Math.abs(arm.current[joint] - config.rest_raw[joint]) * arm.scale(joint) > criteria.tolerance)) {
        throw new Error("The arm is away from saved rest. In Prepare, select Review return to rest for a separate bounded recovery.");
      }
      const plan = buildVerificationPlan(config, criteria), token = crypto.randomUUID();
      const cursor = {...config.rest_raw};
      for (const [i,step] of plan.steps.entries()) {
        try { arm.bench.checkEdge(cursor,{[step.joint]:step.raw_target}); }
        catch (error) { throw new Error("Range step " + (i+1) + ": " + error.message, {cause:error}); }
        cursor[step.joint] = step.raw_target;
      }
      const benchUsable = verificationEndpointBounds(plan.steps, config.rest_raw);
      if (stopRevision !== epoch) throw new Error("Range preview stopped.");
      verificationOffer = {token, label, fingerprint, benchUsable, benchConfig:arm.bench.configIdentity(actual), criteria: JSON.stringify(criteria), revision: verificationRevisions[label] ?? 0, config, plan, previewed: false};
      preview = offer = undefined;
      return detached({token, plan, bench_usable_limits_raw:benchUsable, configuration: config, settings: criteria,
        model_poses: [arm.model(config.rest_raw), ...plan.steps.map(step => arm.model({...config.rest_raw, [step.joint]: step.raw_target}))]});
    }
    const reviewed = verificationOffer;
    if (!reviewed || reviewed.label !== label || reviewed.token !== data.token || reviewed.fingerprint !== fingerprint ||
        reviewed.criteria !== JSON.stringify(criteria) || reviewed.revision !== (verificationRevisions[label] ?? 0)) {
      verificationOffer = undefined;
      throw new Error("Preview is missing or settings changed. Preview this arm again.");
    }
    if (action === "verification-previewed") { reviewed.previewed = true; return {previewed: true}; }
    if (arm.hasArmedWatches?.()) throw new Error("Active droop-band hold watches are armed. Press Stop to settle and clear watches before continuing.");
    if (!reviewed.previewed) throw new Error("Complete this arm's preview before running.");
    if (data.confirmed !== true) throw new Error("Confirm the reviewed movement test first.");
    ensureBaseStoppedForArmMove();
    verificationOffer = undefined;
    const run = verificationRun;
    if (!run.stopRequested) arm.stopped = false;
    run.progress = {completed: 0, total: reviewed.plan.total_count};
    delete verifiedSession[label];
    try {
      arm.bench.requireMatch();
      const report = await runVerificationPlan({arm, benchConfig:reviewed.benchConfig, configuration: config, settings: criteria, plan: reviewed.plan,
        profileId: verificationIdentity(label), delay: serialDelay,
        stopped: () => run.stopRequested === true,
        onWarning: step => { run.warning = step; },
        onProgress: (step, index) => { run.warning = undefined; run.progress = {completed: index + 1, total: reviewed.plan.total_count, step}; }});
      report.bench_usable_limits_raw = detached(reviewed.benchUsable);
      report.physically_verified_limits_raw = verificationEndpointBounds(report.steps, config.rest_raw, true);
      report.physical_arm_name = entry.name;
      report.configuration_fingerprint = fingerprint;
      compactVerificationReport(report);
      entry.settings = criteria;
      const previousReport = entry.report;
      entry.report = report;
      if (report.outcome === "completed") verifiedSession[label] = JSON.stringify([fingerprint, criteria, verificationRevisions[label] ?? 0]);
      await persistVerification(label, entry, {report}, previousReport);
      return verificationStatus(label);
    } finally { verificationRun = undefined; }
  }

  function snapshots() {
    return Object.fromEntries([...followers].map(([label, arm]) => [label, arm.snapshot()]));
  }
  function stopFollowers() {
    for (const arm of followers.values()) arm.stopped = true;
  }
  function selectUSB(label) {
    if (busy || replay || calibrationSession) return false;
    const next = followers.get(label);
    if (next !== follower) {
      follower = next;
      preview = offer = undefined;
    }
    return true;
  }
  let calibrationStatus = {phase: "idle", message: "", sample: ""}, calibrationRead;

  async function save(update, requireLock = false, beforeCommit) {
    // Every setup writer edits the latest document under the same origin lock.
    const commit = async () => {
      const setup = readSetup();
      const result = await update(setup);
      if (beforeCommit) beforeCommit(setup);
      localStorage.setItem(storageKey, JSON.stringify(setup));
      return result;
    };
    if (navigator.locks) return navigator.locks.request(storageKey, commit);
    if (requireLock) throw new Error("Browser storage coordination is unavailable. Reopen Studio in desktop Chrome or Edge before saving.");
    return commit();
  }

  function settings() {
    return detached({profiles: stored.profiles, ports: [], files: Object.keys(stored.files).sort(),
            configurations: stored.configurations, measured_configs: measuredConfigs, bench_maps: stored.bench_maps ?? {},
            ...(stored.lekiwi_build ? {lekiwi_build: stored.lekiwi_build} : {})});
  }

  async function benchIdentity(label, arm, mountLabel) {
    return {calibration:detached(arm.calibration), directions:detached(arm.directions),
      direction_verified:Object.fromEntries(SERIAL_JOINTS.map(j => [j, false])),
      direction_configured:Object.fromEntries(SERIAL_JOINTS.map(j => [j, stored.profiles[label][j] ?? ""])),
      model_fingerprint:await arm.bench.geometry.fingerprint(), marker:detached(BENCH_MAP_MARKER),
      registration:detached(arm.bench.registration), mount_label:mountLabel};
  }
  function checkBenchJaw(contacts, calibration) {
    const jaws = contacts.filter(Boolean).map(contact => contact.raw_median.gripper);
    const scale = 100 / (calibration.gripper.range_max - calibration.gripper.range_min);
    if (jaws.length > 1 && (Math.max(...jaws) - Math.min(...jaws)) * scale > .5 + 1e-9)
      throw new Error("Keep the same jaw opening for every tabletop touch; recapture the points.");
  }
  async function checkedBenchRecord(raw) {
    const record = validateBenchMap(raw), geometry = getStudioBenchGeometry();
    if (await geometry.fingerprint() !== record.identity.model_fingerprint) throw new Error("The tabletop estimate uses a different model. Capture again.");
    const config = {calibration:record.identity.calibration,directions:record.identity.directions};
    checkBenchJaw([...record.contacts, record.check], config.calibration);
    for (const contact of [...record.contacts, ...(record.check ? [record.check] : [])]) {
      const point = benchMapPoint(geometry, contact.raw_median, config, record.identity.registration);
      if (point.some((v,i) => !Number.isFinite(v) || Math.abs(v - contact.point_m[i]) > 1e-9)) throw new Error("Tabletop point coordinates do not match the captured raw pose.");
    }
    return record;
  }
  async function benchStatus(label) {
    if (!["A", "B"].includes(label)) throw new Error("Choose an arm.");
    const arm = followers.get(label), raw = stored.bench_maps?.[label];
    let record = null, stale = Boolean(raw);
    if (raw) {
      try {
        record = await checkedBenchRecord(raw);
        if (arm && arm.bus.port?.connected !== false && followers.get(label) === arm && record.arm === label && record.profile_id === stored.profiles[label].id) {
          const identity = await benchIdentity(label, arm, record.identity.mount_label);
          stale = arm.bus.port?.connected === false || followers.get(label) !== arm || JSON.stringify(identity) !== JSON.stringify(record.identity);
        }
      } catch { record = null; }
    }
    return detached({draft:benchDrafts[label] ?? null, record, stale,
      review_required:Boolean(record && (!arm || arm.bus.port?.connected === false || followers.get(label) !== arm || benchReviewed[label] !== arm))});
  }
  function discardBench(label) {
    delete benchDrafts[label];
    benchRevisions[label] = (benchRevisions[label] ?? 0) + 1;
  }
  async function benchAction(action, data, intent) {
    const label = data.label, arm = followers.get(label);
    if (!["A", "B"].includes(label)) throw new Error("Choose an arm.");
    if (action === "bench-map-status") return benchStatus(label);
    if (action === "bench-map-cancel") { discardBench(label); return benchStatus(label); }
    if (action === "bench-map-retake") {
      if (![0,1,2,3].includes(data.index)) throw new Error("Choose a contact point.");
      const draft = benchDrafts[label];
      if (draft) {
        if (data.index === 3) draft.check = null; else draft.contacts[data.index] = null;
        draft.revision = benchRevisions[label] = (benchRevisions[label] ?? 0) + 1;
      }
      return benchStatus(label);
    }
    if (!arm) throw new Error("Connect this arm by USB first.");
    if (action === "bench-map-review") {
      if (arm.bus.port?.connected === false) throw new Error("The arm is disconnected. Reconnect before reviewing the estimate.");
      if (data.confirmed !== true) throw new Error("Confirm that the mount and work surface are unchanged.");
      const status = await benchStatus(label);
      if (arm.bus.port?.connected === false || followers.get(label) !== arm || intent.stop !== stopRevision) throw new Error("The arm disconnected or review was stopped.");
      if (!status.record || status.stale) throw new Error("The saved estimate is missing or stale. Capture again.");
      benchReviewed[label] = arm;
      return benchStatus(label);
    }
    if (action === "bench-map-capture") {
      if (data.contact_confirmed !== true) throw new Error("Confirm contact with the marked point first.");
      if (![0,1,2,3].includes(data.index)) throw new Error("Choose a contact point.");
      if (typeof data.mount_label !== "string" || !data.mount_label.trim()) throw new Error("Name the mount and work surface.");
      if (!stored.profiles[label].id?.trim()) throw new Error("Name this arm profile in Setup before mapping the tabletop.");
      if (SERIAL_JOINTS.some(j => arm.calibration[j].range_min > 2047 || arm.calibration[j].range_max < 2047)) throw new Error("Tabletop mapping requires a compatible calibration range containing encoder midpoint 2047 on every joint.");
      if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(other => other.moving)) throw new Error("Finish the active operation first.");
      const profile = JSON.stringify(stored.profiles[label]), calibration = JSON.stringify(arm.calibration), directions = JSON.stringify(arm.directions);
      const revision = benchRevisions[label] ?? 0;
      const unchanged = () => {
        if (intent.stop !== stopRevision || intent.arm !== arm || followers.get(label) !== arm || arm.bus.port?.connected === false || revision !== (benchRevisions[label] ?? 0)) throw new Error("Capture stopped, disconnected or cancelled.");
        if (profile !== JSON.stringify(stored.profiles[label]) || calibration !== JSON.stringify(arm.calibration) || directions !== JSON.stringify(arm.directions)) throw new Error("Arm setup changed. Capture again.");
      };
      unchanged();
      const identity = await benchIdentity(label, arm, data.mount_label.trim()); unchanged();
      const previous = benchDrafts[label];
      if (previous && JSON.stringify(previous.identity) !== JSON.stringify(identity)) throw new Error("Arm setup or mount changed. Cancel the draft and capture again.");
      const liveCalibration = await arm.bus.calibration(unchanged); unchanged();
      if (JSON.stringify(liveCalibration) !== calibration) throw new Error("Hardware calibration changed. Reconnect and capture again.");
      const torqueOff = async () => {
        for (const joint of SERIAL_JOINTS) {
          const value = await arm.bus.read(SERVO_ID[joint], SERIAL_REG.torque, 1); unchanged();
          if (!value || value.length !== 1 || value[0] !== 0) throw new Error("All six motor torques must be freshly verified off.");
        }
      };
      await torqueOff(); unchanged();
      const scans = [];
      for (let i = 0; i < 3; i++) {
        if (i) { await serialDelay(500); unchanged(); }
        const raw = {};
        for (const joint of SERIAL_JOINTS) {
          const packet = await arm.bus.read(SERVO_ID[joint], SERIAL_REG.position, 15); unchanged();
          if (!packet || packet.length !== 15 || packet[9] !== 0) throw new Error("A complete valid position scan is required.");
          raw[joint] = word(packet);
        }
        arm.validatePositions(raw);
        const at_ms = performance.now();
        if (!Number.isFinite(at_ms) || (scans.length && at_ms < scans.at(-1).at_ms)) throw new Error("Invalid scan timing.");
        scans.push({at_ms,raw:detached(raw)});
      }
      if (scans[2].at_ms - scans[0].at_ms < 1000) throw new Error("Position scans must span at least one second.");
      await torqueOff(); unchanged();
      for (const j of SERIAL_JOINTS) {
        const values = scans.map(scan => scan.raw[j]);
        if ((Math.max(...values) - Math.min(...values)) * arm.scale(j) > .5 + 1e-9) throw new Error("The supported pose moved during capture. Try again.");
      }
      const raw_median = Object.fromEntries(SERIAL_JOINTS.map(j => [j, scans.map(scan => scan.raw[j]).sort((a,b) => a-b)[1]]));
      const point_m = benchMapPoint(arm.bench.geometry, raw_median, {calibration:arm.calibration,directions:arm.directions}, arm.bench.registration);
      unchanged();
      const next = previous ? detached(previous) : {identity,contacts:[null,null,null],check:null,revision};
      const contact = {raw_median,scans,point_m};
      if (data.index === 3) next.check = contact; else next.contacts[data.index] = contact;
      checkBenchJaw([...next.contacts,next.check], arm.calibration);
      const status = await benchStatus(label); unchanged();
      next.revision = benchRevisions[label] = revision + 1;
      benchDrafts[label] = next;
      return {...status, draft:detached(next)};
    }
    if (action === "bench-map-save") {
      if (data.reviewed !== true) throw new Error("Review the estimate before saving.");
      const draft = benchDrafts[label];
      if (!draft || draft.contacts.some(c => !c)) throw new Error("Capture all three contacts first.");
      const profile = JSON.stringify(stored.profiles[label]), calibration = JSON.stringify(arm.calibration), directions = JSON.stringify(arm.directions);
      const old = JSON.stringify(stored.bench_maps?.[label] ?? null), revision = draft.revision;
      const identity = await benchIdentity(label,arm,draft.identity.mount_label);
      if (JSON.stringify(identity) !== JSON.stringify(draft.identity)) throw new Error("The arm setup changed. Capture again.");
      const plane = fitBenchMap(draft.contacts.map(c => c.point_m));
      const record = validateBenchMap({schema_version:1,status:"estimate_unverified",arm:label,profile_id:stored.profiles[label].id,
        captured_at:new Date().toISOString(),identity:draft.identity,contacts:draft.contacts,plane,
        ...(draft.check ? {check:{...draft.check,distance_m:checkBenchMapPoint(plane,draft.check.point_m)}} : {})});
      const checkSave = (next, saved = old) => {
        if (arm.bus.port?.connected === false) throw new Error("The arm disconnected. Reconnect and review the estimate before saving.");
        if (JSON.stringify(next.profiles[label]) !== profile || followers.get(label) !== arm || JSON.stringify(arm.calibration) !== calibration || JSON.stringify(arm.directions) !== directions || JSON.stringify(next.bench_maps?.[label] ?? null) !== saved || benchDrafts[label]?.revision !== revision || intent.stop !== stopRevision) throw new Error("The arm setup or saved estimate changed. Review again.");
      };
      const committed = await save(next => {
        checkSave(next); next.bench_maps ??= {}; next.bench_maps[label] = detached(record); return detached(next.bench_maps[label]);
      }, true, next => checkSave(next, JSON.stringify(record)));
      stored.bench_maps ??= {}; stored.bench_maps[label] = committed; benchReviewed[label] = arm; discardBench(label);
      return benchStatus(label);
    }
    throw new Error("Unknown bench mapping action.");
  }

  async function bridge(action, data = {}) {
    let response;
    try {
      response = await fetch(`${address}/api/${action}`, {
        method: "POST", credentials: "omit", redirect: "error",
        headers: {"Content-Type": "application/json", "X-Studio-Token": code},
        body: JSON.stringify(data),
      });
    } catch {
      throw new Error("Cannot reach the bridge. Start the updated bridge and allow local access in Chrome.");
    }
    const result = await response.json();
    if (!response.ok) throw new Error(result.error);
    return result;
  }

  async function chooseUSB() {
    try {
      const port = await navigator.serial.requestPort();
      if (!port.getInfo().usbVendorId) throw new Error("Choose the SO-101 USB serial adapter.");
      return port;
    } catch (error) {
      if (error.name === "NotFoundError") throw new Error("No USB port was selected.");
      throw error;
    }
  }

  function portFor(label) {
    const port = selectedUSB?.label === label ? selectedUSB.port : undefined;
    selectedUSB = undefined;
    return port && port.connected !== false ? port : chooseUSB();
  }

  function restKey(arm) {
    return JSON.stringify([arm.label, stored.profiles[arm.label].id, arm.calibration]);
  }

  async function saveRest(arm, firstOpen) {
    const label = arm.label, profile = stored.profiles[label], key = restKey(arm);
    const config = await save(async setup => {
      const configuration = setup.configurations[label];
      const matchingConfig = configuration && JSON.stringify(configuration.calibration) === JSON.stringify(arm.calibration) ? configuration : undefined;
      if (firstOpen) {
        const file = profile.calibration_file?.split(/[/\\]/).at(-1);
        if (JSON.stringify(setup.profiles[label]) !== JSON.stringify(profile)
          || (file && JSON.stringify(setup.files[file]) !== JSON.stringify(arm.calibration)))
          throw new Error("This arm’s browser profile changed. Reload Studio and review the setup before saving rest.");
        if (Object.hasOwn(setup.rests, key)) {
          const existing = setup.rests[key];
          if (!SERIAL_JOINTS.every(joint => Number.isInteger(existing?.[joint])))
            throw new Error("This arm already has a saved rest with missing or invalid encoder values. Review it under Torque, pose and rest in Setup.");
          arm.validatePositions(existing, "saved_rest");
          stored.rests[key] = arm.rest = existing;
          if (matchingConfig) stored.configurations[label] = matchingConfig;
          throw new Error("This arm already has a saved rest. Review it under Torque, pose and rest in Setup.");
        }
        arm.bench.requireMatch();
        if (!arm.holding || arm.holdUnverified) throw new Error("Confirm holding before saving this open rest.");
        await arm.bench.checkConfig(arm.benchConfig);
        arm.holding = false;
        arm.torqueState = "unknown";
        arm.holdUnverified = true;
        const states = [];
        for (const j of SERIAL_JOINTS) states.push((await arm.bus.read(SERVO_ID[j], SERIAL_REG.torque, 1))[0]);
        arm.holding = states.every(torque => torque === 1);
        arm.torqueReleased = states.every(torque => torque === 0);
        arm.holdUnverified = !arm.holding && !arm.torqueReleased;
        arm.torqueState = arm.holding ? "on" : arm.torqueReleased ? "off" : "unknown";
        if (!arm.holding) throw new Error("Torque hold was lost. Support the arm and review holding before saving rest.");
      }
      arm.current = await arm.bus.positions();
      arm.validatePositions(arm.current);
      if (firstOpen) {
        if (!checkMidpointReference(arm.current, arm.calibration).matched)
          throw new Error("Confirm holding and reach the open midpoint again before saving this rest.");
        arm.bench.requireMatch();
        arm.bench.readSample(arm.current);
        arm.bench.checkPose(arm.current);
      }
      setup.rests[key] = {...arm.current};
      if (matchingConfig) matchingConfig.rest_raw = {...arm.current};
      return matchingConfig;
    }, firstOpen);
    stored.rests[key] = arm.rest = arm.current;
    if (config) stored.configurations[label] = config;
    offer = undefined;
  }

  function getCalibration(name) {
    const key = name?.split(/[/\\]/).at(-1);
    if (!Object.hasOwn(stored.files, key)) throw new Error("Save or import that calibration in this browser first.");
    return stored.files[key];
  }

  function validateCalibration(raw) {
    if (!raw || typeof raw !== "object" || Object.keys(raw).length !== SERIAL_JOINTS.length) {
      throw new Error("A calibration file must contain all six SO-101 joints.");
    }
    return Object.fromEntries(SERIAL_JOINTS.map(joint => {
      const motor = raw[joint];
      if (!motor || motor.id !== SERVO_ID[joint] || ![0, 1].includes(motor.drive_mode) ||
          ![motor.homing_offset, motor.range_min, motor.range_max].every(Number.isInteger) ||
          Math.abs(motor.homing_offset) > 2047 || motor.range_min < 0 ||
          motor.range_max > 4095 || motor.range_min >= motor.range_max) {
        throw new Error(`${JOINTS[joint]} has invalid calibration values.`);
      }
      return [joint, {id: motor.id, drive_mode: motor.drive_mode, homing_offset: motor.homing_offset,
                      range_min: motor.range_min, range_max: motor.range_max}];
    }));
  }

  async function connectUSB(label, mode) {
    if ((mode && !STUDIO_RELEASE.modes.includes(mode)) ||
        (label !== "A" && !STUDIO_RELEASE.modes.includes("dual"))) {
      throw new Error("Two-arm mode is Coming soon in this release.");
    }
    if (mode === "lekiwi" && label !== "A") throw new Error("LeKiwi mode connects follower A for the arm.");
    if ((mode === "single" || mode === "lekiwi") && followers.size) throw new Error("Disconnect the current follower before connecting another in this mode.");
    if (mode === "lekiwi" && lekiwiBase && !lekiwiBase.sharedBus && lekiwiBuildCheck().build.connection.topology === "single_usb") {
      throw new Error("Disconnect the standalone LeKiwi base before connecting Arm A on Single shared USB.");
    }
    if (code || followers.has(label) || busy || replay || calibrationSession) throw new Error("Finish calibration or disconnect the active arm first.");
    acquireBusy("connectUSB");
    let bus;
    try {
      const port = await portFor(label);
      if ([...followers.values()].some(arm => arm.bus.port === port)) {
        throw new Error("This adapter is already connected. Choose the other follower’s adapter.");
      }
      if (lekiwiBase && !lekiwiBase.sharedBus && lekiwiBase.bus?.port === port) {
        throw new Error("This adapter is already connected to the LeKiwi base. Choose the arm’s USB adapter.");
      }
      bus = await ServoSerial.open(port);
      const calibration = await bus.calibration();
      const profile = stored.profiles[label];
      if (profile.calibration_file &&
          JSON.stringify(getCalibration(profile.calibration_file)) !== JSON.stringify(calibration)) {
        throw new Error("The servo calibration differs from the selected copy. Check the follower and its assigned file in Calibrate.");
      }
      const directions = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, profile[joint] === "-1" ? -1 : 1]));
      measuredConfigs[label] = await readArmConfig(bus);
      const arm = new BrowserFollower(bus, label, calibration, directions, await bus.positions());
      arm.benchConfig = arm.bench.configIdentity(measuredConfigs[label]);
      // Read by failure explanations; always the latest measured settings.
      Object.defineProperty(arm, "motorConfig", {get: () => measuredConfigs[label]});
      if (mode === "lekiwi") {
        if (!stored.lekiwi_build) throw new Error("LeKiwi build configuration is missing.");
        const check = lekiwiBuildCheck();
        if (!check.valid) throw new Error(check.errors[0]?.message ?? "Fix LeKiwi build validation errors before connecting.");
        arm.healthProfile = check.armHealth;
        const voltages = SERIAL_JOINTS.map(j => bus.feedback?.[j]?.voltage);
        if (voltages.length !== SERIAL_JOINTS.length || !voltages.every(Number.isFinite)) {
          throw new Error("Could not read valid supply voltage on all six arm motors. Check power and cabling.");
        }
        if (Math.max(...voltages) > arm.healthProfile.maxVoltage + 0.3) {
          arm.voltageUnsafe = true;
          arm.tuningUnsafe = true;
          throw new Error(`Arm supply reads ${Math.max(...voltages).toFixed(1)} V, above the configured ${arm.healthProfile.maxVoltage.toFixed(1)} V maximum. Disconnect power immediately and check you did not connect a 12 V supply to a 7.4 V arm.`);
        }
      }
      arm.validatePositions(arm.current);
      const rest = stored.rests[restKey(arm)];
      if (rest) {
        arm.validatePositions(rest, "saved_rest");
        arm.rest = rest;
      }
      for (const joint of SERIAL_JOINTS) {
        if ((await bus.read(SERVO_ID[joint], 55, 1))[0] !== 1) throw new Error("A motor EEPROM is unlocked. Support the arm and power-cycle motor power before reconnecting.");
      }
      delete verifiedSession[label];
      followers.set(label, arm);
      follower = arm;
      preview = offer = undefined;
      return arm.snapshot();
    } catch (error) {
      if (bus) await bus.close().catch(() => {});
      throw error;
    } finally {
      await releaseBusy();
    }
  }

  function nextStep() {
    if (replay.index === replay.targets.length) {
      replay = undefined;
      return {done: true};
    }
    return {plan_id: replay.id, index: replay.index, count: replay.targets.length,
            ...reviewTargets(replay.targets[replay.index])};
  }

  function reviewTargets(group) {
    return {actions: Object.entries(group).flatMap(([label, targets]) =>
      Object.entries(targets).map(([joint, raw]) => ({
        follower: label, joint, target: followers.get(label).units(joint, raw),
      })))};
  }

  async function compile(data) {
    const epoch = stopRevision;
    if (data.mode && !STUDIO_RELEASE.modes.includes(data.mode)) {
      throw new Error("This mode is Coming soon in this release.");
    }
    if (replay) throw new Error("Finish or discard the active replay first.");
    preview = undefined;
    const original = await hostedPython.parse(data.source);
    const labels = new Set();
    const groups = [];
    const fixedAngles = [];
    const steps = original.steps.map((step, index) => {
      const raw = {};
      const keys = new Set();
      const angles = [];
      const actions = routeActions(step).map(action => {
        const {follower: explicit, position_deg: fixed, ...target} = action;
        if (!explicit && data.mode) {
          throw new Error(`Step ${index + 1}: specify the arm in every action key, for example "A.wrist_roll.pos".`);
        }
        const label = explicit ?? data.label;
        if (label !== "A" && !STUDIO_RELEASE.modes.includes("dual")) {
          throw new Error("Two-arm mode is Coming soon in this release.");
        }
        if (data.mode === "single" && label !== "A") {
          throw new Error("This route targets another follower. Choose Two tabletop followers under Robot mode in Setup.");
        }
        if (data.mode === "lekiwi" && label !== "A") {
          throw new Error("LeKiwi mode uses follower A for arm routes.");
        }
        const {joint} = target;
        if (!stored.profiles[label]) throw new Error("Choose follower A or B.");
        const key = label + "." + joint;
        if (keys.has(key)) throw new Error(`Step ${index + 1}: give ${key} one target.`);
        keys.add(key);
        labels.add(label);
        angles.push(fixed ?? null);
        const arm = followers.get(label);
        if (arm?.tuningUnsafe) throw new Error("Disconnect and check motor tuning before preparing another movement.");
        const sign = arm?.directions[joint] ?? (stored.profiles[label][joint] === "-1" ? -1 : 1);
        let model = target;
        if (original.coordinates === "lerobot") {
          if (fixed !== undefined) model = {joint, offset_deg: sign * fixed};
          else if (sign === -1) model = joint === "gripper"
            ? {...target, position_pct: 100 - target.position_pct}
            : {...target, offset_deg: -target.offset_deg};
        }
        if (!arm || original.coordinates !== "lerobot") validateRoute({...original, steps:[model]});
        if (arm) {
          try {
            (raw[label] ??= {})[joint] = arm.target(joint, hardwareGoal(arm, model, fixed));
          } catch (error) {
            throw new Error(`Follower ${label}, step ${index + 1}: ${error.message}`, {cause: error});
          }
          if (joint === "gripper") {
            const native = hardwareGoal(arm,model,fixed);
            model = {joint,position_pct:arm.model({...arm.initial,gripper:raw[label][joint]}).gripper};
            angles[angles.length-1] = native;
          } else if (fixed !== undefined) {
            model = {joint, offset_deg: sign * (fixed - arm.units(joint, arm.initial[joint]))};
          }
        }
        return {...model, follower: label};
      });
      groups.push(raw);
      fixedAngles.push(angles);
      return step.actions ? {actions} : actions[0];
    });
    const missing = [...labels].filter(label => !followers.has(label));
    const expected = {}, identities = {}, movedDroopJoints = {}, watchOverrides = {};
    const degRad = typeof BENCH_DEG_RAD === "number" ? BENCH_DEG_RAD : Math.PI / 180;
    const droopDegFn = joint => typeof droopBandDeg === "function" ? droopBandDeg(joint) : 0;
    const droopTicksFn = joint => typeof droopBandTicks === "function" ? droopBandTicks(joint) : 0;
    for (const label of labels) {
      const arm = followers.get(label);
      if (!arm) continue;
      expected[label] = {...arm.initial};
      identities[label] = arm.bench.configIdentity(await readArmConfig(arm.bus));
      const moved = movedDroopJoints[label] = new Set();
      if (!arm.holding) {
        for (const j of SERIAL_JOINTS) {
          if (droopDegFn(j) > 0) moved.add(j);
        }
      } else if (arm.hasArmedWatches?.()) {
        watchOverrides[label] = arm.armedWatchOptions(arm.initial, {droopActive: true});
        for (const j of arm.armedWatchJoints()) moved.add(j);
      }
    }
    for (const [i,group] of groups.entries()) for (const [label,targets] of Object.entries(group)) {
      const arm = followers.get(label);
      const moved = movedDroopJoints[label], over = watchOverrides[label];
      const start_box_rad = {}, raw_extra_bounds = {};
      for (const k of moved) {
        if (over?.start_box_rad?.[k] && over?.raw_extra_bounds?.[k]) {
          start_box_rad[k] = over.start_box_rad[k];
          raw_extra_bounds[k] = over.raw_extra_bounds[k];
        } else {
          const bDeg = droopDegFn(k), bTicks = droopTicksFn(k);
          if (bDeg > 0 && bTicks > 0) {
            start_box_rad[k] = [-bDeg * degRad, bDeg * degRad];
            raw_extra_bounds[k] = [-bTicks, bTicks];
          }
        }
      }
      try { arm.bench.checkEdge(expected[label], targets, undefined, {start_box_rad, raw_extra_bounds, droop_active: true}); }
      catch (error) { throw new Error("Follower " + label + ", step " + (i+1) + " bench check: " + error.message,{cause:error}); }
      Object.assign(expected[label],targets);
      for (const j of Object.keys(targets)) {
        if (over) {
          delete over.start_box_rad[j];
          delete over.raw_extra_bounds[j];
        }
        if (droopDegFn(j) > 0) moved.add(j);
      }
    }
    if (stopRevision !== epoch) throw new Error("Route preview stopped.");
    preview = {targets: missing.length ? null : groups, labels: [...labels], identities, id:crypto.randomUUID()};
    const route = {...original, steps, fixed_angles: fixedAngles};
    return {route, preview_id: preview.id, missing};
  }

  function hardwareGoal(arm, step, fixedAngle) {
    if (fixedAngle != null) return fixedAngle;
    const {joint} = step;
    const sign = arm.directions[joint];
    if (joint === "gripper") return sign === 1 ? step.position_pct : 100 - step.position_pct;
    return arm.units(joint, arm.initial[joint]) + sign * step.offset_deg;
  }

  function positionsWithOffsets(pose, before, offsets) {
    return Object.fromEntries(SERIAL_JOINTS.map(joint => [
      joint, (pose[joint] + before[joint].homing_offset - offsets[joint] + 4096) % 4096,
    ]));
  }

  async function closeCalibration(phase, message, file) {
    const session = calibrationSession;
    calibrationSession = undefined;
    await session?.bus.close().catch(() => {});
    return calibrationStatus = {phase, message, sample: "", ...(file ? {label: session.label, file} : {})};
  }

  async function sampleCalibration() {
    const {bus, before, offsets, lows, highs, last} = calibrationSession;
    const pose = positionsWithOffsets(await bus.positions(), before, offsets);
    for (const joint of SERIAL_JOINTS) {
      if (joint === "wrist_roll") continue;
      if (Math.abs(last[joint] - pose[joint]) > 2048) {
        throw new Error(`${JOINTS[joint]} crossed the encoder boundary. Start again with the joint nearer the middle of its travel.`);
      }
      lows[joint] = Math.min(lows[joint], pose[joint]);
      highs[joint] = Math.max(highs[joint], pose[joint]);
      last[joint] = pose[joint];
    }
    calibrationStatus.sample = SERIAL_JOINTS.filter(joint => joint !== "wrist_roll")
      .map(joint => `${JOINTS[joint]}  ${lows[joint]} – ${highs[joint]}`).join("\n");
  }

  async function calibrateUSB(action, data) {
    if (action === "cal-status") {
      if (calibrationStatus.phase === "range") {
        try { await sampleCalibration(); }
        catch (error) { return closeCalibration("error", error.message); }
      }
      return calibrationStatus;
    }
    if (action === "cal-start" || action === "cal-apply") {
      ensureBaseStoppedForArmMove();
      if (!data.confirmed || followers.size || calibrationSession || !stored.profiles[data.label]) {
        throw new Error("Disconnect the arm, choose its follower, and confirm that it is supported.");
      }
      let wanted;
      if (action === "cal-apply") {
        const name = stored.profiles[data.label].calibration_file;
        if (!name) throw new Error("In Calibrate, open Saved calibration files and choose Use for arm A or B.");
        const saved = validateCalibration(getCalibration(name));
        wanted = Object.fromEntries(SERIAL_JOINTS.map(joint => {
          const {drive_mode, ...motor} = saved[joint];
          if (drive_mode !== 0 || motor.range_max - motor.range_min < 20 ||
              (joint !== "wrist_roll" && motor.range_min === 0 && motor.range_max === 4095)) {
            throw new Error(`${JOINTS[joint]} needs a valid SO-101 position calibration.`);
          }
          return [joint, {...motor, mode: 0}];
        }));
      }
      const bus = await ServoSerial.open(await portFor(data.label));
      try {
        const before = await bus.calibrationRegisters();
        if (wanted) {
          await bus.writeCalibration(wanted, before);
          return {message: "Saved calibration restored and verified on all six motors. Connect by USB to use it."};
        }
        if (SERIAL_JOINTS.some(joint => before[joint].mode !== 0)) {
          throw new Error("The motors must already be in position mode to capture ranges. Restore a saved SO-101 calibration first.");
        }
        await bus.setCalibrationControl(SERIAL_REG.torque, 0);
        calibrationSession = {bus, before, label: data.label};
        return calibrationStatus = {phase: "midpoint", message: "Support the arm. Put all six joints near the middle of their usable travel, then select Capture midpoint.", sample: ""};
      } finally {
        if (!calibrationSession) await bus.close();
      }
    }
    if (!calibrationSession) throw new Error("Start USB calibration first.");
    if (action === "cal-cancel") return closeCalibration("idle", "Calibration cancelled. Motor torque remains off.");
    const session = calibrationSession;
    if (calibrationStatus.phase === "midpoint") {
      const zeros = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, 0]));
      let actual;
      try { actual = positionsWithOffsets(await session.bus.positions(), session.before, zeros); }
      catch (error) { return closeCalibration("error", error.message); }
      const offsets = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, actual[joint] - 2047]));
      if (SERIAL_JOINTS.some(joint => offsets[joint] > 2047)) {
        calibrationStatus.message = "A joint is at the encoder boundary. Shift slightly and capture the midpoint again.";
        return calibrationStatus;
      }
      const midpoints = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, 2047]));
      Object.assign(session, {offsets, lows: {...midpoints}, highs: {...midpoints}, last: midpoints});
      return calibrationStatus = {phase: "range",
        message: "Gently sweep each joint through its usable travel by hand. Skip wrist roll. Return the arm to a supported pose and select Save range.",
        sample: ""};
    }
    if (calibrationStatus.phase !== "range") throw new Error("Wait for the calibration reading.");
    try { await sampleCalibration(); }
    catch (error) { return closeCalibration("error", error.message); }
    const incomplete = SERIAL_JOINTS.filter(joint => joint !== "wrist_roll" &&
      (session.lows[joint] >= 2047 || session.highs[joint] <= 2047 ||
       session.highs[joint] - session.lows[joint] < 20));
    if (incomplete.length) {
      calibrationStatus.message = "Sweep both sides of the midpoint before saving: " + incomplete.map(joint => JOINTS[joint]).join(", ") + ".";
      return calibrationStatus;
    }
    const registers = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, {
      id: SERVO_ID[joint], mode: 0, homing_offset: session.offsets[joint],
      range_min: joint === "wrist_roll" ? 0 : session.lows[joint],
      range_max: joint === "wrist_roll" ? 4095 : session.highs[joint],
    }]));
    try {
      const name = `follower-${session.label}-usb-${Date.now()}.json`;
      const saved = Object.fromEntries(SERIAL_JOINTS.map(joint => {
        const {id, homing_offset, range_min, range_max} = registers[joint];
        return [joint, {id, drive_mode: 0, homing_offset, range_min, range_max}];
      }));
      // Keep a browser copy even if the cable is unplugged during the write.
      stored.files[name] = saved;
      await save(setup => { setup.files[name] = saved; });
      await session.bus.writeCalibration(registers, session.before);
      stored.profiles[session.label].calibration_file = name;
      await save(setup => { setup.profiles[session.label].calibration_file = name; });
      return closeCalibration("done", "Calibration saved to this follower and verified on all six motors. Connect by USB to use it.", name);
    } catch (error) {
      return closeCalibration("error", error.message);
    }
  }

  async function verifyFollowers(labels, expected) {
    const results = await Promise.allSettled(labels.map(async label => {
      const arm = followers.get(label);
      try {
        arm.current = await arm.bus.positions();
        arm.pushTelemetrySamples?.(SERIAL_JOINTS);
        arm.validatePositions(arm.current);
        arm.verifyStartingPose(expected[label], arm.current);
      } catch (error) {
        throw new Error(`Follower ${label}: ${error.message}`, {cause: error});
      }
    }));
    const failed = results.find(result => result.status === "rejected");
    if (failed) throw failed.reason;
  }

  async function exportConfigurations(mode, selectedLabel, omitBenchMaps) {
    if (selectedLabel !== undefined && !["A", "B"].includes(selectedLabel)) throw new Error("Choose an arm to export.");
    const labels = ["A", "B"].filter(label => selectedLabel ? label === selectedLabel : label === "A" || (mode === "dual" && STUDIO_RELEASE.modes.includes("dual")));
    if (labels.includes("B") && !STUDIO_RELEASE.modes.includes("dual")) throw new Error("Two-arm mode is Coming soon in this release.");
    if (omitBenchMaps !== undefined && (!omitBenchMaps || typeof omitBenchMaps !== "object" || Array.isArray(omitBenchMaps) || Object.keys(omitBenchMaps).some(label => !labels.includes(label)))) throw new Error("Invalid tabletop export review.");
    const run = async () => {
      const stale = {};
      const results = await Promise.all(labels.map(async label => {
        const config = stored.configurations[label] ?? measuredConfigs[label], rawMap = stored.bench_maps?.[label] ?? config?.bench_map;
        const arm = followers.get(label), result = config ? validateArmConfig({...config, bench_map:undefined}) : null;
        if (result && arm && JSON.stringify(result.calibration) === JSON.stringify(arm.calibration)) {
          result.directions ??= {...arm.directions};
          const rest = stored.rests[restKey(arm)];
          if (rest && !result.rest_raw) result.rest_raw = {...rest};
        }
        if (rawMap) {
          let map, matches = false;
          try {
            map = await checkedBenchRecord(rawMap);
            const profile = stored.profiles[label];
            matches = Boolean(result && map.arm === label && profile?.id === map.profile_id && SERIAL_JOINTS.every(j => {
              const configured = profile[j] ?? "", direction = configured === "-1" ? -1 : 1;
              return ["", "1", "-1"].includes(configured) && map.identity.direction_configured?.[j] === configured &&
                map.identity.directions[j] === direction && (result.directions === undefined || result.directions[j] === direction) &&
                ["id", "drive_mode", "homing_offset", "range_min", "range_max"].every(k => result.calibration[j][k] === map.identity.calibration[j][k]) &&
                (!arm || (arm.directions[j] === direction && ["id", "drive_mode", "homing_offset", "range_min", "range_max"].every(k => arm.calibration[j][k] === map.identity.calibration[j][k])));
            }));
          } catch { /* Invalid or obsolete evidence is never included in export. */ }
          if (matches) result.bench_map = map;
          else if (omitBenchMaps && Object.hasOwn(omitBenchMaps,label) && JSON.stringify(omitBenchMaps[label]) === JSON.stringify(rawMap)) {
            // The user reviewed this exact stale record; preserve it in storage.
          } else stale[label] = detached(rawMap);
        }
        if (!result) return null;
        if (stored.verifications[label]) result.verification = validateVerificationMetadata(stored.verifications[label]);
        return [label, result];
      }));
      if (Object.keys(stale).length) {
        const error = new Error(`The saved tabletop estimate does not match the current configuration or profile for Arm ${Object.keys(stale).join(" and Arm ")}. Review it before exporting.`);
        error.code = "STALE_BENCH_MAPS"; error.bench_maps = stale; throw error;
      }
      return Object.fromEntries(results.filter(Boolean));
    };
    if (omitBenchMaps === undefined) return run();
    if (!navigator.locks) throw new Error("Browser storage coordination is unavailable. Reopen Studio before exporting without the stale estimate.");
    return navigator.locks.request(storageKey, async () => {
      const latest = readSetup();
      for (const label of labels) {
        for (const key of ["profiles", "configurations", "bench_maps"]) {
          if (JSON.stringify(latest[key]?.[label] ?? null) !== JSON.stringify(stored[key]?.[label] ?? null)) throw new Error("The arm setup or saved tabletop estimate changed. Review the export again.");
        }
      }
      return run();
    });
  }

  async function holdSupportedPose(arm, expectedRaw, identity, guard, holdingEvidence) {
    if (arm.holding) return arm.snapshot();
    if (!motionRequest.stopRequested) arm.stopped = false;
    const requireReviewedHold = pose => {
      if (expectedRaw) {
        if (SERIAL_JOINTS.some(joint => !Number.isInteger(expectedRaw[joint]))) throw new Error("The reviewed open-pose start is invalid. Preview again.");
        reviewedPoseDrift(arm, expectedRaw, pose, "preparing_hold");
      }
    };
    const before = await arm.bus.positions();
    arm.current = before;
    arm.validatePositions(before); requireReviewedHold(before); guard(before);
    await serialDelay(100);
    arm.current = await arm.bus.positions();
    arm.validatePositions(arm.current); requireReviewedHold(arm.current); guard(arm.current);
    if (arm.stopped) throw new Error("Hold stopped before torque enable. Keep supporting the arm.");
    if (SERIAL_JOINTS.some(joint => Math.abs(before[joint] - arm.current[joint]) * arm.scale(joint) > 0.5)) throw new Error("The supported pose is not stable. Keep supporting the arm and read again.");
    try { await arm.holdCurrentPose(identity, raw => { requireReviewedHold(raw); guard(raw); }, holdingEvidence); }
    catch (error) { if (arm.holdUnverified && !error?.prewriteTorqueNotOff) arm.tuningUnsafe = true; throw error; }
    if (!arm.holding) throw new Error("Hold was not verified. Keep supporting the arm.");
    preview = offer = verificationOffer = undefined;
    return arm.snapshot();
  }

  async function dispatch(action, data) {
    const epoch = stopRevision;
    if (data.label && data.label !== "A" && !STUDIO_RELEASE.modes.includes("dual")) {
      throw new Error("Two-arm mode is Coming soon in this release.");
    }
    if (action.startsWith("bench-map-")) return benchAction(action, data, data.bench_intent);
    if (action.startsWith("verification-")) return verificationAction(action, data);
    if (action.startsWith("open-pose-")) return openPoseAction(action, data);
    if (action === "midpoint-reference") {
      const arm = followers.get(data.label);
      if (!arm) throw new Error("Connect this arm by USB for live midpoint alignment.");
      if (replay || calibrationSession || verificationRun || [...followers.values()].some(other => other.moving)) {
        throw new Error("Live midpoint alignment is paused during calibration or movement.");
      }
      const calibration = await arm.bus.calibration();
      arm.bench.checkCalibration(calibration);
      const sampled_at = Date.now();
      const raw = await arm.bus.positions();
      arm.current = raw;
      arm.validatePositions(raw);
      const comparison = checkMidpointReference(raw, calibration);
      const model_pose = arm.model(raw);
      return {...comparison, label: arm.label, model_pose, sampled_at, range_fault: null};
    }
    if (action === "settings") return settings();
    if (action === "compile") return compile(data);
    if (action === "export-lerobot") return {code: await hostedPython.exportFunction(data.source, await exportConfigurations(data.mode, undefined, data.omit_bench_maps))};
    if (action === "export-configurations") return {configurations: await exportConfigurations(data.mode, data.label, data.omit_bench_maps)};
    if (["config-read", "config-apply"].includes(action)) {
      if (replay || calibrationSession) throw new Error("Finish the active route or calibration first.");
      const arm = followers.get(data.label);
      if (!arm) throw new Error("Connect this arm by USB first.");
      if (action === "config-apply") {
        if (!data.confirmed) throw new Error("Review and confirm tuning changes first.");
        preview = offer = undefined;
        try {
          measuredConfigs[data.label] = await applyArmConfig(arm.bus, data.configuration);
          if (!arm.voltageUnsafe) arm.tuningUnsafe = false;
        } catch (error) {
          arm.tuningUnsafe = true;
          throw error;
        }
      } else measuredConfigs[data.label] = await readArmConfig(arm.bus);
      arm.benchConfig = arm.bench.configIdentity(measuredConfigs[data.label]);
      return {...settings(), configuration: measuredConfigs[data.label]};
    }
    if (action === "config-save") {
      const label = data.label;
      const configuration = validateArmConfig(data.configuration);
      delete configuration.bench_map;
      await save(setup => {
        const profile = setup.profiles[label];
        if (SERIAL_JOINTS.every(joint => ["1", "-1"].includes(profile[joint]))) {
          configuration.directions = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, Number(profile[joint])]));
        } else delete configuration.directions;
        const rest = setup.rests[JSON.stringify([label, profile.id, configuration.calibration])];
        if (rest) configuration.rest_raw = {...rest};
        setup.configurations[label] = configuration;
      });
      stored.configurations[label] = configuration;
      return settings();
    }
    if (action === "config-import") {
      if (followers.size) throw new Error("Support and disconnect the arms before importing configuration. Import changes browser directions and rest metadata only.");
      const configurations = validateArmBundle(data.bundle);
      for (const configuration of Object.values(configurations)) if (configuration.bench_map) configuration.bench_map = await checkedBenchRecord(configuration.bench_map);
      if (Object.hasOwn(configurations, "B") && !STUDIO_RELEASE.modes.includes("dual")) throw new Error("Two-arm configuration is Coming soon in this release.");
      const setup = await save(next => {
        for (const [label, configuration] of Object.entries(configurations)) {
          if (configuration.bench_map) {
            if (configuration.bench_map.arm !== label || JSON.stringify(configuration.bench_map.identity.calibration) !== JSON.stringify(configuration.calibration) || (configuration.directions && JSON.stringify(configuration.bench_map.identity.directions) !== JSON.stringify(configuration.directions))) throw new Error("Imported estimate does not match the arm configuration.");
            if (next.bench_maps?.[label] && data.replace !== true) throw new Error("Confirm replacement of the existing tabletop estimate.");
            const previous = next.bench_maps?.[label] ?? null;
            const expected = Object.hasOwn(data.expected_bench_maps ?? {}, label) ? data.expected_bench_maps[label] :
              Object.keys(configurations).length === 1 ? data.expected_bench_map : undefined;
            if ((previous || expected !== undefined) && JSON.stringify(previous) !== JSON.stringify(expected ?? null)) throw new Error("The saved tabletop estimate changed. Review replacement again.");
            next.bench_maps ??= {}; next.bench_maps[label] = detached(configuration.bench_map);
          }
          next.configurations[label] = {...configuration}; delete next.configurations[label].bench_map;
          if (configuration.verification) next.verifications[label] = detached(configuration.verification);
          if (configuration.directions) for (const [joint, sign] of Object.entries(configuration.directions)) {
            const map = configuration.bench_map, configured = map?.identity.direction_configured?.[joint];
            const preservesMap = map?.profile_id === next.profiles[label].id && ["", "1", "-1"].includes(configured) &&
              (configured === "-1" ? -1 : 1) === sign;
            next.profiles[label][joint] = preservesMap ? configured : String(sign);
          }
          if (configuration.rest_raw) {
            const key = JSON.stringify([label, next.profiles[label].id, configuration.calibration]);
            next.rests[key] = {...configuration.rest_raw};
          }
        }
        return next;
      }, Object.values(configurations).some(configuration => Boolean(configuration.bench_map)));
      for (const label of Object.keys(configurations)) {
        stored.profiles[label] = setup.profiles[label];
        stored.configurations[label] = setup.configurations[label];
        if (configurations[label].bench_map) { stored.bench_maps ??= {}; stored.bench_maps[label] = setup.bench_maps[label]; delete benchReviewed[label]; }
        if (configurations[label].verification) stored.verifications[label] = setup.verifications[label];
        if (configurations[label].rest_raw) {
          const key = JSON.stringify([label, setup.profiles[label].id, configurations[label].calibration]);
          stored.rests[key] = setup.rests[key];
        }
        delete verifiedSession[label];
      }
      preview = offer = undefined;
      return {...settings(), imported_configurations: Object.keys(configurations)};
    }
    if (action === "cal-view") return {text: JSON.stringify(getCalibration(data.name), null, 2)};
    if (["cal-start", "cal-apply", "cal-status", "cal-next", "cal-cancel"].includes(action)) {
      return calibrateUSB(action, data);
    }
    if (calibrationSession && action !== "cal-view") throw new Error("Finish or cancel USB calibration first.");
    if (action === "scan-usb") {
      if (followers.size) throw new Error("Disconnect both followers before scanning ports.");
      selectedUSB = undefined;
      selectedUSB = {label: data.label, port: await chooseUSB()};
      return {};
    }
    if (["profile-save", "profile-remove", "cal-save", "cal-archive"].includes(action) && followers.size) {
      throw new Error("Support and disconnect the arm before changing its profile or calibration copies.");
    }
    if (action === "profile-save") {
      const values = data.values;
      const profile = Object.fromEntries(Object.keys(emptyProfile()).map(field =>
        [field, String(values[field] ?? "").trim()]));
      const file = profile.calibration_file.split(/[/\\]/).at(-1);
      const selectedCalibration = profile.calibration_file
        ? JSON.stringify(validateCalibration(getCalibration(file))) : undefined;
      const config = await save(setup => {
        if (selectedCalibration && (!Object.hasOwn(setup.files, file) ||
            JSON.stringify(validateCalibration(setup.files[file])) !== selectedCalibration)) {
          throw new Error("The selected calibration changed in browser storage. Reload Studio and select it again.");
        }
        setup.profiles[data.label] = profile;
        const configuration = setup.configurations[data.label];
        if (configuration) {
          if (SERIAL_JOINTS.every(joint => ["1", "-1"].includes(profile[joint]))) {
            configuration.directions = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, Number(profile[joint])]));
          } else delete configuration.directions;
        }
        return configuration;
      });
      stored.profiles[data.label] = profile;
      if (config) stored.configurations[data.label] = config;
      return settings();
    }
    if (action === "profile-remove") {
      const profile = emptyProfile();
      await save(setup => {
        setup.profiles[data.label] = profile;
        delete setup.configurations[data.label];
      });
      stored.profiles[data.label] = profile;
      delete stored.configurations[data.label];
      return settings();
    }
    if (action === "cal-save") {
      if (!/^[A-Za-z0-9_-]{1,60}$/.test(data.name)) throw new Error("Use letters, numbers, underscores, or hyphens.");
      const name = data.name + ".json";
      const calibration = validateCalibration(JSON.parse(data.text));
      await save(setup => {
        if (Object.hasOwn(setup.files, name) && !data.replace) throw new Error("Choose a new calibration name.");
        setup.files[name] = calibration;
      });
      stored.files[name] = calibration;
      return settings();
    }
    if (action === "cal-archive") {
      await save(setup => {
        for (const profile of Object.values(setup.profiles)) {
          if (profile.calibration_file.split(/[/\\]/).at(-1) === data.name) {
            throw new Error("Remove the calibration from its profile first.");
          }
        }
        delete setup.files[data.name];
      });
      delete stored.files[data.name];
      return settings();
    }
    if (action === "cal-read") {
      if (followers.size) throw new Error("Support and disconnect both followers before reading calibration.");
      const bus = await ServoSerial.open(await chooseUSB());
      try {
        return {text: JSON.stringify(await bus.calibration(), null, 2), name: `follower-${data.label}-readback`};
      } finally {
        await bus.close();
      }
    }
    if (action === "deploy") {
      if (replay || !preview?.targets || preview.id !== data.preview_id) throw new Error("Connect the route’s followers and preview again.");
      const reviewed = preview;
      const expected = Object.fromEntries(reviewed.labels.map(label => [label, {...followers.get(label).initial}]));
      const epoch = stopRevision;
      for (const label of reviewed.labels) {
        const arm = followers.get(label);
        arm.bench.requireMatch();
        await arm.bench.checkConfig(reviewed.identities[label]);
      }
      await verifyFollowers(reviewed.labels, expected);
      if (epoch !== stopRevision) throw new Error("Deployment stopped.");
      for (const label of reviewed.labels) followers.get(label).stopped = false;
      const {targets} = reviewed;
      replay = {id: crypto.randomUUID(), index: 0, targets, expected, identities:reviewed.identities};
      return {...nextStep(), targets: targets.map(reviewTargets)};
    }
    if (action === "move") {
      ensureBaseStoppedForArmMove();
      if (!replay || replay.id !== data.plan_id || replay.index !== data.index) throw new Error("This step is no longer current.");
      const group = Object.entries(replay.targets[replay.index]);
      try {
        for (const [label, armsTargets] of group) followers.get(label).validatePositions(armsTargets, "target");
        await verifyFollowers(group.map(([label]) => label), replay.expected);
        if (group.some(([label]) => followers.get(label).stopped)) throw new Error("Movement stopped. Review the arm poses.");
        const results = await Promise.allSettled(group.map(async ([label, targets]) => {
          try {
            const arm = followers.get(label);
            const droopBands = typeof DROOP_BAND_DEG !== "undefined" ? DROOP_BAND_DEG : undefined;
            const readings = await arm.moveTogether(targets, replay.expected[label], {bench_config:replay.identities[label], droop_bands: droopBands});
            Object.assign(replay.expected[label], targets);
            return readings.map(result => ({...result, follower: label}));
          } catch (error) {
            stopFollowers();
            throw new Error(`Follower ${label}, step ${replay.index+1}: ${error.message}`, {cause: error});
          }
        }));
        const failures = results.filter(result => result.status === "rejected");
        if (failures.length) {
          const failure = failures.find(result => !result.reason.message.includes("Movement stopped")) ?? failures[0];
          throw failure.reason;
        }
        replay.index++;
        return {...nextStep(), arms: snapshots(), results: results.flatMap(result => result.value)};
      } catch (error) {
        stopFollowers();
        replay = preview = undefined;
        throw error;
      }
    }
    if (action === "discard") {
      replay = preview = undefined;
      return {};
    }
    if (action === "read-poses") {
      if (replay) throw new Error("Finish or discard the active replay first.");
      const results = await Promise.allSettled([...followers.values()].map(async arm => {
        arm.current = await arm.bus.positions();
        arm.pushTelemetrySamples?.(SERIAL_JOINTS);
        arm.validatePositions(arm.current);
        arm.initial = arm.current;
      }));
      preview = offer = undefined;
      const failed = results.find(result => result.status === "rejected");
      if (failed) throw failed.reason;
      return {arms: snapshots()};
    }
    const arm = data.label ? followers.get(data.label) : follower;
    if (!arm) throw new Error("Select this follower in Setup and choose Connect USB.");
    switch (action) {
      case "read-torque": {
        if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(other => other.moving)) throw new Error("Finish or stop the active movement before reading torque.");
        // This checks the enable registers, not whether the arm can hold its load.
        arm.holding = false; arm.torqueState = "unknown"; arm.holdUnverified = true; arm.torqueReleased = false;
        try {
          const states = [];
          for (const joint of SERIAL_JOINTS) states.push((await arm.bus.read(SERVO_ID[joint], SERIAL_REG.torque, 1))[0]);
          if (states.every(state => state === 0)) {
            arm.torqueState = "off"; arm.torqueReleased = true; arm.holdUnverified = false;
          } else if (states.every(state => state === 1)) arm.torqueState = "on";
          return arm.snapshot();
        } catch (error) {
          error.arm = arm.snapshot();
          throw error;
        }
      }
      case "release-torque": {
        if (data.confirmed !== true) throw new Error("Support the arm and confirm Release torque first.");
        if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(other => other.moving)) throw new Error("Finish or cancel the active movement before releasing torque.");
        // No await may separate the final intent check from the first write.
        if (data.intent_stop_revision !== stopRevision || data.intent_setup_revision !== (verificationRevisions[arm.label] ?? 0)) throw new Error("Release torque was stopped or setup changed. Support the arm and review release again.");
        arm.holding = false;
        arm.holdUnverified = true;
        arm.torqueReleased = false;
        arm.torqueState = "unknown";
        arm.stopped = true;
        arm.clearWatches?.("idle", {clearAlert: true});
        preview = offer = verificationOffer = openOffer = undefined;
        delete verifiedSession[arm.label];
        try {
          const values = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, 0]));
          await (arm.bus.writeVerified ?? ServoSerial.prototype.writeVerified).call(arm.bus, SERIAL_REG.torque, values, 1);
        } catch (error) {
          arm.tuningUnsafe = true;
          error.arm = arm.snapshot();
          throw error;
        }
        arm.holdUnverified = false;
        arm.torqueReleased = true;
        arm.torqueState = "off";
        try {
          arm.current = await arm.bus.positions();
          arm.validatePositions(arm.current);
        } catch (error) { arm.poseReadError = String(error.message ?? error); }
        return arm.snapshot();
      }
      case "hold-pose": {
        ensureBaseStoppedForArmMove();
        if (arm.hasArmedWatches?.()) throw new Error("Active droop-band hold watches are armed. Press Stop to settle and clear watches before continuing.");
        if (!data.confirmed) throw new Error("Support the arm and confirm Hold current pose first.");
        if (replay || arm.tuningUnsafe) throw new Error("Finish the active route or check unsafe tuning/hold before enabling torque.");
        if (arm.holdUnverified) throw new Error("Torque hold is not verified. Support the arm and release torque before enabling torque.");
        return holdSupportedPose(arm, undefined, arm.benchConfig, raw=>arm.bench.checkPose(raw));
      }
      case "disconnect":
        discardBench(arm.label); delete benchReviewed[arm.label];
        if (arm.label === "A" && lekiwiBase?.sharedBus) {
          await lekiwiBase.disconnect().catch(() => {});
          lekiwiBase = null;
        }
        try { await arm.close(); }
        finally {
          followers.delete(arm.label);
          follower = preview = replay = offer = undefined;
        }
        return {arms: snapshots(), base: lekiwiBase ? lekiwiBase.snapshot() : null};
      case "read-pose":
      case "save-rest":
      case "prepare-rest":
        if (action === "prepare-rest") {
          if (arm.hasArmedWatches?.()) throw new Error("Active droop-band hold watches are armed. Press Stop to settle and clear watches before continuing.");
          offer = undefined;
        }
        if (action === "save-rest" && arm.hasArmedWatches?.()) {
          throw new Error("Active droop-band hold watches are armed. Press Stop to settle and clear watches before continuing.");
        }
        if (action === "prepare-rest" && arm.tuningUnsafe) throw new Error("Disconnect and check motor tuning before returning to rest.");
        if (replay) throw new Error("Finish or discard the active replay first.");
        if (action === "save-rest") {
          await saveRest(arm, data.first_open_rest === true);
          return arm.snapshot();
        }
        arm.current = await arm.bus.positions();
        arm.pushTelemetrySamples?.(SERIAL_JOINTS);
        arm.validatePositions(arm.current);
        if (action === "read-pose") {
          arm.initial = arm.current;
          preview = offer = undefined;
        } else {
          if (!stored.rests[restKey(arm)]) throw new Error("Explicitly save this arm’s supported rest before recovery.");
          const start = {...arm.current}, target = {...arm.rest};
          for (const j of SERIAL_JOINTS) if (Math.abs(start[j]-target[j])*arm.scale(j) <= .5) target[j]=start[j];
          const config = {...await readArmConfig(arm.bus), directions:{...arm.directions}};
          arm.bench.checkCalibration(config.calibration);
          const checked = await buildBenchPlan(config,start,target,arm.bench.registration,arm.bench.geometry);
          if (checked.outcome !== "checked" || !checked.full_envelope_certified)
            throw new Error("Saved rest requires a checked ordinary route. " + (checked.reason ?? "Supervised lift-away is available only in Reach open pose."));
          const steps = checked.steps, joints = [...new Set(steps.map(s=>s.joint))];
          if (stopRevision !== epoch) throw new Error("Rest preview stopped.");
          const token = steps.length ? crypto.randomUUID() : null;
          offer = token ? {token, config, checked:benchFreeze(checked), start, target, identity:arm.bench.configIdentity(config), label:arm.label} : undefined;
          return detached({token,joints,steps,arm:arm.snapshot()});
        }
        return arm.snapshot();
      case "return-rest": {
        ensureBaseStoppedForArmMove();
        if (arm.hasArmedWatches?.()) throw new Error("Active droop-band hold watches are armed. Press Stop to settle and clear watches before continuing.");
        if (motionRequest.stopRequested) throw new Error("Rest return stopped.");
        if (arm.tuningUnsafe) throw new Error("Disconnect and check motor tuning before returning to rest.");
        if (replay || !offer || offer.token !== data.token || offer.label !== arm.label) throw new Error("Review the return to rest again.");
        if (data.confirmed !== true) throw new Error("Confirm the bounded rest recovery first.");
        const reviewed = offer;
        if (!motionRequest.stopRequested) arm.stopped = false;
        offer = preview = undefined;
        if (arm.stopped) throw new Error("Rest return stopped.");
        arm.bench.requireMatch();
        await arm.bench.checkConfig(reviewed.identity);
        const checked = await validateBenchPlan(reviewed.config,reviewed.start,reviewed.target,arm.bench.registration,arm.bench.geometry,reviewed.checked,{droop_bands: false});
        if (!checked.valid) throw new Error("Rest route changed. " + checked.reason);
        const expected = {...reviewed.start};
        for (const step of checked.validated_plan.steps) {
          const {joint,raw_target} = step;
          if (arm.stopped) throw new Error("Movement stopped. Review the arm pose.");
          arm.current = await arm.bus.positions();
          arm.validatePositions(arm.current);
          if (SERIAL_JOINTS.some(key => Math.abs(arm.current[key] - expected[key]) * arm.scale(key) > 0.5)) throw new Error("Recovery starting pose changed. Review a new recovery route.");
          await serialDelay(1000);
          if (arm.stopped) throw new Error("Movement stopped. Review the arm pose.");
          arm.current = await arm.bus.positions();
          if (arm.stopped) throw new Error("Movement stopped. Review the arm pose.");
          arm.validatePositions(arm.current);
          if (SERIAL_JOINTS.some(key => Math.abs(arm.current[key] - expected[key]) * arm.scale(key) > 0.5)) throw new Error("Recovery starting pose changed. Review a new recovery route.");
          // Keep the reviewed intermediate pose as the reference, including
          // inactive joints that have not yet returned to saved rest.
          await arm.moveTo(joint, raw_target, expected, {tolerance: 0.5, stationary_raw: {...expected}, bench_step:step, bench_config:reviewed.identity});
          expected[joint] = raw_target;
        }
        arm.current = await arm.bus.positions();
        arm.validatePositions(arm.current);
        arm.initial = arm.current;
        if (!arm.atRest()) throw new Error("The live pose is outside the saved rest tolerance.");
        return arm.snapshot();
      }
      case "arm-jog": {
        ensureBaseStoppedForArmMove();
        if (data.confirmed !== true) throw new Error("Confirm live USB keyboard control before moving the arm.");
        if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(other => other.moving)) {
          throw new Error("Finish or stop the active movement before using keyboard arm control.");
        }
        if (arm.tuningUnsafe) throw new Error("Review unsafe motor settings before moving the arm.");
        if (!arm.holding || arm.holdUnverified) {
          throw new Error("Verify holding torque in Prepare before using keyboard arm control.");
        }
        arm.bench.requireMatch();
        const joint = data.joint;
        if (!SERIAL_JOINTS.includes(joint)) throw new Error("Choose a valid arm joint.");
        const deltaUnits = data.delta_units;
        if (!Number.isFinite(deltaUnits) || deltaUnits === 0 || Math.abs(deltaUnits) > 3.0 + 1e-9) {
          throw new Error("Keyboard arm step must be a non-zero number within ±3° / ±3%.");
        }
        if (motionRequest?.stopRequested || data.intent_stop_revision !== stopRevision) {
          throw new Error("Keyboard arm movement stopped.");
        }
        const actual = await readArmConfig(arm.bus);
        arm.bench.checkCalibration(actual.calibration);
        if (SERIAL_JOINTS.some(j => actual.motors[j].active_cap === 0 || actual.motors[j].power_on_cap === 0)) {
          throw new Error("A motor output cap is zero. Open Motor tuning and arm profile before moving the arm.");
        }
        arm.current = await arm.bus.positions();
        arm.pushTelemetrySamples?.(SERIAL_JOINTS);
        arm.validatePositions(arm.current);
        if (motionRequest?.stopRequested || data.intent_stop_revision !== stopRevision) {
          throw new Error("Keyboard arm movement stopped.");
        }
        const sign = arm.directions[joint] === -1 ? -1 : 1;
        const scale = arm.scale(joint);
        const signedUnits = deltaUnits * sign;
        const maxRawStep = Math.floor((3.0 + 1e-9) / scale);
        if (maxRawStep < 1) {
          return detached({arm: arm.snapshot(), arms: snapshots(), clamped: true, boundary_code: "STEP_TOO_COARSE",
            reason: `${JOINTS[joint]} calibration is too coarse for bounded ≤3 unit keyboard steps.`});
        }
        const rawMag = Math.max(1, Math.min(Math.round(Math.abs(signedUnits) / scale), maxRawStep));
        const rawStep = Math.sign(signedUnits) * rawMag;
        const {range_min, range_max} = arm.calibration[joint];
        const margin = Math.max(1, Math.floor(5 / scale));
        const safeMin = Math.min(range_max, range_min + margin);
        const safeMax = Math.max(range_min, range_max - margin);
        let rawTarget;
        if (rawStep > 0) {
          if (arm.current[joint] >= safeMax) {
            return detached({arm: arm.snapshot(), arms: snapshots(), clamped: true, boundary_code: "SAFE_LIMIT_CLAMPED",
              reason: `${JOINTS[joint]} reached its safe calibrated upper limit.`});
          }
          rawTarget = Math.min(safeMax, arm.current[joint] + rawStep);
        } else {
          if (arm.current[joint] <= safeMin) {
            return detached({arm: arm.snapshot(), arms: snapshots(), clamped: true, boundary_code: "SAFE_LIMIT_CLAMPED",
              reason: `${JOINTS[joint]} reached its safe calibrated lower limit.`});
          }
          rawTarget = Math.max(safeMin, arm.current[joint] + rawStep);
        }
        if (rawTarget === arm.current[joint]) {
          return detached({arm: arm.snapshot(), arms: snapshots(), clamped: true, boundary_code: "SAFE_LIMIT_CLAMPED",
            reason: `${JOINTS[joint]} reached its safe calibrated limit.`});
        }
        const clamped = rawTarget !== arm.current[joint] + rawStep;
        const expected = {};
        for (const j of SERIAL_JOINTS) {
          const w = arm.watches?.[j];
          const bt = w?.state === "armed" ? (w.band_ticks ?? (typeof droopBandTicks === "function" ? droopBandTicks(j) : 0)) : 0;
          if (w?.state === "armed" && Number.isInteger(w.target_raw) && Math.abs(arm.current[j] - w.target_raw) <= bt) {
            expected[j] = w.target_raw;
          } else {
            expected[j] = arm.current[j];
          }
        }
        preview = offer = verificationOffer = openOffer = undefined;
        arm.stopped = false;
        const identity = arm.bench.configIdentity(actual);
        const droopBands = typeof DROOP_BAND_DEG !== "undefined" ? DROOP_BAND_DEG : undefined;
        let reading;
        try {
          reading = await arm.moveTo(joint, rawTarget, expected, {
            continuous: true, jog: true, hold_ms: 0, tolerance: 0.5,
            bench_config: identity, droop_bands: droopBands,
          });
        } catch (err) {
          if (err && err.code !== "JOINT_OUT_OF_RANGE" && !err.range_fault &&
              /^(?:Unproved bench step|[a-z_]+: movement corridor outside raw calibration)/.test(String(err.message ?? ""))) {
            err.soft_boundary = true;
          }
          throw err;
        }
        arm.initial = {...arm.current};
        return detached({arm: arm.snapshot(), arms: snapshots(), reading, clamped});
      }
      default:
        throw new Error("Use the local bridge for this arm setup operation.");
    }
  }

  async function request(action, data = {}) {
    const requestedStopRevision = stopRevision;
    const requestedBaseStopRevision = baseStopRevision;
    const requestedBenchArm = followers.get(data.label);
    const requestedOpenRevision = openRevisions[data.label] ?? 0;
    const requestedSetupRevision = verificationRevisions[data.label] ?? 0;
    if (code) {
      if (action.startsWith("lekiwi-")) throw new Error("LeKiwi mode requires a direct USB connection. Disconnect the legacy bridge first.");
      if (action === "arm-jog") throw new Error("Keyboard arm control requires a direct USB connection. Disconnect the legacy bridge first.");
      if (action.startsWith("bench-map-") || action.startsWith("verification-") || action === "hold-pose" || action === "midpoint-reference" || action === "release-torque" || action === "read-torque" || action.startsWith("open-pose-")) throw new Error("Setup and test requires a direct USB connection. Disconnect the legacy bridge first.");
      if (action === "compile") {
        const route = await hostedPython.parse(data.source);
        if (route.steps.some(step => step.actions || step.follower)) {
          throw new Error("For simultaneous moves, disconnect the bridge and reconnect the calibrated arm by USB.");
        }
      }
      if (action === "export-lerobot") return {code: await hostedPython.exportFunction(data.source)};
      return bridge(action, data);
    }
    if (action === "bench-map-status") return benchStatus(data.label);
    if (action === "bench-map-cancel") return benchAction(action, data, {});
    if (action === "verification-status") return verificationStatus(data.label);
    if (action === "open-pose-status") return openPoseStatus(data.label);
    if (action === "open-pose-cancel") {
      if (openRun?.label === data.label) return {cancelled: false, reason: "Use Stop for an active movement."};
      openRevisions[data.label] = (openRevisions[data.label] ?? 0) + 1;
      if (openOffer?.label === data.label) openOffer = undefined;
      return {cancelled: true};
    }
    if (action === "lekiwi-build-get") {
      const validation = lekiwiBuildCheck();
      return detached({build: validation.build, validation});
    }
    if (action === "lekiwi-base-status") {
      const validation = lekiwiBuildCheck();
      return detached({base: lekiwiBase?.snapshot() ?? null, build: validation.build, validation});
    }
    if (action === "lekiwi-base-stop") {
      baseStopRevision++;
      await stopBaseSafe(data.reason ?? "stop");
      return detached({base: lekiwiBase?.snapshot() ?? null});
    }
    if (action === "stop") {
      stopRevision++;
      baseStopRevision++;
      openOffer = offer = preview = undefined;
      if (!verificationRun) verificationOffer = undefined;
      for (const label of ["A", "B"]) openRevisions[label] = (openRevisions[label] ?? 0) + 1;
      if (motionRequest) motionRequest.stopRequested = true;
      stopFollowers();
      const baseStopPromise = lekiwiBase ? stopBaseSafe("stop") : null;
      const hasArmed = [...followers.values()].some(arm => arm.hasArmedWatches?.());
      if (busy && (busyAction === "move" || busyAction === "arm-jog" || busyAction === "stop" || hasArmed)) {
        if (busyAction !== "stop") pendingStopRelease = true;
        const alerts = await busyPromise;
        if (baseStopPromise) await baseStopPromise;
        return {arms: snapshots(), alerts: alerts ?? [], drained: true, ...(lekiwiBase ? {base: lekiwiBase.snapshot()} : {})};
      } else if (busy && busyAction === "open-pose-run") {
        pendingStopRelease = true;
        return {arms: snapshots(), alerts: [], drained: false, ...(lekiwiBase ? {base: lekiwiBase.snapshot()} : {})};
      }
      if (baseStopPromise) await baseStopPromise;
      if (!busy && hasArmed) {
        acquireBusy("stop");
        let alerts = [];
        try {
          if (scan) await scan.catch(() => {});
          alerts = await drainArmedStopReleases();
        } finally {
          await releaseBusy(alerts);
        }
        return {arms: snapshots(), alerts, drained: true, ...(lekiwiBase ? {base: lekiwiBase.snapshot()} : {})};
      }
      return {arms: snapshots(), alerts: [], drained: true, ...(lekiwiBase ? {base: lekiwiBase.snapshot()} : {})};
    }
    if (action === "telemetry") {
      let alerts = [];
      const readings = live => ({
        arm: follower?.snapshot(), arms: snapshots(), live, alerts,
        active: Object.fromEntries([...followers].map(([label, arm]) => [label, arm.activeJoints ?? []])),
        ...(lekiwiBase ? {base: lekiwiBase.snapshot()} : {}),
      });
      if (!followers.size) return readings(false);
      if (busy) return readings([...followers.values()].some(arm => arm.moving));
      if (scan) return readings(false);
      try {
        const pollAlerts = [];
        const results = await (scan = Promise.allSettled([...followers.values()].map(async arm => {
          if (arm.hasArmedWatches?.()) {
            let scanErr = null;
            try {
              arm.current = await arm.bus.positions({allowFaults: true});
              arm.pushTelemetrySamples?.(SERIAL_JOINTS);
            } catch (err) {
              scanErr = err;
              if (arm.bus.feedback) arm.pushTelemetrySamples?.(Object.keys(arm.bus.feedback));
            }
            const res = await arm.releaseOrAlert("poll", {scanError: scanErr});
            if (res?.alert) pollAlerts.push({label: arm.label, ...res.alert});
            if (scanErr) throw scanErr;
            return;
          }
          arm.current = await arm.bus.positions();
          arm.pushTelemetrySamples?.(SERIAL_JOINTS);
          arm.validatePositions(arm.current);
        })));
        alerts = pollAlerts;
        return readings(results.every(result => result.status === "fulfilled"));
      } finally {
        scan = undefined;
      }
    }
    if (action === "cal-status" && busy) return calibrationStatus;
    if (calibrationRead && ["cal-next", "cal-cancel"].includes(action)) await calibrationRead;
    // A manual alignment read owns the same serial gate. A button action waits
    // for that read to finish, then performs its own normal fresh preflight.
    if (referenceRead && action !== "midpoint-reference") await referenceRead.catch(() => {});
    if (["verification-run", "hold-pose", "return-rest", "deploy", "move", "arm-jog", "open-pose-run", "open-pose-prepare", "release-torque"].includes(action) && requestedStopRevision !== stopRevision) {
      throw new Error("Movement stopped while waiting for USB. Review the arm before requesting another move.");
    }
    if (action.startsWith("open-pose-") && requestedOpenRevision !== (openRevisions[data.label] ?? 0)) throw new Error("The open-pose operation was cancelled. Preview again.");
    if (busy) throw new Error("The USB connection is busy. Try again.");
    acquireBusy(action);
    // Capture cancellation before scan/configuration/pose reads can yield. Only an
    // authorized request can clear a previous latch, never its own cancellation.
    if (["verification-run", "hold-pose", "return-rest", "open-pose-run", "arm-jog"].includes(action)) {
      motionRequest = {label: data.label, stopRequested: false};
      if (action === "verification-run") verificationRun = motionRequest;
      if (action === "open-pose-run") openRun = motionRequest;
    }
    if (["config-save", "config-apply", "config-import", "profile-save", "profile-remove", "save-rest", "cal-start", "cal-apply", "cal-save", "cal-archive", "disconnect"].includes(action)) {
      verificationOffer = openOffer = undefined;
      for (const label of data.label ? [data.label] : ["A", "B"]) {
        delete verifiedSession[label];
        verificationRevisions[label] = (verificationRevisions[label] ?? 0) + 1;
        openRevisions[label] = (openRevisions[label] ?? 0) + 1;
      }
    }
    let result;
    try {
      if (scan) await scan.catch(() => {});
      if (action.startsWith("open-pose-") && (requestedStopRevision !== stopRevision || requestedOpenRevision !== (openRevisions[data.label] ?? 0))) {
        throw new Error("The open-pose operation was stopped or cancelled while waiting for USB. Preview again.");
      }
      if (action === "release-torque" && (requestedStopRevision !== stopRevision || requestedSetupRevision !== (verificationRevisions[data.label] ?? 0))) throw new Error("Release torque was stopped or setup changed. Support the arm and review release again.");
      if (["deploy","move","arm-jog","prepare-rest","verification-prepare","compile"].includes(action) && requestedStopRevision !== stopRevision)
        throw new Error("Operation stopped while waiting for USB.");
      if (action.startsWith("bench-map-") && (requestedStopRevision !== stopRevision || requestedBenchArm !== followers.get(data.label))) throw new Error("Capture stopped or the arm changed while waiting for USB.");
      if (action === "lekiwi-base-poll") {
        if (!lekiwiBase) { result = {base: null}; return result; }
        if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(a => a.moving)) {
          result = detached({base: lekiwiBase.snapshot()});
          return result;
        }
        result = detached({base: await lekiwiBase.pollTelemetry()});
        return result;
      }
      if (action === "lekiwi-build-save" || action === "lekiwi-build-reset") {
        const nextBuild = action === "lekiwi-build-reset" ? defaultLeKiwiBuild() : normalizeLeKiwiBuild(data.build);
        const validation = lekiwiBuildCheck(nextBuild);
        const armA = followers.get("A");
        const liveHardware = Boolean(lekiwiBase || armA?.healthProfile);
        if (liveHardware) {
          if (!validation.valid) {
            throw new Error(validation.errors[0]?.message ?? "Disconnect hardware before saving an invalid LeKiwi build.");
          }
          const prev = stored.lekiwi_build;
          const topologyChanged = action === "lekiwi-build-reset" || prev?.connection?.topology !== nextBuild.connection.topology;
          const idsChanged = JSON.stringify(prev?.chassis?.wheel_ids) !== JSON.stringify(nextBuild.chassis.wheel_ids);
          const dirsChanged = JSON.stringify(prev?.chassis?.wheel_directions) !== JSON.stringify(nextBuild.chassis.wheel_directions);
          const railChanged = ["nominal_v", "idle_min_v", "load_min_v", "max_v", "hot_c"].some(k =>
            prev?.arm?.[k] !== nextBuild.arm[k] || prev?.chassis?.[k] !== nextBuild.chassis[k]);
          if (topologyChanged || idsChanged || dirsChanged || railChanged) {
            throw new Error("Disconnect the arm and LeKiwi base before changing voltages, topology, wheel IDs, or wheel directions.");
          }
          if (lekiwiBase?.driving) {
            const kinChanged = ["wheel_radius_mm", "base_radius_mm", "max_wheel_raw", "max_linear_mps", "max_angular_degps"].some(k =>
              prev?.chassis?.[k] !== nextBuild.chassis[k]) || prev?.connection?.watchdog_ms !== nextBuild.connection.watchdog_ms;
            if (kinChanged) {
              throw new Error("Stop the LeKiwi base before changing chassis kinematics, speed limits, or watchdog timeout.");
            }
          }
        }
        if (data.require_valid && !validation.valid) {
          throw new Error(validation.errors[0]?.message ?? "Fix LeKiwi build validation errors before saving.");
        }
        await save(setup => { setup.lekiwi_build = nextBuild; });
        stored.lekiwi_build = nextBuild;
        if (lekiwiBase && validation.valid) lekiwiBase.build = detached(nextBuild);
        if (armA && armA.healthProfile && validation.valid && typeof leKiwiArmHealthProfile === "function") {
          armA.healthProfile = leKiwiArmHealthProfile(nextBuild);
        }
        result = detached({build: nextBuild, validation, ...settings()});
        return result;
      }
      if (action === "lekiwi-base-connect") {
        if (lekiwiBase) throw new Error("Disconnect the LeKiwi base before connecting again.");
        if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(a => a.moving)) {
          throw new Error("Finish the active arm operation before connecting the LeKiwi base.");
        }
        const validation = lekiwiBuildCheck();
        if (!validation.valid) {
          throw new Error(validation.errors[0]?.message ?? "Fix LeKiwi build electrical/ID errors before connecting.");
        }
        const standalone = data.standalone === true;
        const topology = validation.build.connection.topology;
        if (topology === "single_usb") {
          if (standalone && followers.get("A")) {
            throw new Error("Disconnect Arm A before connecting the chassis standalone, or use Arm + Chassis / Dual direct USB.");
          }
          if (!standalone && !followers.get("A")) {
            throw new Error("Connect Arm A first when using Single shared USB, or switch to Chassis only to test the base standalone.");
          }
        }
        const sharedBus = topology === "single_usb" && !standalone;
        let bus;
        if (sharedBus) {
          bus = followers.get("A").bus;
        } else {
          const port = await chooseUSB();
          if ([...followers.values()].some(a => a.bus.port === port)) {
            throw new Error("This adapter is already connected to an arm. Choose the separate 12 V / chassis USB adapter.");
          }
          bus = await ServoSerial.open(port);
        }
        const candidate = new BrowserBase(bus, validation.build, {
          sharedBus,
          canDrive: () => (!busy || busyAction === "lekiwi-base-drive" || busyAction === "lekiwi-base-jog-wheel") && !replay && !calibrationSession && !verificationRun && !openRun && ![...followers.values()].some(a => a.moving),
        });
        try {
          const status = await candidate.inspect();
          lekiwiBase = candidate;
          result = detached({base: status, validation});
          return result;
        } catch (error) {
          if (!sharedBus) await bus.close().catch(() => {});
          throw error;
        }
      }
      if (action === "lekiwi-base-configure-mode") {
        if (!lekiwiBase) throw new Error("Connect the LeKiwi base first.");
        result = detached({base: await lekiwiBase.configureVelocityMode({confirmed: data.confirmed === true})});
        return result;
      }
      if (action === "lekiwi-base-drive") {
        if (!lekiwiBase) throw new Error("Connect the LeKiwi base first.");
        if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(a => a.moving)) {
          throw new Error("Stop arm movement before driving the LeKiwi base.");
        }
        result = detached(await lekiwiBase.drive(data, {isStale: () => baseStopRevision !== requestedBaseStopRevision}));
        return result;
      }
      if (action === "lekiwi-base-jog-wheel") {
        if (!lekiwiBase) throw new Error("Connect the LeKiwi base first.");
        if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(a => a.moving)) {
          throw new Error("Stop arm movement before testing a LeKiwi wheel.");
        }
        result = detached(await lekiwiBase.jogWheel(data, {isStale: () => baseStopRevision !== requestedBaseStopRevision}));
        return result;
      }
      if (action === "lekiwi-base-release-torque") {
        if (!lekiwiBase) throw new Error("Connect the LeKiwi base first.");
        if (data.confirmed !== true) throw new Error("Confirm releasing wheel torque first.");
        result = detached({base: await lekiwiBase.releaseTorque()});
        return result;
      }
      if (action === "lekiwi-base-disconnect") {
        if (lekiwiBase) {
          const active = lekiwiBase;
          lekiwiBase = null;
          await active.disconnect();
        }
        result = {base: null};
        return result;
      }
      if (action === "lekiwi-bus-scan") {
        if (lekiwiBase) throw new Error("Disconnect the LeKiwi base before scanning for wheel motors.");
        if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(a => a.moving)) {
          throw new Error("Finish the active arm operation before scanning for wheel motors.");
        }
        const port = await chooseUSB();
        if ([...followers.values()].some(a => a.bus.port === port)) {
          throw new Error("This adapter is already connected to an arm. Choose the separate chassis USB adapter.");
        }
        const bus = await ServoSerial.open(port);
        try {
          const savedIds = Object.values(lekiwiBuildCheck().build.chassis.wheel_ids ?? {});
          const draftIds = Array.isArray(data.extra_ids) ? data.extra_ids : [];
          const extraIds = [...new Set([...savedIds, ...draftIds].filter(id => Number.isInteger(id) && id >= 1 && id <= 253))];
          result = detached(await scanLeKiwiBus(bus, {maxId: 20, extraIds}));
          return result;
        } finally {
          await bus.close().catch(() => {});
        }
      }
      if (action === "lekiwi-wheel-provision") {
        if (lekiwiBase) throw new Error("Disconnect the LeKiwi base before setting wheel motor IDs.");
        if (replay || calibrationSession || verificationRun || openRun || [...followers.values()].some(a => a.moving)) {
          throw new Error("Finish the active arm operation before setting wheel motor IDs.");
        }
        if (data.confirmed !== true) {
          throw new Error("Confirm only one wheel motor is plugged in before setting its ID.");
        }
        if (!["left", "back", "right"].includes(data.wheel)) {
          throw new Error("Choose left, back, or right wheel.");
        }
        if (data.build?.chassis) {
          for (const k of ["idle_min_v", "max_v"]) {
            const rawV = data.build.chassis[k];
            if (rawV !== undefined && (rawV === "" || rawV === null || !Number.isFinite(Number(rawV)))) {
              throw new Error("Chassis voltage bounds must be valid numbers between 4.5 V and 16 V.");
            }
          }
        }
        const check = lekiwiBuildCheck(data.build ? normalizeLeKiwiBuild(data.build) : undefined);
        const blockingCodes = new Set(["CHASSIS_VOLTAGE_INVALID", "INVALID_WHEEL_ID", "DUPLICATE_WHEEL_IDS", "SINGLE_BUS_ID_COLLISION"]);
        const blockingErr = check.errors.find(e => blockingCodes.has(e.code));
        if (blockingErr) throw new Error(blockingErr.message);
        const targetBuild = check.build;
        const targetId = targetBuild.chassis.wheel_ids[data.wheel];
        if (!Number.isInteger(targetId) || targetId < 1 || targetId > 253) {
          throw new Error(`Invalid target ID for ${data.wheel} wheel. Choose an integer from 1 to 253.`);
        }
        if (!Number.isFinite(targetBuild.chassis.idle_min_v) || !Number.isFinite(targetBuild.chassis.max_v) ||
            targetBuild.chassis.idle_min_v < 4.5 || targetBuild.chassis.max_v > 16 ||
            targetBuild.chassis.idle_min_v >= targetBuild.chassis.max_v) {
          throw new Error("Chassis voltage bounds must satisfy 4.5 V <= idle min < max safe <= 16 V.");
        }
        const port = await chooseUSB();
        if ([...followers.values()].some(a => a.bus.port === port)) {
          throw new Error("This adapter is already connected to an arm. Choose the separate chassis USB adapter.");
        }
        const bus = await ServoSerial.open(port);
        try {
          const provisioned = await provisionLeKiwiWheelServo(bus, targetBuild, {wheel: data.wheel, confirmed: true});
          result = detached({provisioned});
          return result;
        } finally {
          await bus.close().catch(() => {});
        }
      }
      const operation = dispatch(action, action.startsWith("bench-map-") ? {...data, bench_intent:{stop:requestedStopRevision,arm:requestedBenchArm}} : action === "release-torque" ? {...data, intent_stop_revision: requestedStopRevision, intent_setup_revision: requestedSetupRevision} : action === "arm-jog" ? {...data, intent_stop_revision: requestedStopRevision} : data);
      if (action === "cal-status") calibrationRead = operation;
      if (action === "midpoint-reference") referenceRead = operation;
      result = await operation;
    }
    finally {
      if (action === "cal-status") calibrationRead = undefined;
      if (action === "midpoint-reference") referenceRead = undefined;
      if (action === "verification-run") verificationRun = undefined;
      if (action === "open-pose-run") openRun = undefined;
      motionRequest = undefined;
      const drainAlerts = await releaseBusy();
      if (action === "open-pose-run" && result) {
        const liveArm = followers.get(data.label)?.snapshot();
        if (liveArm) result.arm = liveArm;
        if (drainAlerts?.length) result.alerts = drainAlerts;
      }
    }
    return result;
  }

  if (typeof document !== "undefined" && typeof document.addEventListener === "function") {
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) {
        if (lekiwiBase) baseStopRevision++;
        if ([...followers.values()].some(arm => arm.moving || arm.hasArmedWatches?.()) || lekiwiBase?.connected) {
          request("stop", {reason: "tab_hidden"}).catch(() => {});
        }
      }
    });
  }

  return {
    get mode() { return code ? "bridge" : followers.size ? "usb" : null; },
    supportsUSB: "serial" in navigator,
    selectUSB,
    async pair(pairingCode, expectedLabel) {
      if (followers.size || code || !pairingCode) throw new Error("Enter the bridge’s pairing code with USB disconnected.");
      code = pairingCode;
      try {
        const session = await bridge("session");
        if (expectedLabel && session.arm && session.arm.label !== expectedLabel) {
          throw new Error("Select follower A in the legacy Studio before pairing in single-follower mode.");
        }
        await bridge("settings");
        return session;
      } catch (error) {
        code = undefined;
        throw error;
      }
    },
    request,
    connectUSB,
  };
})();
