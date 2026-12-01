"use strict";

function verificationConfiguration(input) {
  // Reports can contain historical configuration snapshots. Never validate or copy
  // that history into the next verification configuration.
  const core = {...input};
  delete core.verification;
  const configuration = validateArmConfig(core);
  if (!configuration.rest_raw) throw new Error("Save a complete rest pose before verification.");
  return configuration;
}

function verificationGeometry(configuration, joint) {
  const cal = configuration.calibration[joint];
  const scale = joint === "gripper" ? 100 / (cal.range_max - cal.range_min) : TICK_DEGREES;
  const origin = joint === "gripper" ? cal.range_min : (cal.range_min + cal.range_max) / 2;
  return {scale, origin, units: raw => (raw - origin) * scale};
}

function defaultVerificationSettings(input) {
  const configuration = verificationConfiguration(input), limits = {};
  for (const joint of SERIAL_JOINTS) {
    const cal = configuration.calibration[joint], {units} = verificationGeometry(configuration, joint);
    const rest = units(configuration.rest_raw[joint]);
    limits[joint] = [Math.max(units(cal.range_min), rest - 3), Math.min(units(cal.range_max), rest + 3)];
  }
  return {schema_version: 1, joints: [...SERIAL_JOINTS], limits, amplitude: 3, tolerance: 0.5,
    hold_ms: 500, step_size: 3, endpoint_inset: 0.5};
}

function validateVerificationSettings(input, suppliedConfiguration) {
  const configuration = verificationConfiguration(suppliedConfiguration);
  if (!input || input.schema_version !== 1 || !Array.isArray(input.joints) || !input.joints.length ||
      new Set(input.joints).size !== input.joints.length || input.joints.some(joint => !SERIAL_JOINTS.includes(joint))) {
    throw new Error("Select at least one unique supported joint for verification.");
  }
  const result = {schema_version: 1, joints: [...input.joints], limits: {}};
  for (const [key, min, max] of [["amplitude", 0.1, 10], ["tolerance", 0.1, 5],
    ["hold_ms", 500, 5000], ["step_size", 0.1, 5], ["endpoint_inset", 0, 10]]) {
    const value = input[key];
    if (!Number.isFinite(value) || value < min || value > max || (key === "hold_ms" && !Number.isInteger(value))) {
      throw new Error(`${key} must be between ${min} and ${max}.`);
    }
    result[key] = value;
  }
  for (const joint of result.joints) {
    const limits = input.limits?.[joint], cal = configuration.calibration[joint];
    const {units} = verificationGeometry(configuration, joint), rest = units(configuration.rest_raw[joint]);
    if (!Array.isArray(limits) || limits.length !== 2 || !limits.every(Number.isFinite) || limits[0] >= limits[1] ||
        limits[0] < units(cal.range_min) || limits[1] > units(cal.range_max) || rest < limits[0] || rest > limits[1]) {
      throw new Error(`${joint}: working limits must include rest and lie inside calibration.`);
    }
    result.limits[joint] = [...limits];
  }
  return result;
}

function verificationCanonical(value) {
  if (Array.isArray(value)) return value.map(verificationCanonical);
  if (value && typeof value === "object") return Object.fromEntries(Object.keys(value).sort().map(key => [key, verificationCanonical(value[key])]));
  return value;
}

function verificationFingerprint(input, profileId) {
  const configuration = verificationConfiguration(input);
  return JSON.stringify(verificationCanonical({profileId: profileId ?? null, calibration: configuration.calibration,
    motors: configuration.motors, rest_raw: configuration.rest_raw,
    directions: configuration.directions ?? Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, 1]))}));
}

function buildVerificationPlan(input, suppliedSettings) {
  const configuration = verificationConfiguration(input), settings = validateVerificationSettings(suppliedSettings, configuration);
  const steps = [];
  let excursion = 0;
  for (const joint of settings.joints) {
    const {scale, origin, units} = verificationGeometry(configuration, joint), rest = configuration.rest_raw[joint];
    const restUnits = units(rest), [lower, upper] = settings.limits[joint];
    // Round toward the inside of the working limits, without moving the limits themselves.
    const minRaw = Math.ceil(origin + lower / scale - 1e-9), maxRaw = Math.floor(origin + upper / scale + 1e-9);
    const bounded = value => Math.max(minRaw, Math.min(maxRaw, Math.round(origin + value / scale)));
    const low = Math.min(restUnits, lower + settings.endpoint_inset), high = Math.max(restUnits, upper - settings.endpoint_inset);
    const endpoints = [bounded(low), bounded(high)];
    const small = [bounded(Math.max(low, restUnits - settings.amplitude)), bounded(Math.min(high, restUnits + settings.amplitude))];
    const middle = endpoints.map(raw => Math.round((rest + raw) / 2));
    const seen = new Set([rest]);
    const maxTicks = Math.floor(settings.step_size / scale + 1e-9);
    if (maxTicks < 1) throw new Error(`${joint}: step size is smaller than one encoder tick.`);
    for (const target of [...small, ...middle, ...endpoints]) {
      if (seen.has(target)) continue;
      seen.add(target);
      const id = excursion++;
      const append = (start, end, phase) => {
        let raw = start;
        while (raw !== end) {
          raw += Math.sign(end - raw) * Math.min(maxTicks, Math.abs(end - raw));
          steps.push({joint, raw_target: raw, target: units(raw), phase, excursion_id: id,
            return_boundary: phase === "return" && raw === rest});
          if (steps.length > 2048) throw new Error("Verification plan exceeds 2048 steps. Reduce limits or increase step size.");
        }
      };
      append(rest, target, "excursion");
      append(target, rest, "return");
    }
  }
  if (!steps.length) throw new Error("The working limits and inset leave no test movement.");
  return {schema_version: 1, settings, steps, total_count: steps.length, limits: settings.limits};
}

async function runVerificationPlan({arm, configuration: input, settings: suppliedSettings, plan: suppliedPlan, benchConfig,
  stopped = () => false, onWarning = () => {}, onProgress = () => {},
  delay = ms => new Promise(resolve => setTimeout(resolve, ms)), now = () => Date.now()}) {
  // Session-specific physical match is only meaningful on the connected controller.
  const copy = value => JSON.parse(JSON.stringify(value,(key,v)=>key === "model_match" ? undefined : v));
  const configuration = verificationConfiguration(input), settings = validateVerificationSettings(suppliedSettings, configuration);
  const plan = buildVerificationPlan(configuration, settings);
  if (JSON.stringify(verificationCanonical(plan)) !== JSON.stringify(verificationCanonical(suppliedPlan))) throw new Error("Preview the current verification plan before running.");
  const report = {schema_version: 1, algorithm_version: "first-use-v1", configuration: copy(configuration), settings: copy(settings),
    plan: copy(plan), started_at: now(), ended_at: null, outcome: "failed", steps: [], failed_step: null,
    unrun_count: plan.total_count, final_pose: null, at_rest: false};
  const recordRangeFault = error => {
    for (let depth = 0; error && depth < 8; depth++, error = error.cause) {
      if (error.code === "JOINT_OUT_OF_RANGE" && error.range_fault) {
        report.range_fault ??= copy(error.range_fault);
        return;
      }
    }
  };
  const isStopped = () => stopped() || arm.stopped;
  const readPose = async () => {
    const pose = await arm.bus.positions();
    if (SERIAL_JOINTS.some(joint => !Number.isInteger(pose?.[joint]))) throw new Error("Incomplete encoder pose.");
    arm.current = {...pose};
    arm.validatePositions(pose);
    return {...pose};
  };
  const errors = (pose, targets) => Object.fromEntries(Object.keys(pose).map(joint =>
    [joint, Math.abs(pose[joint] - targets[joint]) * arm.scale(joint)]));
  const atRest = pose => Object.values(errors(pose, configuration.rest_raw)).every(error => error <= settings.tolerance);
  const requireRest = pose => { if (!atRest(pose)) throw new Error("All six joints must be within the verification tolerance of saved rest."); };
  let active;
  try {
    if (SERIAL_JOINTS.some(joint => arm.rest[joint] !== configuration.rest_raw[joint])) throw new Error("The live saved rest differs from the reviewed configuration.");
    for (const joint of SERIAL_JOINTS) {
      if (arm.calibration && Object.keys(configuration.calibration[joint]).some(key =>
          arm.calibration[joint]?.[key] !== configuration.calibration[joint][key])) {
        throw new Error("The live calibration differs from the reviewed configuration.");
      }
      if (arm.directions && arm.directions[joint] !== (configuration.directions?.[joint] ?? 1)) {
        throw new Error("The live direction differs from the reviewed configuration.");
      }
    }
    let pose = await readPose();
    if (isStopped()) { report.outcome = "stopped"; return report; }
    requireRest(pose);
    let previousTargets = {...configuration.rest_raw};
    for (let index = 0; index < plan.steps.length; index++) {
      if (isStopped()) { report.outcome = "stopped"; break; }
      const step = plan.steps[index];
      if (index === 0 || step.excursion_id !== plan.steps[index - 1].excursion_id) {
        pose = await readPose();
        if (isStopped()) { report.outcome = "stopped"; break; }
        requireRest(pose);
      }
      await onWarning(copy(step), index);
      if (isStopped()) { report.outcome = "stopped"; break; }
      await delay(1000);
      if (isStopped()) { report.outcome = "stopped"; break; }
      // Fresh positions must remain continuous with the last verified target;
      // adopting an arbitrary new start could silently enlarge a reviewed step.
      pose = await readPose();
      if (isStopped()) { report.outcome = "stopped"; break; }
      if (index === 0 || step.excursion_id !== plan.steps[index - 1].excursion_id) requireRest(pose);
      if (SERIAL_JOINTS.some(joint => joint !== step.joint &&
          Math.abs(pose[joint] - configuration.rest_raw[joint]) * arm.scale(joint) > settings.tolerance)) {
        throw new Error("A stationary joint left saved rest during the warning.");
      }
      const {scale} = verificationGeometry(configuration, step.joint);
      const startError = Math.abs(pose[step.joint] - previousTargets[step.joint]) * scale;
      const reviewedDelta = Math.abs(step.raw_target - previousTargets[step.joint]) * scale;
      const measuredDelta = Math.abs(step.raw_target - pose[step.joint]) * scale;
      // Targets are already quantized to encoder ticks. Only the explicitly
      // reviewed target tolerance may enlarge the measured-to-command distance;
      // no extra tick or accumulated per-step drift allowance is added.
      if (startError > settings.tolerance + 1e-9 ||
          measuredDelta > Math.min(reviewedDelta, settings.step_size) + settings.tolerance + 1e-9) {
        throw new Error("Active joint continuity would enlarge the reviewed verification step.");
      }
      if (isStopped()) { report.outcome = "stopped"; break; }
      active = {index, ...copy(step), started_at: now(), expected_raw: {...pose}, outcome: "failed"};
      report.steps.push(active);
      await arm.moveTogether({[step.joint]: step.raw_target}, pose, {tolerance: settings.tolerance, hold_ms: settings.hold_ms, bench_config:benchConfig, stationary_raw: {...configuration.rest_raw}});
      pose = await readPose();
      active.measured_raw = pose;
      active.errors = errors(pose, {...configuration.rest_raw, [step.joint]: step.raw_target});
      if (Object.values(active.errors).some(error => error > settings.tolerance)) throw new Error("A joint did not reach or maintain its reviewed target.");
      if (step.return_boundary) requireRest(pose);
      active.snapshot = copy(arm.snapshot());
      active.ended_at = now();
      active.outcome = "completed";
      previousTargets = {...configuration.rest_raw, [step.joint]: step.raw_target};
      await onProgress(copy(active), index);
      active = undefined;
    }
    if (report.steps.length === plan.total_count && report.steps.every(step => step.outcome === "completed")) report.outcome = "completed";
  } catch (error) {
    recordRangeFault(error);
    report.error = String(error.message ?? error);
    report.outcome = stopped() ? "stopped" : "failed";
    if (active) {
      report.failed_step = active.index;
      active.error = report.error;
      active.ended_at = now();
      if (error.incomplete_scan) arm.recordMotionFailure(error, {[active.joint]:active.raw_target});
      const failure = arm.motionFailure;
      active.measured_raw = copy(failure?.actual_raw ?? arm.current);
      if (failure) active.measurement_source = failure.measurement_source;
      active.errors = errors(active.measured_raw, {...configuration.rest_raw, [active.joint]: active.raw_target});
      active.snapshot = copy(arm.snapshot());
    }
  } finally {
    try {
      report.final_pose = await readPose();
      report.at_rest = atRest(report.final_pose);
      report.final_snapshot = copy(arm.snapshot());
      if (report.outcome === "completed") {
        if (isStopped()) report.outcome = "stopped";
        else if (!report.at_rest) {
          report.outcome = "failed";
          report.error = "Final all-six encoder check found the arm outside saved-rest tolerance.";
        }
      }
    } catch (error) {
      recordRangeFault(error);
      report.final_read_error = String(error.message ?? error);
      if (report.outcome === "completed") { report.outcome = "failed"; report.error = report.final_read_error; }
    }
    report.ended_at = now();
    report.unrun_count = plan.total_count - report.steps.length;
  }
  return report;
}

// Keep raw command/readback, measured errors, and the complete final/failure
// snapshots. Derived model poses and repeated trace samples are expendable.
function compactVerificationReport(report) {
  const bytes = value => unescape(encodeURIComponent(JSON.stringify(value))).length;
  const before = bytes(report), total = report.steps.length;
  const traceSlots = 256;
  let original = 0, retained = 0;
  for (const step of report.steps) {
    const snapshot = step.snapshot;
    if (!snapshot) continue;
    const trace = snapshot.motion_trace ?? [];
    original += trace.length;
    const important = step.outcome !== "completed" || step.index === total - 1;
    const selected = total <= traceSlots || Math.floor(step.index * traceSlots / total) !== Math.floor((step.index + 1) * traceSlots / total);
    const count = Math.min(trace.length, important ? 16 : selected ? Math.max(1, Math.floor(traceSlots / total)) : 0);
    const samples = Array.from({length: count}, (_, i) => trace[Math.round(i * (trace.length - 1) / Math.max(1, count - 1))]);
    retained += count;
    if (important) snapshot.motion_trace = samples;
    else step.snapshot = {motion_goals: snapshot.motion_goals, motion_summary: snapshot.motion_summary, motion_trace: samples};
    step.snapshot.trace_samples_total = trace.length;
  }
  report.evidence_compaction = {schema_version: 1, original_bytes: before, trace_samples_total: original,
    trace_samples_retained: retained, derived_snapshots_omitted: true,
    diagnostics: "Full final/failure snapshots; distributed trace diagnostics; per-step raw poses, errors and commanded/readback goals retained.",
    byte_budget: 3000000};
  // Plan size is bounded at 2048. Diagnostic payloads may vary; if needed,
  // remove only ordinary traces, never failure/last snapshots or raw evidence.
  if (bytes(report) > 3000000) for (const step of report.steps) {
    if (step.outcome === "completed" && step.index !== total - 1) {
      report.evidence_compaction.trace_samples_retained -= step.snapshot?.motion_trace?.length ?? 0;
      if (step.snapshot) step.snapshot.motion_trace = [];
    }
  }
  report.evidence_compaction.retained_bytes = 0;
  while (report.evidence_compaction.retained_bytes !== bytes(report)) report.evidence_compaction.retained_bytes = bytes(report);
  return report;
}
