"use strict";

function validateArmConfig(input) {
  if (!input || input.schema_version !== 1 || input.robot_model !== "so101_follower") {
    throw new Error("Choose a version 1 SO-101 arm configuration.");
  }
  const result = {schema_version: 1, robot_model: input.robot_model, calibration: {}, motors: {}};
  for (const joint of SERIAL_JOINTS) {
    const cal = input.calibration?.[joint], motor = input.motors?.[joint];
    if (!cal || cal.id !== SERVO_ID[joint] || ![0, 1].includes(cal.drive_mode) ||
        ![cal.homing_offset, cal.range_min, cal.range_max].every(Number.isInteger) ||
        Math.abs(cal.homing_offset) > 2047 || cal.range_min < 0 || cal.range_max > 4095 || cal.range_min >= cal.range_max) {
      throw new Error(`${joint}: configuration needs a valid calibration identity.`);
    }
    if (!motor || !["p", "i", "d"].every(k => Number.isInteger(motor[k]) && motor[k] >= 0 && motor[k] <= 254) ||
        !["power_on_cap", "active_cap"].every(k => Number.isInteger(motor[k]) && motor[k] >= 0 && motor[k] <= 1000) ||
        motor.active_cap > motor.power_on_cap) {
      throw new Error(`${joint}: gains must be 0–254; output caps 0–1000, active no higher than power-on.`);
    }
    result.calibration[joint] = Object.fromEntries(["id", "drive_mode", "homing_offset", "range_min", "range_max"].map(k => [k, cal[k]]));
    result.motors[joint] = Object.fromEntries(["p", "i", "d", "power_on_cap", "active_cap"].map(k => [k, motor[k]]));
  }
  if (input.directions) {
    result.directions = Object.fromEntries(SERIAL_JOINTS.map(joint => {
      const value = input.directions[joint];
      if (![1, -1].includes(value)) throw new Error(`${joint}: direction must be 1 or -1.`);
      return [joint, value];
    }));
  }
  if (input.rest_raw) {
    result.rest_raw = Object.fromEntries(SERIAL_JOINTS.map(joint => {
      const value = input.rest_raw[joint], cal = result.calibration[joint];
      if (!Number.isInteger(value) || value < cal.range_min || value > cal.range_max) throw new Error(`${joint}: invalid rest pose.`);
      return [joint, value];
    }));
  }
  if (input.verification !== undefined) result.verification = validateVerificationMetadata(input.verification);
  if (input.bench_map !== undefined) result.bench_map = validateBenchMap(input.bench_map);
  return result;
}

async function readArmConfig(bus, checkpoint) {
  const calibration = await bus.calibration(checkpoint), motors = {};
  if (checkpoint) await checkpoint();
  for (const joint of SERIAL_JOINTS) {
    const id = SERVO_ID[joint], pid = await bus.read(id, 21, 3);
    const rawWord = async register => { const data = await bus.read(id, register, 2); return data[0] | data[1] << 8; };
    motors[joint] = {p: pid[0], d: pid[1], i: pid[2], power_on_cap: await rawWord(16), active_cap: await rawWord(48)};
    if (checkpoint) await checkpoint();
  }
  return validateArmConfig({schema_version: 1, robot_model: "so101_follower", calibration, motors});
}

async function applyArmConfig(bus, input) {
  const desired = validateArmConfig(input), previous = await readArmConfig(bus);
  for (const joint of SERIAL_JOINTS) {
    for (const key of Object.keys(previous.calibration[joint])) {
      if (previous.calibration[joint][key] !== desired.calibration[joint][key]) throw new Error("Configuration belongs to a different calibration. No settings written.");
    }
    if ((await bus.read(SERVO_ID[joint], 55, 1))[0] !== 1) throw new Error("A motor EEPROM is unlocked. No settings written.");
  }
  const all = value => Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, value]));
  const write = async (register, values, width) => {
    for (const joint of SERIAL_JOINTS) {
      if ((await bus.read(SERVO_ID[joint], 40, 1))[0] !== 0) throw new Error("Support and disconnect the arm, then reconnect without moving it: all six torques must be off.");
    }
    await bus.writeVerified(register, values, width);
  };
  const writeTuning = async config => {
    await write(23, all(0), 1);
    for (const [register, field, width] of [[16, "power_on_cap", 2], [48, "active_cap", 2], [21, "p", 1], [22, "d", 1], [23, "i", 1]]) {
      await write(register, Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, config.motors[joint][field]])), width);
    }
  };
  let unlocked = false;
  try {
    // Mark before writing so a partial unlock is always followed by relocking.
    // A torque-on preflight fails before unlocked becomes true.
    for (const joint of SERIAL_JOINTS) {
      if ((await bus.read(SERVO_ID[joint], 40, 1))[0]) throw new Error("All six motor torques must be off before applying tuning.");
    }
    unlocked = true;
    await write(55, all(0), 1);
    await writeTuning(desired);
    const actual = await readArmConfig(bus);
    if (JSON.stringify(actual.motors) !== JSON.stringify(desired.motors)) throw new Error("Tuning readback differs from the requested settings.");
    return actual;
  } catch (error) {
    if (unlocked) {
      try { await write(55, all(0), 1); await writeTuning(previous); }
      catch { throw new Error(`${error.message} Original tuning could not be restored; do not enable torque until settings are checked.`); }
    }
    throw error;
  } finally {
    if (unlocked) await bus.writeVerified(55, all(1), 1);
  }
}

function validateArmBundle(bundle) {
  if (!bundle || bundle.schema_version !== 1 || !bundle.arms || Object.keys(bundle.arms).some(label => !["A", "B"].includes(label))) throw new Error("Invalid Studio arm configuration bundle.");
  return Object.fromEntries(Object.entries(bundle.arms).map(([label, config]) => [label, validateArmConfig(config)]));
}

function armConfigSource(source, configurations) {
  const clean = armConfigExecutableSource(source);
  return `# SO101_ARM_CONFIG: ${JSON.stringify({schema_version: 1, arms: configurations})}\n${clean}`;
}

function armConfigExecutableSource(source) {
  const metadata = source.match(/^# SO101_ARM_CONFIG: (.*)$/gm) ?? [];
  if (metadata.length > 1 || metadata.some(line => unescape(encodeURIComponent(line)).length > 16000000)) throw new Error("Invalid or oversized arm configuration metadata.");
  // Validate the recognized comment before exempting it from the code budget.
  if (metadata.length) armConfigFromSource(source);
  const code = source.replace(/^# SO101_ARM_CONFIG: .*$(?:\r?\n)?/gm, "");
  if (code.length > 8192) throw new Error("Keep the program below 8,192 characters.");
  return code;
}

function armConfigFromSource(source) {
  const match = source.match(/^# SO101_ARM_CONFIG: (.*)$/m);
  return match ? validateArmBundle(JSON.parse(match[1])) : undefined;
}

// Metadata never authorizes motion. Imports are historical evidence only.
function validateVerificationMetadata(value) {
  const text = JSON.stringify(value);
  if (!value || typeof value !== "object" || Array.isArray(value) || unescape(encodeURIComponent(text)).length > 8000000) throw new Error("Verification metadata is invalid or too large.");
  const copy = JSON.parse(text), settings = copy.settings;
  if (copy.name !== undefined && (typeof copy.name !== "string" || copy.name.length > 80)) throw new Error("Invalid physical arm name.");
  if (Object.hasOwn(copy, "settings")) {
    if (!settings || typeof settings !== "object" || Array.isArray(settings)) throw new Error("Invalid verification settings.");
    if (settings.schema_version !== 1 || !Array.isArray(settings.joints) || !settings.joints.length ||
        new Set(settings.joints).size !== settings.joints.length || settings.joints.some(j => !SERIAL_JOINTS.includes(j))) throw new Error("Invalid verification joints.");
    for (const [key, min, max] of [["amplitude",0.1,10],["tolerance",0.1,5],["hold_ms",500,5000],["step_size",0.1,5],["endpoint_inset",0,10]]) {
      if (!Number.isFinite(settings[key]) || settings[key] < min || settings[key] > max || (key === "hold_ms" && !Number.isInteger(settings[key]))) throw new Error("Invalid verification criteria.");
    }
    for (const joint of settings.joints) if (!Array.isArray(settings.limits?.[joint]) || settings.limits[joint].length !== 2 || !settings.limits[joint].every(Number.isFinite) || settings.limits[joint][0] >= settings.limits[joint][1]) throw new Error("Invalid verification limits.");
  }
  const inspect = (node, depth = 0) => {
    if (depth > 30) throw new Error("Nested verification report.");
    if (node && typeof node === "object") for (const [key, child] of Object.entries(node)) {
      if (key === "verification") throw new Error("Nested verification report.");
      inspect(child, depth + 1);
    }
  };
  inspect(copy);
  if (Object.hasOwn(copy, "report")) validateVerificationReport(copy.report);
  return copy;
}

function verificationEndpointBounds(steps, rest, measured = false) {
  const bounds = {};
  for (const step of steps) {
    if (measured && (step.outcome !== "completed" || step.phase !== "excursion")) continue;
    const joint = step.joint, raw = measured ? step.measured_raw[joint] : step.raw_target;
    const [low, high] = bounds[joint] ?? [rest[joint], rest[joint]];
    bounds[joint] = [Math.min(low, raw), Math.max(high, raw)];
  }
  return bounds;
}

// Version 1 evidence contract is mirrored in lerobot_export.py. The report's
// configuration/settings are historical; they need not equal today's config.
function validateVerificationReport(report) {
  const fail = () => { throw new Error("Invalid verification report evidence or identity."); };
  const object = value => value !== null && typeof value === "object" && !Array.isArray(value);
  const finite = value => typeof value === "number" && Number.isFinite(value);
  const equal = (a, b) => JSON.stringify(canonical(a)) === JSON.stringify(canonical(b));
  const canonical = value => Array.isArray(value) ? value.map(canonical) : object(value) ?
    Object.fromEntries(Object.keys(value).sort().map(k => [k, canonical(value[k])])) : value;
  if (!object(report) || report.schema_version !== 1 || report.algorithm_version !== "first-use-v1" ||
      !["completed", "failed", "stopped"].includes(report.outcome) || typeof report.at_rest !== "boolean" ||
      !finite(report.started_at) || !finite(report.ended_at) || report.started_at < 0 || report.ended_at < report.started_at) fail();
  const config = validateArmConfig(report.configuration);
  if (!config.rest_raw || !config.directions) fail();
  const settings = report.settings, plan = report.plan;
  validateVerificationMetadata({settings});
  if (!settings || !object(plan) || plan.schema_version !== 1 || !equal(plan.settings, settings) ||
      !equal(plan.limits, settings.limits) || !Array.isArray(plan.steps) || !plan.steps.length || plan.steps.length > 2048 ||
      plan.total_count !== plan.steps.length || !Array.isArray(report.steps) || report.steps.length > plan.total_count ||
      report.unrun_count !== plan.total_count - report.steps.length) fail();
  const geometry = joint => {
    const cal = config.calibration[joint];
    return {scale: joint === "gripper" ? 100 / (cal.range_max - cal.range_min) : 360 / 4095,
      origin: joint === "gripper" ? cal.range_min : (cal.range_min + cal.range_max) / 2};
  };
  if (Object.hasOwn(report, "range_fault")) {
    const fault = report.range_fault, cal = config.calibration[fault?.joint];
    if (!object(fault) || !cal || fault.code !== "JOINT_OUT_OF_RANGE" || !["A", "B"].includes(fault.label) ||
        !["current", "saved_rest", "target", "reference"].includes(fault.source) || !Number.isSafeInteger(fault.raw) ||
        fault.minimum_raw !== cal.range_min || fault.maximum_raw !== cal.range_max ||
        (fault.raw >= cal.range_min && fault.raw <= cal.range_max) || report.outcome === "completed" ||
        (fault.source === "current" && (fault.raw < 0 || fault.raw > 4095)) ||
        ![fault.actual, fault.minimum, fault.maximum].every(finite) || fault.unit !== (fault.joint === "gripper" ? "%" : "°")) fail();
    const {scale, origin} = geometry(fault.joint);
    for (const [value, raw] of [[fault.actual, fault.raw], [fault.minimum, cal.range_min], [fault.maximum, cal.range_max]]) {
      if (Math.abs(value - (raw - origin) * scale) > 1e-6) fail();
    }
  }
  const pose = value => object(value) && SERIAL_JOINTS.every(j => Number.isInteger(value[j]) &&
    value[j] >= 0 && value[j] <= 65535);
  for (const joint of settings.joints) {
    const {scale, origin} = geometry(joint), bounds = settings.limits[joint], cal = config.calibration[joint];
    const rest = (config.rest_raw[joint] - origin) * scale;
    if (bounds[0] < (cal.range_min - origin) * scale || bounds[1] > (cal.range_max - origin) * scale ||
        bounds[0] > rest || bounds[1] < rest) fail();
  }
  // Regenerate the deterministic reviewed route so matching labels alone cannot
  // turn unrelated commands into evidence for these settings.
  const expectedSteps = [];
  let excursion = 0;
  for (const joint of settings.joints) {
    const {scale, origin} = geometry(joint), rest = config.rest_raw[joint];
    const [low, high] = settings.limits[joint], restUnits = (rest - origin) * scale;
    const min = Math.ceil(origin + low / scale - 1e-9), max = Math.floor(origin + high / scale + 1e-9);
    const bounded = value => Math.max(min, Math.min(max, Math.round(origin + value / scale)));
    const lower = Math.min(restUnits, low + settings.endpoint_inset), upper = Math.max(restUnits, high - settings.endpoint_inset);
    const endpoints = [bounded(lower), bounded(upper)];
    const small = [bounded(Math.max(lower, restUnits - settings.amplitude)), bounded(Math.min(upper, restUnits + settings.amplitude))];
    const seen = new Set([rest]), maxTicks = Math.floor(settings.step_size / scale + 1e-9);
    if (maxTicks < 1) fail();
    for (const target of [...small, ...endpoints.map(raw => Math.round((rest + raw) / 2)), ...endpoints]) {
      if (seen.has(target)) continue;
      seen.add(target);
      const id = excursion++;
      for (const [start, end, phase] of [[rest, target, "excursion"], [target, rest, "return"]]) {
        let raw = start;
        while (raw !== end) {
          raw += Math.sign(end - raw) * Math.min(maxTicks, Math.abs(end - raw));
          expectedSteps.push({joint, raw_target: raw, target: (raw - origin) * scale, phase, excursion_id: id,
            return_boundary: phase === "return" && raw === rest});
          if (expectedSteps.length > 2048) fail();
        }
      }
    }
  }
  if (!equal(plan.steps, expectedSteps)) fail();
  let previous = {...config.rest_raw};
  for (const step of plan.steps) {
    if (!object(step) || !settings.joints.includes(step.joint) || !Number.isInteger(step.raw_target) ||
        !finite(step.target) || !["excursion", "return"].includes(step.phase) ||
        !Number.isInteger(step.excursion_id) || step.excursion_id < 0 || typeof step.return_boundary !== "boolean") fail();
    const {scale, origin} = geometry(step.joint), [low, high] = settings.limits[step.joint];
    if (Math.abs(step.target - (step.raw_target - origin) * scale) > 1e-8 || step.target < low - 1e-8 || step.target > high + 1e-8 ||
        Math.abs(step.raw_target - previous[step.joint]) * scale > settings.step_size + 1e-8 ||
        step.return_boundary !== (step.phase === "return" && step.raw_target === config.rest_raw[step.joint])) fail();
    previous[step.joint] = step.raw_target;
  }
  const snapshot = value => {
    if (!object(value) || !object(value.motion_goals) || !Array.isArray(value.motion_trace) || value.motion_trace.length > 256) fail();
    for (const flag of ["holding", "hold_unverified", "at_rest"]) if (value[flag] !== undefined && typeof value[flag] !== "boolean") fail();
    const rawMap = values => object(values) && Object.entries(values).every(([j, v]) => SERIAL_JOINTS.includes(j) && Number.isInteger(v) && v >= 0 && v <= 4095);
    const goals = values => object(values) && Object.entries(values).every(([j, v]) => SERIAL_JOINTS.includes(j) && object(v) && Number.isInteger(v.commanded_raw) && Number.isInteger(v.readback_raw) && v.commanded_raw >= 0 && v.commanded_raw <= 4095 && v.readback_raw >= 0 && v.readback_raw <= 65535);
    const diagnostics = values => object(values) && Object.entries(values).every(([j, v]) => SERIAL_JOINTS.includes(j) && object(v) && Object.values(v).every(finite));
    if (!goals(value.motion_goals) || (value.feedback !== undefined && !diagnostics(value.feedback))) fail();
    for (const trace of value.motion_trace) {
      if (!object(trace) || !finite(trace.elapsed_ms) || trace.elapsed_ms < 0 || !pose(trace.actual_raw) ||
          !rawMap(trace.targets_raw) || !goals(trace.goals) || !object(trace.errors) ||
          !Object.entries(trace.errors).every(([j, e]) => SERIAL_JOINTS.includes(j) && finite(e) && e >= 0) || !diagnostics(trace.feedback)) fail();
    }
  };
  let failed = null;
  for (const [index, step] of report.steps.entries()) {
    const planned = plan.steps[index];
    const partial = step?.measurement_source === "incomplete_scan";
    if (partial) {
      const failure = step.snapshot?.motion_failure;
      if (step.outcome !== "failed" || failure?.measurement_source !== "incomplete_scan" ||
          !object(step.measured_raw) || !equal(step.measured_raw, failure.actual_raw) ||
          !equal(Object.keys(step.measured_raw).sort(), Object.keys(step.errors ?? {}).sort()) ||
          !Object.entries(step.measured_raw).every(([j, raw]) => SERIAL_JOINTS.includes(j) &&
            Number.isInteger(raw) && raw >= 0 && raw <= 65535 && failure.feedback?.[j]?.position_raw === raw)) fail();
    }
    const measuredJoints = partial ? Object.keys(step.measured_raw) : SERIAL_JOINTS;
    if (!object(step) || step.index !== index || Object.keys(planned).some(key => !equal(step[key], planned[key])) ||
        !["completed", "failed"].includes(step.outcome) || !pose(step.expected_raw) || (!partial && !pose(step.measured_raw)) ||
        !object(step.errors) || !measuredJoints.every(j => finite(step.errors[j]) && step.errors[j] >= 0) ||
        !finite(step.started_at) || !finite(step.ended_at) || step.started_at < report.started_at ||
        step.ended_at < step.started_at || step.ended_at > report.ended_at || !object(step.snapshot)) fail();
    for (const joint of measuredJoints) {
      const target = joint === step.joint ? step.raw_target : config.rest_raw[joint];
      if (Math.abs(step.errors[joint] - Math.abs(step.measured_raw[joint] - target) * geometry(joint).scale) > 1e-8) fail();
      if (step.outcome === "completed" && step.errors[joint] > settings.tolerance + 1e-8) fail();
    }
    snapshot(step.snapshot);
    const goals = step.snapshot.motion_goals;
    if (!object(goals) || !Array.isArray(step.snapshot.motion_trace)) fail();
    for (const [joint, goal] of Object.entries(goals)) if (!SERIAL_JOINTS.includes(joint) || !object(goal) ||
        !Number.isInteger(goal.commanded_raw) || !Number.isInteger(goal.readback_raw) ||
        (joint === step.joint && goal.commanded_raw !== step.raw_target)) fail();
    if (step.outcome === "completed" && (!goals[step.joint] || goals[step.joint].readback_raw !== step.raw_target)) fail();
    if (step.outcome !== "completed") {
      if (failed !== null || index !== report.steps.length - 1 || typeof step.error !== "string") fail();
      failed = index;
    }
  }
  // Older reports omit both summaries. Check each supplied summary independently.
  for (const [field, steps, measured] of [["bench_usable_limits_raw", expectedSteps, false],
    ["physically_verified_limits_raw", report.steps, true]]) {
    if (!Object.hasOwn(report, field)) continue;
    const bounds = verificationEndpointBounds(steps, config.rest_raw, measured);
    if (!equal(report[field], bounds) || Object.entries(bounds).some(([j, [lo, hi]]) =>
        lo < config.calibration[j].range_min || hi > config.calibration[j].range_max)) fail();
  }
  if (report.failed_step !== failed) fail();
  if (report.final_pose === null) {
    if (report.at_rest || report.outcome === "completed" || typeof report.final_read_error !== "string") fail();
  } else {
    if (!pose(report.final_pose)) fail();
    const rest = SERIAL_JOINTS.every(j => Math.abs(report.final_pose[j] - config.rest_raw[j]) * geometry(j).scale <= settings.tolerance);
    if (report.at_rest !== rest || !object(report.final_snapshot)) fail();
    snapshot(report.final_snapshot);
  }
  if (report.outcome === "completed" && (failed !== null || report.unrun_count !== 0 || !report.at_rest)) fail();
  if (report.outcome === "failed" && typeof report.error !== "string") fail();
  if (report.configuration_fingerprint !== undefined) {
    let identity; try { identity = JSON.parse(report.configuration_fingerprint); } catch { fail(); }
    if (!object(identity) || ["calibration", "motors", "rest_raw", "directions"].some(k => !equal(identity[k], config[k]))) fail();
  }
  return report;
}
