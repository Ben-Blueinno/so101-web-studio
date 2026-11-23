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
  return result;
}

async function readArmConfig(bus) {
  const calibration = await bus.calibration(), motors = {};
  for (const joint of SERIAL_JOINTS) {
    const id = SERVO_ID[joint], pid = await bus.read(id, 21, 3);
    const rawWord = async register => { const data = await bus.read(id, register, 2); return data[0] | data[1] << 8; };
    motors[joint] = {p: pid[0], d: pid[1], i: pid[2], power_on_cap: await rawWord(16), active_cap: await rawWord(48)};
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
  const clean = source.replace(/^# SO101_ARM_CONFIG: .*\n/gm, "");
  return `# SO101_ARM_CONFIG: ${JSON.stringify({schema_version: 1, arms: configurations})}\n${clean}`;
}

function armConfigFromSource(source) {
  const match = source.match(/^# SO101_ARM_CONFIG: (.*)$/m);
  return match ? validateArmBundle(JSON.parse(match[1])) : undefined;
}

// Metadata never authorizes motion. Imports are historical evidence only.
function validateVerificationMetadata(value) {
  const text = JSON.stringify(value);
  if (!value || typeof value !== "object" || text.length > 8000000) throw new Error("Verification metadata is invalid or too large.");
  const copy = JSON.parse(text), settings = copy.settings;
  if (copy.name !== undefined && (typeof copy.name !== "string" || copy.name.length > 80)) throw new Error("Invalid physical arm name.");
  if (settings) {
    if (settings.schema_version !== 1 || !Array.isArray(settings.joints) || !settings.joints.length ||
        new Set(settings.joints).size !== settings.joints.length || settings.joints.some(j => !SERIAL_JOINTS.includes(j))) throw new Error("Invalid verification joints.");
    for (const [key, min, max] of [["amplitude",0.1,10],["tolerance",0.1,5],["hold_ms",500,5000],["step_size",0.1,5],["endpoint_inset",0,10]]) {
      if (!Number.isFinite(settings[key]) || settings[key] < min || settings[key] > max || (key === "hold_ms" && !Number.isInteger(settings[key]))) throw new Error("Invalid verification criteria.");
    }
    for (const joint of settings.joints) if (!Array.isArray(settings.limits?.[joint]) || settings.limits[joint].length !== 2 || !settings.limits[joint].every(Number.isFinite) || settings.limits[joint][0] >= settings.limits[joint][1]) throw new Error("Invalid verification limits.");
  }
  if (copy.report) {
    if (!["completed","failed","stopped"].includes(copy.report.outcome) || !Array.isArray(copy.report.steps) || copy.report.steps.length > 2048) throw new Error("Invalid verification report.");
    const inspect = (node, depth = 0) => {
      if (depth > 30) throw new Error("Nested verification report.");
      if (node && typeof node === "object") for (const [key, child] of Object.entries(node)) {
        if (key === "verification") throw new Error("Nested verification report.");
        inspect(child, depth + 1);
      }
    };
    inspect(copy.report);
  }
  return copy;
}
