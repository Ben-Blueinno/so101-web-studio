"use strict";

// Hardware design schema, motor presets, electrical validation, and wiring
// summaries for LeKiwi (SO-101 arm + 3-wheel omni base). Zero DOM dependency.

const LEKIWI_BUILD_SCHEMA = "lekiwi-build-v1";
const LEKIWI_ARM_JOINTS = Object.freeze([
  "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper",
]);
const LEKIWI_WHEEL_ORDER = Object.freeze(["left", "back", "right"]);
const LEKIWI_GEAR_RATIOS = Object.freeze(["1:345", "1:191", "1:147"]);
const LEKIWI_TOPOLOGIES = Object.freeze(["dual_usb", "single_usb"]);
const LEKIWI_CONTROLLERS = Object.freeze(["gamepad_and_keyboard", "keyboard_only"]);

const SO101_MOTOR_PRESETS = Object.freeze({
  sts3215_7v4_345: Object.freeze({
    label: "STS3215 7.4V · 1:345 (standard arm)",
    nominal_v: 7.4, idle_min_v: 6.8, load_min_v: 6.0, max_v: 8.4,
    gear_ratio: "1:345", torque_cap_pct: 100, gripper_cap_pct: 50, recommended_p: 32, hot_c: 55,
  }),
  sts3215_12v_345: Object.freeze({
    label: "STS3215 12V · 1:345 (high-torque arm)",
    nominal_v: 12.0, idle_min_v: 10.8, load_min_v: 9.5, max_v: 13.0,
    gear_ratio: "1:345", torque_cap_pct: 100, gripper_cap_pct: 50, recommended_p: 32, hot_c: 55,
  }),
  sts3215_7v4_191: Object.freeze({
    label: "STS3215 7.4V · 1:191 (faster medium torque)",
    nominal_v: 7.4, idle_min_v: 6.8, load_min_v: 6.0, max_v: 8.4,
    gear_ratio: "1:191", torque_cap_pct: 100, gripper_cap_pct: 50, recommended_p: 32, hot_c: 55,
  }),
  sts3215_12v_147: Object.freeze({
    label: "STS3215 12V · 1:147 (high speed)",
    nominal_v: 12.0, idle_min_v: 10.8, load_min_v: 9.5, max_v: 13.0,
    gear_ratio: "1:147", torque_cap_pct: 100, gripper_cap_pct: 50, recommended_p: 32, hot_c: 55,
  }),
  custom: Object.freeze({
    label: "Custom voltage / gear ratio / caps",
    nominal_v: 7.4, idle_min_v: 6.8, load_min_v: 6.0, max_v: 8.4,
    gear_ratio: "1:345", torque_cap_pct: 100, gripper_cap_pct: 50, recommended_p: 32, hot_c: 55,
  }),
});

const LEKIWI_CHASSIS_PRESETS = Object.freeze({
  sts3215_12v_345: Object.freeze({
    label: "STS3215 12V · 1:345 (recommended LeKiwi base)",
    nominal_v: 12.0, idle_min_v: 10.8, load_min_v: 9.5, max_v: 13.0,
    gear_ratio: "1:345", torque_cap_pct: 100, hot_c: 55,
  }),
  sts3215_7v4_345: Object.freeze({
    label: "STS3215 7.4V · 1:345 (shared 7.4V option)",
    nominal_v: 7.4, idle_min_v: 6.8, load_min_v: 6.0, max_v: 8.4,
    gear_ratio: "1:345", torque_cap_pct: 100, hot_c: 55,
  }),
  sts3215_12v_147: Object.freeze({
    label: "STS3215 12V · 1:147 (fast omni base)",
    nominal_v: 12.0, idle_min_v: 10.8, load_min_v: 9.5, max_v: 13.0,
    gear_ratio: "1:147", torque_cap_pct: 100, hot_c: 55,
  }),
  custom: Object.freeze({
    label: "Custom voltage / gear ratio / cap",
    nominal_v: 12.0, idle_min_v: 10.8, load_min_v: 9.5, max_v: 13.0,
    gear_ratio: "1:345", torque_cap_pct: 100, hot_c: 55,
  }),
});

function defaultLeKiwiBuild() {
  return {
    schema: LEKIWI_BUILD_SCHEMA,
    name: "LeKiwi 7.4V arm + 12V omni base",
    arm: {
      preset: "sts3215_7v4_345",
      nominal_v: 7.4,
      idle_min_v: 6.8,
      load_min_v: 6.0,
      max_v: 8.4,
      gear_ratio: "1:345",
      torque_cap_pct: 100,
      gripper_cap_pct: 50,
      recommended_p: 32,
      hot_c: 55,
      joint_overrides: {},
    },
    chassis: {
      type: "lekiwi_3wheel_omni",
      preset: "sts3215_12v_345",
      nominal_v: 12.0,
      idle_min_v: 10.8,
      load_min_v: 9.5,
      max_v: 13.0,
      gear_ratio: "1:345",
      torque_cap_pct: 100,
      hot_c: 55,
      wheel_ids: {left: 7, back: 8, right: 9},
      wheel_directions: {left: 1, back: 1, right: 1},
      wheel_radius_mm: 50,
      base_radius_mm: 125,
      max_wheel_raw: 3000,
      max_linear_mps: 0.35,
      max_angular_degps: 90,
    },
    connection: {
      topology: "dual_usb",
      controller: "gamepad_and_keyboard",
      arm_mount: "single_center",
      watchdog_ms: 500,
      deadzone: 0.15,
    },
  };
}

function applyMixedArmJointPreset(build) {
  const next = JSON.parse(JSON.stringify(build ?? defaultLeKiwiBuild()));
  next.arm.joint_overrides = {
    shoulder_pan: {gear_ratio: "1:345", torque_cap_pct: next.arm.torque_cap_pct, recommended_p: next.arm.recommended_p},
    shoulder_lift: {gear_ratio: "1:345", torque_cap_pct: next.arm.torque_cap_pct, recommended_p: next.arm.recommended_p},
    elbow_flex: {gear_ratio: "1:345", torque_cap_pct: next.arm.torque_cap_pct, recommended_p: next.arm.recommended_p},
    wrist_flex: {gear_ratio: "1:191", torque_cap_pct: next.arm.torque_cap_pct, recommended_p: next.arm.recommended_p},
    wrist_roll: {gear_ratio: "1:191", torque_cap_pct: next.arm.torque_cap_pct, recommended_p: next.arm.recommended_p},
    gripper: {gear_ratio: "1:191", torque_cap_pct: next.arm.gripper_cap_pct, recommended_p: next.arm.recommended_p},
  };
  return next;
}

function normalizeLeKiwiNumber(value, fallback) {
  if (typeof value === "number" && Number.isFinite(value)) return value;
  if (typeof value === "string" && value.trim() !== "") {
    const parsed = Number(value);
    if (Number.isFinite(parsed)) return parsed;
  }
  return fallback;
}

function normalizeLeKiwiBuild(input) {
  const base = defaultLeKiwiBuild();
  if (!input || typeof input !== "object") return base;
  const srcArm = input.arm && typeof input.arm === "object" ? input.arm : {};
  const srcChassis = input.chassis && typeof input.chassis === "object" ? input.chassis : {};
  const srcConn = input.connection && typeof input.connection === "object" ? input.connection : {};
  const armPresetKey = Object.hasOwn(SO101_MOTOR_PRESETS, srcArm.preset) ? srcArm.preset : base.arm.preset;
  const chassisPresetKey = Object.hasOwn(LEKIWI_CHASSIS_PRESETS, srcChassis.preset) ? srcChassis.preset : base.chassis.preset;

  const jointOverrides = {};
  if (srcArm.joint_overrides && typeof srcArm.joint_overrides === "object" && !Array.isArray(srcArm.joint_overrides)) {
    for (const joint of LEKIWI_ARM_JOINTS) {
      const ov = srcArm.joint_overrides[joint];
      if (!ov || typeof ov !== "object" || Array.isArray(ov)) continue;
      const entry = {};
      if (typeof ov.gear_ratio === "string" && ov.gear_ratio.trim()) entry.gear_ratio = ov.gear_ratio.trim();
      if (ov.torque_cap_pct !== undefined && ov.torque_cap_pct !== "" && ov.torque_cap_pct !== null) {
        entry.torque_cap_pct = normalizeLeKiwiNumber(ov.torque_cap_pct, NaN);
      }
      if (ov.recommended_p !== undefined && ov.recommended_p !== "" && ov.recommended_p !== null) {
        entry.recommended_p = normalizeLeKiwiNumber(ov.recommended_p, NaN);
      }
      if (Object.keys(entry).length) jointOverrides[joint] = entry;
    }
  }

  return {
    schema: typeof input.schema === "string" ? input.schema : LEKIWI_BUILD_SCHEMA,
    name: typeof input.name === "string" ? input.name.trim().slice(0, 80) : base.name,
    arm: {
      preset: armPresetKey,
      nominal_v: normalizeLeKiwiNumber(srcArm.nominal_v, base.arm.nominal_v),
      idle_min_v: normalizeLeKiwiNumber(srcArm.idle_min_v, base.arm.idle_min_v),
      load_min_v: normalizeLeKiwiNumber(srcArm.load_min_v, base.arm.load_min_v),
      max_v: normalizeLeKiwiNumber(srcArm.max_v, base.arm.max_v),
      gear_ratio: typeof srcArm.gear_ratio === "string" && srcArm.gear_ratio.trim() ? srcArm.gear_ratio.trim() : base.arm.gear_ratio,
      torque_cap_pct: normalizeLeKiwiNumber(srcArm.torque_cap_pct, base.arm.torque_cap_pct),
      gripper_cap_pct: normalizeLeKiwiNumber(srcArm.gripper_cap_pct, base.arm.gripper_cap_pct),
      recommended_p: normalizeLeKiwiNumber(srcArm.recommended_p, base.arm.recommended_p),
      hot_c: normalizeLeKiwiNumber(srcArm.hot_c, base.arm.hot_c),
      joint_overrides: jointOverrides,
    },
    chassis: {
      type: "lekiwi_3wheel_omni",
      preset: chassisPresetKey,
      nominal_v: normalizeLeKiwiNumber(srcChassis.nominal_v, base.chassis.nominal_v),
      idle_min_v: normalizeLeKiwiNumber(srcChassis.idle_min_v, base.chassis.idle_min_v),
      load_min_v: normalizeLeKiwiNumber(srcChassis.load_min_v, base.chassis.load_min_v),
      max_v: normalizeLeKiwiNumber(srcChassis.max_v, base.chassis.max_v),
      gear_ratio: typeof srcChassis.gear_ratio === "string" && srcChassis.gear_ratio.trim() ? srcChassis.gear_ratio.trim() : base.chassis.gear_ratio,
      torque_cap_pct: normalizeLeKiwiNumber(srcChassis.torque_cap_pct, base.chassis.torque_cap_pct),
      hot_c: normalizeLeKiwiNumber(srcChassis.hot_c, base.chassis.hot_c),
      wheel_ids: Object.fromEntries(LEKIWI_WHEEL_ORDER.map(w => {
        const raw = srcChassis.wheel_ids?.[w];
        if (raw === undefined) return [w, base.chassis.wheel_ids[w]];
        if (typeof raw === "number") return [w, raw];
        if (typeof raw === "string" && raw.trim() !== "") return [w, Number(raw)];
        return [w, NaN];
      })),
      wheel_directions: Object.fromEntries(LEKIWI_WHEEL_ORDER.map(w => [
        w, normalizeLeKiwiNumber(srcChassis.wheel_directions?.[w], base.chassis.wheel_directions[w]),
      ])),
      wheel_radius_mm: normalizeLeKiwiNumber(srcChassis.wheel_radius_mm, base.chassis.wheel_radius_mm),
      base_radius_mm: normalizeLeKiwiNumber(srcChassis.base_radius_mm, base.chassis.base_radius_mm),
      max_wheel_raw: normalizeLeKiwiNumber(srcChassis.max_wheel_raw, base.chassis.max_wheel_raw),
      max_linear_mps: normalizeLeKiwiNumber(srcChassis.max_linear_mps, base.chassis.max_linear_mps),
      max_angular_degps: normalizeLeKiwiNumber(srcChassis.max_angular_degps, base.chassis.max_angular_degps),
    },
    connection: {
      topology: typeof srcConn.topology === "string" ? srcConn.topology : base.connection.topology,
      controller: typeof srcConn.controller === "string" ? srcConn.controller : base.connection.controller,
      arm_mount: "single_center",
      watchdog_ms: normalizeLeKiwiNumber(srcConn.watchdog_ms, base.connection.watchdog_ms),
      deadzone: normalizeLeKiwiNumber(srcConn.deadzone, base.connection.deadzone),
    },
  };
}

function leKiwiEffectiveJointSpec(build, joint) {
  const ov = build?.arm?.joint_overrides?.[joint] ?? {};
  const isGripper = joint === "gripper";
  return {
    gear_ratio: ov.gear_ratio ?? build?.arm?.gear_ratio ?? "1:345",
    torque_cap_pct: ov.torque_cap_pct ?? (isGripper ? build?.arm?.gripper_cap_pct ?? 50 : build?.arm?.torque_cap_pct ?? 100),
    recommended_p: ov.recommended_p ?? build?.arm?.recommended_p ?? 32,
  };
}

function leKiwiArmHealthProfile(build) {
  const norm = normalizeLeKiwiBuild(build);
  const jointOverrides = {};
  for (const joint of LEKIWI_ARM_JOINTS) {
    const ov = norm.arm.joint_overrides[joint];
    if (!ov) continue;
    jointOverrides[joint] = {
      ...(ov.gear_ratio !== undefined ? {gear_ratio: ov.gear_ratio} : {}),
      ...(ov.torque_cap_pct !== undefined ? {torque_cap_pct: ov.torque_cap_pct} : {}),
      ...(ov.recommended_p !== undefined ? {recommended_p: ov.recommended_p} : {}),
    };
  }
  return {
    nominalVoltage: norm.arm.nominal_v,
    lowVoltage: norm.arm.idle_min_v,
    loadLowVoltage: norm.arm.load_min_v,
    maxVoltage: norm.arm.max_v,
    hotCelsius: norm.arm.hot_c,
    recommendedP: norm.arm.recommended_p,
    lowCapPercent: Math.min(70, norm.arm.torque_cap_pct),
    armCapPercent: norm.arm.torque_cap_pct,
    gripperCapPercent: norm.arm.gripper_cap_pct,
    jointOverrides,
  };
}

function leKiwiBaseHealthProfile(build) {
  const norm = normalizeLeKiwiBuild(build);
  return {
    nominalVoltage: norm.chassis.nominal_v,
    lowVoltage: norm.chassis.idle_min_v,
    loadLowVoltage: norm.chassis.load_min_v,
    maxVoltage: norm.chassis.max_v,
    hotCelsius: norm.chassis.hot_c,
    armCapPercent: norm.chassis.torque_cap_pct,
  };
}

function buildLeKiwiWiringSummary(build) {
  const wheelIds = LEKIWI_WHEEL_ORDER.map(w => build.chassis.wheel_ids[w]);
  if (build.connection.topology === "single_usb") {
    return {
      topology: "single_usb",
      buses: [{
        slot: "USB #1 (shared)",
        title: "SO-101 arm + LeKiwi 3-wheel omni base",
        nominal_v: build.arm.nominal_v,
        psu_range: `${build.arm.idle_min_v.toFixed(1)}–${build.arm.max_v.toFixed(1)} V (shared rail)`,
        motor_ids: [1, 2, 3, 4, 5, 6, ...wheelIds],
        devices: ["SO-101 joints (ID 1–6)", `Omni wheels (${wheelIds.join(", ")})`],
      }],
    };
  }
  return {
    topology: "dual_usb",
    buses: [
      {
        slot: "USB #1 (arm)",
        title: "SO-101 arm bus (isolated)",
        nominal_v: build.arm.nominal_v,
        psu_range: `${build.arm.idle_min_v.toFixed(1)}–${build.arm.max_v.toFixed(1)} V`,
        motor_ids: [1, 2, 3, 4, 5, 6],
        devices: [`SO-101 arm (${build.arm.gear_ratio})`],
      },
      {
        slot: "USB #2 (chassis)",
        title: "LeKiwi 3-wheel omni bus (isolated)",
        nominal_v: build.chassis.nominal_v,
        psu_range: `${build.chassis.idle_min_v.toFixed(1)}–${build.chassis.max_v.toFixed(1)} V`,
        motor_ids: wheelIds,
        devices: [`Left ID ${build.chassis.wheel_ids.left}`, `Back ID ${build.chassis.wheel_ids.back}`, `Right ID ${build.chassis.wheel_ids.right}`],
      },
    ],
  };
}

function validateLeKiwiBuild(input) {
  const build = normalizeLeKiwiBuild(input);
  const errors = [], warnings = [];
  const err = (code, message) => errors.push({code, message});
  const warn = (code, level, message) => warnings.push({code, level, message});

  if (build.schema !== LEKIWI_BUILD_SCHEMA) {
    err("INVALID_SCHEMA", `Expected schema "${LEKIWI_BUILD_SCHEMA}".`);
  }
  if (!build.name) {
    err("MISSING_NAME", "Give this LeKiwi build a name.");
  }
  if (!LEKIWI_TOPOLOGIES.includes(build.connection.topology)) {
    err("INVALID_TOPOLOGY", "Choose dual_usb or single_usb connection topology.");
  }
  if (!LEKIWI_CONTROLLERS.includes(build.connection.controller)) {
    err("INVALID_CONTROLLER", "Choose gamepad_and_keyboard or keyboard_only control.");
  }

  const checkRail = (side, rail) => {
    const vals = [rail.load_min_v, rail.idle_min_v, rail.nominal_v, rail.max_v];
    if (!vals.every(Number.isFinite) ||
        !(rail.load_min_v >= 4.5 && rail.idle_min_v > rail.load_min_v &&
          rail.nominal_v > rail.idle_min_v && rail.max_v > rail.nominal_v && rail.max_v <= 16)) {
      err(`${side.toUpperCase()}_VOLTAGE_INVALID`,
        `${side === "arm" ? "Arm" : "Chassis"} voltages must satisfy 4.5 V <= load < idle < nominal < max <= 16 V.`);
    }
    if (!Number.isFinite(rail.hot_c) || rail.hot_c < 35 || rail.hot_c > 80) {
      err(`${side.toUpperCase()}_TEMP_INVALID`,
        `${side === "arm" ? "Arm" : "Chassis"} overheat limit must be between 35°C and 80°C.`);
    }
    if (!Number.isFinite(rail.torque_cap_pct) || rail.torque_cap_pct < 10 || rail.torque_cap_pct > 100) {
      err(`${side.toUpperCase()}_CAP_INVALID`,
        `${side === "arm" ? "Arm" : "Chassis"} torque cap must be between 10% and 100%.`);
    }
    if (!/^\d+(?:\.\d+)?:\d+(?:\.\d+)?$/.test(rail.gear_ratio)) {
      err(`${side.toUpperCase()}_RATIO_INVALID`,
        `${side === "arm" ? "Arm" : "Chassis"} gear ratio must look like 1:345, 1:191, or 1:147.`);
    }
  };
  checkRail("arm", build.arm);
  checkRail("chassis", build.chassis);

  if (!Number.isFinite(build.arm.gripper_cap_pct) || build.arm.gripper_cap_pct < 10 || build.arm.gripper_cap_pct > 100) {
    err("GRIPPER_CAP_INVALID", "Gripper torque cap must be between 10% and 100%.");
  }
  if (!Number.isInteger(build.arm.recommended_p) || build.arm.recommended_p < 1 || build.arm.recommended_p > 254) {
    err("ARM_P_INVALID", "Arm recommended P gain must be an integer from 1 to 254.");
  }

  for (const [joint, ov] of Object.entries(build.arm.joint_overrides)) {
    if (ov.gear_ratio !== undefined && !/^\d+(?:\.\d+)?:\d+(?:\.\d+)?$/.test(ov.gear_ratio)) {
      err("JOINT_OVERRIDE_INVALID", `${joint}: gear ratio must look like 1:345, 1:191, or 1:147.`);
    }
    if (ov.torque_cap_pct !== undefined && (!Number.isFinite(ov.torque_cap_pct) || ov.torque_cap_pct < 10 || ov.torque_cap_pct > 100)) {
      err("JOINT_OVERRIDE_INVALID", `${joint}: torque cap must be between 10% and 100%.`);
    }
    if (ov.recommended_p !== undefined && (!Number.isInteger(ov.recommended_p) || ov.recommended_p < 1 || ov.recommended_p > 254)) {
      err("JOINT_OVERRIDE_INVALID", `${joint}: P gain must be an integer from 1 to 254.`);
    }
  }

  const wheelIds = LEKIWI_WHEEL_ORDER.map(w => build.chassis.wheel_ids[w]);
  for (const w of LEKIWI_WHEEL_ORDER) {
    const id = build.chassis.wheel_ids[w];
    if (!Number.isInteger(id) || id < 1 || id > 253) {
      err("INVALID_WHEEL_ID", `Wheel "${w}" ID must be an integer between 1 and 253.`);
    }
    if (![1, -1].includes(build.chassis.wheel_directions[w])) {
      err("INVALID_WHEEL_DIRECTION", `Wheel "${w}" direction must be +1 or -1.`);
    }
  }
  if (new Set(wheelIds).size !== wheelIds.length) {
    err("DUPLICATE_WHEEL_IDS", `Omni wheel motor IDs must be unique (got ${wheelIds.join(", ")}).`);
  }

  if (!Number.isFinite(build.chassis.wheel_radius_mm) || build.chassis.wheel_radius_mm < 15 || build.chassis.wheel_radius_mm > 150) {
    err("INVALID_WHEEL_RADIUS", "Wheel radius must be between 15 mm and 150 mm.");
  }
  if (!Number.isFinite(build.chassis.base_radius_mm) || build.chassis.base_radius_mm < 60 || build.chassis.base_radius_mm > 400) {
    err("INVALID_BASE_RADIUS", "Base radius must be between 60 mm and 400 mm.");
  }
  if (!Number.isInteger(build.chassis.max_wheel_raw) || build.chassis.max_wheel_raw < 200 || build.chassis.max_wheel_raw > 7000) {
    err("INVALID_MAX_WHEEL_RAW", "Max wheel raw velocity must be an integer between 200 and 7000 ticks/s.");
  }
  if (!Number.isFinite(build.chassis.max_linear_mps) || build.chassis.max_linear_mps < 0.05 || build.chassis.max_linear_mps > 1.0) {
    err("INVALID_MAX_LINEAR", "Max linear speed must be between 0.05 and 1.0 m/s.");
  }
  if (!Number.isFinite(build.chassis.max_angular_degps) || build.chassis.max_angular_degps < 10 || build.chassis.max_angular_degps > 240) {
    err("INVALID_MAX_ANGULAR", "Max rotation speed must be between 10 and 240 deg/s.");
  }
  if (!Number.isInteger(build.connection.watchdog_ms) || build.connection.watchdog_ms < 150 || build.connection.watchdog_ms > 1500) {
    err("INVALID_WATCHDOG", "Base watchdog timeout must be an integer between 150 and 1500 ms.");
  }
  if (!Number.isFinite(build.connection.deadzone) || build.connection.deadzone < 0.02 || build.connection.deadzone > 0.4) {
    err("INVALID_DEADZONE", "Gamepad deadzone must be between 0.02 and 0.40.");
  }

  const voltageDiff = Math.abs(build.arm.nominal_v - build.chassis.nominal_v);
  const railBoundsDiff = Math.abs(build.arm.max_v - build.chassis.max_v) > 0.5 ||
    Math.abs(build.arm.idle_min_v - build.chassis.idle_min_v) > 0.5 ||
    Math.abs(build.arm.load_min_v - build.chassis.load_min_v) > 0.5;
  if (build.connection.topology === "single_usb") {
    if (voltageDiff > 0.5 || railBoundsDiff) {
      err("VOLTAGE_RAIL_MISMATCH",
        `Single shared USB cannot mix ${build.arm.nominal_v.toFixed(1)} V (${build.arm.idle_min_v.toFixed(1)}–${build.arm.max_v.toFixed(1)} V) arm motors with ${build.chassis.nominal_v.toFixed(1)} V (${build.chassis.idle_min_v.toFixed(1)}–${build.chassis.max_v.toFixed(1)} V) chassis motors. Switch to Dual direct USB to isolate both rails and prevent motor damage.`);
    }
    const colliding = wheelIds.filter(id => Number.isInteger(id) && id >= 1 && id <= 6);
    if (colliding.length) {
      err("SINGLE_BUS_ID_COLLISION",
        `Wheel ID(s) ${colliding.join(", ")} collide with SO-101 arm IDs 1–6 on a single shared USB bus. Use IDs 7, 8, 9 (or switch to Dual direct USB).`);
    }
  } else {
    if (voltageDiff > 0.5) {
      warn("MIXED_VOLTAGE_DUAL_USB", "info",
        `Dual USB isolates ${build.arm.nominal_v.toFixed(1)} V arm power (USB #1) from ${build.chassis.nominal_v.toFixed(1)} V chassis power (USB #2). Label both power adapters so they cannot be swapped.`);
    }
    const overlap = wheelIds.filter(id => Number.isInteger(id) && id >= 1 && id <= 6);
    if (overlap.length) {
      warn("STANDALONE_WHEEL_IDS", "warning",
        `Wheel ID(s) ${overlap.join(", ")} overlap arm IDs 1–6. Safe on Dual isolated USB, but re-ID wheels to 7, 8, 9 before ever switching to Single shared USB.`);
    }
  }

  for (const gJoint of ["shoulder_lift", "elbow_flex"]) {
    const spec = leKiwiEffectiveJointSpec(build, gJoint);
    const ratioNum = Number(String(spec.gear_ratio).split(":")[1]);
    if (Number.isFinite(ratioNum) && ratioNum > 0 && ratioNum < 250) {
      warn("GRAVITY_JOINT_FAST_RATIO", "warning",
        `${gJoint} uses ${spec.gear_ratio} gearing, which has lower holding torque against gravity than 1:345. Watch for droop or overheating.`);
    }
  }

  return {
    valid: errors.length === 0,
    build,
    errors,
    warnings,
    wiring: buildLeKiwiWiringSummary(build),
    armHealth: leKiwiArmHealthProfile(build),
    baseHealth: leKiwiBaseHealthProfile(build),
  };
}
