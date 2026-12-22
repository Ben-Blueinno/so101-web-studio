const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const root = path.join(__dirname, "..");

function loadBuildAndHealth() {
  const ctx = vm.createContext({
    JOINTS: {
      shoulder_pan: "Shoulder pan",
      shoulder_lift: "Shoulder lift",
      elbow_flex: "Elbow flex",
      wrist_flex: "Wrist flex",
      wrist_roll: "Wrist roll",
      gripper: "Gripper",
    },
  });
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-build.js"), "utf8"), ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "motor-health.js"), "utf8"), ctx);
  vm.runInContext("this.SO101_MOTOR_PRESETS = SO101_MOTOR_PRESETS; this.LEKIWI_CHASSIS_PRESETS = LEKIWI_CHASSIS_PRESETS;", ctx);
  return ctx;
}

function sampleConfig(p = 16, cap = 1000, gripperCap = 500) {
  const motors = {};
  for (const j of ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]) {
    motors[j] = {
      p: j === "shoulder_lift" || j === "elbow_flex" ? p : 16,
      i: 0,
      d: 32,
      power_on_cap: j === "gripper" ? gripperCap : cap,
      active_cap: j === "gripper" ? gripperCap : cap,
    };
  }
  return {schema_version: 1, robot_model: "so101_follower", motors};
}

test("default LeKiwi build isolates 7.4V arm and 12V omni base on dual USB", () => {
  const ctx = loadBuildAndHealth();
  const build = ctx.defaultLeKiwiBuild();
  const res = ctx.validateLeKiwiBuild(build);
  assert.equal(res.valid, true);
  assert.equal(res.errors.length, 0);
  assert.equal(res.wiring.topology, "dual_usb");
  assert.equal(res.wiring.buses.length, 2);
  assert.equal(res.wiring.buses[0].nominal_v, 7.4);
  assert.equal(res.wiring.buses[1].nominal_v, 12.0);
  assert.deepEqual([...res.wiring.buses[1].motor_ids], [7, 8, 9]);
  assert.ok(res.warnings.some(w => w.code === "MIXED_VOLTAGE_DUAL_USB"));
  assert.equal(res.armHealth.maxVoltage, 8.4);
  assert.equal(res.baseHealth.nominalVoltage, 12.0);
});

test("single_usb hard-blocks mixed 7.4V/12V rails and ID collisions, allows matched 12V with IDs 7/8/9", () => {
  const ctx = loadBuildAndHealth();
  const mixed = ctx.defaultLeKiwiBuild();
  mixed.connection.topology = "single_usb";
  const mixedRes = ctx.validateLeKiwiBuild(mixed);
  assert.equal(mixedRes.valid, false);
  assert.ok(mixedRes.errors.some(e => e.code === "VOLTAGE_RAIL_MISMATCH"));

  const matched = ctx.defaultLeKiwiBuild();
  matched.connection.topology = "single_usb";
  matched.arm = {...matched.arm, ...ctx.SO101_MOTOR_PRESETS.sts3215_12v_345, preset: "sts3215_12v_345"};
  const okRes = ctx.validateLeKiwiBuild(matched);
  assert.equal(okRes.valid, true);
  assert.equal(okRes.wiring.buses.length, 1);
  assert.equal(okRes.wiring.buses[0].nominal_v, 12.0);

  matched.chassis.wheel_ids = {left: 1, back: 2, right: 3};
  const colRes = ctx.validateLeKiwiBuild(matched);
  assert.equal(colRes.valid, false);
  assert.ok(colRes.errors.some(e => e.code === "SINGLE_BUS_ID_COLLISION"));

  matched.chassis.wheel_ids = {left: 7, back: 7, right: 9};
  const dupRes = ctx.validateLeKiwiBuild(matched);
  assert.equal(dupRes.valid, false);
  assert.ok(dupRes.errors.some(e => e.code === "DUPLICATE_WHEEL_IDS"));

  // Mismatched max_v / idle_min_v / load_min_v bounds on same nominal_v must still fail single_usb
  matched.chassis.wheel_ids = {left: 7, back: 8, right: 9};
  matched.chassis.max_v = 14.0;
  assert.equal(ctx.validateLeKiwiBuild(matched).errors.some(e => e.code === "VOLTAGE_RAIL_MISMATCH"), true);
  matched.chassis.max_v = 13.0;
  matched.chassis.idle_min_v = 10.0;
  assert.equal(ctx.validateLeKiwiBuild(matched).errors.some(e => e.code === "VOLTAGE_RAIL_MISMATCH"), true);
  matched.chassis.idle_min_v = 10.8;
  matched.chassis.load_min_v = 8.5;
  assert.equal(ctx.validateLeKiwiBuild(matched).errors.some(e => e.code === "VOLTAGE_RAIL_MISMATCH"), true);

  // Whitespace wheel ID must fail validation rather than silently reverting to default ID 7
  const blankId = ctx.defaultLeKiwiBuild();
  blankId.chassis.wheel_ids.left = "   ";
  const blankRes = ctx.validateLeKiwiBuild(blankId);
  assert.equal(blankRes.valid, false);
  assert.ok(blankRes.errors.some(e => e.code === "INVALID_WHEEL_ID"));

  // Non-empty non-numeric wheel ID must also fail validation rather than reverting to default ID 7
  const alphaId = ctx.defaultLeKiwiBuild();
  alphaId.chassis.wheel_ids.left = "abc";
  const alphaRes = ctx.validateLeKiwiBuild(alphaId);
  assert.equal(alphaRes.valid, false);
  assert.ok(alphaRes.errors.some(e => e.code === "INVALID_WHEEL_ID"));
});

test("custom per-joint overrides warn on fast gravity ratio and flow through motor-health & JSON round-trip", () => {
  const ctx = loadBuildAndHealth();
  let build = ctx.applyMixedArmJointPreset(ctx.defaultLeKiwiBuild());
  assert.equal(build.arm.joint_overrides.shoulder_lift.gear_ratio, "1:345");
  assert.equal(build.arm.joint_overrides.wrist_flex.gear_ratio, "1:191");
  build.arm.joint_overrides.shoulder_lift.gear_ratio = "1:147";
  build.arm.joint_overrides.shoulder_lift.recommended_p = 40;
  build.arm.joint_overrides.wrist_flex.torque_cap_pct = 80;
  const roundTrip = ctx.validateLeKiwiBuild(JSON.parse(JSON.stringify(build)));
  assert.equal(roundTrip.valid, true);
  assert.ok(roundTrip.warnings.some(w => w.code === "GRAVITY_JOINT_FAST_RATIO"));

  const profile = ctx.leKiwiArmHealthProfile(roundTrip.build);
  const config = sampleConfig(20, 600, 500);
  const overVolt = ctx.assessMotorHealth(config, {
    shoulder_lift: {voltage: 12.1, temperature: 30, status: 0, sampled_at: 100},
  }, {now: 150, profile});
  assert.ok(overVolt.some(f => f.code === "OVER_VOLTAGE"));
  assert.ok(overVolt.some(f => f.code === "P_LOW" && f.joint === "shoulder_lift" && f.message.includes("P 40")));

  // Default call without profile preserves exact original behavior (no OVER_VOLTAGE, gripper untouched, P 32)
  const tunedDefault = ctx.recommendedMotorTuning(config);
  assert.equal(tunedDefault.configuration.motors.shoulder_lift.p, 32);
  assert.equal(tunedDefault.configuration.motors.shoulder_lift.active_cap, 1000);
  assert.equal(tunedDefault.configuration.motors.wrist_flex.active_cap, 1000);
  assert.equal(tunedDefault.configuration.motors.gripper.active_cap, 500);

  // Profiled recommendation uses per-joint P and cap overrides
  const tunedProfile = ctx.recommendedMotorTuning(config, {profile});
  assert.equal(tunedProfile.configuration.motors.shoulder_lift.p, 40);
  assert.equal(tunedProfile.configuration.motors.wrist_flex.active_cap, 800);
  assert.equal(tunedProfile.configuration.motors.gripper.active_cap, 500);

  // 12V arm flags 7.4V supply as LOW_VOLTAGE
  const arm12 = ctx.defaultLeKiwiBuild();
  arm12.arm = {...arm12.arm, ...ctx.SO101_MOTOR_PRESETS.sts3215_12v_345, preset: "sts3215_12v_345"};
  const low12 = ctx.assessMotorHealth(sampleConfig(32, 1000, 500), {
    shoulder_lift: {voltage: 7.4, temperature: 30, status: 0, sampled_at: 100},
  }, {now: 150, profile: ctx.leKiwiArmHealthProfile(arm12)});
  assert.ok(low12.some(f => f.code === "LOW_VOLTAGE"));
  assert.ok(!low12.some(f => f.code === "OVER_VOLTAGE"));
});

test("dual USB flags standalone wheel IDs 1/2/3 as warning without blocking", () => {
  const ctx = loadBuildAndHealth();
  const b = ctx.defaultLeKiwiBuild();
  b.chassis.wheel_ids = {left: 1, back: 2, right: 3};
  const res = ctx.validateLeKiwiBuild(b);
  assert.equal(res.valid, true);
  assert.ok(res.warnings.some(w => w.code === "STANDALONE_WHEEL_IDS"));
});

test("student LeKiwi JSON preset loads and validates dual-USB 7.4V arm + 12V omni base", () => {
  const ctx = loadBuildAndHealth();
  const presetPath = path.join(root, "presets", "student-lekiwi-7v4-arm-12v-base.json");
  const raw = JSON.parse(fs.readFileSync(presetPath, "utf8"));
  assert.equal(raw.schema, "lekiwi-build-v1");
  const res = ctx.validateLeKiwiBuild(raw);
  assert.equal(res.valid, true);
  assert.equal(res.errors.length, 0);
  assert.equal(res.build.connection.topology, "dual_usb");
  assert.equal(res.build.arm.nominal_v, 7.4);
  assert.equal(res.build.chassis.nominal_v, 12.0);
  assert.equal(res.wiring.buses.length, 2);
  assert.ok(res.warnings.some(w => w.code === "MIXED_VOLTAGE_DUAL_USB"));
});
