const {test} = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const measured = require("./fixtures/bench-contact-arm-a.json");

const root = path.resolve(__dirname, "..");
const ctx = vm.createContext({atob});
for (const file of ["so101-route-settings.js", "so101-tabletop-model.js", "so101-viewer.js", "bench-geometry.js"]) {
  if (fs.existsSync(path.join(root, file))) vm.runInContext(fs.readFileSync(path.join(root, file), "utf8"), ctx);
}
const model = vm.runInContext("SO101_MODEL", ctx);
const settings = vm.runInContext("SO101_ROUTE_SETTINGS", ctx);
const joints = Object.keys(measured.calibration);
const map = (names, fn) => Object.fromEntries(names.map(name => [name, fn(name)]));
const zero = map(joints, () => 0);
const tick = 2 * Math.PI / 4095;
const registration = {jaw_at_2047_rad: .5, jaw_rad_per_motor_rad: 1};
const envelope = {calibration: measured.calibration, registration};
const diagnostic = {mount_error_m: 0, tracking_rad: zero, extra_mesh_error_m: map(model.joints.map(j => j[2]), () => 0)};
function near(a, b, eps = 1e-10) { assert.ok(Math.abs(a - b) < eps, a + " vs " + b); }

function geometry(source = model, route = settings) {
  assert.equal(typeof ctx.createBenchGeometry, "function", "geometry factory must be available without a DOM");
  return ctx.createBenchGeometry(source, route);
}
function rawPose(raw, reg = registration, directions = measured.directions) {
  assert.equal(typeof ctx.benchRawPose, "function", "registered encoder mapping must exist");
  return ctx.benchRawPose(raw, measured.calibration, directions, reg);
}

// Invented analytic model: the visual rotates x into +z, offsets z again, and
// the joint revolves about local Y, after the origin's yaw through +90 degrees.
function analyticModel() {
  const bytes = Buffer.alloc(18);
  for (let i = 0; i < 3; ++i) bytes.writeInt16LE(1000, i * 6);
  const v = [0, 0, 0];
  return {meshUnit: .001, meshes: {point: bytes.toString("base64")}, links: {
    base_link: [["point", v, v]], arm: [["point", [0, 0, 1], [0, -Math.PI/2, 0]]],
    tip: [["point", v, [0, 0, Math.PI/2]]]
  }, joints: [
    ["elbow_flex", "base_link", "arm", [0, 0, .5], [0, 0, Math.PI/2], [0, 1, 0]],
    ["gripper", "arm", "tip", [0, 0, 4], v, [0, 0, 1]]
  ]};
}
const analyticSettings = {home: {}, limits: {elbow_flex: [-360, 360], gripper: [0, 100]}, gripperAngles: [-5, 5]};
const syntheticProfile = {mount_error_m: 0, tracking_rad: {elbow_flex: 0, gripper: 0}, extra_mesh_error_m: {arm: 0, tip: 0}};

test("raw 2047 anchors all five URDF angles and the explicit jaw independent of UI units", () => {
  const raw = map(joints, () => 2047);
  const baseline = rawPose(raw);
  for (const name of joints.filter(j => j !== "gripper")) near(baseline.angles_rad[name], 0);
  near(baseline.model_pose.shoulder_lift, .7 * 180 / Math.PI);
  near(baseline.angles_rad.gripper, .5);
  const reversed = rawPose({...raw, gripper: 2057}, {...registration, jaw_rad_per_motor_rad: .8}, {...measured.directions, gripper: -1});
  near(reversed.angles_rad.gripper, .5 - 8 * tick);
  near(reversed.model_pose.gripper, 100 * (reversed.angles_rad.gripper - settings.gripperAngles[0]) / (settings.gripperAngles[1] - settings.gripperAngles[0]));
});

test("missing jaw reference, bad direction and unknown or outside readings fail closed", () => {
  const raw = measured.poses.reported_bench_contact;
  assert.throws(() => rawPose(raw, {}), /jaw/i);
  assert.throws(() => rawPose(raw, {...registration, jaw_at_2047_rad: 10}), /jaw/i);
  assert.throws(() => rawPose(raw, registration, {...measured.directions, gripper: 0}), /direction/i);
  assert.throws(() => rawPose({...raw, elbow_flex: 100}), /range/i);
  assert.throws(() => rawPose({...raw, wrist_roll: null}), /read|range/i);
});

test("bench plane follows base mounting surface, exempts fixed base, and checks both jaws", () => {
  const geo = geometry();
  assert.ok(Object.isFrozen(geo));
  near(geo.bench_z_m, -.0024, 1e-6);
  const raw = measured.poses.reported_bench_contact;
  // Legacy jaw convention for this diagnostic only; physical registration remains unknown.
  const span = measured.calibration.gripper.range_max - measured.calibration.gripper.range_min;
  const [lo, hi] = settings.gripperAngles;
  const legacy = {jaw_at_2047_rad: (lo + hi)/2, jaw_rad_per_motor_rad: (hi - lo)/(tick * span)};
  const angles = rawPose(raw, legacy).angles_rad;
  const p = geo.pose(angles, diagnostic);
  assert.equal(Object.hasOwn(p.per_link, "base_link"), false);
  near(p.per_link.gripper_link.nominal_minimum_m + geo.bench_z_m, -.00401, .00002);
  assert.ok(Number.isFinite(p.per_link.moving_jaw_so101_v1_link.minimum_m));
  const changed = geo.pose({...angles, gripper: 1.2}, diagnostic);
  near(changed.per_link.gripper_link.minimum_m, p.per_link.gripper_link.minimum_m);
  assert.ok(Math.abs(changed.per_link.moving_jaw_so101_v1_link.minimum_m - p.per_link.moving_jaw_so101_v1_link.minimum_m) > 1e-4);
});

test("noncommuting visual and joint transforms produce known heights and swept interior minimum", () => {
  const g = geometry(analyticModel(), analyticSettings);
  const start = {elbow_flex: Math.PI / 2, gripper: 0};
  const end = 1.5 * Math.PI;
  const p = g.pose(start, syntheticProfile);
  near(g.pose({...start, elbow_flex: 0}, syntheticProfile).per_link.arm.nominal_minimum_m, 2.5);
  near(p.per_link.arm.nominal_minimum_m, .5);
  assert.equal(p.valid, true);
  assert.equal(g.pose({...start, elbow_flex: end}, syntheticProfile).valid, true);
  near(g.pose({...start, elbow_flex: end}, syntheticProfile).per_link.arm.nominal_minimum_m, .5);
  const s = g.sweep(start, "elbow_flex", end, syntheticProfile, envelope);
  near(s.per_link.arm.nominal_minimum_m, -1.5);
  assert.equal(s.valid, false);
  assert.match(s.reasons.join(" "), /clearance/);
  near(g.sweep({...start, elbow_flex: end}, "elbow_flex", start.elbow_flex, syntheticProfile, envelope).per_link.arm.nominal_minimum_m, -1.5);
});

test("active corridor includes five units, fresh-start tolerance and simultaneous inactive drift", () => {
  const g = geometry(analyticModel(), analyticSettings);
  const start = {elbow_flex: Math.PI / 2, gripper: 0};
  const s = g.sweep(start, "elbow_flex", start.elbow_flex, syntheticProfile, envelope);
  near(s.active_interval_rad[0], start.elbow_flex - 5.5 * Math.PI/180);
  near(s.active_interval_rad[1], start.elbow_flex + 5.5 * Math.PI/180);
  near(s.per_link.arm.corridor_minimum_m, .5 - 2 * Math.sin(5.5 * Math.PI/180));
  const jaw = g.sweep(start, "gripper", 0, syntheticProfile, envelope);
  const jawUnit = tick * (2931 - 1468) / 100;
  near(jaw.active_interval_rad[1], 5.5 * jawUnit);
  assert.ok(jaw.per_link.arm.minimum_m <= .5 - 2 * Math.sin(.5 * Math.PI/180));
  assert.throws(() => g.sweep(start, "gripper", 0, syntheticProfile, {}), /calibration|jaw/i);
});

test("quantization, extra geometry, mount and per-ancestor tracking margins cannot vanish silently", () => {
  const g = geometry(analyticModel(), analyticSettings);
  const a = {elbow_flex: 0, gripper: 0};
  const p = g.pose(a, syntheticProfile);
  const profile = {...syntheticProfile, extra_mesh_error_m: {arm: .002, tip: .004}, mount_error_m: .003, tracking_rad: {elbow_flex: .01, gripper: .02}};
  const lo = g.pose(a, profile);
  const quantization = Math.sqrt(3) * .0005;
  near(p.per_link.arm.mesh_error_m, quantization);
  near(p.per_link.arm.plane_error_m, quantization);
  near(p.per_link.arm.nominal_minimum_m - p.per_link.arm.minimum_m, 2 * quantization);
  assert.ok(p.per_link.arm.minimum_m - lo.per_link.arm.minimum_m >= .005 + 2 * 2 * Math.sin(.005) - 1e-12);
  assert.throws(() => g.pose(a, {...profile, tracking_rad: {elbow_flex: 0}}), /gripper/);
  assert.throws(() => g.pose(a, {...profile, mount_error_m: -.001}), /mount/);
  assert.throws(() => g.pose(a, {...profile, extra_mesh_error_m: {arm: 0}}), /tip/);
});

test("nominal recovery requires each low vertex to rise throughout the arc", () => {
  const m = analyticModel();
  const v = [0, 0, 0];
  m.links.base_link = [["point", v, v]];
  // At q=0 the first two vertices have z=0. Both appear in the same link.
  // Rotation about Y raises the first (-X) and lowers the second (+X).
  m.links.arm = [["point", [-2, 0, 0], v], ["point", v, v]];
  m.joints[0][3] = v;
  m.joints[0][4] = v;
  const check = (q, end) => {
    const g = geometry(m, analyticSettings);
    assert.equal(typeof g.recoverySweep, "function");
    return g.recoverySweep({elbow_flex:q, gripper:0}, "elbow_flex", end, syntheticProfile, envelope);
  };
  const split = check(0, .01);
  assert.equal(split.valid, false);
  assert.equal(split.per_link.arm.low_vertices, 2);
  assert.ok(split.per_link.arm.minimum_gain_m < 0);
  m.links.arm.pop();
  const rising = check(0, .01);
  assert.equal(rising.valid, true);
  assert.equal(rising.full_envelope.valid, false);
  assert.equal(rising.contract, "nominal_supervised");
  assert.equal(rising.per_link.arm.low_vertices, 1);
  // The endpoint rises, but the arc passes its crest and descends before arrival.
  const crest = check(0, 2);
  assert.ok(crest.per_link.arm.minimum_gain_m > 0);
  assert.equal(crest.valid, false);
  // A previously clear vertex descends through the plane and clears it again.
  m.links.arm.push(["point", [1, 0, .02], v]);
  assert.ok(check(0, 1.5*Math.PI).per_link.arm.new_contact_vertices > 0);
  // Even 2 mm of initial penetration exceeds the 1.73 mm quantization band.
  m.links.arm = [["point", [-2, 0, -.002], v]];
  assert.equal(check(0, .01).valid, false);
});

let audit;
function readAudit() {
  const entry = path.join(root, "scripts/check-bench-feasibility.cjs");
  assert.ok(fs.existsSync(entry), "offline feasibility audit must exist");
  return audit ??= JSON.parse(require("node:child_process").execFileSync(process.execPath, [entry], {encoding: "utf8"}));
}

test("offline proof covers every positive and negative integer first target using a feasible common-start witness", () => {
  const result = readAudit();
  assert.equal(result.outcome, "no_permitted_first_edge");
  assert.equal(result.registration_verified, false);
  assert.equal(result.directions.length, 12);
  assert.equal(result.directions.reduce((n, row) => n + row.bounded_targets, 0), 352);
  for (const row of result.directions) {
    assert.ok(row.witness.fixed_jaw_clearance_m < result.poses.reported_bench_contact.per_link.gripper_link.nominal_minimum_m - .0001);
    assert.ok(Math.abs(row.witness.delta_ticks) <= row.witness.allowed_ticks);
    assert.ok(row.envelope_minimum_m <= row.nominal_swept_minimum_m);
  }
  assert.ok(result.directions.some(row => row.nominal_fixed_jaw_end_m > 0));
  assert.ok(result.poses.latest_supported_torque_off_read.per_link.gripper_link);
});

test("joint's origin rotates its local axis before motion in the parent frame", () => {
  const m = analyticModel();
  m.joints[0][4] = [Math.PI/2, 0, 0]; // local Y points along world Z
  m.links.arm[0][1] = [0, 0, 0];
  m.links.arm[0][2] = [0, 0, 0]; // local point is +X
  const g = geometry(m, analyticSettings);
  for (const elbow_flex of [0, .7, Math.PI/2, 2.3]) {
    near(g.pose({elbow_flex, gripper: 0}, syntheticProfile).per_link.arm.nominal_minimum_m, .5);
  }
});

test("latest supported torque-off read has its own conditional first-edge audit", () => {
  const r = readAudit();
  const latest = r.latest_supported;
  assert.ok(latest, "separate second-pose first-edge results must exist");
  assert.equal(latest.directions.length, 12);
  assert.equal(latest.outcome, "no_permitted_first_edge");
  assert.equal(latest.directions.reduce((n, d) => n + d.bounded_targets, 0), 352);
  for (const row of latest.directions) {
    assert.equal(row.targets?.length, row.bounded_targets, "one sweep per bounded raw target");
    for (const [index, t] of row.targets.entries()) {
      assert.equal(t.raw, row.first_raw + index * row.sign);
      assert.ok(t.minimum_m <= t.nominal_swept_minimum_m);
    }
    assert.ok(row.witness.fixed_jaw_clearance_m < r.poses.latest_supported_torque_off_read.per_link.gripper_link.nominal_minimum_m);
    const j = row.witness.joint, tick = row.witness.raw;
    assert.equal(tick, measured.poses.latest_supported_torque_off_read[j] + row.witness.delta_ticks);
    assert.ok(tick >= measured.calibration[j].range_min && tick <= measured.calibration[j].range_max);
  }
});
