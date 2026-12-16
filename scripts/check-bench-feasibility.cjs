// Offline fixture analysis only. No browser, hardware, goals or controller writes.
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const fixture = require("../tests/fixtures/bench-contact-arm-a.json");
const ctx = vm.createContext({atob});
for (const name of ["so101-route-settings.js", "so101-tabletop-model.js", "so101-viewer.js", "bench-geometry.js"]) {
  vm.runInContext(fs.readFileSync(path.join(__dirname, "..", name), "utf8"), ctx);
}
const geometry = vm.runInContext("createBenchGeometry(SO101_MODEL, SO101_ROUTE_SETTINGS)", ctx);
const model = vm.runInContext("SO101_MODEL", ctx), settings = vm.runInContext("SO101_ROUTE_SETTINGS", ctx);
const {calibration, directions} = fixture;
const joints = Object.keys(calibration), tickRad = 2*Math.PI/4095;
const jawSpan = calibration.gripper.range_max - calibration.gripper.range_min;
const [lo, hi] = settings.gripperAngles;
// Precisely reproduce the legacy normalized-jaw diagnostic (even its slope).
// Fixed-jaw and proximal results below are independent of both these parameters.
const registration = {jaw_at_2047_rad: (lo + hi)/2, jaw_rad_per_motor_rad: (hi - lo)/(jawSpan * tickRad)};
const profile = {
  // Illustrative extra allowances, no unattended physical acceptance implication.
  mount_error_m: .001,
  tracking_rad: Object.fromEntries(joints.map(j => [j, .25*Math.PI/180])),
  extra_mesh_error_m: Object.fromEntries(model.joints.map(j => [j[2], 0]))
};
const envelope = {calibration, registration};
function angles(raw) { return ctx.benchRawPose(raw, calibration, directions, registration).angles_rad; }
function pose(raw) { return geometry.pose(angles(raw), profile); }
const poses = Object.fromEntries(Object.entries(fixture.poses).map(([name, raw]) => [name, pose(raw)]));
function scale(j) { return j === "gripper" ? 100 / jawSpan : 360/4095; }
function inRange(j, raw) { return raw >= calibration[j].range_min && raw <= calibration[j].range_max; }

// Finite, reachable *in the monitored contract* counterexamples. At the actual
// start the active interval contains start +/- pathMargin for every target. An
// inactive joint may drift by tolerance while the active joint remains at start.
// Moving a rotary joint with the other five held fixed suffices to disprove
// "no deepening" as soon as any initially contacting fixed-jaw region worsens.
function counterexample(active, start, fixedJawStart) {
  for (const j of [active, ...joints.filter(j => j !== active)]) {
    const allowed = j === active ? Math.max(1, Math.floor(5/scale(j))) : Math.floor(.5/scale(j));
    for (const delta of [-allowed, allowed]) {
      const value = start[j] + delta;
      if (!delta || !inRange(j, value)) continue;
      const p = pose({...start, [j]: value});
      if (p.reasons.some(reason => reason.includes("model limits"))) continue;
      const clearance = p.per_link.gripper_link.nominal_minimum_m;
      if (fixedJawStart < 0 && clearance < fixedJawStart - .0001) {
        return {joint: j, raw: value, delta_ticks: delta, allowed_ticks: allowed, fixed_jaw_clearance_m: clearance};
      }
    }
  }
  return null;
}

function inspectStart(name) {
  const start = fixture.poses[name], startAngles = angles(start);
  const fixedJawStart = poses[name].per_link.gripper_link.nominal_minimum_m;
  const rows = [];
  for (const active of joints) {
    const witness = counterexample(active, start, fixedJawStart);
    for (const sign of [-1, 1]) {
      const targets = [];
      for (let d = 1; d * scale(active) <= 2.5 && inRange(active, start[active] + sign*d); d++) {
        targets.push(start[active] + sign*d);
      }
      if (!targets.length) continue;
      const endRaw = targets.at(-1);
      const endpoint = {...start, [active]: endRaw};
      const endAngles = angles(endpoint);
      const endPose = geometry.pose(endAngles, profile);
      const checkedTargets = targets.map(raw => {
        const angle = angles({...start, [active]: raw})[active];
        const swept = geometry.sweep(startAngles, active, angle, profile, envelope);
        return {raw, nominal_swept_minimum_m: swept.nominal_minimum_m, minimum_m: swept.minimum_m,
          closest_link: swept.closest_link};
      });
      const last = checkedTargets.at(-1);
      rows.push({joint: active, sign, bounded_targets: targets.length, first_raw: targets[0], last_raw: endRaw,
        nominal_fixed_jaw_end_m: endPose.per_link.gripper_link.nominal_minimum_m,
        nominal_swept_minimum_m: last.nominal_swept_minimum_m, envelope_minimum_m: last.minimum_m,
        closest_link: last.closest_link, witness, targets: checkedTargets});
    }
  }
  const proven = rows.length === 12 && rows.every(row => row.witness);
  return {outcome: proven ? "no_permitted_first_edge" : "inconclusive", directions: rows};
}

const historical = inspectStart("reported_bench_contact");
const latest = inspectStart("latest_supported_torque_off_read");
console.log(JSON.stringify({...historical, registration_verified: false, diagnostic_jaw: registration,
  illustrative_profile: profile, bench_z_m: geometry.bench_z_m, poses, latest_supported: latest}, null, 2));
if ([historical, latest].some(result => result.outcome === "inconclusive")) process.exitCode = 2;
