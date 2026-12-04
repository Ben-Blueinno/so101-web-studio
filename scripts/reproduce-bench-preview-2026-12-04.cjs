// Offline reproduction of one recorded preview; never connects to hardware.
const fs = require('node:fs');
const path = require('node:path');
const root = path.resolve(__dirname, '..');
const sources = ['so101-route-settings.js', 'so101-tabletop-model.js', 'so101-viewer.js', 'bench-geometry.js', 'bench-planner.js'];
const api = Function(sources.map(name => fs.readFileSync(path.join(root, name), 'utf8')).join('\n') + `
  return {model:SO101_MODEL, settings:SO101_ROUTE_SETTINGS,
    geo:createBenchGeometry(SO101_MODEL,SO101_ROUTE_SETTINGS), build:buildBenchPlan,
    registration:defaultBenchRegistration(SO101_MODEL,SO101_ROUTE_SETTINGS)};`)();
const records = {
  shoulder_pan: [1, -1879, 774, 3137], shoulder_lift: [2, -1258, 828, 3234],
  elbow_flex: [3, 867, 924, 3127], wrist_flex: [4, 1747, 949, 3251],
  wrist_roll: [5, 1963, 0, 4095], gripper: [6, 1262, 1523, 2993],
};
const calibration = Object.fromEntries(Object.entries(records).map(([joint, [id, homing_offset, range_min, range_max]]) =>
  [joint, {id, drive_mode: 0, homing_offset, range_min, range_max}]));
// Reproduces the displayed calculation; the physical sign and registration
// have not been measured or independently validated.
const directions = Object.fromEntries(Object.keys(records).map(joint => [joint, 1]));
const start = {shoulder_pan: 2062, shoulder_lift: 2032, elbow_flex: 2501, wrist_flex: 2508, wrist_roll: 2046, gripper: 1972};
const goal = {shoulder_pan: 2047, shoulder_lift: 2047, elbow_flex: 2047, wrist_flex: 2047, wrist_roll: 2046, gripper: 2047};
async function main() {
  const cfg = {calibration, directions};
  const mapped = api.geo.rawPose(start, calibration, directions, api.registration);
  const pose = api.geo.pose(mapped.angles_rad, api.registration);
  const plan = await api.build(cfg, start, goal, api.registration, api.geo);
  const mm = value => Number((value * 1000).toFixed(3));
  const gripper = pose.per_link.gripper_link;
  const jaw = pose.per_link.moving_jaw_so101_v1_link;
  const result = {
    registration_status: api.registration.status,
    model_reasons: pose.reasons,
    nominal_mm: mm(pose.nominal_minimum_m), conservative_mm: mm(pose.minimum_m),
    closest_link: pose.closest_link,
    gripper_body_nominal_mm: mm(gripper.nominal_minimum_m), jaw_nominal_mm: mm(jaw.nominal_minimum_m),
    gripper_uncertainty_mm: {mesh: mm(gripper.mesh_error_m), plane: mm(gripper.plane_error_m), tracking: mm(gripper.tracking_error_m)},
    calibrated_raw_limits_contain_start: Object.entries(start).every(([joint, raw]) => raw >= calibration[joint].range_min && raw <= calibration[joint].range_max),
    plan: {outcome: plan.outcome, reason: plan.reason, search_checks: plan.search_checks, steps: plan.steps.length},
  };
  console.log(JSON.stringify(result, null, 2));
  if (Math.abs(pose.nominal_minimum_m - (-0.012935366066049604)) > 1e-10 ||
      Math.abs(pose.minimum_m - (-0.02926568405975709)) > 1e-10 ||
      pose.closest_link !== 'gripper_link' || pose.reasons.some(reason => reason.includes('model limits')) ||
      !result.calibrated_raw_limits_contain_start || plan.outcome !== 'no_checked_route' ||
      plan.reason !== 'Starting penetration exceeds the shallow contact depth band.' || plan.steps.length !== 0) process.exitCode = 1;
}
main().catch(error => { console.error(error); process.exitCode = 1; });
