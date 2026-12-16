"use strict";

// Nominal central distal feature of wrist_roll_follower_so101_v1.stl: packed
// vertex [-13, 0, 132] transformed into gripper_link. Mark the corresponding
// fixed-body feature physically; the correspondence is approximate, unverified.
const BENCH_MAP_MARKER = Object.freeze({id: "gripper-fixed-v1", link: "gripper_link",
  local_xyz_m: Object.freeze([-.0104, -.000217934, -.104650294])});
const BENCH_MAP_JOINTS = Object.freeze(["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]);

function benchMapVector(value) {
  if (!Array.isArray(value) || value.length !== 3 || !value.every(Number.isFinite)) throw new Error("Expected a finite 3D point.");
  return value;
}
function benchMapPoint(geometry, raw, configuration, registration) {
  const angles = geometry.rawPose(raw, configuration?.calibration, configuration?.directions, registration).angles_rad;
  return geometry.linkPoint(angles, BENCH_MAP_MARKER.link, BENCH_MAP_MARKER.local_xyz_m);
}
function fitBenchMap(points) {
  if (!Array.isArray(points) || points.length !== 3) throw new Error("Exactly three contacts are required.");
  points.forEach(benchMapVector);
  const sub = (a,b) => a.map((v,i) => v-b[i]);
  const a = sub(points[1], points[0]), b = sub(points[2], points[0]);
  const distances = [Math.hypot(...a), Math.hypot(...b), Math.hypot(...sub(points[2],points[1]))];
  if (distances.some(d => !Number.isFinite(d) || d < .05)) throw new Error("Contacts must be at least 50 mm apart.");
  let n = [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
  const magnitude = Math.hypot(...n);
  if (!Number.isFinite(magnitude) || magnitude / Math.max(...distances) < .02) throw new Error("Contact triangle altitude must be at least 20 mm.");
  n = n.map(v => v / magnitude);
  if (n[2] < 0) n = n.map(v => -v);
  if (n[2] < Math.cos(15 * Math.PI / 180) - 1e-15) throw new Error("Estimated bench tilt exceeds 15 degrees.");
  const offset_m = n.reduce((sum,v,i) => sum + v*points[0][i],0);
  if (!Number.isFinite(offset_m)) throw new Error("Invalid plane offset.");
  return {normal:n, offset_m};
}
function checkBenchMapPoint(plane, point) {
  benchMapVector(point);
  const n = benchMapVector(plane?.normal);
  if (!Number.isFinite(plane.offset_m) || Math.abs(Math.hypot(...n)-1) > 1e-8 || n[2] < Math.cos(15*Math.PI/180)-1e-15) throw new Error("Invalid bench plane.");
  const distance = n.reduce((sum,v,i) => sum + v*point[i],0) - plane.offset_m;
  if (!Number.isFinite(distance)) throw new Error("Invalid check distance.");
  return distance;
}

// Imported records are historical, unverified evidence, never motion authority.
function validateBenchMap(record) {
  const fail = () => { throw new Error("Invalid bench map evidence or identity."); };
  const object = v => v !== null && typeof v === "object" && !Array.isArray(v);
  const text = v => typeof v === "string" && v.trim().length > 0 && v.length <= 256;
  const finiteTree = (v, depth = 0) => {
    if (depth > 20) fail();
    if (typeof v === "number" && !Number.isFinite(v)) fail();
    if (v && typeof v === "object") for (const child of Object.values(v)) finiteTree(child, depth + 1);
    else if (!["string", "number", "boolean"].includes(typeof v) && v !== null) fail();
  };
  if (!object(record)) fail();
  finiteTree(record);
  if (record.schema_version !== 1 || record.status !== "estimate_unverified" || !["A","B"].includes(record.arm) ||
      !text(record.profile_id) || typeof record.captured_at !== "string" || !Number.isFinite(Date.parse(record.captured_at))) fail();
  const id = record.identity;
  if (!object(id) || !object(id.calibration) || !object(id.directions) || !object(id.direction_verified) ||
      typeof id.model_fingerprint !== "string" || !/^[0-9a-f]{64}$/i.test(id.model_fingerprint) || !text(id.mount_label) ||
      !object(id.registration) || !Number.isFinite(id.registration.jaw_at_2047_rad) ||
      !Number.isFinite(id.registration.jaw_rad_per_motor_rad) || id.registration.jaw_rad_per_motor_rad <= 0 ||
      !object(id.marker) || id.marker.id !== BENCH_MAP_MARKER.id || id.marker.link !== BENCH_MAP_MARKER.link ||
      !Array.isArray(id.marker.local_xyz_m) || id.marker.local_xyz_m.length !== 3 ||
      !id.marker.local_xyz_m.every((v,i) => v === BENCH_MAP_MARKER.local_xyz_m[i])) fail();
  for (const [index,joint] of BENCH_MAP_JOINTS.entries()) {
    const cal = id.calibration[joint];
    if (!object(cal) || cal.id !== index+1 || ![0,1].includes(cal.drive_mode) ||
        !Number.isInteger(cal.homing_offset) || Math.abs(cal.homing_offset) > 2047 ||
        !Number.isInteger(cal.range_min) || !Number.isInteger(cal.range_max) ||
        cal.range_min < 0 || cal.range_max > 4095 || cal.range_min >= cal.range_max ||
        cal.range_min > 2047 || cal.range_max < 2047 || ![1,-1].includes(id.directions[joint]) ||
        typeof id.direction_verified[joint] !== "boolean") fail();
  }
  const raw = values => {
    if (!object(values) || Object.keys(values).length !== BENCH_MAP_JOINTS.length) fail();
    for (const joint of BENCH_MAP_JOINTS) {
      const cal = id.calibration[joint], value = values[joint];
      if (!Number.isInteger(value) || value < cal.range_min || value > cal.range_max) fail();
    }
  };
  const sample = value => {
    if (!object(value) || !Array.isArray(value.scans) || value.scans.length !== 3) fail();
    benchMapVector(value.point_m); raw(value.raw_median);
    let previous = -Infinity;
    for (const scan of value.scans) {
      if (!object(scan) || !Number.isFinite(scan.at_ms) || scan.at_ms < 0 || scan.at_ms < previous) fail();
      previous = scan.at_ms; raw(scan.raw);
    }
    if (value.scans[2].at_ms - value.scans[0].at_ms < 1000) fail();
    for (const joint of BENCH_MAP_JOINTS) {
      const readings = value.scans.map(s => s.raw[joint]).sort((a,b)=>a-b);
      const scale = joint === "gripper" ? 100 / (id.calibration[joint].range_max-id.calibration[joint].range_min) : 360 / 4095;
      if (value.raw_median[joint] !== readings[1] || (readings[2]-readings[0])*scale > .5 + 1e-12) fail();
    }
  };
  if (!Array.isArray(record.contacts) || record.contacts.length !== 3) fail();
  record.contacts.forEach(sample);
  // Validate the supplied plane shape but never trust its derived values.
  checkBenchMapPoint(record.plane, [0,0,0]);
  const plane = fitBenchMap(record.contacts.map(c => c.point_m));
  if (record.check !== undefined) {
    sample(record.check);
    if (!Number.isFinite(record.check.distance_m)) fail();
  }
  const copy = JSON.parse(JSON.stringify(record));
  copy.plane = plane;
  if (copy.check) copy.check.distance_m = checkBenchMapPoint(plane,copy.check.point_m);
  return copy;
}
