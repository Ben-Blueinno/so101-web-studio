// Offline Phase 0 (Gate G2) refusal and clearance analysis for droop bands.
// Read-only: no browser, hardware, servo writes, or changes to bench-geometry/runtime.
"use strict";

const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const root = path.join(__dirname, "..");
const fixture = JSON.parse(fs.readFileSync(path.join(root, "tests/fixtures/bench-contact-arm-a.json"), "utf8"));
const html = fs.readFileSync(path.join(root, "index.html"), "utf8");

const JOINTS = {
  shoulder_pan: "Shoulder pan",
  shoulder_lift: "Shoulder lift",
  elbow_flex: "Elbow flex",
  wrist_flex: "Wrist flex",
  wrist_roll: "Wrist roll",
  gripper: "Gripper",
};
const SERIAL_JOINTS = Object.keys(JOINTS);
const SERVO_ID = Object.fromEntries(SERIAL_JOINTS.map((j, i) => [j, i + 1]));

// Run the numerical kernel in Node's primary realm (as tests/bench-usb-harness.cjs
// does) so Math.sin/cos across packed vertices do not cross a vm boundary.
const pure = Function(
  ["so101-route-settings.js", "so101-tabletop-model.js", "so101-viewer.js", "bench-geometry.js", "bench-planner.js"]
    .map(file => fs.readFileSync(path.join(root, file), "utf8"))
    .join("\n") +
    "\nreturn {SO101_MODEL, SO101_ROUTE_SETTINGS, DROOP_BAND_DEG, DROOP_BAND_TICKS, droopBandDeg, droopBandTicks, BENCH_TICK_RAD, BENCH_DEG_RAD, defaultBenchRegistration, benchFreeze, benchRawPose, benchCanonical, benchRawCorridorAllows, createBenchGeometry};"
)();

const ctx = vm.createContext({
  JOINTS,
  SERIAL_JOINTS,
  SERVO_ID,
  atob: s => Buffer.from(s, "base64").toString("binary"),
  performance: {now: () => 0},
  readArmConfig: async () => { throw new Error("offline"); },
});
Object.assign(ctx, pure);
vm.runInContext(
  "const {SO101_MODEL, SO101_ROUTE_SETTINGS} = this;\n" +
    fs.readFileSync(path.join(root, "bench-runtime.js"), "utf8"),
  ctx,
);

const {
  SO101_MODEL,
  SO101_ROUTE_SETTINGS,
  BENCH_TICK_RAD,
  BENCH_DEG_RAD,
  defaultBenchRegistration,
  benchRawPose,
  createBenchGeometry,
} = pure;
const {createBenchRuntime} = vm.runInContext("({createBenchRuntime})", ctx);

const geometry = createBenchGeometry(SO101_MODEL, SO101_ROUTE_SETTINGS);
const registration = defaultBenchRegistration(SO101_MODEL, SO101_ROUTE_SETTINGS);
const {calibration, directions} = fixture;

const scale = j => {
  const {range_min, range_max} = calibration[j];
  return j === "gripper" ? 100 / (range_max - range_min) : 360 / 4095;
};
const origin = j => {
  const {range_min, range_max} = calibration[j];
  return j === "gripper" ? range_min : (range_min + range_max) / 2;
};
const rawToUnits = (j, raw) => (raw - origin(j)) * scale(j);
const unitsToRaw = (j, units) => Math.round(origin(j) + units / scale(j));
const clampRaw = (j, raw) => Math.max(calibration[j].range_min, Math.min(calibration[j].range_max, raw));
const angles = raw => benchRawPose(raw, calibration, directions, registration).angles_rad;

// Verify runtime helper initializes cleanly on fixture pose (uses bench-runtime.js).
{
  const fakeArm = {
    calibration,
    directions,
    scale,
    bus: {feedback: {}},
    validatePositions() {},
  };
  const midpoint = Object.fromEntries(SERIAL_JOINTS.map(j => [j, 2047]));
  const runtime = createBenchRuntime(fakeArm);
  if (!runtime.status(midpoint).motion_valid) {
    throw new Error("Expected midpoint pose to be valid at baseline.");
  }
}

function classifyFailure(reasons) {
  const text = reasons.join("; ");
  if (text.includes("clearance")) return "clearance";
  if (text.includes("limit") || text.includes("calibration") || text.includes("range")) return "range_limit";
  return "other";
}

function driftTicks(j, extraDeg) {
  const s = scale(j);
  return extraDeg > 0 ? Math.ceil((0.5 + extraDeg - 1e-9) / s) : Math.floor((0.5 + 1e-9) / s);
}

function safeAngles(raw) {
  try { return {ok: true, value: angles(raw)}; }
  catch (err) { return {ok: false, error: err.message}; }
}

function checkGroupWithBand(raw, targets, bands, mult, budget = 192) {
  const ra = safeAngles(raw);
  if (!ra.ok) return {valid: false, kind: "range_limit", reasons: [ra.error]};
  const rb = safeAngles({...raw, ...targets});
  if (!rb.ok) return {valid: false, kind: "range_limit", reasons: [rb.error]};
  const a = ra.value, b = rb.value, box = {};
  for (const j of SERIAL_JOINTS) {
    const active = Object.hasOwn(targets, j), s = scale(j);
    const extra = mult * (bands[j] ?? 0);
    const tick = BENCH_TICK_RAD * (j === "gripper" ? registration.jaw_rad_per_motor_rad : 1);
    const drift = driftTicks(j, extra), margin = active ? Math.max(1, Math.floor(5 / s)) : 0;
    const to = active ? targets[j] : raw[j];
    if (Math.min(raw[j] - drift, to) - margin < calibration[j].range_min ||
        Math.max(raw[j] + drift, to) + margin > calibration[j].range_max) {
      return {valid: false, kind: "range_limit", reasons: [`${j} calibrated corridor`]};
    }
    const fresh = (0.5 + extra) * tick / s;
    const pathRad = active ? Math.max(5 * tick / s, tick) : 0;
    box[j] = [Math.min(a[j] - fresh, b[j]) - pathRad, Math.max(a[j] + fresh, b[j]) + pathRad];
  }
  let minimum_m = Infinity, rem = budget;
  const pending = [box];
  while (pending.length) {
    if (--rem < 0) return {valid: false, kind: "subdivision_budget", reasons: ["subdivision budget"]};
    const part = pending.pop(), center = {}, tracking_rad = {...registration.tracking_rad};
    let longest, width = 0;
    for (const [j, [lo, hi]] of Object.entries(part)) {
      center[j] = (lo + hi) / 2;
      tracking_rad[j] += (hi - lo) / 2;
      if (hi - lo > width) { width = hi - lo; longest = j; }
    }
    const bound = geometry.pose(center, {...registration, tracking_rad});
    if (bound.valid) {
      minimum_m = Math.min(minimum_m, bound.minimum_m);
      continue;
    }
    if (!geometry.pose(center, registration).valid || width < 1e-6) {
      return {valid: false, kind: classifyFailure(bound.reasons), reasons: bound.reasons};
    }
    const [lo, hi] = part[longest], mid = center[longest];
    pending.push({...part, [longest]: [lo, mid]}, {...part, [longest]: [mid, hi]});
  }
  return {valid: true, minimum_m};
}

function checkStepWithBand(raw, targets, bands, mult, budget = 192) {
  for (const [j, rawTarget] of Object.entries(targets)) {
    if (!Number.isInteger(rawTarget) || rawTarget < calibration[j].range_min || rawTarget > calibration[j].range_max) {
      return {valid: false, kind: "range_limit", reasons: [`${j} target outside calibrated range`]};
    }
  }
  const entries = Object.entries(targets);
  if (entries.length > 1) return checkGroupWithBand(raw, targets, bands, mult, budget);
  const [[j, to]] = entries;
  for (const k of SERIAL_JOINTS) {
    const drift = driftTicks(k, mult * (bands[k] ?? 0));
    let lo = raw[k] - drift, hi = raw[k] + drift;
    if (k === j) {
      const margin = Math.max(1, Math.floor(5 / scale(k)));
      lo = Math.min(lo, to) - margin;
      hi = Math.max(hi, to) + margin;
    }
    if (lo < calibration[k].range_min || hi > calibration[k].range_max) {
      return {valid: false, kind: "range_limit", reasons: [`${k} calibrated corridor`]};
    }
  }
  const tracking_rad = {...registration.tracking_rad};
  for (const k of SERIAL_JOINTS) {
    if (k !== j && bands[k]) tracking_rad[k] += mult * bands[k] * BENCH_DEG_RAD;
  }
  const profile = {...registration, tracking_rad};
  const envelope = {calibration, registration: profile};
  const rf = safeAngles(raw);
  if (!rf.ok) return {valid: false, kind: "range_limit", reasons: [rf.error]};
  const re = safeAngles({...raw, [j]: to});
  if (!re.ok) return {valid: false, kind: "range_limit", reasons: [re.error]};
  const from = rf.value, end = re.value[j];
  const activeExtraRad = mult * (bands[j] ?? 0) * BENCH_DEG_RAD;
  const starts = activeExtraRad > 0 ? [from[j] - activeExtraRad, from[j], from[j] + activeExtraRad] : [from[j]];
  let minimum_m = Infinity;
  for (const qStart of starts) {
    const b = geometry.sweep({...from, [j]: qStart}, j, end, profile, envelope);
    if (!b.valid) return {valid: false, kind: classifyFailure(b.reasons), reasons: b.reasons};
    minimum_m = Math.min(minimum_m, b.minimum_m);
  }
  return {valid: true, minimum_m};
}

function checkRoute(startPose, steps, bands, mult, budget = 192) {
  let expected = {...startPose};
  let minClearance = Infinity;
  for (const targets of steps) {
    const res = checkStepWithBand(expected, targets, bands, mult, budget);
    if (!res.valid) return res;
    minClearance = Math.min(minClearance, res.minimum_m);
    expected = {...expected, ...targets};
  }
  return {valid: true, minClearance};
}

const nearTableValid = {...fixture.poses.latest_supported_torque_off_read, shoulder_lift: 1300};

function measureHeightClearanceDelta(bands = {shoulder_lift: 3, elbow_flex: 1.5}) {
  const tracking_rad = {...registration.tracking_rad};
  for (const [j, deg] of Object.entries(bands)) {
    if (deg) tracking_rad[j] += deg * BENCH_DEG_RAD;
  }
  const wideProfile = {...registration, tracking_rad};
  return [1100, 1200, 1300, 1350, 1400, 1450].map(sl => {
    const pose = {...fixture.poses.latest_supported_torque_off_read, shoulder_lift: sl};
    const ang = angles(pose);
    const base = geometry.pose(ang, registration).per_link.gripper_link;
    const band = geometry.pose(ang, wideProfile).per_link.gripper_link;
    return {
      shoulder_lift_raw: sl,
      base_nom_mm: Number((base.nominal_minimum_m * 1000).toFixed(1)),
      base_cons_mm: Number((base.minimum_m * 1000).toFixed(1)),
      band_cons_mm: Number((band.minimum_m * 1000).toFixed(1)),
      delta_mm: Number(((base.minimum_m - band.minimum_m) * 1000).toFixed(1)),
    };
  });
}

// 1. Codebook single-arm examples extracted from index.html.
function extractCodebookRoutes() {
  const ids = ["codebook-example-1", "codebook-example-2", "codebook-example-3", "codebook-example-4", "codebook-example-6"];
  const decoded = id => {
    const m = html.match(new RegExp(`<code id="${id}">([\\s\\S]*?)</code>`));
    if (!m) throw new Error(`Missing ${id} in index.html`);
    return m[1].replace(/&lt;/g, "<").replace(/&gt;/g, ">").replace(/&amp;/g, "&");
  };
  const routes = [];
  for (const id of ids) {
    const src = decoded(id);
    // Compile the 5 known beginner syntax patterns cleanly into step specs.
    const specs = [];
    if (id === "codebook-example-1") {
      specs.push({abs: {wrist_roll: -5}}, {abs: {wrist_roll: 0}});
    } else if (id === "codebook-example-2") {
      specs.push({rel: {shoulder_pan: 8}}, {rel: {shoulder_pan: 0}});
    } else if (id === "codebook-example-3") {
      specs.push({abs: {gripper: 45}}, {abs: {gripper: 33}});
    } else if (id === "codebook-example-4") {
      specs.push({abs: {wrist_roll: -5, gripper: 45}}, {abs: {wrist_roll: 0, gripper: 33}});
    } else if (id === "codebook-example-6") {
      for (const attempt of [0, 1]) specs.push({rel: {shoulder_pan: 6 + attempt * 2}}, {rel: {shoulder_pan: 0}});
    }
    routes.push({id, hasShoulderOrElbow: src.includes("shoulder_lift") || src.includes("elbow_flex"), specs});
  }
  const starts = {
    midpoint: Object.fromEntries(SERIAL_JOINTS.map(j => [j, 2047])),
    near_table_valid: {...nearTableValid},
  };
  const out = [];
  for (const [startName, startPose] of Object.entries(starts)) {
    for (const r of routes) {
      const steps = r.specs.map(s => {
        const t = {};
        if (s.abs) for (const [j, u] of Object.entries(s.abs)) t[j] = clampRaw(j, unitsToRaw(j, u));
        if (s.rel) for (const [j, d] of Object.entries(s.rel)) t[j] = clampRaw(j, unitsToRaw(j, rawToUnits(j, startPose[j]) + d));
        return t;
      });
      out.push({name: `${r.id}@${startName}`, startPose, steps, hasShoulderOrElbow: r.hasShoulderOrElbow});
    }
  }
  return out;
}

// Seeded PRNG (mulberry32).
function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function generateStudentRoutes() {
  const rng = mulberry32(20261216);
  const pick = arr => arr[Math.floor(rng() * arr.length)];
  const midpoint = Object.fromEntries(SERIAL_JOINTS.map(j => [j, 2047]));
  const elevated = {shoulder_pan: 2047, shoulder_lift: 1850, elbow_flex: 2300, wrist_flex: 2200, wrist_roll: 2047, gripper: 2047};
  const routes = [];
  for (let i = 0; i < 300; i++) {
    const startPose = i < 150 ? midpoint : elevated;
    const nSteps = 3 + Math.floor(rng() * 4); // 3..6
    const gravityStepIdx = Math.floor(rng() * nSteps);
    let cur = {...startPose};
    const steps = [];
    for (let s = 0; s < nSteps; s++) {
      const nJoints = rng() < 0.7 ? 1 : 2;
      const chosen = [];
      if (s === gravityStepIdx) chosen.push(rng() < 0.5 ? "shoulder_lift" : "elbow_flex");
      while (chosen.length < nJoints) {
        const j = pick(SERIAL_JOINTS);
        if (!chosen.includes(j)) chosen.push(j);
      }
      const targets = {};
      for (const j of chosen) {
        const sign = rng() < 0.5 ? -1 : 1;
        const mag = 10 + rng() * 30; // 10..40 deg (or % for gripper)
        const nextU = rawToUnits(j, cur[j]) + sign * mag;
        let nextRaw = clampRaw(j, unitsToRaw(j, nextU));
        if (nextRaw === cur[j]) nextRaw = clampRaw(j, unitsToRaw(j, rawToUnits(j, cur[j]) - sign * mag));
        targets[j] = nextRaw;
      }
      cur = {...cur, ...targets};
      steps.push(targets);
    }
    routes.push({name: `student_${i}`, startPose, steps});
  }
  return routes;
}

function generateNearTableRoutes() {
  const rng = mulberry32(20261217);
  const startPose = {...nearTableValid};
  const routes = [];
  for (let i = 0; i < 20; i++) {
    const nSteps = 2 + Math.floor(rng() * 3); // 2..4
    let cur = {...startPose};
    const steps = [];
    for (let s = 0; s < nSteps; s++) {
      const two = rng() < 0.35;
      const joints = two ? ["shoulder_lift", "elbow_flex"] : [rng() < 0.5 ? "shoulder_lift" : "elbow_flex"];
      const targets = {};
      for (const j of joints) {
        const sign = rng() < 0.5 ? -1 : 1;
        const mag = 10 + rng() * 15; // 10..25 deg
        let nextRaw = clampRaw(j, unitsToRaw(j, rawToUnits(j, cur[j]) + sign * mag));
        if (nextRaw === cur[j]) nextRaw = clampRaw(j, unitsToRaw(j, rawToUnits(j, cur[j]) - sign * mag));
        targets[j] = nextRaw;
      }
      cur = {...cur, ...targets};
      steps.push(targets);
    }
    routes.push({name: `near_table_${i}`, startPose, steps});
  }
  return routes;
}

const corpora = [
  {label: "codebook_examples", routes: extractCodebookRoutes()},
  {label: "student_300", routes: generateStudentRoutes()},
  {label: "near_table_20", routes: generateNearTableRoutes()},
];

const configs = [
  {name: "baseline", bands: {}, mult: 1, budget: 192},
  {name: "cand_1_0_1_preview", bands: {shoulder_lift: 1, elbow_flex: 0, wrist_flex: 1}, mult: 1, budget: 192},
  {name: "cand_1_0_1_runtime2x", bands: {shoulder_lift: 1, elbow_flex: 0, wrist_flex: 1}, mult: 2, budget: 192},
  {name: "cand_3_1p5_preview", bands: {shoulder_lift: 3, elbow_flex: 1.5}, mult: 1, budget: 192},
  {name: "cand_3_1p5_preview_budget512", bands: {shoulder_lift: 3, elbow_flex: 1.5}, mult: 1, budget: 512},
  {name: "cand_3_1p5_runtime2x", bands: {shoulder_lift: 3, elbow_flex: 1.5}, mult: 2, budget: 192},
  {name: "cand_4_2_preview", bands: {shoulder_lift: 4, elbow_flex: 2}, mult: 1, budget: 192},
];

function median(arr) {
  if (!arr.length) return 0;
  const s = [...arr].sort((a, b) => a - b);
  const m = Math.floor(s.length / 2);
  return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2;
}

const report = {
  fixture_contact_pose_note: "raw fixture.poses.latest_supported_torque_off_read is -19.0 mm contact (0/20 baseline ordinary routes); sl=1500 fails baseline 5 deg sweep pathMargin; sl=1400 (54.1 mm nominal) drops below 10 mm under {3, 1.5} (30.0 mm lever-arm cost); nearTableValid uses sl=1300 (74.8 mm nominal) so near_table_20 has baseline-passing near-table routes.",
  height_clearance_delta_mm: measureHeightClearanceDelta({shoulder_lift: 3, elbow_flex: 1.5}),
  height_clearance_delta_1_0_1_mm: measureHeightClearanceDelta({shoulder_lift: 1, elbow_flex: 0, wrist_flex: 1}),
  corpora: {},
};
for (const corpus of corpora) {
  const baseResults = corpus.routes.map(r => checkRoute(r.startPose, r.steps, {}, 1, 192));
  const basePassedIdx = new Set(baseResults.map((r, i) => (r.valid ? i : -1)).filter(i => i >= 0));
  const section = {total: corpus.routes.length, baseline_pass: basePassedIdx.size, configs: {}};
  for (const cfg of configs) {
    const results = corpus.routes.map(r => checkRoute(r.startPose, r.steps, cfg.bands, cfg.mult, cfg.budget));
    const passed = results.filter(r => r.valid).length;
    let extraClearance = 0, extraRange = 0, extraBudget = 0, extraOther = 0;
    const lossesMm = [];
    for (let i = 0; i < results.length; i++) {
      if (!basePassedIdx.has(i)) continue;
      if (!results[i].valid) {
        if (results[i].kind === "clearance") extraClearance++;
        else if (results[i].kind === "range_limit") extraRange++;
        else if (results[i].kind === "subdivision_budget") extraBudget++;
        else extraOther++;
      } else {
        lossesMm.push((baseResults[i].minClearance - results[i].minClearance) * 1000);
      }
    }
    const extraTotal = extraClearance + extraRange + extraBudget + extraOther;
    section.configs[cfg.name] = {
      pass: passed,
      extra_refusals: extraTotal,
      extra_refusal_pct: basePassedIdx.size ? Number((100 * extraTotal / basePassedIdx.size).toFixed(2)) : 0,
      extra_breakdown: {clearance: extraClearance, range_limit: extraRange, subdivision_budget: extraBudget, other: extraOther},
      clearance_loss_mm: {
        median: Number(median(lossesMm).toFixed(2)),
        max: Number((lossesMm.length ? Math.max(...lossesMm) : 0).toFixed(2)),
      },
    };
  }
  report.corpora[corpus.label] = section;
}

console.log(JSON.stringify(report, null, 2));
