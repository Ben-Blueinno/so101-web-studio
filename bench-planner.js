"use strict";

// Pure preview/planning API. Registration approval and feedback are enforced by
// the caller before any physical command. No controller is constructed here.
function defaultBenchRegistration(model, settings, calibration, directions) {
  const [lo, hi] = settings.gripperAngles;
  const jawLimits = settings.benchJawAngles ?? settings.gripperAngles;
  const tracking = .5 * Math.PI / 180;
  let jawAt2047 = (lo + hi) / 2;
  let jawSource = "urdf_midpoint";
  const grip = calibration?.gripper;
  const sign = directions?.gripper;
  if (grip && Number.isInteger(grip.range_min) && Number.isInteger(grip.range_max) &&
      grip.range_min >= 0 && grip.range_max <= 4095 && grip.range_min < grip.range_max &&
      grip.range_min <= 2047 && grip.range_max >= 2047 && (sign === 1 || sign === -1)) {
    const closedTick = sign === -1 ? grip.range_max : grip.range_min;
    const spanRad = (grip.range_max - grip.range_min) * BENCH_TICK_RAD;
    const anchored = lo + sign * (2047 - closedTick) * BENCH_TICK_RAD;
    const openAngle = lo + spanRad;
    const halfUnit = .5 * spanRad / 100;
    if (anchored >= jawLimits[0] && anchored <= jawLimits[1] &&
        openAngle + halfUnit + tracking <= jawLimits[1]) {
      jawAt2047 = anchored;
      jawSource = "calibrated_closed_stop";
    } else {
      jawSource = "urdf_midpoint_fallback";
    }
  }
  return {status: "unverified", mounting: "standard_fixed_tabletop", mount_error_m: .002,
    jaw_at_2047_rad: jawAt2047, jaw_rad_per_motor_rad: 1, jaw_reference_source: jawSource,
    tracking_rad: Object.fromEntries(model.joints.map(([j]) => [j, tracking])),
    extra_mesh_error_m: Object.fromEntries(Object.entries(model.links)
      .filter(([name, visuals]) => name !== "base_link" && visuals.length).map(([name]) => [name, 0]))};
}

const BENCH_GOAL_ORDER = ["elbow_flex", "wrist_flex", "shoulder_lift", "shoulder_pan", "wrist_roll", "gripper"];
const BENCH_LIFT_JOINTS = ["shoulder_lift", "elbow_flex", "wrist_flex"];

function benchCanonical(value) {
  return JSON.stringify(value, (key, v) => {
    if (typeof v === "number" && !Number.isFinite(v)) throw new Error("Nonfinite bench input.");
    if (!v || typeof v !== "object" || Array.isArray(v)) return v;
    return Object.fromEntries(Object.keys(v).sort().map(k => [k, v[k]]));
  });
}

function benchBudget(options) {
  const {max_checks = 2500, yield_every = 4, signal,
    yield_control = () => new Promise(resolve => setTimeout(resolve, 0))} = options ?? {};
  if (!Number.isSafeInteger(max_checks) || max_checks < 0 || !Number.isSafeInteger(yield_every) ||
      yield_every < 1 || typeof yield_control !== "function") throw new Error("Invalid search budget.");
  let checks = 0;
  function requireRunning() {
    if (signal?.aborted) throw new Error("Bench planning cancelled.");
  }
  return {get checks() { return checks; }, requireRunning, async consume() {
    requireRunning();
    if (checks >= max_checks) throw new Error("No checked route found within the search budget.");
    if (++checks % yield_every === 0) await yield_control();
    requireRunning();
  }};
}

async function benchProblem(configuration, startRaw, targetRaw, registration, geometry) {
  const inputIdentity = () => benchCanonical({calibration:configuration.calibration, directions:configuration.directions,
    reg:registration ?? {}, start:startRaw, goal:targetRaw});
  const identity = inputIdentity();
  const {calibration, directions, reg, start, goal} = JSON.parse(identity);
  // The kernel returned by createBenchGeometry is frozen and pure. Capture the
  // entry points too, so replacing a method on a wrapper cannot change replay.
  const kernel = {rawPose:geometry.rawPose, pose:geometry.pose, sweep:geometry.sweep, recoverySweep:geometry.recoverySweep,
    fingerprint:geometry.fingerprint};
  function requireCurrentInputs() {
    if (inputIdentity() !== identity || Object.keys(kernel).some(k => kernel[k] !== geometry[k])) {
      throw new Error("Bench planning inputs changed during checking.");
    }
  }
  if (!["unverified", "verified"].includes(reg.status) || reg.mounting !== "standard_fixed_tabletop") {
    throw new Error("Inconsistent or incomplete bench registration.");
  }
  const angles = raw => kernel.rawPose(raw, calibration, directions, reg).angles_rad;
  const startPose = kernel.pose(angles(start), reg), endPose = kernel.pose(angles(goal), reg);
  for (const l of Object.values(startPose.per_link)) {
    if (l.nominal_minimum_m < -Math.min(.003, l.mesh_error_m + l.plane_error_m)) {
      throw new Error("Starting penetration exceeds the shallow contact depth band.");
    }
  }
  if (startPose.reasons.some(r => !r.includes("clearance"))) throw new Error(startPose.reasons.join(", "));
  if (!endPose.valid) throw new Error("Goal outside ordinary tabletop envelope: " + endPose.reasons.join(", "));
  const units = {}, origin = {};
  for (const j of BENCH_GOAL_ORDER) {
    const [lo, hi] = benchRange(calibration, j);
    units[j] = j === "gripper" ? 100 / (hi-lo) : 360 / 4095;
    origin[j] = j === "gripper" ? lo : (lo + hi) / 2;
  }
  const fingerprint = benchCanonical({contract_version:1, calibration, directions, registration:reg,
    geometry_sha256: await kernel.fingerprint()});
  return {start, goal, startPose, endPose, units, origin, calibration, reg, geometry:kernel, angles, requireCurrentInputs,
    envelope:{calibration, registration:reg}, fingerprint};
}

function benchSameRaw(a, b) {
  return BENCH_GOAL_ORDER.every(j => a?.[j] === b?.[j]);
}

// Use the integer controller corridor: a fresh before-write read can drift
// half a unit, and forward motion toward a stop reserves the 5-unit pathMargin
// inside calibration. Strictly inward moves off a stop are allowed.
function benchRawCorridorAllows(raw, joint, to, units, calibration) {
  for (const j of BENCH_GOAL_ORDER) {
    const {range_min, range_max} = calibration[j];
    if (raw[j] < range_min || raw[j] > range_max) return false;
    if (j !== joint) continue;
    if (to < range_min || to > range_max) return false;
    const drift = Math.floor((.5 + 1e-9) / units[j]);
    const margin = Math.max(1, Math.floor(5 / units[j]));
    if (to >= raw[j] && Math.max(raw[j] + drift, to) + margin > range_max) return false;
    if (to <= raw[j] && Math.min(raw[j] - drift, to) - margin < range_min) return false;
  }
  return true;
}

// Both search and independent replay re-evaluate the edge from its start.
function benchStep(problem, raw, joint, to, kind, blocked = () => null) {
  const {units, origin, angles, geometry, reg, envelope, calibration} = problem;
  if (!BENCH_GOAL_ORDER.includes(joint) || !["ordinary", "lift_away"].includes(kind)) return null;
  const {range_min, range_max} = calibration[joint];
  const delta = Math.abs(raw[joint] - to), hard = kind === "ordinary" ? 3 : 1;
  if (!Number.isInteger(to) || !delta || delta * units[joint] > hard - .5) return null;
  if (to < range_min || to > range_max || !benchRawCorridorAllows(raw, joint, to, units, calibration)) {
    return blocked("calibrated_raw_corridor");
  }
  const next = {...raw, [joint]:to};
  const startAngles = angles(raw);
  // A registered jaw angle can exceed URDF aperture before reaching a calibrated
  // encoder limit. Such a candidate is unusable; other search branches remain.
  let end;
  try { end = angles(next)[joint]; } catch { return blocked("model_limits"); }
  const bounds = kind === "ordinary"
    ? geometry.sweep(startAngles, joint, end, reg, envelope)
    : geometry.recoverySweep(startAngles, joint, end, reg, envelope);
  if (!bounds.valid) return blocked(bounds.reasons.some(r => r.includes("model limits")) ? "model_limits" : "tabletop");
  return {joint, raw_target:to, target:(to-origin[joint])*units[joint], expected_raw:{...raw},
    kind, max_fresh_units:hard, bounds};
}

function *benchCandidates(problem, raw, kind) {
  const increments = Object.fromEntries(BENCH_GOAL_ORDER.map(j =>
    [j, Math.floor((kind === "ordinary" ? 2.5 : .5) / problem.units[j])]));
  const offered = new Set();
  for (const joint of BENCH_GOAL_ORDER) {
    const diff = problem.goal[joint] - raw[joint];
    if (diff && increments[joint]) {
      const to = raw[joint] + Math.sign(diff) * Math.min(increments[joint], Math.abs(diff));
      offered.add(joint + "/" + to);
      yield {joint, to, detour:false};
    }
  }
  // Raised waypoint candidates can depart from a joint already at its goal.
  // Both signs are explored; only a geometrically rising detour is retained.
  for (const joint of BENCH_LIFT_JOINTS) {
    for (const sign of [-1, 1]) {
      const to = raw[joint] + sign * increments[joint];
      if (increments[joint] && !offered.has(joint + "/" + to)) yield {joint, to, detour:true};
    }
  }
}

function benchDistalClearance(pose) {
  return Math.min(pose.per_link.gripper_link.nominal_minimum_m,
    pose.per_link.moving_jaw_so101_v1_link.nominal_minimum_m);
}

function benchSummary(steps, problem) {
  let lowest = steps.length ? null : problem.endPose;
  let supervised = false;
  for (const step of steps) {
    const recovery = step.kind === "lift_away";
    const full = recovery ? step.bounds.full_envelope : step.bounds;
    if (!lowest || full.minimum_m < lowest.minimum_m) lowest = full;
    supervised ||= recovery;
  }
  return {outcome:"checked", reason:null, profile_fingerprint:problem.fingerprint,
    registration_status:problem.reg.status, minimum_clearance_m:lowest.minimum_m, closest_link:lowest.closest_link,
    minimum_clearance_basis:"full_envelope_including_supervised_steps",
    contract:supervised ? "nominal_supervised_then_full_envelope" : "full_envelope",
    full_envelope_certified:!supervised};
}

// At each recovery pose DFS exhausts all reachable ordinary-only branches
// before attempting another nominal edge. An exhausted budget aborts the
// search at once, including when checking an ordinary branch.
async function benchSearch(problem, budget, blocked) {
  const visitKey = (raw, ordinary) => BENCH_GOAL_ORDER.map(j => raw[j]).join(",") + "/" + ordinary;
  const seen = new Set();
  const makeFrame = (raw, ordinary, pose) => {
    seen.add(visitKey(raw, ordinary));
    function *candidates() {
      // Static full-envelope failure rules out every ordinary sweep, since
      // every sweep includes its start and additional uncertainty.
      if (pose.valid) for (const c of benchCandidates(problem, raw, "ordinary")) yield {...c, kind:"ordinary"};
      if (!ordinary) for (const c of benchCandidates(problem, raw, "lift_away")) yield {...c, kind:"lift_away"};
    }
    return {raw, pose, candidates:candidates()};
  };
  const stack = [makeFrame(problem.start, false, problem.startPose)], steps = [];
  while (stack.length) {
    budget.requireRunning();
    const current = stack.at(-1);
    if (benchSameRaw(current.raw, problem.goal) && (!steps.length || steps.at(-1).kind === "ordinary")) {
      return steps;
    }
    const candidate = current.candidates.next();
    if (candidate.done) { stack.pop(); steps.pop(); continue; }
    const {joint, to, detour, kind} = candidate.value;
    const next = {...current.raw, [joint]:to}, ordinary = kind === "ordinary";
    if (seen.has(visitKey(next, ordinary))) continue;
    await budget.consume();
    const step = benchStep(problem, current.raw, joint, to, kind, blocked);
    if (!step) continue;
    const pose = problem.geometry.pose(problem.angles(next), problem.reg);
    if (detour && ordinary && benchDistalClearance(pose) <= benchDistalClearance(current.pose) + 1e-12) continue;
    stack.push(makeFrame(next, ordinary, pose));
    steps.push(step);
  }
  throw new Error("No checked route found within the searched waypoints.");
}

async function buildBenchPlan(configuration, startRaw, targetRaw, registration, geometry, options = {}) {
  let problem, budget;
  const blocked_checks = {calibrated_raw_corridor:0, model_limits:0, tabletop:0};
  const blocked = reason => { blocked_checks[reason]++; return null; };
  try {
    budget = benchBudget(options);
    budget.requireRunning();
    problem = await benchProblem(configuration, startRaw, targetRaw, registration, geometry);
    const steps = await benchSearch(problem, budget, blocked);
    const plan = {...benchSummary(steps, problem), steps, search_checks:budget.checks};
    await benchReplay(problem, plan, budget);
    problem.requireCurrentInputs();
    budget.requireRunning();
    return plan;
  } catch (e) {
    return {outcome:"no_checked_route", reason:e.message, steps:[], minimum_clearance_m:null,
      closest_link:null, profile_fingerprint:problem?.fingerprint ?? null, registration_status:registration?.status ?? "unknown",
      full_envelope_certified:false, search_checks:budget?.checks ?? 0, blocked_checks};
  }
}

async function benchReplay(p, plan, budget) {
  if (plan?.outcome !== "checked" || !Array.isArray(plan.steps) || plan.profile_fingerprint !== p.fingerprint) {
    throw new Error("Missing checked plan or changed registration fingerprint.");
  }
  let raw = p.start, ordinary = false;
  const checked = [];
  for (const step of plan.steps) {
    await budget.consume();
    if (!benchSameRaw(raw, step.expected_raw) || (ordinary && step.kind !== "ordinary")) {
      throw new Error("Discontinuous step or invalid recovery transition.");
    }
    const rebuilt = benchStep(p, raw, step.joint, step.raw_target, step.kind);
    if (!rebuilt || benchCanonical(rebuilt) !== benchCanonical(step)) throw new Error("Invalid step or swept bounds.");
    ordinary ||= step.kind === "ordinary";
    checked.push(rebuilt);
    raw = {...raw, [step.joint]:step.raw_target};
  }
  if (!benchSameRaw(raw, p.goal) || (checked.length && !ordinary)) throw new Error("Missing ordinary finish at goal.");
  const summary = benchSummary(checked, p);
  if (Object.keys(summary).some(k => plan[k] !== summary[k])) throw new Error("Incorrect bench clearance or contract claim.");
  if (!Number.isSafeInteger(plan.search_checks) || plan.search_checks < 0) throw new Error("Invalid search check count.");
  return {...summary, steps:checked, search_checks:plan.search_checks};
}

function benchFreeze(value) {
  if (value && typeof value === "object") {
    Object.values(value).forEach(benchFreeze);
    Object.freeze(value);
  }
  return value;
}

async function validateBenchPlan(configuration, startRaw, targetRaw, registration, geometry, plan, options = {}) {
  try {
    const budget = benchBudget(options);
    budget.requireRunning();
    // Snapshot before even the first async fingerprint lookup.
    const identity = benchCanonical(plan);
    const offer = JSON.parse(identity);
    const p = await benchProblem(configuration, startRaw, targetRaw, registration, geometry);
    const checked = await benchReplay(p, offer, budget);
    if (checked.steps[0]?.kind === "lift_away") {
      const policy = await benchSearch(p, budget);
      for (const [i, step] of checked.steps.entries()) {
        if (step.kind === "ordinary") break;
        const expected = policy[i];
        if (expected?.kind !== "lift_away" || expected.joint !== step.joint || expected.raw_target !== step.raw_target) {
          throw new Error("Supervised prefix differs from the ordinary-first search policy.");
        }
      }
    }
    const validated_plan = benchFreeze(checked);
    p.requireCurrentInputs();
    if (benchCanonical(plan) !== identity) throw new Error("Bench plan changed during validation.");
    budget.requireRunning();
    return {valid:true, reason:null, validated_plan};
  } catch (e) { return {valid:false, reason:e.message}; }
}
