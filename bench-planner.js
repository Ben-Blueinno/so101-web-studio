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
  const {max_checks = 4000, yield_every = 4, signal,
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

function readFrozenDataProp(obj, key) {
  const d = Object.getOwnPropertyDescriptor(obj, key);
  if (!d || !("value" in d) || d.writable !== false || d.configurable !== false) {
    throw new Error("Invalid or mutable bench joint effects.");
  }
  return d.value;
}

function snapshotBenchJointEffects(effects) {
  if (effects === undefined) return undefined;
  if (!effects || typeof effects !== "object" || Array.isArray(effects) || !Object.isFrozen(effects)) {
    throw new Error("Invalid or mutable bench joint effects.");
  }
  const snap = Object.create(null);
  for (const joint of BENCH_GOAL_ORDER) {
    const entry = readFrozenDataProp(effects, joint);
    if (!entry || typeof entry !== "object" || Array.isArray(entry) || !Object.isFrozen(entry)) {
      throw new Error("Invalid or mutable bench joint effects.");
    }
    const nearZInvariant = readFrozenDataProp(entry, "nearZInvariant");
    const descendants = readFrozenDataProp(entry, "descendants");
    const maxZDeltaByLink = readFrozenDataProp(entry, "maxZDeltaByLink");
    if (typeof nearZInvariant !== "boolean" || !Array.isArray(descendants) || !Object.isFrozen(descendants) ||
        !maxZDeltaByLink || typeof maxZDeltaByLink !== "object" || Array.isArray(maxZDeltaByLink) ||
        !Object.isFrozen(maxZDeltaByLink)) {
      throw new Error("Invalid or mutable bench joint effects.");
    }
    const descCopy = [], seenLinks = new Set();
    for (let i = 0; i < descendants.length; i++) {
      const link = readFrozenDataProp(descendants, i);
      if (typeof link !== "string" || seenLinks.has(link)) {
        throw new Error("Invalid or mutable bench joint effects.");
      }
      seenLinks.add(link);
      descCopy.push(link);
    }
    if (Object.getOwnPropertyNames(maxZDeltaByLink).length !== seenLinks.size) {
      throw new Error("Invalid or mutable bench joint effects.");
    }
    const maxZCopy = Object.create(null);
    for (const link of descCopy) {
      const cap = readFrozenDataProp(maxZDeltaByLink, link);
      if (typeof cap !== "number" || Number.isNaN(cap) || cap < 0 ||
          (nearZInvariant ? !Number.isFinite(cap) : cap !== Infinity)) {
        throw new Error("Invalid or mutable bench joint effects.");
      }
      maxZCopy[link] = cap;
    }
    snap[joint] = Object.freeze({
      descendants: Object.freeze(descCopy),
      maxZDeltaByLink: Object.freeze(maxZCopy),
      nearZInvariant
    });
  }
  return Object.freeze(snap);
}

async function benchProblem(configuration, startRaw, targetRaw, registration, geometry) {
  const inputIdentity = () => benchCanonical({calibration:configuration.calibration, directions:configuration.directions,
    reg:registration ?? {}, start:startRaw, goal:targetRaw});
  const identity = inputIdentity();
  const {calibration, directions, reg, start, goal} = JSON.parse(identity);
  // The kernel returned by createBenchGeometry is frozen and pure. Capture the
  // entry points too, so replacing a method on a wrapper cannot change replay.
  const kernel = {rawPose:geometry.rawPose, pose:geometry.pose, sweep:geometry.sweep, recoverySweep:geometry.recoverySweep,
    fingerprint:geometry.fingerprint, jointEffects:geometry.jointEffects};
  const regEffects = typeof benchRegisteredJointEffects === "function"
    ? benchRegisteredJointEffects(kernel)
    : {registered: false, mismatch: false};
  if (regEffects.mismatch || (regEffects.registered && kernel.jointEffects !== undefined && kernel.jointEffects !== regEffects.effects)) {
    throw new Error("Forged or mismatched bench joint effects.");
  }
  const jointEffects = snapshotBenchJointEffects(kernel.jointEffects);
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
  return {start, goal, startPose, endPose, units, origin, calibration, reg, geometry:kernel, jointEffects, angles, requireCurrentInputs,
    envelope:{calibration, registration:reg}, fingerprint};
}

function benchSameRaw(a, b) {
  return BENCH_GOAL_ORDER.every(j => a?.[j] === b?.[j]);
}

// Use the integer controller corridor: a fresh before-write read can drift
// half a unit, and forward motion toward a stop reserves the 5-unit pathMargin
// inside calibration. Strictly inward moves off a stop are allowed.
function benchRawCorridorAllows(raw, joint, to, units, calibration, extraBounds = null) {
  for (const j of BENCH_GOAL_ORDER) {
    const {range_min, range_max} = calibration[j];
    if (raw[j] < range_min || raw[j] > range_max) return false;
    const baseDrift = Math.floor((.5 + 1e-9) / units[j]);
    let extraLo = 0, extraHi = 0;
    const pair = extraBounds?.[j];
    if (pair !== undefined) {
      if (!Array.isArray(pair) || pair.length !== 2 || !Number.isFinite(pair[0]) || !Number.isFinite(pair[1]) ||
          pair[0] > 0 || pair[1] < 0) return false;
      [extraLo, extraHi] = pair;
    }
    if ((extraLo < 0 && raw[j] - baseDrift + extraLo < range_min) ||
        (extraHi > 0 && raw[j] + baseDrift + extraHi > range_max)) return false;
    if (j !== joint) continue;
    if (to < range_min || to > range_max) return false;
    const margin = Math.max(1, Math.floor(5 / units[j]));
    if (to >= raw[j] && Math.max(raw[j] + baseDrift + extraHi, to) + margin > range_max) return false;
    if (to <= raw[j] && Math.min(raw[j] - baseDrift + extraLo, to) - margin < range_min) return false;
  }
  return true;
}

// Both search and independent replay re-evaluate the edge from its start.
function benchStep(problem, raw, joint, to, kind, blocked = () => null, onBlockedBounds) {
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
  if (!bounds.valid) {
    onBlockedBounds?.(bounds);
    return blocked(bounds.reasons.some(r => r.includes("model limits")) ? "model_limits" : "tabletop");
  }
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
  const effects = problem.jointEffects ?? {};
  const zInv = new Set(BENCH_GOAL_ORDER.filter(j => effects[j]?.nearZInvariant));
  const leafJoints = new Set(BENCH_GOAL_ORDER.filter(j => !zInv.has(j) && !BENCH_LIFT_JOINTS.includes(j) && (effects[j]?.descendants?.length ?? 0) === 1));
  const allDeferred = new Set([...zInv, ...leafJoints]);
  const capOf = (j, linkName) => {
    const m = effects[j]?.maxZDeltaByLink;
    return m && Object.hasOwn(m, linkName) ? m[linkName] : 0;
  };
  const sumCap = (jointSet, linkName) => {
    let s = 0;
    for (const j of jointSet) s += capOf(j, linkName);
    return s;
  };
  const keyOf = (raw, ignored) => BENCH_GOAL_ORDER.map(j => ignored?.has(j) ? "*" : raw[j]).join(",");
  // Global sound dead-cut caches: each tier only reads caches whose wildcard set is a superset of its own activeDeferred.
  const deadCoreCut = new Set();
  const deadNoZInv = new Set();
  const deadFull = new Set();
  const liftSeen = new Set();

  function recordBoundTriggers(bounds, activeDeferred, triggerSet) {
    let nonDeferredLimit = false, hasClearanceReason = false, unknownReason = false;
    const deferredLimits = [];
    if (!Array.isArray(bounds?.reasons) || !bounds.reasons.length) {
      unknownReason = true;
    } else {
      for (const r of bounds.reasons) {
        const m = typeof r === "string" && r.match(/^(\S+) outside registered model limits$/);
        if (m && BENCH_GOAL_ORDER.includes(m[1])) {
          if (activeDeferred.has(m[1])) deferredLimits.push(m[1]);
          else nonDeferredLimit = true;
        } else if (r === "below 10 mm ordinary clearance") {
          hasClearanceReason = true;
        } else {
          unknownReason = true;
        }
      }
    }
    if (nonDeferredLimit) return;
    for (const dj of deferredLimits) triggerSet.add(dj);
    if (unknownReason || !bounds?.per_link || typeof bounds.per_link !== "object") {
      for (const dj of activeDeferred) triggerSet.add(dj);
      return;
    }
    const entries = Object.entries(bounds.per_link);
    const lowEntries = entries.filter(([, v]) => Number.isFinite(v?.minimum_m) && v.minimum_m < .010);
    if (hasClearanceReason && (entries.some(([, v]) => !Number.isFinite(v?.minimum_m)) || !lowEntries.length)) {
      for (const dj of activeDeferred) triggerSet.add(dj);
      return;
    }
    if (!lowEntries.length) return;
    if (lowEntries.some(([name, v]) => v.minimum_m + sumCap(activeDeferred, name) < .010)) return;
    for (const [name] of lowEntries) {
      const inf = [...activeDeferred].filter(dj => !Number.isFinite(capOf(dj, name)));
      if (inf.length) {
        for (const dj of inf) triggerSet.add(dj);
      } else {
        for (const dj of activeDeferred) if (capOf(dj, name) > 0) triggerSet.add(dj);
      }
    }
  }

  function recordDetourTriggers(curPose, nxtPose, activeDeferred, triggerSet) {
    const activeLeaf = [...activeDeferred].filter(j => leafJoints.has(j));
    const activeZ = [...activeDeferred].filter(j => zInv.has(j));
    const curG = curPose.per_link?.gripper_link?.nominal_minimum_m;
    const curJ = curPose.per_link?.moving_jaw_so101_v1_link?.nominal_minimum_m;
    const nxtG = nxtPose.per_link?.gripper_link?.nominal_minimum_m;
    const nxtJ = nxtPose.per_link?.moving_jaw_so101_v1_link?.nominal_minimum_m;
    if (![curG, curJ, nxtG, nxtJ].every(Number.isFinite)) {
      for (const dj of activeDeferred) triggerSet.add(dj);
      return;
    }
    const jMeta = curPose.per_link.moving_jaw_so101_v1_link;
    const jawMinValid = .010 + jMeta.mesh_error_m + jMeta.plane_error_m + jMeta.tracking_error_m;
    const zCapG = activeZ.reduce((s, j) => s + capOf(j, "gripper_link"), 0);
    const zCapJ = activeZ.reduce((s, j) => s + capOf(j, "moving_jaw_so101_v1_link"), 0);
    let leafCanFlip = false;
    if (activeLeaf.length) {
      const affectsGripper = activeLeaf.some(j => effects[j]?.descendants?.includes("gripper_link"));
      const affectsJaw = activeLeaf.some(j => effects[j]?.descendants?.includes("moving_jaw_so101_v1_link"));
      leafCanFlip = affectsGripper || (affectsJaw && (!Number.isFinite(jawMinValid) || nxtG + zCapG > Math.min(curG - zCapG, jawMinValid)));
      if (leafCanFlip) for (const lj of activeLeaf) triggerSet.add(lj);
    }
    if (activeZ.length) {
      const zCanFlipAlone = Math.min(nxtG + zCapG, nxtJ + zCapJ) > Math.min(curG - zCapG, curJ - zCapJ);
      const zHelpsLeaf = leafCanFlip && (!Number.isFinite(jawMinValid) || nxtG <= Math.min(curG, jawMinValid) + 1e-12);
      if (zCanFlipAlone || zHelpsLeaf) for (const zj of activeZ) triggerSet.add(zj);
    }
  }

  async function tryGreedyDeferredFinish(raw, activeDeferred) {
    const cur = {...raw}, finSteps = [], extraTriggers = new Set();
    const order = [...BENCH_GOAL_ORDER.filter(j => activeDeferred.has(j) && leafJoints.has(j)),
                   ...BENCH_GOAL_ORDER.filter(j => activeDeferred.has(j) && zInv.has(j))];
    for (const joint of order) {
      const inc = Math.floor(2.5 / problem.units[joint]);
      while (cur[joint] !== problem.goal[joint]) {
        const diff = problem.goal[joint] - cur[joint];
        if (!inc) return {ok: false, failedJoint: joint, extraTriggers};
        const to = cur[joint] + Math.sign(diff) * Math.min(inc, Math.abs(diff));
        await budget.consume();
        const step = benchStep(problem, cur, joint, to, "ordinary", blocked, bounds => {
          recordBoundTriggers(bounds, activeDeferred, extraTriggers);
        });
        if (!step) return {ok: false, failedJoint: joint, extraTriggers};
        cur[joint] = to;
        finSteps.push(step);
      }
    }
    return {ok: true, steps: finSteps};
  }

  async function ordinaryPass(startRaw, startPose, requireStep, activeDeferred, cutCache, cutIgnored, readCuts) {
    const activeJoints = BENCH_GOAL_ORDER.filter(j => !activeDeferred.has(j));
    const isNonDeferredAtGoal = raw => activeJoints.every(j => raw[j] === problem.goal[j]);
    const goalActiveKey = keyOf(problem.goal, activeDeferred);
    const localSeen = new Set();
    const onStack = new Set();
    const localClosed = new Map();
    const passTriggered = new Set();
    const makeFrame = (raw, pose, depth) => {
      const isLiftGoalRoot = depth === 0 && requireStep && benchSameRaw(raw, problem.goal);
      const k = keyOf(raw) + (isLiftGoalRoot ? "/0" : "/1");
      localSeen.add(k);
      onStack.add(k);
      const frame = {key: k, raw, pose, isLiftGoalRoot, triggered: new Set(), open: false};
      if (!pose.valid) {
        recordBoundTriggers(pose, activeDeferred, frame.triggered);
        if (frame.triggered.size) {
          for (const dj of frame.triggered) passTriggered.add(dj);
          frame.open = true;
        }
      }
      function *candidates() {
        // Static full-envelope failure rules out every ordinary sweep, since
        // every sweep includes its start and additional uncertainty.
        if (!pose.valid) return;
        for (const c of benchCandidates(problem, raw, "ordinary")) {
          if (!activeDeferred.has(c.joint)) yield c;
        }
      }
      frame.candidates = candidates();
      return frame;
    };
    const stack = [makeFrame(startRaw, startPose, 0)], steps = [];
    while (stack.length) {
      budget.requireRunning();
      const current = stack.at(-1);
      if (current.pose.valid && !current.isLiftGoalRoot && isNonDeferredAtGoal(current.raw)) {
        if (!activeDeferred.size || benchSameRaw(current.raw, problem.goal)) {
          return {found: steps};
        }
        const fin = await tryGreedyDeferredFinish(current.raw, activeDeferred);
        if (fin.ok && (!requireStep || steps.length + fin.steps.length > 0)) {
          return {found: [...steps, ...fin.steps]};
        }
        if (fin.failedJoint) passTriggered.add(fin.failedJoint);
        else for (const dj of activeDeferred) passTriggered.add(dj);
        for (const j of fin.extraTriggers ?? []) passTriggered.add(j);
        return {found: null, triggered: passTriggered};
      }
      const candidate = current.candidates.next();
      if (candidate.done) {
        const finished = stack.pop();
        onStack.delete(finished.key);
        steps.pop();
        for (const j of finished.triggered) passTriggered.add(j);
        const closed = !finished.open && finished.triggered.size === 0;
        localClosed.set(finished.key, closed);
        if (closed && cutCache && !finished.isLiftGoalRoot && !isNonDeferredAtGoal(finished.raw)) {
          cutCache.add(keyOf(finished.raw, cutIgnored));
        }
        if (stack.length) {
          const parent = stack.at(-1);
          if (!closed) parent.open = true;
          for (const j of finished.triggered) parent.triggered.add(j);
        }
        continue;
      }
      const {joint, to, detour} = candidate.value;
      const next = {...current.raw, [joint]: to};
      let inDeadCut = false;
      for (const [cache, ignored] of readCuts) {
        if (cache.has(keyOf(next, ignored))) { inDeadCut = true; break; }
      }
      if (inDeadCut) continue;
      const nk = keyOf(next) + "/1";
      if (localSeen.has(nk)) {
        if (onStack.has(nk) || !localClosed.get(nk)) current.open = true;
        continue;
      }
      await budget.consume();
      const step = benchStep(problem, current.raw, joint, to, "ordinary", blocked, bounds => {
        if (activeDeferred.size) recordBoundTriggers(bounds, activeDeferred, current.triggered);
      });
      if (!step) {
        for (const j of current.triggered) passTriggered.add(j);
        continue;
      }
      const pose = problem.geometry.pose(problem.angles(next), problem.reg);
      if (detour && benchDistalClearance(pose) <= benchDistalClearance(current.pose) + 1e-12) {
        if (activeDeferred.size) recordDetourTriggers(current.pose, pose, activeDeferred, current.triggered);
        for (const j of current.triggered) passTriggered.add(j);
        continue;
      }
      stack.push(makeFrame(next, pose, stack.length));
      steps.push(step);
    }
    if (passTriggered.size === 0 && cutCache) {
      for (const k of localSeen) {
        const [rawPart, tag] = k.split("/");
        if (tag === "0") continue;
        const cutKey = cutIgnored
          ? BENCH_GOAL_ORDER.map((j, i) => cutIgnored.has(j) ? "*" : rawPart.split(",")[i]).join(",")
          : rawPart;
        if (cutIgnored ? cutKey === goalActiveKey : rawPart === keyOf(problem.goal)) continue;
        cutCache.add(cutKey);
      }
    }
    return {found: null, triggered: passTriggered};
  }

  async function findOrdinaryRoute(startRaw, startPose, requireStep) {
    if (!startPose.valid) return null;
    const startAtGoal = requireStep && benchSameRaw(startRaw, problem.goal);
    if (!startAtGoal) {
      if (allDeferred.size && deadCoreCut.has(keyOf(startRaw, allDeferred))) return null;
      if (zInv.size && deadNoZInv.has(keyOf(startRaw, zInv))) return null;
      if (deadFull.has(keyOf(startRaw))) return null;
    }
    let needZ = zInv.size === 0;
    const cuts1 = allDeferred.size ? [[deadCoreCut, allDeferred]] : [];
    const cuts2 = [...cuts1, ...(zInv.size ? [[deadNoZInv, zInv]] : [])];
    const cuts3 = [...cuts2, [deadFull, null]];
    if (allDeferred.size) {
      const r1 = await ordinaryPass(startRaw, startPose, requireStep, allDeferred, deadCoreCut, allDeferred, cuts1);
      if (r1.found) return r1.found;
      if (r1.triggered.size === 0) return null;
      needZ = [...zInv].some(j => r1.triggered.has(j));
    }
    if (!needZ && zInv.size) {
      const r2 = await ordinaryPass(startRaw, startPose, requireStep, zInv, deadNoZInv, zInv, cuts2);
      if (r2.found) return r2.found;
      if (r2.triggered.size === 0) return null;
    }
    const r3 = await ordinaryPass(startRaw, startPose, requireStep, new Set(), deadFull, null, cuts3);
    return r3.found;
  }

  const makeLiftFrame = (raw, pose) => {
    liftSeen.add(keyOf(raw));
    return {raw, pose, triedOrdinary: false, candidates: benchCandidates(problem, raw, "lift_away")};
  };
  const stack = [makeLiftFrame(problem.start, problem.startPose)], liftSteps = [];
  while (stack.length) {
    budget.requireRunning();
    const current = stack.at(-1);
    if (!current.triedOrdinary) {
      current.triedOrdinary = true;
      if (current.pose.valid) {
        const ord = await findOrdinaryRoute(current.raw, current.pose, liftSteps.length > 0);
        if (ord) return [...liftSteps, ...ord];
      }
    }
    const candidate = current.candidates.next();
    if (candidate.done) { stack.pop(); liftSteps.pop(); continue; }
    const {joint, to} = candidate.value;
    const next = {...current.raw, [joint]: to};
    if (liftSeen.has(keyOf(next))) continue;
    await budget.consume();
    const step = benchStep(problem, current.raw, joint, to, "lift_away", blocked);
    if (!step) continue;
    const pose = problem.geometry.pose(problem.angles(next), problem.reg);
    stack.push(makeLiftFrame(next, pose));
    liftSteps.push(step);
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
