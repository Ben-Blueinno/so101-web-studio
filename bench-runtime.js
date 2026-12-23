"use strict";

// One immutable dataset per page. Physical-match evidence lives on a connected
// controller and is deliberately absent from configuration exports.
const BENCH_FEEDBACK_MAX_GAP_MS = 500;
let studioBenchGeometry;
function getStudioBenchGeometry() {
  return studioBenchGeometry ??= createBenchGeometry(benchFreeze(SO101_MODEL), benchFreeze(SO101_ROUTE_SETTINGS));
}
function createBenchRuntime(arm) {
  const geometry = getStudioBenchGeometry();
  const registration = benchFreeze(defaultBenchRegistration(SO101_MODEL, SO101_ROUTE_SETTINGS, arm.calibration, arm.directions));
  const envelope = () => ({calibration:arm.calibration, registration});
  const angles = raw => geometry.rawPose(raw, arm.calibration, arm.directions, registration).angles_rad;
  const model = raw => geometry.diagnosticPose(raw, arm.calibration, arm.directions, registration).model_pose;
  const pose = (raw, options) => geometry.pose(angles(raw), registration, options);
  const identity = () => benchCanonical([arm.calibration, arm.directions, registration]);
  let matched, cache;
  const matchedNow = () => matched === identity();
  function status(raw) {
    const key = benchCanonical([raw, identity()]);
    if (key !== cache?.key) {
      try {
        const bounds = pose(raw);
        cache = {key, value:{motion_valid:bounds.valid, reasons:bounds.reasons,
          closest_link:bounds.closest_link, nominal_clearance_m:bounds.nominal_minimum_m,
          conservative_clearance_m:bounds.minimum_m}};
      } catch (error) { cache = {key,value:{motion_valid:false,reasons:[error.message]}}; }
    }
    return {...cache.value, reasons:[...cache.value.reasons], mounting:registration.mounting, bench_z_m:geometry.bench_z_m,
      model_match:matchedNow() ? "confirmed" : "unverified",
      jaw_at_2047_rad:registration.jaw_at_2047_rad, jaw_rad_per_motor_rad:registration.jaw_rad_per_motor_rad,
      jaw_reference_source:registration.jaw_reference_source};
  }
  function requireMatch() {
    if (!matchedNow()) throw new Error("Compare the measured Reach open pose preview with the physical arm and confirm the model match first.");
  }
  function startFeedbackWindow(startedAt, sample) {
    // The operation has its own first-read deadline. Keep the previous scan
    // completion and each encoder's receipt as separate observation times.
    return {started_at:startedAt, last_read_at:sample?.read_at ?? startedAt, sampled_at:{...sample?.sampled_at}};
  }
  function readSample(raw, window) {
    arm.validatePositions(raw);
    const now = performance.now();
    if (window && (now < window.last_read_at || now < window.started_at ||
        now - window.last_read_at > BENCH_FEEDBACK_MAX_GAP_MS ||
        (window.observed_through === undefined && now - window.started_at > BENCH_FEEDBACK_MAX_GAP_MS)))
      throw new Error("Bench feedback gap exceeded the continuous observation window.");
    const received = {};
    for (const j of SERIAL_JOINTS) {
      const s = arm.bus.feedback?.[j];
      if (!s || s.position_raw !== raw[j] || !Number.isFinite(s.sampled_at) || now < s.sampled_at ||
          now - s.sampled_at > BENCH_FEEDBACK_MAX_GAP_MS || s.status !== 0)
        throw new Error(j + ": stale, missing or faulted bench feedback.");
      if (window) {
        const previous = window.sampled_at[j] ?? window.started_at;
        if (s.sampled_at < window.started_at || s.sampled_at < previous || s.sampled_at - previous > BENCH_FEEDBACK_MAX_GAP_MS)
          throw new Error(j + ": bench feedback gap or out-of-order sample.");
      }
      received[j] = s.sampled_at;
    }
    if (window) {
      window.last_read_at = now;
      window.sampled_at = received;
      window.observed_through = Math.min(...Object.values(received));
    }
    return {read_at:now, sampled_at:received};
  }
  function checkPose(raw, recovery = false) {
    const b = pose(raw);
    const reasons = b.reasons.filter(r => !recovery || !r.includes("ordinary clearance"));
    if (recovery && Object.values(b.per_link).some(v => v.nominal_minimum_m < -Math.min(.003, v.mesh_error_m + v.plane_error_m))) {
      reasons.push("contact worsened beyond the shallow registration band");
    }
    if (reasons.length) throw new Error("Bench position: " + reasons.join(", "));
    return b;
  }
  function checkCalibration(liveCalibration) {
    if (benchCanonical(liveCalibration) !== benchCanonical(arm.calibration)) {
      matched = undefined;
      throw new Error("Hardware calibration changed. Reconnect and review the physical model.");
    }
  }
  function configIdentity(actual) {
    checkCalibration(actual.calibration);
    return benchCanonical([identity(),actual.calibration,actual.motors]);
  }
  async function checkConfig(expected, requireOutput = true, checkpoint) {
    const live = await readArmConfig(arm.bus, checkpoint);
    if (configIdentity(live) !== expected)
      throw new Error("Bench configuration, directions, calibration or motor settings changed. Preview again.");
    if (requireOutput && Object.values(live.motors).some(m => !m.active_cap || !m.power_on_cap)) throw new Error("Motor output cap is zero. Review Settings.");
  }
  function checkExpected(actual, expected, allowedDeg = null) {
    for (const j of SERIAL_JOINTS) {
      const limit = allowedDeg?.[j] !== undefined ? allowedDeg[j] : .5;
      if (!Number.isFinite(limit) || limit < .5 || limit > 2) {
        throw new Error(j + ": invalid expected pose tolerance.");
      }
      if (!Number.isInteger(actual?.[j]) || !Number.isInteger(expected?.[j]) || Math.abs(actual[j] - expected[j]) * arm.scale(j) > limit + 1e-9)
        throw new Error(j + ": the reviewed starting pose left its " + limit + "-unit tolerance.");
    }
  }
  function checkEdge(raw, targets, step, options = {}) {
    const entries = Object.entries(targets);
    if (!entries.length) throw new Error("Empty bench movement.");
    const units = Object.fromEntries(SERIAL_JOINTS.map(j => [j,arm.scale(j)]));
    if (entries.length > 1) return benchGroupBounds(arm, raw, targets, geometry, registration, angles, 192, options);
    const [[j,to]] = entries, recovery = step?.kind === "lift_away";
    const edgeOpts = recovery ? undefined : options;
    if (step) {
      if (step.joint !== j || step.raw_target !== to || !Object.isFrozen(step)) throw new Error("Invalid checked bench step.");
      if (!recovery && edgeOpts?.allowed_deg !== undefined) {
        const ad = edgeOpts.allowed_deg;
        const proto = ad && typeof ad === "object" ? Object.getPrototypeOf(ad) : false;
        if (edgeOpts.droop_active !== true || !ad || typeof ad !== "object" || Array.isArray(ad) ||
            (proto !== Object.prototype && proto !== null)) {
          throw new Error("Invalid bench edge droop allowance.");
        }
        for (const [k, v] of Object.entries(ad)) {
          const maxAllow = Math.max(.5, typeof droopBandDeg === "function" ? droopBandDeg(k) : 0);
          if (!SERIAL_JOINTS.includes(k) || !Number.isFinite(v) || v < .5 || v > maxAllow + 1e-9) {
            throw new Error("Invalid bench edge droop allowance.");
          }
          if (v > .5 + 1e-9 && (!Array.isArray(edgeOpts.start_box_rad?.[k]) || edgeOpts.start_box_rad[k].length !== 2 ||
              !Array.isArray(edgeOpts.raw_extra_bounds?.[k]) || edgeOpts.raw_extra_bounds[k].length !== 2)) {
            throw new Error(k + ": droop allowance requires matching start bounds.");
          }
        }
      }
      checkExpected(raw, step.expected_raw, recovery ? null : (edgeOpts?.allowed_deg ?? null));
      if (Math.abs(to-raw[j])*units[j] > step.max_fresh_units + 1e-9) throw new Error("Fresh movement exceeds the reviewed step ceiling.");
    }
    if (recovery && Math.sign(to-step.expected_raw[j])*(to-raw[j]) <= 0) {
      checkPose(raw,true);
      return {no_write:true};
    }
    if (!benchRawCorridorAllows(raw,j,to,units,arm.calibration,edgeOpts?.raw_extra_bounds)) throw new Error(j + ": movement corridor outside raw calibration.");
    const from = angles(raw), end = angles({...raw,[j]:to})[j];
    const b = recovery ? geometry.recoverySweep(from,j,end,registration,envelope()) : geometry.sweep(from,j,end,registration,envelope(),edgeOpts);
    if (!b.valid) throw new Error("Unproved bench step (" + j + "): " + b.reasons.join(", "));
    return b;
  }
  const watchState = new WeakMap();
  function observeRecovery(start, actual, step, progressStart = start) {
    const j = step.joint;
    if (progressStart !== start) {
      const dir = Math.sign(step.raw_target - step.expected_raw[j]);
      if (!progressStart || SERIAL_JOINTS.some(other => other !== j && progressStart[other] !== start[other]) ||
          progressStart[j] !== step.expected_raw[j] ||
          !(dir * (start[j] - progressStart[j]) > 0) || !(dir * (step.raw_target - start[j]) > 0)) {
        throw new Error(j + ": invalid recovery progress baseline.");
      }
    }
    const b = geometry.observeRecovery(angles(start), j, angles({...start, [j]: step.raw_target})[j], registration, envelope(), angles(actual));
    const delta = (actual[j] - start[j]) * (step.raw_target - start[j]);
    let progressed = delta > 0, worsened = false;
    for (const [link, region] of Object.entries(b.per_link)) {
      if (!region.low_vertices) continue;
      if (region.observed_gain_m < -b.full_envelope.per_link[link].tracking_error_m)
        throw new Error(link + ": measured contact recovery worsened beyond the declared uncertainty.");
      if (region.observed_gain_m < -1e-12) worsened = true;
      progressed &&= region.observed_gain_m > 1e-12;
    }
    if (progressed || progressStart === start) return progressed;
    if (delta < 0 || worsened) return false;
    const base = geometry.observeRecovery(angles(progressStart), j, angles({...progressStart, [j]: step.raw_target})[j], registration, envelope(), angles(actual));
    let fromBase = (actual[j] - progressStart[j]) * (step.raw_target - progressStart[j]) > 0, baseLow = false;
    for (const [link, region] of Object.entries(base.per_link)) {
      if (!region.low_vertices) continue;
      baseLow = true;
      if (region.observed_gain_m < -base.full_envelope.per_link[link].tracking_error_m)
        throw new Error(link + ": measured contact recovery worsened beyond the declared uncertainty.");
      fromBase &&= region.observed_gain_m > 1e-12;
    }
    return fromBase && baseLow;
  }
  function startRecoveryWatch(start, step, issued, window, prior) {
    const j = step.joint, dir = Math.sign(step.raw_target - step.expected_raw[j]);
    const prev = watchState.get(prior);
    const tracked = prev ? prev.tracked
      .filter(axis => !(issued && axis.joint === j && axis.direction !== dir))
      .map(axis => ({...axis})) : [];
    const state = {issued: Boolean(issued), joint: j, direction: dir, tracked, last_waypoint: null, settled: false, last_waypoint_settled: false};
    function includeWaypoint(raw, waypoint) {
      const joint = waypoint.joint, direction = Math.sign(waypoint.raw_target - waypoint.expected_raw[joint]);
      state.last_waypoint = {joint, target: waypoint.raw_target, direction};
      state.last_waypoint_settled = false;
      const existing = tracked.find(axis => axis.joint === joint && axis.direction === direction);
      if (existing) {
        existing.peak = Math.max(existing.peak, direction * raw[joint]);
        return;
      }
      const radiansPerTick = BENCH_TICK_RAD * (joint === "gripper" ? registration.jaw_rad_per_motor_rad : 1);
      tracked.push({joint, direction, radiansPerTick, peak: direction * raw[joint]});
    }
    includeWaypoint(start, step);
    const creditPrior = Boolean(issued && prev?.issued && prev.last_waypoint_settled &&
      prev.joint === j && prev.direction === dir &&
      prev.last_waypoint?.joint === j &&
      prev.last_waypoint.target === step.expected_raw[j] &&
      prev.last_waypoint.direction === dir &&
      dir * (start[j] - step.expected_raw[j]) > 0 &&
      dir * (step.raw_target - start[j]) > 0);
    const progressStart = creditPrior ? {...start, [j]: step.expected_raw[j]} : start;
    const watch = {
      joint: j, target: step.raw_target, issued: Boolean(issued), window, includeWaypoint,
      get settled() { return state.settled; },
      set settled(value) {
        const flag = Boolean(value);
        state.settled = flag;
        state.last_waypoint_settled = flag;
      },
      observe(raw) {
        readSample(raw, window);
        checkPose(raw, true);
        for (const axis of tracked) {
          const position = axis.direction * raw[axis.joint];
          if ((axis.peak - position) * axis.radiansPerTick > registration.tracking_rad[axis.joint])
            throw new Error(axis.joint + ": separating motion reversed beyond the registered tracking uncertainty.");
          axis.peak = Math.max(axis.peak, position);
        }
        const progressed = issued && observeRecovery(start, raw, step, progressStart);
        if (state.settled) {
          if (issued && !progressed) throw new Error("Recovery lost measured separating progress after arrival.");
          const margin = Math.max(1, Math.floor(5 / arm.scale(j)));
          if (raw[j] < Math.min(start[j], step.raw_target) - margin || raw[j] > Math.max(start[j], step.raw_target) + margin)
            throw new Error(j + ": recovery left the reviewed movement path.");
          for (const other of SERIAL_JOINTS) {
            if (other !== j && Math.max(Math.abs(raw[other] - start[other]),
                Math.abs(raw[other] - step.expected_raw[other])) * arm.scale(other) > .5 + 1e-9)
              throw new Error(other + ": stationary joint left its recovery tolerance.");
          }
        }
        return progressed;
      }
    };
    watchState.set(watch, state);
    return watch;
  }
  return Object.freeze({geometry,registration,model,pose,status,requireMatch,startFeedbackWindow,readSample,checkPose,checkEdge,checkExpected,
    checkConfig,configIdentity,checkCalibration,observeRecovery,startRecoveryWatch,confirmMatch:()=>{matched=identity();}});
}

// A synchronized servo write permits any ordering and intermediate combination
// of axis positions. Bound the entire angular box at a center pose by adding its
// half widths to the kernel's per-joint angular uncertainties. Each link then
// receives the sum of ancestor lever-arm chord bounds. Bisection only tightens
// a sufficient bound; exhaustion never counts as success.
function benchGroupBounds(arm, raw, targets, geometry, registration, angles, budget = 192, options = {}) {
  const a = angles(raw), b = angles({...raw,...targets}), box = {}, limitBox = {};
  for (const j of SERIAL_JOINTS) {
    const active = Object.hasOwn(targets,j), scale = arm.scale(j);
    const tick = BENCH_TICK_RAD * (j === "gripper" ? registration.jaw_rad_per_motor_rad : 1);
    const drift = Math.floor((.5 + 1e-9)/scale), margin = active ? Math.max(1,Math.floor(5/scale)) : 0;
    const to = active ? targets[j] : raw[j];
    const extraPair = options?.raw_extra_bounds?.[j];
    let extraLo = 0, extraHi = 0;
    if (extraPair !== undefined) {
      if (!Array.isArray(extraPair) || extraPair.length !== 2 || !Number.isFinite(extraPair[0]) ||
          !Number.isFinite(extraPair[1]) || extraPair[0] > 0 || extraPair[1] < 0) {
        throw new Error(j + ": invalid raw extra bounds.");
      }
      [extraLo, extraHi] = extraPair;
    }
    const boxPair = options?.start_box_rad?.[j];
    let negRad = 0, posRad = 0;
    if (boxPair !== undefined) {
      if (!Array.isArray(boxPair) || boxPair.length !== 2 || !Number.isFinite(boxPair[0]) ||
          !Number.isFinite(boxPair[1]) || boxPair[0] > 0 || boxPair[1] < 0) {
        throw new Error(j + ": invalid start box bounds.");
      }
      [negRad, posRad] = boxPair;
    }
    const {range_min, range_max} = arm.calibration[j];
    if (raw[j] < range_min || raw[j] > range_max || to < range_min || to > range_max ||
        (extraLo < 0 && raw[j] - drift + extraLo < range_min) ||
        (extraHi > 0 && raw[j] + drift + extraHi > range_max) ||
        (active && (to >= raw[j] || (extraLo < 0 && raw[j] - drift + extraLo <= to)) && Math.max(raw[j] + drift + extraHi, to) + margin > range_max) ||
        (active && (to <= raw[j] || (extraHi > 0 && raw[j] + drift + extraHi >= to)) && Math.min(raw[j] - drift + extraLo, to) - margin < range_min)) {
      throw new Error(j + ": grouped movement corridor outside raw calibration.");
    }
    const fresh = .5*tick/scale, path = active ? Math.max(5*tick/scale,tick) : 0;
    const bActive = (active && options?.droop_active && typeof droopBandDeg === "function")
      ? droopBandDeg(j) * BENCH_DEG_RAD : 0;
    const endNeg = active ? -bActive : 0;
    const endPos = active ? bActive : 0;
    box[j] = active ? [Math.min(a[j]-fresh+negRad, b[j]+endNeg)-path, Math.max(a[j]+fresh+posRad, b[j]+endPos)+path]
      : [a[j]-fresh+negRad, a[j]+fresh+posRad];
    const startCanCrossUp = active && (posRad > 0 || bActive > 0) && b[j] > a[j] && (a[j] + fresh + posRad >= b[j]);
    const startCanCrossDown = active && (negRad < 0 || bActive > 0) && b[j] < a[j] && (a[j] - fresh + negRad <= b[j]);
    limitBox[j] = active && b[j] > a[j] && !startCanCrossUp ? [Math.min(a[j]-fresh+negRad, b[j]+endNeg), box[j][1]]
      : active && b[j] < a[j] && !startCanCrossDown ? [box[j][0], Math.max(a[j]+fresh+posRad, b[j]+endPos)]
      : box[j];
  }
  if (budget <= 0) throw new Error("Unproved simultaneous bench step within the box subdivision budget.");
  const limitReasons = geometry.checkLimits(limitBox, registration);
  if (limitReasons.length) throw new Error("Unproved simultaneous bench step: " + limitReasons.join(", "));
  let minimum_m = Infinity, closest_link;
  const pending = [box];
  while (pending.length) {
    if (--budget < 0) throw new Error("Unproved simultaneous bench step within the box subdivision budget.");
    const part = pending.pop(), center = {}, tracking_rad = {...registration.tracking_rad};
    let longest, width = 0;
    for (const [j,[lo,hi]] of Object.entries(part)) {
      center[j] = (lo+hi)/2;
      tracking_rad[j] += (hi-lo)/2;
      if (hi-lo > width) { width=hi-lo; longest=j; }
    }
    const bound = geometry.clearancePose(center,{...registration,tracking_rad});
    if (bound.valid) {
      if (bound.minimum_m < minimum_m) { minimum_m=bound.minimum_m; closest_link=bound.closest_link; }
      continue;
    }
    if (!geometry.clearancePose(center,registration).valid || width < 1e-6) throw new Error("Unproved simultaneous bench step: " + bound.reasons.join(", "));
    const [lo,hi] = part[longest], mid = center[longest];
    pending.push({...part,[longest]:[lo,mid]}, {...part,[longest]:[mid,hi]});
  }
  return {valid:true,minimum_m,closest_link};
}
