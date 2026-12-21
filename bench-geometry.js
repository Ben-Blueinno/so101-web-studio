"use strict";

// Classic-script API. Uses the viewer's pure multiply/rotate/transform functions;
// no canvas, rendering context, controller or live configuration is instantiated.
const BENCH_TICK_RAD = 2 * Math.PI / 4095;
const BENCH_DEG_RAD = Math.PI / 180;

function benchRange(calibration, joint) {
  const {range_min: lo, range_max: hi} = calibration?.[joint] ?? {};
  if (!Number.isInteger(lo) || !Number.isInteger(hi) || lo < 0 || hi > 4095 ||
      lo >= hi || lo > 2047 || hi < 2047) throw new Error(joint + ": invalid calibration range.");
  return [lo, hi];
}

function benchJawRegistration(registration, limits) {
  const {jaw_at_2047_rad: reference, jaw_rad_per_motor_rad: ratio} = registration ?? {};
  if (!Number.isFinite(reference) || reference < limits[0] || reference > limits[1] ||
      !Number.isFinite(ratio) || ratio <= 0) throw new Error("Missing or invalid jaw angle/ratio registration.");
  return {reference, ratio};
}

function benchRawPose(raw, calibration, directions, registration, settings = SO101_ROUTE_SETTINGS, diagnostic = false) {
  const {home, limits, gripperAngles} = settings;
  const jawLimits = settings.benchJawAngles ?? gripperAngles;
  const {reference, ratio} = benchJawRegistration(registration, jawLimits);
  const angles_rad = {}, model_pose = {};
  for (const joint of Object.keys(limits)) {
    const [lo, hi] = diagnostic ? [0, 4095] : benchRange(calibration, joint);
    const sign = directions?.[joint], value = raw?.[joint];
    if (sign !== 1 && sign !== -1) throw new Error(joint + ": missing direction.");
    if (!Number.isInteger(value) || value < lo || value > hi) throw new Error(joint + ": readback outside calibrated range.");
    const delta = sign * (value - 2047) * BENCH_TICK_RAD;
    if (joint === "gripper") {
      const angle = reference + ratio * delta;
      if (!diagnostic && (angle < jawLimits[0] || angle > jawLimits[1])) throw new Error("Jaw angle outside model range.");
      angles_rad[joint] = angle;
      model_pose[joint] = (angle - gripperAngles[0]) * 100 / (gripperAngles[1] - gripperAngles[0]);
    } else {
      angles_rad[joint] = delta;
      model_pose[joint] = (delta - (home[joint] ?? 0)) / BENCH_DEG_RAD;
    }
  }
  return {angles_rad, model_pose};
}

var benchRegisteredJointEffects, createBenchGeometry;
(() => {
  const effectsByMethod = new WeakMap();
  benchRegisteredJointEffects = function benchRegisteredJointEffects(kernel) {
    if (!kernel || typeof kernel !== "object") return {registered: false, mismatch: false, effects: undefined};
    let found = false, effects;
    for (const key of ["rawPose", "pose", "sweep", "recoverySweep", "fingerprint"]) {
      const fn = kernel[key];
      if (typeof fn === "function" && effectsByMethod.has(fn)) {
        const current = effectsByMethod.get(fn);
        if (found && current !== effects) return {registered: true, mismatch: true, effects: undefined};
        found = true;
        effects = current;
      }
    }
    return {registered: found, mismatch: false, effects};
  };

  createBenchGeometry = function createBenchGeometry(model, routeSettings) {
  const identity = transform([0, 0, 0], [0, 0, 0]);
  const unit = model.meshUnit;
  if (!Number.isFinite(unit) || unit <= 0) throw new Error("Invalid mesh unit.");
  const quantization = Math.sqrt(3) * unit / 2;
  const mappingSettings = JSON.parse(JSON.stringify(routeSettings));
  const jawLimits = mappingSettings.benchJawAngles ?? mappingSettings.gripperAngles;
  const modelLimits = mappingSettings.benchLimits ?? mappingSettings.limits;
  const decoded = new Map();
  function decode(name) {
    if (!decoded.has(name)) {
      const bytes = Uint8Array.from(atob(model.meshes[name]), c => c.charCodeAt(0));
      if (!bytes.length || bytes.length % 18) throw new Error(name + ": incomplete triangles.");
      const data = new DataView(bytes.buffer);
      const points = new Map();
      for (let i = 0; i < bytes.length; i += 6) {
        const x = data.getInt16(i, true), y = data.getInt16(i+2, true), z = data.getInt16(i+4, true);
        // Exact integer key for a triplet of signed 16-bit grid coordinates.
        points.set((x + 32768) * 4294967296 + (y + 32768) * 65536 + (z + 32768), [x*unit, y*unit, z*unit]);
      }
      decoded.set(name, Array.from(points.values()));
    }
    return decoded.get(name);
  }

  function pointAt(m, [x, y, z], row) {
    return m[row] * x + m[row+4] * y + m[row+8] * z + m[row+12];
  }
  const links = new Map();
  for (const [name, visuals] of Object.entries(model.links)) {
    if (!visuals.length) continue;
    const points = [];
    let radius = 0;
    for (const [mesh, xyz, rpy] of visuals) {
      const visual = transform(xyz, rpy);
      for (const p of decode(mesh)) {
        const local = [0, 1, 2].map(i => pointAt(visual, p, i));
        if (!local.every(Number.isFinite)) throw new Error(name + ": invalid visual transform.");
        radius = Math.max(radius, Math.hypot(...local));
        points.push(local);
      }
    }
    links.set(name, {name, points, radius, levers: new Map()});
  }
  const base = links.get("base_link");
  if (!base) throw new Error("Missing base mounting mesh.");
  const bench_z_m = base.points.reduce((low, p) => Math.min(low, p[2]), Infinity);
  links.delete("base_link");

  const parents = new Map();
  const joints = model.joints.map(([name, parent, child, xyz, rpy, axis]) => {
    if ((parent !== "base_link" && !parents.has(parent)) || parents.has(child) ||
        Math.abs(Math.hypot(...axis) - 1) > 1e-10) throw new Error(name + ": invalid revolute joint tree/axis.");
    const limits = name === "gripper" ? jawLimits : modelLimits[name].map(d =>
      (mappingSettings.home[name] ?? 0) + d * BENCH_DEG_RAD);
    const joint = {name, parent, child, origin: transform(xyz, rpy), axis: [...axis], length: Math.hypot(...xyz), limits};
    parents.set(child, joint);
    return joint;
  });
  // For any articulation, distance to an ancestor pivot is at most the sum of
  // intervening origin lengths and the maximum local vertex radius.
  for (const link of links.values()) {
    let name = link.name, lever = link.radius;
    while (name !== "base_link") {
      const joint = parents.get(name);
      if (!joint) throw new Error(name + ": visual has no joint frame.");
      link.levers.set(joint.name, lever);
      lever += joint.length;
      name = joint.parent;
    }
  }
  if (!links.size) throw new Error("Missing moving geometry.");

  function frames(angles) {
    const world = {base_link: identity};
    for (const {name, child, parent, origin, axis} of joints) {
      world[child] = multiply(multiply(world[parent], origin), rotate(axis, angles[name]));
    }
    return world;
  }

  function linkPoint(angles, link, xyz) {
    if (typeof link !== "string" || !Object.hasOwn(model.links, link) ||
        !Array.isArray(xyz) || xyz.length !== 3 || !xyz.every(Number.isFinite)) throw new Error("Invalid link or local point.");
    for (const {name} of joints) if (!Number.isFinite(angles?.[name])) throw new Error(name + ": missing model angle.");
    // Refuse the named marker if a model revision no longer contains the feature.
    if (link === "gripper_link" && xyz.every((v, i) => v === [-.0104, -.000217934, -.104650294][i])) {
      const visual = model.links[link].find(v => v[0] === "wrist_roll_follower_so101_v1.stl");
      const matrix = visual && transform(visual[1], visual[2]);
      if (!matrix || !decode(visual[0]).some(p => [0, 1, 2].every(i => Math.abs(pointAt(matrix, p, i) - xyz[i]) < 1e-9))) {
        throw new Error("Fixed gripper marker is absent from this model.");
      }
    }
    const frame = frames(angles)[link];
    if (!frame) throw new Error("Unknown link frame.");
    const matrix = [...frame];
    return [0, 1, 2].map(i => pointAt(matrix, xyz, i));
  }

  function allowance(value, label) {
    if (!Number.isFinite(value) || value < 0) throw new Error(label + ": missing or invalid uncertainty.");
    return value;
  }

  function checkLimits(bounds, profile) {
    const reasons = [];
    for (const {name, limits} of joints) {
      const pair = bounds?.[name];
      if (!Array.isArray(pair) || pair.length !== 2 || !pair.every(Number.isFinite) || pair[0] > pair[1]) {
        throw new Error(name + ": missing model bounds.");
      }
      const track = allowance(profile?.tracking_rad?.[name], name + " tracking_rad");
      if (pair[0] - track < limits[0] || pair[1] + track > limits[1]) {
        reasons.push(name + " outside registered model limits");
      }
    }
    return reasons;
  }

  // Projecting three FK matrices gives the coefficients of the *exact* first
  // harmonic of every descendant vertex. Only its trough can beat both endpoints.
  function minimumArc(a, b, c, lo, hi) {
    const trough = Math.atan2(c, b) + Math.PI;
    if (Math.ceil((lo - trough) / (2*Math.PI)) <= Math.floor((hi - trough) / (2*Math.PI))) {
      return a - Math.hypot(b, c);
    }
    return a + Math.min(b*Math.cos(lo) + c*Math.sin(lo), b*Math.cos(hi) + c*Math.sin(hi));
  }

  function evaluate(angles, profile, active, end, envelope, recovery = false, observedAngles, enforceLimits = true, options = {}) {
    const sweeping = active !== null;
    const reasons = [], drift = {}, evalAngles = {...angles};
    const mount = allowance(profile?.mount_error_m, "mount_error_m");
    let nominalInterval, activeInterval, jawUnit, jawRatio = 1;
    if (sweeping) {
      if (!Number.isFinite(end) || !joints.some(j => j.name === active)) throw new Error("Invalid sweep joint/angle.");
      const [lo, hi] = benchRange(envelope?.calibration, "gripper");
      const {ratio} = benchJawRegistration(envelope?.registration, jawLimits);
      jawRatio = ratio;
      jawUnit = (hi - lo) * BENCH_TICK_RAD * ratio / 100;
    }
    for (const {name, limits} of joints) {
      const q = angles?.[name];
      if (!Number.isFinite(q)) throw new Error(name + ": missing model angle.");
      drift[name] = allowance(profile?.tracking_rad?.[name], name + " tracking_rad");
      let negRad = 0, posRad = 0;
      if (!recovery && options?.start_box_rad?.[name] !== undefined) {
        const box = options.start_box_rad[name];
        if (!Array.isArray(box) || box.length !== 2 || !Number.isFinite(box[0]) || !Number.isFinite(box[1]) ||
            box[0] > 0 || box[1] < 0) {
          throw new Error(name + ": invalid start box bounds.");
        }
        [negRad, posRad] = box;
      }
      let lo = q, hi = q;
      const baseExtra = sweeping ? .5 * (name === "gripper" ? jawUnit : BENCH_DEG_RAD) : 0;
      let limitLo, limitHi;
      if (sweeping && name === active) {
        const unitRad = name === "gripper" ? jawUnit : BENCH_DEG_RAD;
        nominalInterval = [Math.min(q, end), Math.max(q, end)];
        // The controller takes another read before writing. Bound that fresh
        // start by 0.5 units, and overshoot of fresh start/target by 5 units.
        // Its pathMargin also has a minimum of one encoder tick.
        const tickRad = name === "gripper" ? BENCH_TICK_RAD * jawRatio : BENCH_TICK_RAD;
        const margin = Math.max(5 * unitRad, tickRad);
        const bActive = (!recovery && options?.droop_active && typeof droopBandDeg === "function")
          ? droopBandDeg(name) * BENCH_DEG_RAD : 0;
        const endNeg = -bActive;
        const endPos = bActive;
        lo = Math.min(q - .5 * unitRad + negRad, end + endNeg) - margin;
        hi = Math.max(q + .5 * unitRad + posRad, end + endPos) + margin;
        activeInterval = [lo, hi];
        const startCanCrossUp = (posRad > 0 || bActive > 0) && end > q && (q + .5 * unitRad + posRad >= end);
        const startCanCrossDown = (negRad < 0 || bActive > 0) && end < q && (q - .5 * unitRad + negRad <= end);
        limitLo = (end > q && !startCanCrossUp) ? Math.min(q - .5 * unitRad + negRad, end + endNeg) : lo;
        limitHi = (end < q && !startCanCrossDown) ? Math.max(q + .5 * unitRad + posRad, end + endPos) : hi;
      } else {
        evalAngles[name] = q + (negRad + posRad) / 2;
        drift[name] += baseExtra + (posRad - negRad) / 2;
        lo = hi = evalAngles[name];
        limitLo = lo;
        limitHi = hi;
      }
      if (enforceLimits && (limitLo - drift[name] < limits[0] || limitHi + drift[name] > limits[1])) {
        reasons.push(name + " outside registered model limits");
      }
    }

    const world = frames(evalAngles);
    const observed = observedAngles && frames(observedAngles);
    const basis = sweeping ? [0, Math.PI/2, Math.PI].map(q => frames({...evalAngles, [active]: q})) : null;
    let minimum_m = Infinity, nominal_minimum_m = Infinity, closest_link;
    const per_link = {}, regions = {}, recoveryReasons = reasons.slice();
    let lowCount = 0;
    for (const link of links.values()) {
      const extra = allowance(profile?.extra_mesh_error_m?.[link.name], link.name + " extra_mesh_error_m");
      // A rigid rotation of radius R through an unknown |delta| <= d displaces
      // at most 2R sin(min(d, pi)/2). Triangle inequality covers concurrent drift.
      let tracking = 0;
      for (const [name, r] of link.levers) tracking += 2 * r * Math.sin(Math.min(Math.PI, drift[name]) / 2);
      const meshMount = 2 * quantization + extra + mount;
      const band = Math.min(.003, meshMount);
      let nominal = Infinity, corridor = Infinity;
      let observedGain = Infinity;
      let low = 0, newContact = 0, worstGain = Infinity, worstSlope = Infinity, startMin = Infinity;
      const moving = sweeping && link.levers.has(active);
      for (const p of link.points) {
        let startZ, endZ, pathLow, corridorLow, slope = 0;
        if (moving) {
          const z0 = pointAt(basis[0][link.name], p, 2), z90 = pointAt(basis[1][link.name], p, 2);
          const z180 = pointAt(basis[2][link.name], p, 2);
          const a = (z0 + z180) / 2, b = (z0 - z180) / 2, c = z90 - a;
          pathLow = minimumArc(a, b, c, ...nominalInterval);
          corridorLow = minimumArc(a, b, c, ...activeInterval);
          if (recovery) {
            startZ = pointAt(world[link.name], p, 2);
            endZ = a + b*Math.cos(end) + c*Math.sin(end);
            // dZ/dq = c cos(q) - b sin(q); sign changes for reverse travel.
            const direction = Math.sign(end - angles[active]);
            slope = minimumArc(0, direction*c, -direction*b, ...nominalInterval);
          }
        } else {
          startZ = endZ = pathLow = corridorLow = pointAt(world[link.name], p, 2);
        }
        nominal = Math.min(nominal, pathLow);
        corridor = Math.min(corridor, corridorLow);
        if (recovery) {
          startMin = Math.min(startMin, startZ - bench_z_m);
          // Protect each vertex whose full-envelope lower bound is below the
          // ordinary clearance, including stationary vertices. A link minimum
          // alone could mask a different vertex moving down into the bench.
          if (corridorLow - bench_z_m - meshMount - tracking < .010) {
            low++;
            if (observed) observedGain = Math.min(observedGain, pointAt(observed[link.name], p, 2) - startZ);
            worstGain = Math.min(worstGain, endZ - startZ);
            worstSlope = Math.min(worstSlope, slope);
          }
          if (startZ > bench_z_m && pathLow <= bench_z_m) newContact++;
        }
      }
      nominal -= bench_z_m;
      corridor -= bench_z_m;
      // Quantization of both the moving mesh and the mounting reference.
      const lower = corridor - (2 * quantization + extra + mount + tracking);
      if (!Number.isFinite(lower)) throw new Error(link.name + ": nonfinite clearance.");
      per_link[link.name] = {nominal_minimum_m: nominal, corridor_minimum_m: corridor, minimum_m: lower,
        mesh_error_m: quantization + extra, plane_error_m: quantization + mount, tracking_error_m: tracking};
      nominal_minimum_m = Math.min(nominal_minimum_m, nominal);
      if (lower < minimum_m) { minimum_m = lower; closest_link = link.name; }
      if (recovery) {
        if (startMin < -band) recoveryReasons.push(link.name + " exceeds initial contact depth band");
        if (low && (worstSlope < -1e-12 || worstGain <= 1e-12)) recoveryReasons.push(link.name + " has a low vertex that does not rise");
        if (newContact) recoveryReasons.push(link.name + " creates new nominal contact");
        regions[link.name] = {start_minimum_m: startMin, band_m: band, low_vertices: low,
          minimum_gain_m: low ? worstGain : null, minimum_slope_m_per_rad: low ? worstSlope : null,
          new_contact_vertices: newContact, ...(observed && low ? {observed_gain_m: observedGain} : {})};
        lowCount += low;
      }
    }
    if (minimum_m < .010) reasons.push("below 10 mm ordinary clearance");
    const full = {minimum_m, nominal_minimum_m, closest_link, per_link, valid: reasons.length === 0, reasons,
      ...(sweeping ? {active_interval_rad: activeInterval} : {})};
    if (!recovery) return full;
    if (!lowCount) recoveryReasons.push("ordinary clearance available");
    return {contract: "nominal_supervised", full_envelope_certified: false,
      valid: !recoveryReasons.length, reasons: recoveryReasons, nominal_minimum_m,
      per_link: regions, full_envelope: full};
  }
  // Bind a persisted registration to the complete geometry and angular limits.
  const geometrySource = JSON.stringify([model, routeSettings]);
  let digest;
  function fingerprint() {
    return digest ??= crypto.subtle.digest("SHA-256", new TextEncoder().encode(geometrySource))
      .then(bytes => Array.from(new Uint8Array(bytes), b => b.toString(16).padStart(2, "0")).join(""));
  }
  const totalAxisErr = joints.reduce((s, j) => s + Math.abs(Math.hypot(...j.axis) - 1), 0);
  const jointEffects = Object.freeze(Object.fromEntries(joints.map(j => {
    const desc = [...links.values()].filter(l => l.levers.has(j.name));
    const maxZ = Object.create(null);
    let tilt = null, axisErr = 0;
    if (j.parent === "base_link") {
      const [ax, ay, az] = j.axis, m = j.origin;
      axisErr = Math.abs(Math.hypot(ax, ay, az) - 1);
      const wx = m[0]*ax + m[4]*ay + m[8]*az, wy = m[1]*ax + m[5]*ay + m[9]*az;
      tilt = Math.hypot(wx, wy);
    }
    const nearZ = tilt !== null && tilt < 1e-4;
    for (const l of desc) {
      const leverBound = l.levers.get(j.name) * (1 + 5 * totalAxisErr);
      maxZ[l.name] = nearZ && Number.isFinite(leverBound)
        ? 2 * leverBound * (tilt / (1 - axisErr) + 3 * axisErr) + 1e-11 * Math.max(1, leverBound)
        : Infinity;
    }
    return [j.name, Object.freeze({
      descendants: Object.freeze(desc.map(l => l.name)),
      maxZDeltaByLink: Object.freeze(maxZ),
      nearZInvariant: nearZ
    })];
  })));
  const rawPose = (raw, calibration, directions, registration) => benchRawPose(raw, calibration, directions, registration, mappingSettings);
  const pose = (angles, profile, options) => evaluate(angles, profile, null, undefined, undefined, false, undefined, true, options);
  const recoverySweep = (angles, joint, end, profile, envelope) => evaluate(angles, profile, joint, end, envelope, true);
  const sweep = (angles, joint, end, profile, envelope, options) => {
    if (typeof joint !== "string") throw new Error("Invalid sweep joint.");
    return evaluate(angles, profile, joint, end, envelope, false, undefined, true, options);
  };
  for (const fn of [rawPose, pose, sweep, recoverySweep, fingerprint]) {
    effectsByMethod.set(fn, jointEffects);
  }
  return Object.freeze({bench_z_m, fingerprint, linkPoint, checkLimits, jointEffects,
    rawPose,
    diagnosticPose: (raw, calibration, directions, registration) => benchRawPose(raw, calibration, directions, registration, mappingSettings, true),
    observeRecovery: (start, joint, end, profile, envelope, actual) => evaluate(start, profile, joint, end, envelope, true, actual),
    pose,
    clearancePose: (angles, profile) => evaluate(angles, profile, null, undefined, undefined, false, undefined, false),
    recoverySweep,
    sweep});
  };
})();
