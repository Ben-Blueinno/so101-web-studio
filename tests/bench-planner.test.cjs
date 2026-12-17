const {test} = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const fixture = require("./fixtures/bench-contact-arm-a.json");

const root = path.resolve(__dirname, "..");
const sources = ["so101-route-settings.js", "so101-tabletop-model.js", "so101-viewer.js", "bench-geometry.js", "bench-planner.js"];
const api = Function(sources.filter(p => fs.existsSync(path.join(root, p))).map(p =>
  fs.readFileSync(path.join(root, p), "utf8")).join("\n") + `
  return {model:SO101_MODEL, settings:SO101_ROUTE_SETTINGS, createGeometry:createBenchGeometry, geo:createBenchGeometry(SO101_MODEL,SO101_ROUTE_SETTINGS), transform, multiply, rotate,
    map:benchRawPose, defaults: typeof defaultBenchRegistration === "function" && defaultBenchRegistration,
    build: typeof buildBenchPlan === "function" && buildBenchPlan, validate: typeof validateBenchPlan === "function" && validateBenchPlan,
    corridor: typeof benchRawCorridorAllows === "function" && benchRawCorridorAllows};
`)();
const joints = Object.keys(fixture.calibration);
const goal = Object.fromEntries(joints.map(j => [j, 2047]));
const cfg = {calibration:fixture.calibration, directions:fixture.directions};
function registration() {
  assert.equal(typeof api.defaults, "function", "registered model assumptions must be explicit");
  return api.defaults(api.model, api.settings);
}
const scale = j => j === "gripper" ? 100 / (2931 - 1468) : 360/4095;
const angles = (raw, reg) => api.map(raw, cfg.calibration, cfg.directions, reg).angles_rad;

// Independent recording audit: rotate each actual world-space vertex about the
// active pivot using Rodrigues' formula (the kernel projects three FK frames).
function point(matrix, p, w) {
  return [0,1,2].map(i => matrix[i]*p[0] + matrix[i+4]*p[1] + matrix[i+8]*p[2] + w*matrix[i+12]);
}
const localVertices = Object.fromEntries(Object.entries(api.model.links).filter(([name]) => name !== "base_link")
  .map(([name,visuals]) => [name,visuals.flatMap(([mesh,xyz,rpy]) => {
    const data = Buffer.from(api.model.meshes[mesh],"base64"), unique = new Map(), frame = api.transform(xyz,rpy);
    for (let i=0; i<data.length; i+=6) {
      const xyz = [0,2,4].map(d => data.readInt16LE(i+d)*api.model.meshUnit);
      unique.set(xyz.join(","),xyz);
    }
    return Array.from(unique.values(),p=>point(frame,p,1));
  })]));
function harmonicMin(a,b,c,lo,hi) {
  const evaluate = q => a+b*Math.cos(q)+c*Math.sin(q);
  const minPhase = Math.atan2(-c,-b);
  const interior = minPhase + 2*Math.PI*Math.ceil((lo-minPhase)/(2*Math.PI));
  return Math.min(evaluate(lo),evaluate(hi),interior <= hi ? evaluate(interior) : Infinity);
}
function auditRecovery(step, reg) {
  const {joint,expected_raw,raw_target,bounds} = step;
  const start = angles(expected_raw,reg);
  const dq = angles({...expected_raw,[joint]:raw_target},reg)[joint] - start[joint];
  const full = bounds.full_envelope;
  const [c0,c1] = full.active_interval_rad.map(q=>q-start[joint]);
  const lo = Math.min(dq,0), hi = Math.max(dq,0), sign = Math.sign(dq);
  const frames = {base_link:api.transform([0,0,0],[0,0,0])};
  const moving = new Set();
  let pivot, axis;
  for (const [j,parent,child,xyz,rpy,u] of api.model.joints) {
    const origin = api.multiply(frames[parent],api.transform(xyz,rpy));
    if (j === joint) {
      pivot = origin.slice(12,15);
      axis = point(origin,u,0);
    }
    if (j === joint || moving.has(parent)) moving.add(child);
    frames[child] = api.multiply(origin,api.rotate(u,start[j]));
    const margin = full.per_link[child];
    const uncertainty = margin.mesh_error_m + margin.plane_error_m + margin.tracking_error_m;
    let low = 0, worstGain = Infinity;
    for (const p of localVertices[child]) {
      const world = point(frames[child],p,1), z = world[2]-api.geo.bench_z_m;
      let b = 0, c = 0;
      if (moving.has(child)) {
        const r = world.map((x,i) => x-pivot[i]);
        const parallel = axis.reduce((sum,v,i) => sum+v*r[i],0);
        b = r[2]-parallel*axis[2];
        c = axis[0]*r[1]-axis[1]*r[0];
      }
      const a = z-b;
      if (z > 0) assert.ok(harmonicMin(a,b,c,lo,hi) > 0,child+" introduced contact");
      if (harmonicMin(a,b,c,c0,c1)-uncertainty >= .010) continue;
      const gain = b*(Math.cos(dq)-1)+c*Math.sin(dq);
      assert.ok(gain > 0,child+" low vertex failed to rise");
      assert.ok(harmonicMin(0,sign*c,-sign*b,lo,hi) >= -1e-12,child+" low vertex descended");
      low++;
      worstGain = Math.min(worstGain,gain);
    }
    assert.equal(low,bounds.per_link[child].low_vertices);
    if (low) assert.ok(Math.abs(worstGain-bounds.per_link[child].minimum_gain_m) < 1e-12);
  }
}
function build(start, target, reg, options) {
  assert.equal(typeof api.build, "function", "asynchronous bench planner must exist");
  return api.build(cfg, start, target, reg, api.geo, options);
}

test("reported model-limit refusal retains full-precision projection despite positive nominal clearance", async () => {
  // Synthetic bounds include a shoulder angle outside the physical bench envelope.
  const calibration=structuredClone(cfg.calibration);
  calibration.shoulder_lift.range_min=600;
  calibration.elbow_flex.range_max=3119;
  const config={calibration,directions:cfg.directions};
  const start={shoulder_pan:1873,shoulder_lift:600,elbow_flex:3114,wrist_flex:2376,wrist_roll:2138,gripper:1953};
  const reg=registration(), mapped=api.geo.rawPose(start,calibration,cfg.directions,reg);
  const pose=api.geo.pose(mapped.angles_rad,reg);
  assert.ok(Math.abs(mapped.model_pose.shoulder_lift - (-87.10174554963358)) < 1e-10);
  assert.ok(Math.abs(pose.nominal_minimum_m - .01840018785401105) < 1e-10);
  assert.deepEqual(pose.reasons,["shoulder_lift outside registered model limits"]);
  const plan=await api.build(config,start,goal,reg,api.geo);
  assert.equal(plan.outcome,"no_checked_route");
  assert.equal(plan.reason,"shoulder_lift outside registered model limits");
  assert.equal(plan.search_checks,0);
  assert.deepEqual(plan.steps,[]);
});

test("standard home jaw and mounting assumptions preserve pending physical registration", () => {
  const r = registration();
  assert.equal(r.status, "unverified");
  assert.equal(r.jaw_at_2047_rad, api.settings.gripperAngles.reduce((a,b)=>a+b)/2);
  assert.equal(r.jaw_rad_per_motor_rad, 1);
  assert.equal(r.mount_error_m, .002);
  for (const j of joints) assert.equal(r.tracking_rad[j], Math.PI / 360);
});
for (const [name,start] of Object.entries(fixture.poses)) {
  test(name + " needs a nominal separating start followed by full-envelope steps to 2047", async () => {
    const reg = registration();
    const wrist = api.geo.recoverySweep(angles(start,reg), "wrist_flex",
      angles({...start,wrist_flex:start.wrist_flex-5},reg).wrist_flex, reg, {calibration:cfg.calibration,registration:reg});
    assert.equal(wrist.valid,false);
    const plan = await build(start,goal,reg);
    assert.equal(plan.outcome,"checked",plan.reason);
    assert.equal(plan.registration_status,"unverified");
    assert.equal(plan.contract,"nominal_supervised_then_full_envelope");
    assert.equal(plan.full_envelope_certified,false);
    const recoveryCount = plan.steps.filter(step => step.kind === "lift_away").length;
    assert.deepEqual([recoveryCount, plan.steps.length - recoveryCount],
      name === "reported_bench_contact" ? [44,48] : [41,56]);
    assert.equal(plan.steps[0].kind,"lift_away");
    assert.equal(plan.steps.at(-1).kind,"ordinary");
    const pose = {...start};
    let ordinary = false;
    for (const s of plan.steps) {
      assert.deepEqual(s.expected_raw,pose);
      const recovering = s.kind === "lift_away";
      if (recovering) {
        assert.equal(ordinary,false);
        assert.equal(s.max_fresh_units,1);
        auditRecovery(s, reg);
        assert.equal(s.bounds.contract,"nominal_supervised");
        assert.ok(Object.values(s.bounds.per_link).some(l => l.low_vertices && l.minimum_gain_m > 0));
      } else {
        ordinary = true;
        assert.equal(s.bounds.valid,true);
        assert.ok(s.bounds.minimum_m >= .010);
      }
      assert.ok(Math.abs(pose[s.joint]-s.raw_target)*scale(s.joint) <= (recovering ? .5 : 2.5));
      pose[s.joint] = s.raw_target;
    }
    assert.deepEqual(pose,goal);
    assert.equal((await api.validate(cfg,start,goal,reg,api.geo,plan)).valid,true);
    const bad = structuredClone(plan);
    bad.full_envelope_certified = true;
    assert.equal((await api.validate(cfg,start,goal,reg,api.geo,bad)).valid,false);
    bad.full_envelope_certified = false;
    bad.steps[0].bounds.full_envelope.minimum_m = 1;
    assert.equal((await api.validate(cfg,start,goal,reg,api.geo,bad)).valid,false);
  });
}
test("a wrist-only goal across the bench trough requires a temporary raised waypoint",async () => {
  const reg = registration();
  const start = {...fixture.poses.reported_bench_contact,shoulder_lift:2047,elbow_flex:2420};
  const target = {...start,wrist_flex:2047};
  const plan = await build(start,target,reg);
  assert.equal(plan.outcome,"checked",plan.reason);
  assert.ok(plan.steps.some(s=>s.joint === "shoulder_lift" && s.raw_target !== 2047));
  assert.equal(plan.steps.filter(s=>s.joint === "shoulder_lift").at(-1).raw_target,2047);
  assert.equal((await api.validate(cfg,start,target,reg,api.geo,plan)).valid,true);
});
test("budget exhaustion and cancellation return no partial executable route",async () => {
  const start = fixture.poses.reported_bench_contact, reg = registration();
  const opts = {max_checks:2};
  const a = await build(start,goal,reg,opts), b = await build(start,goal,reg,opts);
  assert.equal(a.outcome,"no_checked_route");
  assert.deepEqual(a,b);
  assert.match(a.reason,/budget/i);
  assert.deepEqual(a.steps,[]);
  const abort = new AbortController();
  const cancelled = await build(start,goal,reg,{signal:abort.signal,yield_every:1,yield_control:async()=>abort.abort()});
  assert.match(cancelled.reason,/cancel/i);
  assert.deepEqual(cancelled.steps,[]);
});
test("raw limits, deep contact and inconsistent/unknown registration fail closed",async () => {
  const reg = registration(), start = fixture.poses.reported_bench_contact;
  for (const [from,to,profile,reason] of [
    [{...start,wrist_roll:-1},goal,reg,/range/],
    [start,{...goal,elbow_flex:3115},reg,/range/],
    [{...start,shoulder_lift:2047},goal,reg,/band|depth/],
    [start,goal,{...reg,jaw_at_2047_rad:undefined},/jaw/i],
    [start,goal,{...reg,status:"inconsistent"},/registration/i]
  ]) {
    const plan = await build(from,to,profile);
    assert.equal(plan.outcome,"no_checked_route");
    assert.match(plan.reason,reason);
    assert.deepEqual(plan.steps,[]);
  }
});
test("a positive 3.17 mm start may rise until an ordinary finish is available", async () => {
  const start = {...fixture.poses.reported_bench_contact,shoulder_lift:1978};
  const reg = registration(), current = api.geo.pose(angles(start,reg),reg);
  assert.ok(current.nominal_minimum_m > .003 && !current.valid);
  const plan = await build(start,goal,reg);
  assert.equal(plan.outcome,"checked",plan.reason);
  assert.equal(plan.steps[0].kind,"lift_away");
  assert.equal(plan.steps.at(-1).kind,"ordinary");
});
test("clear starts use ordinary motion and stale registration or calibration invalidates the offer",async () => {
  const reg = registration(), start = {...goal, shoulder_pan:2010};
  const plan = await build(start,goal,reg);
  assert.equal(plan.outcome,"checked",plan.reason);
  assert.ok(plan.steps.every(s => s.kind === "ordinary" && s.max_fresh_units === 3));
  assert.equal(plan.full_envelope_certified,true);
  const changed = structuredClone(cfg);
  changed.calibration.shoulder_pan.homing_offset++;
  for (const [c,r] of [[changed,reg],[cfg,{...reg,mount_error_m:.0021}],[cfg,{...reg,status:"verified"}]]) {
    assert.equal((await api.validate(c,start,goal,r,api.geo,plan)).valid,false);
  }
});
test("a command cannot depend on the controller corridor crossing a calibrated raw limit",async () => {
  const c = structuredClone(cfg);
  c.calibration.shoulder_pan.range_min = 2046;
  c.calibration.shoulder_pan.range_max = 2052;
  const plan = await api.build(c,goal,{...goal,shoulder_pan:2048},registration(),api.geo,{max_checks:32});
  assert.equal(plan.outcome,"no_checked_route");
  assert.ok(plan.blocked_checks.calibrated_raw_corridor > 0);
  assert.equal(plan.blocked_checks.tabletop,0);
  assert.deepEqual(plan.steps,[]);
});

test("ordinary route from the recorded raw-2254 transition precludes another nominal step", async () => {
  const reg = registration(), joint = "elbow_flex";
  const start = {...fixture.poses.reported_bench_contact, [joint]:2254};
  const next = {...start, [joint]:2249};
  const options = {yield_control:async () => {}};
  const ordinary = await build(start,goal,reg,options);
  assert.equal(ordinary.outcome,"checked",ordinary.reason);
  assert.equal(ordinary.steps.length,48);
  assert.ok(ordinary.steps.every(s => s.kind === "ordinary"));
  const suffix = await build(next,goal,reg,options);
  assert.equal(suffix.outcome,"checked",suffix.reason);
  assert.equal(suffix.steps.length,48);
  assert.ok(suffix.steps.every(s => s.kind === "ordinary"));
  const bounds = api.geo.recoverySweep(angles(start,reg),joint,angles(next,reg)[joint],
    reg,{calibration:cfg.calibration,registration:reg});
  assert.equal(bounds.valid,true);
  assert.ok(bounds.full_envelope.minimum_m < 0);
  const {range_min, range_max} = cfg.calibration[joint];
  const edge = {joint,expected_raw:start,raw_target:next[joint],kind:"lift_away",max_fresh_units:1,
    target:(next[joint] - (range_min + range_max)/2)*scale(joint),bounds};
  const offered = {...suffix,steps:[edge,...suffix.steps],full_envelope_certified:false,
    contract:"nominal_supervised_then_full_envelope",minimum_clearance_m:bounds.full_envelope.minimum_m,
    closest_link:bounds.full_envelope.closest_link};
  const checked = await api.validate(cfg,start,goal,reg,api.geo,offered,options);
  assert.equal(checked.valid,false,"replay accepted a gratuitous genuine nominal edge");
  assert.match(checked.reason,/ordinary|policy/i);
});

test("validation catches edits to a step after independent replay has checked it", async () => {
  const reg = registration(), start = {...goal,shoulder_pan:1947};
  const plan = await build(start,goal,reg);
  assert.equal(plan.steps.length,4);
  let yields = 0;
  const checked = await api.validate(cfg,start,goal,reg,api.geo,plan,{yield_every:1,yield_control() {
    if (++yields === 2) plan.steps[0].raw_target = 99999;
  }});
  assert.equal(plan.steps[0].raw_target,99999);
  assert.equal(checked.valid,false,"replay approved an offer containing raw 99999");
});

test("validation binds its starting offer and every planning input across yields", async () => {
  const reg = registration(), start = {...goal,shoulder_pan:1947};
  const plan = await build(start,goal,reg);
  const broken = structuredClone(plan);
  broken.steps[0].raw_target = 99999;
  const pending = api.validate(cfg,start,goal,reg,api.geo,broken);
  broken.steps[0].raw_target = plan.steps[0].raw_target;
  assert.equal((await pending).valid,false,"offer was read after the initial fingerprint await");
  for (const mutate of [
    p => { p.cfg.calibration.shoulder_pan.homing_offset++; },
    p => { p.cfg.directions.elbow_flex *= -1; },
    p => { p.start.shoulder_pan++; },
    p => { p.goal.gripper++; },
    p => { p.reg.tracking_rad.gripper *= 2; },
    p => { p.geometry.sweep = () => { throw new Error("geometry changed"); }; },
    p => { p.geometry.jointEffects = undefined; }
  ]) {
    const inputs = structuredClone({cfg,start,goal,reg});
    inputs.geometry = {...api.geo};
    let changed = false;
    const options = {yield_every:1,yield_control() {
      if (!changed) { mutate(inputs); changed = true; }
    }};
    const checked = await api.validate(inputs.cfg,inputs.start,inputs.goal,inputs.reg,inputs.geometry,plan,options);
    assert.equal(checked.valid,false,mutate.toString());
  }
});

test("validation returns an independent deeply frozen copy for execution", async () => {
  const reg = registration(), start = {...goal,shoulder_pan:1947};
  const plan = await build(start,goal,reg);
  const checked = await api.validate(cfg,start,goal,reg,api.geo,plan);
  assert.equal(checked.valid,true,checked.reason);
  assert.deepEqual(checked.validated_plan,plan);
  function assertFrozen(value) {
    if (value && typeof value === "object") {
      assert.ok(Object.isFrozen(value));
      Object.values(value).forEach(assertFrozen);
    }
  }
  assertFrozen(checked.validated_plan);
  const target = plan.steps[0].raw_target;
  plan.steps[0].raw_target = 99999;
  assert.equal(checked.validated_plan.steps[0].raw_target,target);
});

test("independent replay and recovery policy share the validation budget and cancellation", async () => {
  const reg = registration(), start = fixture.poses.reported_bench_contact;
  const options = {yield_control:async () => {},yield_every:1};
  const plan = await build(start,goal,reg,options);
  assert.equal(plan.outcome,"checked",plan.reason);
  const exhaustion = await api.validate(cfg,start,goal,reg,api.geo,plan,{...options,max_checks:plan.steps.length});
  assert.equal(exhaustion.valid,false);
  assert.match(exhaustion.reason,/budget/);
  let yields = 0;
  const abort = new AbortController();
  const stopped = await api.validate(cfg,start,goal,reg,api.geo,plan,{...options,signal:abort.signal,
    yield_control() { if (++yields > plan.steps.length) abort.abort(); }});
  assert.equal(stopped.valid,false);
  assert.match(stopped.reason,/cancel/);
});

test("a valid ordinary pan edge can dead-end before the true ordinary transition", async () => {
  const start = {...fixture.poses.reported_bench_contact,elbow_flex:2274};
  const reg = registration(), joint = "shoulder_pan", panTarget = {...start,[joint]:start[joint]-28};
  const pan = api.geo.sweep(angles(start,reg),joint,angles(panTarget,reg)[joint],reg,
    {calibration:cfg.calibration,registration:reg});
  assert.equal(pan.valid,true);
  const options = {yield_control:async () => {}};
  const plan = await build(start,goal,reg,options);
  assert.equal(plan.outcome,"checked",plan.reason);
  assert.equal(plan.steps.filter(s => s.kind === "lift_away").length,4);
  assert.equal(plan.steps.find(s => s.kind === "ordinary").expected_raw.elbow_flex,2254);
  assert.equal((await api.validate(cfg,start,goal,reg,api.geo,plan,options)).valid,true);
});

test("the fingerprinted geometry retains its raw-angle mapping when source settings are edited", async () => {
  const start = {...goal,shoulder_pan:1947}, reg = registration();
  const plan = await build(start,goal,reg);
  const limits = [...api.settings.gripperAngles];
  try {
    const result = await api.validate(cfg,start,goal,reg,api.geo,plan,{yield_every:1,yield_control() {
      api.settings.gripperAngles[1] = 0;
    }});
    assert.equal(result.valid,true,result.reason);
    assert.deepEqual(result.validated_plan,plan);
  } finally {
    api.settings.gripperAngles.splice(0,2,...limits);
  }
});

test("defaultBenchRegistration anchors 1:1 jaw from calibrated closed stop with integer and span guards", () => {
  const tick = 2 * Math.PI / 4095;
  const [gLo] = api.settings.gripperAngles;
  const dec16Cal = {
    shoulder_pan: {id:1,drive_mode:0,homing_offset:0,range_min:683,range_max:3411},
    shoulder_lift: {id:2,drive_mode:0,homing_offset:0,range_min:843,range_max:3250},
    elbow_flex: {id:3,drive_mode:0,homing_offset:0,range_min:942,range_max:3152},
    wrist_flex: {id:4,drive_mode:0,homing_offset:0,range_min:893,range_max:3201},
    wrist_roll: {id:5,drive_mode:0,homing_offset:0,range_min:0,range_max:4095},
    gripper: {id:6,drive_mode:0,homing_offset:0,range_min:1326,range_max:2849},
  };
  const pos = api.defaults(api.model, api.settings, dec16Cal, cfg.directions);
  assert.equal(pos.jaw_reference_source, "calibrated_closed_stop");
  assert.ok(Math.abs(pos.jaw_at_2047_rad - (gLo + (2047 - 1326) * tick)) < 1e-12);
  const negDirs = {...cfg.directions, gripper: -1};
  const neg = api.defaults(api.model, api.settings, dec16Cal, negDirs);
  assert.equal(neg.jaw_reference_source, "calibrated_closed_stop");
  assert.ok(Math.abs(neg.jaw_at_2047_rad - (gLo + (2849 - 2047) * tick)) < 1e-12);
  assert.ok(Math.abs(api.geo.rawPose({...goal, gripper: 2849}, dec16Cal, negDirs, neg).angles_rad.gripper - gLo) < 1e-12);
  assert.ok(Math.abs(api.geo.rawPose({...goal, gripper: 1326}, dec16Cal, negDirs, neg).angles_rad.gripper - (gLo + (2849 - 1326) * tick)) < 1e-12);
  const badNull = structuredClone(dec16Cal);
  badNull.gripper.range_min = null;
  const fromNull = api.defaults(api.model, api.settings, badNull, cfg.directions);
  assert.equal(fromNull.jaw_reference_source, "urdf_midpoint");
  assert.equal(fromNull.jaw_at_2047_rad, (api.settings.gripperAngles[0] + api.settings.gripperAngles[1]) / 2);
  const wideGrip = structuredClone(dec16Cal);
  wideGrip.gripper = {id:6,drive_mode:0,homing_offset:0,range_min:100,range_max:4000};
  const fallback = api.defaults(api.model, api.settings, wideGrip, cfg.directions);
  assert.equal(fallback.jaw_reference_source, "urdf_midpoint_fallback");
  assert.equal(fallback.jaw_at_2047_rad, (api.settings.gripperAngles[0] + api.settings.gripperAngles[1]) / 2);
});

test("real calibrated SO-101 resting poses at wide angles and near stops plan validated full-envelope routes", async () => {
  const dec16Cal = {
    shoulder_pan: {id:1,drive_mode:0,homing_offset:0,range_min:683,range_max:3411},
    shoulder_lift: {id:2,drive_mode:0,homing_offset:0,range_min:843,range_max:3250},
    elbow_flex: {id:3,drive_mode:0,homing_offset:0,range_min:942,range_max:3152},
    wrist_flex: {id:4,drive_mode:0,homing_offset:0,range_min:893,range_max:3201},
    wrist_roll: {id:5,drive_mode:0,homing_offset:0,range_min:0,range_max:4095},
    gripper: {id:6,drive_mode:0,homing_offset:0,range_min:1326,range_max:2849},
  };
  const histCal = structuredClone(cfg.calibration);
  histCal.shoulder_lift.range_min = 806;
  histCal.elbow_flex.range_max = 3119;
  const scenarios = [
    {name: "Dec16 Attempt 5 closed jaw", cal: dec16Cal, dirs: cfg.directions,
      start: {shoulder_pan:2084,shoulder_lift:867,elbow_flex:2617,wrist_flex:3136,wrist_roll:2049,gripper:1343}},
    {name: "Dec16 Attempt 5 jaw at range_min", cal: dec16Cal, dirs: cfg.directions,
      start: {shoulder_pan:2084,shoulder_lift:867,elbow_flex:2617,wrist_flex:3136,wrist_roll:2049,gripper:1326}},
    {name: "Dec16 Attempt 5 wide open jaw", cal: dec16Cal, dirs: cfg.directions,
      start: {shoulder_pan:2084,shoulder_lift:867,elbow_flex:2617,wrist_flex:3136,wrist_roll:2049,gripper:2849}},
    {name: "Dec16 Attempt 5 reversed gripper closed at max", cal: dec16Cal, dirs: {...cfg.directions, gripper: -1},
      start: {shoulder_pan:2084,shoulder_lift:867,elbow_flex:2617,wrist_flex:3136,wrist_roll:2049,gripper:2849}},
    {name: "Dec16 Attempt 5 wrist_roll at 0", cal: dec16Cal, dirs: cfg.directions,
      start: {shoulder_pan:2084,shoulder_lift:867,elbow_flex:2617,wrist_flex:3136,wrist_roll:0,gripper:1343}},
    {name: "Dec2 Follower A", cal: cfg.calibration, dirs: cfg.directions,
      start: {shoulder_pan:1498,shoulder_lift:984,elbow_flex:3096,wrist_flex:1311,wrist_roll:2559,gripper:2666}},
    {name: "Historical shoulder_lift 806", cal: histCal, dirs: cfg.directions,
      start: {shoulder_pan:1873,shoulder_lift:806,elbow_flex:3119,wrist_flex:2376,wrist_roll:2138,gripper:1953}},
  ];
  for (const s of scenarios) {
    const reg = api.defaults(api.model, api.settings, s.cal, s.dirs);
    const config = {calibration: s.cal, directions: s.dirs};
    const plan = await api.build(config, s.start, goal, reg, api.geo);
    assert.equal(plan.outcome, "checked", `${s.name}: ${plan.reason}`);
    assert.equal(plan.full_envelope_certified, true, s.name);
    assert.ok(plan.minimum_clearance_m >= .010, s.name);
    const replay = await api.validate(config, s.start, goal, reg, api.geo, plan);
    assert.equal(replay.valid, true, `${s.name}: ${replay.reason}`);
  }
});

test("outward motion toward a calibrated stop, zero-move near a stop, and gross miscalibration still fail closed", async () => {
  const dec16Cal = {
    shoulder_pan: {id:1,drive_mode:0,homing_offset:0,range_min:683,range_max:3411},
    shoulder_lift: {id:2,drive_mode:0,homing_offset:0,range_min:843,range_max:3250},
    elbow_flex: {id:3,drive_mode:0,homing_offset:0,range_min:942,range_max:3152},
    wrist_flex: {id:4,drive_mode:0,homing_offset:0,range_min:893,range_max:3201},
    wrist_roll: {id:5,drive_mode:0,homing_offset:0,range_min:0,range_max:4095},
    gripper: {id:6,drive_mode:0,homing_offset:0,range_min:1326,range_max:2849},
  };
  const units = Object.fromEntries(joints.map(j => [j, j === "gripper" ? 100 / (dec16Cal[j].range_max - dec16Cal[j].range_min) : 360 / 4095]));
  const nearMin = {...goal, shoulder_lift: 850};
  assert.equal(api.corridor(nearMin, "shoulder_lift", 850, units, dec16Cal), false, "zero-move near stop must fail symmetric check");
  assert.equal(api.corridor(nearMin, "shoulder_lift", 870, units, dec16Cal), true, "strictly inward move is permitted");
  assert.equal(api.corridor(goal, "shoulder_lift", goal.shoulder_lift, units, dec16Cal), true, "zero-move at midpoint is permitted");
  const reg = api.defaults(api.model, api.settings, dec16Cal, cfg.directions);
  const outward = await api.build({calibration: dec16Cal, directions: cfg.directions}, {...goal, shoulder_lift: 920}, {...goal, shoulder_lift: 850}, reg, api.geo, {max_checks: 64});
  assert.equal(outward.outcome, "no_checked_route");
  assert.ok(outward.blocked_checks.calibrated_raw_corridor > 0);
  const badCal = structuredClone(dec16Cal);
  badCal.shoulder_lift.range_min = 500;
  const gross = await api.build({calibration: badCal, directions: cfg.directions}, {...goal, shoulder_lift: 511}, goal, reg, api.geo);
  assert.equal(gross.outcome, "no_checked_route");
  assert.equal(gross.reason, "shoulder_lift outside registered model limits");
});

test("live folded SO-101 resting pose and extreme 6-joint corners plan and validate within default budget", async () => {
  const dec17Cal = {
    shoulder_pan: {id:1,drive_mode:0,homing_offset:0,range_min:683,range_max:3411},
    shoulder_lift: {id:2,drive_mode:0,homing_offset:0,range_min:820,range_max:3250},
    elbow_flex: {id:3,drive_mode:0,homing_offset:0,range_min:920,range_max:3152},
    wrist_flex: {id:4,drive_mode:0,homing_offset:0,range_min:893,range_max:3201},
    wrist_roll: {id:5,drive_mode:0,homing_offset:0,range_min:0,range_max:4095},
    gripper: {id:6,drive_mode:0,homing_offset:0,range_min:1430,range_max:2900},
  };
  const config = {calibration: dec17Cal, directions: cfg.directions};
  const reg = api.defaults(api.model, api.settings, dec17Cal, cfg.directions);

  const liveStart = {shoulder_pan:2148,shoulder_lift:839,elbow_flex:3079,wrist_flex:2875,wrist_roll:2048,gripper:1434};
  const liveTarget = {...goal, wrist_roll: 2048};
  const livePlan = await api.build(config, liveStart, liveTarget, reg, api.geo);
  assert.equal(livePlan.outcome, "checked", livePlan.reason);
  assert.ok(livePlan.search_checks < 500, `expected < 500 checks, got ${livePlan.search_checks}`);
  assert.equal(livePlan.steps[0].kind, "lift_away");
  assert.equal(livePlan.steps.at(-1).kind, "ordinary");
  const liveReplay = await api.validate(config, liveStart, liveTarget, reg, api.geo, livePlan);
  assert.equal(liveReplay.valid, true, liveReplay.reason);

  const cornerStart = {shoulder_pan:683,shoulder_lift:839,elbow_flex:3079,wrist_flex:2875,wrist_roll:0,gripper:1430};
  const cornerPlan = await api.build(config, cornerStart, goal, reg, api.geo);
  assert.equal(cornerPlan.outcome, "checked", cornerPlan.reason);
  const cornerReplay = await api.validate(config, cornerStart, goal, reg, api.geo, cornerPlan);
  assert.equal(cornerReplay.valid, true, cornerReplay.reason);
});

test("real SO-101 jaw-only blockage unlocks via ordinary gripper step without lift_away", async () => {
  const dec17Cal = {
    shoulder_pan: {id:1,drive_mode:0,homing_offset:0,range_min:683,range_max:3411},
    shoulder_lift: {id:2,drive_mode:0,homing_offset:0,range_min:820,range_max:3250},
    elbow_flex: {id:3,drive_mode:0,homing_offset:0,range_min:920,range_max:3152},
    wrist_flex: {id:4,drive_mode:0,homing_offset:0,range_min:893,range_max:3201},
    wrist_roll: {id:5,drive_mode:0,homing_offset:0,range_min:0,range_max:4095},
    gripper: {id:6,drive_mode:0,homing_offset:0,range_min:1430,range_max:2900},
  };
  const config = {calibration: dec17Cal, directions: cfg.directions};
  const reg = api.defaults(api.model, api.settings, dec17Cal, cfg.directions);
  const start = {shoulder_pan:2148,shoulder_lift:839,elbow_flex:2984,wrist_flex:2875,wrist_roll:1060,gripper:1434};
  const plan = await api.build(config, start, goal, reg, api.geo);
  assert.equal(plan.outcome, "checked", plan.reason);
  assert.equal(plan.full_envelope_certified, true);
  assert.equal(plan.steps[0].joint, "gripper");
  const replay = await api.validate(config, start, goal, reg, api.geo, plan);
  assert.equal(replay.valid, true, replay.reason);
});

test("adversarial completeness edge cases preserve ordinary-first routes", async () => {
  const reg = registration();
  const goalLiftRad = angles(goal, reg).shoulder_lift;
  const e2075 = {...goal, elbow_flex: 2075};
  const e2075Rad = angles(e2075, reg).elbow_flex;
  const sUpRad = angles({...e2075, shoulder_lift: 2075}, reg).shoulder_lift;

  // 1. coreAtGoal detour trap
  const wrapCoreAtGoal = {
    ...api.geo,
    pose: (a, r) => {
      const p = api.geo.pose(a, r);
      const boost = Math.abs(a.shoulder_lift - goalLiftRad) * 0.05;
      return {...p, per_link: {...p.per_link,
        gripper_link: {...p.per_link.gripper_link, nominal_minimum_m: p.per_link.gripper_link.nominal_minimum_m + boost},
        moving_jaw_so101_v1_link: {...p.per_link.moving_jaw_so101_v1_link, nominal_minimum_m: p.per_link.moving_jaw_so101_v1_link.nominal_minimum_m + boost}}};
    },
    sweep: (a, j, end, r, env) => {
      const s = api.geo.sweep(a, j, end, r, env);
      if (j === "gripper" && Math.abs(a.shoulder_lift - goalLiftRad) < 1e-6) {
        return {...s, valid: false, minimum_m: 0.008, closest_link: "moving_jaw_so101_v1_link",
          reasons: ["below 10 mm ordinary clearance"],
          per_link: {...s.per_link, moving_jaw_so101_v1_link: {...s.per_link.moving_jaw_so101_v1_link, minimum_m: 0.008}}};
      }
      return s;
    }
  };
  const startA = {...goal, gripper: 2010};
  const planA = await api.build(cfg, startA, goal, reg, wrapCoreAtGoal);
  assert.equal(planA.outcome, "checked", planA.reason);
  assert.ok(planA.steps.every(s => s.kind === "ordinary"));
  assert.ok(planA.steps.some(s => s.joint === "shoulder_lift" && s.raw_target !== 2047));
  assert.equal((await api.validate(cfg, startA, goal, reg, wrapCoreAtGoal, planA)).valid, true);

  // 2. B <-> A 2-cycle deferral where gripper only succeeds at A (elbow=2019)
  const radE2019 = angles({...goal, elbow_flex: 2019}, reg).elbow_flex;
  const wrapCycle = {
    ...api.geo,
    pose: (a, r) => {
      const p = api.geo.pose(a, r);
      const bump = Math.abs(a.elbow_flex - radE2019) < 0.01 ? -0.005 : 0;
      return {...p, per_link: {...p.per_link,
        gripper_link: {...p.per_link.gripper_link, nominal_minimum_m: p.per_link.gripper_link.nominal_minimum_m + bump},
        moving_jaw_so101_v1_link: {...p.per_link.moving_jaw_so101_v1_link, nominal_minimum_m: p.per_link.moving_jaw_so101_v1_link.nominal_minimum_m + bump}}};
    },
    sweep: (a, j, end, r, env) => {
      const s = api.geo.sweep(a, j, end, r, env);
      if (j === "gripper" && Math.abs(a.elbow_flex - radE2019) >= 0.01) {
        return {...s, valid: false, minimum_m: 0.008, closest_link: "moving_jaw_so101_v1_link",
          reasons: ["below 10 mm ordinary clearance"],
          per_link: {...s.per_link, moving_jaw_so101_v1_link: {...s.per_link.moving_jaw_so101_v1_link, minimum_m: 0.008}}};
      }
      return s;
    }
  };
  const startB = {...e2075, gripper: 2010};
  const planB = await api.build(cfg, startB, goal, reg, wrapCycle);
  assert.equal(planB.outcome, "checked", planB.reason);
  assert.ok(planB.steps.every(s => s.kind === "ordinary"));
  assert.equal((await api.validate(cfg, startB, goal, reg, wrapCycle, planB)).valid, true);

  // 3. Detour flip by gripper lowering current.pose
  const gGoalRad = angles(goal, reg).gripper;
  const wrapGripFlip = {
    ...api.geo,
    pose: (a, r) => {
      const p = api.geo.pose(a, r);
      if (Math.abs(a.elbow_flex - e2075Rad) >= 0.01) return p;
      const lifted = Math.abs(a.shoulder_lift - sUpRad) < 0.01;
      const gMoved = Math.abs(a.gripper - gGoalRad) < 0.01;
      const gClear = lifted ? 0.019 : 0.020;
      const jClear = gMoved ? (lifted ? 0.017 : 0.015) : 0.025;
      return {...p, per_link: {...p.per_link,
        gripper_link: {...p.per_link.gripper_link, nominal_minimum_m: gClear},
        moving_jaw_so101_v1_link: {...p.per_link.moving_jaw_so101_v1_link, nominal_minimum_m: jClear}}};
    },
    sweep: (a, j, end, r, env) => {
      const s = api.geo.sweep(a, j, end, r, env);
      const atStartE = Math.abs(a.elbow_flex - e2075Rad) < 0.01;
      const lifted = Math.abs(a.shoulder_lift - sUpRad) < 0.01;
      if (atStartE && !lifted && (j === "elbow_flex" || (j === "shoulder_lift" && end < a.shoulder_lift))) {
        return {...s, valid: false, minimum_m: 0.005, closest_link: "gripper_link",
          reasons: ["below 10 mm ordinary clearance"],
          per_link: {...s.per_link, gripper_link: {...s.per_link.gripper_link, minimum_m: 0.005}}};
      }
      return s;
    }
  };
  const startC1 = {...e2075, gripper: 2010};
  const planC1 = await api.build(cfg, startC1, goal, reg, wrapGripFlip);
  assert.equal(planC1.outcome, "checked", planC1.reason);
  assert.ok(planC1.steps.every(s => s.kind === "ordinary"));
  assert.equal((await api.validate(cfg, startC1, goal, reg, wrapGripFlip, planC1)).valid, true);

  // 4. Detour flip by shoulder_pan with cap < gap < 2 * cap
  const panGoalRad = angles(goal, reg).shoulder_pan;
  const wrapPanFlip = {
    ...api.geo,
    pose: (a, r) => {
      const p = api.geo.pose(a, r);
      if (Math.abs(a.elbow_flex - e2075Rad) >= 0.01) return p;
      const lifted = Math.abs(a.shoulder_lift - sUpRad) < 0.01;
      const panMoved = Math.abs(a.shoulder_pan - panGoalRad) < 0.01;
      const clr = panMoved ? (lifted ? 0.020002 : 0.020001) : (lifted ? 0.020000 : 0.020003);
      return {...p, per_link: {...p.per_link,
        gripper_link: {...p.per_link.gripper_link, nominal_minimum_m: clr},
        moving_jaw_so101_v1_link: {...p.per_link.moving_jaw_so101_v1_link, nominal_minimum_m: clr + 0.010}}};
    },
    sweep: (a, j, end, r, env) => {
      const s = api.geo.sweep(a, j, end, r, env);
      const atStartE = Math.abs(a.elbow_flex - e2075Rad) < 0.01;
      const lifted = Math.abs(a.shoulder_lift - sUpRad) < 0.01;
      if (atStartE && !lifted && (j === "elbow_flex" || (j === "shoulder_lift" && end < a.shoulder_lift))) {
        return {...s, valid: false, minimum_m: 0.005, closest_link: "gripper_link",
          reasons: ["below 10 mm ordinary clearance"],
          per_link: {...s.per_link, gripper_link: {...s.per_link.gripper_link, minimum_m: 0.005}}};
      }
      return s;
    }
  };
  const startC2 = {...e2075, shoulder_pan: 2019};
  const planC2 = await api.build(cfg, startC2, goal, reg, wrapPanFlip);
  assert.equal(planC2.outcome, "checked", planC2.reason);
  assert.ok(planC2.steps.every(s => s.kind === "ordinary"));
  assert.equal((await api.validate(cfg, startC2, goal, reg, wrapPanFlip, planC2)).valid, true);

  // 5. lift_away landing directly on goal still finishes with ordinary detour + return
  const start5 = {...goal, elbow_flex: 2052};
  const start5Rad = angles(start5, reg).elbow_flex;
  const goalElbowRad = angles(goal, reg).elbow_flex;
  const wrapLiftGoal = {
    ...api.geo,
    pose: (a, r) => {
      const p = api.geo.pose(a, r);
      if (Math.abs(a.elbow_flex - start5Rad) < 1e-6) {
        return {...p, valid: false, minimum_m: 0.005, nominal_minimum_m: 0.005, reasons: ["below 10 mm ordinary clearance"],
          per_link: {...p.per_link, gripper_link: {...p.per_link.gripper_link, minimum_m: 0.005, nominal_minimum_m: 0.005}}};
      }
      const boost = Math.abs(a.shoulder_lift - goalLiftRad) * 0.05;
      return {...p, per_link: {...p.per_link,
        gripper_link: {...p.per_link.gripper_link, nominal_minimum_m: p.per_link.gripper_link.nominal_minimum_m + boost},
        moving_jaw_so101_v1_link: {...p.per_link.moving_jaw_so101_v1_link, nominal_minimum_m: p.per_link.moving_jaw_so101_v1_link.nominal_minimum_m + boost}}};
    },
    recoverySweep: (a, j, end, r, env) => {
      const s = api.geo.recoverySweep(a, j, end, r, env);
      if (j === "elbow_flex" && Math.abs(a.elbow_flex - start5Rad) < 1e-6 && Math.abs(end - goalElbowRad) < 1e-6) {
        return {...s, valid: true, reasons: []};
      }
      return {...s, valid: false, reasons: ["blocked"]};
    }
  };
  const plan5 = await api.build(cfg, start5, goal, reg, wrapLiftGoal);
  assert.equal(plan5.outcome, "checked", plan5.reason);
  assert.equal(plan5.steps[0].kind, "lift_away");
  assert.equal(plan5.steps[0].raw_target, 2047);
  assert.equal(plan5.steps.at(-1).kind, "ordinary");
  assert.ok(plan5.steps.length >= 3);
  assert.equal((await api.validate(cfg, start5, goal, reg, wrapLiftGoal, plan5)).valid, true);
});

test("jointEffects rejects forged, mixed, mutable, accessor, and malformed wrappers while undefined degrades safely", async () => {
  const reg = registration();
  const start = {...goal, shoulder_pan: 1947};
  const validPlan = await api.build(cfg, start, goal, reg, api.geo);
  assert.equal(validPlan.outcome, "checked", validPlan.reason);

  // Replacing jointEffects across yield fails with /changed/i
  const yieldWrap = {...api.geo};
  let swapped = false;
  const yieldChecked = await api.validate(cfg, start, goal, reg, yieldWrap, validPlan, {
    yield_every: 1,
    yield_control() { if (!swapped) { yieldWrap.jointEffects = undefined; swapped = true; } }
  });
  assert.equal(yieldChecked.valid, false);
  assert.match(yieldChecked.reason, /changed/i);

  // Forged jointEffects on registered geometry, pass-through sweep/fingerprint, and mixed instances
  const forged = Object.freeze(Object.fromEntries(joints.map(j => [
    j, Object.freeze({descendants: Object.freeze([]), maxZDeltaByLink: Object.freeze({}), nearZInvariant: true})
  ])));
  const geo2 = api.createGeometry(api.model, api.settings);
  for (const badGeo of [
    {...api.geo, jointEffects: forged},
    {...api.geo, sweep: (...a) => api.geo.sweep(...a), fingerprint: () => api.geo.fingerprint(), jointEffects: forged},
    {...api.geo, fingerprint: geo2.fingerprint},
  ]) {
    const built = await api.build(cfg, goal, goal, reg, badGeo);
    assert.equal(built.outcome, "no_checked_route");
    assert.match(built.reason, /forged|mismatched/i);
    const validated = await api.validate(cfg, start, goal, reg, badGeo, validPlan);
    assert.equal(validated.valid, false);
    assert.match(validated.reason, /forged|mismatched/i);
  }

  // Unfrozen, null-corrupted, getter-based, empty-accessor, duplicate-descendant, extra non-enumerable keys
  const baseCustom = {
    rawPose: (...a) => api.geo.rawPose(...a),
    pose: (...a) => api.geo.pose(...a),
    sweep: (...a) => api.geo.sweep(...a),
    recoverySweep: (...a) => api.geo.recoverySweep(...a),
    fingerprint: async () => "custom-fp",
  };
  let flip = false;
  const getterEntry = Object.freeze({
    get nearZInvariant() { return (flip = !flip); },
    descendants: Object.freeze([]),
    maxZDeltaByLink: Object.freeze({})
  });
  const emptyAccessorMap = {};
  Object.defineProperty(emptyAccessorMap, "moving_jaw_so101_v1_link", {get: undefined, set: undefined, configurable: false});
  Object.freeze(emptyAccessorMap);
  const nonEnumMap = Object.defineProperty({moving_jaw_so101_v1_link: Infinity}, "extra", {value: 1, enumerable: false});
  Object.freeze(nonEnumMap);
  const badCustomEffects = [
    structuredClone(api.geo.jointEffects),
    Object.freeze(JSON.parse(JSON.stringify(api.geo.jointEffects))),
    Object.freeze(Object.fromEntries(joints.map(j => [j, getterEntry]))),
    Object.freeze(Object.fromEntries(joints.map(j => [j, j === "gripper"
      ? Object.freeze({descendants: Object.freeze(["moving_jaw_so101_v1_link"]), maxZDeltaByLink: emptyAccessorMap, nearZInvariant: false})
      : api.geo.jointEffects[j]]))),
    Object.freeze(Object.fromEntries(joints.map(j => [j, j === "gripper"
      ? Object.freeze({descendants: Object.freeze(["moving_jaw_so101_v1_link", "moving_jaw_so101_v1_link"]),
          maxZDeltaByLink: Object.freeze({moving_jaw_so101_v1_link: Infinity}), nearZInvariant: false})
      : api.geo.jointEffects[j]]))),
    Object.freeze(Object.fromEntries(joints.map(j => [j, j === "gripper"
      ? Object.freeze({descendants: Object.freeze(["moving_jaw_so101_v1_link"]), maxZDeltaByLink: nonEnumMap, nearZInvariant: false})
      : api.geo.jointEffects[j]]))),
  ];
  for (const jointEffects of badCustomEffects) {
    const built = await api.build(cfg, goal, goal, reg, {...baseCustom, jointEffects});
    assert.equal(built.outcome, "no_checked_route");
    assert.match(built.reason, /invalid|mutable/i);
  }

  // jointEffects: undefined degrades safely to unpruned Tier 3 search
  const noEffects = {...api.geo, jointEffects: undefined};
  const planNoEffects = await api.build(cfg, start, goal, reg, noEffects);
  assert.equal(planNoEffects.outcome, "checked", planNoEffects.reason);
  assert.equal((await api.validate(cfg, start, goal, reg, noEffects, planNoEffects)).valid, true);
});
