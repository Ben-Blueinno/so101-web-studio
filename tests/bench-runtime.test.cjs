const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const fixture = require("./fixtures/bench-contact-arm-a.json");
const joints = Object.keys(fixture.calibration);
const home = Object.fromEntries(joints.map(j => [j,2047]));

function setup(start, options = {}) {
  let now = 0, torque = 0;
  const advance = ms => { now += ms; };
  const writes = [], goals = {...start}, registers = structuredClone(fixture.motors);
  const bus = {feedback:{}, async calibration(){return structuredClone(fixture.calibration);},
    async positions(){
      const pose = {...goals};
      options.sample?.(pose, writes, now, advance);
      for (const j of joints) this.feedback[j] = {sampled_at:now, position_raw:pose[j], status:0,
        drive_pct:10,current_mA:120,voltage:7.4,temperature:32};
      options.feedback?.(this.feedback, writes);
      return pose;
    }, async read(id, reg){
      options.read?.(reg, writes);
      const j = joints[id-1], m = registers[j];
      if (reg === 21) return [m.p,m.d,m.i];
      if (reg === 55) return [1];
      if (reg === 40) return [torque];
      const n = reg === 42 ? goals[j] : reg === 16 ? m.power_on_cap : m.active_cap;
      return [n & 255, n >> 8];
    }, async write(reg,values){
      writes.push({reg,values:{...values}});
      if(reg===42) Object.assign(goals,values);
      if(reg===40) torque=Object.values(values)[0];
      options.write?.(reg,values,registers,now);
    },async close(){}};
  const ctx = vm.createContext({atob,TextEncoder,crypto,structuredClone,performance:{now:()=>now},Date:{now:()=>now},
    setTimeout:(cb,ms)=>{advance(options.delay?.(ms, writes) ?? ms);cb();},localStorage:{getItem:()=>null,setItem(){}},
    navigator:{serial:{requestPort:async()=>({getInfo:()=>({usbVendorId:1}),connected:true})}},bus});
  require("./bench-usb-harness.cjs").loadBench(ctx);
  vm.runInContext(fs.readFileSync(path.join(__dirname,"..","so101-viewer.js"),"utf8"),ctx);
  for (const file of [
    "pages-serial","arm-config","arm-verification","midpoint-reference","open-pose","pages-arm"]) {
    const filename=path.join(__dirname,"..",file+".js");
    if(fs.existsSync(filename)) vm.runInContext(fs.readFileSync(filename,"utf8"),ctx);
  }
  vm.runInContext("ServoSerial.open=async()=>bus; this.api=hostedArm",ctx);
  const request=(action,data={})=>ctx.api.request(action,{label:"A",...data});
  const connect=()=>ctx.api.connectUSB("A","single");
  const run=async p=>{
    const token=p.token??p.review_token;
    await request("open-pose-previewed",{token});
    return request("open-pose-run",{token,confirmed:true,model_match_confirmed:true,profile_fingerprint:p.profile_fingerprint});
  };
  return {request,connect,run,ctx,goals,writes,bus,registers};
}

for (const [name,start] of Object.entries(fixture.poses)) test("recorded fake USB "+name+" completes only the checked route",async()=>{
  const f=setup(start);await f.connect();
  const p=await f.request("open-pose-prepare");
  assert.equal(p.plan.outcome,"checked");
  assert.equal(p.requires_model_match,true);
  assert.equal(p.plan.contract,"nominal_supervised_then_full_envelope");
  assert.equal(f.writes.length,0);
  const checked=structuredClone(p.plan.steps);
  p.plan.steps[0].raw_target=0;
  const r=await f.run(p);
  assert.equal(r.report.outcome,"completed",r.report.error);
  assert.equal(r.report.steps.length,checked.length);
  assert.ok(r.report.comparison.matched);
  assert.equal(r.bench.model_match,"confirmed");
  assert.deepEqual(f.writes.filter(x=>x.reg===42).slice(1).map(x=>x.values),checked.map(s=>({[s.joint]:s.raw_target})));
  for(const [i,s] of checked.entries()){
    assert.equal(r.report.steps[i].snapshot.motion_goals[s.joint].readback_raw,s.raw_target);
    assert.equal(r.report.steps[i].measured_raw[s.joint],s.raw_target);
  }
});
test("unknown registration and changed settings refuse the reviewed run before writes",async()=>{
  const f=setup({...home,elbow_flex:2100});await f.connect();
  const p=await f.request("open-pose-prepare");await f.request("open-pose-previewed",{token:p.token});
  await assert.rejects(f.request("open-pose-run",{token:p.token,confirmed:true,profile_fingerprint:p.profile_fingerprint}),/match/i);
  assert.equal(f.writes.length,0);
  const q=await f.request("open-pose-prepare");f.registers.elbow_flex.p++;
  await assert.rejects(f.run(q),/changed/i);assert.equal(f.writes.length,0);
});
test("read-only aligned match expires on reconnect",async()=>{
  const f=setup(home);await f.connect();const p=await f.request("open-pose-prepare");
  assert.equal(p.already_reached,true);assert.ok(p.review_token);await f.run(p);assert.equal(f.writes.length,0);
  assert.equal((await f.request("open-pose-status")).bench.model_match,"confirmed");
  await f.request("disconnect");await f.connect();
  assert.equal((await f.request("open-pose-status")).bench.model_match,"unverified");
});
for (const failure of ["no progress","stale","worsening"]) test("stops supervised startup on "+failure,async()=>{
  const start=fixture.poses.reported_bench_contact;
  const moved=writes=>writes.some(w=>w.reg===42&&Object.keys(w.values).length===1);
  const f=setup(start,{sample(p,w){if(moved(w)&&failure!=="stale")p.elbow_flex=start.elbow_flex+(failure==="worsening"?40:0);},
    feedback(v,w){if(moved(w)&&failure==="stale")v.elbow_flex.sampled_at-=1000;}});
  await f.connect();const p=await f.request("open-pose-prepare");const r=await f.run(p);
  assert.equal(r.report.outcome,"failed");
  assert.match(r.report.error,/progress|stale|worsen|contact/i);
  assert.equal(f.writes.filter(w=>w.reg===42&&Object.keys(w.values).length===1).length,2);
});
test("deep start gives a diagnostic preview and no runnable token",async()=>{
  const f=setup({...fixture.poses.reported_bench_contact,elbow_flex:2600});await f.connect();
  const p=await f.request("open-pose-prepare");assert.equal(p.plan.outcome,"no_checked_route");assert.equal(p.token,null);
  assert.ok(p.model_poses[0]);assert.equal(f.writes.length,0);
});
test("unclamped measured jaw projection survives model or raw range faults",async()=>{
  const f=setup(home);await f.connect();f.goals.gripper=3100;
  const r=await f.request("telemetry");assert.ok(r.arm.model_pose.gripper>100);assert.ok(r.arm.range_fault);
  assert.equal(r.arm.bench.motion_valid,false);
});
test("range, rest and grouped Python previews reject unsafe motion without writes",async()=>{
  const a=setup(fixture.poses.reported_bench_contact);await a.connect();
  vm.runInContext('this.hostedPython={parse: async()=>({schema:V2,coordinates:"lerobot",steps:[{actions:[{joint:"wrist_flex",follower:"A",position_deg:0},{joint:"elbow_flex",follower:"A",position_deg:0}]}]})}',a.ctx);
  await assert.rejects(a.request("compile",{source:"recorded grouped route",mode:"single"}),/step 1.*bench|step 1.*tabletop/i);
  assert.equal(a.writes.length,0);
  const f=setup(home);await f.connect();await f.request("save-rest");
  Object.assign(f.goals,fixture.poses.reported_bench_contact);
  await assert.rejects(f.request("prepare-rest"),/ordinary|supervis/i);
  assert.equal(f.writes.length,0);
  const g=setup(home);await g.connect();await g.request("hold-pose",{confirmed:true});await g.request("save-rest");
  const initial=await g.request("verification-save",{name:"Fake arm"});
  const settings=initial.settings;settings.joints=["gripper"];settings.limits.gripper=[0,100];settings.step_size=5;
  await g.request("verification-save",{settings});
  const before=g.writes.length;
  await assert.rejects(g.request("verification-prepare"),/step.*bench|step.*jaw|step.*calibrat/i);
  assert.equal(g.writes.length,before);
});
test("proved grouped Python goals preserve native writes and asynchronous joint boxes",async()=>{
  const f=setup(home);await f.connect();await f.run(await f.request("open-pose-prepare"));
  vm.runInContext('this.hostedPython={parse:async()=>({schema:V2,coordinates:"lerobot",steps:[{actions:[{joint:"wrist_roll",follower:"A",position_deg:1},{joint:"gripper",follower:"A",position_pct:40}]}]})}',f.ctx);
  const p=await f.request("compile",{source:"example",mode:"single"});
  assert.equal(p.route.fixed_angles[0][1],40);
  assert.notEqual(p.route.steps[0].actions[1].position_pct,40);
  const token=await f.request("deploy",{preview_id:p.preview_id});
  const r=await f.request("move",{plan_id:token.plan_id,index:0});assert.equal(r.done,true);
  assert.deepEqual(f.writes.filter(w=>w.reg===42).at(-1).values,{wrist_roll:2059,gripper:2053});
});
test("the grouped verifier refuses exhausted box budget",()=>{
  const f=setup(home);
  assert.throws(()=>vm.runInContext('benchGroupBounds({scale:()=>1,calibration:'+JSON.stringify(fixture.calibration)+'},'+JSON.stringify(home)+',{wrist_roll:2050,elbow_flex:2060},{}, {}, raw=>raw,0)',f.ctx),/budget/i);
});
test("a failed recovery keeps the decisive sample before its measured abort hold",async()=>{
  const start=fixture.poses.reported_bench_contact;
  let first=true;
  const f=setup(start,{sample(p,w){
    if(first && w.some(x=>x.reg===42 && Object.keys(x.values).length===1)){first=false;p.elbow_flex+=45;}
  }});
  await f.connect();const r=await f.run(await f.request("open-pose-prepare"));
  assert.equal(r.report.outcome,"failed");
  const s=r.report.steps.at(-1).snapshot;
  assert.equal(s.motion_failure.actual_raw.elbow_flex,start.elbow_flex+40);
  assert.match(s.motion_failure.reason,/contact|worsen/i);
  assert.equal(s.motion_trace.at(-1).actual_raw.elbow_flex,start.elbow_flex+40);
});
test("confirmed ordinary initial hold accepts bounded two-tick jitter without repeated goal writes",async()=>{
  const f=setup(home,{sample(p,w){if(w.length===1){p.shoulder_lift+=2;p.wrist_roll-=1;}}});
  await f.connect();await f.run(await f.request("open-pose-prepare"));
  const r=await f.request("hold-pose",{confirmed:true});
  assert.equal(r.holding,true);assert.deepEqual(f.writes.map(w=>w.reg),[42,40]);
});
test("hardware calibration mismatch revokes active model match without changing calibration",async()=>{
  const f=setup(home);await f.connect();await f.run(await f.request("open-pose-prepare"));
  f.bus.calibration=async()=>{const c=structuredClone(fixture.calibration);c.wrist_flex.homing_offset++;return c;};
  await assert.rejects(f.request("open-pose-prepare"),/calibration changed/i);
  assert.equal((await f.request("open-pose-status")).bench.model_match,"unverified");
  assert.equal(f.writes.length,0);
});
test("an asynchronous corner blocks a group whose endpoints and diagonal samples clear the model",async()=>{
  const a={...home,shoulder_lift:1903,elbow_flex:2183,wrist_flex:2803},targets={elbow_flex:2767,wrist_flex:1315};
  const f=setup(a);await f.connect();
  const k=require("./bench-usb-harness.cjs").pure, g=k.createBenchGeometry(k.SO101_MODEL,k.SO101_ROUTE_SETTINGS);
  const reg=k.defaultBenchRegistration(k.SO101_MODEL,k.SO101_ROUTE_SETTINGS);
  const bound=raw=>g.pose(g.rawPose(raw,fixture.calibration,fixture.directions,reg).angles_rad,reg);
  for(let i=0;i<=20;i++){
    const p={...a};for(const j of Object.keys(targets))p[j]=Math.round(a[j]+(targets[j]-a[j])*i/20);
    assert.equal(bound(p).valid,true);
  }
  assert.ok(bound({...a,elbow_flex:targets.elbow_flex}).minimum_m < -.04);
  const actions=Object.entries(targets).map(([joint,raw])=>({joint,follower:"A",
    position_deg:(raw-(fixture.calibration[joint].range_min+fixture.calibration[joint].range_max)/2)*360/4095}));
  f.ctx.hostedPython={parse:async()=>({schema:"so101-tabletop-route-v2",coordinates:"lerobot",steps:[{actions}]})};
  await assert.rejects(f.request("compile",{source:"unchanged",mode:"single"}),/step 1 bench check: Unproved simultaneous/i);
  assert.equal(f.writes.length,0);
});
test("PID change during the holding warning prevents the next displacement",async()=>{
  const f=setup({...home,elbow_flex:2100},{write(reg,values,registers){if(reg===40)registers.elbow_flex.p++;}});
  await f.connect();const result=await f.run(await f.request("open-pose-prepare"));
  assert.equal(result.report.outcome,"failed");assert.match(result.report.error,/changed/);
  assert.deepEqual(f.writes.map(w=>w.reg),[42,40]);
});
test("a reached supervised waypoint settles on fresh samples without reversing the goal",async()=>{
  let start=fixture.poses.reported_bench_contact;
  const f=setup(start,{sample(p,w){
    if(w.some(x=>x.reg===40)&&!w.some(x=>x.reg===42&&Object.keys(x.values).length===1))p.elbow_flex=start.elbow_flex-5;
  }});
  await f.connect();const plan=await f.request("open-pose-prepare");const result=await f.run(plan);
  assert.equal(result.report.outcome,"completed",result.report.error);
  assert.equal(result.report.steps[0].no_write,true);
  assert.equal(result.report.steps[0].snapshot.motion_goals.elbow_flex,undefined);
  assert.equal(f.writes.filter(x=>x.reg===42 && Object.keys(x.values).length===1)[0].values.elbow_flex,start.elbow_flex-10);
});
test("feedback expiring during the final prewrite check prevents both goal and torque writes",async()=>{
  const f=setup(home);const cfg=structuredClone(fixture.calibration);
  Object.assign(f.ctx,{cfg,dirs:fixture.directions,raw:home});
  const arm=vm.runInContext("new BrowserFollower(bus,'A',cfg,dirs,raw)",f.ctx);
  const identity=arm.bench.configIdentity(fixture);
  await assert.rejects(arm.holdCurrentPose(identity,()=>{f.ctx.performance.now=()=>501;}),/stale/i);
  assert.equal(f.writes.length,0);
});
test("substituted geometric identity fails the physical match without writes",async()=>{
  const f=setup({...home,elbow_flex:2100});await f.connect();const p=await f.request("open-pose-prepare");
  await f.request("open-pose-previewed",{token:p.token});
  await assert.rejects(f.request("open-pose-run",{token:p.token,confirmed:true,model_match_confirmed:true,profile_fingerprint:p.profile_fingerprint+"x"}),/fingerprint/i);
  assert.equal(f.writes.length,0);
});
test("reported clearance distinguishes the nominal supervised prefix and measured command size",async()=>{
 const f=setup(fixture.poses.reported_bench_contact);await f.connect();const p=await f.request("open-pose-prepare");
 assert.ok(Number.isFinite(p.bench.bench_z_m));
 const {report}=await f.run(p);
 assert.equal(report.recovery_label,"Recovery under supervision");
 assert.equal(report.profile_fingerprint,p.profile_fingerprint);
 assert.equal(report.full_envelope_certified,false);
 assert.ok(report.nominal_initial_clearance_m>-.003 && report.nominal_initial_clearance_m<0);
 assert.ok(report.ordinary_minimum_m>=.010);
 assert.ok(report.steps.every(s=>s.actual_command_units<=s.max_fresh_units));
});
test("recovery stops when a separating encoder excursion reverses beyond its registered tracking uncertainty",async()=>{
  const start=fixture.poses.reported_bench_contact;
  let samples=0;
  const f=setup(start,{sample(p,w){
    if(w.some(x=>x.reg===42&&Object.keys(x.values).length===1) && ++samples===1)p.elbow_flex-=25;
  }});
  await f.connect();const r=await f.run(await f.request("open-pose-prepare"));
  assert.equal(r.report.outcome,"failed");assert.match(r.report.error,/worsen|reverse/i);
  assert.equal(r.report.steps.length,1);
  assert.equal(f.writes.filter(w=>w.reg===42 && Object.keys(w.values).length===1).length,2);
});

test("unverified manual Hold refuses a two-tick correction before torque-on", async () => {
  const f = setup(home, {sample(raw, writes) {
    if (writes.length === 1) { raw.shoulder_lift += 2; raw.wrist_roll--; }
  }});
  await f.connect();
  await assert.rejects(f.request("hold-pose", {confirmed:true}), /model match/i);
  assert.deepEqual(f.writes.map(w => w.reg), [42]);
});

const displacement = (reg, values) => reg === 42 && Object.keys(values).length === 1;
for (const phase of ["post-arrival", "warning", "prewrite", "inside no-write", "after no-write"]) {
  test("retains recovery reversal evidence at " + phase, async () => {
    let issuedAt, samples = 0, nextConfig = false, injected = false;
    const f = setup(fixture.poses.reported_bench_contact, {
      write(reg, values, _settings, now) { if (displacement(reg, values)) issuedAt ??= now; },
      read(reg) { if (samples >= 12 && reg === 21) nextConfig = true; },
      sample(raw, writes, now) {
        if (issuedAt === undefined || writes.filter(w => displacement(w.reg,w.values)).length !== 1) return;
        samples++;
        const elapsed = now - issuedAt;
        raw.elbow_flex = 2464;
        if (phase === "after no-write" && elapsed > 1500) raw.elbow_flex = 2459;
        if (phase === "inside no-write" && samples === 1) raw.elbow_flex = 2461;
        const reverse = phase === "post-arrival" ? samples === 12 :
          phase === "warning" ? elapsed > 500 && elapsed < 1000 :
          phase === "prewrite" ? nextConfig :
          phase === "inside no-write" ? elapsed > 1500 && elapsed < 2000 : elapsed > 2000 && elapsed < 2500;
        if (reverse && !injected) {
          injected = true;
          raw.elbow_flex = phase === "after no-write" ? 2465 : phase === "inside no-write" ? 2467 : 2473;
        }
      },
    });
    await f.connect();
    const {report} = await f.run(await f.request("open-pose-prepare"));
    assert.equal(report.outcome, "failed", "movement advanced past the unobserved reversal");
    assert.ok(injected, "the guarded phase was observed");
    assert.match(report.error, /revers/i);
    const failure = report.final_snapshot.motion_failure;
    assert.equal(failure.actual_raw.elbow_flex, phase === "after no-write" ? 2465 : phase === "inside no-write" ? 2467 : 2473);
    const goals = f.writes.filter(w => displacement(w.reg,w.values));
    assert.equal(goals.length, 2, "one displacement followed by one measured abort Hold");
    assert.equal(goals[0].values.elbow_flex, 2469);
    if (phase === "after no-write") assert.equal(report.steps[1].no_write, true);
  });
}

for (const phase of ["first recovery sample", "recovery settling", "final hold"]) {
  test("a feedback blackout during " + phase + " cannot verify arrival", async () => {
    let issued = false, delayed = false, goalCount = 0, planned;
    const f = setup(phase === "final hold" ? {...home, elbow_flex:2100} : fixture.poses.reported_bench_contact, {
      write(reg, values) { if (displacement(reg,values)) { issued = true; goalCount++; } },
      sample(_raw, _writes, _now, advance) {
        if (issued && !delayed && phase === "first recovery sample") { advance(1750); delayed = true; }
      },
      delay(ms) {
        if (issued && !delayed && ((phase === "recovery settling" && ms === 50) ||
            (phase === "final hold" && goalCount === planned && ms === 100))) {
          delayed = true;
          return 1750;
        }
        return ms;
      },
    });
    await f.connect();
    const preview = await f.request("open-pose-prepare");
    planned = preview.plan.total_count;
    const {report} = await f.run(preview);
    assert.ok(delayed);
    assert.equal(report.outcome, "failed");
    assert.match(report.error, /feedback.*gap|gap.*feedback/i);
    assert.match(report.final_snapshot.motion_failure.reason, /feedback.*gap|gap.*feedback/i);
    if (phase !== "final hold") assert.equal(report.steps.length, 1);
  });
}

test("explicit stationary Hold works on an unverified arm without correction", async () => {
  const f = setup(home);
  await f.connect();
  const result = await f.request("hold-pose", {confirmed:true});
  assert.equal(result.holding, true);
  assert.equal(result.bench.model_match, "unverified");
  assert.deepEqual(f.writes.map(w => w.reg), [42,40]);
  assert.deepEqual(f.writes[0].values, home);
});

test("packet skew and a wall-clock jump preserve a full final holding interval", async () => {
  let goals = 0, planned, finalDelays = 0, wallOffset = 0;
  const f = setup(fixture.poses.reported_bench_contact, {
    write(reg, values) { if (displacement(reg,values)) goals++; },
    sample(_raw, _writes, _now, advance) { advance(18); },
    feedback(packets) { joints.forEach((j,i) => { packets[j].sampled_at -= (5-i)*3; }); },
    delay(ms) {
      if (goals === planned && ms === 100) { finalDelays++; wallOffset += 3600000; }
      return ms;
    },
  });
  f.ctx.Date.now = () => f.ctx.performance.now() + wallOffset;
  await f.connect();
  const preview = await f.request("open-pose-prepare");
  planned = preview.plan.total_count;
  const {report} = await f.run(preview);
  assert.equal(report.outcome, "completed", report.error);
  assert.ok(finalDelays >= 5, "each poll and skewed serial scan accounts for only 118 monotonic ms");
});

test("a single encoder feedback gap stops recovery even with timely complete scans", async () => {
  let issued = false, scans = 0;
  const f = setup(fixture.poses.reported_bench_contact, {
    write(reg, values) { if (displacement(reg,values)) issued = true; },
    sample(_raw, _writes, _now, advance) {
      if (issued && ++scans <= 2) advance(scans === 1 ? 215 : 290);
    },
    feedback(packets) {
      if (scans === 1) packets.shoulder_pan.sampled_at -= 215;
    },
  });
  await f.connect();
  const {report} = await f.run(await f.request("open-pose-prepare"));
  assert.equal(report.outcome, "failed");
  assert.match(report.error, /shoulder_pan.*feedback gap/i);
  assert.deepEqual(Array.from(report.steps[0].snapshot.motion_trace, s => s.elapsed_ms), [215,555]);
});

for (const handoff of ["recovery goal", "ordinary goal", "final verification"]) {
  test("a single encoder gap at the handoff to " + handoff + " stops open pose", async () => {
    let goal = 0, handoffGoal, planned, afterGoal = 0, prewrite = false;
    let previousReceipt, nextReceipt, completedRead, issuedAt;
    const final = handoff === "final verification";
    const f = setup(final ? {...home, elbow_flex:2100} : fixture.poses.reported_bench_contact, {
      write(reg, values, _settings, now) {
        if (!displacement(reg, values)) return;
        goal++;
        afterGoal = 0;
        if (goal === handoffGoal) issuedAt = now;
      },
      read(reg) { if (!final && goal === handoffGoal - 1 && reg === 40) prewrite = true; },
      sample(_raw, _writes, now, advance) {
        afterGoal++;
        if (prewrite || (final && goal === planned && afterGoal === 12)) {
          previousReceipt = now;
          advance(300);
          completedRead = now + 300;
          prewrite = false;
        } else if ((final ? goal === planned && afterGoal === 13 : goal === handoffGoal && afterGoal === 1) &&
            previousReceipt !== undefined) {
          advance(310);
          nextReceipt = now + 310;
        }
      },
      feedback(packets) {
        if (packets.shoulder_pan.sampled_at === completedRead) packets.shoulder_pan.sampled_at = previousReceipt;
      },
    });
    await f.connect();
    const preview = await f.request("open-pose-prepare");
    planned = preview.plan.total_count;
    if (!final) {
      const index = handoff === "recovery goal" ? 1 : preview.plan.steps.findIndex(s => s.kind !== "lift_away");
      assert.equal(preview.plan.steps[index - 1].kind, "lift_away");
      assert.equal(preview.plan.steps[index].kind === "lift_away", handoff === "recovery goal");
      handoffGoal = index + 1;
    }
    const {report} = await f.run(preview);
    assert.equal(nextReceipt - previousReceipt, 610);
    assert.equal(nextReceipt - completedRead, 310);
    assert.equal(report.outcome, "failed", "the run advanced across the encoder observation gap");
    assert.match(report.error, /shoulder_pan.*feedback gap/i);
    const failure = report.final_snapshot.motion_failure;
    assert.equal(failure.feedback.shoulder_pan.sampled_at, nextReceipt);
    assert.equal(report.steps.length, final ? planned : handoffGoal);
    if (!final) {
      assert.equal(nextReceipt - issuedAt, 310);
      assert.equal(report.steps.at(-1).outcome, "failed");
      assert.deepEqual(Array.from(report.steps.at(-1).snapshot.motion_trace, s => s.elapsed_ms), [310]);
      assert.equal(goal, handoffGoal + 1, "only the issued goals and one abort Hold were sent");
    }
  });
}

test("a skipped different axis keeps its own reversal guard while the issued goal stays active", async () => {
  const start = fixture.poses.reported_bench_contact;
  let skipped = false, samples = 0;
  const f = setup(start, {sample(p) {
    if (skipped) p.wrist_roll += [2,2,5,-2][samples++] ?? 2;
  }});
  Object.assign(f.ctx, {cfg:fixture.calibration, dirs:fixture.directions, raw:start});
  const arm = vm.runInContext("new BrowserFollower(bus,'A',cfg,dirs,raw)", f.ctx);
  arm.bench.confirmMatch();
  await arm.holdCurrentPose(arm.bench.configIdentity(fixture), raw => arm.bench.checkPose(raw, true));
  const state = {};
  const move = (joint, target, expected) => arm.moveTogether({[joint]:target}, expected, {
    bench_config:arm.bench.configIdentity(fixture), recovery_state:state, tolerance:.5, hold_ms:500,
    stationary_raw:expected, bench_step:Object.freeze({joint,raw_target:target,expected_raw:expected,kind:"lift_away",max_fresh_units:1}),
  });
  await move("elbow_flex", start.elbow_flex-5, start);
  skipped = true;
  await assert.rejects(move("wrist_roll",start.wrist_roll+1,{...start,elbow_flex:start.elbow_flex-5}), /wrist_roll.*revers/i);
  assert.equal(f.writes.filter(w => displacement(w.reg,w.values)).length, 2);
  assert.ok(f.writes.filter(w => displacement(w.reg,w.values)).every(w => Object.hasOwn(w.values,"elbow_flex")));
});
