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
  const bus = {feedback:{}, async calibration(checkpoint){
    if (options.rtt) for (const joint of joints) {
      advance(3 * options.rtt);
      if (checkpoint) await checkpoint();
    }
    return structuredClone(fixture.calibration);
  },
    async positions(){
      advance(6 * (options.rtt ?? 0));
      const pose = {...goals};
      options.sample?.(pose, writes, now, advance);
      for (const j of joints) this.feedback[j] = {sampled_at:now-(5-joints.indexOf(j))*(options.rtt ?? 0), position_raw:pose[j], status:0,
        drive_pct:10,current_mA:120,voltage:7.4,temperature:32};
      options.feedback?.(this.feedback, writes);
      return pose;
    }, async read(id, reg){
      advance(options.rtt ?? 0);
      options.read?.(reg, writes, advance);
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
    setTimeout:(cb,ms)=>{advance(options.delay?.(ms, writes) ?? ms);cb();},localStorage:options.storage ?? {getItem:()=>null,setItem(){}},
    navigator:{locks:{request:async(_key,commit)=>commit()},serial:{requestPort:async()=>({getInfo:()=>({usbVendorId:1}),connected:true})}},bus});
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

for (const blackout of [false, true]) test("11 ms recovery preflight " + (blackout ? "halts on a real blackout" : "keeps observing the held goal"), async () => {
  let injected = false;
  const f = setup(fixture.poses.reported_bench_contact, {rtt:11, read(reg,writes,advance) {
    if (blackout && !injected && reg === 21 && writes.some(w => displacement(w.reg,w.values))) {
      advance(510);
      injected = true;
    }
  }});
  await f.connect();
  const p = await f.request("open-pose-prepare");
  const {report} = await f.run(p);
  if (blackout) {
    assert.ok(injected);
    assert.equal(report.outcome, "failed");
    assert.match(report.error, /feedback gap/);
    assert.deepEqual(f.writes.filter(w => displacement(w.reg,w.values)).map(w=>w.values.elbow_flex), [2469,2469]);
  } else {
    assert.equal(report.outcome, "completed", report.error);
    assert.equal(report.steps.length, p.plan.total_count);
  }
});

test("faulting encoder packet and abort hold retain distinct measurements", async () => {
  const f = setup(fixture.poses.reported_bench_contact);
  await f.connect();
  const p = await f.request("open-pose-prepare");
  const read = f.bus.read.bind(f.bus);
  let injected = false;
  f.bus.read = async (id,reg,count) => {
    if (reg !== 56) return read(id,reg,count);
    const joint = joints[id-1], data = Array(15).fill(0);
    let raw = f.goals[joint];
    if (!injected && joint === "elbow_flex" && f.writes.some(w=>displacement(w.reg,w.values))) {
      injected = true;
      raw = 2467;
      data[9] = 32;
    }
    data[0]=raw&255; data[1]=raw>>8; data[6]=74; data[7]=32;
    return data;
  };
  f.bus.positions = vm.runInContext("ServoSerial.prototype.positions", f.ctx);
  const {report} = await f.run(p);
  assert.equal(report.outcome, "failed");
  const failure = report.final_snapshot.motion_failure;
  assert.equal(failure.actual_raw.elbow_flex,2467);
  assert.deepEqual(Object.keys(failure.actual_raw),joints.slice(0,3));
  assert.deepEqual(Object.keys(failure.feedback),joints.slice(0,3));
  assert.equal(failure.feedback.elbow_flex.status,32);
  assert.equal(failure.bench,undefined);
  assert.equal(failure.last_complete_scan.actual_raw.elbow_flex,2474);
  assert.ok(Number.isFinite(failure.last_complete_scan.read_at));
  assert.equal(report.steps[0].measured_raw.elbow_flex,2467);
  assert.equal(failure.abort_hold_raw.elbow_flex,2469);
  assert.equal(report.final_pose.elbow_flex,2469);
});

async function prepareElbowRange(f) {
  await f.connect();
  await f.run(await f.request("open-pose-prepare"));
  await f.request("hold-pose",{confirmed:true});
  await f.request("save-rest");
  const {settings} = await f.request("verification-save",{name:"Arm A"});
  settings.joints = ["elbow_flex"];
  await f.request("verification-save",{settings});
  const p = await f.request("verification-prepare");
  await f.request("verification-previewed",{token:p.token});
  return {settings, count:p.plan.total_count, run:()=>f.request("verification-run",{token:p.token,confirmed:true})};
}

test("last independent rest check invalidates current range verification and exports the drift",async()=>{
  const f=setup(home);
  const range=await prepareElbowRange(f);
  const positions=f.bus.positions.bind(f.bus);
  let lastReads=0;
  f.bus.positions=async(...args)=>{
    const raw=await positions(...args);
    if(f.writes.filter(w=>displacement(w.reg,w.values)).length===range.count && ++lastReads===13) {
      raw.shoulder_pan+=15;
      f.bus.feedback.shoulder_pan.position_raw=raw.shoulder_pan;
    }
    return raw;
  };
  const result=await range.run();
  assert.equal(result.report.final_pose.shoulder_pan,2062);
  assert.equal(result.report.outcome,"failed");
  assert.equal(result.current,false);
  assert.equal(result.report.at_rest,false);
  assert.equal(result.report.steps.filter(s=>s.outcome==="completed").length,range.count);
  const saved=await f.request("export-configurations");
  assert.equal(saved.configurations.A.verification.report.error,result.report.error);
});

test("stale tab editing preferences retains the newer durable range report", async () => {
  const entries=new Map();
  const storage={getItem:k=>entries.get(k),setItem:(k,v)=>entries.set(k,v)};
  const seed=setup(home,{storage});
  await seed.connect(); await seed.request("save-rest"); await seed.request("disconnect");
  const author=setup(home,{storage}), stale=setup(home,{storage});
  const range=await prepareElbowRange(author);
  const {report}=await range.run();
  assert.equal(report.outcome,"completed");
  const modified=structuredClone(report);
  modified.physically_verified_limits_raw.elbow_flex[0]++;
  author.ctx.modified=modified;
  assert.throws(()=>vm.runInContext("validateVerificationReport(modified)", author.ctx), /evidence/);
  const python=require("node:child_process").spawnSync("python3",["-c",
    "import json, sys; from lerobot_export import validate_verification_report; validate_verification_report(json.load(sys.stdin))"],
    {cwd:path.join(__dirname,".."),input:JSON.stringify(modified),encoding:"utf8"});
  assert.equal(python.status,1);
  assert.match(python.stderr,/Invalid verification report evidence/);
  await author.request("disconnect");
  await stale.connect();
  const updated=await stale.request("verification-save",{name:"Lab arm",settings:range.settings});
  assert.equal(updated.report?.ended_at,report.ended_at);
  const durable=JSON.parse([...entries.values()][0]).verifications.A;
  assert.deepEqual(durable.report,structuredClone(report));
  assert.equal(durable.name,"Lab arm");
});

test("a competing durable report survives a stale run commit, with the new result available for export", async()=>{
  const entries=new Map();
  const storage={getItem:k=>entries.get(k),setItem:(k,v)=>entries.set(k,v)};
  const f=setup(home,{storage});
  const range=await prepareElbowRange(f);
  const key="so101-web-studio:usb-setup:v1";
  const durable=JSON.parse(storage.getItem(key));
  const other=require("./fixtures/verification-report.json");
  Object.assign(durable.verifications.A,{report:other,name:"Other tab"});
  storage.setItem(key,JSON.stringify(durable));
  const result=await range.run();
  assert.equal(JSON.parse(storage.getItem(key)).verifications.A.report.started_at,other.started_at);
  assert.match(result.persistence_error,/another tab/i);
  assert.equal(result.current,false);
  assert.equal((await f.request("export-configurations")).configurations.A.verification.report.outcome,"completed");
});

test("range fault preserves the incomplete scan across JS and Python historical export", async()=>{
  const f=setup(home);
  const range=await prepareElbowRange(f);
  let injected=false;
  const read=f.bus.read.bind(f.bus);
  f.bus.read=async(id,reg,count)=>{
    if(reg!==56) return read(id,reg,count);
    const joint=joints[id-1], bytes=Array(15).fill(0);
    let raw=f.goals[joint];
    if(!injected && joint==="elbow_flex" && f.writes.some(w=>displacement(w.reg,w.values))){
      injected=true; raw+=2; bytes[9]=32;
    }
    bytes[0]=raw&255; bytes[1]=raw>>8; bytes[6]=74; bytes[7]=32;
    return bytes;
  };
  f.bus.positions=vm.runInContext("ServoSerial.prototype.positions",f.ctx);
  const {report}=await range.run();
  const step=report.steps[0];
  assert.equal(report.outcome,"failed");
  assert.deepEqual(Object.keys(step.measured_raw),joints.slice(0,3));
  assert.equal(step.measured_raw.elbow_flex,step.raw_target+2);
  assert.equal(step.snapshot.motion_failure.abort_hold_raw.elbow_flex,step.raw_target);
  assert.equal(step.measurement_source,"incomplete_scan");
  const bundle=await f.request("export-configurations");
  const python=require("node:child_process").spawnSync("python3",["-c",
    "import json, sys; from lerobot_export import validate_configs; validate_configs(json.load(sys.stdin))"],
    {cwd:path.join(__dirname,".."),input:JSON.stringify(bundle.configurations),encoding:"utf8"});
  assert.equal(python.status,0,python.stderr);
});

test("a transient reversal inside a tuning batch aborts before further config reads or motion",async()=>{
  let tuning=false, injected=false, laterTuningReads=0;
  const f=setup(fixture.poses.reported_bench_contact,{rtt:11,
    read(reg,writes){
      if(reg===21 && writes.some(w=>displacement(w.reg,w.values))) {
        tuning=true;
        if(injected) laterTuningReads++;
      }
    },
    sample(raw,writes){
      if(!injected && writes.some(w=>displacement(w.reg,w.values))) raw.elbow_flex=2464;
      if(tuning && !injected){ raw.elbow_flex=2473; injected=true; }
    }
  });
  await f.connect();
  const {report}=await f.run(await f.request("open-pose-prepare"));
  assert.equal(report.outcome,"failed");
  assert.match(report.error,/reversed/);
  assert.equal(report.final_snapshot.motion_failure.actual_raw.elbow_flex,2473);
  assert.equal(laterTuningReads,0);
  assert.deepEqual(f.writes.filter(w=>displacement(w.reg,w.values)).map(w=>w.values.elbow_flex),[2469,2469]);
});

test("range report persistence recovers after quota failure when durable evidence is unchanged",async()=>{
  const entries=new Map();
  let quota=false;
  const storage={getItem:k=>entries.get(k),setItem:(k,v)=>{
    if(quota) throw new Error("quota exceeded");
    entries.set(k,v);
  }};
  const f=setup(home,{storage});
  const range=await prepareElbowRange(f);
  quota=true;
  const first=await range.run();
  assert.equal(first.report.outcome,"completed");
  assert.match(first.persistence_error,/storage/);
  quota=false;
  const p=await f.request("verification-prepare");
  await f.request("verification-previewed",{token:p.token});
  const second=await f.request("verification-run",{token:p.token,confirmed:true});
  assert.equal(second.report.outcome,"completed");
  assert.equal(second.persistence_error,undefined);
  assert.equal(JSON.parse([...entries.values()][0]).verifications.A.report.ended_at,second.report.ended_at);
});

for (const retainedHold of [true,false]) test("consecutive reaches isolate countdown fault evidence with " +
    (retainedHold ? "existing holding torque" : "a new stationary preload"), async()=>{
  const start={...home,elbow_flex:2075};
  let attempt=1, faulted=false, countdown=false;
  const f=setup(start,{delay(ms){
    if(attempt===2 && ms===500) countdown=true;
    return ms;
  }});
  await f.connect();
  const read=f.bus.read.bind(f.bus);
  f.bus.read=async(id,reg,count)=>{
    if(reg!==56) return read(id,reg,count);
    const joint=joints[id-1], bytes=Array(15).fill(0);
    let raw=f.goals[joint];
    if(!faulted && attempt===1 && joint==="elbow_flex" && f.writes.some(w=>displacement(w.reg,w.values))){
      bytes[9]=32; raw-=2; faulted=true;
    }
    if(!faulted && attempt===2 && countdown && joint==="wrist_flex"){
      bytes[9]=16; raw=2051; faulted=true;
    }
    bytes[0]=raw&255; bytes[1]=raw>>8; bytes[6]=74; bytes[7]=32;
    return bytes;
  };
  f.bus.positions=vm.runInContext("ServoSerial.prototype.positions",f.ctx);
  const first=(await f.run(await f.request("open-pose-prepare"))).report;
  assert.match(first.final_snapshot.motion_failure.reason,/elbow.*0x20/i);
  if(!retainedHold) await f.request("release-torque",{confirmed:true});
  Object.assign(f.goals,start);
  attempt=2; faulted=false;
  const before=f.writes.length;
  const second=(await f.run(await f.request("open-pose-prepare"))).report;
  const failure=second.final_snapshot.motion_failure;
  assert.equal(second.outcome,"failed");
  assert.match(second.error,/wrist.*0x10/i);
  assert.match(failure.reason,/wrist.*0x10/i);
  assert.equal(failure.phase,"holding_countdown");
  assert.equal(failure.measurement_source,"incomplete_scan");
  assert.deepEqual(Object.keys(failure.actual_raw),joints.slice(0,4));
  assert.deepEqual(Object.keys(failure.feedback),joints.slice(0,4));
  assert.equal(failure.actual_raw.wrist_flex,2051);
  assert.equal(failure.feedback.wrist_flex.status,16);
  assert.ok(failure.last_complete_scan.read_at < failure.feedback.wrist_flex.sampled_at);
  assert.equal(failure.last_complete_scan.actual_raw.wrist_flex,2047);
  assert.equal(failure.abort_hold_raw,undefined);
  assert.equal(second.final_pose.wrist_flex,2047);
  assert.ok(second.final_read_at>=failure.read_at);
  assert.equal(second.steps.length,0);
  assert.deepEqual(Object.keys(failure.targets_raw),[]);
  assert.deepEqual(Object.keys(second.final_snapshot.motion_goals),[]);
  assert.deepEqual(Array.from(second.final_snapshot.motion_trace),[]);
  assert.deepEqual(Object.keys(second.final_snapshot.motion_summary),[]);
  const writes=f.writes.slice(before);
  assert.equal(writes.filter(w=>displacement(w.reg,w.values)).length,0);
  if(retainedHold) {
    assert.equal(failure.stationary_preload,null);
    assert.equal(writes.length,0);
  } else {
    assert.deepEqual(writes.map(w=>w.reg),[42,40]);
    assert.deepEqual(structuredClone(failure.stationary_preload),{status:"sent",targets_raw:start});
  }
});

test("benchGroupBounds permits inward grouped moves from closed jaw and zero roll while rejecting outward stops", async () => {
  const start = {...home, wrist_roll: 0, gripper: fixture.calibration.gripper.range_min};
  const f = setup(start);
  await f.connect();
  Object.assign(f.ctx, {start, targets: {wrist_roll: 20, gripper: start.gripper + 22}});
  const ok = vm.runInContext(`(() => {
    const k = createBenchRuntime(new BrowserFollower(bus, 'A', ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, start));
    const scale = j => j === 'gripper' ? 100 / (${fixture.calibration.gripper.range_max} - ${fixture.calibration.gripper.range_min}) : 360 / 4095;
    return k.checkEdge(start, targets);
  })()`, f.ctx);
  assert.equal(ok.valid, true);
  assert.ok(ok.minimum_m >= .010);
  const outwardStart = {...home, wrist_roll: 10, gripper: fixture.calibration.gripper.range_min + 12};
  Object.assign(f.ctx, {outwardStart, outwardTargets: {wrist_roll: 0, gripper: fixture.calibration.gripper.range_min + 5}});
  assert.throws(() => vm.runInContext(`(() => {
    const k = createBenchRuntime(new BrowserFollower(bus, 'A', ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, outwardStart));
    k.checkEdge(outwardStart, outwardTargets);
  })()`, f.ctx), /corridor outside raw calibration/i);
});

test("checkEdge returns no_write on settled lift_away readback near a calibrated stop before corridor rejection", () => {
  const start = {...fixture.poses.reported_bench_contact};
  const f = setup(start);
  const cal = structuredClone(fixture.calibration);
  cal.elbow_flex.range_max = start.elbow_flex + 2;
  const expected = {...start, elbow_flex: start.elbow_flex + 1};
  const fresh = {...start, elbow_flex: start.elbow_flex - 4};
  const step = Object.freeze({joint: "elbow_flex", raw_target: start.elbow_flex - 3, expected_raw: expected, kind: "lift_away", max_fresh_units: 1});
  Object.assign(f.ctx, {cal, dirs: fixture.directions, expected, fresh, step});
  const result = vm.runInContext(`(() => {
    const b = createBenchRuntime(new BrowserFollower(bus, 'A', cal, dirs, expected));
    return b.checkEdge(fresh, {elbow_flex: step.raw_target}, step);
  })()`, f.ctx);
  assert.deepEqual(structuredClone(result), {no_write: true});
});

for (const persistent of [false, true]) {
  test("holdCurrentPose " + (persistent ? "never latches tuningUnsafe on repeated pre-torque stop jitter" : "re-preloads once after 1-tick inward jitter near a stop"), async () => {
    const start = {...home, shoulder_lift: fixture.calibration.shoulder_lift.range_min};
    let goalWrites = 0, prewriteReads = 0;
    const f = setup(start, {
      write(reg, values) {
        if (reg === 42 && Object.keys(values).length === 6) goalWrites++;
      },
      sample(pose) {
        if (!goalWrites) return;
        prewriteReads++;
        if (goalWrites === 1 && prewriteReads === 1) pose.shoulder_lift = start.shoulder_lift + 1;
        if (persistent && goalWrites === 2) pose.shoulder_lift = start.shoulder_lift + 2;
      },
    });
    await f.connect();
    const p = await f.request("open-pose-prepare");
    assert.equal(p.plan.outcome, "checked", p.plan.reason);
    const result = await f.run(p);
    assert.equal(goalWrites, 2, "only one retry re-preload should happen");
    if (persistent) {
      assert.equal(result.report.outcome, "failed");
      assert.match(result.report.error, /corridor outside raw calibration/i);
      assert.equal(f.writes.some(w => w.reg === 40), false, "torque must never be enabled after failed prewrite");
      assert.equal(result.arm.hold_unverified, false);
      assert.equal(result.arm.torque_state, "off");
      assert.equal(result.arm.torque_released, true);
      const next = await f.request("open-pose-prepare");
      assert.equal(next.plan.outcome, "checked");
    } else {
      assert.equal(result.report.outcome, "completed", result.report.error);
      assert.equal(result.arm.holding, true);
      assert.equal(result.arm.hold_unverified, false);
      const again = await f.request("hold-pose", {confirmed: true});
      assert.equal(again.holding, true);
    }
  });
}

test("recovery deadband hold completes when prior issued step overshot past next expected_raw, and still catches subsequent stalls", async () => {
  const start = {...fixture.poses.reported_bench_contact};
  // Scenario 1: Step 1 overshoots 3 ticks past 2469 to 2466; Step 2 (2469 -> 2464) stays in 2-tick deadband at 2466; Step 3 (2464 -> 2459) advances.
  const fOk = setup(start, {
    sample(pose, writes) {
      const disp = writes.filter(w => displacement(w.reg, w.values));
      if (disp.length === 1) pose.elbow_flex = start.elbow_flex - 8; // 2466 (3 ticks past 2469)
      if (disp.length === 2) pose.elbow_flex = start.elbow_flex - 8; // held in 2-tick deadband at 2466
    },
  });
  await fOk.connect();
  const planOk = await fOk.request("open-pose-prepare");
  const runOk = await fOk.run(planOk);
  assert.equal(runOk.report.outcome, "completed", runOk.report.error);
  assert.equal(runOk.report.steps[1].measured_raw.elbow_flex, start.elbow_flex - 8);
  assert.equal(runOk.report.steps[2].measured_raw.elbow_flex, start.elbow_flex - 15);

  // Scenario 2: Same deadband hold on Step 2, then stalled at 2466 during Step 3 -> MUST fail on Step 3.
  const fStallNext = setup(start, {
    sample(pose, writes) {
      const disp = writes.filter(w => displacement(w.reg, w.values));
      if (disp.length >= 1) pose.elbow_flex = start.elbow_flex - 8;
    },
  });
  await fStallNext.connect();
  const runStall = await fStallNext.run(await fStallNext.request("open-pose-prepare"));
  assert.equal(runStall.report.outcome, "failed");
  assert.equal(runStall.report.steps.length, 3);
  assert.match(runStall.report.error, /progress|did not reach/i);
});

test("unissued no_write Step 1 cannot grant deadband credit to a stalled Step 2", async () => {
  const start = {...fixture.poses.reported_bench_contact};
  let seen50 = false;
  const f = setup(start, {
    delay(ms) { if (ms === 50) seen50 = true; return ms; },
    sample(pose, writes) {
      // Once holding torque enables (reg 40), drift 5 ticks (0.44 deg <= 0.5 deg) to trigger no_write on Step 1;
      // inside Step 1's settling loop (50 ms delays), drift 1 more tick to 2468 (past Step 2 expected_raw 2469),
      // then hold dead at 2468 during Step 2 (2469 -> 2464).
      if (writes.some(w => w.reg === 40)) {
        pose.elbow_flex = seen50 ? start.elbow_flex - 6 : start.elbow_flex - 5;
      }
    },
  });
  await f.connect();
  const result = await f.run(await f.request("open-pose-prepare"));
  assert.equal(result.report.outcome, "failed");
  assert.equal(result.report.steps.length, 2);
  assert.equal(result.report.steps[0].no_write, true);
  assert.match(result.report.error, /progress|did not reach/i);
});

test("startRecoveryWatch and observeRecovery enforce baseline, cross-axis, direction, sag, and cumulative reversal invariants", () => {
  const start = {...fixture.poses.reported_bench_contact};
  const f = setup(start);
  Object.assign(f.ctx, {start});
  const step1 = Object.freeze({joint: "elbow_flex", expected_raw: start, raw_target: start.elbow_flex - 5, kind: "lift_away", max_fresh_units: 1});
  const s2Exp = {...start, elbow_flex: start.elbow_flex - 5};
  const step2 = Object.freeze({joint: "elbow_flex", expected_raw: s2Exp, raw_target: start.elbow_flex - 10, kind: "lift_away", max_fresh_units: 1});
  const s3Exp = {...start, elbow_flex: start.elbow_flex - 10};
  const step3 = Object.freeze({joint: "elbow_flex", expected_raw: s3Exp, raw_target: start.elbow_flex - 15, kind: "lift_away", max_fresh_units: 1});
  const wristNoWriteStep = Object.freeze({joint: "wrist_flex", expected_raw: s2Exp, raw_target: start.wrist_flex + 5, kind: "lift_away", max_fresh_units: 1});
  const wristNextStep = Object.freeze({joint: "wrist_flex", expected_raw: {...s2Exp, wrist_flex: start.wrist_flex + 5}, raw_target: start.wrist_flex + 10, kind: "lift_away", max_fresh_units: 1});
  const oppDirNoWriteStep = Object.freeze({joint: "elbow_flex", expected_raw: s2Exp, raw_target: start.elbow_flex - 4, kind: "lift_away", max_fresh_units: 1});
  const oppDirNextStep = Object.freeze({joint: "elbow_flex", expected_raw: {...s2Exp, elbow_flex: start.elbow_flex - 4}, raw_target: start.elbow_flex + 1, kind: "lift_away", max_fresh_units: 1});
  Object.assign(f.ctx, {s2Exp, step1, step2, step3, wristNoWriteStep, wristNextStep, oppDirNoWriteStep, oppDirNextStep});

  const out = vm.runInContext(`(() => {
    const b = createBenchRuntime(new BrowserFollower(bus, 'A', ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, start));
    b.confirmMatch();
    const feed = pose => {
      for (const j of SERIAL_JOINTS) bus.feedback[j] = {sampled_at: 0, position_raw: pose[j], status: 0, drive_pct: 10, current_mA: 120, voltage: 7.4, temperature: 32};
    };
    const res = {};

    // 1. Cross-axis no_write cannot grant credit to wrist_flex
    let p = {...start};
    feed(p);
    const wCross = b.startRecoveryWatch(p, step1, true);
    p = {...start, elbow_flex: start.elbow_flex - 8};
    feed(p);
    res.crossAxisInit = wCross.observe(p);
    wCross.settled = true;
    p = {...s2Exp, wrist_flex: start.wrist_flex + 6};
    feed(p);
    wCross.includeWaypoint(p, wristNoWriteStep);
    wCross.settled = true;
    const wCrossNext = b.startRecoveryWatch(p, wristNextStep, true, undefined, wCross);
    res.crossAxisHold = wCrossNext.observe(p);

    // 2. Active-joint backward sag AND stationary-joint clearance sag are rejected even when base > 0
    const freshDead = {...start, elbow_flex: start.elbow_flex - 9}; // 4 ticks past 2469
    feed(freshDead);
    const wBase = b.startRecoveryWatch(start, step1, true);
    feed(freshDead);
    wBase.observe(freshDead);
    wBase.settled = true;
    const wDead = b.startRecoveryWatch(freshDead, step2, true, undefined, wBase);
    res.deadbandHold = wDead.observe(freshDead); // delta === 0 -> true
    const activeSag = {...freshDead, elbow_flex: start.elbow_flex - 6}; // backward 3 ticks -> delta < 0
    feed(activeSag);
    res.activeSagHold = wDead.observe(activeSag);
    const stationarySag = {...freshDead, shoulder_lift: start.shoulder_lift + 2}; // 0.18 deg stationary drop lowering gripper
    feed(stationarySag);
    res.stationarySagHold = wDead.observe(stationarySag);

    // 3. Cumulative reversal > 0.5 deg across consecutive written steps throws
    let peakMsg = "";
    try {
      feed(start);
      const wRev1 = b.startRecoveryWatch(start, step1, true);
      const peaked = {...start, elbow_flex: start.elbow_flex - 9}; // peak -9
      feed(peaked);
      wRev1.observe(peaked);
      const retreatedBeforeWrite = {...start, elbow_flex: start.elbow_flex - 6}; // retreated 3 ticks (<= 5.68)
      feed(retreatedBeforeWrite);
      wRev1.observe(retreatedBeforeWrite);
      wRev1.settled = true;
      const wRev2 = b.startRecoveryWatch(retreatedBeforeWrite, step2, true, undefined, wRev1);
      const retreatedMore = {...start, elbow_flex: start.elbow_flex - 3}; // retreated 6 ticks total (> 5.68)
      feed(retreatedMore);
      wRev2.observe(retreatedMore);
    } catch (e) { peakMsg = e.message; }
    res.cumulativeReversalMsg = peakMsg;

    // 4. Same-axis no_write requires last_waypoint_settled before crediting subsequent written step
    feed(start);
    const wSame1 = b.startRecoveryWatch(start, step1, true);
    const pPast2 = {...start, elbow_flex: start.elbow_flex - 11}; // past step2 (2464) by 1 tick
    feed(pPast2);
    wSame1.observe(pPast2);
    wSame1.settled = true;
    wSame1.includeWaypoint(pPast2, step2);
    const wUnsettledSame = b.startRecoveryWatch(pPast2, step3, true, undefined, wSame1);
    res.sameAxisUnsettled = wUnsettledSame.observe(pPast2);
    wSame1.settled = true;
    const wSettledSame = b.startRecoveryWatch(pPast2, step3, true, undefined, wSame1);
    res.sameAxisSettled = wSettledSame.observe(pPast2);

    // 5. Opposite-direction no_write does NOT grant credit (prev.direction !== dir)
    feed(start);
    const wOpp = b.startRecoveryWatch(start, step1, true);
    feed({...start, elbow_flex: start.elbow_flex - 5});
    wOpp.observe({...start, elbow_flex: start.elbow_flex - 5});
    wOpp.settled = true;
    const pOppPast = {...start, elbow_flex: start.elbow_flex - 3};
    feed(pOppPast);
    wOpp.includeWaypoint(pOppPast, oppDirNoWriteStep);
    wOpp.settled = true;
    const wOppNext = b.startRecoveryWatch(pOppPast, oppDirNextStep, true, undefined, wOpp);
    res.oppositeDirNoWrite = wOppNext.observe(pOppPast);

    // 6. Direct observeRecovery validates baseline even when actual progressed from start
    let badBaseMsg = "";
    try {
      b.observeRecovery(freshDead, {...freshDead, elbow_flex: freshDead.elbow_flex - 1}, step2, {...s2Exp, shoulder_pan: s2Exp.shoulder_pan + 1});
    } catch (e) { badBaseMsg = e.message; }
    res.badBaselineMsg = badBaseMsg;

    return res;
  })()`, f.ctx);

  assert.equal(out.crossAxisInit, true);
  assert.equal(out.crossAxisHold, false);
  assert.equal(out.deadbandHold, true);
  assert.equal(out.activeSagHold, false);
  assert.equal(out.stationarySagHold, false);
  assert.match(out.cumulativeReversalMsg, /revers/i);
  assert.equal(out.sameAxisUnsettled, false);
  assert.equal(out.sameAxisSettled, true);
  assert.equal(out.oppositeDirNoWrite, false);
  assert.match(out.badBaselineMsg, /invalid recovery progress baseline/i);
});
