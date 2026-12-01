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
  const writes = [], goals = {...start}, registers = structuredClone(fixture.motors);
  const bus = {feedback:{}, async calibration(){return structuredClone(fixture.calibration);},
    async positions(){
      const pose = {...goals};
      options.sample?.(pose, writes);
      for (const j of joints) this.feedback[j] = {sampled_at:now, position_raw:pose[j], status:0,
        drive_pct:10,current_mA:120,voltage:7.4,temperature:32};
      options.feedback?.(this.feedback, writes);
      return pose;
    }, async read(id, reg){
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
      options.write?.(reg,values,registers);
    },async close(){}};
  const ctx = vm.createContext({atob,TextEncoder,crypto,structuredClone,performance:{now:()=>now},Date:{now:()=>now},
    setTimeout:(cb,ms)=>{now+=ms;cb();},localStorage:{getItem:()=>null,setItem(){}},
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
test("ordinary initial hold accepts bounded two-tick jitter without repeated goal writes",async()=>{
  const f=setup(home,{sample(p,w){if(w.length===1){p.shoulder_lift+=2;p.wrist_roll-=1;}}});
  await f.connect();const r=await f.request("hold-pose",{confirmed:true});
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
