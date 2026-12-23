const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const joints=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
const ctx=vm.createContext({SERIAL_JOINTS:joints,SERVO_ID:Object.fromEntries(joints.map((j,i)=>[j,i+1])),TICK_DEGREES:360/4095,SO101_ROUTE_SETTINGS:{home:{}},setTimeout,Date,performance});
const kernel=require("./bench-usb-harness.cjs").pure;
Object.assign(ctx,kernel);
const model={registration:kernel.defaultBenchRegistration(kernel.SO101_MODEL,kernel.SO101_ROUTE_SETTINGS),
 geometry:kernel.createBenchGeometry(kernel.SO101_MODEL,kernel.SO101_ROUTE_SETTINGS)};
async function prepare(c,raw){
 const p=await ctx.buildOpenPosePlan(c,raw,model,{yield_control:async()=>{}});
 if(p.outcome==="checked"){
   const v=await kernel.validateBenchPlan(c,p.start_raw,p.targets_raw,model.registration,model.geometry,p,{yield_control:async()=>{}});
   assert.equal(v.valid,true,v.reason);p.validated=v.validated_plan;
 }
 return p;
}
for(const file of ['arm-config.js','midpoint-reference.js','open-pose.js'])vm.runInContext(fs.readFileSync(__dirname+'/../'+file,'utf8'),ctx);
function config(){return {schema_version:1,robot_model:'so101_follower',calibration:Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:100,range_max:4000}])),directions:Object.fromEntries(joints.map(j=>[j,1])),motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}]))};}
function hardware(c=config()){
 const writes=[],raw=Object.fromEntries(joints.map(j=>[j,2100])),rest=Object.fromEntries(joints.map(j=>[j,2000]));
 const arm={current:{...raw},rest,stopped:false,calibration:c.calibration,directions:c.directions,scale:j=>j==='gripper'?100/(c.calibration[j].range_max-c.calibration[j].range_min):360/4095,validatePositions(p){for(const j of joints){if(!Number.isInteger(p[j])||p[j]<c.calibration[j].range_min||p[j]>c.calibration[j].range_max)throw Error('out of range');}},snapshot(){return {pose:{...this.current}};},bus:{async positions(){return {...arm.current};}},async moveTogether(targets,expected,criteria){writes.push({targets:{...targets},expected:{...expected},criteria:JSON.parse(JSON.stringify(criteria))});Object.assign(this.current,targets);return [{no_write:false,command_start_raw:{...expected}}];}};
 arm.bench={
   startFeedbackWindow(){return {};},
   readSample(p,window){
     arm.validatePositions(p);
     const sampledAt=arm.clock();
     if(window)window.observed_through=sampledAt;
     return {read_at:sampledAt,sampled_at:Object.fromEntries(joints.map(j=>[j,sampledAt]))};
   },
   checkPose(){}
 };
 arm.clock=()=>performance.now();
 arm.recordMotionFailure=(error,targets)=>{arm.motionFailure={reason:error.message,targets_raw:targets};};
 return {arm,writes,rest};
}
test('open plan moves one joint at a time to captured midpoint with bounded steps and intermediate references',async()=>{
 const c=config(),h=hardware(c),plan=await prepare(c,h.arm.current);let expected={...h.arm.current};
 assert.ok(plan.steps.length>6);assert.ok(plan.steps.length<=2048);
 for(const step of plan.steps){assert.deepEqual(JSON.parse(JSON.stringify(step.expected_raw)),expected);assert.ok(Math.abs(step.raw_target-expected[step.joint])*h.arm.scale(step.joint)<=3);assert.ok(step.raw_target>=100&&step.raw_target<=4000);expected[step.joint]=step.raw_target;}
 assert.ok(joints.every(j=>expected[j]===2047));assert.deepEqual(h.arm.rest,h.rest);assert.equal(h.writes.length,0);
});
test('open plan refuses unverified directions, missing/outside current values and unavailable reference',async()=>{
 for(const change of [c=>delete c.directions,c=>c.calibration.elbow_flex.range_min=2100]){const c=config();change(c);await assert.rejects(prepare(c,Object.fromEntries(joints.map(j=>[j,2200]))));}
 const c=config();await assert.rejects(prepare(c,{elbow_flex:2100}));assert.equal((await prepare(c,Object.fromEntries(joints.map(j=>[j,99])))).outcome,"no_checked_route");
});
test('open runner checks actual feedback, never changes saved rest, and verifies final midpoint and motion accuracy',async()=>{
 const c=config(),h=hardware(c),saved=JSON.stringify(h.arm.rest),plan=await prepare(c,h.arm.current),warnings=[];
 const sameRun=(a,b)=>Boolean(a&&b&&a.kind==='ordinary'&&b.kind==='ordinary'&&a.joint===b.joint&&Math.sign(a.raw_target-a.expected_raw[a.joint])!==0&&Math.sign(a.raw_target-a.expected_raw[a.joint])===Math.sign(b.raw_target-b.expected_raw[b.joint]));
 const expectedRuns=plan.steps.filter((s,i)=>!sameRun(plan.steps[i-1],s)).length;
 let clock=0;h.arm.clock=()=>clock;const report=await ctx.runOpenPosePlan({arm:h.arm,configuration:c,plan,validated:plan.validated,now:()=>clock,monotonic:h.arm.clock,delay:async ms=>{clock+=ms;},onWarning:s=>warnings.push(s)});assert.ok(clock>=expectedRuns*1000+500);
 assert.equal(report.outcome,'completed');assert.equal(report.comparison.matched,true);assert.equal(h.writes.length,plan.steps.length);assert.equal(warnings.length,expectedRuns);assert.equal(JSON.stringify(h.arm.rest),saved);
 for(let i=0;i<h.writes.length;i++){
  const hasNext=sameRun(plan.steps[i],plan.steps[i+1]);
  assert.deepEqual(h.writes[i].criteria.stationary_raw,JSON.parse(JSON.stringify(plan.steps[i].expected_raw)));
  assert.equal(h.writes[i].criteria.tolerance,.5);
  assert.equal(h.writes[i].criteria.hold_ms,hasNext?0:500);
  assert.equal(Boolean(h.writes[i].criteria.continuous),hasNext);
 }
});
test('Stop during warning and fresh prewrite read sends no target and records stopped actual pose',async()=>{
 for(const stopAt of ['warning','read']){
 const c=config(),h=hardware(c),plan=await prepare(c,h.arm.current);let stopped=false,reads=0;
 const positions=h.arm.bus.positions;h.arm.bus.positions=async()=>{const p=await positions();if(stopAt==='read'&&++reads===2)stopped=true;return p;};
 const report=await ctx.runOpenPosePlan({arm:h.arm,configuration:c,plan,validated:plan.validated,stopped:()=>stopped,delay:async()=>{},onWarning:()=>{if(stopAt==='warning')stopped=true;}});
 assert.equal(report.outcome,'stopped');assert.equal(h.writes.length,0);
 }
});
test('tracking failure or inactive drift stops before the next step',async()=>{
 for(const mode of ['failure','drift']){const c=config(),h=hardware(c),plan=await prepare(c,h.arm.current);const move=h.arm.moveTogether;
 h.arm.moveTogether=async function(t,e,k){const result=await move.call(this,t,e,k);if(mode==='failure')throw Error('target failed');this.current.shoulder_pan+=20;return result;};
 const report=await ctx.runOpenPosePlan({arm:h.arm,configuration:c,plan,validated:plan.validated,delay:async()=>{}});assert.equal(report.outcome,'failed');assert.equal(h.writes.length,1);}
});
test('already aligned motors stay at their starting encoders, including a rotation more than .5 degrees from midpoint',async()=>{
 const c=config(),h=hardware(c);h.arm.current.wrist_roll=2040;const plan=await prepare(c,h.arm.current);
 assert.equal(plan.commanded_joints.includes('wrist_roll'),false);assert.equal(plan.targets_raw.wrist_roll,2040);assert.equal(plan.reference_raw.wrist_roll,2047);assert.ok(plan.steps.every(step=>step.joint!=='wrist_roll'));
 const aligned=Object.fromEntries(joints.map(j=>[j,2040]));assert.equal((await prepare(c,aligned)).steps.length,0);
});
test('an initially aligned inactive joint leaving its band blocks all unreviewed movement',async()=>{
 const c=config(),h=hardware(c);h.arm.current.wrist_roll=2040;const plan=await prepare(c,h.arm.current);
 h.arm.current.wrist_roll=2027;
 const report=await ctx.runOpenPosePlan({arm:h.arm,configuration:c,plan,validated:plan.validated,delay:async()=>{}});
 assert.equal(report.outcome,'failed');assert.equal(h.writes.length,0);assert.match(report.error,/initially aligned/);
});
test('final all-joint alignment must remain valid for 500ms and aborts if an inactive motor leaves its band',async()=>{
 const c=config(),h=hardware(c);h.arm.current.wrist_roll=2028;const plan=await prepare(c,h.arm.current);let clock=0,finished=false;h.arm.clock=()=>clock;
 const report=await ctx.runOpenPosePlan({arm:h.arm,configuration:c,plan,validated:plan.validated,now:()=>clock,monotonic:h.arm.clock,onProgress:(_step,n)=>{finished=n===plan.total_count;},delay:async ms=>{clock+=ms;if(finished&&ms===100)h.arm.current.wrist_roll=2027;}});
 assert.equal(report.outcome,'failed');assert.match(report.error,/initially aligned/);assert.equal(h.writes.length,plan.steps.length);
});
test('a failed first controller attempt is recorded without claiming a packet was accepted or counting it as unrun',async()=>{
 const c=config(),h=hardware(c),plan=await prepare(c,h.arm.current);
 h.arm.moveTogether=async()=>{h.arm.stopped=true;throw Error('target not following');};
 const report=await ctx.runOpenPosePlan({arm:h.arm,configuration:c,plan,validated:plan.validated,delay:async()=>{}});
 assert.equal(report.outcome,'failed');assert.equal(report.steps.length,1);assert.equal(report.steps[0].outcome,'failed');assert.match(report.steps[0].error,/not following/);assert.ok(report.steps[0].snapshot);assert.equal(report.unrun_count,plan.total_count-1);assert.equal(h.writes.length,0);
});

test('blank profile signs use standard +1 without claiming physical verification or mutating the profile',()=>{
 const profile=Object.fromEntries(joints.map(j=>[j,''])),directions=Object.fromEntries(joints.map(j=>[j,1])),before=JSON.stringify(profile);
 assert.doesNotThrow(()=>ctx.validateOpenPoseDirections(profile,directions));assert.equal(JSON.stringify(profile),before);
 for(const value of ['invalid','0','-2']){assert.throws(()=>ctx.validateOpenPoseDirections({...profile,elbow_flex:value},directions));}
 assert.throws(()=>ctx.validateOpenPoseDirections({...profile,elbow_flex:'-1'},directions));
 assert.throws(()=>ctx.validateOpenPoseDirections(profile,{...directions,elbow_flex:0}));
 assert.doesNotThrow(()=>ctx.validateOpenPoseDirections({...profile,elbow_flex:'-1'},{...directions,elbow_flex:-1}));
});
