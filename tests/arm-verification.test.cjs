const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const joints = ['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
const ctx = vm.createContext({SERIAL_JOINTS:joints,SERVO_ID:Object.fromEntries(joints.map((j,i)=>[j,i+1])),TICK_DEGREES:360/4095,Date,setTimeout});
vm.runInContext(fs.readFileSync(__dirname+'/../arm-config.js','utf8'),ctx);
const file = __dirname+'/../arm-verification.js';
if (fs.existsSync(file)) vm.runInContext(fs.readFileSync(file,'utf8'),ctx);
const clean = value => JSON.parse(JSON.stringify(value));
function config() { return {schema_version:1,robot_model:'so101_follower',calibration:Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:100,range_max:4000}])),motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:250,active_cap:250}])),rest_raw:Object.fromEntries(joints.map(j=>[j,2050]))}; }
function settings(c=config()) { const s=ctx.defaultVerificationSettings(c);s.joints=['elbow_flex'];s.limits={elbow_flex:[-12,12]};return s; }
function hardware(c=config()) { const calls=[];const arm={rest:{...c.rest_raw},current:{...c.rest_raw},calibration:c.calibration,directions:Object.fromEntries(joints.map(j=>[j,1])),scale:j=>j==='gripper'?100/3900:360/4095,units(j,r){return (r-(j==='gripper'?100:2050))*this.scale(j);},validatePositions(p){for(const j of joints)if(!Number.isInteger(p[j])||p[j]<100||p[j]>4000)throw Error('invalid pose');},atRest(p=this.current){return joints.every(j=>Math.abs(p[j]-this.rest[j])*this.scale(j)<=0.5);},snapshot(){return {label:'A',feedback:this.bus.feedback,motion_summary:this.motionSummary};},bus:{feedback:{},async positions(){return {...arm.current};}},async moveTogether(t,e,k){calls.push({targets:{...t},expected:{...e},criteria:k});arm.current={...arm.current,...t};return [];}};return {arm,calls}; }
const run = (h,c,s,extra={}) => ctx.runVerificationPlan({arm:h.arm,configuration:c,settings:s,plan:ctx.buildVerificationPlan(c,s),delay:async()=>{},...extra});
test('first-use defaults stay near saved rest and require complete configuration',()=>{const c=config(),s=ctx.defaultVerificationSettings(c);assert.equal(s.amplitude,3);assert.equal(s.hold_ms,500);assert.equal(s.tolerance,0.5);for(const j of joints){const rest=j==='gripper'?50:0;assert.ok(Math.abs(s.limits[j][0]-rest)<=3.001);assert.ok(Math.abs(s.limits[j][1]-rest)<=3.001);}delete c.rest_raw;assert.throws(()=>ctx.defaultVerificationSettings(c));});
test('settings reject malformed criteria, selections and limits',()=>{for(const change of [s=>s.tolerance=NaN,s=>s.amplitude=11,s=>s.hold_ms=500.5,s=>s.step_size=0,s=>s.endpoint_inset=-1,s=>s.joints=[],s=>s.joints=['elbow_flex','elbow_flex'],s=>s.limits.elbow_flex=[1,2],s=>s.limits.elbow_flex=[12,-12],s=>s.limits.elbow_flex=[-999,999]]){const s=settings();change(s);assert.throws(()=>ctx.validateVerificationSettings(s,config()));}});
test('fingerprint canonical ordering includes profile calibration tuning and rest',()=>{const c=config(),other=Object.fromEntries(Object.entries(c).reverse());other.calibration=Object.fromEntries(Object.entries(c.calibration).reverse());assert.equal(ctx.verificationFingerprint(c,'A'),ctx.verificationFingerprint(other,'A'));assert.notEqual(ctx.verificationFingerprint(c,'A'),ctx.verificationFingerprint(c,'B'));other.rest_raw={...c.rest_raw,elbow_flex:2051};assert.notEqual(ctx.verificationFingerprint(c,'A'),ctx.verificationFingerprint(other,'A'));});
test('plan stages small then mid then inset endpoints with bounded increments and exact returns',()=>{const c=config(),s=settings(),p=ctx.buildVerificationPlan(c,s);assert.equal(p.total_count,p.steps.length);assert.ok(p.steps.length<=2048);let previous=c.rest_raw.elbow_flex;const peaks=[];for(const step of p.steps){assert.equal(step.joint,'elbow_flex');assert.ok(Math.abs(step.raw_target-previous)*360/4095<=s.step_size+1e-9);assert.ok(step.target>=-12&&step.target<=12);previous=step.raw_target;if(step.return_boundary){assert.equal(step.raw_target,2050);peaks.push(Math.max(...p.steps.filter(x=>x.excursion_id===step.excursion_id).map(x=>Math.abs(x.target))));}}assert.equal(peaks.length,6);assert.ok(peaks[0]<peaks[2]&&peaks[2]<peaks[4]);});
test('runner limits commands to selected arm and joint, preserves config and serializes evidence',async()=>{const c=config(),s=settings(),h=hardware(c),other=hardware(c),before=JSON.stringify(c);const r=await run(h,c,s);assert.equal(r.outcome,'completed');assert.equal(r.steps.length,r.plan.total_count);assert.equal(r.at_rest,true);assert.equal(other.calls.length,0);assert.ok(h.calls.every(x=>Object.keys(x.targets).join()==='elbow_flex'));assert.ok(h.calls.every(x=>x.criteria.tolerance===0.5&&x.criteria.hold_ms===500));assert.equal(JSON.stringify(c),before);assert.equal(clean(r).schema_version,1);c.rest_raw.elbow_flex=2051;assert.equal(r.configuration.rest_raw.elbow_flex,2050);});
test('failed full-arm rest blocks starting or next excursion',async()=>{for(const initial of [true,false]){const c=config(),s=settings(),h=hardware(c);if(initial)h.arm.current.wrist_roll+=20;else{const move=h.arm.moveTogether;h.arm.moveTogether=async function(t,e,k){await move.call(this,t,e,k);if(t.elbow_flex===2050)this.current.wrist_roll+=20;};}const r=await run(h,c,s);assert.equal(r.outcome,'failed');assert.equal(h.calls.length,initial?0:2);assert.ok(r.unrun_count>0);}});
test('Stop during warning sends no goal and captures fresh final pose',async()=>{const c=config(),s=settings(),h=hardware(c);let stopped=false,delays=[];const r=await run(h,c,s,{stopped:()=>stopped,onWarning:()=>{stopped=true;},delay:async ms=>delays.push(ms)});assert.equal(r.outcome,'stopped');assert.equal(h.calls.length,0);assert.equal(r.at_rest,true);});
test('failed target records failed step, measured error and unrun points without retry',async()=>{const c=config(),s=settings(),h=hardware(c);h.arm.moveTogether=async()=>{h.calls.push(1);h.arm.current.elbow_flex+=2;h.arm.motionSummary={elbow_flex:{faults:0,peak_drive_pct:25}};throw Error('target failed');};const r=await run(h,c,s);assert.equal(r.outcome,'failed');assert.equal(h.calls.length,1);assert.equal(r.failed_step,0);assert.equal(r.steps[0].outcome,'failed');assert.ok(Number.isFinite(r.steps[0].errors.elbow_flex));assert.equal(r.unrun_count,r.plan.total_count-1);assert.match(r.error,/target failed/);assert.ok(r.steps[0].snapshot.motion_summary);assert.doesNotThrow(()=>JSON.stringify(r));});
test('defaults clip at calibrated edges and fingerprint ignores verification metadata',()=>{const c=config();c.rest_raw.elbow_flex=100;const s=ctx.defaultVerificationSettings(c);assert.equal(s.limits.elbow_flex[0],(100-2050)*(360/4095));const p=ctx.buildVerificationPlan(c,s);assert.ok(p.steps.filter(x=>x.joint==='elbow_flex').every(x=>x.raw_target>=100));const before=ctx.verificationFingerprint(c,'A');c.verification={report:{configuration:c}};assert.equal(ctx.verificationFingerprint(c,'A'),before);});
test('plan rejects too many points and runner rejects an altered preview',async()=>{const c=config(),s=settings();s.limits.elbow_flex=[-170,170];s.step_size=0.1;assert.throws(()=>ctx.buildVerificationPlan(c,s),/2048/);const valid=settings(),p=ctx.buildVerificationPlan(c,valid),h=hardware(c);p.steps[0].raw_target++;await assert.rejects(ctx.runVerificationPlan({arm:h.arm,configuration:c,settings:valid,plan:p}),/Preview/);assert.equal(h.calls.length,0);});
test('backend failure latch remains a failed outcome and final disconnect is recorded',async()=>{const c=config(),s=settings(),h=hardware(c);h.arm.moveTogether=async()=>{h.arm.stopped=true;h.arm.bus.positions=async()=>{throw Error('disconnected');};throw Error('target failed');};const r=await run(h,c,s);assert.equal(r.outcome,'failed');assert.equal(r.at_rest,false);assert.equal(r.final_pose,null);assert.match(r.final_read_error,/disconnected/);});
test('stationary drift during a later warning blocks the next command',async()=>{const c=config(),s=settings(),h=hardware(c);const r=await run(h,c,s,{onWarning:(_step,index)=>{if(index===1)h.arm.current.wrist_roll+=20;}});assert.equal(r.outcome,'failed');assert.equal(h.calls.length,1);});

test('active-joint drift during a later warning cannot enlarge the reviewed step', async () => {
  const c = config(), s = settings(), h = hardware(c);
  const report = await run(h, c, s, {
    onWarning: (_step, index) => {
      if (index === 1) h.arm.current.elbow_flex += 200;
    },
  });
  assert.equal(report.outcome, 'failed');
  assert.equal(h.calls.length, 1);
  assert.match(report.error, /continuity|reviewed.*step/i);
});

test('active-joint drift in a fresh intermediate read blocks the next command', async () => {
  const c = config(), s = settings(), h = hardware(c);
  const positions = h.arm.bus.positions;
  let reads = 0;
  h.arm.bus.positions = async () => {
    if (++reads === 5) h.arm.current.elbow_flex += 200;
    return positions();
  };
  const report = await run(h, c, s);
  assert.equal(report.outcome, 'failed');
  assert.equal(h.calls.length, 1);
  assert.match(report.error, /continuity|reviewed.*step/i);
});

test('Stop during the final awaited pre-command read sends no goal', async () => {
  const c = config(), s = settings(), h = hardware(c);
  const positions = h.arm.bus.positions;
  let reads = 0, stopped = false;
  h.arm.bus.positions = async () => {
    const pose = await positions();
    if (++reads === 3) stopped = true;
    return pose;
  };
  const report = await run(h, c, s, {stopped: () => stopped});
  assert.equal(report.outcome, 'stopped');
  assert.equal(h.calls.length, 0);
  assert.equal(report.steps.length, 0);
});

test('available live calibration and direction mismatches block verification', async () => {
  for (const mismatch of ['calibration', 'directions']) {
    const c = config(), s = settings(), h = hardware(c);
    h.arm.calibration = clean(c.calibration);
    if (mismatch === 'calibration') h.arm.calibration.elbow_flex.homing_offset++;
    else h.arm.directions.elbow_flex = -1;
    const report = await run(h, c, s);
    assert.equal(report.outcome, 'failed');
    assert.equal(h.calls.length, 0);
    assert.match(report.error, /calibration|direction/);
  }
});

test('verification metadata is removed before calling the configuration validator', () => {
  const original = ctx.validateArmConfig;
  ctx.validateArmConfig = input => {
    assert.equal(Object.hasOwn(input, 'verification'), false);
    return original(input);
  };
  try {
    const c = config();
    c.verification = {report: {configuration: c}};
    assert.doesNotThrow(() => ctx.verificationFingerprint(c, 'A'));
  } finally {
    ctx.validateArmConfig = original;
  }
});

test('reviewed tolerance allows small encoder error without accumulating step allowance', async () => {
  const c = config(), s = settings(), h = hardware(c);
  const move = h.arm.moveTogether;
  h.arm.moveTogether = async function (targets, expected, criteria) {
    await move.call(this, targets, expected, criteria);
    this.current.elbow_flex += 5; // 0.44 degrees, inside the reviewed 0.5 tolerance.
  };
  const report = await run(h, c, s);
  assert.equal(report.outcome, 'completed');
  for (const call of h.calls) {
    const distance = Math.abs(call.targets.elbow_flex - call.expected.elbow_flex) * h.arm.scale('elbow_flex');
    assert.ok(distance <= s.step_size + s.tolerance);
  }
});

test('Stop at any initial pre-command read prevents warnings and motion', async () => {
  for (const stopRead of [1, 2]) {
    const c = config(), s = settings(), h = hardware(c);
    const positions = h.arm.bus.positions;
    let reads = 0, warnings = 0, stopped = false;
    h.arm.bus.positions = async () => {
      const pose = await positions();
      if (++reads === stopRead) stopped = true;
      return pose;
    };
    const report = await run(h, c, s, {
      stopped: () => stopped,
      onWarning: () => { warnings++; },
    });
    assert.equal(report.outcome, 'stopped');
    assert.equal(h.calls.length, 0);
    assert.equal(warnings, 0);
  }
});

test('core supports injected arms without optional live configuration properties', async () => {
  const c = config(), s = settings(), h = hardware(c);
  delete h.arm.calibration;
  delete h.arm.directions;
  assert.equal((await run(h, c, s)).outcome, 'completed');
});

function rangeFailure(c, joint='elbow_flex', raw=99) {
 const cal=c.calibration[joint],scale=joint==='gripper'?100/(cal.range_max-cal.range_min):360/4095,origin=joint==='gripper'?cal.range_min:(cal.range_min+cal.range_max)/2;
 const error=Error('measured joint outside calibration');error.code='JOINT_OUT_OF_RANGE';error.range_fault={code:error.code,label:'A',joint,source:'current',raw,minimum_raw:cal.range_min,maximum_raw:cal.range_max,actual:(raw-origin)*scale,minimum:(cal.range_min-origin)*scale,maximum:(cal.range_max-origin)*scale,unit:joint==='gripper'?'%':'°'};return error;
}
test('initial and final range failures retain structured diagnosis without inventing a valid final pose',async()=>{
 const c=config(),s=settings(),h=hardware(c),fault=rangeFailure(c);h.arm.current.elbow_flex=99;h.arm.validatePositions=()=>{throw fault;};
 const r=await run(h,c,s);assert.equal(r.outcome,'failed');assert.equal(r.steps.length,0);assert.equal(r.final_pose,null);assert.equal(r.range_fault.raw,99);assert.match(r.final_read_error,/outside/);assert.equal(h.calls.length,0);
 const evidence=clean(r);evidence.configuration.directions={...h.arm.directions};assert.doesNotThrow(()=>ctx.validateVerificationMetadata({report:evidence}));
});
test('wrapped movement range failure remains recorded after a healthy final read',async()=>{
 const c=config(),s=settings(),h=hardware(c),fault=rangeFailure(c);h.arm.snapshot=()=>({label:'A',motion_goals:{},motion_trace:[],feedback:{}});h.arm.moveTogether=async()=>{h.calls.push(1);throw new Error('freeze diagnostic',{cause:fault});};
 const r=await run(h,c,s);assert.equal(r.outcome,'failed');assert.equal(r.range_fault.joint,'elbow_flex');assert.equal(r.range_fault.raw,99);assert.equal(r.at_rest,true);assert.equal(r.final_pose.elbow_flex,c.rest_raw.elbow_flex);assert.equal(h.calls.length,1);
 fault.range_fault.raw=98;assert.equal(r.range_fault.raw,99,'diagnostic is copied, not a live reference');
 const evidence=clean(r);evidence.configuration.directions={...h.arm.directions};assert.doesNotThrow(()=>ctx.validateVerificationMetadata({report:evidence}));
 for(const mutate of [f=>f.source='midpoint',f=>f.raw=2050,f=>f.minimum_raw=0,f=>f.actual=0,f=>f.raw=true]){
  const bad=clean(evidence);mutate(bad.range_fault);assert.throws(()=>ctx.validateVerificationMetadata({report:bad}));
 }
});
test('a range fault discovered in the final read cannot leave a completed report',async()=>{
 const c=config(),s=settings(),h=hardware(c);let completed=0;const total=ctx.buildVerificationPlan(c,s).total_count;
 const r=await run(h,c,s,{onProgress:()=>{if(++completed===total)h.arm.validatePositions=()=>{throw rangeFailure(c);};}});
 assert.equal(r.outcome,'failed');assert.equal(r.range_fault.code,'JOINT_OUT_OF_RANGE');assert.equal(r.range_fault.source,'current');assert.equal(r.final_pose,null);assert.equal(r.steps.length,total);
});
