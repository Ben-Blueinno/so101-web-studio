const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const joints = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'];
const ctx = vm.createContext({SERIAL_JOINTS: joints, SERVO_ID: Object.fromEntries(joints.map((j,i)=>[j,i+1])), Date});
vm.runInContext(fs.readFileSync(__dirname+'/../arm-config.js','utf8') + '\nthis.api = {validateArmConfig, readArmConfig, applyArmConfig};',ctx);
const calibration = Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:100,range_max:4000}]));
function config() { return {schema_version:1,robot_model:'so101_follower',calibration:structuredClone(calibration),motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}]))}; }
function hardware() {
 const state=config(), writes=[]; let torque=0, fail=false;
 const bus={
  async calibration(){return structuredClone(calibration);},
  async read(id,reg,width){const m=state.motors[joints[id-1]]; if(reg===21&&width===3)return [m.p,m.d,m.i]; const v=({21:m.p,22:m.d,23:m.i,16:m.power_on_cap,48:m.active_cap,40:torque,55:1})[reg]; return width===1?[v]:[v&255,v>>8];},
  async writeVerified(reg,values,width){writes.push([reg,{...values}]); if(fail&&reg===23&&Object.values(values).includes(1)){fail=false;throw Error('injected');} for(const [j,v]of Object.entries(values)){const k=({21:'p',22:'d',23:'i',16:'power_on_cap',48:'active_cap'})[reg];if(k)state.motors[j][k]=v;}},
 };
 return {bus,state,writes,setTorque:v=>torque=v,setFail:()=>fail=true};
}
test('requires six complete motors and valid gain/cap bounds',()=>{
 for(const change of [c=>delete c.motors.gripper,c=>c.motors.elbow_flex.i=255,c=>c.motors.elbow_flex.active_cap=1001,c=>c.motors.elbow_flex.power_on_cap=249]){
  const c=config();change(c);assert.throws(()=>ctx.api.validateArmConfig(c));
 }
});
test('read is read-only and round trips a complete config',async()=>{const h=hardware();const c=await ctx.api.readArmConfig(h.bus);assert.equal(c.motors.elbow_flex.p,16);assert.deepEqual(h.writes,[]);assert.equal(ctx.api.validateArmConfig(JSON.parse(JSON.stringify(c))).schema_version,1);});
test('mismatched calibration and torque on refuse every write',async()=>{
 for(const mismatch of [true,false]){const h=hardware(),c=config();if(mismatch)c.calibration.elbow_flex.homing_offset=1;else h.setTorque(1);await assert.rejects(ctx.api.applyArmConfig(h.bus,c));assert.equal(h.writes.length,0);}
});
test('caps precede integral and all EEPROM is relocked',async()=>{
 const h=hardware(),c=config();c.motors.elbow_flex={p:24,d:32,i:1,power_on_cap:250,active_cap:250};
 await ctx.api.applyArmConfig(h.bus,c);
 const i=h.writes.findIndex(([r,v])=>r===23&&v.elbow_flex===1);
 assert.ok(h.writes.findIndex(([r])=>r===16)<i);assert.ok(h.writes.findIndex(([r])=>r===48)<i);
 assert.equal(h.writes.at(-1)[0],55);assert.ok(Object.values(h.writes.at(-1)[1]).every(v=>v===1));
 assert.equal(h.state.motors.elbow_flex.i,1);assert.ok(h.writes.every(([r])=>![40,42,9,11,31,33].includes(r)));
});
test('failed apply restores original tuning and relocks',async()=>{
 const h=hardware(),c=config();c.motors.elbow_flex.i=1;h.setFail();await assert.rejects(ctx.api.applyArmConfig(h.bus,c));
 assert.equal(h.state.motors.elbow_flex.i,0);assert.equal(h.writes.at(-1)[0],55);
});
test('verification metadata is detached, bounded and cannot nest report history',()=>{
 const c=config();c.verification={settings:{schema_version:1,joints:['elbow_flex'],limits:{elbow_flex:[-3,3]},amplitude:3,tolerance:0.5,hold_ms:500,step_size:3,endpoint_inset:0.5},name:'Bench A',report:JSON.parse(fs.readFileSync(__dirname+'/fixtures/verification-report.json','utf8'))};
 const result=ctx.api.validateArmConfig(c);assert.equal(result.verification.name,'Bench A');c.verification.settings.limits.elbow_flex[0]=-99;assert.equal(result.verification.settings.limits.elbow_flex[0],-3);
 c.verification.report.configuration={verification:{report:{}}};assert.throws(()=>ctx.api.validateArmConfig(c),/nested/i);
});

test('rejects malformed report evidence rather than truthy historical rest claims',()=>{
 const c=config();c.verification={report:{schema_version:1,outcome:'completed',steps:[null],at_rest:'false',configuration:{robot_model:'other'}}};
 assert.throws(()=>ctx.api.validateArmConfig(c),/report|verification/i);
});

test("optional endpoint summaries must match the reviewed plan and completed excursions",()=>{
  const historical=JSON.parse(fs.readFileSync(__dirname+'/fixtures/verification-report.json','utf8'));
  const validate=report=>ctx.api.validateArmConfig({...config(),verification:{report}});
  const bench={elbow_flex:[1972,2028]}, physical={};
  validate(historical);
  validate({...historical,bench_usable_limits_raw:bench});
  validate({...historical,physically_verified_limits_raw:physical});
  for(const outcome of ["failed","stopped"]){
    const report={...historical,outcome,bench_usable_limits_raw:bench,physically_verified_limits_raw:physical};
    validate(report);
    for(const [field,value] of [["bench_usable_limits_raw",{elbow_flex:[1973,2028]}],
      ["bench_usable_limits_raw",{elbow_flex:[-8,8000]}],["physically_verified_limits_raw",{elbow_flex:[1972,2028]}]]){
      assert.throws(()=>validate({...report,[field]:value}),/evidence/);
    }
  }
});
