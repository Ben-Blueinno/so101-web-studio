const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const joints = ['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
const config = () => ({schema_version:1,robot_model:'so101_follower',calibration:Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:100,range_max:4000}])),motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}]))});
function fixture() {
 const nodes=new Map(),fields=new Map(),calls=[];
 const node=()=>{let value='';return {textContent:'',get value(){return value;},set value(v){value=String(v);},validity:{valid:true},append(){},setAttribute(k,v){if(k==='aria-label')fields.set(v,this);}};};
 let actual=config(),saved=config();
 const context=vm.createContext({SERIAL_JOINTS:joints,SERVO_ID:Object.fromEntries(joints.map((j,i)=>[j,i+1])),JOINTS:Object.fromEntries(joints.map(j=>[j,j])),document:{createElement:node},confirmAction:async()=>true,validateBenchMap:r=>r});
 vm.runInContext(fs.readFileSync(__dirname+'/../arm-config.js','utf8')+'\n'+fs.readFileSync(__dirname+'/../studio-arm-config.js','utf8')+'\nthis.createUI=createArmTuningUI;',context);
 const get=id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);};
 let ui;
 const api=async(action,data)=>{calls.push([action,data]);if(action==='config-apply')actual=JSON.parse(JSON.stringify(data.configuration));if(action==='config-save')saved=JSON.parse(JSON.stringify(data.configuration));return {configuration:actual,configurations:{A:saved},measured_configs:{A:actual}};};
 ui=context.createUI({label:'A',get,api,onSettings:r=>ui.update(r),setBusy(){}});
 ui.update({configurations:{A:saved},measured_configs:{A:actual}});
 return {ui,get,fields,calls,context};
}
test('edited values remain after apply and are saved as the applied draft',async()=>{
 const f=fixture();const input=f.fields.get('Arm A elbow_flex i');input.value='1';input.oninput();
 await f.get('tuning-apply').onclick();assert.equal(Number(input.value),1);
 await f.get('tuning-save').onclick();assert.equal(f.calls.find(([a])=>a==='config-save')[1].configuration.motors.elbow_flex.i,1);
});
test('reading hardware preserves unsaved numeric edits',async()=>{
 const f=fixture();const input=f.fields.get('Arm A elbow_flex p');input.value='24';input.oninput();
 await f.get('tuning-read').onclick();assert.equal(Number(input.value),24);
 await f.get('tuning-save').onclick();assert.equal(f.calls.find(([a])=>a==='config-save')[1].configuration.motors.elbow_flex.p,24);
});
test('source metadata round-trips without executing Python and legacy source stays metadata-free',()=>{
 const f=fixture();const source='def route(robot):\n    robot.send_action({"A.wrist_roll.pos": 0})\n';
 const restored=vm.runInContext('armConfigFromSource(armConfigSource('+JSON.stringify(source)+','+JSON.stringify({A:config()})+'))',f.context);
 assert.equal(restored.A.motors.elbow_flex.p,16);
 assert.equal(vm.runInContext('armConfigFromSource('+JSON.stringify(source)+')',f.context),undefined);
});
test('configuration import accepts bounded verification evidence beyond legacy 50 KB cap',async()=>{
 const f=fixture(),c=config();c.verification={name:'Bench A',report:JSON.parse(fs.readFileSync(__dirname+'/fixtures/verification-report.json','utf8'))};
 await f.get('config-file').onchange({target:{files:[{size:100000,async text(){return JSON.stringify({schema_version:1,arms:{A:c}});}}],value:'input'}});
 assert.ok(f.calls.some(([action])=>action==='config-import'));
});

test('replacing a saved bench estimate requires confirmation',async()=>{
 const f=fixture(),c=config();c.bench_map={status:'estimate_unverified'};let confirmed=0;f.context.confirmAction=async()=>{confirmed++;return false};
 // The controller reports an existing estimate through settings.
 const original=f.calls;
 f.ui.update({configurations:{A:config()},bench_maps:{A:{status:'estimate_unverified'}}});
 await f.get('config-file').onchange({target:{files:[{size:100,async text(){return JSON.stringify({schema_version:1,arms:{A:c}})}}],value:'input'}});
 assert.equal(confirmed,1);assert.equal(original.some(([a])=>a==='config-import'),false);
});
