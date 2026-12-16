const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const joints = ['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
const config = () => ({schema_version:1,robot_model:'so101_follower',calibration:Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:100,range_max:4000}])),motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}]))});
function fixture() {
 const nodes=new Map(),fields=new Map(),calls=[],errors=[];
 const node=()=>{let value='';return {textContent:'',get value(){return value;},set value(v){value=String(v);},validity:{valid:true},append(){},setAttribute(k,v){if(k==='aria-label')fields.set(v,this);}};};
 let actual=config(),saved=config(),benchMap,staleExport,profile={id:'arm-a',...Object.fromEntries(joints.map(j=>[j,'1']))};saved.directions=Object.fromEntries(joints.map(j=>[j,1]));
 const context=vm.createContext({SERIAL_JOINTS:joints,SERVO_ID:Object.fromEntries(joints.map((j,i)=>[j,i+1])),JOINTS:Object.fromEntries(joints.map(j=>[j,j])),document:{createElement:node},confirmAction:async()=>true,validateBenchMap:r=>r});
 vm.runInContext(fs.readFileSync(__dirname+'/../arm-config.js','utf8')+'\n'+fs.readFileSync(__dirname+'/../studio-arm-config.js','utf8')+'\nthis.createUI=createArmTuningUI;',context);
 const get=id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);};
 let ui;
 const api=async(action,data)=>{calls.push([action,data]);if(action==='export-configurations' && staleExport && !data?.omit_bench_maps)throw staleExport;if(action==='config-apply')actual=JSON.parse(JSON.stringify(data.configuration));if(action==='config-save')saved=JSON.parse(JSON.stringify(data.configuration));return {configuration:actual,configurations:{A:{...saved,...(benchMap?{bench_map:benchMap}:{})}},measured_configs:{A:actual},profiles:{A:profile},bench_maps:{...(benchMap?{A:benchMap}:{})}};};
 ui=context.createUI({label:'A',get,api,onSettings:r=>ui.update(r),setBusy(){},onError:message=>errors.push(message)});
 ui.update({configurations:{A:saved},measured_configs:{A:actual}});
 return {ui,get,fields,calls,context,errors,setActual:v=>actual=v,saved:()=>saved,setBenchMap:v=>benchMap=v,setStaleExport:v=>staleExport=v};
}
test('using USB settings as a draft requires review and preserves saved settings until Save',async()=>{
 const f=fixture(),actual=config();actual.calibration.elbow_flex.homing_offset=10;actual.motors.elbow_flex.p=24;f.setActual(actual);
 let review;f.context.confirmAction=async(message)=>{review=message;return true;};
 await f.get('tuning-use-usb').onclick();
 assert.match(review,/elbow_flex.*homing offset.*0.*10/is);assert.match(review,/elbow_flex.*p.*16.*24/is);
 assert.equal(Number(f.fields.get('Arm A elbow_flex p').value),24);
 assert.equal(f.saved().calibration.elbow_flex.homing_offset,0);
 assert.deepEqual(f.calls.map(([action])=>action),['config-read']);
 assert.match(f.get('tuning-status').textContent,/save.*browser/i);
 f.ui.update({configurations:{A:f.saved()}});
 await f.get('tuning-save').onclick();
 assert.equal(f.saved().calibration.elbow_flex.homing_offset,10);
 assert.equal(f.saved().motors.elbow_flex.p,24);
 assert.equal(f.calls.some(([action])=>action==='config-apply'),false);
});
test('cancelling USB draft replacement retains unsaved edits and metadata',async()=>{
 const f=fixture(),field=f.fields.get('Arm A elbow_flex p');field.value='32';field.oninput();
 let review;f.context.confirmAction=async(message)=>{review=message;return false;};
 await f.get('tuning-use-usb').onclick();
 assert.match(review,/unsaved/i);assert.equal(Number(field.value),32);assert.equal(f.saved().motors.elbow_flex.p,16);
 assert.deepEqual(f.calls.map(([action])=>action),['config-read']);
 await f.get('tuning-save').onclick();assert.equal(f.saved().motors.elbow_flex.p,32);
});
test('USB draft replacement drops obsolete pose, test and map evidence and uses current profile directions',async()=>{
 const f=fixture(),old=config();old.directions=Object.fromEntries(joints.map(j=>[j,-1]));old.rest_raw=Object.fromEntries(joints.map(j=>[j,2000]));old.verification={name:'old'};old.bench_map={status:'estimate_unverified'};
 f.ui.update({configurations:{A:old}});
 const actual=config();actual.calibration.elbow_flex.homing_offset=10;f.setActual(actual);
 let review;f.context.confirmAction=async(message)=>{review=message;return true;};await f.get('tuning-use-usb').onclick();
 assert.match(review,/direction/i);await f.get('tuning-save').onclick();
 const saved=f.saved();assert.equal(saved.rest_raw,undefined);assert.equal(saved.verification,undefined);assert.equal(saved.bench_map,undefined);
 assert.equal(saved.directions.elbow_flex,1);assert.equal(saved.calibration.elbow_flex.homing_offset,10);
});
test('USB draft action is disabled while locked or disconnected',()=>{
 const f=fixture();f.ui.sync(false,false);assert.equal(f.get('tuning-use-usb').disabled,true);
 f.ui.sync(true,true);assert.equal(f.get('tuning-use-usb').disabled,true);
 f.ui.sync(false,true);assert.equal(f.get('tuning-use-usb').disabled,false);
});
test('saved USB draft exports the current calibration with matching tabletop evidence',async()=>{
 const f=fixture(),actual=config(),directions=Object.fromEntries(joints.map(j=>[j,1]));actual.calibration.elbow_flex.homing_offset=10;f.setActual(actual);
 f.setBenchMap({arm:'A',profile_id:'arm-a',status:'estimate_unverified',identity:{calibration:actual.calibration,directions,direction_configured:Object.fromEntries(joints.map(j=>[j,'1']))}});
 await f.get('tuning-use-usb').onclick();await f.get('tuning-save').onclick();
 let exported;f.context.downloadArmJSON=value=>exported=value;await f.get('config-export').onclick();
 assert.equal(exported.arms.A.calibration.elbow_flex.homing_offset,10);
 assert.equal(exported.arms.A.bench_map.profile_id,'arm-a');
 assert.equal(f.calls.some(([action])=>action==='config-apply'),false);
});
test('USB draft replacement can recover an invalid unsaved numeric edit without applying it',async()=>{
 const f=fixture(),field=f.fields.get('Arm A elbow_flex p');field.value='';field.oninput();
 let review;f.context.confirmAction=async(message)=>{review=message;return true;};await f.get('tuning-use-usb').onclick();
 assert.match(review,/empty or invalid/i);assert.equal(Number(field.value),16);
 assert.deepEqual(f.calls.map(([action])=>action),['config-read']);
});
test('invalid tuning and configuration imports notify with their inline errors',async()=>{const f=fixture(),input=f.fields.get('Arm A elbow_flex p');input.value='';await f.get('tuning-save').onclick();assert.match(f.errors.at(-1),/valid/i);assert.equal(f.errors.at(-1),f.get('tuning-status').textContent);await f.get('config-file').onchange({target:{files:[{size:16100001}],value:'input'}});assert.match(f.errors.at(-1),/too large/i);});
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
 f.setBenchMap({status:'estimate_unverified'});f.ui.update({configurations:{A:config()},bench_maps:{A:{status:'estimate_unverified'}}});
 await f.get('config-file').onchange({target:{files:[{size:100,async text(){return JSON.stringify({schema_version:1,arms:{A:c}})}}],value:'input'}});
 assert.equal(confirmed,1);assert.equal(original.some(([a])=>a==='config-import'),false);
});

test('dirty tuning export retains a matching saved tabletop estimate',async()=>{
 const f=fixture(),c=config(),directions=Object.fromEntries(joints.map(j=>[j,1])),configured=Object.fromEntries(joints.map(j=>[j,'1']));
 const map={arm:'A',profile_id:'arm-a',status:'estimate_unverified',identity:{calibration:c.calibration,directions,direction_configured:configured}};f.setBenchMap(map);let exported;f.context.downloadArmJSON=value=>exported=value;
 const field=f.fields.get('Arm A elbow_flex p');field.value='24';field.oninput();await f.get('config-export').onclick();
 assert.equal(exported.arms.A.bench_map.status,'estimate_unverified');assert.equal(exported.arms.A.motors.elbow_flex.p,24);
});
test('import checks current stored tabletop estimate before replacement confirmation',async()=>{
 const f=fixture(),c=config();c.bench_map={status:'estimate_unverified'};let confirmed=0;f.context.confirmAction=async()=>{confirmed++;return false};f.setBenchMap({status:'estimate_unverified'});
 await f.get('config-file').onchange({target:{files:[{size:100,async text(){return JSON.stringify({schema_version:1,arms:{A:c}})}}],value:'input'}});
 assert.equal(confirmed,1);assert.equal(f.calls.some(([a])=>a==='config-import'),false);
});
test('dirty export refuses to attach an estimate for a different arm profile',async()=>{
 const f=fixture(),c=config(),directions=Object.fromEntries(joints.map(j=>[j,1])),configured=Object.fromEntries(joints.map(j=>[j,'1']));
 f.setBenchMap({arm:'A',profile_id:'different',status:'estimate_unverified',identity:{calibration:c.calibration,directions,direction_configured:configured}});let exported;f.context.downloadArmJSON=value=>exported=value;
 const field=f.fields.get('Arm A elbow_flex p');field.value='24';field.oninput();await f.get('config-export').onclick();assert.equal(exported,undefined);assert.match(f.get('tuning-status').textContent,/does not match/i);
});
test('confirmed replacement passes the reviewed existing estimate to the controller',async()=>{
 const f=fixture(),c=config(),old={status:'estimate_unverified',profile_id:'old'};c.bench_map={status:'estimate_unverified'};f.setBenchMap(old);f.context.confirmAction=async()=>true;
 await f.get('config-file').onchange({target:{files:[{size:100,async text(){return JSON.stringify({schema_version:1,arms:{A:c}})}}],value:'input'}});
 const [,data]=f.calls.find(([a])=>a==='config-import');assert.equal(data.replace,true);assert.equal(data.expected_bench_map.profile_id,'old');
});

test('settings export requests only the selected arm',async()=>{
 const f=fixture();f.context.downloadArmJSON=()=>{};await f.get('config-export').onclick();const [,data]=f.calls.find(([a])=>a==='export-configurations');assert.equal(data.label,'A');
});

test('settings export can explicitly omit a stale tabletop estimate',async()=>{
 const f=fixture(),error=Object.assign(new Error('stale'),{code:'STALE_BENCH_MAPS',bench_maps:{A:{id:'stale'}}});f.setStaleExport(error);let exported,prompt;f.context.downloadArmJSON=value=>exported=value;f.context.confirmAction=async message=>{prompt=message;return true};await f.get('config-export').onclick();
 assert.match(prompt,/without/i);assert.equal(exported.arms.A.bench_map,undefined);const attempts=f.calls.filter(([a])=>a==='export-configurations');assert.equal(attempts.length,2);assert.equal(attempts[1][1].omit_bench_maps.A.id,'stale');
});
test('cancelling stale estimate omission does not export',async()=>{
 const f=fixture(),error=Object.assign(new Error('stale'),{code:'STALE_BENCH_MAPS',bench_maps:{A:{id:'stale'}}});f.setStaleExport(error);let exported=false,prompts=0;f.context.downloadArmJSON=()=>exported=true;f.context.confirmAction=async()=>{prompts++;return false};await f.get('config-export').onclick();
 assert.equal(prompts,1);assert.equal(exported,false);assert.equal(f.calls.filter(([a])=>a==='export-configurations').length,1);
});
test('omitted stale evidence is not reattached from an edited tuning draft',async()=>{
 const f=fixture(),draft=config();draft.bench_map={status:'estimate_unverified',id:'old'};f.ui.update({configurations:{A:draft}});const field=f.fields.get('Arm A elbow_flex p');field.value='24';field.oninput();
 f.setStaleExport(Object.assign(new Error('stale'),{code:'STALE_BENCH_MAPS',bench_maps:{A:{id:'old'}}}));let exported;f.context.downloadArmJSON=value=>exported=value;f.context.confirmAction=async()=>true;await f.get('config-export').onclick();
 assert.equal(exported.arms.A.bench_map,undefined);assert.equal(exported.arms.A.motors.elbow_flex.p,24);
});
