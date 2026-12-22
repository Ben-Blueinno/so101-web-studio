const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const joints=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
const programSource='def route(robot):\n    robot.send_action({"A.elbow_flex.pos": 0})\n';
function fixture(options={}){
 const cal=Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:100,range_max:4000}]));
 const config={schema_version:1,robot_model:'so101_follower',calibration:cal,motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}])),directions:Object.fromEntries(joints.map(j=>[j,-1])),rest_raw:Object.fromEntries(joints.map(j=>[j,1700]))};
 const writes=[];const storage=new Map();
 if(options.stored)storage.set("so101-web-studio:usb-setup:v1",JSON.stringify(options.stored));
 const bus={async calibration(){return structuredClone(cal);},async positions(){return Object.fromEntries(joints.map(j=>[j,2000]));},async read(id,reg,width){if(reg===21)return [16,32,0];if(reg===16||reg===48)return [232,3];if(reg===55)return [1];if(reg===40)return [bus.torque??0];if(reg===42){const v=bus.goals?.[joints[id-1]]??2000;return [v&255,v>>8];}return [0];},async write(...args){writes.push(args);if(args[0]===40)bus.torque=Object.values(args[1])[0];if(args[0]===42)bus.goals={...bus.goals,...args[1]};},async close(){}};
 const port={connected:true,getInfo:()=>({usbVendorId:1})};
 const ctx=vm.createContext({SO101_ROUTE_SETTINGS:{home:{}},JOINTS:Object.fromEntries(joints.map(j=>[j,j])),LIMITS:Object.fromEntries(joints.map(j=>[j,j==='gripper'?[0,100]:[-180,180]])),navigator:{serial:{requestPort:async()=>port}},localStorage:{getItem:k=>storage.get(k),setItem:(k,v)=>storage.set(k,v)},performance:{now:()=>0},setTimeout,crypto:{randomUUID:()=> 'id'}});
 require('./bench-usb-harness.cjs').loadBench(ctx,{matched:true,packetFeedback:true});
 for(const file of ['pages-serial.js','arm-config.js','arm-verification.js','midpoint-reference.js','open-pose.js','pages-arm.js'])vm.runInContext(fs.readFileSync(__dirname+'/../'+file,'utf8'),ctx);
 ctx.bus=bus;vm.runInContext('ServoSerial.open=async()=>bus;this.arm=hostedArm;',ctx);
 return {api:require("./bench-usb-harness.cjs").reviewedAPI(ctx.arm),config,writes,ctx,bus,storage};
}

async function ready(f,label='A') {
 await f.api.connectUSB(label,'dual'); await f.api.request('hold-pose',{label,confirmed:true}); await f.api.request('save-rest',{label});f.writes.length=0;
 return f.api.request('verification-save',{label,name:'Bench '+label});
}
test('read torque reports complete register states without any writes or assuming position hold',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');f.writes.length=0;f.bus.torque=1;
 const on=await f.api.request('read-torque',{label:'A'});assert.equal(on.torque_state,'on');assert.equal(on.holding,false);assert.equal(on.hold_unverified,true);assert.equal(f.writes.length,0);
 await assert.rejects(f.api.request('hold-pose',{label:'A',confirmed:true}),/hold|unsafe/i);await assert.rejects(f.api.request('open-pose-prepare',{label:'A'}),/hold|unsafe/i);assert.equal(f.writes.length,0);
 f.bus.torque=0;const off=await f.api.request('read-torque',{label:'A'});assert.equal(off.torque_state,'off');assert.equal(off.torque_released,true);assert.equal(f.writes.length,0);
});
test('read torque leaves state unknown on mixed or missing motor readings',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');f.writes.length=0;const read=f.bus.read;
 f.bus.read=async(id,reg,width)=>reg===40?[id===3?0:1]:read(id,reg,width);
 const mixed=await f.api.request('read-torque',{label:'A'});assert.equal(mixed.torque_state,'unknown');assert.equal(mixed.holding,false);assert.equal(mixed.hold_unverified,true);
 f.bus.read=async(id,reg,width)=>{if(reg===40&&id===3)throw Error('disconnected');return read(id,reg,width);};
 await assert.rejects(f.api.request('read-torque',{label:'A'}),error=>{assert.equal(error.arm.torque_state,'unknown');assert.equal(error.arm.holding,false);return true;});assert.equal(f.writes.length,0);
});
test('read torque cannot interleave an active joint test',async()=>{
 const f=fixture(),buses=simulate(f);await ready(f);const p=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:p.token});
 let release;const positions=buses[0].positions;buses[0].positions=()=>new Promise(resolve=>{release=()=>resolve(Object.fromEntries(joints.map(j=>[j,2000])));});
 const running=f.api.request('verification-run',{label:'A',token:p.token,confirmed:true});for(let i=0;i<100&&!release;i++)await Promise.resolve();
 assert.equal(typeof release,'function');await assert.rejects(f.api.request('read-torque',{label:'A'}),/busy|active|test/i);await f.api.request('stop');buses[0].positions=positions;release();await running;
});
test('failed torque preflight invalidates a previously verified hold',async()=>{
 const f=fixture();f.ctx.makeFollower=vm.runInContext('(bus,cal)=>new BrowserFollower(bus,"A",cal,{},Object.fromEntries(SERIAL_JOINTS.map(j=>[j,2000])))',f.ctx);
 const arm=f.ctx.makeFollower(f.bus,f.config.calibration);arm.holding=true;arm.torqueState='on';arm.holdUnverified=false;arm.bench={checkConfig:async()=>{},readSample:()=>{}};
 f.bus.read=async()=>{throw Error('read failed');};await assert.rejects(arm.benchPrewrite({},()=>{}, {holding:true}),/read failed/);
 assert.equal(arm.holding,false);assert.equal(arm.torqueState,'unknown');assert.equal(arm.holdUnverified,true);
});
test('unknown torque still attempts an abort hold for an already issued goal',async()=>{
 const f=fixture();const make=vm.runInContext('(bus,cal)=>new BrowserFollower(bus,"A",cal,{},Object.fromEntries(SERIAL_JOINTS.map(j=>[j,2000])))',f.ctx);
 const arm=make(f.bus,f.config.calibration);arm.holding=false;arm.torqueState='unknown';arm.holdUnverified=true;f.writes.length=0;
 await arm.holdAfterFailure(['elbow_flex','wrist_flex'],Error('torque read failed'));
 assert.equal(f.writes.length,1);assert.equal(f.writes[0][0],42);assert.deepEqual(Object.keys(f.writes[0][1]).sort(),['elbow_flex','wrist_flex']);assert.equal(arm.torqueState,'unknown');assert.equal(arm.holding,false);
});
test('recovery preflight torque failure aborts the prior issued goal and leaves hold unknown',async()=>{
 const f=fixture(),make=vm.runInContext('(bus,cal)=>new BrowserFollower(bus,"A",cal,{},Object.fromEntries(SERIAL_JOINTS.map(j=>[j,2000])))',f.ctx);
 const arm=make(f.bus,f.config.calibration),pose=Object.fromEntries(joints.map(j=>[j,2000]));arm.holding=true;arm.torqueState='on';
 arm.bench={checkConfig:async()=>{},readSample:()=>({}),requireMatch(){},checkExpected(){},checkEdge:()=>({}),status:()=>({}),model:()=>({})};
 f.bus.torque=1;const read=f.bus.read;f.bus.read=async(id,reg,width)=>{if(reg===40&&id===3)throw Error('lost torque read');return read(id,reg,width);};f.writes.length=0;
 const recovery_state={watch:{issued:true,joint:'elbow_flex',target:2010,window:{last_read_at:0},observe(){}}};
 await assert.rejects(arm.moveTogether({wrist_flex:2001},pose,{recovery_state}),/lost torque read/i);
 assert.equal(f.writes.length,1);assert.equal(f.writes[0][0],42);assert.deepEqual(Object.keys(f.writes[0][1]),['elbow_flex']);assert.equal(arm.torqueState,'unknown');assert.equal(arm.holding,false);
});
test('starting a hold never writes goals with unverified live torque on or mixed',async()=>{
 for(const mode of ['on','mixed','error']){
  const f=fixture();await f.api.connectUSB('A','single');f.writes.length=0;const read=f.bus.read;
  f.bus.read=async(id,reg,width)=>{if(reg!==40)return read(id,reg,width);if(mode==='error'&&id===3)throw Error('torque read failed');return [mode==='on'||id!==3?1:0];};
  await assert.rejects(f.api.request('hold-pose',{label:'A',confirmed:true}),/torque|release|read failed/i);assert.equal(f.writes.length,0,mode);
 }
});
test('requires explicit saved rest and named profile before preparing',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');
 await assert.rejects(f.api.request('verification-prepare',{label:'A'}),/rest|name/i);
});
test('prepare is read-only; run requires completed matching preview and confirmation',async()=>{
 const f=fixture();await ready(f);
 const p=await f.api.request('verification-prepare',{label:'A'});assert.ok(p.token);assert.ok(p.model_poses.length);assert.equal(f.writes.length,0);
 await assert.rejects(f.api.request('verification-run',{label:'A',token:p.token,confirmed:true}),/preview/i);
 await f.api.request('verification-previewed',{label:'A',token:p.token});
 await assert.rejects(f.api.request('verification-run',{label:'A',token:p.token}),/confirm/i);
 await f.api.request('verification-save',{label:'A',name:'Renamed'});
 await assert.rejects(f.api.request('verification-run',{label:'A',token:p.token,confirmed:true}),/preview/i);
});
test('fresh hardware mismatch invalidates reviewed preview before commands',async()=>{
 const f=fixture();await ready(f);const p=await f.api.request('verification-prepare',{label:'A'});
 await f.api.request('verification-previewed',{label:'A',token:p.token});
 f.bus.calibration=async()=>{const c=structuredClone(f.config.calibration);c.elbow_flex.homing_offset=1;return c;};
 await assert.rejects(f.api.request('verification-run',{label:'A',token:p.token,confirmed:true}),/changed|differ/i);assert.equal(f.writes.length,0);
});
test('running owns USB while cached status and Stop remain available; selected arm only',async()=>{
 const f=fixture();await ready(f);const p=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:p.token});
 let unblock;f.ctx.setTimeout=(callback)=>{unblock=callback;};
 const running=f.api.request('verification-run',{label:'A',token:p.token,confirmed:true});
 for(let i=0;i<1000&&!unblock;i++)await Promise.resolve();
 const s=await f.api.request('verification-status',{label:'A'});assert.equal(s.running,true);
 await assert.rejects(f.api.request('read-pose',{label:'A'}),/busy|test/i);
 await assert.rejects(f.api.request('release-torque',{label:'A',confirmed:true}),/busy|test/i);
 await assert.rejects(f.api.request('midpoint-reference',{label:'A'}),/busy|test/i);
 await f.api.request('stop');unblock();const result=await running;assert.equal(result.report.outcome,'stopped');assert.equal(f.writes.length,0);
 assert.ok((await f.api.request('verification-status',{label:'A'})).report);
});
test('rest recovery requires saved rest and exposes only bounded exact steps',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');await assert.rejects(f.api.request('prepare-rest',{label:'A'}),/saved|save/i);
 await f.api.request('save-rest',{label:'A'});f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,j==='elbow_flex'?2200:2000]));
 const p=await f.api.request('prepare-rest',{label:'A'});assert.ok(p.steps.length>1);let previous=2200;
 for(const step of p.steps){assert.equal(step.joint,'elbow_flex');assert.ok(Math.abs(step.raw_target-previous)*360/4095<=3);previous=step.raw_target;}
 assert.equal(previous,2000);await assert.rejects(f.api.request('return-rest',{label:'A',token:p.token}),/confirm/i);assert.equal(f.writes.length,0);
});
function simulate(f,options={}) {
 let now=0;const buses=[];
 f.ctx.performance.now=()=>now;
 f.ctx.setTimeout=(callback,ms)=>{if(ms!==200){now+=ms;callback();}return 1;};
 function bus(){
  const pose=Object.fromEntries(joints.map(j=>[j,2000])),goals={...pose},writes=[];
  let torque=0;
  return {pose,goals,writes,port:{},async calibration(){return structuredClone(f.config.calibration);},async positions(){
    Object.assign(pose,goals);
    options.onPose?.({pose,goals,writes});return {...pose};
   },async read(id,reg,width){if(reg===40)return [torque];if(reg===42){const v=goals[joints[id-1]];return [v&255,v>>8];}return f.bus.read(id,reg,width);},
   async write(reg,values){writes.push([reg,{...values}]);if(reg===42)Object.assign(goals,values);if(reg===40)torque=Object.values(values)[0];},async close(){}};
 }
 f.ctx.openFake=async()=>{const b=bus();buses.push(b);return b;};
 vm.runInContext('ServoSerial.open=openFake;',f.ctx);
 return buses;
}
test('full fake-bus run tests only selected arm and round-trips historical metadata',async()=>{
 const f=fixture(),buses=simulate(f);await ready(f,'A');await ready(f,'B');buses.forEach(b=>b.writes.length=0);
 const state=await f.api.request('verification-status',{label:'A'});state.settings.joints=['elbow_flex'];
 await f.api.request('verification-save',{label:'A',settings:state.settings});
 const p=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:p.token});
 const result=await f.api.request('verification-run',{label:'A',token:p.token,confirmed:true});
 assert.equal(result.report.outcome,'completed');assert.equal(result.current,true);assert.ok(buses[0].writes.length>0);assert.equal(buses[1].writes.length,0);
 assert.ok(result.report.steps.every(s=>s.snapshot.motion_trace.length>0));assert.equal(result.report.physical_arm_name,'Bench A');
 const exported=await f.api.request('export-configurations');assert.equal(exported.configurations.A.verification.report.outcome,'completed');
 fs.writeFileSync('/tmp/so101-report-bearing-source.py',vm.runInContext('armConfigSource('+JSON.stringify(programSource)+','+JSON.stringify(exported.configurations)+')',f.ctx));
 await f.api.request('save-rest',{label:'A'});assert.equal((await f.api.request('verification-status',{label:'A'})).current,false);
 await f.api.request('disconnect',{label:'A'});await f.api.request('disconnect',{label:'B'});
 await f.api.request('config-import',{bundle:{schema_version:1,arms:exported.configurations}});await f.api.connectUSB('A','single');
 assert.equal((await f.api.request('verification-status',{label:'A'})).current,false);
});
test('failed return stops before next excursion and quota failure retains exportable session report',async()=>{
 const f=fixture();const buses=simulate(f,{onPose({pose,writes}){const commands=writes.filter(([r,v])=>r===42&&Object.keys(v).length===1);if(commands.length>=2&&commands.at(-1)[1].elbow_flex===2000)pose.wrist_roll=2020;}});
 await ready(f);const state=await f.api.request('verification-status',{label:'A'});state.settings.joints=['elbow_flex'];await f.api.request('verification-save',{label:'A',settings:state.settings});
 const p=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:p.token});
 f.ctx.localStorage.setItem=()=>{throw Error('quota');};
 const result=await f.api.request('verification-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'failed');assert.ok(result.report.unrun_count>0);assert.equal(result.current,false);assert.match(result.persistence_error,/session|storage/i);
 const commands=buses[0].writes.filter(([r,v])=>r===42&&Object.keys(v).length===1);assert.ok(commands.length<=3);
 assert.equal((await f.api.request('export-configurations')).configurations.A.verification.report.outcome,'failed');
});
test('fake-bus UI preview, confirmation and report preserve the Python program',async()=>{
 const f=fixture(),buses=simulate(f);await ready(f);buses.forEach(b=>b.writes.length=0);
 const node=()=>({value:'',textContent:'',checked:true,disabled:false,append(){},setAttribute(){},validity:{valid:true}}),nodes=new Map();
 f.ctx.createOpenPoseUI=()=>({active:()=>false,sync(){},invalidate(){},clearClearance(){}});f.ctx.createMidpointReferenceUI=()=>({active:()=>false,sync(){}});f.ctx.document={createElement:node};f.ctx.SO101_MODEL={};const frames=[];f.ctx.createViewer=()=>pose=>frames.push(pose);f.ctx.confirmAction=async()=>true;f.ctx.clearTimeout=()=>{};
 vm.runInContext(fs.readFileSync(__dirname+'/../manual-pose-guide.js','utf8'),f.ctx);
 vm.runInContext(fs.readFileSync(__dirname+'/../studio-arm-verification.js','utf8')+'\nthis.makeVerificationUI=createArmVerificationUI;',f.ctx);
 const get=id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);};const ui=f.ctx.makeVerificationUI({label:'A',get,api:(action,data)=>f.api.request(action,{...data,label:'A'}),setBusy(){},navigate(){}});
 await ui.refresh();await get('verification-preview').onclick();assert.equal(get('verification-run').disabled,false);assert.ok(frames.length>1);assert.equal(buses[0].writes.length,0);
 await get('verification-run').onclick();assert.match(get('verification-report').textContent,/Current.*completed/);assert.equal(get('verification-export').disabled,false);
});
test('away-from-rest prepare directs user to a separate recovery without motion',async()=>{
 const f=fixture();await ready(f);f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,j==='elbow_flex'?2200:2000]));
 await assert.rejects(f.api.request('verification-prepare',{label:'A'}),/rest.*recover|recover.*rest/i);assert.equal(f.writes.length,0);
});
test('holding current pose is confirmed and refuses unsafe or unstable starts',async()=>{
 const f=fixture();simulate(f);await f.api.connectUSB('A','single');
 await assert.rejects(f.api.request('hold-pose',{label:'A'}),/confirm/i);assert.equal(f.writes.length,0);
});
test('confirmed Hold writes unchanged measured targets only and rejects unstable pose',async()=>{
 const f=fixture(),buses=simulate(f);await f.api.connectUSB('A','single');
 const snap=await f.api.request('hold-pose',{label:'A',confirmed:true});assert.equal(snap.holding,true);
 assert.equal(buses[0].writes.length,2);assert.equal(buses[0].writes[0][0],42);assert.ok(Object.values(buses[0].writes[0][1]).every(v=>v===2000));assert.equal(buses[0].writes[1][0],40);
 const unstable=fixture(),other=simulate(unstable);await unstable.api.connectUSB('A','single');let reads=0;
 other[0].positions=async()=>{reads++;return Object.fromEntries(joints.map(j=>[j,j==='wrist_roll'&&reads>1?2020:2000]));};
 await assert.rejects(unstable.api.request('hold-pose',{label:'A',confirmed:true}),/stable/i);assert.equal(other[0].writes.length,0);
});
test('failed Hold torque readback exposes unsafe unverified state',async()=>{
 const f=fixture(),buses=simulate(f);await f.api.connectUSB('A','single');const read=buses[0].read;
 buses[0].read=async(id,reg,width)=>reg===40?[0]:read(id,reg,width);
 await assert.rejects(f.api.request('hold-pose',{label:'A',confirmed:true}),/torque|hold/i);
 const state=await f.api.request('verification-status',{label:'A'});assert.equal(state.arm.holding,false);assert.equal(state.arm.hold_unverified,true);assert.equal(state.prerequisites.unsafe,true);
});
test('new rest outside old test limits keeps historical report readable and proposes small defaults',async()=>{
 const f=fixture(),buses=simulate(f);await ready(f);const p=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:p.token});await f.api.request('verification-run',{label:'A',token:p.token,confirmed:true});
 buses[0].goals.elbow_flex=2400;await f.api.request('save-rest',{label:'A'});
 const status=await f.api.request('verification-status',{label:'A'});assert.equal(status.current,false);assert.equal(status.report.outcome,'completed');assert.equal(status.settings_need_save,true);
 const center=(2400-2050)*360/4095;assert.ok(Math.abs(status.settings.limits.elbow_flex[0]-(center-3))<.01);
 await assert.rejects(f.api.request('verification-prepare',{label:'A'}),/limits|rest/i);
 await f.api.request('verification-save',{label:'A',settings:status.settings});const next=await f.api.request('verification-prepare',{label:'A'});assert.ok(next.token);
});

test('Stop during run configuration preflight is retained with no goal writes',async()=>{
 const f=fixture(),buses=simulate(f);await ready(f);const p=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:p.token});
 let release;const calibration=buses[0].calibration;buses[0].calibration=()=>new Promise(resolve=>{release=async()=>resolve(await calibration());});buses[0].writes.length=0;
 const running=f.api.request('verification-run',{label:'A',token:p.token,confirmed:true});
 for(let i=0;i<100&&!release;i++)await Promise.resolve();
 await f.api.request('stop');await release();const result=await running;
 assert.equal(result.report.outcome,'stopped');assert.equal(result.current,false);assert.equal(buses[0].writes.length,0);assert.equal(result.report.steps.length,0);
 assert.equal((await f.api.request('verification-status',{label:'A'})).report.outcome,'stopped');
});

test('actual generated near-maximum diagnostic report round-trips Python and stays bounded',async(t)=>{
 const f=fixture(),buses=simulate(f);await ready(f);
 buses[0].feedback=Object.fromEntries(joints.map(j=>[j,{sampled_at:100,drive_pct:15,current_mA:150,voltage:7.5,temperature:30,status:0,speed_raw:32767,position_raw:2000,load_raw:100}]));
 const state=await f.api.request('verification-status',{label:'A'});const settings=state.settings;settings.joints=joints.slice(0,5);settings.step_size=.1;settings.endpoint_inset=0;for(const j of settings.joints){const center=(2000-2050)*360/4095;settings.limits[j]=[center-3.8,center+3.8];}
 await f.api.request('verification-save',{label:'A',settings});const p=await f.api.request('verification-prepare',{label:'A'});assert.ok(p.plan.total_count>1900);await f.api.request('verification-previewed',{label:'A',token:p.token});
 const result=await f.api.request('verification-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'completed');
 assert.ok(Buffer.byteLength(JSON.stringify(result.report))<3000000,'report budget below storage quota');assert.ok(result.report.evidence_compaction);assert.ok(result.report.steps.at(-1).snapshot.motion_trace.length);
 assert.equal(result.report.evidence_compaction.retained_bytes,Buffer.byteLength(JSON.stringify(result.report)));t.diagnostic(p.plan.total_count+' steps; '+Buffer.byteLength(JSON.stringify(result.report))+' report bytes; '+result.report.evidence_compaction.trace_samples_retained+' distributed samples');
 const {configurations}=await f.api.request('export-configurations');const source=vm.runInContext('armConfigSource('+JSON.stringify(programSource)+','+JSON.stringify(configurations)+')',f.ctx);
 const restored=vm.runInContext('armConfigFromSource('+JSON.stringify(source)+')',f.ctx);assert.equal(restored.A.verification.report.steps.length,p.plan.total_count);
 const studio=fs.readFileSync(__dirname+'/../studio.js','utf8'),fileNode={};let imported,opened;
 Object.assign(f.ctx,{get:()=>fileNode,programStatus:{textContent:''},showStudioError:()=>{},api:async(action,data)=>{assert.equal(action,'config-import');imported=data.bundle.arms;},openCode:text=>{opened=text;}});
 vm.runInContext(studio.slice(studio.indexOf('get("program-file").onchange ='),studio.indexOf('function acceptArms(')),f.ctx);
 await fileNode.onchange({target:{files:[{name:'actual-report.py',size:Buffer.byteLength(source),text:async()=>source}]}});
 assert.ok(imported);assert.equal(opened,programSource);assert.equal(imported.A.verification.report.steps.length,p.plan.total_count);
 assert.equal(vm.runInContext('armConfigSource('+JSON.stringify(opened)+','+JSON.stringify(imported)+')',f.ctx),source);
 imported=undefined;await fileNode.onchange({target:{files:[{name:'oversized-code.py',size:source.length+9000,text:async()=>source+'#'+('x'.repeat(9000))}]}});
 assert.equal(imported,undefined);assert.match(f.ctx.programStatus.textContent,/8,192/);


 const {spawnSync}=require('node:child_process');const py=spawnSync('python3',['-c','import sys,json; from program_editor import compile_program; from lerobot_export import validate_configs, export_lerobot; source=sys.stdin.read(); configs=json.loads(source.split("\\n",1)[0].split(": ",1)[1])["arms"]; validate_configs(configs); compile_program(source); export_lerobot(source,{},configs)'],{cwd:__dirname+'/..',input:source,encoding:'utf8',maxBuffer:2000000});assert.equal(py.status,0,py.stderr);
 const historical=JSON.parse(JSON.stringify(configurations));historical.A.rest_raw.elbow_flex+=100;historical.A.motors.elbow_flex.p++;
 assert.doesNotThrow(()=>vm.runInContext('validateArmBundle('+JSON.stringify({schema_version:1,arms:historical})+')',f.ctx));
 for(const change of [r=>r.steps[0]=null,r=>r.at_rest='false',r=>r.configuration.robot_model='other',r=>r.plan.settings.hold_ms=1000,r=>r.steps[0].raw_target++,r=>r.final_pose=null,r=>r.ended_at=null,r=>r.steps[0].snapshot.motion_trace=[null],r=>r.steps[0].outcome="completed-ish",r=>r.configuration.rest_raw.elbow_flex++,r=>r.settings.tolerance=true,r=>r.plan.total_count=true]){
  const bad=JSON.parse(JSON.stringify(configurations));change(bad.A.verification.report);
  assert.throws(()=>vm.runInContext('validateArmBundle('+JSON.stringify({schema_version:1,arms:bad})+')',f.ctx),/verification|report|configuration|SO-101/i);
  const checked=spawnSync('python3',['-c','import sys,json; from lerobot_export import validate_configs; validate_configs(json.load(sys.stdin))'],{cwd:__dirname+'/..',input:JSON.stringify(bad),encoding:'utf8'});assert.notEqual(checked.status,0,'Python rejects malformed report');
 }
 const historicalChecked=spawnSync('python3',['-c','import sys,json; from lerobot_export import validate_configs; validate_configs(json.load(sys.stdin))'],{cwd:__dirname+'/..',input:JSON.stringify(historical),encoding:'utf8'});assert.equal(historicalChecked.status,0,historicalChecked.stderr);
 // Fail after almost the entire realistic plan, after at least one trace sample.
 buses[0].writes.length=0;let lateReads=0;const positions=buses[0].positions;
 buses[0].positions=async()=>{const pose=await positions();const commands=buses[0].writes.filter(([reg,v])=>reg===42&&Object.keys(v).length===1).length;if(commands>=p.plan.total_count-1&&++lateReads>=3)pose.shoulder_pan+=20;return pose;};
 const next=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:next.token});
 const failed=await f.api.request('verification-run',{label:'A',token:next.token,confirmed:true});
 assert.equal(failed.report.outcome,'failed');assert.ok(failed.report.failed_step>1900);assert.ok(failed.report.steps.at(-1).snapshot.motion_trace.length);assert.ok(failed.report.steps.at(-1).snapshot.feedback);assert.ok(failed.report.final_snapshot);assert.ok(failed.report.steps.at(-1).errors.shoulder_pan>.5);assert.ok(Buffer.byteLength(JSON.stringify(failed.report))<3000000);
 assert.equal((await f.api.request('export-configurations')).configurations.A.verification.report.outcome,'failed');

});

for(const action of ['hold-pose','return-rest','verification-run'])test('Stop during pending telemetry cannot be reset by '+action,async()=>{
 const f=fixture(),buses=simulate(f);await ready(f);let data={label:'A',confirmed:true};
 if(action==='return-rest'){buses[0].goals.elbow_flex=2050;data={...data,...await f.api.request('prepare-rest',{label:'A'})};}
 if(action==='verification-run'){const p=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:p.token});data.token=p.token;}
 if(action==='hold-pose'){await f.api.request('disconnect',{label:'A'});await f.api.connectUSB('A','single');}
 let release;const positions=buses.at(-1).positions;buses.at(-1).positions=()=>new Promise(resolve=>{release=async()=>{buses.at(-1).positions=positions;resolve(await positions());};});
 const scanning=f.api.request('telemetry');for(let i=0;i<100&&!release;i++)await Promise.resolve();buses.at(-1).writes.length=0;
 const moving=f.api.request(action,data);await f.api.request('stop');await release();await scanning;
 if(action==='verification-run')assert.equal((await moving).report.outcome,'stopped');else await assert.rejects(moving,/stop/i);
 assert.equal(buses.at(-1).writes.length,0);
});

test('failed raw register readback remains exportable as failure evidence',async()=>{
 const f=fixture(),buses=simulate(f);await ready(f);const p=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:p.token});
 const read=buses[0].read;buses[0].read=async(id,reg,width)=>reg===42?[255,255]:read(id,reg,width);
 const result=await f.api.request('verification-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'failed');assert.equal(result.report.steps[0].snapshot.motion_goals.shoulder_pan.readback_raw,65535);
 const {configurations}=await f.api.request('export-configurations');const {spawnSync}=require('node:child_process');
 const checked=spawnSync('python3',['-c','import sys,json; from lerobot_export import validate_configs; validate_configs(json.load(sys.stdin))'],{cwd:__dirname+'/..',input:JSON.stringify(configurations),encoding:'utf8'});assert.equal(checked.status,0,checked.stderr);
});

async function recoveryFixture() {
 const f=fixture(),buses=simulate(f);await ready(f);
 const bus=buses[0];bus.goals.elbow_flex=2200;bus.goals.shoulder_lift=2100;
 const plan=await f.api.request('prepare-rest',{label:'A'});bus.writes.length=0;
 return {f,bus,plan};
}
for(const joint of ['elbow_flex','shoulder_lift','gripper'])test('recovery rejects '+joint+' drift during warning before entering controller',async()=>{
 const {f,bus,plan}=await recoveryFixture();let controllerCalls=0;
 f.ctx.enterRecoveryController=()=>{controllerCalls++;};
 vm.runInContext('const originalRecoveryMove=BrowserFollower.prototype.moveTogether; BrowserFollower.prototype.moveTogether=function(...args){enterRecoveryController();return originalRecoveryMove.apply(this,args);};',f.ctx);
 const timer=f.ctx.setTimeout;f.ctx.setTimeout=(callback,ms)=>{if(ms===1000)bus.goals[joint]+=20;return timer(callback,ms);};
 await assert.rejects(f.api.request('return-rest',{label:'A',token:plan.token,confirmed:true}),/starting pose|tolerance/i);
 assert.equal(controllerCalls,0);assert.equal(bus.writes.length,0);
});
for(const joint of ['elbow_flex','shoulder_lift','gripper'])test('recovery rejects '+joint+' drift at controller final prewrite read',async()=>{
 const {f,bus,plan}=await recoveryFixture();let inController=false;
 f.ctx.enterRecoveryController=()=>{inController=true;};
 vm.runInContext('const originalRecoveryMove=BrowserFollower.prototype.moveTogether; BrowserFollower.prototype.moveTogether=function(...args){enterRecoveryController();return originalRecoveryMove.apply(this,args);};',f.ctx);
 const positions=bus.positions;let injected=false;bus.positions=async()=>{if(inController&&!injected){injected=true;bus.goals[joint]+=20;}return positions();};
 await assert.rejects(f.api.request('return-rest',{label:'A',token:plan.token,confirmed:true}),/starting pose|tolerance/i);
 assert.equal(injected,true);
 assert.ok(bus.writes.every(([reg,values])=>reg!==42||values[plan.steps[0].joint]!==plan.steps[0].raw_target),'never send the reviewed recovery target after drift');
});
for(const phase of ['warning','post-warning read','controller read'])test('Stop during recovery '+phase+' prevents the reviewed target',async()=>{
 const {f,bus,plan}=await recoveryFixture();let warningDone=false,inController=false,stopped=false;
 f.ctx.enterRecoveryController=()=>{inController=true;};
 vm.runInContext('const originalRecoveryMove=BrowserFollower.prototype.moveTogether; BrowserFollower.prototype.moveTogether=function(...args){enterRecoveryController();return originalRecoveryMove.apply(this,args);};',f.ctx);
 const timer=f.ctx.setTimeout;f.ctx.setTimeout=(callback,ms)=>{if(ms===1000){warningDone=true;if(phase==='warning'){stopped=true;void f.api.request('stop');}}return timer(callback,ms);};
 const positions=bus.positions;bus.positions=async()=>{const pose=await positions();if(!stopped&&((phase==='post-warning read'&&warningDone&&!inController)||(phase==='controller read'&&inController))){stopped=true;await f.api.request('stop');}return pose;};
 await assert.rejects(f.api.request('return-rest',{label:'A',token:plan.token,confirmed:true}),/stop/i);
 assert.equal(stopped,true);assert.ok(bus.writes.every(([reg,values])=>reg!==42||values[plan.steps[0].joint]!==plan.steps[0].raw_target));
});
test('recovery accepts sub-tolerance error and preserves intermediate inactive poses until their turn',async()=>{
 const {f,bus,plan}=await recoveryFixture();const timer=f.ctx.setTimeout;let injected=false;
 f.ctx.setTimeout=(callback,ms)=>{if(ms===1000&&!injected){injected=true;bus.goals.elbow_flex+=2;}return timer(callback,ms);};
 const result=await f.api.request('return-rest',{label:'A',token:plan.token,confirmed:true});assert.equal(result.at_rest,true);
 const commands=bus.writes.filter(([reg])=>reg===42);assert.equal(commands.length,plan.steps.length);
 assert.deepEqual(commands.map(([,values])=>values),Array.from(plan.steps,step=>({[step.joint]:step.raw_target})));
});

test('recovery rejects inactive intermediate-pose drift during movement',async()=>{
 const {f,bus,plan}=await recoveryFixture();const positions=bus.positions;let injected=false;
 bus.positions=async()=>{const pose=await positions();if(bus.writes.some(([reg,v])=>reg===42&&v.elbow_flex===plan.steps[0].raw_target)){injected=true;pose.shoulder_lift+=20;}return pose;};
 await assert.rejects(f.api.request('return-rest',{label:'A',token:plan.token,confirmed:true}),/stationary.*tolerance/i);
 assert.equal(injected,true);assert.ok(bus.writes.every(([reg,v])=>reg!==42||v.elbow_flex!==plan.steps[1].raw_target));
 assert.ok(bus.writes.every(([reg,v])=>reg!==42||v.shoulder_lift===undefined));
});
test('recovery never adopts sub-tolerance warning drift as its controller reference',async()=>{
 const {f,bus,plan}=await recoveryFixture();let inController=false,injected=false;
 f.ctx.enterRecoveryController=()=>{inController=true;};
 vm.runInContext('const originalRecoveryMove=BrowserFollower.prototype.moveTogether; BrowserFollower.prototype.moveTogether=function(...args){enterRecoveryController();return originalRecoveryMove.apply(this,args);};',f.ctx);
 const timer=f.ctx.setTimeout;f.ctx.setTimeout=(callback,ms)=>{if(ms===1000)bus.goals.elbow_flex+=4;return timer(callback,ms);};
 const positions=bus.positions;bus.positions=async()=>{if(inController&&!injected){injected=true;bus.goals.elbow_flex+=4;}return positions();};
 await assert.rejects(f.api.request('return-rest',{label:'A',token:plan.token,confirmed:true}),/starting pose|tolerance/i);
 assert.equal(injected,true);assert.ok(bus.writes.every(([reg,v])=>reg!==42||v.elbow_flex!==plan.steps[0].raw_target));
});

test('a saved joint subset still exposes small defaults for adding another joint',async()=>{
 const f=fixture();await ready(f);const state=await f.api.request('verification-status',{label:'A'});
 state.settings.joints=['elbow_flex'];state.settings.limits={elbow_flex:state.settings.limits.elbow_flex};
 await f.api.request('verification-save',{label:'A',settings:state.settings});
 const next=await f.api.request('verification-status',{label:'A'});
 assert.deepEqual(Array.from(next.settings.joints),['elbow_flex']);
 assert.ok(next.defaults.limits.wrist_flex);assert.equal(next.defaults.joints.length,6);
});


test('midpoint reference reads selected arm without changing goals, torque, rest or initial pose',async()=>{
 const f=fixture();await f.api.connectUSB('A','dual');await f.api.connectUSB('B','dual');f.writes.length=0;
 const before=await f.api.request('verification-status',{label:'A'});
 const r=await f.api.request('midpoint-reference',{label:'A'});
 assert.equal(r.label,'A');assert.equal(r.matched,false);assert.equal(r.joints.elbow_flex.target_raw,2047);assert.equal(r.joints.elbow_flex.actual_raw,2000);
 assert.equal(f.writes.length,0);const after=await f.api.request('verification-status',{label:'A'});
 assert.deepEqual(after.arm.preview_start,before.arm.preview_start);assert.equal(after.prerequisites.saved_rest,false);assert.equal(after.prerequisites.holding,false);
 await f.api.request('disconnect',{label:'A'});await assert.rejects(f.api.request('midpoint-reference',{label:'A'}),/connect/i);
 assert.equal((await f.api.request('midpoint-reference',{label:'B'})).label,'B');
});
test('midpoint reference rejects changed calibration and missing fresh motor read',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');const original=f.bus.calibration;
 f.bus.calibration=async()=>{const c=await original();c.elbow_flex.homing_offset=1;return c;};
 await assert.rejects(f.api.request('midpoint-reference',{label:'A'}),/changed/i);
 f.bus.calibration=original;f.bus.positions=async()=>{throw Error('motor missing');};
 await assert.rejects(f.api.request('midpoint-reference',{label:'A'}),/motor missing/);assert.equal(f.writes.length,0);
});
test('in-flight reference read serializes button actions and competing alignment reads',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');let resolvePose,calReads=0;const original=f.bus.calibration;
 f.bus.calibration=async()=>{calReads++;return original();};f.bus.positions=()=>new Promise(resolve=>{resolvePose=resolve;});
 const reference=f.api.request('midpoint-reference',{label:'A'});for(let i=0;i<20&&!resolvePose;i++)await Promise.resolve();assert.ok(resolvePose);
 const config=f.api.request('config-read',{label:'A'});await Promise.resolve();assert.equal(calReads,1);
 await assert.rejects(f.api.request('midpoint-reference',{label:'A'}),/busy/);
 resolvePose(Object.fromEntries(joints.map(j=>[j,2047])));assert.equal((await reference).matched,true);await config;assert.equal(calReads,2);assert.equal(f.writes.length,0);
});

for (const action of ['hold-pose','return-rest','verification-run']) test(`Stop cancels ${action} queued behind an alignment read before any torque or goal write`,async()=>{
 const f=fixture(),buses=simulate(f);let data={label:'A',confirmed:true};
 if(action==='hold-pose')await f.api.connectUSB('A','single');
 else await ready(f);
 const bus=buses[0];
 if(action==='return-rest'){
  bus.pose.elbow_flex=bus.goals.elbow_flex=2200;
  const p=await f.api.request('prepare-rest',{label:'A'});data.token=p.token;
 }
 if(action==='verification-run'){
  const p=await f.api.request('verification-prepare',{label:'A'});await f.api.request('verification-previewed',{label:'A',token:p.token});data.token=p.token;
 }
 bus.writes.length=0;
 const positions=bus.positions;let release;
 bus.positions=()=>new Promise(resolve=>{release=resolve;});
 const reference=f.api.request('midpoint-reference',{label:'A'});
 for(let i=0;i<100&&!release;i++)await Promise.resolve();assert.ok(release);
 const queued=f.api.request(action,data).then(value=>({value}),error=>({error}));
 await f.api.request('stop');bus.positions=positions;release({...bus.pose});await reference;
 const outcome=await queued;
 assert.ok(outcome.error,'queued command must be cancelled');assert.match(outcome.error.message,/stopped/i);assert.equal(bus.writes.length,0);
});

test('midpoint sample freshness begins before sequential motor reads, not after the last reply',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');let now=1000,release;f.ctx.Date={now:()=>now};
 f.bus.positions=()=>new Promise(resolve=>{release=resolve;});const reference=f.api.request('midpoint-reference',{label:'A'});
 for(let i=0;i<100&&!release;i++)await Promise.resolve();assert.ok(release);now=4000;
 release(Object.fromEntries(joints.map(j=>[j,2047])));const value=await reference;
 assert.equal(value.sampled_at,1000);assert.equal(now-value.sampled_at,3000);assert.equal(f.writes.length,0);
});
for(const action of ['deploy','move'])test(`Stop invalidates ${action} waiting behind an alignment read`,async()=>{
 const f=fixture();await f.api.connectUSB('A','single');let release;const positions=f.bus.positions;
 f.bus.positions=()=>new Promise(resolve=>{release=resolve;});const reference=f.api.request('midpoint-reference',{label:'A'});
 for(let i=0;i<100&&!release;i++)await Promise.resolve();assert.ok(release);
 const queued=f.api.request(action,{label:'A',preview_id:'id',plan_id:'id',index:0}).then(value=>({value}),error=>({error}));
 await f.api.request('stop');f.bus.positions=positions;release(Object.fromEntries(joints.map(j=>[j,2047])));await reference;
 const result=await queued;assert.match(result.error.message,/stopped/i);assert.equal(f.writes.length,0);
});

test('connection diagnoses measured range failure before closing USB, with exact raw bounds and no writes',async()=>{
 const f=fixture();let closed=0;f.bus.close=async()=>{closed++;};
 f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,j==='elbow_flex'?99:2000]));
 await assert.rejects(f.api.connectUSB('A','single'),error=>{
  assert.equal(error.code,'JOINT_OUT_OF_RANGE');assert.equal(error.range_fault.source,'current');assert.equal(error.range_fault.joint,'elbow_flex');assert.equal(error.range_fault.raw,99);assert.equal(error.range_fault.minimum_raw,100);assert.equal(error.range_fault.maximum_raw,4000);return true;
 });
 assert.equal(closed,1);assert.equal(f.writes.length,0);assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.connected,false);
});
test('connection distinguishes a corrupt saved rest from valid hardware and preserves the saved file',async()=>{
 const first=fixture();await first.api.connectUSB('A','single');await first.api.request('save-rest',{label:'A'});
 const stored=JSON.parse(first.storage.get('so101-web-studio:usb-setup:v1'));Object.values(stored.rests)[0].elbow_flex=99;
 const f=fixture({stored});let closed=0;f.bus.close=async()=>{closed++;};
 await assert.rejects(f.api.connectUSB('A','single'),error=>{assert.equal(error.range_fault.source,'saved_rest');assert.equal(error.range_fault.raw,99);assert.match(error.message,/saved rest.*current calibration/);return true;});
 assert.equal(closed,1);assert.equal(f.writes.length,0);assert.equal(Object.values(JSON.parse(f.storage.get('so101-web-studio:usb-setup:v1')).rests)[0].elbow_flex,99);
});
test('live midpoint disagreement inside calibrated travel is not a calibration range fault',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');const r=await f.api.request('midpoint-reference',{label:'A'});
 assert.equal(r.matched,false);assert.ok(r.unreached.length);assert.equal(r.range_fault,null);assert.equal(f.writes.length,0);
 f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,j==='elbow_flex'?99:2000]));
 await assert.rejects(f.api.request('midpoint-reference',{label:'A'}),error=>{assert.equal(error.range_fault.source,'current');return true;});
 const failed=await f.api.request('verification-status',{label:'A'});assert.equal(failed.arm.range_fault.raw,99);assert.equal(failed.arm.range_fault.joint,'elbow_flex');assert.equal(f.writes.length,0);
});
test('telemetry records a fresh measured range fault, then clears it only after a valid six-joint sample',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,j==='elbow_flex'?99:2000]));
 const bad=await f.api.request('telemetry');assert.equal(bad.live,false);assert.equal(bad.arms.A.range_fault.source,'current');assert.equal(bad.arms.A.range_fault.raw,99);
 f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,2000]));const good=await f.api.request('telemetry');assert.equal(good.live,true);assert.equal(good.arms.A.range_fault,null);assert.equal(f.writes.length,0);
});
for(const action of ['read-pose','save-rest','hold-pose'])test(`fresh out-of-range current read blocks ${action} without goal or torque writes`,async()=>{
 const f=fixture();await f.api.connectUSB('A','single');f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,j==='elbow_flex'?99:2000]));
 await assert.rejects(f.api.request(action,{label:'A',confirmed:true}),error=>{assert.equal(error.range_fault.source,'current');return true;});assert.equal(f.writes.length,0);
});

test('verification preparation classifies a fresh range fault before the generic rest tolerance check',async()=>{
 const f=fixture();await ready(f);f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,j==='elbow_flex'?99:2000]));
 await assert.rejects(f.api.request('verification-prepare',{label:'A'}),error=>{assert.equal(error.range_fault.source,'current');assert.equal(error.range_fault.raw,99);return true;});assert.equal(f.writes.length,0);
});
for(const badRead of [1,2])test(`rest recovery diagnoses out-of-range read ${badRead} without writing a new goal`,async()=>{
 const f=fixture(),buses=simulate(f);await ready(f);const bus=buses[0];bus.pose.elbow_flex=bus.goals.elbow_flex=2200;
 const p=await f.api.request('prepare-rest',{label:'A'});bus.writes.length=0;const positions=bus.positions;let reads=0;
 bus.positions=async()=>{const pose=await positions();if(++reads===badRead)pose.elbow_flex=99;return pose;};
 await assert.rejects(f.api.request('return-rest',{label:'A',token:p.token,confirmed:true}),error=>{assert.equal(error.range_fault.source,'current');assert.equal(error.range_fault.raw,99);return true;});assert.equal(bus.writes.length,0);
});

async function openReady(f,label='A') {
 await f.api.request('profile-save',{label,values:{id:'open-'+label,...Object.fromEntries(joints.map(j=>[j,'1']))}});
 const buses=simulate(f);f.ctx.Date={now:()=>f.ctx.performance.now()};
 await f.api.connectUSB(label,'dual');return buses;
}
test('open pose never writes new goals when torque is already on without a verified hold',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
 const read=bus.read;bus.read=async(id,reg,width)=>reg===40?[1]:read(id,reg,width);bus.writes.length=0;
 const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'failed');assert.match(result.report.error,/torque.*off/i);assert.equal(bus.writes.length,0);
});
test('prewrite torque-on or mixed state on open-pose-run and hold-pose does not latch tuningUnsafe and recovers after release-torque',async()=>{
 for(const mode of ['on','mixed']){
  const f=fixture(),buses=await openReady(f),bus=buses[0];
  const liveTorque=Object.fromEntries(joints.map((_,i)=>[i+1,mode==='mixed'&&i+1===3?0:1]));
  const read=bus.read,write=bus.write;
  bus.read=async(id,reg,width)=>reg===40?[liveTorque[id]]:read(id,reg,width);
  bus.write=async(reg,values)=>{await write(reg,values);if(reg===40)for(const [j,v] of Object.entries(values))liveTorque[joints.indexOf(j)+1]=v;};
  const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});bus.writes.length=0;
  const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});
  assert.equal(result.report.outcome,'failed',mode);assert.match(result.report.error,/torque.*off/i,mode);assert.equal(bus.writes.length,0,mode);
  assert.equal(result.arm.hold_unverified,true,mode);assert.equal(result.arm.torque_state,mode==='on'?'on':'unknown',mode);
  assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.unsafe,false,mode);
  await assert.rejects(f.api.request('open-pose-prepare',{label:'A'}),/release torque/i);
  await assert.rejects(f.api.request('hold-pose',{label:'A',confirmed:true}),/release torque/i);
  assert.equal(bus.writes.length,0,mode);
  const released=await f.api.request('release-torque',{label:'A',confirmed:true});
  assert.equal(released.torque_state,'off',mode);assert.equal(released.hold_unverified,false,mode);
  assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.unsafe,false,mode);
  const retry=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:retry.token});
  const done=await f.api.request('open-pose-run',{label:'A',token:retry.token,confirmed:true});
  assert.equal(done.report.outcome,'completed',mode);
 }
 for(const mode of ['on','mixed']){
  const f=fixture(),buses=await openReady(f),bus=buses[0];
  const liveTorque=Object.fromEntries(joints.map((_,i)=>[i+1,mode==='mixed'&&i+1===3?0:1]));
  const read=bus.read,write=bus.write;
  bus.read=async(id,reg,width)=>reg===40?[liveTorque[id]]:read(id,reg,width);
  bus.write=async(reg,values)=>{await write(reg,values);if(reg===40)for(const [j,v] of Object.entries(values))liveTorque[joints.indexOf(j)+1]=v;};
  bus.writes.length=0;
  await assert.rejects(f.api.request('hold-pose',{label:'A',confirmed:true}),/torque.*off/i);
  assert.equal(bus.writes.length,0,mode);
  const st=await f.api.request('verification-status',{label:'A'});
  assert.equal(st.arm.hold_unverified,true,mode);assert.equal(st.arm.torque_state,mode==='on'?'on':'unknown',mode);
  assert.equal(st.prerequisites.unsafe,false,mode);
  await assert.rejects(f.api.request('open-pose-prepare',{label:'A'}),/release torque/i);
  await assert.rejects(f.api.request('hold-pose',{label:'A',confirmed:true}),/release torque/i);
  assert.equal(bus.writes.length,0,mode);
  const released=await f.api.request('release-torque',{label:'A',confirmed:true});
  assert.equal(released.torque_state,'off',mode);assert.equal(released.hold_unverified,false,mode);
  assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.unsafe,false,mode);
  const held=await f.api.request('hold-pose',{label:'A',confirmed:true});
  assert.equal(held.holding,true,mode);assert.equal(held.hold_unverified,false,mode);
 }
});
test('bus read error or corrupt torque byte during prewrite requireTorqueOff still latches tuningUnsafe',async()=>{
 for(const mode of ['error','corrupt','short']){
  const f=fixture(),buses=await openReady(f),bus=buses[0],read=bus.read;
  bus.read=async(id,reg,width)=>{
   if(reg===40&&id===3){if(mode==='error')throw Error('torque read failed');return mode==='corrupt'?[2]:[];}
   return reg===40?[0]:read(id,reg,width);
  };
  bus.writes.length=0;
  await assert.rejects(f.api.request('hold-pose',{label:'A',confirmed:true}),mode==='error'?/torque read failed/i:/torque.*off/i);
  assert.equal(bus.writes.length,0,mode);
  const st=await f.api.request('verification-status',{label:'A'});
  assert.equal(st.arm.hold_unverified,true,mode);assert.equal(st.prerequisites.unsafe,true,mode);
 }
});
test('failed open reach retains stationary drift evidence through abort and final reads',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];
 const prepared=await f.api.request('open-pose-prepare',{label:'A'});
 await f.api.request('open-pose-previewed',{label:'A',token:prepared.token});
 const positions=bus.positions;let drifted=false;
 bus.positions=async()=>{
  const actual=await positions(),last=bus.writes.at(-1);
  if(!drifted&&last?.[0]===42&&Object.keys(last[1]).join()==='gripper'){
   drifted=true;actual.wrist_flex+=7;
  }
  return actual;
 };
 const value=await f.api.request('open-pose-run',{label:'A',token:prepared.token,confirmed:true});
 assert.equal(value.report.outcome,'failed');assert.match(value.report.error,/stationary.*reviewed intermediate pose.*wrist_flex.*measured.*expected.*tolerance/s);
 const firstGripper=prepared.plan.steps.findIndex(s=>s.joint==='gripper');
 assert.equal(value.report.steps.length,firstGripper+1);const failed=value.report.steps.at(-1);
 assert.equal(failed.snapshot.motion_failure.joints[0].joint,'wrist_flex');
 assert.equal(failed.snapshot.motion_failure.joints[0].reference,'reviewed_intermediate_pose');
 assert.equal(failed.snapshot.motion_trace.at(-1).actual_raw.wrist_flex,failed.expected_raw.wrist_flex+7);
 assert.equal(value.report.final_snapshot.motion_trace.at(-1).actual_raw.wrist_flex,failed.expected_raw.wrist_flex+7);
 assert.equal(value.report.final_pose.wrist_flex,failed.expected_raw.wrist_flex);
 const singleGoals=bus.writes.filter(([reg,values])=>reg===42&&Object.keys(values).length===1);
 assert.equal(singleGoals.length,firstGripper+2,'previously completed steps, one gripper target and measured abort hold');
 assert.ok(bus.writes.every(([reg])=>reg===40||reg===42));
});
test('open preparation and completed preview are read-only and require one explicit run confirmation',async()=>{
 const f=fixture(),buses=await openReady(f);const before=JSON.stringify([...f.storage]);
 const p=await f.api.request('open-pose-prepare',{label:'A'});assert.ok(p.token);assert.ok(p.plan.steps.length);assert.equal(buses[0].writes.length,0);assert.equal(JSON.stringify([...f.storage]),before);
 await assert.rejects(f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true}),/preview/i);assert.equal(buses[0].writes.length,0);
 const fresh=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:fresh.token});
 await assert.rejects(f.api.request('open-pose-run',{label:'A',token:fresh.token}),/confirm/i);assert.equal(buses[0].writes.length,0);
 await f.api.request('open-pose-cancel',{label:'A',token:fresh.token});await assert.rejects(f.api.request('open-pose-run',{label:'A',token:fresh.token,confirmed:true}),/preview/i);assert.equal(buses[0].writes.length,0);
});
test('open route holds and reaches only unreached joints, preserves rest and settings, and finishes with fresh feedback',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];bus.pose.wrist_roll=bus.goals.wrist_roll=2040;
 await f.api.request('save-rest',{label:'A'});const before=JSON.stringify([...f.storage]);
 const p=await f.api.request('open-pose-prepare',{label:'A'});assert.equal(p.plan.commanded_joints.includes('wrist_roll'),false);
 await f.api.request('open-pose-previewed',{label:'A',token:p.token});
 const value=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});
 assert.equal(value.report.outcome,'completed');assert.equal(value.report.comparison.matched,true);assert.equal(bus.pose.wrist_roll,2040);assert.equal(JSON.stringify([...f.storage]),before);
 const goalWrites=bus.writes.filter(([reg])=>reg===42);assert.equal(goalWrites[0][1].wrist_roll,2040,'holding writes only its actual starting goal');assert.ok(goalWrites.slice(1).every(([,targets])=>!Object.hasOwn(targets,'wrist_roll')));
 assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.saved_rest,true);
});
test('already aligned open preparation is a no-op without torque or target writes',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];for(const j of joints)bus.pose[j]=bus.goals[j]=2040;
 const p=await f.api.request('open-pose-prepare',{label:'A'});assert.equal(p.already_reached,true);assert.equal(p.token,null);assert.equal(p.plan.steps.length,0);assert.equal(bus.writes.length,0);assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.holding,false);
});
test('open run rejects fresh calibration, tuning, or pose changes after review before any writes',async()=>{
 for(const change of ['calibration','tuning','pose']){
  const f=fixture(),buses=await openReady(f),bus=buses[0];const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
  if(change==='pose')bus.pose.elbow_flex=bus.goals.elbow_flex=2050;
  if(change==='calibration'){const original=bus.calibration;bus.calibration=async()=>{const c=await original();c.elbow_flex.homing_offset=1;return c;};}
  if(change==='tuning'){const original=bus.read;bus.read=async(id,reg,width)=>reg===21?[24,32,0]:original(id,reg,width);}
  await assert.rejects(f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true}),/changed|moved|preview/i);assert.equal(bus.writes.length,0);
 }
});
test('open route reports each reviewed-start deviation before holding without issuing a write',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
 bus.goals.shoulder_lift+=8;bus.goals.gripper+=25;
 await assert.rejects(f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true}),error=>{
  assert.match(error.message,/before holding.*shoulder_lift.*measured.*reviewed.*tolerance/is);
  assert.match(error.message,/gripper.*%/is);assert.match(error.message,/Preview again/i);
  assert.equal(error.review_drift.phase,'before_holding');assert.deepEqual(Array.from(error.review_drift.joints,j=>j.joint),['shoulder_lift','gripper']);
  assert.equal(error.review_drift.joints[0].actual_raw,p.plan.start_raw.shoulder_lift+8);assert.equal(error.review_drift.joints[0].reviewed_raw,p.plan.start_raw.shoulder_lift);
  assert.equal(error.review_drift.joints[0].tolerance,0.5);assert.equal(error.review_drift.joints[1].unit,'%');return true;
 });assert.equal(bus.writes.length,0);
});
test('open route preserves decisive reviewed-start drift during holding countdown',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
 const timer=f.ctx.setTimeout;let injected=false;f.ctx.setTimeout=(cb,ms)=>{if(ms===500&&!injected){injected=true;bus.goals.shoulder_lift+=8;}return timer(cb,ms);};
 const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});
 assert.equal(result.report.outcome,'failed');assert.match(result.report.error,/holding countdown.*shoulder_lift.*measured.*reviewed.*tolerance/is);
 const drift=result.report.final_snapshot.motion_failure.review_drift;assert.equal(drift.phase,'holding_countdown');assert.equal(drift.joints[0].joint,'shoulder_lift');assert.equal(drift.joints[0].actual_raw,p.plan.start_raw.shoulder_lift+8);assert.equal(drift.joints[0].tolerance,0.5);
 assert.ok(!bus.writes.some(([reg,values])=>reg===42&&Object.keys(values).length===1),'no staged targets after drift');
});
test('open route preserves 0.5 degree start gate at the five/six tick boundary',async()=>{
 for(const ticks of [5,6]){
  const f=fixture(),buses=await openReady(f),bus=buses[0];const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
  bus.goals.shoulder_lift+=ticks;
  if(ticks===5){const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'completed');}
  else {await assert.rejects(f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true}),error=>{assert.equal(error.review_drift.joints[0].joint,'shoulder_lift');assert.ok(error.review_drift.joints[0].error>0.5);return true;});assert.equal(bus.writes.length,0);}
 }
});
test('drift during hold preparation reports its phase before any holding goal',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
 let torqueReads=0,injected=false;const read=bus.read,positions=bus.positions;
 bus.read=async(id,reg,width)=>{if(reg===40)torqueReads++;return read(id,reg,width);};
 bus.positions=async()=>{if(torqueReads>=6&&!injected){bus.goals.shoulder_lift+=8;injected=true;}return positions();};
 const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});
 assert.equal(result.report.outcome,'failed');assert.match(result.report.error,/while preparing hold.*shoulder_lift.*reviewed.*tolerance/is);
 assert.equal(result.report.final_snapshot.motion_failure.review_drift.phase,'preparing_hold');assert.equal(result.report.final_snapshot.motion_failure.review_drift.joints[0].actual_raw,p.plan.start_raw.shoulder_lift+8);
 assert.equal(bus.writes.length,0);
});
test('Stop during pending open preparation cannot create a usable offer',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const positions=bus.positions;let release;
 bus.positions=()=>new Promise(resolve=>{release=resolve;});const prepare=f.api.request('open-pose-prepare',{label:'A'});
 for(let i=0;i<100&&!release;i++)await Promise.resolve();assert.ok(release);await f.api.request('stop');bus.positions=positions;release({...bus.pose});
 await assert.rejects(prepare,/stopped/i);await assert.rejects(f.api.request('open-pose-previewed',{label:'A',token:'id'}),/preview/i);assert.equal(bus.writes.length,0);
});
test('cancelling pending open preparation invalidates its future offer',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const positions=bus.positions;let release;
 bus.positions=()=>new Promise(resolve=>{release=resolve;});const prepare=f.api.request('open-pose-prepare',{label:'A'});
 for(let i=0;i<100&&!release;i++)await Promise.resolve();await f.api.request('open-pose-cancel',{label:'A'});bus.positions=positions;release({...bus.pose});
 await assert.rejects(prepare,/cancelled/i);assert.equal(bus.writes.length,0);
});
test('open reference outside a valid imported range is classified as reference, without changing current fault or limits',async()=>{
 const f=fixture();await f.api.request('profile-save',{label:'A',values:{...Object.fromEntries(joints.map(j=>[j,'1']))}});
 f.config.calibration.elbow_flex.range_min=2100;f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,2200]));
 await f.api.connectUSB('A','single');
 await assert.rejects(f.api.request('open-pose-prepare',{label:'A'}),error=>{assert.equal(error.range_fault.source,'reference');assert.equal(error.range_fault.raw,2047);return true;});
 assert.equal((await f.api.request('verification-status',{label:'A'})).arm.range_fault,null);assert.equal(f.writes.length,0);
});
test('open reach blocks invalid direction settings and zero motor output rather than applying settings',async()=>{
 const f=fixture();await f.api.request('profile-save',{label:'A',values:{elbow_flex:'invalid'}});await f.api.connectUSB('A','single');await assert.rejects(f.api.request('open-pose-prepare',{label:'A'}),/directions/i);assert.equal(f.writes.length,0);
 const g=fixture(),buses=await openReady(g),bus=buses[0],read=bus.read;
 bus.read=async(id,reg,width)=>reg===48?[0,0]:read(id,reg,width);
 await assert.rejects(g.api.request('open-pose-prepare',{label:'A'}),/zero.*Open Motor tuning and arm profile/i);assert.equal(bus.writes.length,0);
});
test('Stop cancels open run queued behind alignment before hold or target writes',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
 const positions=bus.positions;let release;bus.positions=()=>new Promise(resolve=>{release=resolve;});const alignment=f.api.request('midpoint-reference',{label:'A'});
 for(let i=0;i<100&&!release;i++)await Promise.resolve();const queued=f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true}).then(v=>({v}),error=>({error}));
 await f.api.request('stop');bus.positions=positions;release({...bus.pose});await alignment;const result=await queued;assert.match(result.error.message,/stopped|cancelled/i);assert.equal(bus.writes.length,0);
});
test('Stop during hold fresh prewrite validation prevents the first holding goal and torque enable',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
 const positions=bus.positions;let reads=0;bus.positions=async()=>{const pose=await positions();if(++reads===3)await f.api.request('stop');return pose;};
 const value=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(value.report.outcome,'stopped');assert.equal(bus.writes.length,0);
});
test('holding countdown is cached, carries a five-second deadline, and Stop prevents all staged targets',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
 const timer=f.ctx.setTimeout;let warning;
 f.ctx.setTimeout=(callback,ms)=>{if(ms===500){const status=f.api.request('open-pose-status',{label:'A'});status.then(s=>{warning=s.warning;});f.api.request('stop');}return timer(callback,ms);};
 const value=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(value.report.outcome,'stopped');assert.equal(warning.holding,true);assert.equal(warning.delay_ms,5000);assert.ok(Number.isFinite(warning.deadline_ms));assert.equal(warning.joint,undefined);
 const goalWrites=bus.writes.filter(([reg])=>reg===42);assert.equal(goalWrites.length,1);assert.equal(Object.keys(goalWrites[0][1]).length,6);assert.ok(bus.writes.every(([reg])=>reg===40||reg===42));
});
test('an initially aligned motor leaving the midpoint band after preview rejects the route before holding',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];bus.pose.wrist_roll=bus.goals.wrist_roll=2028;
 const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});bus.pose.wrist_roll=bus.goals.wrist_roll=2027;
 await assert.rejects(f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true}),/initially aligned/i);assert.equal(bus.writes.length,0);
});
for(const action of ['stop','open-pose-cancel'])test(`open preparation waiting for an earlier telemetry scan cannot rearm after ${action}`,async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];const positions=bus.positions;let release;
 bus.positions=()=>new Promise(resolve=>{release=resolve;});const telemetry=f.api.request('telemetry');for(let i=0;i<100&&!release;i++)await Promise.resolve();assert.ok(release);
 const prepare=f.api.request('open-pose-prepare',{label:'A'});await Promise.resolve();await f.api.request(action,{label:'A'});
 bus.positions=positions;release({...bus.pose});await telemetry;await assert.rejects(prepare,/stopped|cancelled/i);
 await assert.rejects(f.api.request('open-pose-previewed',{label:'A',token:'id'}),/preview/i);assert.equal(bus.writes.length,0);
});
test('already aligned preparation remains read-only even when motor output is zero',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];for(const j of joints)bus.pose[j]=bus.goals[j]=2040;const read=bus.read;
 bus.read=async(id,reg,width)=>reg===48?[0,0]:read(id,reg,width);
 const p=await f.api.request('open-pose-prepare',{label:'A'});assert.equal(p.already_reached,true);assert.equal(p.token,null);assert.equal(bus.writes.length,0);
});
test('cancelled open preparation preserves an existing program deployment preview',async()=>{
 const f=fixture();await openReady(f);
 f.ctx.hostedPython={parse:async()=>({schema:'so101-tabletop-route-v2',coordinates:'lerobot',steps:[{follower:'A',joint:'wrist_roll',position_deg:0}]})};f.ctx.routeActions=step=>step.actions??[step];
 const existing=await f.api.request('compile',{label:'A',mode:'single',source:programSource});
 const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-cancel',{label:'A',token:p.token});
 const deployment=await f.api.request('deploy',{preview_id:existing.preview_id});assert.ok(deployment.plan_id||deployment.id);assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.holding,false);
 await f.api.request('discard');const again=await f.api.request('compile',{label:'A',mode:'single',source:programSource});
 const next=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:next.token});await f.api.request('open-pose-run',{label:'A',token:next.token,confirmed:true});
 await assert.rejects(f.api.request('deploy',{preview_id:again.preview_id}),/preview/i);
});
test('existing hold rejects stale or unreadable goal registers before any route write',async()=>{
 for(const mode of ['stale','short','error']){
  const f=fixture(),buses=await openReady(f),bus=buses[0];await f.api.request('hold-pose',{label:'A',confirmed:true});bus.writes.length=0;
  const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});const read=bus.read;
  bus.read=async(id,reg,width)=>{if(reg===42&&id===2){if(mode==='error')throw Error('USB lost');if(mode==='short')return [0];const v=p.plan.start_raw.shoulder_lift+9;return [v&255,v>>8];}return read(id,reg,width);};
  const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'failed',mode);assert.match(result.report.error,/support.*release.*preview/i,mode);assert.equal(bus.writes.length,0,mode);assert.equal(result.arm.holding,false,mode);assert.equal(result.arm.hold_unverified,true,mode);
 }
});
test('existing hold goal check preserves five/six tick tolerance boundary',async()=>{
 for(const ticks of [5,6]){
  const f=fixture(),buses=await openReady(f),bus=buses[0];await f.api.request('hold-pose',{label:'A',confirmed:true});bus.writes.length=0;
  const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});let injected=false;const read=bus.read;
  bus.read=async(id,reg,width)=>{if(reg===42&&id===2&&!injected){injected=true;const v=p.plan.start_raw.shoulder_lift+ticks;return [v&255,v>>8];}return read(id,reg,width);};
  const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});
  if(ticks===5)assert.equal(result.report.outcome,'completed');else {assert.equal(result.report.outcome,'failed');assert.match(result.report.error,/shoulder_lift.*ticks.*current.*reviewed.*0.50/i);assert.equal(bus.writes.length,0);}
 }
});
test('existing hold with goals matching current reviewed pose allows route',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];await f.api.request('hold-pose',{label:'A',confirmed:true});bus.writes.length=0;
 const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});let goalReads=0;const read=bus.read;bus.read=async(id,reg,width)=>{if(reg===42)goalReads++;return read(id,reg,width);};
 const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'completed');assert.ok(goalReads>=6);
});
test('existing hold rejects lost or unreadable torque on its final scan without writes',async()=>{
 for(const mode of ['off','short','error']){
  const f=fixture(),buses=await openReady(f),bus=buses[0];await f.api.request('hold-pose',{label:'A',confirmed:true});bus.writes.length=0;
  const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});let torqueReads=0;const read=bus.read;
  bus.read=async(id,reg,width)=>{if(reg===40&&++torqueReads>6&&id===3){if(mode==='error')throw Error('USB lost');return mode==='short'?[]:[0];}return read(id,reg,width);};
  const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'failed',mode);assert.equal(result.arm.torque_state,'unknown',mode);assert.equal(result.arm.hold_unverified,true,mode);assert.equal(bus.writes.length,0,mode);assert.match(result.report.error,/torque|hold/i,mode);
 }
});
test('Stop during final hold torque scan sends no targets',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];await f.api.request('hold-pose',{label:'A',confirmed:true});bus.writes.length=0;
 const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});let torqueReads=0;const read=bus.read;
 bus.read=async(id,reg,width)=>{if(reg===40&&++torqueReads>6&&id===3)await f.api.request('stop');return read(id,reg,width);};
 const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'stopped');assert.equal(result.arm.torque_state,'unknown');assert.equal(result.arm.hold_unverified,true);assert.equal(bus.writes.length,0);
});
test('Stop during existing hold goal scan sends no targets',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];await f.api.request('hold-pose',{label:'A',confirmed:true});bus.writes.length=0;
 const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});const read=bus.read;
 bus.read=async(id,reg,width)=>{if(reg===42&&id===3)await f.api.request('stop');return read(id,reg,width);};
 const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(result.report.outcome,'stopped');assert.equal(bus.writes.length,0);
});
test('a previously cached hold is rechecked and restored after actual servo torque resets off',async()=>{
 const f=fixture(),buses=await openReady(f),bus=buses[0];await f.api.request('hold-pose',{label:'A',confirmed:true});bus.writes.length=0;
 const p=await f.api.request('open-pose-prepare',{label:'A'});await f.api.request('open-pose-previewed',{label:'A',token:p.token});
 let powered=false,torqueReads=0;const read=bus.read,write=bus.write;
 bus.read=async(id,reg,width)=>{if(reg===40){torqueReads++;return [powered?1:0];}return read(id,reg,width);};
 bus.write=async(reg,values)=>{if(reg===40)powered=true;return write(reg,values);};
 const value=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});assert.equal(value.report.outcome,'completed');assert.equal(value.running,false);assert.ok(torqueReads>=12);assert.ok(bus.writes.some(([reg])=>reg===40));assert.equal(value.arm.holding,true);
});

test('standard blank direction defaults permit read-only open preparation and guarded reach without writing profile signs',async()=>{
 const f=fixture(),buses=simulate(f);f.ctx.Date={now:()=>f.ctx.performance.now()};await f.api.connectUSB('A','single');const before=JSON.stringify([...f.storage]);
 const p=await f.api.request('open-pose-prepare',{label:'A'});assert.ok(p.token);assert.equal(buses[0].writes.length,0);assert.equal(JSON.stringify([...f.storage]),before);
 await f.api.request('open-pose-previewed',{label:'A',token:p.token});const result=await f.api.request('open-pose-run',{label:'A',token:p.token,confirmed:true});
 assert.equal(result.report.outcome,'completed');assert.equal(result.report.comparison.matched,true);assert.equal(JSON.stringify([...f.storage]),before);
});

test('release torque requires explicit confirmation and verifies all six off without changing goals, rest or settings',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');await f.api.request('hold-pose',{label:'A',confirmed:true});await f.api.request('save-rest',{label:'A'});f.writes.length=0;
 const stored=JSON.stringify([...f.storage]),goals=JSON.stringify(f.bus.goals),cal=JSON.stringify(f.config.calibration);let reads=0;const read=f.bus.read;
 f.bus.read=async(id,reg,width)=>{if(reg===40)reads++;return read(id,reg,width);};
 await assert.rejects(f.api.request('release-torque',{label:'A'}),/confirm/i);assert.equal(f.writes.length,0);
 const value=await f.api.request('release-torque',{label:'A',confirmed:true});
 assert.equal(value.torque_released,true);assert.equal(value.torque_state,'off');assert.equal(value.holding,false);assert.equal(value.hold_unverified,false);assert.equal(reads,6);
 assert.equal(f.writes.length,1);assert.equal(f.writes[0][0],40);assert.deepEqual(Object.values(f.writes[0][1]),[0,0,0,0,0,0]);assert.equal(JSON.stringify(f.bus.goals),goals);assert.equal(JSON.stringify(f.config.calibration),cal);assert.equal(JSON.stringify([...f.storage]),stored);
 const cached=(await f.api.request('verification-status',{label:'A'})).arm;assert.equal(cached.torque_released,true);assert.equal(cached.torque_state,'off');
 await f.api.request('hold-pose',{label:'A',confirmed:true});const held=(await f.api.request('verification-status',{label:'A'})).arm;assert.equal(held.torque_released,false);assert.equal(held.torque_state,'on');
});
test('partial torque-off verification reports unknown and never rolls torque back on',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');await f.api.request('hold-pose',{label:'A',confirmed:true});f.writes.length=0;const read=f.bus.read;
 f.bus.read=async(id,reg,width)=>reg===40&&id===3?[1]:read(id,reg,width);
 await assert.rejects(f.api.request('release-torque',{label:'A',confirmed:true}),error=>{
  assert.equal(error.arm.torque_released,false);assert.equal(error.arm.torque_state,'unknown');assert.equal(error.arm.holding,false);assert.equal(error.arm.hold_unverified,true);return true;
 });
 assert.equal(f.writes.length,1);assert.equal(f.writes[0][0],40);assert.ok(Object.values(f.writes[0][1]).every(v=>v===0));assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.unsafe,true);
 await assert.rejects(f.api.request('hold-pose',{label:'A',confirmed:true}),/unsafe|hold/i);
 f.bus.read=read;f.writes.length=0;const retry=await f.api.request('release-torque',{label:'A',confirmed:true});assert.equal(retry.torque_state,'off');assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.unsafe,true);assert.equal(f.writes.length,1);
});
test('post-release position-read failure or hard-range fault does not undo verified torque-off truth',async()=>{
 for(const mode of ['missing','range']){
  const f=fixture();await f.api.connectUSB('A','single');await f.api.request('hold-pose',{label:'A',confirmed:true});f.writes.length=0;
  f.bus.positions=async()=>{if(mode==='missing')throw Error('encoder read unavailable');return Object.fromEntries(joints.map(j=>[j,j==='elbow_flex'?99:2000]));};
  const value=await f.api.request('release-torque',{label:'A',confirmed:true});assert.equal(value.torque_state,'off');assert.equal(value.torque_released,true);assert.match(value.pose_read_error,/unavailable|outside/i);if(mode==='range')assert.equal(value.range_fault.source,'current');assert.equal(f.writes.length,1);
  f.bus.positions=async()=>Object.fromEntries(joints.map(j=>[j,2000]));const fresh=await f.api.request('read-pose',{label:'A'});assert.equal(fresh.pose_read_error,undefined);assert.equal(fresh.torque_state,'off');assert.equal(fresh.range_fault,null);
 }
});
test('Stop while release waits behind a read prevents the torque-off write',async()=>{
 for(const source of ['midpoint-reference','telemetry']){
  const f=fixture();await f.api.connectUSB('A','single');await f.api.request('hold-pose',{label:'A',confirmed:true});f.writes.length=0;
  const positions=f.bus.positions;let release;f.bus.positions=()=>new Promise(resolve=>{release=resolve;});const reading=f.api.request(source,{label:'A'});
  for(let i=0;i<100&&!release;i++)await Promise.resolve();assert.ok(release);
  const queued=f.api.request('release-torque',{label:'A',confirmed:true}).then(value=>({value}),error=>({error}));await Promise.resolve();await f.api.request('stop');f.bus.positions=positions;release(Object.fromEntries(joints.map(j=>[j,2000])));await reading;
  const result=await queued;assert.match(result.error.message,/stopped/i);assert.equal(f.writes.length,0);
 }
});
test('Stop after the release packet does not prevent completing truthful all-off readback',async()=>{
 const f=fixture();await f.api.connectUSB('A','single');await f.api.request('hold-pose',{label:'A',confirmed:true});f.writes.length=0;
 const write=f.bus.write,read=f.bus.read;let reads=0;f.bus.write=async(...args)=>{await write(...args);if(args[0]===40)await f.api.request('stop');};f.bus.read=async(id,reg,width)=>{if(reg===40)reads++;return read(id,reg,width);};
 const value=await f.api.request('release-torque',{label:'A',confirmed:true});assert.equal(value.torque_state,'off');assert.equal(value.torque_released,true);assert.equal(reads,6);assert.equal(f.writes.length,1);
});
