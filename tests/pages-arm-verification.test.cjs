const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const joints=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
function fixture(){
 const cal=Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:100,range_max:4000}]));
 const config={schema_version:1,robot_model:'so101_follower',calibration:cal,motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}])),directions:Object.fromEntries(joints.map(j=>[j,-1])),rest_raw:Object.fromEntries(joints.map(j=>[j,1700]))};
 const writes=[];const storage=new Map();
 const bus={async calibration(){return structuredClone(cal);},async positions(){return Object.fromEntries(joints.map(j=>[j,2000]));},async read(id,reg,width){if(reg===21)return [16,32,0];if(reg===16||reg===48)return [232,3];if(reg===55)return [1];if(reg===40)return [bus.torque??0];if(reg===42){const v=bus.goals?.[joints[id-1]]??2000;return [v&255,v>>8];}return [0];},async write(...args){writes.push(args);if(args[0]===40)bus.torque=Object.values(args[1])[0];if(args[0]===42)bus.goals={...bus.goals,...args[1]};},async close(){}};
 const port={connected:true,getInfo:()=>({usbVendorId:1})};
 const ctx=vm.createContext({JOINTS:Object.fromEntries(joints.map(j=>[j,j])),LIMITS:Object.fromEntries(joints.map(j=>[j,j==='gripper'?[0,100]:[-180,180]])),navigator:{serial:{requestPort:async()=>port}},localStorage:{getItem:k=>storage.get(k),setItem:(k,v)=>storage.set(k,v)},performance:{now:()=>0},setTimeout,crypto:{randomUUID:()=> 'id'}});
 for(const file of ['pages-serial.js','arm-config.js','arm-verification.js','pages-arm.js'])vm.runInContext(fs.readFileSync(__dirname+'/../'+file,'utf8'),ctx);
 ctx.bus=bus;vm.runInContext('ServoSerial.open=async()=>bus;this.arm=hostedArm;',ctx);
 return {api:ctx.arm,config,writes,ctx,bus,storage};
}

async function ready(f,label='A') {
 await f.api.connectUSB(label,'dual'); await f.api.request('hold-pose',{label,confirmed:true}); await f.api.request('save-rest',{label});f.writes.length=0;
 return f.api.request('verification-save',{label,name:'Bench '+label});
}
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
 f.ctx.document={createElement:node};f.ctx.SO101_MODEL={};const frames=[];f.ctx.createViewer=()=>pose=>frames.push(pose);f.ctx.confirmAction=async()=>true;f.ctx.clearTimeout=()=>{};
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
