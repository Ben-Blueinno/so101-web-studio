const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const joints=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
function fixture(real=false,initial){
 const cal=Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:j==='gripper'?0:100,range_max:4000}]));
 const writes=[],reads=[],storage=new Map(); let now=0, torque=0, pose=Object.fromEntries(joints.map(j=>[j,2000])), failStorage=false, onPositionRead, lockHook;
 const bus={async calibration(){return structuredClone(cal)},async positions(){reads.push('pose');return {...pose}},async read(id,reg){reads.push([id,reg]);if(reg===56){if(onPositionRead)onPositionRead(); const n=pose[joints[id-1]]; return Number.isInteger(n)?[n&255,n>>8,0,0,0,0,0,0,0,0,0,0,0,0,0]:[];}if(reg===21)return [16,32,0];if(reg===16||reg===48)return [232,3];if(reg===55)return [1];return [torque]},async write(...args){writes.push(args)},async close(){}};
 if(initial)storage.set('so101-web-studio:usb-setup:v1',initial);
 const port={connected:true,getInfo:()=>({usbVendorId:1})};
 bus.port=port;
 const ctx=vm.createContext({JOINTS:Object.fromEntries(joints.map(j=>[j,j])),LIMITS:Object.fromEntries(joints.map(j=>[j,j==='gripper'?[0,100]:[-180,180]])),navigator:{serial:{requestPort:async()=>port},locks:{request:async(k,fn)=>{if(lockHook)lockHook(k);return fn()}}},localStorage:{getItem:k=>storage.get(k),setItem:(k,v)=>{if(failStorage)throw Error('quota');storage.set(k,v)}},hostedPython:{exportFunction:async(_source,configurations)=>JSON.stringify(configurations)},performance:{now:()=>now},setTimeout:(fn,ms)=>{now+=ms;fn()},crypto:{randomUUID:()=> 'id'}});
 require('./bench-usb-harness.cjs').loadBench(ctx,{matched:true});
 if (real) vm.runInContext(fs.readFileSync(__dirname+'/../bench-map.js','utf8'),ctx);
 else Object.assign(ctx,{BENCH_MAP_MARKER:{id:'gripper-fixed-v1',link:'gripper_link',local_xyz_m:[-.0104,-.000217934,-.104650294]},benchMapPoint:(g,r)=>[r.shoulder_pan/10000,r.shoulder_lift/10000,r.elbow_flex/10000],fitBenchMap:()=>({normal:[0,0,1],offset_m:0}),checkBenchMapPoint:()=>0,validateBenchMap:r=>structuredClone(r)});
 for(const f of ['pages-serial.js','arm-config.js','pages-arm.js'])vm.runInContext(fs.readFileSync(__dirname+'/../'+f,'utf8'),ctx);
 ctx.bus=bus;vm.runInContext('ServoSerial.open=async()=>bus;this.arm=hostedArm;',ctx);
 return {api:ctx.arm,ctx,reads,writes,storage,port,cal,setTorque:x=>torque=x,setPose:x=>pose=x,fail:()=>failStorage=true,onPositionRead:fn=>onPositionRead=fn,onLock:fn=>lockHook=fn,disableLocks:()=>delete ctx.navigator.locks};
}
async function connected(){const f=fixture();await f.api.request('profile-save',{label:'A',values:{id:'arm-a'}});await f.api.connectUSB('A','single');f.reads.length=0;return f}
const request=(f,index=0)=>f.api.request('bench-map-capture',{label:'A',index,contact_confirmed:true,mount_label:'desk'});
test('capture performs fresh torque checks and three complete scans without writes',async()=>{
 const f=await connected(),r=await request(f);assert.equal(f.reads.filter(x=>Array.isArray(x)&&x[1]===40).length,12);assert.equal(f.reads.filter(x=>Array.isArray(x)&&x[1]===56).length,18);assert.equal(f.writes.length,0);assert.equal(r.draft.contacts[0].scans.length,3);assert.ok(r.draft.contacts[0].scans[2].at_ms-r.draft.contacts[0].scans[0].at_ms>=1000);
});
test('capture rejects torque on, missing confirmation and incomplete positions',async()=>{
 const f=await connected();await assert.rejects(f.api.request('bench-map-capture',{label:'A',index:0}),/confirm/i);f.setTorque(1);await assert.rejects(request(f),/torque/i);f.setTorque(0);f.setPose({});await assert.rejects(request(f),/complete|invalid/i);assert.equal(f.writes.length,0);
});
test('cancel and retake only affect the selected transient draft',async()=>{
 const f=await connected();await request(f);let r=await f.api.request('bench-map-retake',{label:'A',index:0});assert.equal(r.draft.contacts[0],null);await request(f);r=await f.api.request('bench-map-cancel',{label:'A'});assert.equal(r.draft,null);assert.equal(f.writes.length,0);
});
test('save requires review and a storage failure preserves the saved estimate',async()=>{
 const f=await connected();for(let i=0;i<3;i++)await request(f,i);await assert.rejects(f.api.request('bench-map-save',{label:'A'}),/review/i);let saved=await f.api.request('bench-map-save',{label:'A',reviewed:true});assert.equal(saved.record.status,'estimate_unverified');const previous=JSON.stringify(saved.record);for(let i=0;i<3;i++)await request(f,i);f.fail();await assert.rejects(f.api.request('bench-map-save',{label:'A',reviewed:true}),/quota/i);saved=await f.api.request('bench-map-status',{label:'A'});assert.equal(JSON.stringify(saved.record),previous);assert.equal(f.writes.length,0);
});
test('imported estimate requires replacement confirmation',async()=>{
 const f=await connected();for(let i=0;i<3;i++)await request(f,i);const saved=await f.api.request('bench-map-save',{label:'A',reviewed:true});await f.api.request('disconnect',{label:'A'});
 const config={schema_version:1,robot_model:'so101_follower',calibration:saved.record.identity.calibration,motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}])),bench_map:saved.record};
 await assert.rejects(f.api.request('config-import',{bundle:{schema_version:1,arms:{A:config}}}),/replace/i);
});

test('Stop during an individual servo read prevents further reads and acceptance',async()=>{
 const f=await connected();f.onPositionRead(()=>f.api.request('stop'));await assert.rejects(request(f),/stopped/i);assert.equal(f.reads.filter(x=>Array.isArray(x)&&x[1]===56).length,1);assert.equal((await f.api.request('bench-map-status',{label:'A'})).draft,null);assert.equal(f.writes.length,0);
});

test('accepts exactly half a gripper percentage point and rejects the next tick',async()=>{
 const f=await connected();let reads=0;f.onPositionRead(()=>{if(++reads===7)f.setPose(Object.fromEntries(joints.map(j=>[j,j==='gripper'?2020:2000])))});let result=await request(f);assert.equal(result.draft.contacts[0].raw_median.gripper,2020);reads=0;f.setPose(Object.fromEntries(joints.map(j=>[j,2000])));f.onPositionRead(()=>{if(++reads===7)f.setPose(Object.fromEntries(joints.map(j=>[j,j==='gripper'?2021:2000])))});await assert.rejects(request(f,1),/moved/i);assert.equal((await f.api.request('bench-map-status',{label:'A'})).draft.contacts[1],null);assert.equal(f.writes.length,0);
});
test('rejects a torque change after the final scan',async()=>{
 const f=await connected();let reads=0;f.onPositionRead(()=>{if(++reads===18)f.setTorque(1)});await assert.rejects(request(f),/torque/i);assert.equal((await f.api.request('bench-map-status',{label:'A'})).draft,null);
});
test('cancel during a servo read interrupts capture and discards draft',async()=>{
 const f=await connected();f.onPositionRead(()=>f.api.request('bench-map-cancel',{label:'A'}));await assert.rejects(request(f),/cancel/i);assert.equal((await f.api.request('bench-map-status',{label:'A'})).draft,null);
});
test('disconnect while reading invalidates sample even if USB read succeeds',async()=>{
 const f=await connected();f.onPositionRead(()=>f.port.connected=false);await assert.rejects(request(f),/disconnect/i);assert.equal((await f.api.request('bench-map-status',{label:'A'})).draft,null);
});

test('real geometry capture saves, validates and exports an unverified estimate',async()=>{
 const f=fixture(true);await f.api.request('profile-save',{label:'A',values:{id:'arm-a'}});await f.api.connectUSB('A','single');
 for(const [index,pan] of [1200,2000,2800].entries()){f.setPose(Object.fromEntries(joints.map(j=>[j,j==='shoulder_pan'?pan:2000])));await request(f,index)}
 const result=await f.api.request('bench-map-save',{label:'A',reviewed:true});assert.equal(result.record.status,'estimate_unverified');assert.equal(result.stale,false);assert.equal(result.review_required,false);assert.equal(result.record.contacts.length,3);assert.equal((await f.api.request('export-configurations')).configurations.A.bench_map.arm,'A');assert.equal(f.writes.length,0);
});
test('import rejects contact coordinates that do not match the stored raw scans',async()=>{
 const f=fixture(true);await f.api.request('profile-save',{label:'A',values:{id:'arm-a'}});await f.api.connectUSB('A','single');
 for(const [index,pan] of [1200,2000,2800].entries()){f.setPose(Object.fromEntries(joints.map(j=>[j,j==='shoulder_pan'?pan:2000])));await request(f,index)}
 await f.api.request('bench-map-save',{label:'A',reviewed:true});const c=(await f.api.request('export-configurations')).configurations.A;await f.api.request('disconnect',{label:'A'});c.bench_map.contacts[0].point_m[0]+=.1;
 await assert.rejects(f.api.request('config-import',{bundle:{schema_version:1,arms:{A:c}},replace:true}),/point|coordinates/i);
});

test('a competing profile update under the storage lock cannot be overwritten',async()=>{
 const f=await connected();for(let i=0;i<3;i++)await request(f,i);
 f.onLock(key=>{const setup=JSON.parse(f.storage.get(key));setup.profiles.A.id='another-arm';f.storage.set(key,JSON.stringify(setup))});
 await assert.rejects(f.api.request('bench-map-save',{label:'A',reviewed:true}),/changed/i);const stored=JSON.parse([...f.storage.values()][0]);assert.equal(stored.profiles.A.id,'another-arm');assert.equal(stored.bench_maps?.A,undefined);assert.notEqual((await f.api.request('bench-map-status',{label:'A'})).draft,null);
});
test('saving requires document locks and does not write to storage without them',async()=>{
 const f=await connected();for(let i=0;i<3;i++)await request(f,i);const before=[...f.storage.values()][0];f.disableLocks();await assert.rejects(f.api.request('bench-map-save',{label:'A',reviewed:true}),/coordination/i);assert.equal([...f.storage.values()][0],before);
});
test('explicit direction profile changes make a saved estimate stale without claiming physical verification',async()=>{
 const f=fixture(true);await f.api.request('profile-save',{label:'A',values:{id:'arm-a'}});await f.api.connectUSB('A','single');
 for(const [index,pan] of [1200,2000,2800].entries()){f.setPose(Object.fromEntries(joints.map(j=>[j,j==='shoulder_pan'?pan:2000])));await request(f,index)}
 const saved=await f.api.request('bench-map-save',{label:'A',reviewed:true});assert.ok(Object.values(saved.record.identity.direction_verified).every(v=>v===false));await f.api.request('disconnect',{label:'A'});
 await f.api.request('profile-save',{label:'A',values:{id:'arm-a',shoulder_pan:'1'}});await f.api.connectUSB('A','single');const status=await f.api.request('bench-map-status',{label:'A'});assert.equal(status.stale,true);
});
test('changing the arm profile id makes its saved estimate stale',async()=>{
 const f=fixture(true);await f.api.request('profile-save',{label:'A',values:{id:'arm-a'}});await f.api.connectUSB('A','single');
 for(const [index,pan] of [1200,2000,2800].entries()){f.setPose(Object.fromEntries(joints.map(j=>[j,j==='shoulder_pan'?pan:2000])));await request(f,index)}
 await f.api.request('bench-map-save',{label:'A',reviewed:true});await f.api.request('disconnect',{label:'A'});await f.api.request('profile-save',{label:'A',values:{id:'arm-b'}});await f.api.connectUSB('A','single');const status=await f.api.request('bench-map-status',{label:'A'});assert.equal(status.stale,true);assert.equal(status.review_required,true);
});
test('a different jaw opening is rejected across contacts and the optional check',async()=>{
 const f=await connected();await request(f,0);f.setPose(Object.fromEntries(joints.map(j=>[j,j==='gripper'?2021:2000])));
 await assert.rejects(request(f,1),/jaw/i);await assert.rejects(request(f,3),/jaw/i);const status=await f.api.request('bench-map-status',{label:'A'});assert.equal(status.draft.contacts[1],null);assert.equal(status.draft.check,null);assert.equal(f.writes.length,0);
});
test('import rejects inconsistent jaw openings even when individual samples are stable',async()=>{
 const f=fixture(true);await f.api.request('profile-save',{label:'A',values:{id:'arm-a'}});await f.api.connectUSB('A','single');
 for(const [index,pan] of [1200,2000,2800].entries()){f.setPose(Object.fromEntries(joints.map(j=>[j,j==='shoulder_pan'?pan:2000])));await request(f,index)}
 await f.api.request('bench-map-save',{label:'A',reviewed:true});const c=(await f.api.request('export-configurations')).configurations.A;await f.api.request('disconnect',{label:'A'});
 // Recompute the tampered point so this exercises jaw consistency rather than FK mismatch.
 const src=fs.readFileSync(__dirname+'/../bench-map.js','utf8'),ctx=vm.createContext({...require('./bench-usb-harness.cjs').pure});vm.runInContext(src+'\nthis.mapPoint=benchMapPoint;',ctx);const p=require('./bench-usb-harness.cjs').pure;
 const point=c.bench_map.contacts[1];for(const scan of point.scans)scan.raw.gripper=2021;point.raw_median.gripper=2021;point.point_m=ctx.mapPoint(p.createBenchGeometry(p.SO101_MODEL,p.SO101_ROUTE_SETTINGS),point.raw_median,{calibration:c.bench_map.identity.calibration,directions:c.bench_map.identity.directions},c.bench_map.identity.registration);
 await assert.rejects(f.api.request('config-import',{bundle:{schema_version:1,arms:{A:c}},replace:true}),/jaw/i);
});

test('capture explains when calibration cannot map the model midpoint',async()=>{
 const f=fixture(true);f.cal.elbow_flex.range_min=2200;f.setPose(Object.fromEntries(joints.map(j=>[j,2500])));await f.api.request('profile-save',{label:'A',values:{id:'arm-a'}});await f.api.connectUSB('A','single');
 await assert.rejects(request(f),/calibration.*2047|2047.*calibration/i);assert.equal(f.writes.length,0);
});
test('confirmed import refuses to replace an estimate changed during confirmation',async()=>{
 const f=await connected();for(let i=0;i<3;i++)await request(f,i);const record=(await f.api.request('bench-map-save',{label:'A',reviewed:true})).record;await f.api.request('disconnect',{label:'A'});
 const config={schema_version:1,robot_model:'so101_follower',calibration:record.identity.calibration,motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}])),bench_map:record};
 f.onLock(key=>{const state=JSON.parse(f.storage.get(key));state.bench_maps.A.captured_at='2020-01-01T00:00:00.000Z';f.storage.set(key,JSON.stringify(state))});
 await assert.rejects(f.api.request('config-import',{bundle:{schema_version:1,arms:{A:config}},replace:true,expected_bench_map:record}),/changed/i);
});
test('import can replace the exact estimate that was reviewed',async()=>{
 const f=await connected();for(let i=0;i<3;i++)await request(f,i);const record=(await f.api.request('bench-map-save',{label:'A',reviewed:true})).record;await f.api.request('disconnect',{label:'A'});
 const config={schema_version:1,robot_model:'so101_follower',calibration:record.identity.calibration,motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}])),bench_map:record};
 const result=await f.api.request('config-import',{bundle:{schema_version:1,arms:{A:config}},replace:true,expected_bench_map:record});assert.equal(result.bench_maps.A.status,'estimate_unverified');assert.equal(f.writes.length,0);
});

async function savedRealMap(){
 const f=fixture(true);await f.api.request('profile-save',{label:'A',values:{id:'arm-a'}});await f.api.connectUSB('A','single');
 for(const [index,pan] of [1200,2000,2800].entries()){f.setPose(Object.fromEntries(joints.map(j=>[j,j==='shoulder_pan'?pan:2000])));await request(f,index)}
 await f.api.request('bench-map-save',{label:'A',reviewed:true});return f;
}
for(const action of ['export-configurations','export-lerobot'])test(`${action} rejects a tabletop estimate after saved calibration changes`,async()=>{
 const f=await savedRealMap(),config=(await f.api.request('export-configurations')).configurations.A;await f.api.request('disconnect',{label:'A'});config.calibration.elbow_flex.homing_offset=1;await f.api.request('config-save',{label:'A',configuration:config});
 await assert.rejects(f.api.request(action,{source:'pass'}),/tabletop.*(configuration|calibration|changed)/i);assert.equal(f.writes.length,0);
});
for(const action of ['export-configurations','export-lerobot'])test(`${action} rejects a tabletop estimate after directions change`,async()=>{
 const f=await savedRealMap();await f.api.request('disconnect',{label:'A'});await f.api.request('profile-save',{label:'A',values:{id:'arm-a',shoulder_pan:'-1'}});
 await assert.rejects(f.api.request(action,{source:'pass'}),/tabletop.*(configuration|direction|changed)/i);assert.equal(f.writes.length,0);
});
test('matching tabletop estimate round trips through JSON and Python configuration export',async()=>{
 const f=await savedRealMap(),config=(await f.api.request('export-configurations')).configurations.A;
 const python=JSON.parse((await f.api.request('export-lerobot',{source:'pass'})).code);assert.equal(python.A.bench_map.profile_id,'arm-a');
 await f.api.request('disconnect',{label:'A'});const result=await f.api.request('config-import',{bundle:{schema_version:1,arms:{A:config}},replace:true,expected_bench_map:config.bench_map});assert.equal(result.bench_maps.A.status,'estimate_unverified');await f.api.connectUSB('A','single');const status=await f.api.request('bench-map-status',{label:'A'});assert.equal(status.stale,false);assert.equal(status.review_required,true);assert.equal(f.writes.length,0);
});
test('unplug while waiting for the storage lock prevents saving a draft',async()=>{
 const f=await connected();for(let i=0;i<3;i++)await request(f,i);const before=[...f.storage.values()][0];f.onLock(()=>{f.port.connected=false});
 await assert.rejects(f.api.request('bench-map-save',{label:'A',reviewed:true}),/disconnect/i);assert.equal([...f.storage.values()][0],before);assert.notEqual((await f.api.request('bench-map-status',{label:'A'})).draft,null);
});
test('unplug after the storage update starts but before commit prevents saving',async()=>{
 const f=await connected();for(let i=0;i<3;i++)await request(f,i);const before=[...f.storage.values()][0];f.onLock(()=>queueMicrotask(()=>{f.port.connected=false}));
 await assert.rejects(f.api.request('bench-map-save',{label:'A',reviewed:true}),/disconnect/i);assert.equal([...f.storage.values()][0],before);
});
test('review cannot confirm a physically disconnected port',async()=>{
 const f=await savedRealMap();f.port.connected=false;await assert.rejects(f.api.request('bench-map-review',{label:'A',confirmed:true}),/disconnect/i);const status=await f.api.request('bench-map-status',{label:'A'});assert.equal(status.stale,true);assert.equal(status.review_required,true);
});

test('arm-specific configuration export ignores a stale other arm, while whole-program export rejects it',async()=>{
 const first=await savedRealMap(),config=(await first.api.request('export-configurations')).configurations.A,state=JSON.parse([...first.storage.values()][0]);
 state.configurations={A:config,B:structuredClone(config)};delete state.configurations.A.bench_map;delete state.configurations.B.bench_map;state.profiles.B={...state.profiles.A,id:'other'};state.bench_maps.B=structuredClone(state.bench_maps.A);state.bench_maps.B.arm='B';state.bench_maps.B.profile_id='arm-b';
 const f=fixture(true,JSON.stringify(state));const result=await f.api.request('export-configurations',{label:'A'});assert.deepEqual(Object.keys(result.configurations),['A']);assert.equal(result.configurations.A.bench_map.arm,'A');
 await assert.rejects(f.api.request('export-configurations',{mode:'dual'}),/tabletop.*(configuration|profile)/i);await assert.rejects(f.api.request('export-lerobot',{mode:'dual',source:'pass'}),/tabletop.*(configuration|profile)/i);
});
test('dual import validates all reviewed maps atomically under the lock',async()=>{
 const first=await savedRealMap(),config=(await first.api.request('export-configurations')).configurations.A,state=JSON.parse([...first.storage.values()][0]);
 state.configurations={A:config,B:structuredClone(config)};delete state.configurations.A.bench_map;delete state.configurations.B.bench_map;state.profiles.B={...state.profiles.A,id:'arm-b'};state.bench_maps.B=structuredClone(state.bench_maps.A);state.bench_maps.B.arm='B';state.bench_maps.B.profile_id='arm-b';
 const f=fixture(true,JSON.stringify(state)),bundle={schema_version:1,arms:{A:structuredClone(config),B:structuredClone(config)}};bundle.arms.B.bench_map=structuredClone(state.bench_maps.B);
 const reviewed=structuredClone(state.bench_maps);f.onLock(key=>{const latest=JSON.parse(f.storage.get(key));latest.bench_maps.B.captured_at='2020-01-01T00:00:00.000Z';f.storage.set(key,JSON.stringify(latest))});
 await assert.rejects(f.api.request('config-import',{bundle,replace:true,expected_bench_maps:reviewed}),/changed/i);const after=JSON.parse([...f.storage.values()][0]);assert.equal(after.bench_maps.A.captured_at,reviewed.A.captured_at);assert.equal(after.bench_maps.B.captured_at,'2020-01-01T00:00:00.000Z');
});
test('dual import accepts both explicitly reviewed existing maps',async()=>{
 const first=await savedRealMap(),config=(await first.api.request('export-configurations')).configurations.A,state=JSON.parse([...first.storage.values()][0]);
 state.configurations={A:config,B:structuredClone(config)};delete state.configurations.A.bench_map;delete state.configurations.B.bench_map;state.profiles.B={...state.profiles.A,id:'arm-b'};state.bench_maps.B=structuredClone(state.bench_maps.A);state.bench_maps.B.arm='B';state.bench_maps.B.profile_id='arm-b';
 const f=fixture(true,JSON.stringify(state)),bundle={schema_version:1,arms:{A:structuredClone(config),B:structuredClone(config)}};bundle.arms.B.bench_map=structuredClone(state.bench_maps.B);
 const result=await f.api.request('config-import',{bundle,replace:true,expected_bench_maps:structuredClone(state.bench_maps)});assert.equal(result.bench_maps.A.arm,'A');assert.equal(result.bench_maps.B.arm,'B');assert.equal(f.writes.length,0);
});

test('Python import confirms both stored estimates and loads only after atomic controller import',async()=>{
 const first=await savedRealMap(),config=(await first.api.request('export-configurations')).configurations.A,state=JSON.parse([...first.storage.values()][0]);
 state.configurations={A:config,B:structuredClone(config)};delete state.configurations.A.bench_map;delete state.configurations.B.bench_map;state.profiles.B={...state.profiles.A,id:'arm-b'};state.bench_maps.B=structuredClone(state.bench_maps.A);state.bench_maps.B.arm='B';state.bench_maps.B.profile_id='arm-b';
 const f=fixture(true,JSON.stringify(state)),arms={A:structuredClone(config),B:structuredClone(config)};arms.B.bench_map=structuredClone(state.bench_maps.B);
 const source=vm.runInContext('armConfigSource('+JSON.stringify('move("elbow_flex", 0)\n')+','+JSON.stringify(arms)+')',f.ctx),node={},opened=[],prompts=[];
 Object.assign(f.ctx,{get:()=>node,programStatus:{textContent:''},api:(a,d)=>f.api.request(a,d),confirmAction:async message=>{prompts.push(message);return true},openCode:(...args)=>opened.push(args)});
 const studio=fs.readFileSync(__dirname+'/../studio.js','utf8');vm.runInContext(studio.slice(studio.indexOf('get("program-file").onchange ='),studio.indexOf('function acceptArms(')),f.ctx);
 await node.onchange({target:{files:[{name:'route.py',size:source.length,text:async()=>source}],value:'file'}});
 assert.equal(f.ctx.programStatus.textContent,'');assert.equal(prompts.length,1);assert.match(prompts[0],/A.*B/);assert.equal(opened.length,1);assert.equal(opened[0][0],'move("elbow_flex", 0)\n');assert.equal(f.writes.length,0);
});

test('saving an estimate leaves recorded blocked and checked planner outcomes unchanged',async()=>{
 const f=fixture(true), p=require('./bench-usb-harness.cjs').pure;
 const recorded={shoulder_pan:[1,-1879,774,3137],shoulder_lift:[2,-1258,828,3234],elbow_flex:[3,867,924,3127],wrist_flex:[4,1747,949,3251],wrist_roll:[5,1963,0,4095],gripper:[6,1262,1523,2993]};
 for(const [j,[id,homing_offset,range_min,range_max]] of Object.entries(recorded)) Object.assign(f.cal[j],{id,homing_offset,range_min,range_max});
 await f.api.request('profile-save',{label:'A',values:{id:'arm-a',...Object.fromEntries(joints.map(j=>[j,'1']))}});
 await f.api.connectUSB('A','single');
 const geometry=p.createBenchGeometry(p.SO101_MODEL,p.SO101_ROUTE_SETTINGS),registration=p.defaultBenchRegistration(p.SO101_MODEL,p.SO101_ROUTE_SETTINGS);
 const blocked={shoulder_pan:2062,shoulder_lift:2032,elbow_flex:2501,wrist_flex:2508,wrist_roll:2046,gripper:1972};
 const goal={shoulder_pan:2047,shoulder_lift:2047,elbow_flex:2047,wrist_flex:2047,wrist_roll:2046,gripper:2047};
 const clear={...goal,shoulder_pan:2010};
 const evaluate=async config=>{
   const angles=geometry.rawPose(blocked,config.calibration,config.directions,registration).angles_rad;
   return {pose:geometry.pose(angles,registration),blocked:await p.buildBenchPlan(config,blocked,goal,registration,geometry),
     clear:await p.buildBenchPlan(config,clear,goal,registration,geometry),geometryFingerprint:await geometry.fingerprint()};
 };
 const beforeConfig=(await f.api.request('export-configurations')).configurations.A;
 assert.equal(beforeConfig.bench_map,undefined);
 const before=await evaluate(beforeConfig);
 assert.equal(before.blocked.outcome,'no_checked_route');
 assert.equal(before.blocked.reason,'Starting penetration exceeds the shallow contact depth band.');
 assert.ok(Math.abs(before.pose.nominal_minimum_m-(-.012935366066049604))<1e-10);
 assert.equal(before.clear.outcome,'checked',before.clear.reason);
 assert.ok(before.clear.profile_fingerprint);
 for(const [index,pan] of [1200,2000,2800].entries()) {
   f.setPose({...goal,shoulder_pan:pan,gripper:1972});
   await request(f,index);
 }
 const saved=await f.api.request('bench-map-save',{label:'A',reviewed:true});
 assert.equal(saved.record.status,'estimate_unverified');
 assert.equal(saved.record.contacts.length,3);
 assert.equal(saved.record.identity.marker.id,'gripper-fixed-v1');
 assert.ok(Math.abs(saved.record.plane.offset_m-geometry.bench_z_m)>.01);
 const afterConfig=(await f.api.request('export-configurations')).configurations.A;
 assert.equal(afterConfig.bench_map.status,'estimate_unverified');
 const after=await evaluate(afterConfig);
 assert.deepEqual(after,before);
 assert.equal(f.writes.length,0);
});

test('explicit omission exports a usable Python program while preserving valid other-arm evidence',async()=>{
 const first=await savedRealMap(),config=(await first.api.request('export-configurations')).configurations.A,state=JSON.parse([...first.storage.values()][0]);
 state.configurations={A:config,B:structuredClone(config)};delete state.configurations.A.bench_map;state.profiles.B={...state.profiles.A,id:'other'};state.bench_maps.B=structuredClone(state.bench_maps.A);state.bench_maps.B.arm='B';state.bench_maps.B.profile_id='arm-b';
 const f=fixture(true,JSON.stringify(state));let stale;try{await f.api.request('export-lerobot',{mode:'dual',source:'pass'})}catch(e){stale=e}assert.equal(stale.code,'STALE_BENCH_MAPS');assert.deepEqual(Object.keys(stale.bench_maps),['B']);
 const output=JSON.parse((await f.api.request('export-lerobot',{mode:'dual',source:'pass',omit_bench_maps:stale.bench_maps})).code);assert.equal(output.A.bench_map.arm,'A');assert.equal(output.B.bench_map,undefined);assert.equal(JSON.parse([...f.storage.values()][0]).bench_maps.B.arm,'B');assert.equal(f.writes.length,0);
});
test('omission refuses a map changed while awaiting storage coordination',async()=>{
 const f=await savedRealMap();await f.api.request('disconnect',{label:'A'});await f.api.request('profile-save',{label:'A',values:{id:'changed'}});let stale;try{await f.api.request('export-configurations',{label:'A'})}catch(e){stale=e}assert.equal(stale.code,'STALE_BENCH_MAPS');
 f.onLock(key=>{const setup=JSON.parse(f.storage.get(key));setup.bench_maps.A.captured_at='2020-01-01T00:00:00.000Z';f.storage.set(key,JSON.stringify(setup))});
 await assert.rejects(f.api.request('export-configurations',{label:'A',omit_bench_maps:stale.bench_maps}),/changed/i);
});
test('export review uses the real controller to omit only stale evidence after confirmation',async()=>{
 const first=await savedRealMap(),config=(await first.api.request('export-configurations')).configurations.A,state=JSON.parse([...first.storage.values()][0]);
 state.configurations={A:config,B:structuredClone(config)};delete state.configurations.A.bench_map;delete state.configurations.B.bench_map;state.profiles.B={...state.profiles.A,id:'different'};state.bench_maps.B=structuredClone(state.bench_maps.A);state.bench_maps.B.arm='B';state.bench_maps.B.profile_id='arm-b';
 const f=fixture(true,JSON.stringify(state)),helper=fs.readFileSync(__dirname+'/../studio-arm-config.js','utf8');vm.runInContext(helper.slice(0,helper.indexOf('function createArmTuningUI('))+'\nthis.exportReview=exportWithBenchReview;',f.ctx);let prompts=0;
 const accepted=await f.ctx.exportReview((a,d)=>f.api.request(a,d),'export-lerobot',{mode:'dual',source:'pass'},async()=>{prompts++;return true});const out=JSON.parse(accepted.code);assert.equal(prompts,1);assert.equal(out.A.bench_map.arm,'A');assert.equal(out.B.bench_map,undefined);
 const before=[...f.storage.values()][0],cancelled=await f.ctx.exportReview((a,d)=>f.api.request(a,d),'export-configurations',{mode:'dual'},async()=>false);assert.equal(cancelled,null);assert.equal([...f.storage.values()][0],before);assert.equal(f.writes.length,0);
});
