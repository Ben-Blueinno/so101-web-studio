const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const joints=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
const programSource='def route(robot):\n    robot.send_action({"A.elbow_flex.pos": 0})\n';
const setupKey='so101-web-studio:usb-setup:v1';
function lockManager() {
 let pending=Promise.resolve();
 return {request(name,callback) {
  assert.equal(name,setupKey);
  const operation=pending.then(callback);
  pending=operation.catch(()=>{});
  return operation;
 }};
}
function fixture({storage=new Map(), locks=lockManager()} = {}){
 const cal=Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:100,range_max:4000}]));
 const config={schema_version:1,robot_model:'so101_follower',calibration:cal,motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}])),directions:Object.fromEntries(joints.map(j=>[j,-1])),rest_raw:Object.fromEntries(joints.map(j=>[j,1700]))};
 const writes=[];
 const bus={async calibration(){return structuredClone(cal);},async positions(){return Object.fromEntries(joints.map(j=>[j,2000]));},async read(id,reg,width){if(reg===21)return [16,32,0];if(reg===16||reg===48)return [232,3];if(reg===55)return [1];if(reg===40)return [bus.torque??0];if(reg===42){const v=bus.goals?.[joints[id-1]]??2000;return [v&255,v>>8];}return [0];},async write(...args){writes.push(args);if(args[0]===40)bus.torque=Object.values(args[1])[0];if(args[0]===42)bus.goals={...bus.goals,...args[1]};},async close(){}};
 const port={connected:true,getInfo:()=>({usbVendorId:1})};
 const ctx=vm.createContext({createMidpointReferenceUI:()=>({active:()=>false,sync(){}}),JOINTS:Object.fromEntries(joints.map(j=>[j,j])),LIMITS:Object.fromEntries(joints.map(j=>[j,j==='gripper'?[0,100]:[-180,180]])),navigator:{locks,serial:{requestPort:async()=>port}},localStorage:{getItem:k=>storage.get(k),setItem:(k,v)=>storage.set(k,v)},performance:{now:()=>0},setTimeout,crypto:{randomUUID:()=> 'id'}});
 require('./bench-usb-harness.cjs').loadBench(ctx,{packetFeedback:true});
 for(const file of ['pages-serial.js','arm-config.js','arm-verification.js','midpoint-reference.js','open-pose.js','pages-arm.js'])vm.runInContext(fs.readFileSync(__dirname+'/../'+file,'utf8'),ctx);
 ctx.bus=bus;vm.runInContext('ServoSerial.open=async()=>bus;this.arm=hostedArm;',ctx);
 return {api:require("./bench-usb-harness.cjs").reviewedAPI(ctx.arm),config,writes,ctx,bus,storage};
}

function simulate(f,options={}) {
 let now=0;const buses=[];
 f.ctx.performance.now=()=>now;
 f.ctx.Date={now:()=>now};
 f.ctx.setTimeout=(callback,ms)=>{if(ms!==200){now+=ms;callback();}return 1;};
 function bus(){
  const pose=Object.fromEntries(joints.map(j=>[j,j==='elbow_flex' ? 2018 : 2047])),goals={...pose},writes=[];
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

// Acceptance harness uses the actual studio.js preparation callback, not a rewritten imitation.
function studentUI(f) {
 const nodes=new Map(), calls=[], confirmations=[], frames=[], highlights=[], navigation=[];
 let connected=false, ui, confirm=true;
 const node=()=>({value:'',textContent:'',checked:true,disabled:false,hidden:false,children:[],attributes:{},append(...items){this.children.push(...items);},setAttribute(k,v){this.attributes[k]=v;},focus(){this.focused=true;},validity:{valid:true}});
 const get=id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);};
 const api=async(action,data)=>{calls.push([action,data]);return f.api.request(action,{...data,label:'A'});};
 Object.assign(f.ctx,{document:{createElement:node,createElementNS:node,getElementById:get},createViewer:()=>(pose,highlight)=>{frames.push(pose);highlights.push(highlight);},clearTimeout(){},get,label:'A',armApi:api,armSnapshots:{},
  confirmAction:async(text,title)=>{confirmations.push({text,title});return confirm;},
  connectArm:async()=>{await f.api.connectUSB('A','dual');connected=true;},
  showSettings(){},connected(){connected=true;},resetPreview(){},selectView:target=>navigation.push(target)});
 const studio=fs.readFileSync(__dirname+'/../studio.js','utf8');
 const callback=studio.slice(studio.indexOf('    async prepare(target) {'),studio.indexOf('    navigate(target) {',studio.indexOf('    async prepare(target) {')));
 vm.runInContext('this.prepareTrial=({'+callback+'}).prepare;',f.ctx);
 vm.runInContext(fs.readFileSync(__dirname+'/../studio-open-pose.js','utf8'),f.ctx);
 vm.runInContext(fs.readFileSync(__dirname+'/../manual-pose-guide.js','utf8'),f.ctx);
 vm.runInContext(fs.readFileSync(__dirname+'/../studio-arm-verification.js','utf8')+'\nthis.createTrialUI=createArmVerificationUI;',f.ctx);
 ui=f.ctx.createTrialUI({label:'A',get,api,prepare:f.ctx.prepareTrial,setBusy:value=>ui?.sync(value,connected,false),navigate:target=>navigation.push(target)});
 ui.setPrepareVisible(true);
 const choice=joint=>get('verification-joints').children[joints.indexOf(joint)].children[0];
 return {ui,get,calls,confirmations,frames,highlights,navigation,choice,setConfirm:value=>confirm=value,
  async next(expected){assert.equal(get('verification-next').textContent,expected);assert.equal(get('verification-next').disabled,false);await get('verification-next').onclick();},
  async initialize(){await ui.refresh();ui.sync(false,false,false);}};
}

test('student first use: primary flow prepares, saves rest, autosaves preview, runs selected arm and exports rest evidence',async(t)=>{
 const f=fixture(),buses=simulate(f),s=studentUI(f);await s.initialize();
 assert.equal(s.get('verification-name').disabled,true);
 await s.next('Connect USB');assert.equal(buses[0].writes.length,0);
 assert.match(s.get('verification-status').textContent,/preview.*measured/i);
 // Give the unrelated arm its own fake adapter, then prove the selected arm owns all motion.
 await f.api.connectUSB('B','dual');buses[1].writes.length=0;
 await s.next('Reach open pose');
 assert.deepEqual(s.calls.filter(([a])=>a.startsWith('open-pose-')).map(([a])=>a),['open-pose-prepare','open-pose-previewed','open-pose-run']);
 assert.deepEqual(buses[0].writes.map(([reg])=>reg),[42,40,42,42]);
 assert.match(s.confirmations[0].title,/Model matches.*Run route/);
 assert.equal(s.get('verification-next').textContent,'Save rest pose');
 await s.next('Save rest pose');assert.equal(s.confirmations[1].title,'Save rest');
 assert.equal(s.get('verification-next').textContent,'Name arm');
 s.get('verification-name').value='Student bench A';s.get('verification-name').oninput();
 for(const j of joints)if(j!=='elbow_flex'){s.choice(j).checked=false;s.choice(j).onchange();}
 const before=buses[0].writes.length;
 await s.next('Preview test');assert.equal(buses[0].writes.length,before,'Preview performs no motor writes');
 assert.equal(s.get('verification-run').hidden,false);assert.equal(s.get('verification-run').disabled,false);
 assert.equal(s.get('verification-next').textContent,'Preview test');
 assert.equal(s.calls.filter(([a])=>a==='verification-save').length,2,'initializes defaults then saves selected joints automatically');
 assert.ok(s.frames.length>1);
 await s.get('verification-run').onclick();
 assert.equal(s.confirmations.filter(c=>c.title==='Run supervised test').length,1);
 assert.match(s.get('verification-report').textContent,/Current.*completed.*rest verified/);
 assert.equal(s.get('verification-export').disabled,false);assert.equal(buses[1].writes.length,0);
 const status=await f.api.request('verification-status',{label:'A'});
 assert.equal(status.current,true);assert.equal(status.report.at_rest,true);assert.equal(status.report.physical_arm_name,'Student bench A');
 assert.ok(status.report.steps.every(step=>step.joint==='elbow_flex'));
 assert.ok(Object.values(buses[0].goals).every(raw=>raw===2047));
 // Re-preview, then add a joint after the saved single-joint subset without touching advanced options.
 const afterRun=buses[0].writes.length;await s.next('Preview test');assert.equal(buses[0].writes.length,afterRun);
 s.choice('wrist_flex').checked=true;s.choice('wrist_flex').onchange();assert.equal(s.get('verification-run').disabled,true);
 await s.next('Preview test');assert.equal(s.get('verification-run').disabled,false);assert.equal(buses[0].writes.length,afterRun);
 const expanded=await f.api.request('verification-status',{label:'A'});assert.deepEqual(Array.from(expanded.settings.joints),['elbow_flex','wrist_flex']);
 t.diagnostic('First completed flow: 5 action buttons + 3 confirmations + 1 name edit + 5 joint checkbox changes = 14 interactions (excluding browser USB chooser and navigation).');
});

test('student cancellation: declined reach and Save rest do not advance or write motion',async()=>{
 const f=fixture(),buses=simulate(f),s=studentUI(f);await s.initialize();await s.next('Connect USB');
 s.setConfirm(false);await s.next('Reach open pose');assert.equal(s.get('verification-next').textContent,'Reach open pose');assert.equal(buses[0].writes.length,0);
 s.setConfirm(true);await s.next('Reach open pose');const writes=buses[0].writes.length;
 s.setConfirm(false);await s.next('Save rest pose');assert.equal(s.get('verification-next').textContent,'Save rest pose');assert.equal(buses[0].writes.length,writes);
});

test('student Stop: preview cancellation invalidates review; declined Run and Stop during run issue no motion',async()=>{
 const f=fixture(),buses=simulate(f),s=studentUI(f);await s.initialize();await s.next('Connect USB');await s.next('Reach open pose');await s.next('Save rest pose');
 s.get('verification-name').value='Student A';s.get('verification-name').oninput();
 for(const j of joints)if(j!=='elbow_flex'){s.choice(j).checked=false;s.choice(j).onchange();}
 const timer=f.ctx.setTimeout;let stopPreview=true;
 f.ctx.setTimeout=(callback,ms)=>{if(ms===80&&stopPreview){stopPreview=false;void s.get('verification-stop').onclick();}return timer(callback,ms);};
 const before=buses[0].writes.length;await s.next('Preview test');
 assert.equal(buses[0].writes.length,before);assert.equal(s.get('verification-run').disabled,true);assert.equal(s.calls.filter(([a])=>a==='verification-previewed').length,0);
 await s.next('Preview test');s.setConfirm(false);await s.get('verification-run').onclick();
 assert.equal(s.calls.filter(([a])=>a==='verification-run').length,0);assert.equal(buses[0].writes.length,before);
 // Pause configuration preflight so Stop occurs before the first physical command.
 assert.equal(s.get('verification-run').disabled,true);
 s.setConfirm(true);await s.next('Preview test');let release;const calibration=buses[0].calibration;buses[0].calibration=()=>new Promise(resolve=>{release=async()=>resolve(await calibration());});
 const running=s.get('verification-run').onclick();for(let i=0;i<1000&&!release;i++)await Promise.resolve();assert.ok(release);
 await s.get('verification-stop').onclick();await release();await running;
 assert.equal(buses[0].writes.length,before);assert.match(s.get('verification-report').textContent,/stopped/);
});

test('existing saved rest away from current pose routes to recovery rather than overwriting',async()=>{
 const f=fixture(),buses=simulate(f),s=studentUI(f);await s.initialize();await s.next('Connect USB');await s.next('Reach open pose');await s.next('Save rest pose');
 buses[0].goals.elbow_flex=2200;await f.api.request('read-pose',{label:'A'});await s.ui.refresh();const writes=buses[0].writes.length,restSaves=s.calls.filter(([a])=>a==='save-rest').length;
 await s.next('Choose rest pose');assert.equal(s.navigation.at(-1),'hardware');assert.equal(s.get('return-rest').focused,true);
 assert.equal(s.calls.filter(([a])=>a==='save-rest').length,restSaves);assert.equal(buses[0].writes.length,writes);
});

test('aligned first use confirms model read-only, then offers explicit Hold and guarded Save', async () => {
  const f=fixture(), buses=simulate(f), s=studentUI(f);
  await s.initialize(); await s.next('Connect USB');
  buses[0].goals.elbow_flex=2047;
  await s.next('Reach open pose');
  assert.equal(buses[0].writes.length,0);
  assert.match(s.confirmations[0].title,/Model matches.*review/i);
  await s.next('Hold current pose');
  assert.deepEqual(buses[0].writes.map(([reg])=>reg),[42,40]);
  buses[0].goals.elbow_flex=2200;
  await s.next('Save rest pose');
  assert.equal((await f.api.request('verification-status',{label:'A'})).prerequisites.saved_rest,false);
  assert.match(s.get('verification-status').textContent,/midpoint|open pose/i);
});

test('alignment and range preview clear the open-pose clearance when they take over the shared viewer', async () => {
  const f=fixture();
  let showAlignment;
  f.ctx.createMidpointReferenceUI=({onPose})=>{
    showAlignment=onPose;
    return {active:()=>false,sync(){}};
  };
  simulate(f);
  const s=studentUI(f);
  await s.initialize(); await s.next('Connect USB'); await s.next('Reach open pose');
  const clearance=s.get('open-pose-clearance');
  assert.equal(clearance.hidden,false);
  assert.ok(s.highlights.at(-1)?.closestLink);
  showAlignment({elbow_flex:2},['elbow_flex']);
  assert.equal(clearance.hidden,true);
  assert.equal(s.highlights.at(-1).mode,'alignment');
  assert.equal(s.highlights.at(-1).closestLink,undefined);
  await s.get('reach-open-pose').onclick();
  assert.equal(clearance.hidden,false);
  await s.next('Save rest pose');
  s.get('verification-name').value='Bench A';s.get('verification-name').oninput();
  await s.next('Preview test');
  assert.equal(clearance.hidden,true);
  assert.equal(s.highlights.at(-1).mode,'simulation');
  assert.equal(s.highlights.at(-1).closestLink,undefined);
});

test('first-open Save reads torque again and refuses a lost hold without moving or storing a rest', async () => {
  const f=fixture(), buses=simulate(f), s=studentUI(f);
  await s.initialize(); await s.next('Connect USB'); await s.next('Reach open pose');
  const bus=buses[0], read=bus.read, count=bus.writes.length;
  bus.read=async(id,reg,width)=>reg===40 ? [0] : read.call(bus,id,reg,width);
  await s.next('Save rest pose');
  assert.match(s.get('verification-status').textContent,/torque hold was lost/i);
  const state=await f.api.request('verification-status',{label:'A'});
  assert.equal(state.prerequisites.holding,false);
  assert.equal(state.prerequisites.saved_rest,false);
  assert.equal(bus.writes.length,count);
});

test('first-open Save refuses an existing rest and leaves the explicit Robot save available', async () => {
  const f=fixture(), buses=simulate(f), s=studentUI(f);
  await s.initialize(); await s.next('Connect USB'); await s.next('Reach open pose'); await s.next('Save rest pose');
  const count=buses[0].writes.length, key='so101-web-studio:usb-setup:v1', original=JSON.parse(f.storage.get(key)).rests;
  buses[0].goals.elbow_flex+=1;
  await assert.rejects(f.api.request('save-rest',{label:'A',first_open_rest:true}),/already has a saved rest/);
  assert.deepEqual(JSON.parse(f.storage.get(key)).rests,original);
  await f.api.request('save-rest',{label:'A'});
  assert.notDeepEqual(JSON.parse(f.storage.get(key)).rests,original);
  assert.equal(buses[0].writes.length,count);
});

test('first-open Save preserves a rest explicitly saved by another already-open Studio', async () => {
  const shared={storage:new Map(),locks:lockManager()};
  const initial=fixture(shared);
  await initial.api.request('config-save',{label:'A',configuration:initial.config});
  const first=fixture(shared), second=fixture(shared);
  const firstBuses=simulate(first), secondBuses=simulate(second), s=studentUI(first);
  await s.initialize();
  await second.api.connectUSB('A','dual');
  await second.api.request('save-rest',{label:'A'});
  await second.api.request('disconnect',{label:'A'});
  assert.equal(secondBuses[0].goals.elbow_flex,2018);
  const durable=shared.storage.get(setupKey);
  await s.next('Connect USB'); await s.next('Reach open pose');
  assert.equal(firstBuses[0].goals.elbow_flex,2047);
  const writes=firstBuses[0].writes.length;
  await s.next('Save rest pose');
  assert.equal(shared.storage.get(setupKey),durable);
  assert.match(s.get('verification-status').textContent,/already has a saved rest/);
  assert.equal(s.get('verification-next').textContent,'Choose rest pose');
  assert.equal((await first.api.request('settings')).configurations.A.rest_raw.elbow_flex,2018);
  assert.equal((await first.api.request('export-configurations')).configurations.A.rest_raw.elbow_flex,2018);
  assert.equal(firstBuses[0].writes.length,writes);
});

test('first-open Save rolls back session rest and matching configuration when storage throws and permits retry', async () => {
  const f=fixture(), buses=simulate(f), s=studentUI(f);
  await f.api.request('config-save',{label:'A',configuration:f.config});
  const durable=f.storage.get(setupKey);
  await s.initialize(); await s.next('Connect USB'); await s.next('Reach open pose');
  const local=f.ctx.localStorage, setItem=local.setItem, writes=buses[0].writes.length;
  local.setItem=()=>{const error=new Error('Injected storage quota failure');error.name='QuotaExceededError';throw error;};
  await s.next('Save rest pose');
  assert.match(s.get('verification-status').textContent,/storage quota failure/);
  assert.equal(f.storage.get(setupKey),durable);
  const failed=await f.api.request('verification-status',{label:'A'});
  assert.equal(failed.prerequisites.saved_rest,false);
  assert.equal(failed.arm.at_rest,false);
  const settings=await f.api.request('settings');
  assert.equal(settings.configurations.A.rest_raw.elbow_flex,1700);
  local.setItem=setItem;
  await s.next('Save rest pose');
  const saved=await f.api.request('verification-status',{label:'A'});
  assert.equal(saved.prerequisites.saved_rest,true);
  assert.equal(saved.arm.at_rest,true);
  assert.equal(JSON.parse(f.storage.get(setupKey)).configurations.A.rest_raw.elbow_flex,2047);
  assert.equal(buses[0].writes.length,writes);
  assert.equal(s.confirmations.filter(c=>c.title==='Save rest').length,2);
});

test('first-open Save and later setup writes preserve disjoint durable records', async () => {
  const shared={storage:new Map(),locks:lockManager()};
  const first=fixture(shared), second=fixture(shared), s=studentUI(first);
  simulate(first); await s.initialize(); await s.next('Connect USB'); await s.next('Reach open pose');
  await second.api.request('profile-save',{label:'B',values:{id:'Other follower'}});
  await second.api.request('config-save',{label:'A',configuration:second.config});
  await s.next('Save rest pose');
  let saved=JSON.parse(shared.storage.get(setupKey));
  assert.equal(saved.profiles.B.id,'Other follower');
  assert.equal(saved.configurations.A.rest_raw.elbow_flex,2047);
  await second.api.request('cal-save',{name:'bench',text:JSON.stringify(second.config.calibration)});
  saved=JSON.parse(shared.storage.get(setupKey));
  assert.equal(Object.values(saved.rests)[0].elbow_flex,2047);
  assert.equal(saved.configurations.A.rest_raw.elbow_flex,2047);
  assert.ok(saved.files['bench.json']);
});

for (const change of ['archived', 'replaced']) {
  test(`profile-save refuses a calibration ${change} by another Studio before the save lock is granted`, async () => {
    const shared={storage:new Map(),locks:lockManager()};
    const first=fixture(shared);
    await first.api.request('profile-save',{label:'A',values:{id:'Manual follower',elbow_flex:'-1'}});
    await first.api.request('cal-save',{name:'bench',text:JSON.stringify(first.config.calibration)});
    const second=fixture(shared);
    const previous=JSON.parse(shared.storage.get(setupKey));
    const replacement=structuredClone(second.config.calibration);
    replacement.elbow_flex.homing_offset=5;

    // Queue the library change first while the profile save still sees the old copy.
    const changeFile=change==='archived'
      ? second.api.request('cal-archive',{name:'bench.json'})
      : second.api.request('cal-save',{name:'bench',text:JSON.stringify(replacement),replace:true});
    const assign=assert.rejects(first.api.request('profile-save',{label:'A',values:{
      id:'Bench follower',calibration_file:'calibrations/bench.json',elbow_flex:'1',
    }}),/selected calibration changed/i);
    assert.deepEqual(JSON.parse(shared.storage.get(setupKey)),previous);
    await Promise.all([changeFile,assign]);

    if (change==='archived') delete previous.files['bench.json'];
    else previous.files['bench.json']=replacement;
    assert.deepEqual(JSON.parse(shared.storage.get(setupKey)),previous);
    assert.equal((await first.api.request('settings')).profiles.A.id,'Manual follower');
  });
}

test('concurrent first-open Saves to the same durable rest admit a single writer', async () => {
  const shared={storage:new Map(),locks:lockManager()};
  const first=fixture(shared), second=fixture(shared);
  const one=studentUI(first), two=studentUI(second);
  simulate(first); simulate(second);
  for (const s of [one,two]) {
    await s.initialize(); await s.next('Connect USB'); await s.next('Reach open pose');
  }
  const settled=await Promise.allSettled([first,second].map(f=>f.api.request('save-rest',{label:'A',first_open_rest:true})));
  assert.deepEqual(settled.map(result=>result.status),['fulfilled','rejected']);
  assert.match(settled[1].reason.message,/already has a saved rest/);
});

test('reconnection requires measured-model review even for a saved open rest', async () => {
  const f=fixture(), buses=simulate(f), s=studentUI(f);
  await s.initialize(); await s.next('Connect USB'); await s.next('Reach open pose'); await s.next('Save rest pose');
  await f.api.request('disconnect',{label:'A'}); s.ui.sync(false,false,false);
  await s.next('Connect USB');
  assert.equal(s.get('verification-next').textContent,'Reach open pose');
  s.setConfirm(false);
  await s.next('Reach open pose');
  assert.match(s.confirmations.at(-1).title,/Model matches/);
  assert.equal(buses[1].writes.length,0);
  assert.equal((await f.api.request('open-pose-status',{label:'A'})).bench.model_match,'unverified');
});
