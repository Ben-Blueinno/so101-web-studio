const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');

function fixture(label = 'A', fit = () => ({normal:[0,0,1],offset_m:0})) {
  const nodes = new Map(), calls = [], previews = [], errors = [];
  const get = id => {
    if (!nodes.has(id)) nodes.set(id, {disabled:false, hidden:false, checked:false, value:'', textContent:'', focus(){this.focused=true;}, async click(){if(!this.disabled) await this.onclick?.();}});
    return nodes.get(id);
  };
  let failure;
  let state = {draft:{contacts:[null,null,null],check:null}, record:null, stale:false, review_required:false};
  const api = async (action, data) => {
    calls.push([action, data]);
    if (action === failure) throw new Error("Storage unavailable");
    if (action === 'bench-map-capture') {
      if (data.index === 3) state.draft.check = {point_m:[0,0,.004],distance_m:.004};
      else state.draft.contacts[data.index] = {point_m:[[0,0,0],[.1,0,0],[0,.1,0]][data.index]};
      if (state.draft.contacts.every(Boolean)) state.draft.plane = {normal:[0,0,1],offset_m:0};
    }
    if (action === 'bench-map-retake') { state.draft.contacts[data.index] = null; state.draft.plane = null; }
    if (action === 'bench-map-cancel') state.draft = {contacts:[null,null,null],check:null};
    if (action === 'bench-map-save') { state.record = {...state.draft}; state.draft = null; }
    if (action === 'bench-map-review') state.review_required = false;
    return structuredClone(state);
  };
  const context = vm.createContext({BENCH_MAP_MARKER:{id:'gripper-fixed-v1'}, fitBenchMap:fit, checkBenchMapPoint:(_plane,point)=>point[2]});
  vm.runInContext(fs.readFileSync(__dirname+'/../studio-bench-map.js','utf8'), context);
  const ui = context.createBenchMapUI({label,get,api,viewer: estimate => previews.push(estimate),onChange(){},onError:message=>errors.push(message)});
  return {get,calls,previews,errors,ui,state,fail(action){failure=action;}};
}

test('capture failures notify with the error while preserving inline status', async () => {
  const f=fixture(); f.ui.sync(false,true,{}); await f.ui.open();
  await f.get('bench-capture-0').click();
  assert.match(f.errors.at(-1), /confirm/i);
  assert.equal(f.errors.at(-1),f.get('bench-status').textContent);
  f.fail('bench-map-capture'); f.get('bench-confirm').checked=true; await f.get('bench-capture-0').click();
  assert.equal(f.errors.at(-1),'Storage unavailable');
  assert.equal(f.get('bench-status').textContent,'Storage unavailable');
  assert.equal(f.get('bench-point-0').textContent,'Not captured');
});

test('saved map shows reconnect review without showing new capture or save controls',async()=>{
 const f=fixture();f.state.record={contacts:[{point_m:[0,0,0]},{point_m:[.1,0,0]},{point_m:[0,.1,0]}]};f.state.review_required=true;
 f.ui.sync(false,true,{profiles:{A:{id:'bench-a'}}});await f.ui.open();
 assert.equal(f.get('bench-capture-controls').hidden,true);
 assert.equal(f.get('bench-review-controls').hidden,false);
 assert.equal(f.get('bench-save-controls').hidden,true);
 assert.equal(f.get('bench-profile-required').hidden,true);
 assert.match(f.get('bench-summary').textContent,/review/i);
 await f.get('bench-new').click();
 assert.equal(f.get('bench-capture-controls').hidden,false);
 assert.equal(f.get('bench-review-controls').hidden,true);
 assert.equal(f.get('bench-capture-0').hidden,false);
 assert.equal(f.get('bench-point-0').textContent,'Not captured');
 assert.equal(f.state.record.contacts.length,3,'starting a new draft preserves saved map');
 f.get('bench-confirm').checked=true;await f.get('bench-capture-0').click();
 assert.equal(f.get('bench-capture-1').hidden,false);
 await f.get('bench-cancel').click();
 assert.equal(f.get('bench-capture-controls').hidden,true);
 assert.equal(f.get('bench-point-0').textContent,'Captured');
});

test('only the next missing point is offered, with retakes for captured draft points',async()=>{
 const f=fixture();f.ui.sync(false,true,{});await f.ui.open();
 assert.equal(f.get('bench-capture-0').hidden,false);assert.equal(f.get('bench-capture-1').hidden,true);
 assert.equal(f.get('bench-retake-0').hidden,true);
 f.get('bench-confirm').checked=true;await f.get('bench-capture-0').click();
 assert.equal(f.get('bench-capture-0').hidden,true);assert.equal(f.get('bench-retake-0').hidden,false);
 assert.equal(f.get('bench-capture-1').hidden,false);assert.match(f.get('bench-summary').textContent,/1 of 3/i);
});

test('disconnecting a new-map draft restores saved-map review on reconnect',async()=>{
 const f=fixture();f.state.record={contacts:[{point_m:[0,0,0]},{point_m:[.1,0,0]},{point_m:[0,.1,0]}]};
 f.ui.sync(false,true,{});await f.ui.open();await f.get('bench-new').click();
 f.ui.sync(false,false,{});f.state.review_required=true;f.ui.sync(false,true,{});await f.ui.open();
 assert.equal(f.get('bench-capture-controls').hidden,true);assert.equal(f.get('bench-review-controls').hidden,false);
});

test('successful cancel clears an earlier capture-error summary',async()=>{
 const f=fixture();f.ui.sync(false,true,{});await f.ui.open();await f.get('bench-capture-0').click();
 assert.equal(f.get('bench-summary').textContent,'Needs attention');
 await f.get('bench-cancel').click();assert.equal(f.get('bench-summary').textContent,'Not mapped');
});

test('capture, retake, save, review and cancel retain focus on their next visible control',async()=>{
 const f=fixture();f.ui.sync(false,true,{});await f.ui.open();
 f.get('bench-confirm').checked=true;await f.get('bench-capture-0').click();assert.equal(f.get('bench-confirm').focused,true);
 for(const i of [1,2]){f.get('bench-confirm').checked=true;await f.get('bench-capture-'+i).click();}
 assert.equal(f.get('bench-save-confirm').focused,true);
 await f.get('bench-retake-1').click();assert.equal(f.get('bench-confirm').focused,true);
 f.get('bench-confirm').checked=true;await f.get('bench-capture-1').click();
 f.get('bench-save-confirm').checked=true;await f.get('bench-save').click();assert.equal(f.get('bench-toggle').focused,true);
 f.state.review_required=true;await f.ui.open();f.get('bench-toggle').focused=false;
 f.get('bench-review-confirm').checked=true;await f.get('bench-review').click();assert.equal(f.get('bench-toggle').focused,true);
 f.get('bench-toggle').focused=false;await f.get('bench-new').click();await f.get('bench-cancel').click();assert.equal(f.get('bench-toggle').focused,true);
});

test('invalid contact geometry notifies once; successful capture and repaint do not notify', async () => {
  const f=fixture('A',()=>{throw new Error('Contacts must be at least 50 mm apart.');});
  f.ui.sync(false,true,{}); await f.ui.open();
  for(let i=0;i<2;i++){f.get('bench-confirm').checked=true; await f.get('bench-capture-'+i).click();}
  assert.equal(f.errors.length,0);
  f.get('bench-confirm').checked=true; await f.get('bench-capture-2').click();
  assert.deepEqual(f.errors,['Contacts must be at least 50 mm apart.']);
  f.ui.sync(false,true,{});
  assert.equal(f.errors.length,1);
  assert.equal(f.get('bench-save').disabled,true);
});

test('capture requires deliberate contact confirmation and only invokes mapping actions', async () => {
  const f=fixture(); f.ui.sync(false,true,{}); await f.ui.open();
  await f.get('bench-capture-0').click();
  assert.match(f.get('bench-status').textContent,/confirm/i);
  assert.equal(f.calls.filter(c=>c[0]==='bench-map-capture').length,0);
  f.get('bench-confirm').checked=true; await f.get('bench-capture-0').click();
  assert.equal(f.calls.at(-1)[0],'bench-map-capture');
  assert.equal(f.calls.at(-1)[1].index,0);
  assert.equal(f.calls.at(-1)[1].contact_confirmed,true);
  assert.equal(f.get('bench-confirm').checked,false);
  assert.ok(f.calls.every(([action])=>action.startsWith('bench-map-')));
});

test('three contacts enable review and save; retake and cancel clear preview', async () => {
  const f=fixture('B'); f.ui.sync(false,true,{}); await f.ui.open();
  for(let i=0;i<3;i++){f.get('bench-confirm').checked=true; await f.get('bench-capture-'+i).click();}
  assert.equal(f.get('bench-save').disabled,false);
  assert.equal(f.previews.at(-1).points.length,3);
  f.get('bench-confirm').checked=true; await f.get('bench-capture-3').click();
  assert.match(f.get('bench-check-result').textContent,/4\.0 mm/);
  await f.get('bench-retake-1').click();
  assert.equal(f.get('bench-save').disabled,true);
  assert.equal(f.previews.at(-1).plane,null);
  await f.get('bench-cancel').click();
  assert.equal(f.previews.at(-1),null);
});

test('disconnect clears overlay and disables capture', async () => {
  const f=fixture(); f.ui.sync(false,true,{}); await f.ui.open();
  f.ui.sync(false,false,{});
  assert.equal(f.previews.at(-1),null);
  assert.equal(f.get('bench-capture-0').disabled,true);
});


test('save requires review and reports storage failure without displaying a failed estimate', async () => {
  const f=fixture(); f.ui.sync(false,true,{}); await f.ui.open();
  for(let i=0;i<3;i++){f.get('bench-confirm').checked=true; await f.get('bench-capture-'+i).click();}
  await f.get('bench-save').click();
  assert.equal(f.get('bench-save-confirm').focused,true);
  assert.ok(!f.calls.some(([action])=>action==='bench-map-save'));
  f.fail('bench-map-save'); f.get('bench-save-confirm').checked=true; await f.get('bench-save').click();
  assert.match(f.get('bench-status').textContent,/Storage unavailable/);
  assert.equal(f.previews.at(-1),null);
});

test('stale and reconnect review states suppress the estimate', async () => {
  const f=fixture(); f.state.stale=true; f.ui.sync(false,true,{}); await f.ui.open();
  assert.equal(f.previews.at(-1),null);
  assert.match(f.get('bench-status').textContent,/stale/i);
  f.state.stale=false; f.state.record={contacts:[]}; f.state.review_required=true; await f.ui.open();
  assert.equal(f.get('bench-review').hidden,false);
  assert.equal(f.previews.at(-1),null);
  await f.get('bench-review').click(); assert.equal(f.get('bench-review-confirm').focused,true);
  f.get('bench-review-confirm').checked=true; await f.get('bench-review').click();
  assert.equal(f.calls.at(-1)[1].confirmed,true);
});

test('cancel remains available during capture and discards a late result', async () => {
  const nodes = new Map(), calls=[], previews=[]; let finish;
  const get = id => { if (!nodes.has(id)) nodes.set(id,{value:'table',checked:false,disabled:false,hidden:false,textContent:'',focus(){},async click(){if(!this.disabled) await this.onclick?.();}}); return nodes.get(id); };
  const state={draft:{contacts:[null,null,null]},record:null,stale:false,review_required:false};
  const api=async(action,data)=>{ calls.push(action); if(action==='bench-map-capture') return new Promise(resolve=>{finish=()=>resolve({...state,draft:{contacts:[{point_m:[0,0,0]},null,null]}});}); return state; };
  const ctx=vm.createContext({BENCH_MAP_MARKER:{},fitBenchMap:()=>({}),checkBenchMapPoint:()=>0});
  vm.runInContext(fs.readFileSync(__dirname+'/../studio-bench-map.js','utf8'),ctx);
  const ui=ctx.createBenchMapUI({label:'A',get,api,viewer:x=>previews.push(x),onChange(){}});
  ui.sync(false,true,{}); await ui.open(); get('bench-confirm').checked=true;
  const capture=get('bench-capture-0').click();
  assert.equal(get('bench-cancel').disabled,false);
  await get('bench-cancel').click(); finish(); await capture;
  assert.ok(calls.includes('bench-map-cancel'));
  assert.equal(previews.at(-1),null);
});

test('arm A and B drafts are independent and requests identify the owning arm', async () => {
  const a=fixture('A'), b=fixture('B');
  a.ui.sync(false,true,{}); b.ui.sync(false,true,{}); await a.ui.open(); await b.ui.open();
  a.get('bench-confirm').checked=true; await a.get('bench-capture-0').click();
  assert.equal(a.get('bench-point-0').textContent,'Captured');
  assert.equal(b.get('bench-point-0').textContent,'Not captured');
  assert.equal(a.calls.at(-1)[1].label,'A');
  b.get('bench-confirm').checked=true; await b.get('bench-capture-1').click();
  assert.equal(b.calls.at(-1)[1].label,'B');
  assert.equal(a.get('bench-point-1').textContent,'Not captured');
});

function viewerFixture() {
  const draws=[]; let matrix, color, created=0, deleted=0;
  const gl={VERTEX_SHADER:1,FRAGMENT_SHADER:2,COMPILE_STATUS:3,LINK_STATUS:4,DEPTH_TEST:5,ARRAY_BUFFER:6,STATIC_DRAW:7,FLOAT:8,TRIANGLES:9,COLOR_BUFFER_BIT:16,DEPTH_BUFFER_BIT:32,
    createShader:()=>({}),shaderSource(){},compileShader(){},getShaderParameter:()=>true,createProgram:()=>({}),attachShader(){},linkProgram(){},getProgramParameter:()=>true,useProgram(){},enable(){},disable(){},getAttribLocation:()=>0,getUniformLocation:(_p,name)=>name,enableVertexAttribArray(){},createBuffer:()=>({id:++created}),bindBuffer(){},bufferData(){},deleteBuffer(){deleted++;},vertexAttribPointer(){},uniformMatrix4fv(name,_transpose,value){if(name==='world') matrix=Array.from(value);},uniform3fv(_name,value){color=Array.from(value);},drawArrays(){draws.push({matrix,color});},viewport(){},clearColor(){},clear(){}};
  const canvas={width:640,height:400,getContext:()=>gl,addEventListener(){}};
  const ctx=vm.createContext({atob, getStudioBenchGeometry:()=>({bench_z_m:0})});
  for(const file of ['so101-route-settings.js','so101-tabletop-model.js','so101-viewer.js']) vm.runInContext(fs.readFileSync(__dirname+'/../'+file,'utf8'),ctx);
  const model=vm.runInContext('SO101_MODEL',ctx), settings=vm.runInContext('SO101_ROUTE_SETTINGS',ctx);
  const render=ctx.createViewer(canvas,model,null);
  return {draws,render,model,settings,counts:()=>({created,deleted})};
}

// Apply axis rotations directly to a point; this is independent of the viewer's matrix code.
function expectedMarker(model,settings,pose,xyz,mount) {
  const rotateVector=(v,axis,angle)=>{
    const c=Math.cos(angle),s=Math.sin(angle),dot=v.reduce((sum,x,i)=>sum+x*axis[i],0);
    const cross=[axis[1]*v[2]-axis[2]*v[1],axis[2]*v[0]-axis[0]*v[2],axis[0]*v[1]-axis[1]*v[0]];
    return v.map((x,i)=>x*c+cross[i]*s+axis[i]*dot*(1-c));
  };
  let p=[...xyz], link='gripper_link';
  while(link!=='base_link') {
    const [name,parent,,origin,rpy,axis]=model.joints.find(j=>j[2]===link);
    const angle=name==='gripper' ? settings.gripperAngles[0]+pose[name]/100*(settings.gripperAngles[1]-settings.gripperAngles[0])
      : (settings.home[name]??0)+(pose[name]??0)*Math.PI/180;
    p=rotateVector(p,axis,angle);
    p=rotateVector(p,[1,0,0],rpy[0]);p=rotateVector(p,[0,1,0],rpy[1]);p=rotateVector(p,[0,0,1],rpy[2]);
    p=p.map((x,i)=>x+origin[i]); link=parent;
  }
  return p.map((x,i)=>x+mount[i]);
}

for(const label of ['A','B']) test(`dual preview draws the fixed marker on Arm ${label} only at its modeled link point`,()=>{
  const f=viewerFixture(), marker={link:'gripper_link',local_xyz_m:[-.0104,-.000217934,-.104650294]};
  const poses={A:{shoulder_pan:15,shoulder_lift:25,elbow_flex:-10,wrist_flex:20,wrist_roll:12,gripper:35},B:{shoulder_pan:-20,shoulder_lift:-15,elbow_flex:30,wrist_flex:-5,wrist_roll:-17,gripper:60}};
  f.render.scene([{label:'A',pose:poses.A},{label:'B',pose:poses.B}]);f.draws.length=0;
  f.render.benchEstimate({label,marker,points:[],plane:null});
  const marks=f.draws.filter(d=>d.color?.join(',')==='0.25,1,0.45');
  assert.equal(marks.length,1,'one marker belongs to the selected arm');
  const expected=expectedMarker(f.model,f.settings,poses[label],marker.local_xyz_m,label==='A'?[-.135,-.133,0]:[-.135,.133,0]);
  for(let i=0;i<3;i++) assert.ok(Math.abs(marks[0].matrix[12+i]-expected[i])<1e-9);
});

for (const flag of ['stale','review_required']) test(`fresh capture remains visible when the saved estimate is ${flag}`,async()=>{
  const f=fixture('A'); f.state.record={contacts:[{point_m:[1,1,1]}]}; f.state[flag]=true;
  f.ui.sync(false,true,{}); await f.ui.open(); assert.equal(f.previews.at(-1),null);
  f.get('bench-confirm').checked=true; await f.get('bench-capture-0').click();
  assert.equal(f.previews.at(-1).label,'A');
  assert.deepEqual(Array.from(f.previews.at(-1).points[0]),[0,0,0]);
});


test('saved contacts remain visible after save and cannot be retaken as a draft',async()=>{
  const f=fixture(); f.ui.sync(false,true,{}); await f.ui.open();
  for(let i=0;i<3;i++){f.get('bench-confirm').checked=true; await f.get('bench-capture-'+i).click();}
  f.get('bench-save-confirm').checked=true; await f.get('bench-save').click();
  for(let i=0;i<3;i++) {assert.equal(f.get('bench-point-'+i).textContent,'Captured'); assert.equal(f.get('bench-retake-'+i).disabled,true);}
  f.ui.sync(false,false,{});f.state.review_required=true;f.ui.sync(false,true,{});await f.ui.open();
  assert.equal(f.get('bench-point-0').textContent,'Captured');
  assert.equal(f.previews.at(-1),null);
});

test('redrawing an unchanged estimate reuses its triangle buffer',()=>{
  const f=viewerFixture(), estimate={label:'A',points:[[0,0,0],[.1,0,0],[0,.1,0]],plane:{normal:[0,0,1],offset_m:0}};
  f.render.scene([{label:'A',pose:{}}]); f.render.benchEstimate(estimate);
  const before=f.counts(); f.render.benchEstimate(structuredClone(estimate));
  assert.deepEqual(f.counts(),before);
  f.render.benchEstimate({...estimate,points:[[0,0,0],[.2,0,0],[0,.1,0]]});
  assert.equal(f.counts().created,before.created+1);assert.equal(f.counts().deleted,before.deleted+1);
});

test('a settings identity change clears a previously captured draft preview',async()=>{
  const f=fixture(); f.ui.sync(false,true,{profiles:{A:{id:'first'}}}); await f.ui.open();
  f.get('bench-confirm').checked=true; await f.get('bench-capture-0').click();
  assert.equal(f.previews.at(-1).points[0][0],0);
  f.ui.sync(false,true,{profiles:{A:{id:'changed'}}});
  await new Promise(resolve=>setImmediate(resolve));
  assert.equal(f.get('bench-point-0').textContent,'Not captured');
  assert.equal(f.get('bench-save').disabled,true);
  assert.equal(f.previews.at(-1).points.length,0);
});


test('optional check remains disabled when three captured contacts cannot form a plane',async()=>{
  const f=fixture('A',()=>{throw new Error('Contacts must be at least 50 mm apart.');});
  f.ui.sync(false,true,{}); await f.ui.open();
  for(let i=0;i<3;i++){f.get('bench-confirm').checked=true; await f.get('bench-capture-'+i).click();}
  assert.match(f.get('bench-status').textContent,/50 mm/);
  assert.equal(f.get('bench-save').disabled,true);
  assert.equal(f.get('bench-capture-3').disabled,true);
});
