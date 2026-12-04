const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');

function fixture(label = 'A') {
  const nodes = new Map(), calls = [], previews = [];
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
    if (action === 'bench-map-save') state.record = {...state.draft};
    if (action === 'bench-map-review') state.review_required = false;
    return structuredClone(state);
  };
  const context = vm.createContext({BENCH_MAP_MARKER:{id:'gripper-fixed-v1'}, fitBenchMap:()=>({normal:[0,0,1],offset_m:0}), checkBenchMapPoint:(_plane,point)=>point[2]});
  vm.runInContext(fs.readFileSync(__dirname+'/../studio-bench-map.js','utf8'), context);
  const ui = context.createBenchMapUI({label,get,api,viewer: estimate => previews.push(estimate),onChange(){}});
  return {get,calls,previews,ui,state,fail(action){failure=action;}};
}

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
