const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const studio=fs.readFileSync(__dirname+'/../studio.js','utf8'),helpers=fs.readFileSync(__dirname+'/../studio-arm-config.js','utf8');
function fixture(accept=true){
 const nodes=new Map(),actions={},calls=[],downloads=[],prompts=[];const get=id=>{if(!nodes.has(id))nodes.set(id,{value:id==='program-name'?'route':'',textContent:'',hidden:false,disabled:false,open:false,showModal(){this.open=true},close(){this.open=false},classList:{toggle(){}}});return nodes.get(id)};
 const stale=Object.assign(new Error('stale'),{code:'STALE_BENCH_MAPS',bench_maps:{B:{id:'old-b'}}});
 const ctx=vm.createContext({get,hook:(id,fn)=>actions[id]=fn,code:{value:'move()'},activeMode:'dual',downloadPython:(...x)=>downloads.push(x),armConfigSource:(s,c)=>JSON.stringify(c),
 api:async(action,data)=>{calls.push([action,data]);if(!data.omit_bench_maps)throw stale;return action==='export-lerobot'?{code:'generated'}:{configurations:{A:{bench_map:{status:'estimate_unverified'}},B:{}}}},
 confirmAction:async message=>{prompts.push(message);return accept},attachPythonEditor:()=>({refresh(){}})});
 vm.runInContext(helpers.slice(0,helpers.indexOf('function createArmTuningUI(')),ctx);
 vm.runInContext(studio.slice(studio.indexOf('hook("program-download"'),studio.indexOf('function generatedCode()')),ctx);
 return {get,actions,calls,downloads,prompts};
}
test('program download confirms stale omission and retains the matching map',async()=>{
 const f=fixture();await f.actions['program-download']();assert.equal(f.prompts.length,1);assert.match(f.prompts[0],/Arm B.*without/i);assert.equal(f.calls[1][1].omit_bench_maps.B.id,'old-b');const out=JSON.parse(f.downloads[0][0]);assert.equal(out.A.bench_map.status,'estimate_unverified');assert.equal(out.B.bench_map,undefined);
});
test('cancelling omission prevents program download',async()=>{const f=fixture(false);await f.actions['program-download']();assert.equal(f.prompts.length,1);assert.equal(f.calls.length,1);assert.equal(f.downloads.length,0)});
test('Python generation uses the reviewed omission and cancellation closes the dialog',async()=>{
 const accepted=fixture();await accepted.get('generate-function').onclick();assert.equal(accepted.calls[1][0],'export-lerobot');assert.equal(accepted.calls[1][1].omit_bench_maps.B.id,'old-b');assert.equal(accepted.get('export-code').value,'generated');
 const cancelled=fixture(false);await cancelled.get('generate-function').onclick();assert.equal(cancelled.calls.length,1);assert.equal(cancelled.get('export-dialog').open,false);
});
