const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const studio=fs.readFileSync(__dirname+'/../studio.js','utf8');
function fixture({confirm=true,maps={A:{id:'old-a'},B:{id:'old-b'}},arms={A:{bench_map:{id:'new-a'}},B:{bench_map:{id:'new-b'}}}}={}) {
 const node={},calls=[],prompts=[],opened=[];const ctx=vm.createContext({get:()=>node,programStatus:{textContent:''},routeToPython:()=>'',armConfigExecutableSource:()=> 'print(1)',armConfigFromSource:()=>arms,
  api:async(action,data)=>{calls.push([action,data]);if(action==='settings')return {bench_maps:maps};return{}},confirmAction:async(...args)=>{prompts.push(args);return confirm},openCode:(...args)=>opened.push(args)});
 vm.runInContext(studio.slice(studio.indexOf('get("program-file").onchange ='),studio.indexOf('function acceptArms(')),ctx);
 const run=()=>node.onchange({target:{files:[{name:'route.py',size:5,text:async()=> 'source'}],value:'file'}});return {run,calls,prompts,opened,ctx};
}
test('dual metadata asks once and passes the reviewed maps for both arms',async()=>{
 const f=fixture();await f.run();assert.equal(f.prompts.length,1);assert.match(f.prompts[0][0],/A/);assert.match(f.prompts[0][0],/B/);const [,data]=f.calls.find(([a])=>a==='config-import');assert.equal(data.replace,true);assert.equal(data.expected_bench_maps.A.id,'old-a');assert.equal(data.expected_bench_maps.B.id,'old-b');assert.equal(f.opened.length,1);
});
test('declining replacement does not import or open the program',async()=>{
 const f=fixture({confirm:false});await f.run();assert.equal(f.prompts.length,1);assert.equal(f.calls.some(([a])=>a==='config-import'),false);assert.equal(f.opened.length,0);
});
