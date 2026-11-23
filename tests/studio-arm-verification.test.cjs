const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const joints=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
function fixture(){
 const nodes=new Map(), calls=[],frames=[];let confirmed=true;
 const node=()=>({value:'',textContent:'',checked:true,disabled:false,children:[],append(...n){this.children.push(...n);},setAttribute(){},validity:{valid:true}});
 const get=id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);};
 const settings={schema_version:1,joints,limits:Object.fromEntries(joints.map(j=>[j,[-3,3]])),amplitude:3,tolerance:.5,hold_ms:500,step_size:3,endpoint_inset:.5};
 const ctx=vm.createContext({SERIAL_JOINTS:joints,JOINTS:Object.fromEntries(joints.map(j=>[j,j])),document:{createElement:node},SO101_MODEL:{},createViewer:()=>pose=>frames.push(pose),setTimeout:(fn,ms)=>{if(ms===80)fn();return 1;},clearTimeout(){},confirmAction:async()=>confirmed,downloadArmJSON(){}});
 vm.runInContext(fs.readFileSync(__dirname+'/../studio-arm-verification.js','utf8')+'\nthis.createUI=createArmVerificationUI;',ctx);
 const api=async(action,data)=>{calls.push([action,data]);if(action==='verification-prepare')return {token:'review',settings,plan:{steps:[{joint:'elbow_flex',target:3,raw_target:2000}],total_count:1},model_poses:[{elbow_flex:0},{elbow_flex:3}]};return {name:'Bench A',settings,running:false,current:false};};
 const ui=ctx.createUI({label:'A',get,api,setBusy(){},navigate(){}});
 return {get,ui,calls,frames,cancelConfirm:()=>confirmed=false};
}
test('preview renders reviewed poses before backend preview completion and confirmation runs once',async()=>{
 const f=fixture();await f.ui.refresh();await f.get('verification-preview').onclick();assert.equal(f.frames.length,2);
 assert.equal(f.calls.at(-1)[0],'verification-previewed');await f.get('verification-run').onclick();assert.equal(f.calls.filter(c=>c[0]==='verification-run').length,1);assert.equal(f.calls.find(c=>c[0]==='verification-run')[1].confirmed,true);
});
test('cancelled confirmation sends no run; editing a criterion requires preview again',async()=>{
 const f=fixture();await f.ui.refresh();await f.get('verification-preview').onclick();f.cancelConfirm();await f.get('verification-run').onclick();assert.equal(f.calls.filter(c=>c[0]==='verification-run').length,0);
 f.get('verification-tolerance').oninput();assert.equal(f.get('verification-run').disabled,true);
});
test('disconnected setup disables prerequisites and shows clear next action',async()=>{
 const f=fixture();f.ui.sync(false,false);assert.equal(f.get('verification-save').disabled,true);assert.equal(f.get('verification-preview').disabled,true);assert.equal(f.get('verification-name').disabled,true);assert.match(f.get('verification-status').textContent,/connect/i);
});
