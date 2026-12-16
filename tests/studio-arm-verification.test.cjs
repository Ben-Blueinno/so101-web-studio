const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const joints=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
function fixture(options={}){
 const nodes=new Map(), calls=[],frames=[],highlights=[],alignmentStates=[],errors=[];let confirmed=true,atRest=true,holding=options.holding??true;
 const node=()=>({value:'',_textContent:'',get textContent(){return this._textContent;},set textContent(value){this._textContent=value;this.children=[];},checked:true,disabled:false,children:[],attributes:{},append(...n){this.children.push(...n);},setAttribute(k,v){this.attributes[k]=v;},validity:{valid:true}});
 const get=id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);};
 const settings={schema_version:1,joints,limits:Object.fromEntries(joints.map(j=>[j,[-3,3]])),amplitude:3,tolerance:.5,hold_ms:500,step_size:3,endpoint_inset:.5};
 const ctx=vm.createContext({createOpenPoseUI:()=>({active:()=>false,sync(){},invalidate(){},clearClearance(){}}),createMidpointReferenceUI:()=>({active:()=>false,sync(active){alignmentStates.push(active);}}),SERIAL_JOINTS:joints,JOINTS:Object.fromEntries(joints.map(j=>[j,j])),document:{createElement:node,createElementNS:node},SO101_MODEL:{},createViewer:()=>(pose,highlight)=>{frames.push(pose);highlights.push(highlight);},setTimeout:(fn,ms)=>{if(ms===80)fn();return 1;},clearTimeout(){},confirmAction:async()=>confirmed,downloadArmJSON(){}});
 vm.runInContext(fs.readFileSync(__dirname+'/../manual-pose-guide.js','utf8'),ctx);
 vm.runInContext(fs.readFileSync(__dirname+'/../studio-arm-verification.js','utf8')+'\nthis.createUI=createArmVerificationUI;',ctx);
 const api=async(action,data)=>{calls.push([action,data]);if(action==='verification-save'&&options.waitForSave)await options.waitForSave();if(action==='stop'&&options.stopFails)throw Error('USB stop acknowledgement failed');if(action==='verification-prepare'&&options.waitForPrepare)await options.waitForPrepare();if(action==='verification-prepare')return {token:'review',settings,plan:{steps:[{joint:'elbow_flex',target:3,raw_target:2000}],total_count:1},model_poses:[{elbow_flex:0},{elbow_flex:3}]};if(action==='verification-run'&&options.waitForRun)await options.waitForRun();return {name:'Bench A',settings:options.empty&&action==='verification-status'?undefined:settings,running:false,current:false,prerequisites:{connected:true,saved_rest:true,tuning_read:true,holding,at_open_reference:true},arm:{at_rest:atRest,bench:{model_match:'confirmed'}}};};
 const ui=ctx.createUI({label:'A',get,api,onError:message=>errors.push(message),setBusy(value){if(options.syncBusy)ui.sync(value,true,false);},navigate(target){calls.push(['navigate',target]);},prepare:async target=>{calls.push(['prepare',target]);return {};}});
 ui.setPrepareVisible(true);
 return {get,ui,calls,frames,highlights,alignmentStates,errors,setAtRest(value){atRest=value;},setHolding(value){holding=value;},cancelConfirm:()=>confirmed=false};
}
test('joint test action failure notifies and leaves the error inline',async()=>{const f=fixture();await f.ui.refresh();const lower=f.get('verification-body').children[0].children[1].children[0];lower.value='';await f.get('verification-preview').onclick();assert.match(f.errors[0],/both limits/i);assert.equal(f.errors[0],f.get('verification-status').textContent);});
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
test('verification links forward each destination without performing a hardware action',()=>{
 const f=fixture();
 for(const target of ['connect','calibration','tuning','hold','rest']) f.get('verification-link-'+target).onclick();
 assert.deepEqual(f.calls,[['navigate','connect'],['navigate','calibration'],['navigate','tuning'],['navigate','hold'],['navigate','rest']]);
});
test('one next action connects first, then previews when preparation is complete',async()=>{
 const f=fixture();f.ui.sync(false,false);assert.equal(f.get('verification-next').textContent,'Connect USB');
 await f.get('verification-next').onclick();assert.ok(f.calls.some(c=>c[0]==='prepare'&&c[1]==='connect'));
 await f.ui.refresh();f.ui.sync(false,true);assert.equal(f.get('verification-next').textContent,'Preview test');
});
test('first preview initializes and saves small settings without a separate save click',async()=>{
 const f=fixture({empty:true});await f.ui.refresh();await f.get('verification-preview').onclick();
 const save=f.calls.find(c=>c[0]==='verification-save');assert.ok(save);assert.equal(save[1].settings,undefined);
 assert.equal(f.calls.at(-1)[0],'verification-previewed');
});

test('clearing one custom limit shows an error instead of silently replacing options',async()=>{
 const f=fixture();await f.ui.refresh();
 const lower=f.get('verification-body').children[0].children[1].children[0];lower.value='';
 await f.get('verification-preview').onclick();
 assert.equal(f.calls.filter(c=>c[0]==='verification-save').length,0);
 assert.match(f.get('verification-status').textContent,/both limits/i);
});

test('movement preview preserves motor highlights when midpoint alignment is inactive',async()=>{
 const f=fixture();await f.ui.refresh();await f.get('verification-preview').onclick();
 assert.equal(f.highlights.at(-1).joint,'elbow_flex');assert.equal(f.highlights.at(-1).mode,'simulation');
});

test('holding at saved rest keeps midpoint alignment available while ready, and operation locks pause it',async()=>{
 const f=fixture();await f.ui.refresh();f.ui.sync(false,true,false);
 assert.equal(f.get('verification-next').textContent,'Preview test');assert.equal(f.alignmentStates.at(-1),true);
 f.ui.sync(true,true,false);assert.equal(f.alignmentStates.at(-1),false);
 f.ui.sync(false,true,false);assert.equal(f.alignmentStates.at(-1),true);
 f.ui.sync(false,false,false);assert.equal(f.alignmentStates.at(-1),false);
});

test('the setup stepper stays on Test during a range excursion away from saved rest', async () => {
 let finishRun;
 const f=fixture({waitForRun:()=>new Promise(resolve=>{finishRun=resolve;})});
 await f.ui.refresh();
 f.ui.sync(false,true,false);
 await f.get('verification-preview').onclick();
 const running=f.get('verification-run').onclick();
 while (!finishRun) await Promise.resolve();
 f.setAtRest(false);
 await f.ui.refresh();
 const stepDuringExcursion=f.get('verification-step-test').attributes['aria-current'];
 f.setAtRest(true);
 finishRun();
 await running;
 assert.equal(stepDuringExcursion,'step');
});

test('the setup action shows a lock only while offering to enable holding torque',async()=>{
 const f=fixture({holding:false});f.ui.sync(false,false,false);
 assert.equal(f.get('verification-next').textContent,'Connect USB');assert.equal(f.get('verification-next').children.length,0);
 await f.ui.refresh();f.ui.sync(false,true,false);
 const button=f.get('verification-next');assert.equal(button.textContent,'Hold current pose');assert.match(button.attributes['aria-label'],/enable holding torque/i);
 assert.equal(button.children.length,1);assert.equal(button.children[0].children[0].attributes.href,'#glyph-lock');
 f.setHolding(true);await f.ui.refresh();f.ui.sync(false,true,false);
 assert.equal(button.textContent,'Preview test');assert.equal(button.attributes['aria-label'],'Preview test');assert.equal(button.children.length,0);
});

test('Stop during test preparation never produces a reviewed token',async()=>{
 let release;
 const f=fixture({waitForPrepare:()=>new Promise(resolve=>{release=resolve;})});
 await f.ui.refresh(); f.ui.sync(false,true,false);
 const preview=f.get('verification-preview').onclick();
 while(!release) await Promise.resolve();
 assert.equal(f.get('verification-stop').disabled,false);
 assert.equal(f.get('verification-stop').hidden,false);
 await f.get('verification-stop').onclick();
 release();await preview;
 assert.equal(f.calls.some(call=>call[0]==='verification-previewed'),false);
 assert.equal(f.get('verification-run').disabled,true);
});

test('polling preserves a test failure until a new explicit action',async()=>{
 const f=fixture(); await f.ui.refresh(); f.ui.sync(false,true,false);
 f.get('verification-body').children[0].children[1].children[0].value='';
 await f.get('verification-preview').onclick();
 const message=f.get('verification-status').textContent;
 f.setAtRest(false); await f.ui.refresh();
 assert.equal(f.get('verification-status').textContent,message);
});

test('name action focuses an enabled input before any operation lock',async()=>{
 const f=fixture({syncBusy:true});await f.ui.refresh();f.ui.sync(false,true,false);
 const name=f.get('verification-name');name.value='';name.oninput();
 let enabledAtFocus;name.focus=()=>{enabledAtFocus=!name.disabled;};
 await f.get('verification-next').onclick();
 assert.equal(enabledAtFocus,true);name.value='Bench A';name.oninput();
 assert.equal(f.get('verification-next').textContent,'Preview test');
});
for(const stopFails of [false,true]) test('Stop during the first setting save reports an idle recovery, stop fault='+stopFails,async()=>{
 let release;
 const f=fixture({empty:true,stopFails,waitForSave:()=>new Promise(resolve=>release=resolve)});
 await f.ui.refresh();f.ui.sync(false,true,false);
 const preview=f.get('verification-preview').onclick();
 while(!release)await Promise.resolve();
 await f.get('verification-stop').onclick();release();await preview;
 f.ui.sync(false,true,false);
 const message=f.get('verification-status').textContent;
 assert.match(message,/preview again/i);assert.doesNotMatch(message,/wait for/i);
 if(stopFails)assert.match(message,/USB stop acknowledgement failed/);
 assert.equal(f.ui.state().reviewed,false);
});
