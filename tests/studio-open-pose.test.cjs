const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
function fixture(){
 const nodes=new Map(),calls=[],frames=[],clearances=[],busy=[],arms=[],errors=[],timers=new Map();let next=0,confirm=true,confirmations=0,review,runStarts=0,stopAtFrame=0, responder;
 const get=id=>{if(!nodes.has(id))nodes.set(id,{hidden:false,disabled:false,textContent:'',setAttribute(){}});return nodes.get(id);};
 const prepared={token:'open-review',plan:{outcome:'checked',steps:[{joint:'elbow_flex',raw_target:2047,target:0}],total_count:1,criteria:{max_step:3,tolerance:.5,hold_ms:500,band_percent:.5},start_raw:{elbow_flex:2030},targets_raw:{elbow_flex:2047}},model_poses:[{elbow_flex:1},{elbow_flex:0}]};
 const result={running:false,arm:{label:'A',pose:{'elbow_flex.pos':0}},model_pose:{elbow_flex:0},report:{outcome:'completed',final_pose:{elbow_flex:2047},steps:[{}],comparison:{matched:true}}};
 const ctx=vm.createContext({JOINTS:{elbow_flex:'Elbow flex',shoulder_lift:'Shoulder lift',gripper:'Gripper'},SO101_ROUTE_SETTINGS:{limits:{shoulder_lift:[-59.89,140.1],gripper:[0,100]},gripperAngles:[-.174533,1.74533]},setTimeout(fn,ms){if(ms===80){fn();return 0;}timers.set(++next,{fn,ms});return next;},clearTimeout(id){timers.delete(id);}});
 vm.runInContext(fs.readFileSync(__dirname+'/../studio-open-pose.js','utf8')+'\nthis.create=createOpenPoseUI;',ctx);
 let ui;
 ui=ctx.create({label:'A',get,api:async(action,data)=>{calls.push([action,data]);if(responder){const response=responder(action,data);if(response!==undefined)return response;}if(action==='open-pose-prepare')return prepared;if(action==='open-pose-run'||action==='open-pose-status')return result;return {};},setBusy(value){busy.push(value);},render(pose,highlight){frames.push([pose,highlight]);clearances.push(get('open-pose-clearance').textContent);if(stopAtFrame&&frames.length===stopAtFrame)void get('open-pose-stop').onclick();},onArm:arm=>arms.push(arm),onError:message=>errors.push(message),onRunStart(){runStarts++;},confirm:async(message,title,guide)=>{review={message,title,guide,lastFrame:frames.at(-1)};confirmations++;return confirm;}});
 ui.sync(false,true);return {ui,get,calls,frames,clearances,busy,arms,errors,prepared,result,cancelConfirm(){confirm=false;},confirmations:()=>confirmations,review:()=>review,runStarts:()=>runStarts,setResponder(fn){responder=fn;},async timer(ms){const entry=[...timers].find(([,timer])=>timer.ms===ms);assert.ok(entry);timers.delete(entry[0]);await entry[1].fn();},stopPreview(frame=1){stopAtFrame=frame;}};
}
test('open pose operation failure notifies and cancellation does not',async()=>{const f=fixture();f.prepared.model_poses=[];await f.get('reach-open-pose').onclick();assert.match(f.errors[0],/preview is incomplete/i);const g=fixture();g.cancelConfirm();await g.get('reach-open-pose').onclick();assert.deepEqual(g.errors,[]);});
test('Reach open pose previews every bounded frame before one confirmation and one run',async()=>{const f=fixture();await f.get('reach-open-pose').onclick();assert.equal(f.confirmations(),1);assert.equal(f.frames[0][0],f.prepared.model_poses[0]);assert.equal(f.frames[1][0],f.prepared.model_poses[1]);assert.deepEqual(f.calls.map(c=>c[0]),['open-pose-prepare','open-pose-previewed','open-pose-run']);assert.equal(f.calls.at(-1)[1].confirmed,true);assert.equal(f.calls.at(-1)[1].token,'open-review');assert.deepEqual(f.busy,[true,false]);assert.equal(f.arms.length,1);assert.match(f.get('open-pose-status').textContent,/reached|verified/i);});
test('cancelled confirmation invalidates the offer and never runs or saves rest',async()=>{const f=fixture();f.cancelConfirm();await f.get('reach-open-pose').onclick();assert.equal(f.calls.some(c=>c[0]==='open-pose-run'),false);assert.equal(f.calls.at(-1)[0],'open-pose-cancel');assert.equal(f.calls.some(c=>c[0]==='save-rest'),false);});
test('Stop during preview prevents preview authorization and every motor command',async()=>{const f=fixture();f.stopPreview();await f.get('reach-open-pose').onclick();assert.equal(f.calls.some(c=>c[0]==='open-pose-previewed'),false);assert.equal(f.calls.some(c=>c[0]==='open-pose-run'),false);assert.equal(f.confirmations(),0);assert.ok(f.calls.some(c=>c[0]==='stop'));assert.match(f.get('open-pose-status').textContent,/preview again/i);});
test('disconnected or externally locked cards disable Reach while active Stop remains available',()=>{const f=fixture();f.ui.sync(false,false);assert.equal(f.get('reach-open-pose').disabled,true);f.ui.sync(true,true);assert.equal(f.get('reach-open-pose').disabled,true);f.ui.sync(false,true);assert.equal(f.get('reach-open-pose').disabled,false);});

test('already aligned response performs no confirmation, preview authorization, torque or run',async()=>{const f=fixture();f.prepared.already_reached=true;f.prepared.token=null;f.prepared.plan.steps=[];f.prepared.plan.total_count=0;f.prepared.model_poses=[{elbow_flex:0}];await f.get('reach-open-pose').onclick();assert.deepEqual(f.calls.map(c=>c[0]),['open-pose-prepare']);assert.equal(f.confirmations(),0);assert.match(f.get('open-pose-status').textContent,/read-only check.*already.*±0.5%.*requested no movement or torque/is);});
test('Stop while preparation is awaiting prevents authorization and motion after the reply arrives',async()=>{const f=fixture();let resolve;f.setResponder(action=>action==='open-pose-prepare'?new Promise(r=>{resolve=r;}):undefined);const started=f.get('reach-open-pose').onclick();await Promise.resolve();assert.equal(f.get('open-pose-stop').hidden,false);await f.get('open-pose-stop').onclick();resolve(f.prepared);await started;assert.equal(f.calls.some(c=>c[0]==='open-pose-previewed'||c[0]==='open-pose-run'),false);assert.deepEqual(f.busy,[true,false]);assert.match(f.get('open-pose-status').textContent,/preview again/i);});
test('run polling shows held countdown and Stop remains active without saving rest',async()=>{const f=fixture();let finish;const warning={running:true,phase:'warning',warning:{joint:'elbow_flex',target:0,raw_target:2047,holding:true,delay_ms:5000,deadline_ms:Date.now()+4000},progress:{completed:0,total:1},arm:{label:'A',holding:true,pose:{'elbow_flex.pos':1}},model_pose:{elbow_flex:1}};f.setResponder(action=>action==='open-pose-run'?new Promise(r=>{finish=r;}):action==='open-pose-status'?warning:undefined);const started=f.get('reach-open-pose').onclick();while(!finish)await Promise.resolve();assert.equal(f.get('open-pose-stop').disabled,false);await f.timer(200);assert.match(f.get('open-pose-status').textContent,/Holding verified.*moving in [1-5] seconds/);await f.get('open-pose-stop').onclick();finish({...f.result,report:{outcome:'stopped',error:'Stopped'}});await started;assert.match(f.get('open-pose-status').textContent,/stopped/);assert.equal(f.calls.some(c=>c[0]==='save-rest'),false);});
test('program invalidation during preview stops and cancels rather than authorizing stale movement',async()=>{const f=fixture();let resolve;f.setResponder(action=>action==='open-pose-prepare'?new Promise(r=>{resolve=r;}):undefined);const started=f.get('reach-open-pose').onclick();await Promise.resolve();f.ui.invalidate();resolve(f.prepared);await started;assert.equal(f.calls.some(c=>c[0]==='open-pose-run'),false);assert.ok(f.calls.some(c=>c[0]==='stop'));});

test('initial verified-hold countdown has no motor target and cannot throw or invent a highlight',async()=>{const f=fixture();let finish;const held={running:true,phase:'holding',warning:{holding:true,delay_ms:5000,deadline_ms:Date.now()+4500},arm:{label:'A',holding:true},model_pose:{elbow_flex:1}};f.setResponder(action=>action==='open-pose-run'?new Promise(r=>{finish=r;}):action==='open-pose-status'?held:undefined);const started=f.get('reach-open-pose').onclick();while(!finish)await Promise.resolve();await f.timer(200);assert.match(f.get('open-pose-status').textContent,/Holding verified.*first movement in [1-5] seconds/);assert.equal(f.frames.at(-1)[1],undefined);held.warning.deadline_ms=Date.now()-1;await f.timer(200);assert.match(f.get('open-pose-status').textContent,/checking live feedback/);finish(f.result);await started;});

test('an incomplete 3D preview cancels its offer without authorization or motion',async()=>{const f=fixture();f.prepared.model_poses=[];await f.get('reach-open-pose').onclick();assert.equal(f.calls.some(c=>c[0]==='open-pose-previewed'||c[0]==='open-pose-run'),false);assert.equal(f.calls.at(-1)[0],'open-pose-cancel');assert.match(f.get('open-pose-status').textContent,/preview is incomplete/);});

test('frontend deployment preview is invalidated only when an approved actual run starts',async()=>{const f=fixture();await f.get('reach-open-pose').onclick();assert.equal(f.runStarts(),1);const cancelled=fixture();cancelled.cancelConfirm();await cancelled.get('reach-open-pose').onclick();assert.equal(cancelled.runStarts(),0);const aligned=fixture();aligned.prepared.already_reached=true;aligned.prepared.plan.steps=[];aligned.prepared.plan.total_count=0;aligned.prepared.model_poses=[{}];await aligned.get('reach-open-pose').onclick();assert.equal(aligned.runStarts(),0);});

test('failed reach displays the stationary motor diagnosis and keeps final measured feedback',async()=>{
 const f=fixture();f.result.report={outcome:'failed',error:'A stationary joint left the saved rest tolerance during movement: Wrist flex measured 1.00° (2058 ticks), expected 0.00° (2047 ticks), error 1.00°, tolerance 0.50°.'};
 await f.get('reach-open-pose').onclick();
 assert.match(f.get('open-pose-status').textContent,/failed.*Wrist flex.*measured.*expected.*error.*tolerance/s);
 assert.equal(f.errors.length,1);assert.match(f.errors[0],/failed.*Wrist flex/s);
 assert.equal(f.frames.at(-1)[0],f.result.model_pose);assert.equal(f.arms.at(-1),f.result.arm);
 assert.equal(f.calls.filter(([action])=>action==='open-pose-run').length,1);
});

test('first-use confirmation compares the measured pose after preview and approves its fingerprint once', async () => {
  const f = fixture();
  Object.assign(f.prepared, {requires_model_match:true, profile_fingerprint:'registration-A', contract:'nominal_supervised_then_full_envelope',
    recovery_label:'Recovery under supervision', nominal_initial_clearance_m:-.0026, ordinary_minimum_m:.0104,
    minimum_clearance_m:-.0386, closest_link:'moving_jaw_so101_v1_link', bench:{model_match:'unverified'}});
  await f.get('reach-open-pose').onclick();
  const review = f.review();
  assert.equal(review.lastFrame[0],f.prepared.model_poses[0]);
  assert.equal(review.guide.pose,f.prepared.model_poses[0]);
  assert.match(review.title,/model matches/i);
  assert.match(review.message,/Recovery under supervision/);
  assert.match(review.message,/nominal[^\n]*-2.6 mm/i);
  assert.match(review.message,/ordinary[^\n]*10.4 mm/i);
  assert.match(review.message,/diagnostic[^\n]*-38.6 mm/i);
  assert.match(review.message,/jaw/i);
  assert.equal(f.calls.at(-1)[1].model_match_confirmed,true);
  assert.equal(f.calls.at(-1)[1].profile_fingerprint,'registration-A');
  assert.equal(f.confirmations(),1);
});

test('unmatched zero-edge pose reviews its read-only token and never starts holding or saves rest', async () => {
  const f = fixture();
  Object.assign(f.prepared,{token:null,review_token:'read-only',already_reached:true,requires_model_match:true,profile_fingerprint:'zero'});
  f.prepared.plan.steps=[]; f.prepared.plan.total_count=0; f.prepared.model_poses=[{elbow_flex:0}];
  f.result.already_reached=true;
  await f.get('reach-open-pose').onclick();
  assert.deepEqual(f.calls.map(([name])=>name),['open-pose-prepare','open-pose-previewed','open-pose-run']);
  assert.equal(f.calls.at(-1)[1].token,'read-only');
  assert.equal(f.runStarts(),0);
  assert.match(f.get('open-pose-status').textContent,/no movement or torque/i);
});

test('unchecked route shows backend diagnosis and measured pose without authorizing a review', async () => {
  const f = fixture();
  Object.assign(f.prepared,{token:null,plan:{outcome:'no_checked_route',reason:'contact too deep',steps:[]},model_poses:[{elbow_flex:12}]});
  await f.get('reach-open-pose').onclick();
  assert.deepEqual(f.calls.map(([name])=>name),['open-pose-prepare']);
  assert.equal(f.confirmations(),0);
  assert.match(f.get('open-pose-status').textContent,/contact too deep/);
  assert.equal(f.errors.length,1);assert.match(f.errors[0],/No checked route.*contact too deep/);
  assert.equal(f.frames.at(-1)[0],f.prepared.model_poses[0]);
  assert.match(JSON.parse(f.get('verification-feedback').textContent).record_status,/snapshot.*preview.*not live/i);
});

test('completed open-pose report identifies its feedback as a run snapshot, not live',async()=>{
  const f=fixture();await f.get('reach-open-pose').onclick();
  const record=JSON.parse(f.get('verification-feedback').textContent);
  assert.match(record.record_status,/snapshot.*run.*not live/i);
  assert.equal(record.final_raw.elbow_flex,2047);
});

test('model-limit refusal identifies the projected starting angle, limits and uncertainty without authorizing movement', async () => {
  const f = fixture();
  const angle = -68.99185543974347;
  Object.assign(f.prepared,{token:null,plan:{outcome:'no_checked_route',reason:'shoulder_lift outside registered model limits',steps:[]},
    model_poses:[{shoulder_lift:angle}], bench:{model_match:'unverified',reasons:['shoulder_lift outside registered model limits']},
    registration:{tracking_rad:{shoulder_lift:Math.PI/360}}});
  await f.get('reach-open-pose').onclick();
  const status=f.get('open-pose-status').textContent;
  assert.match(status,/No checked route/);
  assert.match(status,/Shoulder lift/);
  assert.match(status,/projected starting angle.*-68\.99°/i);
  assert.match(status,/model range.*-59\.89.*140\.10°/i);
  assert.match(status,/0\.50° uncertainty/i);
  assert.match(status,/rounded/i);
  assert.match(status,/calibration.*direction.*model mapping/i);
  assert.match(status,/unverified/i);
  assert.deepEqual(f.calls.map(([name])=>name),['open-pose-prepare']);
  assert.equal(f.confirmations(),0);
  const record=JSON.parse(f.get('verification-feedback').textContent);
  assert.equal(record.model_limit_diagnostics[0].projected_angle,angle);
});

test('missing model-limit details retain the original refusal without inventing numbers', async () => {
  const f=fixture();
  Object.assign(f.prepared,{token:null,plan:{outcome:'no_checked_route',reason:'shoulder_lift outside registered model limits',steps:[]},
    model_poses:[{shoulder_lift:-68.99}],bench:{reasons:['shoulder_lift outside registered model limits']},registration:{}});
  await f.get('reach-open-pose').onclick();
  assert.equal(f.get('open-pose-status').textContent,'No checked route · shoulder_lift outside registered model limits');
  assert.deepEqual(JSON.parse(f.get('verification-feedback').textContent).model_limit_diagnostics,[]);
  assert.deepEqual(f.calls.map(([name])=>name),['open-pose-prepare']);
});

test('gripper model-limit diagnosis distinguishes model jaw aperture from calibration-based controller percent', async () => {
  const f=fixture();
  Object.assign(f.prepared,{token:null,plan:{outcome:'no_checked_route',reason:'gripper outside registered model limits',steps:[]},
    model_poses:[{gripper:100.2}],bench:{reasons:['gripper outside registered model limits']},
    registration:{tracking_rad:{gripper:Math.PI/360}}});
  await f.get('reach-open-pose').onclick();
  const status=f.get('open-pose-status').textContent;
  assert.match(status,/projected model jaw aperture 100\.20%/i);
  assert.match(status,/model aperture range 0\.00 to 100\.00%/i);
  assert.match(status,/0\.45 percentage points uncertainty/i);
  assert.match(status,/different from.*calibration-based controller percent/i);
  assert.doesNotMatch(status,/projected starting angle/i);
});

test('a failed new read marks the previous open-pose diagnostic historical without deleting it', async () => {
  const f=fixture();
  Object.assign(f.prepared,{token:null,plan:{outcome:'no_checked_route',reason:'contact too deep',steps:[]},model_poses:[{}]});
  await f.get('reach-open-pose').onclick();
  f.setResponder(action=>{if(action==='open-pose-prepare')throw Error('Encoder read failed');});
  await f.get('reach-open-pose').onclick();
  const record=JSON.parse(f.get('verification-feedback').textContent);
  assert.match(record.record_status,/historical.*new.*read/i);
  assert.match(record.record_status,/snapshot.*preview.*not live/i);
  assert.equal(record.outcome,'no_checked_route');
  assert.match(f.get('open-pose-status').textContent,/Encoder read failed/);
});

test('disconnect marks only this open-pose record historical, preserving other verification feedback', async () => {
  const f=fixture();
  Object.assign(f.prepared,{token:null,plan:{outcome:'no_checked_route',reason:'contact too deep',steps:[]},model_poses:[{}]});
  await f.get('reach-open-pose').onclick();
  f.ui.sync(false,false);
  assert.match(JSON.parse(f.get('verification-feedback').textContent).record_status,/historical.*disconnect/i);
  f.get('verification-feedback').textContent='separately owned verification evidence';
  f.ui.sync(false,true);f.ui.sync(false,false);
  assert.equal(f.get('verification-feedback').textContent,'separately owned verification evidence');
});

test('disconnect during a run retains its eventual failure evidence as historical', async () => {
  const f=fixture();let finish;
  f.setResponder(action=>action==='open-pose-run'?new Promise(resolve=>{finish=resolve;}):undefined);
  const running=f.get('reach-open-pose').onclick();
  while(!finish)await Promise.resolve();
  f.ui.sync(false,false);
  finish({...f.result,report:{outcome:'failed',error:'connection lost',final_pose:null,steps:[]}});
  await running;
  const record=JSON.parse(f.get('verification-feedback').textContent);
  assert.match(record.record_status,/historical.*disconnect/i);
  assert.equal(record.error,'connection lost');
  assert.equal(record.outcome,'failed');
});

test('goal-only model-limit refusal is not described as a starting pose fault', async () => {
  const f=fixture();
  Object.assign(f.prepared,{token:null,plan:{outcome:'no_checked_route',reason:'Goal outside ordinary tabletop envelope: shoulder_lift outside registered model limits',steps:[]},
    model_poses:[{shoulder_lift:40}],bench:{reasons:[]},registration:{tracking_rad:{shoulder_lift:Math.PI/360}}});
  await f.get('reach-open-pose').onclick();
  assert.doesNotMatch(f.get('open-pose-status').textContent,/projected starting angle/i);
  assert.deepEqual(f.calls.map(([name])=>name),['open-pose-prepare']);
});

test('failure disclosure preserves the last measured pose, separate decisive sample, and actual target', async () => {
  const f=fixture();
  f.result.report={outcome:'failed',error:'tracking failure',final_pose:{elbow_flex:2032},
    final_snapshot:{motion_failure:{actual_raw:{elbow_flex:2040},targets_raw:{elbow_flex:2047},reason:'tracking failure'}},steps:[]};
  await f.get('reach-open-pose').onclick();
  const details=JSON.parse(f.get('verification-feedback').textContent);
  assert.equal(details.final_raw.elbow_flex,2032);
  assert.equal(details.error_ticks.elbow_flex,-15);
  assert.equal(details.motion_failure.actual_raw.elbow_flex,2040);
  assert.equal(details.targets_raw.elbow_flex,2047);
});

test('measured clearance uses the static sample and the preview uses the checked corridor', async () => {
  const f=fixture();
  Object.assign(f.prepared,{bench:{conservative_clearance_m:.014343,closest_link:'gripper_link'},ordinary_minimum_m:.013671});
  Object.assign(f.prepared.plan.steps[0],{kind:'ordinary',bounds:{minimum_m:.013671,closest_link:'moving_jaw_so101_v1_link'}});
  f.result.bench={conservative_clearance_m:.015,closest_link:'wrist_flex_link'};
  await f.get('reach-open-pose').onclick();
  assert.match(f.clearances[0],/measured start.*static.*14\.3 mm/i);
  assert.match(f.clearances[1],/checked ordinary edge.*full-corridor minimum 13\.7 mm/i);
  assert.match(f.clearances.at(-1),/final measured sample.*static.*15\.0 mm/i);
  assert.match(f.clearances.at(-1),/checked ordinary route.*full-corridor minimum 13\.7 mm/i);
  assert.equal(f.frames.at(-1)[1].closestLink,'wrist_flex_link');
});

test('failed final encoder read removes the stale point estimate and closest link', async () => {
  const f=fixture();
  f.result.bench={conservative_clearance_m:.012,closest_link:'gripper_link'};
  f.result.report={outcome:'failed',error:'serial read failed',final_pose:null,final_read_error:'serial read failed',steps:[]};
  await f.get('reach-open-pose').onclick();
  assert.match(f.get('open-pose-status').textContent,/failed.*serial read failed/);
  assert.match(f.get('open-pose-clearance').textContent,/final clearance unavailable.*final encoder read failed/i);
  assert.doesNotMatch(f.get('open-pose-clearance').textContent,/12\.0 mm|closest buffered link|current/i);
  assert.equal(f.frames.at(-1)[1]?.closestLink,undefined);
  const details=JSON.parse(f.get('verification-feedback').textContent);
  assert.equal(details.final_raw,null);
  assert.equal(details.final_read_error,'serial read failed');
});

test("incomplete fault scan distinguishes unavailable fault clearance and later final sample",async()=>{
  const f=fixture();
  f.result.report={outcome:"failed",error:"status 0x20",final_pose:{elbow_flex:2469},final_read_at:200,
    final_snapshot:{motion_failure:{measurement_source:"incomplete_scan",actual_raw:{elbow_flex:2467}}},steps:[]};
  await f.get("reach-open-pose").onclick();
  const details=JSON.parse(f.get("verification-feedback").textContent);
  assert.match(details.fault_clearance,/unavailable.*incomplete/i);
  assert.equal(details.final_read_at,200);
});

test("a countdown fault does not highlight the first unissued displacement",async()=>{
  const f=fixture();
  f.result.report={outcome:"failed",error:"Wrist flex status 0x10",final_pose:{elbow_flex:2075},
    final_snapshot:{motion_failure:{phase:"holding_countdown",measurement_source:"incomplete_scan",
      targets_raw:{},actual_raw:{wrist_flex:2051}}},steps:[]};
  await f.get("reach-open-pose").onclick();
  assert.equal(f.frames.at(-1)[1]?.joint,undefined);
});

test('read-only Stop failure survives preview cleanup',async()=>{
 const f=fixture();let resolve;
 f.setResponder(action=>action==='open-pose-prepare'?new Promise(r=>resolve=r):
   action==='stop'?Promise.reject(Error('Stop register read failed')):undefined);
 const preview=f.get('reach-open-pose').onclick();await Promise.resolve();
 await f.get('open-pose-stop').onclick();resolve(f.prepared);await preview;
 assert.match(f.get('open-pose-status').textContent,/Stop register read failed/);
 assert.match(f.get('open-pose-status').textContent,/preview again/i);
});

test('preparation shows loading beside an available Stop until a route response arrives', async () => {
  const f=fixture(); let resolve, finish;
  f.setResponder(action=>action==='open-pose-prepare'?new Promise(r=>resolve=r):action==='open-pose-previewed'?new Promise(r=>finish=r):undefined);
  assert.equal(f.get('open-pose-loading').hidden,true);
  const started=f.get('reach-open-pose').onclick();
  assert.equal(f.get('open-pose-loading').hidden,false);
  assert.equal(f.get('open-pose-stop').hidden,false);
  assert.equal(f.get('open-pose-stop').disabled,false);
  resolve(f.prepared);
  while(!finish) await Promise.resolve();
  assert.equal(f.get('open-pose-loading').hidden,true);
  assert.match(f.get('open-pose-status').textContent,/preview only/i);
  finish({}); await started;
  assert.equal(f.get('open-pose-loading').hidden,true);
});

test('preparation errors, Stop and disconnect clear the loading indicator', async () => {
  const error=fixture(); error.setResponder(action=>action==='open-pose-prepare'?Promise.reject(Error('Read failed')):undefined);
  await error.get('reach-open-pose').onclick();
  assert.equal(error.get('open-pose-loading').hidden,true);
  assert.match(error.get('open-pose-status').textContent,/Read failed/);
  for (const disconnect of [false,true]) {
    const f=fixture(); let resolve;
    f.setResponder(action=>action==='open-pose-prepare'?new Promise(r=>resolve=r):undefined);
    const started=f.get('reach-open-pose').onclick();
    assert.equal(f.get('open-pose-loading').hidden,false);
    if (disconnect) f.ui.sync(false,false); else await f.get('open-pose-stop').onclick();
    assert.equal(f.get('open-pose-loading').hidden,true);
    resolve(f.prepared); await started;
    assert.equal(f.get('open-pose-loading').hidden,true);
    assert.equal(f.calls.some(([name])=>name==='open-pose-previewed'||name==='open-pose-run'),false);
  }
});


test('Stop during a preview restores its measured start and removes the checked-edge annotation', async () => {
  const f=fixture();
  f.prepared.bench={conservative_clearance_m:.014,closest_link:'gripper_link'};
  Object.assign(f.prepared.plan.steps[0],{kind:'ordinary',bounds:{minimum_m:.012,closest_link:'gripper_link'}});
  f.stopPreview(2); await f.get('reach-open-pose').onclick();
  assert.equal(f.frames.at(-1)[0],f.prepared.model_poses[0]);
  assert.doesNotMatch(f.get('open-pose-clearance').textContent,/checked ordinary edge/i);
  assert.match(f.get('open-pose-clearance').textContent,/measured start.*not live/i);
  assert.match(JSON.parse(f.get('verification-feedback').textContent).record_status,/snapshot.*not live/i);
});

test('preparation and preflight Stop label any prior viewer image as not live until a new pose arrives', async () => {
  const f=fixture(); await f.get('reach-open-pose').onclick();
  let resolve; f.setResponder(action=>action==='open-pose-prepare'?new Promise(r=>resolve=r):undefined);
  const started=f.get('reach-open-pose').onclick();
  assert.match(f.get('open-pose-status').textContent,/viewer.*earlier pose.*not live/i);
  await f.get('open-pose-stop').onclick();
  assert.match(f.get('open-pose-status').textContent,/viewer.*earlier pose.*not live/i);
  resolve(f.prepared); await started;
  assert.match(f.get('open-pose-status').textContent,/viewer.*earlier pose.*not live/i);
  f.setResponder(()=>undefined); await f.get('reach-open-pose').onclick();
  assert.doesNotMatch(f.get('open-pose-status').textContent,/earlier pose/i);
});

test('preparation failure retains a not-live warning for any earlier viewer image', async () => {
  const f=fixture(); await f.get('reach-open-pose').onclick();
  f.setResponder(action=>action==='open-pose-prepare'?Promise.reject(Error('Encoder read failed')):undefined);
  await f.get('reach-open-pose').onclick();
  assert.match(f.get('open-pose-status').textContent,/encoder read failed/i);
  assert.match(f.get('open-pose-status').textContent,/viewer.*earlier pose.*not live/i);
});

test('model-limit diagnostics report benchLimits and benchJawAngles converted to viewer percent when configured', async () => {
  const f=fixture();
  Object.assign(f.prepared,{token:null,plan:{outcome:'no_checked_route',reason:'shoulder_lift outside registered model limits, gripper outside registered model limits',steps:[]},
    model_poses:[{shoulder_lift:-85.0,gripper:-6.0}],bench:{model_match:'unverified',reasons:['shoulder_lift outside registered model limits','gripper outside registered model limits']},
    registration:{tracking_rad:{shoulder_lift:Math.PI/360,gripper:Math.PI/360}}});
  const nodes=new Map(),calls=[],errors=[];
  const get=id=>{if(!nodes.has(id))nodes.set(id,{hidden:false,disabled:false,textContent:'',setAttribute(){}});return nodes.get(id);};
  const ctx=vm.createContext({JOINTS:{elbow_flex:'Elbow flex',shoulder_lift:'Shoulder lift',gripper:'Gripper'},
    SO101_ROUTE_SETTINGS:{limits:{shoulder_lift:[-59.89,140.1],gripper:[0,100]},benchLimits:{shoulder_lift:[-79.89,160.11],gripper:[0,100]},
      gripperAngles:[-0.174533,1.74533],benchJawAngles:[-0.261799,2.530727]},setTimeout(fn,ms){fn();return 0;},clearTimeout(){}});
  vm.runInContext(fs.readFileSync(__dirname+'/../studio-open-pose.js','utf8')+'\nthis.create=createOpenPoseUI;',ctx);
  const ui=ctx.create({label:'A',get,api:async()=>f.prepared,setBusy(){},render(){},onError:m=>errors.push(m),confirm:async()=>false});
  ui.sync(false,true);
  await get('reach-open-pose').onclick();
  const status=get('open-pose-status').textContent;
  assert.match(status,/Shoulder lift:.*-85\.00°.*-79\.89 to 160\.11°/);
  assert.match(status,/Gripper:.*-6\.00%.*-4\.55 to 140\.91%/);
  assert.match(status,/0\.45 percentage points uncertainty/);
  const diag=JSON.parse(get('verification-feedback').textContent).model_limit_diagnostics;
  assert.deepEqual(diag[0].limits,[-79.89,160.11]);
  assert.ok(Math.abs(diag[1].limits[0]-(-4.54545))<0.01 && Math.abs(diag[1].limits[1]-140.90909)<0.01);
});
