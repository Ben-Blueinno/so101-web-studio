const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const source = fs.readFileSync(path.join(__dirname, '../studio.js'), 'utf8');
const html = fs.readFileSync(path.join(__dirname, '../index.html'), 'utf8');

function studio(overrides = {}) {
  const nodes = new Map();
  const calls = [];
  const errors = [];
  const handlers = {};
  const help = {};
  const context = vm.createContext({
    get: id => {
      if (!nodes.has(id)) nodes.set(id, {hidden: false});
      return nodes.get(id);
    },
    document:{querySelectorAll:()=>[help]}, deploymentIssue:"", setupMotion:undefined, setupWorkflow:undefined, previewFollowers:[], tabs: [], taskStages: new Map(), armCards: new Map(), modeSelector: {}, code: {},
    previewId: undefined, missingFollowers: [], initialized: true, armSnapshots: {},
    currentStep: undefined, render: true, moving: false, actionPending: false,
    returningToRest: false, compiling: false, simulating: false, calibrating: false,
    pythonEditor: undefined, animation: 0, deploymentStatus: {},
    updateComponentCards() {}, drawPose() {},
    showStudioError: message => errors.push(message),
    hook: (id, callback) => { handlers[id] = callback; },
    selectView: view => calls.push(['view', view]),
    api: async (action, data) => { calls.push([action, data]); return {plan_id: 'plan'}; },
    showStep: step => { context.currentStep = step; },
    ...overrides,
  });
  const controls = source.slice(source.indexOf('function updateControls()'), source.indexOf('function drawScene('));
  const reset = source.slice(source.indexOf('function resetPreview('), source.indexOf('const codeLines'));
  const deploy = source.slice(source.indexOf('hook("deploy",'), source.indexOf('hook("move",'));
  vm.runInContext(controls + reset + deploy, context);
  return {context, nodes, help, calls, errors, prepare: handlers.deploy};
}

test('deployment handoff is beside Play and absent from the deployment panel', () => {
  const simulation = html.slice(html.indexOf('id="program"'), html.indexOf('id="simulation-side-panel"'));
  assert.match(simulation, /id="preview"[\s\S]*?id="deploy"[^>]*hidden/);
  const deployment = html.slice(html.indexOf('id="deployment"'), html.indexOf('id="hardware"'));
  assert.doesNotMatch(deployment, /id="deploy"/);
});

test('handoff stays hidden until a simulation finishes and hides on invalidation', () => {
  const s = studio();
  s.context.updateControls();
  assert.equal(s.nodes.get('deploy').hidden, true);
  s.context.previewId = 'finished-preview';
  s.context.updateControls();
  assert.equal(s.nodes.get('deploy').hidden, false);
  assert.equal(s.nodes.get('deploy').disabled, false);
  s.context.resetPreview(false);
  assert.equal(s.nodes.get('deploy').hidden, true);
});

test('hidden or stale simulation cannot prepare a hardware route', async () => {
  for (const state of [{}, {previewId: 'p', simulating: true}, {previewId: 'p', compiling: true},
    {previewId: 'p', missingFollowers: ['B']}, {previewId: 'p', initialized: false},
    {previewId: 'p', currentStep: {plan_id: 'existing'}}, {previewId: 'p', actionPending: true}]) {
    const s = studio(state);
    await s.prepare();
    assert.deepEqual(s.calls, []);
  }
});

test('valid handoff opens Deployment and prepares exactly that preview without movement', async () => {
  const s = studio({previewId: 'finished-preview'});
  await s.prepare();
  assert.equal(s.calls[0][0], 'view');
  assert.equal(s.calls[0][1], 'deployment');
  assert.equal(s.calls[1][0], 'deploy');
  assert.equal(s.calls[1][1].preview_id, 'finished-preview');
  assert.equal(s.calls.length, 2);
  assert.equal(s.context.currentStep.plan_id, 'plan');
});

test('animation completion unlocks handoff, but a cancelled animation cannot unlock it later', () => {
  for (const cancel of [false, true]) {
    const frames = [];
    const s = studio({initialized: false, previewStatus: {},
      liveModels: () => ({}), drawScene() {}, targetText: () => 'wrist roll',
      routeActions: step => [step], field: () => 'delta', GRIP_HOME: 0,
      requestAnimationFrame: callback => frames.push(callback),
    });
    vm.runInContext(source.slice(source.indexOf('function animate('), source.indexOf('hook("preview",')), s.context);
    s.context.animate({steps: [{follower: 'A', joint: 'wrist_roll', delta: 3}]}, 'finished-preview', ['A']);
    s.context.updateControls();
    assert.equal(s.nodes.get('deploy').hidden, true);
    if (cancel) s.context.resetPreview(false);
    let now = 0;
    while (frames.length) frames.shift()(now += 1000);
    assert.equal(s.nodes.get('deploy').hidden, cancel);
    assert.equal(s.context.previewId, cancel ? undefined : 'finished-preview');
  }
});

test('each Help view has a template and a resolvable title',()=>{
 const html=fs.readFileSync(__dirname+'/../index.html','utf8'),studio=fs.readFileSync(__dirname+'/../studio.js','utf8');
 const titles=Function('return '+studio.match(/const titles = (\{[^;]+\});/)[1])();
 for(const [,view] of html.matchAll(/data-help-view="([^"]+)"/g)){
  assert.ok(html.includes('id="help-'+view+'"'),view+' template');
  assert.ok(titles[view]||new RegExp('data-view="'+view+'"').test(html),view+' title');
 }
});

test('first-use assets share one cache version through compiler and worker',()=>{
 const names=['studio.css','pages-compiler.js','pages-serial.js','arm-config.js','arm-verification.js','pages-arm.js','studio-arm-config.js','studio-arm-verification.js','studio.js'];
 const versions=names.map(name=>html.match(new RegExp(name.replaceAll('.','\\.')+'\\?v=([^" ]+)'))?.[1]);
 assert.equal(new Set(versions).size,1);assert.match(versions[0],/first-use/);
 assert.match(fs.readFileSync(__dirname+'/../pages-compiler.js','utf8'),/workerURL.search = scriptURL.search/);
 assert.match(fs.readFileSync(__dirname+'/../pages-python-worker.js','utf8'),/url.search = self.location.search/);
});

test('verification Help filters dual-arm instructions in single mode',()=>{
 const help=html.match(/<template id="help-verification">([\s\S]*?)<\/template>/)[1];
 const dual=help.match(/<span data-mode="dual">([^<]+)<\/span>/)?.[1];
 assert.ok(dual);assert.match(dual,/A.*B/);
 const single=help.replace(/<span data-mode="dual">[^<]+<\/span>/g,'');
 assert.ok(!single.includes(dual));
});

test('motion disables the help and save dialog launchers for the full route', () => {
  const s = studio({moving:true,setupMotion:{kind:'program'},currentStep:{plan_id:'active'}});
  s.context.updateControls();
  assert.equal(s.help.disabled,true);
  assert.equal(s.nodes.get('program-save').disabled,true);
  assert.equal(s.nodes.get('stop-motion').disabled,false);
  Object.assign(s.context,{moving:false,setupMotion:undefined,currentStep:undefined});
  s.context.updateControls();
  assert.equal(s.help.disabled,false);
  assert.equal(s.nodes.get('program-save').disabled,false);
});

for (const [stopped, reason] of [[true,'Deployment stopped.'], [false,'Bench registration changed.']]) {
  test('failed deployment requires a fresh simulation and preserves '+reason, async () => {
    let reject;
    const s=studio({previewId:'accepted',api:()=>new Promise((_,r)=>{reject=r;})});
    const pending=s.prepare(); s.context.setupMotion.stopped=stopped;
    reject(new Error(reason)); await pending;
    s.context.updateControls();
    assert.equal(s.context.previewId,undefined);
    assert.equal(s.nodes.get('deploy').disabled,true);
    assert.ok(s.context.deploymentStatus.textContent.includes(reason));
    assert.match(s.context.deploymentStatus.textContent,/simulat/i);
    assert.deepEqual(s.errors, stopped ? [] : [s.context.deploymentIssue]);
  });
}

test('the student can find each workflow help and the documented recovery controls',()=>{
 const titles=Function('return '+source.match(/const titles = (\{[^;]+\});/)[1])();
 for(const [key,heading] of Object.entries({calibration:"Calibrate", settings:"Motor tuning and arm profile",program:"Program",deployment:"Deployment review"}))
   assert.equal(titles[key],heading);
 const readme=fs.readFileSync(path.join(__dirname,'../README.md'),'utf8');
 for(const text of ['Use current calibration','Preview open-pose route','Save reached pose as rest','Restore assigned calibration'])
   assert.ok(readme.includes(text),text);
});

test('calibration guidance explains the optional tabletop estimate and its limits',()=>{
 const help=html.match(/<template id="help-calibration">([\s\S]*?)<\/template>/)?.[1];
 const readme=fs.readFileSync(path.join(__dirname,'../README.md'),'utf8');
 for(const [name,content] of [['help',help],['README',readme]]){
  assert.ok(content,name);
  for(const pattern of [/Map tabletop/i,/torque.{0,80}off/is,/same.{0,80}(?:marked|fixed)/is,/three.{0,80}(?:points|places|touches)/is,/fourth/i,/preview.only/i,/collision/i,/reconnect/i])
   assert.match(content,pattern,`${name}: ${pattern}`);
 }
 assert.match(help,/each arm|each follower/i);
 assert.match(readme,/stale.{0,140}(?:export|omit)|(?:export|omit).{0,140}stale/is);
});
