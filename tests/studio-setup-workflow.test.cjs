const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");

function workspace({bench = false} = {}) {
  const nodes = new Map();
  function element() {
    return {
      children:[], dataset:{}, attributes:{}, classList:{toggle(){}}, hidden:false, disabled:false,
      append(...items) {
        for (const item of items) {
          if (item.parentElement) item.parentElement.children = item.parentElement.children.filter(child => child !== item);
          item.parentElement = this;
          this.children.push(item);
        }
      },
      before(marker) {
        const parent = this.parentElement;
        parent.children.splice(parent.children.indexOf(this), 0, marker); marker.parentElement = parent;
      },
      replaceWith(node) {
        const parent = this.parentElement;
        if (node.parentElement) node.parentElement.children = node.parentElement.children.filter(child => child !== node);
        parent.children[parent.children.indexOf(this)] = node; node.parentElement = parent;
      },
      querySelector() { return null; },
      setAttribute(key, value) { this.attributes[key] = value; },
      removeAttribute(key) { delete this.attributes[key]; },
      focus() { this.focused = true; },
      click() { if (!this.disabled) this.onclick?.(); },
    };
  }
  const get = id => { if (!nodes.has(id)) nodes.set(id, element()); return nodes.get(id); };
  const stages = ["connect","calibrate","prepare","test","program"].map(stage => {
    const node = element(); node.dataset.setupStage = stage; return node;
  });
  const disconnects = ["A","B"].map(label => { const node = element(); node.dataset.disconnectArm=label; return node; });
  const armButtons = ["A","B"].map(label => { const node = element(); node.dataset.setupArm=label; return node; });
  const cards = new Map(), calls=[];
  const views = {};
  for (const label of ["A","B"]) {
    const calibration = element(), verification = element();
    verification.append(get(label+"-verification-viewer")); calibration.append(verification,...(bench ? [get(label+"-bench-card")] : []),element(),element());
    verification.append(get(label+"-open-pose-status"));
    views[label] = {next:"reach"};
    cards.set(label,{profile:element(),calibration,controls:element(),
      invalidateReviewed(){ calls.push(["invalidate",label]); },
      verification:{setPrepareVisible(value){views[label].alignment=value;},state:()=>views[label], renderRest:(arm,joints,live)=>calls.push(["rest",label,arm,joints,live])},
      ...(bench ? {benchMap:{visible(value){calls.push(["bench-visible",label,value]);}}} : {})});
    for (const id of ["connect-usb","cal-start","verification-next","verification-run","disconnect","verification-stop"])
      get(label+"-"+id).onclick = () => calls.push([id,label]);
  }
  const ctx = vm.createContext({get, document:{createElement:element,createComment:element,body:element(),
    querySelectorAll:selector => selector === "[data-setup-stage]" ? stages : selector === "[data-setup-arm]" ? armButtons : disconnects},
    armCards:cards, armSnapshots:{}, settings:{profiles:{A:{id:"A"},B:{id:"B"}}}, activeMode:"dual", pythonEditor:undefined,
    setupMotion:undefined, moving:false, calibrating:false, actionPending:false, compiling:false, simulating:false,currentStep:undefined});
  for (const f of ["setup-workflow.js","studio-setup-workflow.js"])
    vm.runInContext(fs.readFileSync(__dirname+"/../"+f,"utf8"),ctx);
  const ui = ctx.createStudioSetupWorkflow();
  ui.observe();ui.sync();
  return {ui,ctx,get,stages,cards,views,calls,disconnects,armButtons};
}

test('optional tabletop stays closed and inactive until opened on the selected arm',()=>{
  const f=workspace({bench:true});f.ctx.armSnapshots.A={};f.ui.observe();f.ui.sync();
  assert.notEqual(f.get('A-bench-card').open,true);
  assert.deepEqual(f.calls.filter(c=>c[0]==='bench-visible').at(-2),['bench-visible','A',false]);
  f.get('A-bench-card').open=true;f.get('A-bench-card').ontoggle();
  assert.ok(f.calls.some(c=>c[0]==='bench-visible'&&c[1]==='A'&&c[2]===true));
  f.ui.visit('prepare');assert.deepEqual(f.calls.filter(c=>c[0]==='bench-visible').at(-2),['bench-visible','A',false]);
  assert.doesNotMatch(f.get('setup-help').textContent,/passed.*connection/i);
});

test('follower buttons preserve independent setup stages without a native selector',()=>{
  const f=workspace();f.ui.visit('program','A');f.armButtons[1].click();
  assert.equal(f.ui.selected(),'B');assert.equal(f.get('setup-title').textContent,'Connect · Arm B');
  f.armButtons[0].click();assert.equal(f.get('setup-title').textContent,'Program');
  f.ctx.setupMotion={kind:'test',label:'A'};f.ui.sync();assert.ok(f.armButtons.every(b=>b.disabled));
});

test("uses the existing handlers through Connect, Calibrate, Prepare, Test and Program", () => {
  const f = workspace(), next=f.get("setup-next"), editor = f.get("program");
  next.click(); assert.deepEqual(f.calls.at(-1), ["connect-usb","A"]);
  f.ctx.armSnapshots.A = {}; f.ui.observe(); f.ui.sync();
  assert.equal(next.textContent,"Use current calibration"); next.click();
  assert.equal(next.textContent,"Preview open-pose route"); next.click();
  assert.deepEqual(f.calls.at(-1),["verification-next","A"]);
  f.views.A.next="save-rest"; f.ui.sync(); assert.equal(next.textContent,"Save reached pose as rest");
  f.views.A.next="preview"; f.ui.sync(); next.click();
  assert.equal(next.textContent,"Preview joint checks"); next.click();
  f.views.A.reviewed=true;f.ui.sync();next.click();assert.deepEqual(f.calls.at(-1),["verification-run","A"]);
  Object.assign(f.views.A,{reviewed:false,completed:true}); f.ui.sync(); next.click();
  assert.equal(f.get("setup-title").textContent,"Program"); assert.equal(f.get("setup-program").hidden,false);
  assert.deepEqual(f.get("setup-program").children,[editor,f.get("deployment")]);
  assert.deepEqual([...f.ui.unreviewed(["A","B"])],["B"]);
});

test("motion keeps the selected arm, stage, existing measured canvas and independent Stop accessible", () => {
  const f=workspace(),canvas=f.get("B-verification-viewer"), origin=canvas.parentElement;
  f.ui.visit("prepare","B");
  f.ctx.setupMotion={kind:"test",label:"B"};f.ui.sync();
  assert.equal(f.get("setup-arm").disabled,true);
  assert.ok(f.stages.every(button=>button.disabled));
  f.ui.visit("program","A");
  assert.equal(f.ui.selected(),"B");assert.equal(f.get("setup-title").textContent,"Prepare · Arm B");
  assert.equal(f.get("setup-dock").hidden,false);assert.equal(canvas.parentElement,f.get("setup-dock-viewport"));
  f.get("setup-dock-stop").click();assert.deepEqual(f.calls.at(-1),["verification-stop","B"]);
  f.ctx.setupMotion=undefined;f.ui.sync();
  assert.equal(canvas.parentElement,origin);assert.equal(f.get("setup-dock").hidden,true);
  f.ui.renderRest({kind:"rest",label:"B"},{B:{model_pose:{elbow_flex:3}}},{B:["elbow_flex"]},true);
  assert.deepEqual(f.calls.at(-1),["rest","B",{model_pose:{elbow_flex:3}},["elbow_flex"],true]);
});

test("a failed A connection can disconnect B in place while preserving the underlying error", () => {
  const f=workspace();f.ctx.armSnapshots.B={};f.ui.observe();f.ui.sync();
  f.ui.failedConnection("A",new Error("Shoulder lift needs calibration."));
  assert.equal(f.get("setup-title").textContent,"Calibrate · Arm A");
  f.ui.observe();f.ui.sync();assert.equal(f.get("setup-diagnosis").textContent,"Shoulder lift needs calibration.");
  assert.equal(f.disconnects[0].hidden,true);assert.equal(f.disconnects[1].hidden,false);
  f.disconnects[1].click();assert.deepEqual(f.calls.at(-1),["disconnect","B"]);
  delete f.ctx.armSnapshots.B;f.ui.observe();f.ui.sync();
  assert.equal(f.get("setup-title").textContent,"Calibrate · Arm A");
  f.get("setup-next").click();assert.deepEqual(f.calls.at(-1),["cal-start","A"]);
  f.ui.calibrated("A");f.get("setup-next").click();assert.deepEqual(f.calls.at(-1),["connect-usb","A"]);
});

test('only the selected accepted follower in visible Prepare can poll midpoint alignment',()=>{
 const f=workspace();f.ctx.armSnapshots={A:{},B:{}};f.ui.observe();f.ui.sync();
 f.get('setup-next').click();assert.equal(f.views.A.alignment,true);assert.equal(f.views.B.alignment,false);
 f.ui.visit('test');assert.equal(f.views.A.alignment,false);
 f.ui.visit('calibrate','B');f.get('setup-next').click();
 assert.equal(f.views.A.alignment,false);assert.equal(f.views.B.alignment,true);
 f.get('setup').hidden=true;f.ui.sync();assert.equal(f.views.B.alignment,false);
});

for (const label of ["A", "B"]) {
  for (const [target, stage, disclosureIndex, field] of [
    ["hold", "connect", 2, "hold-pose"],
    ["rest", "connect", 2, "read-pose"],
    ["calibration", "calibrate", 1, "calibration-title"],
    ["tuning", "prepare", 3, "tuning-read"],
  ]) test(`${label} verification ${target} opens its destination before focus`, () => {
    const f = workspace(), root = f.get("setup-arms").children[label === "A" ? 0 : 1];
    const disclosure = root.children[disclosureIndex], destination = f.get(label + "-" + field);
    let focused = false;
    destination.focus = () => {
      assert.equal(root.hidden, false);
      assert.equal(disclosure.hidden, false);
      assert.equal(disclosure.open, true);
      if (target === "hold" || target === "rest") {
        assert.equal(f.cards.get(label).controls.hidden, false);
        assert.equal(f.get("component-controls-trigger-" + label).attributes["aria-expanded"], "true");
      }
      focused = true;
    };
    f.ui.navigateVerification(label, target);
    assert.equal(f.ui.selected(), label);
    assert.equal(f.get("setup-title").textContent, `${stage[0].toUpperCase() + stage.slice(1)} · Arm ${label}`);
    assert.equal(focused, true);
    assert.notEqual(f.get("setup-arms").children[label === "A" ? 1 : 0].children[disclosureIndex].open, true);
  });
}

test("verification USB link focuses the visible setup action when available", () => {
  const f = workspace();
  f.ui.navigateVerification("B", "connect");
  assert.equal(f.ui.selected(), "B");
  assert.equal(f.get("setup-title").textContent, "Connect · Arm B");
  assert.equal(f.get("setup-next").focused, true);
});

test("verification navigation does nothing while motion is locked", () => {
  const f = workspace();
  f.ctx.setupMotion = {kind:"test", label:"A"};
  f.ui.navigateVerification("B", "hold");
  assert.equal(f.ui.selected(), "A");
  assert.notEqual(f.get("setup-arms").children[1].children[2].open, true);
  assert.deepEqual(f.calls, []);
});

for (const label of ["A", "B"]) {
  for (const [target, index, field] of [
    ["hold", 2, "hold-pose"], ["rest", 2, "read-pose"], ["tuning", 3, "tuning-read"],
  ]) test(`${label} verification ${target} focuses the disclosure when its control is disabled`, () => {
    const f = workspace(), disclosure = f.get("setup-arms").children[label === "A" ? 0 : 1].children[index];
    const control = f.get(label + "-" + field), summary = disclosure.children[0];
    control.disabled = true;
    control.focus = () => assert.fail("disabled control must not receive focus");
    summary.focus = () => { assert.equal(disclosure.open, true); summary.focused = true; };
    f.ui.navigateVerification(label, target);
    assert.equal(summary.focused, true);
  });
}

test("disabled return-to-rest control focuses its maintenance disclosure", () => {
  const f = workspace(), disclosure = f.get("setup-arms").children[0].children[2];
  f.get("A-return-rest").disabled = true;
  f.get("A-return-rest").focus = () => assert.fail("disabled control must not receive focus");
  f.ui.openMaintenance("A", "rest");
  assert.equal(disclosure.open, true);
  assert.equal(disclosure.children[0].focused, true);
});

test("verification USB link focuses the heading when the setup action is disabled", () => {
  const f = workspace();
  f.get("B-connect-usb").disabled = true;
  f.ui.navigateVerification("B", "connect");
  assert.equal(f.get("setup-next").disabled, true);
  assert.equal(f.get("setup-title").focused, true);
});

test('open-pose loading feedback follows the preview into the Stop dock', () => {
  const f=workspace(), loading=f.get('A-open-pose-loading'), origin=f.get('loading-origin');
  origin.append(loading); f.ctx.setupMotion={kind:'reach',label:'A'}; f.ui.sync();
  assert.equal(loading.parentElement,f.get('setup-dock-viewport'));
  assert.equal(f.get('setup-dock-stop').disabled,false);
  f.ctx.setupMotion=undefined; f.ui.sync();
  assert.equal(loading.parentElement,origin);
});


test('open-pose live status follows the preview into the dock even when its card is hidden', () => {
  const f=workspace(), status=f.get('A-open-pose-status'), origin=f.get('hidden-card');
  origin.hidden=true; status.setAttribute('role','status'); origin.append(status);
  f.get('loading-origin').append(f.get('A-open-pose-loading'));
  status.textContent='Reading the arm and planning';
  f.ctx.setupMotion={kind:'reach',label:'A'}; f.ui.sync();
  assert.equal(status.parentElement,f.get('setup-dock-viewport'));
  assert.equal(status.attributes.role,'status');
  assert.equal(f.get('setup-dock-status').hidden,true);
  status.textContent='Preview only';
  assert.equal(status.parentElement.hidden,false);
  f.ctx.setupMotion=undefined; f.ui.sync();
  assert.equal(status.parentElement,origin);
});
