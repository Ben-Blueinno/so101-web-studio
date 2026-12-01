const test = require('node:test'), assert = require('node:assert/strict'), fs = require('node:fs'), vm = require('node:vm');
function fixture() {
  const timers = new Map(), prompts = [], navigation = []; let next = 0, ready = true, answer = false;
  const context = vm.createContext({JOINTS: {elbow_flex: 'Elbow flex', shoulder_pan: 'Shoulder pan'},
    setTimeout(fn) { timers.set(++next, fn); return next; }, clearTimeout(id) { timers.delete(id); }});
  vm.runInContext(fs.readFileSync(__dirname + '/../studio-range-fault.js', 'utf8') + '\nthis.create = createRangeFaultUI;', context);
  const ui = context.create({confirm: async (...args) => { prompts.push(args); return answer; },
    canPrompt: () => ready, navigate: (...args) => navigation.push(args)});
  return {ui, prompts, navigation, setReady(value) {ready = value;}, accept() {answer = true;}, async tick() {
    const item = timers.entries().next().value; assert.ok(item, 'pending UI callback'); timers.delete(item[0]); await item[1]();
  }, pending: () => timers.size};
}
const fault = (changes = {}) => ({code: 'JOINT_OUT_OF_RANGE', label: 'A', joint: 'elbow_flex', source: 'current',
  raw: 3200, minimum_raw: 898, maximum_raw: 3096, actual: 105.76, minimum: -96.62, maximum: 96.62, unit: '°', ...changes});
const error = changes => ({range_fault: fault(changes)});
test('measured out-of-range prompt names joint and ranges; accepting only navigates to matching calibration', async () => {
  const f = fixture(); f.accept(); f.ui.error(error({label: 'B'})); await f.tick();
  assert.equal(f.prompts.length, 1); assert.match(f.prompts[0][0], /Arm B.*Elbow flex.*3200 ticks.*898–3096/s);
  assert.equal(f.prompts[0][1], 'Review calibration'); assert.equal(f.prompts[0][3], 'Not now');
  assert.deepEqual(f.navigation, [['B', 'calibration']]);
});
test('saved rest has a distinct review path and never diagnoses current hardware', async () => {
  const f = fixture(); f.accept(); f.ui.error(error({source: 'saved_rest'})); await f.tick();
  assert.match(f.prompts[0][0], /saved rest.*does not show.*physical arm/s); assert.equal(f.prompts[0][1], 'Review rest');
  assert.deepEqual(f.navigation, [['A', 'hardware']]);
});
test('coded target, invalid encoder and ordinary midpoint mismatch do not offer recalibration', () => {
  const f = fixture(); f.ui.error(error({source: 'target'})); f.ui.error(error({raw: NaN})); f.ui.error(error({raw: 5000}));
  f.ui.error(Error('Servo did not respond')); f.ui.result('midpoint-reference', {label: 'A', matched: false, unreached: ['elbow_flex'], range_fault: null});
  assert.equal(f.pending(), 0); assert.equal(f.prompts.length, 0);
});
test('jitter and repeated polls produce one prompt until explicit retry or validated correction', async () => {
  const f = fixture(); f.ui.error(error()); await f.tick(); f.ui.error(error({raw: 3201})); assert.equal(f.pending(), 0);
  f.ui.result('verification-status', {arm: {label: 'A', pose: {}, range_fault: null}});
  f.ui.result('read-pose', {label: 'A', pose: {}}); f.ui.result('hold-pose', {label: 'A', pose: {}, range_fault: null});
  f.ui.result('telemetry', {live: false, arms: {A: {label: 'A', range_fault: null}}});
  f.ui.error(error({raw: 3202})); assert.equal(f.pending(), 0);
  f.ui.result('read-pose', {label: 'A', pose: {}, range_fault: null}); f.ui.error(error()); await f.tick(); assert.equal(f.prompts.length, 2);
  f.ui.retry('A'); f.ui.error(error()); await f.tick(); assert.equal(f.prompts.length, 3);
});
test('busy movement or existing dialog delays review, and validated correction cancels pending fault', async () => {
  const f = fixture(); f.setReady(false); f.ui.error(error()); await f.tick(); assert.equal(f.prompts.length, 0);
  f.ui.result('midpoint-reference', {label: 'A', range_fault: null}); await f.tick(); assert.equal(f.prompts.length, 0);
  f.setReady(true); f.ui.error(error()); await f.tick(); assert.equal(f.prompts.length, 1);
});
test('runtime snapshots and wrapped errors preserve diagnostics without a prompt storm', async () => {
  const f = fixture(); const outer = {cause: {cause: error()}}; f.ui.error(outer); await f.tick();
  f.ui.result('telemetry', {live: false, arms: {A: {label: 'A', range_fault: fault({raw: 3201})}}}); assert.equal(f.pending(), 0);
  f.ui.result('verification-run', {report: {steps: [{snapshot: {range_fault: fault({label: 'B'})}}]}}); await f.tick();
  assert.equal(f.prompts.length, 2);
});
test('cancel leaves navigation and hardware untouched', async () => {
  const f = fixture(); f.ui.error(error()); await f.tick(); assert.deepEqual(f.navigation, []);
  assert.equal(f.prompts.length, 1);
});

test('one pending second-arm fault waits until the first review closes', async () => {
  const timers = [], prompts = []; let finish;
  const context = vm.createContext({JOINTS: {elbow_flex: 'Elbow flex'}, setTimeout(fn) {timers.push(fn); return timers.length;}, clearTimeout() {}});
  vm.runInContext(fs.readFileSync(__dirname + '/../studio-range-fault.js', 'utf8') + '\nthis.create = createRangeFaultUI;', context);
  const ui = context.create({canPrompt: () => true, navigate() {}, confirm: async message => {prompts.push(message); return new Promise(resolve => {finish = resolve;});}});
  ui.error(error()); const first = timers.shift()(); ui.error(error({label: 'B'})); await timers.shift()();
  assert.equal(prompts.length, 1); finish(false); await first; const second = timers.shift()(); assert.equal(prompts.length, 2); finish(false); await second;
});

test('actual API and direct USB-connect error paths both feed the review helper and preserve rejection', async () => {
  const source = fs.readFileSync(__dirname + '/../studio.js', 'utf8'); const captured = [], recovery = [], diagnostic = error();
  const context = vm.createContext({hostedArm: {request: async () => {throw diagnostic;}, connectUSB: async () => {throw diagnostic;}},
    setupWorkflow: {retry(label) {recovery.push(label);}, failedConnection(label,value) {recovery.push(label,value);}},
    rangeFaultUI: {error(value) {captured.push(value);}, retry(label) {captured.push(label);}, result() {}}, label: 'A', activeMode: 'single'});
  vm.runInContext(source.slice(source.indexOf('async function api('), source.indexOf('\nfunction hook(')) + '\nthis.api = api;', context);
  const start = source.indexOf('  async function connectArm()'); const end = source.indexOf('\n  armAction("connect-usb"', start);
  vm.runInContext(source.slice(start, end) + '\nthis.connect = connectArm;', context);
  await assert.rejects(context.api('read-pose', {label: 'A'}), value => value === diagnostic);
  await assert.rejects(context.connect(), value => value === diagnostic);
  assert.equal(captured[0], diagnostic); assert.equal(captured[1], 'A'); assert.equal(captured[2], diagnostic);
  assert.deepEqual(recovery,['A','A',diagnostic]);
});

test('fresh run-level faults prompt even before the first step; historical reports never prompt', async () => {
  const f = fixture(); const report = {range_fault: fault(), steps: []};
  f.ui.result('verification-status', {report}); assert.equal(f.pending(), 0);
  f.ui.result('verification-run', {report}); await f.tick(); assert.equal(f.prompts.length, 1);
});

test('default reference fault is distinct and valid current reads do not dismiss it', async () => {
  const f = fixture(); f.accept(); f.ui.error(error({source: 'reference', raw: 2047, minimum_raw: 2100, maximum_raw: 3000})); await f.tick();
  assert.match(f.prompts[0][0], /default open-pose reference.*does not show.*measured position/s);
  assert.equal(f.prompts[0][4], 'Open-pose reference outside calibration'); assert.deepEqual(f.navigation, [['A', 'calibration']]);
  f.ui.result('read-pose', {label: 'A', pose: {}, range_fault: null}); f.ui.error(error({source: 'reference', raw: 2047, minimum_raw: 2100, maximum_raw: 3000})); assert.equal(f.pending(), 0);
  f.ui.retry('A'); f.ui.error(error({source: 'reference', raw: 2047, minimum_raw: 2100, maximum_raw: 3000})); await f.tick(); assert.equal(f.prompts.length, 2);
});
test('fresh open-pose run fault prompts, but cached open-pose status does not replay a report', async () => {
  const f = fixture(), report = {range_fault: fault(), steps: []};
  f.ui.result('open-pose-status', {report}); assert.equal(f.pending(), 0); f.ui.result('open-pose-run', {report}); await f.tick(); assert.equal(f.prompts.length, 1);
});
