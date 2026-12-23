const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');

test('errors remain visible over an open modal and return to the page when it closes', () => {
  const notice={hidden:true}, message={textContent:''}, dismiss={};
  const nodes={'studio-error-notice':notice,'studio-error-message':message,'studio-error-dismiss':dismiss};
  const body={append(child){child.parentElement=this;}}, dialog={listeners:{},append(child){child.parentElement=this;},addEventListener(type,listener){this.listeners[type]=listener;}};
  let modal=null;
  const source=fs.readFileSync(__dirname+'/../studio.js','utf8');
  const segment=source.slice(source.indexOf('const errorNotice ='),source.indexOf('const modeSelector ='));
  const ctx=vm.createContext({get:id=>nodes[id],document:{body,querySelector:()=>modal}});
  vm.runInContext(segment+'\nthis.show=showStudioError;',ctx);
  body.append(notice);modal=dialog;ctx.show('Export failed');
  assert.equal(notice.parentElement,dialog);assert.equal(notice.hidden,false);assert.equal(message.textContent,'Export failed');
  modal=null;dialog.listeners.close();assert.equal(notice.parentElement,body);assert.equal(notice.hidden,false);
  dismiss.onclick();assert.equal(notice.hidden,true);assert.equal(message.textContent,'');
});

test('USB chooser cancellation is quiet for connection and calibration but real errors notify', () => {
  const source=fs.readFileSync(__dirname+'/../studio.js','utf8');
  const segment=source.slice(source.indexOf('function isCancelledUsbChoice('),source.indexOf('\nfunction hook('));
  const ctx=vm.createContext({});vm.runInContext(segment+'\nthis.cancelled=isCancelledUsbChoice;',ctx);
  const cancelled=Error('No USB port was selected.');
  assert.equal(ctx.cancelled('connect-usb',cancelled),true);
  assert.equal(ctx.cancelled('cal-start',cancelled),true);
  assert.equal(ctx.cancelled('cal-apply',cancelled),true);
  assert.equal(ctx.cancelled('cal-start',Error('Servo missing')),false);
  assert.equal(ctx.cancelled('cal-save',cancelled),false);
});

test('calibration phase errors notify once per incident and retain inline status', async () => {
  const source=fs.readFileSync(__dirname+'/../studio.js','utf8');
  const segment=source.slice(source.indexOf('  async function pollCalibration()'),source.indexOf('\n  const profileFields',source.indexOf('  async function pollCalibration()')));
  const nodes=new Map(), notices=[];let phase='error', disconnected=false;
  const get=id=>{if(!nodes.has(id))nodes.set(id,{textContent:'',hidden:false,disabled:false});return nodes.get(id);};
  const ctx=vm.createContext({armApi:async()=>{if(disconnected) throw Error('USB read failed');return {phase,message:'Calibration failed',sample:'',file:null};},calStatusMessage:get('status'),calibrationPoseGuide:{show(){}},get,updateControls(){},hostedArm:{mode:'usb'},showStudioError:message=>notices.push(message),label:'A',setTimeout(){},calibrating:false,lastCalibrationError:false});
  vm.runInContext(segment+'\nthis.poll=pollCalibration;',ctx);
  await ctx.poll();await ctx.poll();assert.deepEqual(notices,['Arm A · Calibration failed']);assert.equal(get('status').textContent,'Calibration failed');
  phase='idle';await ctx.poll();phase='error';await ctx.poll();assert.equal(notices.length,2);
  phase='idle';await ctx.poll();disconnected=true;await ctx.poll();await ctx.poll();assert.equal(notices.length,3);assert.match(notices[2],/USB read failed/);
});

test('error notice auto-minimizes after 5s, expands to read without re-hiding, counts repeated alerts, and clears', () => {
  const mkBtn = () => ({textContent:'', attrs:{}, setAttribute(k, v) { this.attrs[k] = String(v); }});
  const notice = {hidden:true, dataset:{}};
  const message = {textContent:''};
  const toggle = mkBtn();
  const dismiss = mkBtn();
  const nodes = {'studio-error-notice':notice,'studio-error-message':message,'studio-error-toggle':toggle,'studio-error-dismiss':dismiss};
  const body = {append(child) { child.parentElement = this; }};
  const timers = [];
  const docListeners = {};
  let nextId = 1;
  const source = fs.readFileSync(__dirname + '/../studio.js', 'utf8');
  const segment = source.slice(source.indexOf('const errorNotice ='), source.indexOf('const modeSelector ='));
  const ctx = vm.createContext({
    get: id => nodes[id],
    document: {body, hidden: false, querySelector: () => null, addEventListener: (type, cb) => { docListeners[type] = cb; }},
    setTimeout: (cb, ms) => { const t = {id: nextId++, cb, ms, cleared: false}; timers.push(t); return t.id; },
    clearTimeout: id => { const t = timers.find(x => x.id === id); if (t) t.cleared = true; },
  });
  vm.runInContext(segment + '\nthis.show=showStudioError;', ctx);
  body.append(notice);

  ctx.show('First error');
  assert.equal(notice.hidden, false);
  assert.equal(notice.dataset.minimized, 'false');
  assert.equal(toggle.textContent, 'Minimize');
  assert.equal(timers.length, 1);
  assert.equal(timers[0].ms, 5000);

  // Fires 5s auto-minimize
  timers[0].cb();
  assert.equal(notice.hidden, false);
  assert.equal(notice.dataset.minimized, 'true');
  assert.equal(toggle.textContent, 'Alert · Read');
  assert.equal(toggle.attrs['aria-expanded'], 'false');
  assert.equal(toggle.attrs['aria-controls'], 'studio-error-message');
  assert.equal(toggle.attrs['aria-label'], 'Alert · Read notification');

  // Click Read -> expands and cancels timer (no auto-re-minimize)
  toggle.onclick();
  assert.equal(notice.dataset.minimized, 'false');
  assert.equal(toggle.textContent, 'Minimize');
  assert.equal(message.textContent, 'First error');

  // Click Minimize manually -> collapses immediately
  toggle.onclick();
  assert.equal(notice.dataset.minimized, 'true');
  assert.equal(toggle.textContent, 'Alert · Read');

  // Second error while visible -> re-expands with count (2) and fresh 5s timer
  ctx.show('Second error');
  assert.equal(notice.dataset.minimized, 'false');
  assert.equal(message.textContent, 'Second error');
  assert.equal(timers.length, 2);
  timers[1].cb();
  assert.equal(notice.dataset.minimized, 'true');
  assert.equal(toggle.textContent, 'Alert (2) · Read');
  assert.equal(toggle.attrs['aria-label'], 'Alert (2) · Read notification');

  // Clear hides notice, resets count, cancels any active timer, and clears message
  ctx.show('Third error');
  assert.equal(timers.length, 3);
  dismiss.onclick();
  assert.equal(timers[2].cleared, true);
  assert.equal(notice.hidden, true);
  assert.equal(notice.dataset.minimized, 'false');
  assert.equal(message.textContent, '');

  // Pinned safety alert ({autoMinimize: false}) does NOT schedule auto-minimize until Clear
  const beforePin = timers.length;
  ctx.show('Urgent watch alert', {autoMinimize: false});
  assert.equal(timers.length, beforePin);
  assert.equal(notice.hidden, false);
  assert.equal(notice.dataset.minimized, 'false');
  ctx.show('Follow-up error');
  assert.equal(timers.length, beforePin, 'remains pinned until cleared');
  dismiss.onclick();

  // Hidden tab skips auto-minimize timer until visibilitychange fires
  ctx.document.hidden = true;
  ctx.show('Hidden tab alert');
  assert.equal(timers.length, beforePin);
  ctx.document.hidden = false;
  docListeners.visibilitychange();
  assert.equal(timers.length, beforePin + 1);
  timers.at(-1).cb();
  assert.equal(notice.dataset.minimized, 'true');
  assert.equal(toggle.textContent, 'Alert · Read');

  // Clicking Read cancels timer and switching tabs away/back does NOT re-arm auto-minimize
  toggle.onclick();
  assert.equal(notice.dataset.minimized, 'false');
  ctx.document.hidden = true;
  docListeners.visibilitychange();
  ctx.document.hidden = false;
  docListeners.visibilitychange();
  assert.equal(timers.length, beforePin + 1, 'user-expanded alert stays open across visibilitychange');

  // Clear resets state so a fresh alert auto-minimizes normally again
  dismiss.onclick();
  ctx.show('Fresh after clear');
  assert.equal(timers.length, beforePin + 2);
  timers.at(-1).cb();
  assert.equal(toggle.textContent, 'Alert · Read');
});
