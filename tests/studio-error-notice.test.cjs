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
