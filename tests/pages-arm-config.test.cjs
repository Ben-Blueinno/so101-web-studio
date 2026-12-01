const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const joints=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper'];
function fixture(){
 const cal=Object.fromEntries(joints.map((j,i)=>[j,{id:i+1,drive_mode:0,homing_offset:0,range_min:100,range_max:4000}]));
 const config={schema_version:1,robot_model:'so101_follower',calibration:cal,motors:Object.fromEntries(joints.map(j=>[j,{p:16,i:0,d:32,power_on_cap:1000,active_cap:1000}])),directions:Object.fromEntries(joints.map(j=>[j,-1])),rest_raw:Object.fromEntries(joints.map(j=>[j,1700]))};
 const writes=[];const storage=new Map();
 const bus={async calibration(){return structuredClone(cal);},async positions(){return Object.fromEntries(joints.map(j=>[j,2000]));},async read(id,reg,width){if(reg===21)return [16,32,0];if(reg===16||reg===48)return [232,3];if(reg===55)return [1];return [0];},async write(...args){writes.push(args);},async close(){}};
 const port={connected:true,getInfo:()=>({usbVendorId:1})};
 const ctx=vm.createContext({JOINTS:Object.fromEntries(joints.map(j=>[j,j])),LIMITS:Object.fromEntries(joints.map(j=>[j,j==='gripper'?[0,100]:[-180,180]])),navigator:{serial:{requestPort:async()=>port}},localStorage:{getItem:k=>storage.get(k),setItem:(k,v)=>storage.set(k,v)},performance:{now:()=>0},setTimeout,crypto:{randomUUID:()=> 'id'}});
 require('./bench-usb-harness.cjs').loadBench(ctx,{matched:true,packetFeedback:true});
 for(const file of ['pages-serial.js','arm-config.js','pages-arm.js'])vm.runInContext(fs.readFileSync(__dirname+'/../'+file,'utf8'),ctx);
 ctx.bus=bus;vm.runInContext('ServoSerial.open=async()=>bus;this.arm=hostedArm;',ctx);
 return {api:require("./bench-usb-harness.cjs").reviewedAPI(ctx.arm),config,writes};
}
test('legacy browser profile migrates without invented motor tuning',async()=>{const f=fixture();const s=await f.api.request('settings');assert.deepEqual(Object.keys(s.configurations),[]);});
test('import preserves directions/rest on reconnect and exports, with no hardware writes',async()=>{
 const f=fixture();await f.api.request('config-import',{bundle:{schema_version:1,arms:{A:f.config}}});
 const arm=await f.api.connectUSB('A','single');assert.equal(arm.at_rest,false);
 const c=(await f.api.request('export-configurations')).configurations.A;
 assert.equal(c.directions.elbow_flex,-1);assert.equal(c.rest_raw.elbow_flex,1700);assert.equal(f.writes.length,0);
 await assert.rejects(f.api.request('config-import',{bundle:{schema_version:1,arms:{A:f.config}}}));
});
test('saving tuning cannot overwrite a newer saved rest with stale draft metadata',async()=>{
 const f=fixture();await f.api.request('config-import',{bundle:{schema_version:1,arms:{A:f.config}}});
 await f.api.connectUSB('A','single');await f.api.request('save-rest',{label:'A'});
 await f.api.request('config-save',{label:'A',configuration:f.config});
 const c=(await f.api.request('export-configurations')).configurations.A;
 assert.equal(c.rest_raw.elbow_flex,2000);assert.equal(f.writes.length,0);
});
