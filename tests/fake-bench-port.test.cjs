const test = require("node:test"), assert = require("node:assert/strict");
const fs = require("node:fs"), vm = require("node:vm");
const fixture = require("./fixtures/bench-contact-arm-a.json");

for (const scenario of ["ordinary","stalled"]) test("QA serial streams use real packets and independent registers for "+scenario, async () => {
  const ctx = vm.createContext({JOINTS:fixture.calibration, SO101_ROUTE_SETTINGS:{}, fixture, scenario,
    ReadableStream, WritableStream, performance, setTimeout, clearTimeout});
  for (const file of ["pages-serial.js","scripts/tests/fake-usb/port.js"])
    vm.runInContext(fs.readFileSync(__dirname+"/../"+file,"utf8"),ctx);
  const port = vm.runInContext("this.port=createFakeBenchPort(fixture,scenario); port",ctx);
  const bus = await vm.runInContext("ServoSerial.open(port)",ctx);
  try {
    assert.deepEqual(JSON.parse(JSON.stringify(await bus.calibration())), fixture.calibration);
    const start = await bus.positions();
    await bus.write(42,{elbow_flex:2047},2);
    assert.equal((await bus.positions()).elbow_flex,start.elbow_flex);
    await bus.write(40,{elbow_flex:1},1);
    assert.equal((await bus.positions()).elbow_flex, scenario==="stalled" ? start.elbow_flex : 2047);
    assert.equal(port.snapshot().goals.elbow_flex,2047);
    assert.deepEqual([port.snapshot().goalWrites,port.snapshot().torqueWrites],[1,1]);
  } finally { await bus.close(); }
});

test('short browser fixture reaches all midpoints through hostedArm and real STS packets', async () => {
  let now = 0;
  const ctx = vm.createContext({atob, TextEncoder, crypto, structuredClone, ReadableStream, WritableStream,
    fixture, Date:{now:()=>now}, performance:{now:()=>now}, navigator:{},
    localStorage:{getItem:()=>null,setItem(){}}, clearTimeout(){},
    setTimeout(cb,ms) {
      // A valid packet responds on the stream microtask queue. Keep its 450ms
      // response timeout pending until the real decoder clears it.
      if (ms !== 450) { now += ms; cb(); }
      return 1;
    }});
  require('./bench-usb-harness.cjs').loadBench(ctx);
  for (const name of ['so101-viewer','pages-serial','arm-config','arm-verification','midpoint-reference','open-pose','scripts/tests/fake-usb/port'])
    vm.runInContext(fs.readFileSync(__dirname+'/../'+name+'.js','utf8'),ctx);
  vm.runInContext("this.port=createFakeBenchPort(fixture,'ordinary'); navigator.serial={requestPort:async()=>port}",ctx);
  vm.runInContext(fs.readFileSync(__dirname+'/../pages-arm.js','utf8')+'\nthis.api=hostedArm;',ctx);
  await ctx.api.connectUSB('A','single');
  const request=(a,data={})=>ctx.api.request(a,{...data,label:'A'});
  const p=await request('open-pose-prepare');
  assert.equal(p.requires_model_match,true);
  assert.equal(p.plan.outcome,'checked');
  assert.equal(p.plan.total_count,1);
  assert.equal(ctx.port.snapshot().goalWrites,0);
  await request('open-pose-previewed',{token:p.token});
  const r=await request('open-pose-run',{token:p.token,confirmed:true,profile_fingerprint:p.profile_fingerprint,model_match_confirmed:true});
  assert.equal(r.report.outcome,'completed',r.report.error);
  assert.ok(Object.values(ctx.port.snapshot().actual).every(v=>v===2047));
  assert.deepEqual([ctx.port.snapshot().goalWrites,ctx.port.snapshot().torqueWrites],[2,1]);
  await request('disconnect');
});
