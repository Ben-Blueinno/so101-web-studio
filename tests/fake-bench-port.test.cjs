const test = require("node:test"), assert = require("node:assert/strict");
const fs = require("node:fs"), vm = require("node:vm");
const fixture = require("./fixtures/bench-contact-arm-a.json");
const plain = value => JSON.parse(JSON.stringify(value));

function serialContext(scenario) {
  const ctx = vm.createContext({JOINTS:fixture.calibration, SO101_ROUTE_SETTINGS:{}, fixture, scenario,
    ReadableStream, WritableStream, performance, setTimeout, clearTimeout});
  for (const file of ["pages-serial.js","scripts/tests/fake-usb/port.js"])
    vm.runInContext(fs.readFileSync(__dirname+"/../"+file,"utf8"),ctx);
  return ctx;
}

for (const scenario of ["ordinary","stalled"]) test("QA serial streams use real motion packets for "+scenario, async () => {
  const ctx = serialContext(scenario);
  const port = vm.runInContext("this.port=createFakeBenchPort(fixture,scenario); port",ctx);
  const bus = await vm.runInContext("ServoSerial.open(port)",ctx);
  try {
    assert.deepEqual(plain(await bus.calibration()), fixture.calibration);
    const start = await bus.positions();
    await bus.write(42,{elbow_flex:2047},2);
    assert.equal((await bus.positions()).elbow_flex,start.elbow_flex);
    await bus.write(40,{elbow_flex:1},1);
    assert.equal((await bus.positions()).elbow_flex, scenario==="stalled" ? start.elbow_flex : 2047);
    assert.equal(port.snapshot().goals.elbow_flex,2047);
    assert.deepEqual([port.snapshot().goalWrites,port.snapshot().torqueWrites],[1,1]);
  } finally { await bus.close(); }
});

test("missing-calibration fixture rejects connection until the real calibration protocol writes verified registers", async () => {
  const ctx = serialContext("missing");
  const port = vm.runInContext("this.port=createFakeBenchPort(fixture,scenario); port",ctx);
  const open = () => vm.runInContext("ServoSerial.open(port)",ctx);
  const bus = await open();
  try {
    const previous = await bus.calibrationRegisters();
    assert.deepEqual(plain(previous.shoulder_pan), {id:1, mode:0, homing_offset:0, range_min:0, range_max:4095});
    await assert.rejects(bus.calibration(), /needs calibration/);
    const registers = Object.fromEntries(Object.entries(fixture.calibration).map(([joint, {drive_mode, ...motor}]) =>
      [joint, {...motor, mode:drive_mode}]));
    await bus.writeCalibration(registers, previous);
    assert.deepEqual(plain(await bus.calibrationRegisters()), registers);
    assert.deepEqual(plain(await bus.read(1,55,1)), [1]);
    assert.equal(port.snapshot().calibrationWrites,7);
    assert.equal(port.snapshot().goalWrites,0);
  } finally { await bus.close(); }
  const reconnect = await open();
  try {
    assert.deepEqual(plain(await reconnect.calibration()), fixture.calibration);
    assert.ok(Object.values(await reconnect.positions()).every(raw => raw === 2047));
  } finally { await reconnect.close(); }
});

test("fake calibration registers require unlock and reject unsupported writes", async () => {
  const ctx = serialContext("ordinary");
  const port = vm.runInContext("this.port=createFakeBenchPort(fixture,scenario); port",ctx);
  const open = () => vm.runInContext("ServoSerial.open(port)",ctx);
  const locked = await open();
  try {
    await assert.rejects(locked.write(33,{elbow_flex:1},1), /EEPROM is locked/);
    assert.equal(port.snapshot().calibrationWrites,0);
  } finally { await locked.close(); }
  const writable = await open();
  try {
    assert.equal((await writable.calibrationRegisters()).elbow_flex.mode,0);
    await writable.writeVerified(55,{elbow_flex:0},1);
    await writable.writeVerified(33,{elbow_flex:1},1);
    await writable.writeVerified(55,{elbow_flex:1},1);
    assert.equal((await writable.calibrationRegisters()).elbow_flex.mode,1);
    await assert.rejects(writable.write(21,{elbow_flex:20},1), /Unsupported FAKE USB write/);
    assert.equal(port.snapshot().calibrationWrites,3);
  } finally { await writable.close(); }
});

test("QA adapter selection returns distinct ports with independent goals, torque and bench poses", async () => {
  const ctx = serialContext("ordinary");
  const elements = new Map([["fake-adapter",{value:"A"}]]);
  Object.assign(ctx, {
    URL, location:{origin:"http://127.0.0.1:8784",href:"http://127.0.0.1:8784/"}, window:{}, navigator:{},
    fetch:async () => ({ok:true,json:async () => fixture}),
    document:{getElementById(id) {
      if (!elements.has(id)) elements.set(id,{value:""});
      return elements.get(id);
    }},
  });
  vm.runInContext(fs.readFileSync(__dirname+"/../scripts/tests/fake-usb/boot.js","utf8"),ctx);
  const portA = await ctx.navigator.serial.requestPort();
  elements.get("fake-adapter").value = "B";
  await elements.get("fake-adapter").onchange?.();
  const portB = await ctx.navigator.serial.requestPort();
  assert.notEqual(portA,portB);
  ctx.portA = portA;
  ctx.portB = portB;
  const a = await vm.runInContext("ServoSerial.open(portA)",ctx);
  const b = await vm.runInContext("ServoSerial.open(portB)",ctx);
  try {
    await a.write(42,{elbow_flex:2047},2);
    await a.write(40,{elbow_flex:1},1);
    assert.throws(() => portA.setManualPose("low"), /torque off/);
    await elements.get("fake-pose-low").onclick();
    assert.equal((await a.positions()).elbow_flex,2047);
    assert.equal((await b.positions()).elbow_flex,fixture.calibration.elbow_flex.range_min);
    await b.writeVerified(55,{elbow_flex:0},1);
    await b.writeVerified(9,{elbow_flex:800},2);
    await b.writeVerified(55,{elbow_flex:1},1);
    assert.equal((await a.calibrationRegisters()).elbow_flex.range_min,fixture.calibration.elbow_flex.range_min);
    assert.equal((await b.calibrationRegisters()).elbow_flex.range_min,800);
    assert.deepEqual([portA.snapshot().goalWrites,portA.snapshot().torqueWrites],[1,1]);
    assert.deepEqual([portB.snapshot().goalWrites,portB.snapshot().torqueWrites],[0,0]);
    assert.match(elements.get("fake-counts").textContent, /Adapter B.*Goal writes 0.*Torque writes 0.*Calibration writes 3/);
    elements.get("fake-adapter").value = "A";
    await elements.get("fake-adapter").onchange();
    assert.match(elements.get("fake-counts").textContent, /Adapter A.*Goal writes 1.*Torque writes 1.*Calibration writes 0/);
    assert.equal(elements.get("fake-pose-low").disabled,true);
  } finally { await Promise.all([a.close(), b.close()]); }
});

function hostedArmContext(scenario) {
  let now = 0;
  const ctx = vm.createContext({atob, TextEncoder, crypto, structuredClone, ReadableStream, WritableStream,
    fixture, scenario, Date:{now:()=>now}, performance:{now:()=>now}, navigator:{},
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
  vm.runInContext("this.port=createFakeBenchPort(fixture,scenario); navigator.serial={requestPort:async()=>port}",ctx);
  vm.runInContext(fs.readFileSync(__dirname+'/../pages-arm.js','utf8')+'\nthis.api=hostedArm;',ctx);
  return ctx;
}

test('short browser fixture reaches all midpoints through hostedArm and real STS packets', async () => {
  const ctx = hostedArmContext("ordinary");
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

test("manual QA poses let hostedArm capture ranges and reconnect a new follower", async () => {
  const ctx = hostedArmContext("missing");
  const request = (action,data={}) => ctx.api.request(action,{...data,label:"A"});
  await assert.rejects(ctx.api.connectUSB("A","single"), /needs calibration/);
  try {
    assert.equal((await request("cal-start",{confirmed:true})).phase,"midpoint");
    ctx.port.setManualPose("midpoint");
    assert.equal((await request("cal-next")).phase,"range");
    assert.match((await request("cal-next")).message, /Sweep both sides/);
    for (const pose of ["low","midpoint","high","midpoint"]) {
      ctx.port.setManualPose(pose);
      assert.equal((await request("cal-status")).phase,"range");
    }
    assert.equal((await request("cal-next")).phase,"done");
    await ctx.api.connectUSB("A","single");
    assert.ok(Object.values(ctx.port.snapshot().actual).every(raw => raw === 2047));
    assert.equal(ctx.port.snapshot().calibrationWrites,7);
    assert.equal(ctx.port.snapshot().goalWrites,0);
  } finally { await request("disconnect").catch(() => {}); }
});
