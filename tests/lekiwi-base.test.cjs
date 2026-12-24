const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const root = path.join(__dirname, "..");
const fixture = require("./fixtures/bench-contact-arm-a.json");
const joints = Object.keys(fixture.calibration);
const home = Object.fromEntries(joints.map(j => [j, 2047]));

function loadBaseContext(extra = {}) {
  const timers = [];
  const ctx = vm.createContext({
    performance: {now: () => 0},
    Date: {now: () => 1000},
    setTimeout: (cb, ms) => { const t = {cb, ms, cleared: false}; timers.push(t); return t; },
    clearTimeout: t => { if (t) t.cleared = true; },
    ...extra,
  });
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-build.js"), "utf8"), ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-base.js"), "utf8"), ctx);
  vm.runInContext("this.BrowserBase = BrowserBase; this.SO101_MOTOR_PRESETS = SO101_MOTOR_PRESETS;", ctx);
  return {ctx, timers};
}

function makeFakeBaseBus(wheelIds = [7, 8, 9], {voltage = 12.0, mode = 0, torque = 0, lock = 1, model = 777, temp = 30} = {}) {
  const state = Object.fromEntries(wheelIds.map(id => [id, {model, mode, torque, lock, voltage, temp, status: 0, vel: 0}]));
  const writes = [];
  const bus = {
    failure: null,
    state,
    writes,
    async read(id, reg, count) {
      if (bus.failure) throw bus.failure;
      const s = state[id];
      if (!s) throw new Error(`No wheel ${id}`);
      if (reg === 3) return [s.model & 255, (s.model >> 8) & 255];
      if (reg === 33) return [s.mode];
      if (reg === 40) return [s.torque];
      if (reg === 55) return [s.lock];
      if (reg === 46) return [s.vel & 255, (s.vel >> 8) & 255];
      if (reg === 56 && count === 15) {
        const bytes = new Array(15).fill(0);
        bytes[2] = s.vel & 255; bytes[3] = (s.vel >> 8) & 255;
        bytes[6] = Math.round(s.voltage * 10);
        bytes[7] = s.temp;
        bytes[9] = s.status;
        return bytes;
      }
      return new Array(count).fill(0);
    },
    async writeById(reg, pairs, bytes) {
      if (bus.failure) throw bus.failure;
      writes.push({reg, pairs: pairs.map(([id, v]) => [id, v]), bytes});
      for (const [id, v] of pairs) {
        if (reg === 46) state[id].vel = v;
        if (reg === 40) state[id].torque = v;
        if (reg === 33) state[id].mode = v;
        if (reg === 55) state[id].lock = v;
      }
    },
    async writeVerifiedById(reg, pairs, bytes) {
      await bus.writeById(reg, pairs, bytes);
    },
    async close() { bus.closed = true; },
  };
  return bus;
}

test("sign-magnitude bit 15 codec and LeKiwi kinematics match official lekiwi.py", () => {
  const {ctx} = loadBaseContext();
  for (const v of [0, 1, -1, 1234, -1234, 3000, -3000, 32767, -32767]) {
    assert.equal(ctx.decodeStsSignMagnitude(ctx.encodeStsSignMagnitude(v)), v);
  }
  assert.equal(ctx.encodeStsSignMagnitude(0), 0);
  assert.equal(ctx.encodeStsSignMagnitude(-500), 32768 | 500);
  assert.equal(ctx.decodeStsSignMagnitude(32768 | 0), 0);

  const chassis = ctx.defaultLeKiwiBuild().chassis;
  for (const [x, y, theta] of [[0.2, 0, 0], [0, 0.2, 0], [0, 0, 45], [0.15, -0.1, 30]]) {
    const raw = ctx.leKiwiBodyToWheelRaw(x, y, theta, chassis);
    const back = ctx.leKiwiWheelRawToBody(raw, chassis);
    assert.ok(Math.abs(back.x_mps - x) < 0.005, `x ${x} vs ${back.x_mps}`);
    assert.ok(Math.abs(back.y_mps - y) < 0.005, `y ${y} vs ${back.y_mps}`);
    assert.ok(Math.abs(back.theta_degps - theta) < 1.5, `theta ${theta} vs ${back.theta_degps}`);
  }

  // Forward (+x) gives left = -right, back = 0
  const fwd = ctx.leKiwiBodyToWheelRaw(0.2, 0, 0, chassis);
  assert.equal(fwd.back, 0);
  assert.equal(fwd.left, -fwd.right);
  assert.ok(fwd.right > 0);

  // Proportional scaling keeps direction ratio when exceeding max_wheel_raw
  const huge = ctx.leKiwiBodyToWheelRaw(5, 0, 0, chassis);
  assert.equal(Math.max(Math.abs(huge.left), Math.abs(huge.back), Math.abs(huge.right)), chassis.max_wheel_raw);

  // Flipped wheel directions round-trip cleanly
  const flipped = {...chassis, wheel_directions: {left: -1, back: 1, right: -1}};
  const fRaw = ctx.leKiwiBodyToWheelRaw(0.15, 0.05, 25, flipped);
  const fBack = ctx.leKiwiWheelRawToBody(fRaw, flipped);
  assert.ok(Math.abs(fBack.x_mps - 0.15) < 0.005);
  assert.ok(Math.abs(fBack.y_mps - 0.05) < 0.005);
});

test("teleop mixer supports keyboard, speed tiers, gamepad deadzone, and disconnect stop", () => {
  const {ctx} = loadBaseContext();
  const build = ctx.defaultLeKiwiBuild();
  const mixer = ctx.createLeKiwiTeleopMixer(() => build);

  const slow = mixer.compute({keys: new Set(["KeyW"]), speedTier: "slow"});
  const fast = mixer.compute({keys: new Set(["KeyW"]), speedTier: "fast"});
  assert.ok(Math.abs(slow.x_mps - build.chassis.max_linear_mps * 0.35) < 1e-9);
  assert.ok(Math.abs(fast.x_mps - build.chassis.max_linear_mps) < 1e-9);

  // Deadzone suppresses stick drift
  const gpDrift = mixer.compute({gamepad: {connected: true, id: "PS2", axes: [0.05, -0.05, 0.05], buttons: []}});
  assert.equal(gpDrift.active, false);
  assert.equal(gpDrift.x_mps, 0);

  // Full forward on PS2 stick (axis 1 = -1) -> +x_mps
  const gpFwd = mixer.compute({gamepad: {connected: true, id: "PS2", axes: [0, -1, 0], buttons: []}});
  assert.ok(gpFwd.x_mps > 0.2);

  // Disconnecting gamepad immediately requests stop
  const gpLost = mixer.compute({gamepad: null});
  assert.equal(gpLost.stopRequested, true);
  assert.equal(gpLost.x_mps, 0);
  assert.equal(gpLost.disconnected, true);

  // Escape requests immediate stop even if W is held
  const esc = mixer.compute({keys: new Set(["KeyW", "Escape"])});
  assert.equal(esc.stopRequested, true);
  assert.equal(esc.active, false);
});

test("BrowserBase enforces voltage checks, confirmed velocity-mode EEPROM relock, watchdog, and fault stop", async () => {
  const {ctx, timers} = loadBaseContext();
  const build = ctx.defaultLeKiwiBuild();

  // Overvoltage (>13.3V on 12V rail) blocks driving
  const overBus = makeFakeBaseBus([7, 8, 9], {voltage: 14.2, mode: 1});
  const overBase = new ctx.BrowserBase(overBus, build);
  const overSnap = await overBase.inspect();
  assert.equal(overSnap.voltage_unsafe, true);
  await assert.rejects(overBase.drive({x_mps: 0.1}), /above/i);

  // Undervoltage (7.4V on 12V rail) blocks driving
  const lowBus = makeFakeBaseBus([7, 8, 9], {voltage: 7.4, mode: 1});
  const lowBase = new ctx.BrowserBase(lowBus, build);
  const lowSnap = await lowBase.inspect();
  assert.equal(lowSnap.voltage_unsafe, true);
  await assert.rejects(lowBase.drive({x_mps: 0.1}), /below/i);

  // Healthy 12V rail starting in position mode (0) requires confirmed configureVelocityMode with relock
  const bus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 0, torque: 0, lock: 1});
  const base = new ctx.BrowserBase(bus, build);
  const snap0 = await base.inspect();
  assert.equal(snap0.needs_velocity_mode, true);
  await assert.rejects(base.drive({x_mps: 0.1}), /velocity mode/i);
  await assert.rejects(base.configureVelocityMode({confirmed: false}), /Confirm/i);
  assert.equal(bus.writes.length, 0);

  const snap1 = await base.configureVelocityMode({confirmed: true});
  assert.equal(snap1.needs_velocity_mode, false);
  assert.ok([7, 8, 9].every(id => bus.state[id].mode === 1 && bus.state[id].lock === 1));

  // Non-zero drive enables torque, writes sign-magnitude Goal_Velocity, and arms 500ms watchdog
  await base.drive({x_mps: 0.2, y_mps: 0, theta_degps: 0});
  assert.equal(base.driving, true);
  assert.ok(bus.state[7].vel !== 0 && bus.state[9].vel !== 0);
  const wd = timers.filter(t => t.ms === 500 && !t.cleared).at(-1);
  assert.ok(wd, "500ms watchdog must be armed");
  wd.cb();
  await Promise.resolve();
  await Promise.resolve();
  assert.equal(base.driving, false);
  assert.ok([7, 8, 9].every(id => bus.state[id].vel === 0));

  // Overheat during telemetry stops wheels immediately
  await base.drive({x_mps: 0.2, y_mps: 0, theta_degps: 0});
  bus.state[8].temp = 60;
  const faultSnap = await base.pollTelemetry();
  assert.equal(faultSnap.driving, false);
  assert.equal(faultSnap.alert.code, "BASE_FAULT_STOP");
  assert.ok([7, 8, 9].every(id => bus.state[id].vel === 0));
});

test("pages-arm integration: STUDIO_RELEASE includes lekiwi, dual-USB rejects port reuse, and global stop stops base", async () => {
  const portA = {id: "A", getInfo: () => ({usbVendorId: 1}), connected: true};
  const portB = {id: "B", getInfo: () => ({usbVendorId: 2}), connected: true};
  const armBus = {
    port: portA,
    failure: null,
    feedback: {},
    async calibration() { return structuredClone(fixture.calibration); },
    async positions() {
      const fb = {};
      for (const j of joints) fb[j] = {sampled_at: 0, position_raw: home[j], status: 0, drive_pct: 5, current_mA: 80, voltage: 7.4, temperature: 28};
      armBus.feedback = fb;
      return {...home};
    },
    async read(id, reg) {
      const j = joints[id - 1], m = fixture.motors[j];
      if (reg === 21) return [m.p, m.d, m.i];
      if (reg === 55) return [1];
      if (reg === 40) return [0];
      const n = reg === 42 ? home[j] : reg === 16 ? m.power_on_cap : m.active_cap;
      return [n & 255, n >> 8];
    },
    async write() {},
    async close() {},
  };
  const baseBus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 0, lock: 1});
  let nextPort = portA;
  const store = new Map();
  const ctx = vm.createContext({
    atob, TextEncoder, crypto, structuredClone,
    performance: {now: () => 0},
    Date: {now: () => 1000},
    setTimeout: () => ({}),
    clearTimeout() {},
    localStorage: {getItem: k => store.get(k) ?? null, setItem: (k, v) => store.set(k, v)},
    navigator: {
      locks: {request: async (_k, commit) => commit()},
      serial: {requestPort: async () => nextPort},
    },
    armBus, baseBus,
  });
  require("./bench-usb-harness.cjs").loadBench(ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "so101-viewer.js"), "utf8"), ctx);
  for (const file of ["pages-serial", "motor-health", "lekiwi-build", "lekiwi-base", "arm-config", "arm-verification", "midpoint-reference", "open-pose", "pages-arm"]) {
    vm.runInContext(fs.readFileSync(path.join(root, file + ".js"), "utf8"), ctx);
  }
  vm.runInContext("ServoSerial.open = async port => port.id === 'B' ? baseBus : armBus; this.api = hostedArm; this.STUDIO_RELEASE = STUDIO_RELEASE; this.SO101_MOTOR_PRESETS = SO101_MOTOR_PRESETS;", ctx);
  assert.ok(ctx.STUDIO_RELEASE.modes.includes("lekiwi"));

  // Connect Arm A on port A in lekiwi mode
  nextPort = portA;
  await ctx.api.connectUSB("A", "lekiwi");

  // Reusing port A for dual_usb base must be refused
  nextPort = portA;
  await assert.rejects(ctx.api.request("lekiwi-base-connect"), /already connected/i);

  // Separate port B connects cleanly as 12V isolated base
  nextPort = portB;
  const bc = await ctx.api.request("lekiwi-base-connect");
  assert.equal(bc.base.connected, true);
  assert.equal(bc.base.shared_bus, false);

  // Cannot switch topology while base is connected (mixed-voltage single_usb is rejected even earlier!)
  const badSave = ctx.defaultLeKiwiBuild();
  badSave.connection.topology = "single_usb";
  await assert.rejects(ctx.api.request("lekiwi-build-save", {build: badSave}), /Single shared USB cannot mix/i);

  // Valid matched-12V topology change while connected must be rejected by live-hardware guard (M4)
  const matchedSave = ctx.defaultLeKiwiBuild();
  matchedSave.connection.topology = "single_usb";
  matchedSave.arm = {...matchedSave.arm, ...ctx.SO101_MOTOR_PRESETS.sts3215_12v_345, preset: "sts3215_12v_345"};
  await assert.rejects(ctx.api.request("lekiwi-build-save", {build: matchedSave}), /Disconnect the arm and LeKiwi base/i);

  // Cannot change rail voltages or directions while connected
  const railEdit = ctx.defaultLeKiwiBuild();
  railEdit.chassis.max_v = 14.0;
  await assert.rejects(ctx.api.request("lekiwi-build-save", {build: railEdit}), /Disconnect the arm and LeKiwi base/i);

  // Drive base -> kinematics/watchdog edits blocked while driving (M8), hold-pose blocked while driving
  await ctx.api.request("lekiwi-base-drive", {x_mps: 0.2, y_mps: 0, theta_degps: 0});
  assert.ok(baseBus.state[7].vel !== 0);
  const kinEdit = ctx.defaultLeKiwiBuild();
  kinEdit.chassis.max_linear_mps = 0.5;
  await assert.rejects(ctx.api.request("lekiwi-build-save", {build: kinEdit}), /Stop the LeKiwi base/i);
  await assert.rejects(ctx.api.request("hold-pose", {label: "A", confirmed: true}), /Stop the LeKiwi base/i);

  // Global Stop -> base stops immediately
  const stopped = await ctx.api.request("stop");
  assert.equal(stopped.base.driving, false);
  assert.ok([7, 8, 9].every(id => baseBus.state[id].vel === 0));

  // lekiwi-base-poll actually polls hardware and catches runtime overheat while driving
  await ctx.api.request("lekiwi-base-drive", {x_mps: 0.2, y_mps: 0, theta_degps: 0});
  baseBus.state[7].temp = 62;
  const polled = await ctx.api.request("lekiwi-base-poll");
  assert.equal(polled.base.driving, false);
  assert.equal(polled.base.alert.code, "BASE_FAULT_STOP");
  assert.ok([7, 8, 9].every(id => baseBus.state[id].vel === 0));
});

test("audit regressions: relock failure alert + drive block, H1 status+overvoltage latch, H2 post-await stale & queue preemption, partial torque release, and M6 missing voltage", async () => {
  const {ctx, timers} = loadBaseContext();
  const build = ctx.defaultLeKiwiBuild();

  // Relock failure in configureVelocityMode preserves original error, sets power-cycle alert, and blocks drive even in mode 1 (N1)
  const bus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 0, torque: 0, lock: 1});
  const origWriteVerified = bus.writeVerifiedById.bind(bus);
  bus.writeVerifiedById = async (reg, pairs, bytes) => {
    if (reg === 33) throw new Error("Mode write failed");
    if (reg === 55 && pairs[0][1] === 1) throw new Error("Relock bus error");
    return origWriteVerified(reg, pairs, bytes);
  };
  const base = new ctx.BrowserBase(bus, build);
  await base.inspect();
  await assert.rejects(base.configureVelocityMode({confirmed: true}), /Mode write failed.*EEPROM relock failed/i);
  assert.equal(base.alert.code, "BASE_EEPROM_RELOCK_FAILED");
  base.needsVelocityMode = false;
  await assert.rejects(base.drive({x_mps: 0.1}), /EEPROM relock failed/i);

  // H1: fb.status !== 0 combined with overvoltage / NaN / idle undervoltage MUST still latch voltageUnsafe
  const h1Bus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 0, lock: 1});
  const h1Base = new ctx.BrowserBase(h1Bus, build);
  await h1Base.inspect();
  h1Bus.state[7].status = 1; // e.g. voltage fault bit
  h1Bus.state[7].voltage = 14.5;
  const h1Snap = await h1Base.pollTelemetry();
  assert.equal(h1Snap.voltage_unsafe, true);
  await assert.rejects(h1Base.drive({x_mps: 0.1}), /above/i);

  // evaluateRail fails closed on empty or non-finite readings
  h1Base.voltageUnsafe = false;
  h1Base.evaluateRail([]);
  assert.equal(h1Base.voltageUnsafe, true);
  h1Base.voltageUnsafe = false;
  h1Base.evaluateRail([12.0, NaN, 12.0]);
  assert.equal(h1Base.voltageUnsafe, true);

  // Idle undervoltage caught during pollTelemetry
  const uvBus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 0, lock: 1});
  const uvBase = new ctx.BrowserBase(uvBus, build);
  await uvBase.inspect();
  uvBus.state[8].voltage = 7.4;
  const uvSnap = await uvBase.pollTelemetry();
  assert.equal(uvSnap.voltage_unsafe, true);
  assert.equal(uvSnap.alert.code, "BASE_FAULT_STOP");

  // H2: post-write stale race sends urgent zero, clears watchdog, and leaves driving=false
  let postStale = false;
  const postBus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 1, lock: 1});
  const origPostWrite = postBus.writeById.bind(postBus);
  postBus.writeById = async (reg, pairs, bytes, opts) => {
    await origPostWrite(reg, pairs, bytes, opts);
    if (reg === 46 && opts?.kind === "base_drive") postStale = true;
  };
  const postBase = new ctx.BrowserBase(postBus, build);
  await postBase.inspect();
  const postRes = await postBase.drive({x_mps: 0.25}, {isStale: () => postStale});
  assert.equal(postRes.stale, true);
  assert.equal(postRes.driving, false);
  assert.equal(postBase.driving, false);
  assert.equal(postBase.watchdogTimer, null);
  assert.ok([7, 8, 9].every(id => postBus.state[id].vel === 0));
  assert.equal(timers.filter(t => t.ms === 500 && !t.cleared).length, 0);

  // Partial torque (anyTorqueEnabled && !torqueEnabled) releases torque on disconnect
  const partBus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 0, lock: 1});
  partBus.state[7].torque = 1;
  const partBase = new ctx.BrowserBase(partBus, build);
  await partBase.inspect();
  assert.equal(partBase.torqueEnabled, false);
  assert.equal(partBase.anyTorqueEnabled, true);
  await partBase.disconnect();
  assert.ok([7, 8, 9].every(id => partBus.state[id].torque === 0));

  // Real ServoSerial queue: urgent base_stop drops queued base_drive, isStale skips, and close() rejects queued items (H2)
  const writtenFrames = [];
  let releaseFirstWrite = null;
  let resolveRead;
  let firstWrite = true;
  const sCtx = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])),
    performance: {now: () => 0},
    setTimeout: () => 0,
    clearTimeout() {},
  });
  vm.runInContext(fs.readFileSync(path.join(root, "pages-serial.js"), "utf8") + "\nthis.ServoSerial = ServoSerial;", sCtx);
  const fakePort = {
    readable: {getReader: () => ({read: () => new Promise(resolve => { resolveRead = resolve; }), cancel: async () => { resolveRead?.({done: true}); }, releaseLock() {}})},
    writable: {
      getWriter: () => ({
        write: async frame => {
          writtenFrames.push([...frame]);
          if (firstWrite) {
            firstWrite = false;
            await new Promise(resolve => { releaseFirstWrite = resolve; });
          }
        },
        releaseLock() {},
      }),
    },
    close: async () => {},
  };
  const serial = new sCtx.ServoSerial(fakePort);
  const p1 = serial.writeById(46, [[7, 100]], 2, {kind: "other"});
  const pDrive = serial.writeById(46, [[7, 999]], 2, {kind: "base_drive"});
  const pStale = serial.writeById(46, [[7, 888]], 2, {isStale: () => true});
  const pStop = serial.writeById(46, [[7, 0]], 2, {urgent: true, kind: "base_stop"});
  for (let i = 0; i < 10 && !releaseFirstWrite; i++) await Promise.resolve();
  releaseFirstWrite();
  await Promise.all([p1, pDrive, pStale, pStop]);
  assert.equal(writtenFrames.length, 2, "dropped base_drive and stale frame must never be written");
  // close() rejects queued transactions cleanly
  releaseFirstWrite = null;
  firstWrite = true;
  const pHold = serial.writeById(46, [[7, 1]], 2);
  for (let i = 0; i < 10 && !releaseFirstWrite; i++) await Promise.resolve();
  const releaseHold = releaseFirstWrite;
  const pQueued = serial.writeById(46, [[7, 2]], 2);
  const closePromise = serial.close();
  await assert.rejects(pQueued, /closed/i);
  releaseHold();
  await Promise.allSettled([pHold, closePromise]);

  // connectUSB("A", "lekiwi") rejects 12V supply AND missing voltage telemetry immediately (M6)
  for (const mode of ["hot", "missing"]) {
    const testArmBus = {
      port: {id: mode, getInfo: () => ({usbVendorId: 1}), connected: true},
      failure: null,
      feedback: {},
      async calibration() { return structuredClone(fixture.calibration); },
      async positions() {
        const fb = {};
        for (const j of joints) {
          fb[j] = {
            sampled_at: 0, position_raw: home[j], status: 0, drive_pct: 5, current_mA: 80,
            voltage: mode === "hot" ? 12.1 : undefined, temperature: 28,
          };
        }
        testArmBus.feedback = fb;
        return {...home};
      },
      async read(id, reg) {
        const j = joints[id - 1], m = fixture.motors[j];
        if (reg === 21) return [m.p, m.d, m.i];
        if (reg === 55) return [1];
        if (reg === 40) return [0];
        const n = reg === 42 ? home[j] : reg === 16 ? m.power_on_cap : m.active_cap;
        return [n & 255, n >> 8];
      },
      async write() {},
      async close() { testArmBus.closed = true; },
    };
    const armCtx = vm.createContext({
      atob, TextEncoder, crypto, structuredClone,
      performance: {now: () => 0},
      Date: {now: () => 1000},
      setTimeout: () => ({}),
      clearTimeout() {},
      localStorage: {getItem: () => null, setItem() {}},
      navigator: {
        locks: {request: async (_k, commit) => commit()},
        serial: {requestPort: async () => testArmBus.port},
      },
      testArmBus,
    });
    require("./bench-usb-harness.cjs").loadBench(armCtx);
    vm.runInContext(fs.readFileSync(path.join(root, "so101-viewer.js"), "utf8"), armCtx);
    for (const file of ["pages-serial", "motor-health", "lekiwi-build", "lekiwi-base", "arm-config", "arm-verification", "midpoint-reference", "open-pose", "pages-arm"]) {
      vm.runInContext(fs.readFileSync(path.join(root, file + ".js"), "utf8"), armCtx);
    }
    vm.runInContext("ServoSerial.open = async () => testArmBus; this.api = hostedArm;", armCtx);
    await assert.rejects(
      armCtx.api.connectUSB("A", "lekiwi"),
      mode === "hot" ? /12\.1 V.*8\.4 V/i : /valid supply voltage/i,
    );
    assert.equal(testArmBus.closed, true);
  }
});

test("M5 runtime overvoltage latches voltageUnsafe/tuningUnsafe and config-apply preserves tuningUnsafe", async () => {
  const regs = Object.fromEntries(joints.map(j => {
    const m = fixture.motors[j];
    return [j, {p: m.p, d: m.d, i: m.i, power_on_cap: m.power_on_cap, active_cap: m.active_cap, lock: 1, torque: 0, goal: home[j]}];
  }));
  const armBus = {
    port: {id: "A-m5", getInfo: () => ({usbVendorId: 1}), connected: true},
    failure: null,
    feedback: {},
    async calibration() { return structuredClone(fixture.calibration); },
    async positions() {
      const fb = {};
      for (const j of joints) {
        fb[j] = {sampled_at: 0, position_raw: home[j], status: 0, drive_pct: 5, current_mA: 80, voltage: 7.4, temperature: 28};
      }
      armBus.feedback = fb;
      return {...home};
    },
    async read(id, reg) {
      const j = joints[id - 1], r = regs[j];
      if (reg === 21) return [r.p, r.d, r.i];
      if (reg === 55) return [r.lock];
      if (reg === 40) return [r.torque];
      const n = reg === 42 ? r.goal : reg === 16 ? r.power_on_cap : r.active_cap;
      return [n & 255, n >> 8];
    },
    async writeVerified(reg, values) {
      for (const [j, v] of Object.entries(values)) {
        if (reg === 16) regs[j].power_on_cap = v;
        if (reg === 48) regs[j].active_cap = v;
        if (reg === 21) regs[j].p = v;
        if (reg === 22) regs[j].d = v;
        if (reg === 23) regs[j].i = v;
        if (reg === 55) regs[j].lock = v;
      }
    },
    async write() {},
    async close() {},
  };
  const ctx = vm.createContext({
    atob, TextEncoder, crypto, structuredClone,
    performance: {now: () => 0},
    Date: {now: () => 1000},
    setTimeout: () => ({}),
    clearTimeout() {},
    localStorage: {getItem: () => null, setItem() {}},
    navigator: {
      locks: {request: async (_k, commit) => commit()},
      serial: {requestPort: async () => armBus.port},
    },
    armBus,
  });
  require("./bench-usb-harness.cjs").loadBench(ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "so101-viewer.js"), "utf8"), ctx);
  for (const file of ["pages-serial", "motor-health", "lekiwi-build", "lekiwi-base", "arm-config", "arm-verification", "midpoint-reference", "open-pose", "pages-arm"]) {
    vm.runInContext(fs.readFileSync(path.join(root, file + ".js"), "utf8"), ctx);
  }
  vm.runInContext(`
    const OrigFollower = BrowserFollower;
    globalThis.capturedFollowers = [];
    BrowserFollower = class extends OrigFollower {
      constructor(...args) { super(...args); globalThis.capturedFollowers.push(this); }
    };
    ServoSerial.open = async () => armBus;
    this.api = hostedArm;
    this.readArmConfig = readArmConfig;
  `, ctx);

  // Median > 8.7V (8.4 + 0.3) latches voltageUnsafe and tuningUnsafe
  await ctx.api.connectUSB("A", "lekiwi");
  const armMedian = ctx.capturedFollowers.at(-1);
  armMedian.bus.feedback.shoulder_lift.voltage = 8.8;
  for (let i = 0; i < 5; i++) armMedian.pushTelemetrySamples(["shoulder_lift"]);
  const medBreaches = armMedian.evaluateWatchProtection([]);
  assert.ok(medBreaches.some(b => /median 8\.80V exceeded 8\.4V/i.test(b.reason)));
  assert.equal(armMedian.voltageUnsafe, true);
  assert.equal(armMedian.tuningUnsafe, true);

  // Single-packet spike > 9.2V (8.4 + 0.8) latches voltageUnsafe and tuningUnsafe even with healthy median
  armMedian.voltageUnsafe = false;
  armMedian.tuningUnsafe = false;
  armMedian.bus.feedback.elbow_flex.voltage = 9.3;
  const spikeBreaches = armMedian.evaluateWatchProtection([]);
  assert.ok(spikeBreaches.some(b => /spiked to 9\.30V/i.test(b.reason)));
  assert.equal(armMedian.voltageUnsafe, true);
  assert.equal(armMedian.tuningUnsafe, true);

  // config-apply succeeds on the bus but MUST keep tuningUnsafe=true while voltageUnsafe=true
  const cfg = await ctx.readArmConfig(armBus);
  cfg.motors.shoulder_lift.p = 32;
  const applied = await ctx.api.request("config-apply", {label: "A", confirmed: true, configuration: cfg});
  assert.equal(applied.configuration.motors.shoulder_lift.p, 32);
  assert.equal(armMedian.voltageUnsafe, true);
  assert.equal(armMedian.tuningUnsafe, true);
});

test("pollTelemetry with status!=0 and NaN voltage latches voltage_unsafe, and watchdog_ms edits are rejected while driving", async () => {
  const {ctx} = loadBaseContext();
  const build = ctx.defaultLeKiwiBuild();
  const nanBus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 0, lock: 1});
  const origRead = nanBus.read.bind(nanBus);
  nanBus.read = async (id, reg, count) => {
    const bytes = await origRead(id, reg, count);
    if (reg === 56 && count === 15 && id === 7 && nanBus.injectNaN) {
      bytes[6] = 255; // raw byte -> 25.5, override decode below via monkeypatched helper? Use NaN via read returning undefined
      return {
        ...bytes,
        length: 15,
        [2]: bytes[2], [3]: bytes[3], [6]: undefined, [7]: bytes[7], [9]: 1,
      };
    }
    return bytes;
  };
  const nanBase = new ctx.BrowserBase(nanBus, build);
  await nanBase.inspect();
  nanBus.injectNaN = true;
  const snap = await nanBase.pollTelemetry();
  assert.equal(snap.voltage_unsafe, true);
  assert.equal(snap.alert.code, "BASE_FAULT_STOP");
  assert.equal(snap.wheels.left.status, 1);

  // watchdog_ms edit rejected while lekiwiBase.driving === true
  const baseBus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 0, lock: 1});
  const portB = {id: "B-wd", getInfo: () => ({usbVendorId: 2}), connected: true};
  const armCtx = vm.createContext({
    atob, TextEncoder, crypto, structuredClone,
    performance: {now: () => 0},
    Date: {now: () => 1000},
    setTimeout: () => ({}),
    clearTimeout() {},
    localStorage: {getItem: () => null, setItem() {}},
    navigator: {
      locks: {request: async (_k, commit) => commit()},
      serial: {requestPort: async () => portB},
    },
    baseBus,
  });
  require("./bench-usb-harness.cjs").loadBench(armCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "so101-viewer.js"), "utf8"), armCtx);
  for (const file of ["pages-serial", "motor-health", "lekiwi-build", "lekiwi-base", "arm-config", "arm-verification", "midpoint-reference", "open-pose", "pages-arm"]) {
    vm.runInContext(fs.readFileSync(path.join(root, file + ".js"), "utf8"), armCtx);
  }
  vm.runInContext("ServoSerial.open = async () => baseBus; this.api = hostedArm;", armCtx);
  await armCtx.api.request("lekiwi-base-connect");
  await armCtx.api.request("lekiwi-base-drive", {x_mps: 0.2, y_mps: 0, theta_degps: 0});
  const wdEdit = armCtx.defaultLeKiwiBuild();
  wdEdit.connection.watchdog_ms = 800;
  await assert.rejects(
    armCtx.api.request("lekiwi-build-save", {build: wdEdit}),
    /watchdog timeout/i,
  );
});

test("studio-lekiwi mock-DOM walkthrough: conflict banner, savedBuild isolation, mixed preset, stopLatched on USB switch, deduped alerts, and WASD sim", async () => {
  const flush = async () => { for (let i = 0; i < 10; i++) await Promise.resolve(); };
  class FakeElement {
    constructor(tag) {
      this.tagName = String(tag).toUpperCase();
      this.id = "";
      this.className = "";
      this.hidden = false;
      this.disabled = false;
      this.value = "";
      this._text = null;
      this.children = [];
      this.options = [];
      this.attributes = {};
      this._dataset = {};
      this.listeners = new Map();
    }
    get dataset() { return this._dataset; }
    get textContent() {
      if (this._text !== null) return this._text;
      return this.children.map(c => (typeof c === "string" ? c : c.textContent)).join("");
    }
    set textContent(v) {
      this._text = String(v ?? "");
      this.children = [];
    }
    setAttribute(k, v) {
      const s = String(v);
      this.attributes[k] = s;
      if (k === "id") this.id = s;
    }
    getAttribute(k) { return this.attributes[k] ?? null; }
    append(...nodes) {
      this._text = null;
      for (const n of nodes) this.children.push(n);
    }
    replaceChildren(...nodes) {
      this._text = null;
      this.children = [...nodes];
    }
    add(opt) {
      this.options.push(opt);
      this.children.push(opt);
      if (this.options.length === 1 && !this.value) this.value = opt.value;
    }
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, []);
      this.listeners.get(type).push(fn);
    }
    dispatch(type, event = {}) {
      for (const fn of this.listeners.get(type) ?? []) fn({target: this, preventDefault() {}, ...event});
      if (typeof this["on" + type] === "function") this["on" + type]({target: this, preventDefault() {}, ...event});
    }
    click() { this.onclick?.({target: this, preventDefault() {}}); }
    closest() { return null; }
    querySelectorAll(selector) {
      const tags = new Set(selector.split(",").map(s => s.trim().toUpperCase()));
      const out = [];
      const walk = node => {
        if (!node || typeof node === "string") return;
        if (tags.has(node.tagName)) out.push(node);
        for (const ch of node.children ?? []) walk(ch);
      };
      for (const ch of this.children) walk(ch);
      return out;
    }
  }
  const byId = new Map();
  const findById = (node, id) => {
    if (!node || typeof node === "string") return null;
    if (node.id === id) return node;
    for (const ch of node.children ?? []) {
      const found = findById(ch, id);
      if (found) return found;
    }
    return null;
  };
  const rootEl = new FakeElement("section");
  rootEl.id = "lekiwi-workspace";
  rootEl.hidden = true;
  const setupEl = new FakeElement("section");
  setupEl.id = "setup";
  setupEl.hidden = false;
  byId.set("lekiwi-workspace", rootEl);
  byId.set("setup", setupEl);
  const queryId = id => byId.get(id) ?? findById(rootEl, id);

  const windowListeners = new Map();
  const docListeners = new Map();
  let rafCb = null;
  let gamepads = [];
  let lastViewerBase = null;
  const apiCalls = [];
  const studioErrors = [];
  let nextPollBase = {connected: true, driving: false, shared_bus: false, needs_velocity_mode: false, voltage_unsafe: false, wheels: {}};
  let nextStopBase = {connected: true, driving: false, shared_bus: false, needs_velocity_mode: false, voltage_unsafe: false, wheels: {}};

  const uiCtx = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])),
    activeMode: "lekiwi",
    SO101_MODEL: {},
    Option: function(text, value) { const o = new FakeElement("option"); o.textContent = text; o.value = value; return o; },
    document: {
      hidden: false,
      createElement: tag => new FakeElement(tag),
      addEventListener: (t, fn) => docListeners.set(t, fn),
    },
    window: {
      addEventListener: (t, fn) => {
        if (!windowListeners.has(t)) windowListeners.set(t, []);
        windowListeners.get(t).push(fn);
      },
    },
    navigator: {getGamepads: () => gamepads},
    requestAnimationFrame: cb => { rafCb = cb; return 1; },
    cancelAnimationFrame: () => { rafCb = null; },
    createViewer: () => ({scene() {}, base(state) { lastViewerBase = state; }}),
    downloadArmJSON() {},
  });
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-build.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-base.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "studio-lekiwi.js"), "utf8"), uiCtx);

  const initialBuild = uiCtx.defaultLeKiwiBuild();
  const api = async (action, data) => {
    apiCalls.push({action, data});
    if (action === "lekiwi-build-get") return {build: JSON.parse(JSON.stringify(initialBuild))};
    if (action === "lekiwi-base-status") return {base: null};
    if (action === "lekiwi-base-poll") return {base: JSON.parse(JSON.stringify(nextPollBase))};
    if (action === "lekiwi-base-stop") return {base: JSON.parse(JSON.stringify(nextStopBase))};
    return {};
  };
  const ui = uiCtx.createStudioLeKiwiUI({
    api,
    get: queryId,
    confirmAction: async () => true,
    showStudioError: msg => studioErrors.push(msg),
  });
  await flush();
  ui.sync();

  // 1. Mixed 1:345 + 1:191 button populates per-joint overrides in draft, keeping savedBuild isolated
  queryId("lekiwi-mixed-arm-btn").click();
  assert.equal(ui.getDraftBuild().arm.joint_overrides.shoulder_lift.gear_ratio, "1:345");
  assert.equal(ui.getDraftBuild().arm.joint_overrides.wrist_flex.gear_ratio, "1:191");
  assert.deepEqual(Object.keys(ui.getBuild().arm.joint_overrides), []);
  assert.equal(ui.getArmHealthProfile().maxVoltage, 8.4);

  // 2. single_usb mixed-voltage conflict banner renders error & disables Connect base USB, without mutating savedBuild
  const topo = queryId("lekiwi-topology");
  topo.value = "single_usb";
  topo.dispatch("change");
  assert.equal(ui.getValidation().valid, false);
  assert.ok(ui.getValidation().errors.some(e => e.code === "VOLTAGE_RAIL_MISMATCH"));
  assert.match(queryId("lekiwi-validation").textContent, /Error · .*cannot mix/i);
  assert.equal(queryId("lekiwi-base-connect").disabled, true);
  assert.equal(ui.getBuild().connection.topology, "dual_usb");
  // Restore dual_usb
  topo.value = "dual_usb";
  topo.dispatch("change");
  assert.equal(queryId("lekiwi-base-connect").disabled, false);

  // 3. WASD offline simulation updates readout and 3D viewer base pose
  const keydown = windowListeners.get("keydown");
  const keyup = windowListeners.get("keyup");
  for (const fn of keydown) fn({code: "KeyW", target: rootEl, preventDefault() {}});
  rafCb(10);
  rafCb(110);
  assert.ok(lastViewerBase.x > 0, `expected sim x > 0, got ${lastViewerBase.x}`);
  assert.ok(lastViewerBase.wheelAngles[0] !== 0 || lastViewerBase.wheelAngles[2] !== 0);
  assert.match(queryId("lekiwi-readout").textContent, /x 0\.23 m\/s/);
  for (const fn of keyup) fn({code: "KeyW"});

  // 4. Switching to Hardware USB latches stopLatched so deflected gamepad cannot send lekiwi-base-drive until neutral
  ui.setBaseStatus({connected: true, driving: false, shared_bus: false, needs_velocity_mode: false, voltage_unsafe: false, wheels: {}});
  gamepads = [{connected: true, id: "PS2", axes: [0, -1, 0], buttons: []}];
  queryId("lekiwi-target-usb").click();
  rafCb(200);
  await flush();
  assert.equal(apiCalls.filter(c => c.action === "lekiwi-base-drive").length, 0);
  // Return stick to neutral -> clears stopLatched
  gamepads = [{connected: true, id: "PS2", axes: [0, 0, 0], buttons: []}];
  rafCb(350);
  await flush();
  // Now deflect again -> drive IS sent
  gamepads = [{connected: true, id: "PS2", axes: [0, -1, 0], buttons: []}];
  rafCb(500);
  await flush();
  assert.equal(apiCalls.filter(c => c.action === "lekiwi-base-drive").length, 1);

  // 5. Switch back to sim: sendStop surfaces BASE_STOP_FAILED alert, and background sim-mode poll deduplicates alerts
  nextStopBase = {
    connected: true, driving: false, shared_bus: false, needs_velocity_mode: false, voltage_unsafe: false, wheels: {},
    alert: {code: "BASE_STOP_FAILED", message: "Stop write timed out", at: 10},
  };
  queryId("lekiwi-target-sim").click();
  await flush();
  assert.ok(studioErrors.includes("LeKiwi base · Stop write timed out"));
  assert.match(queryId("lekiwi-status").textContent, /Stop write timed out/);

  const errCountBeforePoll = studioErrors.length;
  nextPollBase = {
    connected: true, driving: false, shared_bus: false, needs_velocity_mode: false, voltage_unsafe: false, wheels: {},
    alert: {code: "BASE_FAULT_STOP", message: "Wheel overtemp", at: 42},
  };
  rafCb(1200);
  await flush();
  assert.equal(studioErrors.length, errCountBeforePoll + 1);
  assert.equal(studioErrors.at(-1), "LeKiwi base · Wheel overtemp");
  assert.match(queryId("lekiwi-status").textContent, /Wheel overtemp/);

  // Repeated poll with identical alert must not spam showStudioError
  rafCb(2500);
  await flush();
  assert.equal(studioErrors.length, errCountBeforePoll + 1);
});

test("BrowserBase.jogWheel clamps to 1200, respects direction, enforces guards, and handles stale aborts", async () => {
  const {ctx, timers} = loadBaseContext();
  const build = ctx.defaultLeKiwiBuild();
  build.chassis.wheel_directions = {left: -1, back: 1, right: 1};

  const bus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 0, torque: 0, lock: 1});
  let allowDrive = true;
  const base = new ctx.BrowserBase(bus, build, {canDrive: () => allowDrive});
  await base.inspect();

  await assert.rejects(base.jogWheel({wheel: "front", speed_raw: 400}), /left, back, or right/i);
  await assert.rejects(base.jogWheel({wheel: "left", speed_raw: NaN}), /finite/i);
  await assert.rejects(base.jogWheel({wheel: "left", speed_raw: 400}), /velocity mode/i);

  await base.configureVelocityMode({confirmed: true});
  base.voltageUnsafe = true;
  await assert.rejects(base.jogWheel({wheel: "left", speed_raw: 400}), /voltage/i);
  base.voltageUnsafe = false;
  base.eepromUnsafe = true;
  await assert.rejects(base.jogWheel({wheel: "left", speed_raw: 400}), /EEPROM relock/i);
  base.eepromUnsafe = false;
  allowDrive = false;
  await assert.rejects(base.jogWheel({wheel: "left", speed_raw: 400}), /Stop arm movement/i);
  allowDrive = true;

  // Clamps 5000 -> 1200 and applies left direction -1 -> -1200 sign-magnitude on ID 7 only
  const res = await base.jogWheel({wheel: "left", speed_raw: 5000});
  assert.equal(res.driving, true);
  assert.equal(res.wheel_raw.left, -1200);
  assert.equal(res.wheel_raw.back, 0);
  assert.equal(res.wheel_raw.right, 0);
  assert.equal(bus.state[7].vel, 32768 | 1200);
  assert.equal(bus.state[8].vel, 0);
  assert.equal(bus.state[9].vel, 0);
  assert.equal(bus.state[7].torque, 1);
  assert.ok(timers.some(t => t.ms === 500 && !t.cleared));

  // Pre-write stale skips write entirely
  const preStale = await base.jogWheel({wheel: "right", speed_raw: 500}, {isStale: () => true});
  assert.equal(preStale.stale, true);
  assert.equal(preStale.driving, false);

  // Post-write stale sends urgent zero stop and leaves driving=false
  let staleNow = false;
  const origWrite = bus.writeById.bind(bus);
  bus.writeById = async (reg, pairs, bytes, opts) => {
    await origWrite(reg, pairs, bytes, opts);
    if (reg === 46 && opts?.kind === "base_drive") staleNow = true;
  };
  const postStale = await base.jogWheel({wheel: "back", speed_raw: 600}, {isStale: () => staleNow});
  assert.equal(postStale.stale, true);
  assert.equal(postStale.driving, false);
  assert.equal(base.driving, false);
  assert.ok([7, 8, 9].every(id => bus.state[id].vel === 0));
});

test("pages-arm standalone chassis USB on matched single_usb, rail mismatch still blocked, and wheel jog interlocks", async () => {
  const portA = {id: "A-sa", getInfo: () => ({usbVendorId: 1}), connected: true};
  const portB = {id: "B-sa", getInfo: () => ({usbVendorId: 2}), connected: true};
  const baseBus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 0, lock: 1});
  const armBus = {
    port: portA,
    failure: null,
    feedback: {},
    async calibration() { return structuredClone(fixture.calibration); },
    async positions() {
      const fb = {};
      for (const j of joints) fb[j] = {sampled_at: 0, position_raw: home[j], status: 0, drive_pct: 5, current_mA: 80, voltage: 12.0, temperature: 28};
      armBus.feedback = fb;
      return {...home};
    },
    async read(id, reg) {
      const j = joints[id - 1], m = fixture.motors[j];
      if (reg === 21) return [m.p, m.d, m.i];
      if (reg === 55) return [1];
      if (reg === 40) return [0];
      const n = reg === 42 ? home[j] : reg === 16 ? m.power_on_cap : m.active_cap;
      return [n & 255, n >> 8];
    },
    async write() {},
    async close() {},
  };
  let nextPort = portB;
  const ctx = vm.createContext({
    atob, TextEncoder, crypto, structuredClone,
    performance: {now: () => 0},
    Date: {now: () => 1000},
    setTimeout: () => ({}),
    clearTimeout() {},
    localStorage: {getItem: () => null, setItem() {}},
    navigator: {
      locks: {request: async (_k, commit) => commit()},
      serial: {requestPort: async () => nextPort},
    },
    armBus, baseBus,
  });
  require("./bench-usb-harness.cjs").loadBench(ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "so101-viewer.js"), "utf8"), ctx);
  for (const file of ["pages-serial", "motor-health", "lekiwi-build", "lekiwi-base", "arm-config", "arm-verification", "midpoint-reference", "open-pose", "pages-arm"]) {
    vm.runInContext(fs.readFileSync(path.join(root, file + ".js"), "utf8"), ctx);
  }
  vm.runInContext("ServoSerial.open = async port => port.id === 'B-sa' ? baseBus : armBus; this.api = hostedArm; this.SO101_MOTOR_PRESETS = SO101_MOTOR_PRESETS;", ctx);

  // Mismatched 7.4V arm + 12V chassis on single_usb MUST still fail even with standalone: true
  const mixed = ctx.defaultLeKiwiBuild();
  mixed.connection.topology = "single_usb";
  await assert.rejects(ctx.api.request("lekiwi-build-save", {build: mixed, require_valid: true}), /Single shared USB cannot mix/i);
  await ctx.api.request("lekiwi-build-save", {build: mixed});
  await assert.rejects(ctx.api.request("lekiwi-base-connect", {standalone: true}), /Single shared USB cannot mix/i);

  // Save valid matched 12V single_usb build
  const matched = ctx.defaultLeKiwiBuild();
  matched.connection.topology = "single_usb";
  matched.arm = {...matched.arm, ...ctx.SO101_MOTOR_PRESETS.sts3215_12v_345, preset: "sts3215_12v_345"};
  await ctx.api.request("lekiwi-build-save", {build: matched});

  // Without standalone, single_usb still asks for Arm A first
  await assert.rejects(ctx.api.request("lekiwi-base-connect"), /Connect Arm A first/i);

  // With standalone: true, chassis connects cleanly without Arm A
  const bc = await ctx.api.request("lekiwi-base-connect", {standalone: true});
  assert.equal(bc.base.connected, true);
  assert.equal(bc.base.shared_bus, false);
  assert.equal(bc.base.standalone, true);

  // Connecting Arm A while standalone base is active on single_usb is rejected
  nextPort = portA;
  await assert.rejects(ctx.api.connectUSB("A", "lekiwi"), /Disconnect the standalone LeKiwi base/i);

  // Per-wheel jog works standalone via pages-arm and global stop halts it
  const jr = await ctx.api.request("lekiwi-base-jog-wheel", {wheel: "left", speed_raw: 600});
  assert.equal(jr.driving, true);
  assert.equal(jr.wheel_raw.left, 600);
  assert.equal(jr.wheel_raw.back, 0);
  assert.equal(jr.wheel_raw.right, 0);

  const stopped = await ctx.api.request("stop");
  assert.equal(stopped.base.driving, false);
  assert.ok([7, 8, 9].every(id => baseBus.state[id].vel === 0));

  // With both Arm A and base connected (dual_usb, matched 12V), jogging a wheel blocks hold-pose
  await ctx.api.request("lekiwi-base-disconnect");
  const dualMatched = structuredClone(matched);
  dualMatched.connection.topology = "dual_usb";
  await ctx.api.request("lekiwi-build-save", {build: dualMatched});
  nextPort = portA;
  await ctx.api.connectUSB("A", "lekiwi");
  nextPort = portB;
  await ctx.api.request("lekiwi-base-connect");
  await ctx.api.request("lekiwi-base-jog-wheel", {wheel: "left", speed_raw: 600});
  await assert.rejects(ctx.api.request("hold-pose", {label: "A", confirmed: true}), /Stop the LeKiwi base/i);
  const stoppedDual = await ctx.api.request("stop");
  assert.equal(stoppedDual.base.driving, false);
  assert.ok([7, 8, 9].every(id => baseBus.state[id].vel === 0));
});

test("studio-lekiwi scope switcher and per-wheel bench test work separately in sim and USB modes", async () => {
  const flush = async () => { for (let i = 0; i < 10; i++) await Promise.resolve(); };
  class FakeElement {
    constructor(tag) {
      this.tagName = String(tag).toUpperCase();
      this.id = "";
      this.className = "";
      this.hidden = false;
      this.disabled = false;
      this.value = "";
      this._text = null;
      this.children = [];
      this.options = [];
      this.attributes = {};
      this._dataset = {};
      this.listeners = new Map();
    }
    get dataset() { return this._dataset; }
    get textContent() {
      if (this._text !== null) return this._text;
      return this.children.map(c => (typeof c === "string" ? c : c.textContent)).join("");
    }
    set textContent(v) { this._text = String(v ?? ""); this.children = []; }
    setAttribute(k, v) {
      const s = String(v);
      this.attributes[k] = s;
      if (k === "id") this.id = s;
      if (k.startsWith("data-")) {
        const key = k.slice(5).replace(/-([a-z])/g, (_, ch) => ch.toUpperCase());
        this._dataset[key] = s;
      }
    }
    getAttribute(k) { return this.attributes[k] ?? null; }
    append(...nodes) { this._text = null; for (const n of nodes) this.children.push(n); }
    replaceChildren(...nodes) { this._text = null; this.children = [...nodes]; }
    add(opt) { this.options.push(opt); this.children.push(opt); if (this.options.length === 1 && !this.value) this.value = opt.value; }
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, []);
      this.listeners.get(type).push(fn);
    }
    dispatch(type, event = {}) {
      for (const fn of this.listeners.get(type) ?? []) fn({target: this, preventDefault() {}, ...event});
      if (typeof this["on" + type] === "function") this["on" + type]({target: this, preventDefault() {}, ...event});
    }
    click() { this.dispatch("click"); }
    closest() { return null; }
    querySelectorAll(selector) {
      const m = selector.match(/^([a-z]*)\[([a-z-]+)\]$/i);
      if (m) {
        const tag = m[1].toUpperCase(), attr = m[2], out = [];
        const walk = node => {
          if (!node || typeof node === "string") return;
          if ((!tag || node.tagName === tag) && attr in (node.attributes ?? {})) out.push(node);
          for (const ch of node.children ?? []) walk(ch);
        };
        for (const ch of this.children) walk(ch);
        return out;
      }
      const tags = new Set(selector.split(",").map(s => s.trim().toUpperCase()));
      const out = [];
      const walk = node => {
        if (!node || typeof node === "string") return;
        if (tags.has(node.tagName)) out.push(node);
        for (const ch of node.children ?? []) walk(ch);
      };
      for (const ch of this.children) walk(ch);
      return out;
    }
  }
  const byId = new Map();
  const findById = (node, id) => {
    if (!node || typeof node === "string") return null;
    if (node.id === id) return node;
    for (const ch of node.children ?? []) {
      const found = findById(ch, id);
      if (found) return found;
    }
    return null;
  };
  const rootEl = new FakeElement("section");
  rootEl.id = "lekiwi-workspace";
  rootEl.hidden = true;
  const setupEl = new FakeElement("section");
  setupEl.id = "setup";
  setupEl.hidden = false;
  const pickerEl = new FakeElement("div");
  pickerEl.id = "lekiwi-scope-picker";
  const scopeBtns = {};
  for (const s of ["both", "chassis", "arm"]) {
    const b = new FakeElement("button");
    b.setAttribute("data-lekiwi-scope", s);
    b.setAttribute("aria-pressed", String(s === "both"));
    pickerEl.append(b);
    scopeBtns[s] = b;
  }
  byId.set("lekiwi-workspace", rootEl);
  byId.set("setup", setupEl);
  byId.set("lekiwi-scope-picker", pickerEl);
  const queryId = id => byId.get(id) ?? findById(rootEl, id);

  let rafCb = null;
  let lastViewerBase = null;
  let armMoving = false;
  const scopeChanges = [];
  const baseStatusChanges = [];
  const apiCalls = [];
  const errors = [];

  const uiCtx = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])),
    activeMode: "lekiwi",
    SO101_MODEL: {},
    Option: function(text, value) { const o = new FakeElement("option"); o.textContent = text; o.value = value; return o; },
    document: {hidden: false, createElement: tag => new FakeElement(tag), addEventListener() {}},
    window: {addEventListener() {}},
    navigator: {getGamepads: () => []},
    requestAnimationFrame: cb => { rafCb = cb; return 1; },
    cancelAnimationFrame: () => { rafCb = null; },
    createViewer: () => ({scene() {}, base(state) { lastViewerBase = state; }}),
    downloadArmJSON() {},
  });
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-build.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-base.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "studio-lekiwi.js"), "utf8"), uiCtx);

  const initialBuild = uiCtx.defaultLeKiwiBuild();
  const ui = uiCtx.createStudioLeKiwiUI({
    api: async (action, data) => {
      apiCalls.push({action, data});
      if (action === "lekiwi-build-get") return {build: JSON.parse(JSON.stringify(initialBuild))};
      if (action === "lekiwi-base-status") return {base: null};
      if (action === "lekiwi-base-jog-wheel") return {wheel: data.wheel, driving: true};
      if (action === "lekiwi-base-stop") return {base: {connected: true, driving: false, wheels: {}}};
      return {};
    },
    get: queryId,
    confirmAction: async () => true,
    showStudioError: msg => errors.push(msg),
    onScopeChanged: s => scopeChanges.push(s),
    onBaseStatusChanged: b => baseStatusChanges.push(b),
    isArmMoving: () => armMoving,
    isArmConnected: () => false,
  });
  await flush();
  ui.sync();

  const cards = rootEl.querySelectorAll("section");
  const armCard = cards.find(c => c.getAttribute("aria-labelledby") === "lekiwi-arm-heading");
  const chassisCard = cards.find(c => c.getAttribute("aria-labelledby") === "lekiwi-chassis-heading");
  const driveCard = cards.find(c => c.getAttribute("aria-labelledby") === "lekiwi-drive-heading");

  // Cannot enter Chassis only while arm is moving
  armMoving = true;
  scopeBtns.chassis.click();
  assert.equal(ui.getScope(), "both");
  assert.ok(errors.some(e => /stop Arm A movement/i.test(e)));
  armMoving = false;

  // Enter Chassis only: armCard hides, chassisCard + driveCard + usbControls show, 3D hides arm
  scopeBtns.chassis.click();
  assert.equal(ui.getScope(), "chassis");
  assert.equal(armCard.hidden, true);
  assert.equal(chassisCard.hidden, false);
  assert.equal(driveCard.hidden, false);
  assert.equal(queryId("lekiwi-usb-controls").hidden, false);
  assert.equal(lastViewerBase.showArm, false);

  // Per-wheel bench jog in sim mode spins ONLY wheelAngles[0] without moving x/y/yaw
  const jogLeftFwd = queryId("lekiwi-jog-left-fwd");
  rafCb(5); // idle frame clears stopLatched set by setScope("chassis")
  jogLeftFwd.dispatch("pointerdown");
  rafCb(10);
  rafCb(110);
  assert.equal(lastViewerBase.x, 0);
  assert.equal(lastViewerBase.y, 0);
  assert.equal(lastViewerBase.yaw, 0);
  assert.equal(lastViewerBase.highlightWheel, 0);
  assert.ok(lastViewerBase.wheelAngles[0] > 0);
  assert.equal(lastViewerBase.wheelAngles[1], 0);
  assert.equal(lastViewerBase.wheelAngles[2], 0);
  assert.match(queryId("lekiwi-readout").textContent, /Wheel bench test \(left ID 7\)/);
  jogLeftFwd.dispatch("pointerup");

  // Switch to USB mode, hold jogLeftFwd -> sends lekiwi-base-jog-wheel (780 = 1200 * 0.65), release -> sends stop
  ui.setBaseStatus({connected: true, driving: false, shared_bus: false, standalone: false, needs_velocity_mode: false, voltage_unsafe: false, wheels: {}});
  assert.ok(baseStatusChanges.length >= 1);
  queryId("lekiwi-target-usb").click();
  rafCb(200); // clears stopLatched
  await flush();
  jogLeftFwd.dispatch("pointerdown");
  rafCb(350);
  await flush();
  const jogCalls = apiCalls.filter(c => c.action === "lekiwi-base-jog-wheel");
  assert.equal(jogCalls.length, 1);
  assert.equal(jogCalls[0].data.wheel, "left");
  assert.equal(jogCalls[0].data.speed_raw, 780);
  const stopsBefore = apiCalls.filter(c => c.action === "lekiwi-base-stop").length;
  jogLeftFwd.dispatch("pointerup");
  await flush();
  assert.equal(apiCalls.filter(c => c.action === "lekiwi-base-stop").length, stopsBefore + 1);
  assert.equal(apiCalls.filter(c => c.action === "lekiwi-base-drive").length, 0);

  // Enter Arm only: parks base with sendStop("scope_arm_only"), hides chassisCard & chassis controls, keeps armCard + driveCard (for arm keyboard) visible
  scopeBtns.arm.click();
  await flush();
  assert.equal(ui.getScope(), "arm");
  assert.equal(armCard.hidden, false);
  assert.equal(chassisCard.hidden, true);
  assert.equal(driveCard.hidden, false);
  assert.equal(queryId("lekiwi-wheel-bench").hidden, true);
  assert.equal(queryId("lekiwi-arm-teleop-host").hidden, false);
  assert.equal(queryId("lekiwi-usb-controls").hidden, true);
  assert.ok(apiCalls.some(c => c.action === "lekiwi-base-stop" && c.data?.reason === "scope_arm_only"));
  assert.deepEqual(scopeChanges, ["chassis", "arm"]);

  // Return to Arm + Chassis: all cards visible again and sends scope_change stop
  const stopsBeforeBoth = apiCalls.filter(c => c.action === "lekiwi-base-stop").length;
  scopeBtns.both.click();
  await flush();
  assert.equal(apiCalls.filter(c => c.action === "lekiwi-base-stop").length, stopsBeforeBoth + 1);
  assert.equal(armCard.hidden, false);
  assert.equal(chassisCard.hidden, false);
  assert.equal(driveCard.hidden, false);
  assert.equal(lastViewerBase.showArm, true);
});

test("studio-lekiwi audit regressions: stop coalescing on failure, dead-man jog release blocks deflected stick, and stale poll ignored", async () => {
  const flush = async () => { for (let i = 0; i < 12; i++) await Promise.resolve(); };
  class FakeElement {
    constructor(tag) {
      this.tagName = String(tag).toUpperCase();
      this.id = ""; this.className = ""; this.hidden = false; this.disabled = false; this.value = "";
      this._text = null; this.children = []; this.options = []; this.attributes = {}; this._dataset = {}; this.listeners = new Map();
    }
    get dataset() { return this._dataset; }
    get textContent() { return this._text !== null ? this._text : this.children.map(c => typeof c === "string" ? c : c.textContent).join(""); }
    set textContent(v) { this._text = String(v ?? ""); this.children = []; }
    setAttribute(k, v) {
      const s = String(v); this.attributes[k] = s;
      if (k === "id") this.id = s;
      if (k.startsWith("data-")) this._dataset[k.slice(5).replace(/-([a-z])/g, (_, ch) => ch.toUpperCase())] = s;
    }
    getAttribute(k) { return this.attributes[k] ?? null; }
    append(...nodes) { this._text = null; this.children.push(...nodes); }
    replaceChildren(...nodes) { this._text = null; this.children = [...nodes]; }
    add(opt) { this.options.push(opt); this.children.push(opt); if (this.options.length === 1 && !this.value) this.value = opt.value; }
    addEventListener(type, fn) { if (!this.listeners.has(type)) this.listeners.set(type, []); this.listeners.get(type).push(fn); }
    dispatch(type, event = {}) { for (const fn of this.listeners.get(type) ?? []) fn({target: this, preventDefault() {}, ...event}); if (typeof this["on" + type] === "function") this["on" + type]({target: this, preventDefault() {}, ...event}); }
    click() { this.dispatch("click"); }
    closest() { return null; }
    querySelectorAll(selector) {
      const m = selector.match(/^([a-z]*)\[([a-z-]+)\]$/i);
      const out = [];
      const tags = new Set(selector.split(",").map(s => s.trim().toUpperCase()));
      const walk = node => {
        if (!node || typeof node === "string") return;
        if (m ? ((!m[1] || node.tagName === m[1].toUpperCase()) && m[2] in (node.attributes ?? {})) : tags.has(node.tagName)) out.push(node);
        for (const ch of node.children ?? []) walk(ch);
      };
      for (const ch of this.children) walk(ch);
      return out;
    }
  }
  const byId = new Map();
  const findById = (n, id) => { if (!n || typeof n === "string") return null; if (n.id === id) return n; for (const ch of n.children ?? []) { const f = findById(ch, id); if (f) return f; } return null; };
  const rootEl = new FakeElement("section"); rootEl.id = "lekiwi-workspace"; rootEl.hidden = true;
  const setupEl = new FakeElement("section"); setupEl.id = "setup"; setupEl.hidden = false;
  const pickerEl = new FakeElement("div"); pickerEl.id = "lekiwi-scope-picker";
  const scopeBtns = {};
  for (const s of ["both", "chassis", "arm"]) {
    const b = new FakeElement("button"); b.setAttribute("data-lekiwi-scope", s); b.setAttribute("aria-pressed", String(s === "both"));
    pickerEl.append(b); scopeBtns[s] = b;
  }
  byId.set("lekiwi-workspace", rootEl); byId.set("setup", setupEl); byId.set("lekiwi-scope-picker", pickerEl);
  const queryId = id => byId.get(id) ?? findById(rootEl, id);

  let rafCb = null;
  let gamepads = [];
  let resolvePoll = null;
  let rejectStop = null;
  let firstStop = true;
  const stopReasons = [];
  const apiCalls = [];
  const uiCtx = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])),
    activeMode: "lekiwi", SO101_MODEL: {},
    Option: function(t, v) { const o = new FakeElement("option"); o.textContent = t; o.value = v; return o; },
    document: {hidden: false, createElement: tag => new FakeElement(tag), addEventListener() {}},
    window: {addEventListener() {}},
    navigator: {getGamepads: () => gamepads},
    requestAnimationFrame: cb => { rafCb = cb; return 1; },
    cancelAnimationFrame: () => { rafCb = null; },
    createViewer: () => ({scene() {}, base() {}}),
    downloadArmJSON() {},
  });
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-build.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-base.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "studio-lekiwi.js"), "utf8"), uiCtx);

  const initialBuild = uiCtx.defaultLeKiwiBuild();
  const ui = uiCtx.createStudioLeKiwiUI({
    api: (action, data) => {
      apiCalls.push({action, data});
      if (action === "lekiwi-build-get") return Promise.resolve({build: JSON.parse(JSON.stringify(initialBuild))});
      if (action === "lekiwi-base-status") return Promise.resolve({base: null});
      if (action === "lekiwi-base-poll") return new Promise(resolve => { resolvePoll = resolve; });
      if (action === "lekiwi-base-stop") {
        stopReasons.push(data.reason);
        if (firstStop) {
          firstStop = false;
          return new Promise((_, reject) => { rejectStop = reject; });
        }
        return Promise.resolve({base: {connected: true, driving: false, wheels: {}}});
      }
      return Promise.resolve({driving: true});
    },
    get: queryId, confirmAction: async () => true, showStudioError() {}, isArmMoving: () => false, isArmConnected: () => false,
  });
  await flush();
  ui.sync();
  ui.setBaseStatus({connected: true, driving: false, shared_bus: false, standalone: false, needs_velocity_mode: false, voltage_unsafe: false, wheels: {}});
  queryId("lekiwi-target-usb").click();
  rafCb(10); await flush();

  // 1. Dead-man jog release with deflected gamepad MUST stop and MUST NOT jump into lekiwi-base-drive
  const jogLeftFwd = queryId("lekiwi-jog-left-fwd");
  jogLeftFwd.dispatch("pointerdown", {button: 0});
  rafCb(150); await flush();
  assert.equal(apiCalls.filter(c => c.action === "lekiwi-base-jog-wheel").length, 1);
  gamepads = [{connected: true, id: "PS2", axes: [0, -1, 0], buttons: []}];
  jogLeftFwd.dispatch("pointerup");
  rafCb(300); await flush();
  assert.equal(apiCalls.filter(c => c.action === "lekiwi-base-drive").length, 0);
  // First stop is still in flight; switching to Arm only MUST coalesce and retry after first stop rejects
  scopeBtns.arm.click();
  rejectStop(new Error("transient stop error"));
  await flush();
  assert.deepEqual(stopReasons, ["jog_release", "scope_arm_only"]);

  // 2. Stale poll resolving after a newer stop MUST NOT restore driving=true / stale alert
  gamepads = [];
  scopeBtns.both.click(); await flush();
  rafCb(1200); await flush(); // starts lekiwi-base-poll (pending)
  queryId("lekiwi-stop-all").onclick(); await flush(); // bumps baseStatusRev
  resolvePoll({base: {connected: true, driving: true, wheels: {}, alert: {code: "STALE", message: "Stale poll alert", at: 1}}});
  await flush();
  assert.doesNotMatch(queryId("lekiwi-base-usb-status").textContent, /Stale poll alert/);
});

test("ServoSerial.probeRead does not latch failure on timeout/collision and writeReg emits instruction 3", async () => {
  const written = [];
  let pushRx = null;
  let resolveRead = null;
  const timers = [];
  const sCtx = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])),
    performance: {now: () => 0},
    setTimeout: (cb, ms) => { const t = {cb, ms, cleared: false}; timers.push(t); return t; },
    clearTimeout: t => { if (t) t.cleared = true; },
  });
  vm.runInContext(fs.readFileSync(path.join(root, "pages-serial.js"), "utf8") + "\nthis.ServoSerial = ServoSerial;", sCtx);
  const fakePort = {
    readable: {
      getReader: () => ({
        read: () => new Promise(resolve => {
          resolveRead = resolve;
          pushRx = bytes => { const r = resolveRead; resolveRead = null; r?.({done: false, value: Uint8Array.from(bytes)}); };
        }),
        cancel: async () => { resolveRead?.({done: true}); },
        releaseLock() {},
      }),
    },
    writable: {getWriter: () => ({write: async f => { written.push([...f]); }, releaseLock() {}})},
    close: async () => {},
  };
  const serial = new sCtx.ServoSerial(fakePort);
  const cksum = body => (~body.reduce((a, b) => a + b, 0)) & 255;

  // 1. Clean silence timeout -> ok:false, timeout:true, collision:false, failure NOT latched
  const pSilence = serial.probeRead(5, 3, 2, 40);
  await Promise.resolve(); await Promise.resolve();
  timers.at(-1).cb();
  const rSilence = await pSilence;
  assert.equal(rSilence.ok, false);
  assert.equal(rSilence.timeout, true);
  assert.equal(rSilence.collision, false);
  assert.equal(serial.failure, undefined);

  // 2. Truncated/garbled 3-byte collision (like factory ID 1 clash) -> collision:true, failure NOT latched
  const pClash = serial.probeRead(1, 3, 2, 40);
  await Promise.resolve(); await Promise.resolve();
  pushRx([0x40, 0x00, 0xf8]);
  await Promise.resolve(); await Promise.resolve();
  timers.at(-1).cb();
  const rClash = await pClash;
  assert.equal(rClash.ok, false);
  assert.equal(rClash.collision, true);
  assert.equal(serial.failure, undefined);

  // 3. Subsequent clean probe on ID 7 succeeds
  const pOk = serial.probeRead(7, 3, 2, 40);
  await Promise.resolve(); await Promise.resolve();
  const body = [7, 4, 0, 777 & 255, (777 >> 8) & 255];
  pushRx([255, 255, ...body, cksum(body)]);
  const rOk = await pOk;
  assert.equal(rOk.ok, true);
  assert.deepEqual([...rOk.data], [777 & 255, (777 >> 8) & 255]);

  // 4. writeReg sends Feetech instruction 3 (WRITE) with valid checksum
  await serial.writeReg(1, 5, 7, 1);
  const pkt = written.at(-1);
  assert.deepEqual(pkt.slice(0, 6), [255, 255, 1, 4, 3, 5]);
  assert.equal(pkt[6], 7);
  assert.equal(pkt[7], cksum(pkt.slice(2, 7)));

  // 5. writeReg rejects broadcast 254, bad ID/address, non-finite value, and width outside {1,2}
  await assert.rejects(serial.writeReg(254, 5, 7, 1), /1 to 253/i);
  await assert.rejects(serial.writeReg(0, 5, 7, 1), /1 to 253/i);
  await assert.rejects(serial.writeReg(1, 256, 7, 1), /0 to 255/i);
  await assert.rejects(serial.writeReg(1, 5, NaN, 1), /finite/i);
  await assert.rejects(serial.writeReg(1, 5, 7, 3), /1 or 2 bytes/i);

  // 6. probeRead receiving corrupt/wrong-ID bytes BEFORE a matching valid frame flags collision:true and clears buffer
  const pMixed = serial.probeRead(1, 3, 2, 40);
  await Promise.resolve(); await Promise.resolve();
  const wrongIdBody = [2, 4, 0, 777 & 255, (777 >> 8) & 255];
  const rightIdBody = [1, 4, 0, 777 & 255, (777 >> 8) & 255];
  pushRx([255, 255, ...wrongIdBody, cksum(wrongIdBody), 255, 255, ...rightIdBody, cksum(rightIdBody), 0xAA, 0xBB]);
  const rMixed = await pMixed;
  assert.equal(rMixed.ok, false);
  assert.equal(rMixed.collision, true);
  assert.equal(serial.buffer.length, 0);

  await serial.close();
});

test("scanLeKiwiBus and provisionLeKiwiWheelServo handle happy path, already-set ID, collisions, multi/zero motors, voltage, and relock failure", async () => {
  const {ctx} = loadBaseContext({setTimeout: cb => { cb(); return 0; }, clearTimeout() {}});
  const build = ctx.defaultLeKiwiBuild();

  function makeProbeBus(initialServos, {collisions = [], dropFbAt = -1, failRelock = false} = {}) {
    const servos = new Map(initialServos.map(s => [s.id, {model: 777, mode: 0, torque: 0, lock: 1, voltage: 12.6, temp: 30, status: 0, ...s}]));
    const writes = [];
    let fbCount = 0;
    const bus = {
      servos, writes, closed: false,
      async probeRead(id, reg, count) {
        if (collisions.includes(id)) return {ok: false, timeout: true, collision: true};
        const s = servos.get(id);
        if (!s) return {ok: false, timeout: true, collision: false};
        if (reg === 3) return {ok: true, data: [s.model & 255, (s.model >> 8) & 255]};
        if (reg === 33) return {ok: true, data: [s.mode]};
        if (reg === 40) return {ok: true, data: [s.torque]};
        if (reg === 55) return {ok: true, data: [s.lock]};
        if (reg === 56 && count === 15) {
          fbCount++;
          if (dropFbAt > 0 && fbCount === dropFbAt) return {ok: false, timeout: true, collision: true};
          const data = new Array(15).fill(0);
          data[6] = Math.round(s.voltage * 10);
          data[7] = s.temp;
          data[9] = s.status;
          return {ok: true, data};
        }
        return {ok: true, data: new Array(count).fill(0)};
      },
      async writeReg(id, reg, val) {
        writes.push({id, reg, val});
        const s = servos.get(id);
        if (!s) return;
        if (reg === 40) s.torque = val;
        if (reg === 55) {
          if (val === 1 && failRelock) throw new Error("relock IO error");
          s.lock = val;
        }
        if (reg === 33) s.mode = val;
        if (reg === 5) {
          servos.delete(id);
          s.id = val;
          servos.set(val, s);
        }
      },
      async close() { bus.closed = true; },
    };
    return bus;
  }

  // Happy path: ID 1 (mode 0) -> ID 7 (mode 1, lock 1, torque 0)
  const b1 = makeProbeBus([{id: 1, mode: 0, voltage: 12.6, temp: 31}]);
  const res1 = await ctx.provisionLeKiwiWheelServo(b1, build, {wheel: "left", confirmed: true});
  assert.equal(res1.previous_id, 1);
  assert.equal(res1.id, 7);
  assert.equal(res1.mode, 1);
  assert.equal(res1.lock, 1);
  assert.equal(b1.servos.has(1), false);
  assert.equal(b1.servos.get(7).mode, 1);
  assert.equal(b1.servos.get(7).lock, 1);

  // Already at target ID 7 (mode 0) -> sets mode 1 and relocks
  const bAlready = makeProbeBus([{id: 7, mode: 0, voltage: 12.5}]);
  const resAlready = await ctx.provisionLeKiwiWheelServo(bAlready, build, {wheel: "left", confirmed: true});
  assert.equal(resAlready.previous_id, 7);
  assert.equal(resAlready.id, 7);
  assert.equal(bAlready.servos.get(7).mode, 1);
  assert.equal(bAlready.servos.get(7).lock, 1);

  // Collision abort -> zero writes
  const bCol = makeProbeBus([], {collisions: [1]});
  await assert.rejects(ctx.provisionLeKiwiWheelServo(bCol, build, {wheel: "left", confirmed: true}), /colliding responses on ID 1/i);
  assert.equal(bCol.writes.length, 0);

  // Multiple motors abort -> zero writes
  const bMulti = makeProbeBus([{id: 7}, {id: 8}]);
  await assert.rejects(ctx.provisionLeKiwiWheelServo(bMulti, build, {wheel: "left", confirmed: true}), /Found 2 motors/i);
  assert.equal(bMulti.writes.length, 0);

  // Zero motors abort
  const bZero = makeProbeBus([]);
  await assert.rejects(ctx.provisionLeKiwiWheelServo(bZero, build, {wheel: "left", confirmed: true}), /No wheel motor responded/i);

  // Hidden collision (<10/10 feedback reads) -> zero writes
  const bDrop = makeProbeBus([{id: 1}], {dropFbAt: 5});
  await assert.rejects(ctx.provisionLeKiwiWheelServo(bDrop, build, {wheel: "left", confirmed: true}), /Intermittent or colliding/i);
  assert.equal(bDrop.writes.length, 0);

  // Voltage out of 12V range (7.4V and 14.5V) -> zero writes
  for (const volt of [7.4, 14.5]) {
    const bVolt = makeProbeBus([{id: 1, voltage: volt}]);
    await assert.rejects(ctx.provisionLeKiwiWheelServo(bVolt, build, {wheel: "left", confirmed: true}), /outside configured/i);
    assert.equal(bVolt.writes.length, 0);
  }

  // EEPROM relock failure throws explicit power-cycle guidance
  const bRelock = makeProbeBus([{id: 1, mode: 0}], {failRelock: true});
  await assert.rejects(ctx.provisionLeKiwiWheelServo(bRelock, build, {wheel: "left", confirmed: true}), /EEPROM relock failed; power-cycle/i);

  // Critical #1: faulting motor (status != 0) on model probe is detected by scanLeKiwiBus and blocks provisioning alongside ID 1
  const faultStatusBus = {
    writes: [],
    async probeRead(id, reg, count) {
      if (id === 1 && reg === 3) return {ok: true, data: [777 & 255, (777 >> 8) & 255]};
      if (id === 1 && reg === 33) return {ok: true, data: [0]};
      if (id === 1 && reg === 40) return {ok: true, data: [0]};
      if (id === 1 && reg === 55) return {ok: true, data: [1]};
      if (id === 1 && reg === 56 && count === 15) {
        const d = new Array(15).fill(0); d[6] = 126; d[7] = 30; return {ok: true, data: d};
      }
      if (id === 7 && reg === 3) return {ok: false, status: 0x04, collision: false};
      return {ok: false, timeout: true, collision: false};
    },
    async writeReg(id, reg, val) { faultStatusBus.writes.push({id, reg, val}); },
  };
  const faultScan = await ctx.scanLeKiwiBus(faultStatusBus, {maxId: 20, extraIds: [7]});
  assert.equal(faultScan.servos.length, 2);
  assert.equal(faultScan.servos[1].id, 7);
  assert.equal(faultScan.servos[1].status, 0x04);
  await assert.rejects(ctx.provisionLeKiwiWheelServo(faultStatusBus, build, {wheel: "left", confirmed: true}), /Found 2 motors.*status 0x4/i);
  assert.equal(faultStatusBus.writes.length, 0);

  // Critical #1 + High #2 + Low #9: mOld returning status != 0 fails silence check, relocks BOTH targetId and cur.id, and fails if cur.id relock fails
  const makeOldRespondsBus = ({oldStatus = 0x02, failOldRelock = false} = {}) => {
    const writes = [];
    let idWritten = false;
    let modeVal = 0;
    return {
      writes,
      async probeRead(id, reg, count) {
        if (id === 1 && reg === 3) {
          return idWritten ? {ok: false, status: oldStatus, collision: false} : {ok: true, data: [777 & 255, (777 >> 8) & 255]};
        }
        if (id === 7 && reg === 3 && idWritten) return {ok: true, data: [777 & 255, (777 >> 8) & 255]};
        if (id === 1 && reg === 33) return {ok: true, data: [modeVal]};
        if (id === 1 && reg === 40) return {ok: true, data: [0]};
        if (id === 1 && reg === 55) {
          if (idWritten) return {ok: true, data: [failOldRelock ? 0 : 1]};
          return {ok: true, data: [writes.some(w => w.id === 1 && w.reg === 55 && w.val === 0) ? 0 : 1]};
        }
        if (id === 7 && reg === 55 && idWritten) return {ok: true, data: [1]};
        if (id === 1 && reg === 56 && count === 15) {
          const d = new Array(15).fill(0); d[6] = 126; d[7] = 30; return {ok: true, data: d};
        }
        return {ok: false, timeout: true, collision: false};
      },
      async writeReg(id, reg, val) {
        writes.push({id, reg, val});
        if (id === 1 && reg === 33) modeVal = val;
        if (id === 1 && reg === 5 && val === 7) idWritten = true;
      },
    };
  };
  const bOldLocked = makeOldRespondsBus({oldStatus: 0x02, failOldRelock: false});
  await assert.rejects(ctx.provisionLeKiwiWheelServo(bOldLocked, build, {wheel: "left", confirmed: true}), /Old ID 1 still responded.*mode=1 already written/i);
  assert.ok(bOldLocked.writes.some(w => w.id === 7 && w.reg === 55 && w.val === 1));
  assert.ok(bOldLocked.writes.some(w => w.id === 1 && w.reg === 55 && w.val === 1));

  const bOldUnlockFail = makeOldRespondsBus({oldStatus: 0x02, failOldRelock: true});
  await assert.rejects(ctx.provisionLeKiwiWheelServo(bOldUnlockFail, build, {wheel: "left", confirmed: true}), /EEPROM relock failed; power-cycle.*mode=1 already written/i);

  // High #4: invalid chassis voltage bounds (< 4.5 or > 16) rejected before scan
  const badVBuild = ctx.defaultLeKiwiBuild();
  badVBuild.chassis.max_v = 18;
  await assert.rejects(ctx.provisionLeKiwiWheelServo(makeProbeBus([{id: 1}]), badVBuild, {wheel: "left", confirmed: true}), /4\.5 V <= idle min < max safe <= 16 V/i);

  // Medium #5: sibling wheel ID > 20 (e.g., 21) is scanned and blocks provisioning wheel ID 22
  const highIdBuild = ctx.defaultLeKiwiBuild();
  highIdBuild.chassis.wheel_ids = {left: 22, back: 21, right: 23};
  const bSiblingHigh = makeProbeBus([{id: 1}, {id: 21}]);
  await assert.rejects(ctx.provisionLeKiwiWheelServo(bSiblingHigh, highIdBuild, {wheel: "left", confirmed: true}), /Found 2 motors.*ID 21/i);
  assert.equal(bSiblingHigh.writes.length, 0);
});

test("pages-arm bus-scan and wheel-provision guards always close temp serial bus, and studio-lekiwi motor setup UI works", async () => {
  const portA = {id: "A-prov", getInfo: () => ({usbVendorId: 1}), connected: true};
  const portB = {id: "B-prov", getInfo: () => ({usbVendorId: 2}), connected: true};
  let closeCount = 0;
  let tempServos = [{id: 1, model: 777, mode: 0, torque: 0, lock: 1, voltage: 12.6, temp: 29, status: 0}];
  const tempBus = {
    async probeRead(id, reg, count) {
      const s = tempServos.find(x => x.id === id);
      if (!s) return {ok: false, timeout: true, collision: false};
      if (reg === 3) return {ok: true, data: [s.model & 255, (s.model >> 8) & 255]};
      if (reg === 33) return {ok: true, data: [s.mode]};
      if (reg === 40) return {ok: true, data: [s.torque]};
      if (reg === 55) return {ok: true, data: [s.lock]};
      if (reg === 56 && count === 15) {
        const d = new Array(15).fill(0); d[6] = Math.round(s.voltage * 10); d[7] = s.temp; return {ok: true, data: d};
      }
      return {ok: true, data: new Array(count).fill(0)};
    },
    async writeReg(id, reg, val) {
      const s = tempServos.find(x => x.id === id);
      if (!s) return;
      if (reg === 40) s.torque = val;
      if (reg === 55) s.lock = val;
      if (reg === 33) s.mode = val;
      if (reg === 5) s.id = val;
    },
    async close() { closeCount++; },
  };
  const armBus = {
    port: portA, failure: null, feedback: {},
    async calibration() { return structuredClone(fixture.calibration); },
    async positions() {
      const fb = {}; for (const j of joints) fb[j] = {sampled_at: 0, position_raw: home[j], status: 0, drive_pct: 5, current_mA: 80, voltage: 7.4, temperature: 28};
      armBus.feedback = fb; return {...home};
    },
    async read(id, reg) {
      const j = joints[id - 1], m = fixture.motors[j];
      if (reg === 21) return [m.p, m.d, m.i]; if (reg === 55) return [1]; if (reg === 40) return [0];
      const n = reg === 42 ? home[j] : reg === 16 ? m.power_on_cap : m.active_cap; return [n & 255, n >> 8];
    },
    async write() {}, async close() {},
  };
  const baseBus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 0, lock: 1});
  let nextPort = portB;
  const ctx = vm.createContext({
    atob, TextEncoder, crypto, structuredClone,
    performance: {now: () => 0}, Date: {now: () => 1000},
    setTimeout: cb => { cb(); return 0; }, clearTimeout() {},
    localStorage: {getItem: () => null, setItem() {}},
    navigator: {locks: {request: async (_k, c) => c()}, serial: {requestPort: async () => nextPort}},
    armBus, baseBus, tempBus,
  });
  require("./bench-usb-harness.cjs").loadBench(ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "so101-viewer.js"), "utf8"), ctx);
  for (const file of ["pages-serial", "motor-health", "lekiwi-build", "lekiwi-base", "arm-config", "arm-verification", "midpoint-reference", "open-pose", "pages-arm"]) {
    vm.runInContext(fs.readFileSync(path.join(root, file + ".js"), "utf8"), ctx);
  }
  vm.runInContext("ServoSerial.open = async port => port.id === 'A-prov' ? armBus : tempBus; this.api = hostedArm;", ctx);

  // Unconfirmed provision rejected
  await assert.rejects(ctx.api.request("lekiwi-wheel-provision", {wheel: "left", confirmed: false}), /Confirm only one wheel motor/i);

  // Scan closes temp bus on success
  const scanRes = await ctx.api.request("lekiwi-bus-scan");
  assert.equal(scanRes.servos.length, 1);
  assert.equal(closeCount, 1);

  // Provision succeeds and closes temp bus
  const provRes = await ctx.api.request("lekiwi-wheel-provision", {wheel: "left", confirmed: true});
  assert.equal(provRes.provisioned.id, 7);
  assert.equal(closeCount, 2);

  // Provision closes temp bus even on error (zero motors after moving to 7? No, pass empty list)
  tempServos = [];
  await assert.rejects(ctx.api.request("lekiwi-wheel-provision", {wheel: "back", confirmed: true}), /No wheel motor responded/i);
  assert.equal(closeCount, 3);

  // High #4: blank voltage field, duplicate wheel IDs, and single_usb arm-ID collision (1-6) rejected before opening serial port
  const blankVBuild = ctx.defaultLeKiwiBuild();
  blankVBuild.chassis.max_v = "";
  await assert.rejects(ctx.api.request("lekiwi-wheel-provision", {wheel: "left", confirmed: true, build: blankVBuild}), /valid numbers/i);
  const dupBuild = ctx.defaultLeKiwiBuild();
  dupBuild.chassis.wheel_ids = {left: 7, back: 7, right: 9};
  await assert.rejects(ctx.api.request("lekiwi-wheel-provision", {wheel: "left", confirmed: true, build: dupBuild}), /unique/i);
  const singleOverlapBuild = ctx.defaultLeKiwiBuild();
  singleOverlapBuild.connection.topology = "single_usb";
  singleOverlapBuild.chassis.wheel_ids = {left: 1, back: 8, right: 9};
  await assert.rejects(ctx.api.request("lekiwi-wheel-provision", {wheel: "left", confirmed: true, build: singleOverlapBuild}), /collide with SO-101 arm IDs 1–6/i);
  const badRangeBuild = ctx.defaultLeKiwiBuild();
  badRangeBuild.chassis.load_min_v = 10;
  badRangeBuild.chassis.idle_min_v = 11;
  badRangeBuild.chassis.nominal_v = 12;
  badRangeBuild.chassis.max_v = 17;
  await assert.rejects(ctx.api.request("lekiwi-wheel-provision", {wheel: "left", confirmed: true, build: badRangeBuild}), /4\.5 V <= load < idle < nominal < max <= 16 V/i);
  assert.equal(closeCount, 3);

  // Rejects reusing Arm A's port
  nextPort = portA;
  await ctx.api.connectUSB("A", "lekiwi");
  await assert.rejects(ctx.api.request("lekiwi-bus-scan"), /already connected to an arm/i);
  await assert.rejects(ctx.api.request("lekiwi-wheel-provision", {wheel: "right", confirmed: true}), /already connected to an arm/i);

  // Rejects when lekiwiBase is connected
  vm.runInContext("ServoSerial.open = async () => baseBus;", ctx);
  nextPort = portB;
  await ctx.api.request("lekiwi-base-connect");
  await assert.rejects(ctx.api.request("lekiwi-bus-scan"), /Disconnect the LeKiwi base/i);
  await assert.rejects(ctx.api.request("lekiwi-wheel-provision", {wheel: "right", confirmed: true}), /Disconnect the LeKiwi base/i);

  // studio-lekiwi mock-DOM check for #lekiwi-motor-setup
  const flush = async () => { for (let i = 0; i < 10; i++) await Promise.resolve(); };
  class FakeElement {
    constructor(tag) {
      this.tagName = String(tag).toUpperCase();
      this.id = ""; this.className = ""; this.hidden = false; this.disabled = false; this.value = "";
      this._text = null; this.children = []; this.options = []; this.attributes = {}; this._dataset = {}; this.listeners = new Map();
    }
    get dataset() { return this._dataset; }
    get textContent() { return this._text !== null ? this._text : this.children.map(c => typeof c === "string" ? c : c.textContent).join(""); }
    set textContent(v) { this._text = String(v ?? ""); this.children = []; }
    setAttribute(k, v) { const s = String(v); this.attributes[k] = s; if (k === "id") this.id = s; }
    getAttribute(k) { return this.attributes[k] ?? null; }
    append(...nodes) { this._text = null; this.children.push(...nodes); }
    replaceChildren(...nodes) { this._text = null; this.children = [...nodes]; }
    add(opt) { this.options.push(opt); this.children.push(opt); if (this.options.length === 1 && !this.value) this.value = opt.value; }
    addEventListener(t, fn) { if (!this.listeners.has(t)) this.listeners.set(t, []); this.listeners.get(t).push(fn); }
    dispatch(t, event = {}) { for (const fn of this.listeners.get(t) ?? []) fn({target: this, preventDefault() {}, ...event}); if (typeof this["on" + t] === "function") this["on" + t]({target: this, preventDefault() {}, ...event}); }
    click() { this.onclick?.({target: this, preventDefault() {}}); }
    closest() { return null; }
    querySelectorAll(sel) {
      const tags = new Set(sel.split(",").map(s => s.trim().toUpperCase())), out = [];
      const walk = n => { if (!n || typeof n === "string") return; if (tags.has(n.tagName)) out.push(n); for (const c of n.children ?? []) walk(c); };
      for (const c of this.children) walk(c); return out;
    }
  }
  const byId = new Map();
  const findById = (n, id) => { if (!n || typeof n === "string") return null; if (n.id === id) return n; for (const c of n.children ?? []) { const f = findById(c, id); if (f) return f; } return null; };
  const rootEl = new FakeElement("section"); rootEl.id = "lekiwi-workspace"; rootEl.hidden = true;
  const setupEl = new FakeElement("section"); setupEl.id = "setup"; setupEl.hidden = false;
  byId.set("lekiwi-workspace", rootEl); byId.set("setup", setupEl);
  const queryId = id => byId.get(id) ?? findById(rootEl, id);
  const uiCtx = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])), activeMode: "lekiwi", SO101_MODEL: {},
    Option: function(t, v) { const o = new FakeElement("option"); o.textContent = t; o.value = v; return o; },
    document: {hidden: false, createElement: tag => new FakeElement(tag), addEventListener() {}},
    window: {addEventListener() {}}, navigator: {getGamepads: () => []},
    requestAnimationFrame: () => 1, cancelAnimationFrame() {},
    createViewer: () => ({scene() {}, base() {}}), downloadArmJSON() {},
  });
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-build.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-base.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "studio-lekiwi.js"), "utf8"), uiCtx);
  const initialBuild = uiCtx.defaultLeKiwiBuild();
  let confirmCalls = 0;
  let lastScanExtraIds = null;
  const ui = uiCtx.createStudioLeKiwiUI({
    api: async (action, data) => {
      if (action === "lekiwi-build-get") return {build: JSON.parse(JSON.stringify(initialBuild))};
      if (action === "lekiwi-base-status") return {base: null};
      if (action === "lekiwi-bus-scan") { lastScanExtraIds = data?.extra_ids ?? null; return {servos: [], collisions: [1]}; }
      if (action === "lekiwi-wheel-provision") {
        assert.equal(data.confirmed, true);
        const tid = data.build?.chassis?.wheel_ids?.[data.wheel] ?? 7;
        return {provisioned: {wheel: data.wheel, previous_id: 1, id: tid, mode: 1, torque: 0, lock: 1, voltage: 12.7, temperature: 31}};
      }
      return {};
    },
    get: queryId, confirmAction: async () => { confirmCalls++; return true; }, showStudioError() {},
  });
  await flush();
  ui.sync();
  assert.equal(queryId("lekiwi-provision-left").textContent, "Set Left → ID 7");
  assert.equal(queryId("lekiwi-provision-back").textContent, "Set Back → ID 8");
  assert.equal(queryId("lekiwi-provision-right").textContent, "Set Right → ID 9");
  queryId("lekiwi-scan-bus-btn").click();
  await flush();
  assert.match(queryId("lekiwi-provision-status").textContent, /Collision detected on ID 1/i);
  queryId("lekiwi-provision-left").click();
  await flush();
  assert.equal(confirmCalls, 1);
  assert.match(queryId("lekiwi-provision-state-left").textContent, /✓ ID 7 · Velocity mode 1/);

  // Medium #6: editing wheel ID updates mismatch state (clears green check) and disables button on invalid ID
  const leftIdInput = queryId("lekiwi-wheel-id-left");
  leftIdInput.value = "10";
  leftIdInput.dispatch("input");
  assert.equal(queryId("lekiwi-provision-state-left").textContent, "Last set to ID 7 (target now ID 10)");
  assert.equal(queryId("lekiwi-provision-state-left").className, "lekiwi-wheel-status");
  assert.equal(queryId("lekiwi-provision-left").disabled, false);
  leftIdInput.value = "999";
  leftIdInput.dispatch("input");
  assert.equal(queryId("lekiwi-provision-left").disabled, true);
  leftIdInput.value = "7";
  leftIdInput.dispatch("input");
  assert.equal(queryId("lekiwi-provision-left").disabled, false);
  assert.match(queryId("lekiwi-provision-state-left").textContent, /✓ ID 7 · Velocity mode 1/);

  // Medium #7: provisioning with unsaved draft ID appends Save build reminder
  const rightIdInput = queryId("lekiwi-wheel-id-right");
  rightIdInput.value = "21";
  rightIdInput.dispatch("input");
  assert.match(queryId("lekiwi-scan-bus-btn").textContent, /1–20, 21/);
  // Medium #5: draft extra_ids passed to lekiwi-bus-scan
  queryId("lekiwi-scan-bus-btn").click();
  await flush();
  assert.deepEqual([...lastScanExtraIds], [7, 8, 21]);
  // Medium #7: unsaved draft provision shows Save build reminder
  queryId("lekiwi-provision-right").click();
  await flush();
  assert.equal(confirmCalls, 2);
  assert.match(queryId("lekiwi-provision-status").textContent, /Click Save build to keep these wheel IDs/i);
  // High #4: blank max safe voltage blocks BEFORE confirmAction
  const maxVInput = queryId("lekiwi-chassis-max-v");
  maxVInput.value = "";
  queryId("lekiwi-provision-back").click();
  await flush();
  assert.equal(confirmCalls, 2);
  assert.match(queryId("lekiwi-provision-status").textContent, /chassis max safe voltage/i);
  maxVInput.value = "13";
  // Nit: reset on disconnect
  ui.setBaseStatus({connected: true, driving: false, shared_bus: false, standalone: false, needs_velocity_mode: false, voltage_unsafe: false, wheels: {}});
  assert.equal(queryId("lekiwi-scan-bus-btn").disabled, true);
  assert.equal(queryId("lekiwi-provision-left").disabled, true);
  assert.match(queryId("lekiwi-provision-status").textContent, /Disconnect base USB/i);
  ui.setBaseStatus(null);
  assert.match(queryId("lekiwi-provision-status").textContent, /plug in one new motor at a time/i);
});

test("wrapStsEncoderDelta, BrowserBase sample_seq, and stepLeKiwiFeedbackSim handle velocity, encoder delta, wraparound, staleness, and reset", async () => {
  const {ctx} = loadBaseContext();
  assert.equal(ctx.wrapStsEncoderDelta(10, 0), 10);
  assert.equal(ctx.wrapStsEncoderDelta(0, 10), -10);
  assert.equal(ctx.wrapStsEncoderDelta(5, 4090), 11);
  assert.equal(ctx.wrapStsEncoderDelta(4090, 5), -11);
  assert.equal(ctx.wrapStsEncoderDelta(null, 5), 0);

  // BrowserBase increments sample_seq on inspect() and pollTelemetry()
  const build = ctx.defaultLeKiwiBuild();
  const bus = makeFakeBaseBus([7, 8, 9], {voltage: 12.0, mode: 1, torque: 0, lock: 1});
  const base = new ctx.BrowserBase(bus, build);
  const s1 = await base.inspect();
  assert.equal(s1.sample_seq, 1);
  const s2 = await base.pollTelemetry();
  assert.equal(s2.sample_seq, 2);

  // 1. Velocity-only mock (position_raw stays 0) smoothly integrates bodyVel and wheelAngles
  const simState = {x: 0, y: 0, yaw: 0, wheelAngles: [0, 0, 0]};
  const tracker = ctx.createLeKiwiFeedbackTracker();
  const chassis = build.chassis;
  const fwdRaw = ctx.leKiwiBodyToWheelRaw(0.2, 0, 0, chassis);
  const velStatus = {
    connected: true,
    sample_seq: 1,
    wheels: {
      left: {position_raw: 0, velocity_raw: fwdRaw.left},
      back: {position_raw: 0, velocity_raw: fwdRaw.back},
      right: {position_raw: 0, velocity_raw: fwdRaw.right},
    },
    body_vel: {x_mps: 0.2, y_mps: 0, theta_degps: 0},
  };
  const r1 = ctx.stepLeKiwiFeedbackSim(simState, tracker, velStatus, chassis, 0.1, 1000, 500);
  assert.equal(r1.live, true);
  assert.equal(r1.stale, false);
  assert.ok(Math.abs(simState.x - 0.02) < 1e-6);
  assert.ok(simState.wheelAngles[0] !== 0 && simState.wheelAngles[2] !== 0);

  // 2. Hand-turning wheel with torque off (velocity_raw = 0, encoder wraps 4090 -> 20)
  const simEnc = {x: 0, y: 0, yaw: 0, wheelAngles: [0, 0, 0]};
  const tEnc = ctx.createLeKiwiFeedbackTracker();
  ctx.stepLeKiwiFeedbackSim(simEnc, tEnc, {
    connected: true, sample_seq: 1,
    wheels: {left: {position_raw: 4090, velocity_raw: 0}, back: {position_raw: 100, velocity_raw: 0}, right: {position_raw: 200, velocity_raw: 0}},
  }, chassis, 0.05, 1000, 500);
  assert.equal(simEnc.x, 0);
  assert.equal(simEnc.wheelAngles[0], 0); // first seed sample never jumps
  ctx.stepLeKiwiFeedbackSim(simEnc, tEnc, {
    connected: true, sample_seq: 2,
    wheels: {left: {position_raw: 20, velocity_raw: 0}, back: {position_raw: 100, velocity_raw: 0}, right: {position_raw: 200, velocity_raw: 0}},
  }, chassis, 0.05, 1200, 500);
  const expectedRad = (26 / (4096 / 360)) * (Math.PI / 180);
  assert.ok(Math.abs(simEnc.wheelAngles[0] - expectedRad) < 1e-6);
  assert.ok(simEnc.x !== 0 || simEnc.y !== 0 || simEnc.yaw !== 0);

  // 3. Combined velocity + encoder delta reconciles without double-counting
  const simComb = {x: 0, y: 0, yaw: 0, wheelAngles: [0, 0, 0]};
  const tComb = ctx.createLeKiwiFeedbackTracker();
  ctx.stepLeKiwiFeedbackSim(simComb, tComb, {
    connected: true, sample_seq: 1,
    wheels: {left: {position_raw: 100, velocity_raw: 0}, back: {position_raw: 100, velocity_raw: 0}, right: {position_raw: 100, velocity_raw: 1000}},
  }, chassis, 0.1, 1000, 500); // integrates 100 ticks on right
  ctx.stepLeKiwiFeedbackSim(simComb, tComb, {
    connected: true, sample_seq: 2,
    wheels: {left: {position_raw: 100, velocity_raw: 0}, back: {position_raw: 100, velocity_raw: 0}, right: {position_raw: 200, velocity_raw: 0}},
  }, chassis, 0.1, 1200, 500); // actual delta = 100 ticks, residual = 0!
  const expected100 = (100 / (4096 / 360)) * (Math.PI / 180);
  assert.ok(Math.abs(simComb.wheelAngles[2] - expected100) < 1e-6, `got ${simComb.wheelAngles[2]} vs ${expected100}`);

  // 4. Stale feedback zeroes velocities so robot does not ghost/drift
  const rStale = ctx.stepLeKiwiFeedbackSim(simState, tracker, velStatus, chassis, 0.1, 5000, 500);
  assert.equal(rStale.stale, true);
  assert.equal(rStale.bodyVel.x_mps, 0);
  assert.equal(rStale.wheelVelRaw.left, 0);

  // 4b. Audit Finding #7: stalled wheel (dTicks = 0) rolls back phantom integratedTicks instead of keeping drift
  const simStall = {x: 0, y: 0, yaw: 0, wheelAngles: [0, 0, 0]};
  const tStall = ctx.createLeKiwiFeedbackTracker();
  ctx.stepLeKiwiFeedbackSim(simStall, tStall, {
    connected: true, sample_seq: 1, last_sample_at: 1000,
    wheels: {left: {position_raw: 100, velocity_raw: 0}, back: {position_raw: 100, velocity_raw: 0}, right: {position_raw: 100, velocity_raw: 1000}},
  }, chassis, 0.1, 1000, 500); // dead-reckons +100 ticks
  assert.ok(simStall.wheelAngles[2] > 0);
  ctx.stepLeKiwiFeedbackSim(simStall, tStall, {
    connected: true, sample_seq: 2, last_sample_at: 1200,
    wheels: {left: {position_raw: 100, velocity_raw: 0}, back: {position_raw: 100, velocity_raw: 0}, right: {position_raw: 100, velocity_raw: 0}},
  }, chassis, 0.0, 1200, 500); // encoder stayed at 100 -> rolls back to 0!
  assert.ok(Math.abs(simStall.wheelAngles[2]) < 1e-6, `expected rollback to 0, got ${simStall.wheelAngles[2]}`);

  // 4c. Audit Finding #9: stale baseStatus.last_sample_at is immediately flagged stale even on a fresh tracker
  const tOld = ctx.createLeKiwiFeedbackTracker();
  const rOld = ctx.stepLeKiwiFeedbackSim({x: 0, y: 0, yaw: 0, wheelAngles: [0, 0, 0]}, tOld, {
    connected: true, sample_seq: 9, last_sample_at: 100,
    wheels: {left: {position_raw: 0, velocity_raw: 500}, back: {position_raw: 0, velocity_raw: 0}, right: {position_raw: 0, velocity_raw: -500}},
  }, chassis, 0.1, 5000, 500);
  assert.equal(rOld.stale, true);
  assert.equal(rOld.wheelVelRaw.left, 0);

  // 5. Disconnected resets tracker
  const rOff = ctx.stepLeKiwiFeedbackSim(simState, tracker, {connected: false}, chassis, 0.1, 5100, 500);
  assert.equal(rOff.live, false);
  assert.equal(tracker.prevPos, null);
});

test("studio-lekiwi drives 3D simulator from live hardware USB feedback when Hardware base USB is active", async () => {
  const flush = async () => { for (let i = 0; i < 12; i++) await Promise.resolve(); };
  class FakeElement {
    constructor(tag) {
      this.tagName = String(tag).toUpperCase();
      this.id = ""; this.className = ""; this.hidden = false; this.disabled = false; this.value = "";
      this._text = null; this.children = []; this.options = []; this.attributes = {}; this._dataset = {}; this.listeners = new Map();
    }
    get dataset() { return this._dataset; }
    get textContent() { return this._text !== null ? this._text : this.children.map(c => typeof c === "string" ? c : c.textContent).join(""); }
    set textContent(v) { this._text = String(v ?? ""); this.children = []; }
    setAttribute(k, v) { const s = String(v); this.attributes[k] = s; if (k === "id") this.id = s; }
    getAttribute(k) { return this.attributes[k] ?? null; }
    append(...nodes) { this._text = null; this.children.push(...nodes); }
    replaceChildren(...nodes) { this._text = null; this.children = [...nodes]; }
    add(opt) { this.options.push(opt); this.children.push(opt); if (this.options.length === 1 && !this.value) this.value = opt.value; }
    addEventListener(t, fn) { if (!this.listeners.has(t)) this.listeners.set(t, []); this.listeners.get(t).push(fn); }
    dispatch(t, event = {}) { for (const fn of this.listeners.get(t) ?? []) fn({target: this, preventDefault() {}, ...event}); if (typeof this["on" + t] === "function") this["on" + t]({target: this, preventDefault() {}, ...event}); }
    click() { this.onclick?.({target: this, preventDefault() {}}); }
    closest() { return null; }
    querySelectorAll(sel) {
      const tags = new Set(sel.split(",").map(s => s.trim().toUpperCase())), out = [];
      const walk = n => { if (!n || typeof n === "string") return; if (tags.has(n.tagName)) out.push(n); for (const c of n.children ?? []) walk(c); };
      for (const c of this.children) walk(c); return out;
    }
  }
  const byId = new Map();
  const findById = (n, id) => { if (!n || typeof n === "string") return null; if (n.id === id) return n; for (const c of n.children ?? []) { const f = findById(c, id); if (f) return f; } return null; };
  const rootEl = new FakeElement("section"); rootEl.id = "lekiwi-workspace"; rootEl.hidden = true;
  const setupEl = new FakeElement("section"); setupEl.id = "setup"; setupEl.hidden = false;
  byId.set("lekiwi-workspace", rootEl); byId.set("setup", setupEl);
  const queryId = id => byId.get(id) ?? findById(rootEl, id);
  let rafCb = null, lastViewerBase = null, pollCount = 0;
  const uiCtx = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])), activeMode: "lekiwi", SO101_MODEL: {},
    Option: function(t, v) { const o = new FakeElement("option"); o.textContent = t; o.value = v; return o; },
    document: {hidden: false, createElement: tag => new FakeElement(tag), addEventListener() {}},
    window: {addEventListener() {}}, navigator: {getGamepads: () => []},
    requestAnimationFrame: cb => { rafCb = cb; return 1; }, cancelAnimationFrame() {},
    createViewer: () => ({scene() {}, base(state) { lastViewerBase = state; }}), downloadArmJSON() {},
  });
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-build.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-base.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "studio-lekiwi.js"), "utf8"), uiCtx);
  const initialBuild = uiCtx.defaultLeKiwiBuild();
  const fwdRaw = uiCtx.leKiwiBodyToWheelRaw(0.25, 0, 0, initialBuild.chassis);
  const ui = uiCtx.createStudioLeKiwiUI({
    api: async (action) => {
      if (action === "lekiwi-build-get") return {build: JSON.parse(JSON.stringify(initialBuild))};
      if (action === "lekiwi-base-status") return {base: null};
      if (action === "lekiwi-base-poll") {
        pollCount++;
        return {
          base: {
            connected: true, driving: false, needs_velocity_mode: false, voltage_unsafe: false,
            sample_seq: pollCount + 1,
            wheels: {
              left: {position_raw: 100, velocity_raw: fwdRaw.left, mode: 1, voltage: 12.1, temperature: 29, status: 0},
              back: {position_raw: 100, velocity_raw: fwdRaw.back, mode: 1, voltage: 12.1, temperature: 29, status: 0},
              right: {position_raw: 100, velocity_raw: fwdRaw.right, mode: 1, voltage: 12.1, temperature: 29, status: 0},
            },
            body_vel: {x_mps: 0.25, y_mps: 0, theta_degps: 0},
          },
        };
      }
      return {};
    },
    get: queryId, confirmAction: async () => true, showStudioError() {},
  });
  await flush();
  ui.sync();
  assert.equal(queryId("lekiwi-sim-source").getAttribute("data-source"), "sim");

  queryId("lekiwi-target-usb").click();
  assert.equal(queryId("lekiwi-sim-source").getAttribute("data-source"), "waiting");

  ui.setBaseStatus({
    connected: true, driving: false, needs_velocity_mode: false, voltage_unsafe: false, sample_seq: 1,
    wheels: {
      left: {position_raw: 100, velocity_raw: 0, mode: 1, voltage: 12.0, temperature: 28, status: 0},
      back: {position_raw: 100, velocity_raw: 0, mode: 1, voltage: 12.0, temperature: 28, status: 0},
      right: {position_raw: 100, velocity_raw: 0, mode: 1, voltage: 12.0, temperature: 28, status: 0},
    },
    body_vel: {x_mps: 0, y_mps: 0, theta_degps: 0},
  });
  assert.equal(queryId("lekiwi-sim-source").getAttribute("data-source"), "usb");
  rafCb(250); await flush(); // triggers 200ms poll returning fwdRaw velocity
  assert.equal(pollCount, 1);
  rafCb(350); await flush();
  assert.ok(lastViewerBase.x > 0, `expected live feedback to move sim x > 0, got ${lastViewerBase.x}`);
  assert.match(queryId("lekiwi-readout").textContent, /Live USB feedback · x 0\.25 m\/s/);
});

test("re-audit regressions: idle blur/hidden/panel_hidden never fire global stop, and usbConnect blocks blank/invalid build inputs", async () => {
  const flush = async () => { for (let i = 0; i < 12; i++) await Promise.resolve(); };
  class FakeElement {
    constructor(tag) {
      this.tagName = String(tag).toUpperCase();
      this.id = ""; this.className = ""; this.hidden = false; this.disabled = false; this.value = "";
      this._text = null; this.children = []; this.options = []; this.attributes = {}; this._dataset = {}; this.listeners = new Map();
    }
    get dataset() { return this._dataset; }
    get textContent() { return this._text !== null ? this._text : this.children.map(c => typeof c === "string" ? c : c.textContent).join(""); }
    set textContent(v) { this._text = String(v ?? ""); this.children = []; }
    setAttribute(k, v) { const s = String(v); this.attributes[k] = s; if (k === "id") this.id = s; }
    getAttribute(k) { return this.attributes[k] ?? null; }
    removeAttribute(k) { delete this.attributes[k]; }
    append(...nodes) { this._text = null; this.children.push(...nodes); }
    replaceChildren(...nodes) { this._text = null; this.children = [...nodes]; }
    add(opt) { this.options.push(opt); this.children.push(opt); if (this.options.length === 1 && !this.value) this.value = opt.value; }
    addEventListener(t, fn) { if (!this.listeners.has(t)) this.listeners.set(t, []); this.listeners.get(t).push(fn); }
    dispatch(t, event = {}) { for (const fn of this.listeners.get(t) ?? []) fn({target: this, preventDefault() {}, ...event}); if (typeof this["on" + t] === "function") this["on" + t]({target: this, preventDefault() {}, ...event}); }
    click() { this.onclick?.({target: this, preventDefault() {}}); }
    closest() { return null; }
    querySelectorAll(sel) {
      const tags = new Set(sel.split(",").map(s => s.trim().toUpperCase())), out = [];
      const walk = n => { if (!n || typeof n === "string") return; if (tags.has(n.tagName)) out.push(n); for (const c of n.children ?? []) walk(c); };
      for (const c of this.children) walk(c); return out;
    }
  }
  const byId = new Map();
  const findById = (n, id) => { if (!n || typeof n === "string") return null; if (n.id === id) return n; for (const c of n.children ?? []) { const f = findById(c, id); if (f) return f; } return null; };
  const rootEl = new FakeElement("section"); rootEl.id = "lekiwi-workspace"; rootEl.hidden = true;
  const setupEl = new FakeElement("section"); setupEl.id = "setup"; setupEl.hidden = false;
  byId.set("lekiwi-workspace", rootEl); byId.set("setup", setupEl);
  const queryId = id => byId.get(id) ?? findById(rootEl, id);
  const winListeners = new Map(), docListeners = new Map(), calls = [], errors = [];
  let stopAllCalls = 0;
  const docObj = {hidden: false, createElement: tag => new FakeElement(tag), addEventListener: (t, fn) => docListeners.set(t, fn)};
  const uiCtx = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])), activeMode: "single", SO101_MODEL: {},
    Option: function(t, v) { const o = new FakeElement("option"); o.textContent = t; o.value = v; return o; },
    document: docObj,
    window: {addEventListener: (t, fn) => { if (!winListeners.has(t)) winListeners.set(t, []); winListeners.get(t).push(fn); }},
    navigator: {getGamepads: () => []},
    requestAnimationFrame: () => 1, cancelAnimationFrame() {},
    createViewer: () => ({scene() {}, base() {}}), downloadArmJSON() {},
  });
  vm.runInContext(fs.readFileSync(path.join(root, "studio-input-fields.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-build.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "lekiwi-base.js"), "utf8"), uiCtx);
  vm.runInContext(fs.readFileSync(path.join(root, "studio-lekiwi.js"), "utf8"), uiCtx);
  const initialBuild = uiCtx.defaultLeKiwiBuild();
  const ui = uiCtx.createStudioLeKiwiUI({
    api: async (action, data) => {
      calls.push({action, data});
      if (action === "lekiwi-build-get") return {build: JSON.parse(JSON.stringify(initialBuild))};
      if (action === "lekiwi-base-status") return {base: null};
      return {};
    },
    get: queryId, confirmAction: async () => true, showStudioError: m => errors.push(m),
    onStopAll: () => { stopAllCalls++; },
  });
  await flush();
  ui.sync();
  const stopsBefore = calls.filter(c => c.action === "lekiwi-base-stop").length;

  // High regression #1: blur and hidden in single mode MUST NOT call onStopAll or lekiwi-base-stop
  for (const fn of winListeners.get("blur") ?? []) fn();
  docObj.hidden = true;
  docListeners.get("visibilitychange")?.();
  docObj.hidden = false;
  await flush();
  assert.equal(stopAllCalls, 0);
  assert.equal(calls.filter(c => c.action === "lekiwi-base-stop").length, stopsBefore);

  // Switch to lekiwi visible then hide with no hardware connected -> still no global stop
  uiCtx.activeMode = "lekiwi";
  ui.sync();
  uiCtx.activeMode = "single";
  ui.sync();
  await flush();
  assert.equal(stopAllCalls, 0);
  assert.equal(calls.filter(c => c.action === "lekiwi-base-stop").length, stopsBefore);

  // Medium #2: usbConnectBtn blocks blank voltage field BEFORE lekiwi-build-save / lekiwi-base-connect
  uiCtx.activeMode = "lekiwi";
  ui.sync();
  const maxV = queryId("lekiwi-arm-max-v");
  maxV.value = "";
  queryId("lekiwi-base-connect").click();
  await flush();
  assert.equal(calls.filter(c => c.action === "lekiwi-build-save").length, 0);
  assert.equal(calls.filter(c => c.action === "lekiwi-base-connect").length, 0);
  assert.ok(errors.some(e => /Enter a value for/i.test(e)));
});
