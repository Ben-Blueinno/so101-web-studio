const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const root = path.join(__dirname, "..");
const fixture = require("./fixtures/bench-contact-arm-a.json");
const joints = Object.keys(fixture.calibration);
const home = Object.fromEntries(joints.map(j => [j, 2047]));
const {loadBench} = require("./bench-usb-harness.cjs");

function makeArmFakeElement(tag = "div") {
  let value = "";
  let text = null;
  const node = {
    tagName: String(tag).toUpperCase(),
    id: "",
    className: "",
    hidden: false,
    disabled: false,
    children: [],
    options: [],
    attributes: {},
    listeners: new Map(),
    get value() { return value; },
    set value(v) { value = String(v ?? ""); },
    get textContent() { return text !== null ? text : this.children.map(c => typeof c === "string" ? c : c.textContent).join(""); },
    set textContent(v) { text = String(v ?? ""); this.children = []; },
    setAttribute(k, v) { const s = String(v); this.attributes[k] = s; if (k === "id") this.id = s; },
    getAttribute(k) { return Object.hasOwn(this.attributes, k) ? this.attributes[k] : null; },
    append(...nodes) { text = null; this.children.push(...nodes); },
    replaceChildren(...nodes) { text = null; this.children = [...nodes]; },
    add(opt) { this.options.push(opt); this.children.push(opt); if (this.options.length === 1 && !value) value = opt.value; },
    addEventListener(type, fn) { if (!this.listeners.has(type)) this.listeners.set(type, []); this.listeners.get(type).push(fn); },
    removeEventListener(type, fn) { const arr = this.listeners.get(type); if (!arr) return; const i = arr.indexOf(fn); if (i >= 0) arr.splice(i, 1); },
    dispatch(type, extra = {}) {
      const evt = {type, target: this, preventDefault() { evt.defaultPrevented = true; }, ...extra};
      for (const fn of this.listeners.get(type) ?? []) fn(evt);
      if (typeof this["on" + type] === "function") this["on" + type](evt);
      return evt;
    },
    click() { this.onclick?.({target: this, preventDefault() {}}); },
    closest() { return null; },
  };
  return node;
}

function loadPureTeleop() {
  const ctx = vm.createContext({});
  vm.runInContext(fs.readFileSync(path.join(root, "so101-route-settings.js"), "utf8"), ctx);
  vm.runInContext("const LIMITS = SO101_ROUTE_SETTINGS.limits; const GRIP_HOME = (SO101_ROUTE_SETTINGS.home.gripper - SO101_ROUTE_SETTINGS.gripperAngles[0]) / (SO101_ROUTE_SETTINGS.gripperAngles[1] - SO101_ROUTE_SETTINGS.gripperAngles[0]) * 100;", ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "studio-arm-teleop.js"), "utf8"), ctx);
  vm.runInContext("this.ARM_TELEOP_JOINTS = ARM_TELEOP_JOINTS; this.ARM_TELEOP_KEY_CODES = ARM_TELEOP_KEY_CODES; this.ARM_TELEOP_SPEED_TIERS = ARM_TELEOP_SPEED_TIERS;", ctx);
  return ctx;
}

function createArmHarness({matched = true, holding = true, directions = null, calibration = null, blockTabletop = false, onWriteGoal = null, delayHook = null} = {}) {
  const cal = structuredClone(calibration ?? fixture.calibration);
  const dirs = directions ?? Object.fromEntries(joints.map(j => [j, 1]));
  const pos = {...home};
  const goals = {...home};
  const torque = Object.fromEntries(joints.map(j => [j, holding ? 1 : 0]));
  const writes = [];
  let nowMs = 0;

  const armBus = {
    port: {id: "A-jog", getInfo: () => ({usbVendorId: 1}), connected: true},
    failure: null,
    feedback: {},
    async calibration() { return structuredClone(cal); },
    async positions() {
      const fb = {};
      for (const j of joints) {
        fb[j] = {sampled_at: nowMs, position_raw: pos[j], status: 0, drive_pct: 5, current_mA: 80, voltage: 7.4, temperature: 28};
      }
      armBus.feedback = fb;
      return {...pos};
    },
    async read(id, reg) {
      const j = joints[id - 1], m = fixture.motors[j];
      if (reg === 21) return [m.p, m.d, m.i];
      if (reg === 55) return [1];
      if (reg === 40) return [torque[j]];
      if (reg === 42) return [goals[j] & 255, goals[j] >> 8];
      const n = reg === 16 ? m.power_on_cap : m.active_cap;
      return [n & 255, n >> 8];
    },
    async write(reg, values) {
      writes.push({reg, values: {...values}});
      if (reg === 40) {
        for (const [j, v] of Object.entries(values)) torque[j] = v;
      }
      if (reg === 42) {
        for (const [j, v] of Object.entries(values)) {
          goals[j] = v;
          if (onWriteGoal) onWriteGoal(j, v, pos, goals);
          else pos[j] = v; // instant arrival for fast deterministic tests
        }
      }
    },
    async close() {},
  };

  const baseBus = {
    failure: null,
    async read(id, reg, count) {
      if (reg === 3) return [777 & 255, 777 >> 8];
      if (reg === 55) return [1];
      if (reg === 33) return [1];
      if (reg === 40) return [0];
      if (reg === 56 && count === 15) {
        const d = new Array(15).fill(0); d[6] = 120; d[7] = 28; return d;
      }
      return new Array(count).fill(0);
    },
    async writeById() {},
    async writeVerifiedById() {},
    async close() {},
  };

  const profileData = {id: "arm-a", ...Object.fromEntries(joints.map(j => [j, String(dirs[j])]))};
  const savedSetup = JSON.stringify({
    profiles: {A: profileData, B: {id: "", port: "", calibration_file: ""}},
    files: {}, rests: {}, configurations: {}, verifications: {}, bench_maps: {},
  });

  const ctx = vm.createContext({
    atob, TextEncoder, crypto, structuredClone,
    performance: {now: () => nowMs},
    Date: {now: () => 1000 + nowMs},
    setTimeout: (cb, ms) => {
      if (delayHook) delayHook(cb, ms);
      else if (ms >= 150) return 1; // keep base watchdog armed during synchronous mock tests
      else { nowMs += Math.min(20, ms || 0); cb(); }
      return 1;
    },
    clearTimeout() {},
    localStorage: {getItem: () => savedSetup, setItem() {}},
    navigator: {locks: {request: async (_k, c) => c()}, serial: {requestPort: async () => armBus.port}},
    armBus, baseBus,
  });
  loadBench(ctx, {matched, packetFeedback: true});
  vm.runInContext(fs.readFileSync(path.join(root, "so101-viewer.js"), "utf8"), ctx);
  for (const file of ["pages-serial", "motor-health", "lekiwi-build", "lekiwi-base", "arm-config", "arm-verification", "midpoint-reference", "open-pose", "pages-arm"]) {
    vm.runInContext(fs.readFileSync(path.join(root, file + ".js"), "utf8"), ctx);
  }
  vm.runInContext(`
    ServoSerial.open = async port => port.id === 'A-jog' ? armBus : baseBus;
    this.api = hostedArm;
    this.getArmA = () => {
      const orig = BrowserFollower.prototype.snapshot;
      return lastArmA;
    };
  `, ctx);
  // Hook BrowserFollower constructor to capture arm instance for targeted test setup
  vm.runInContext(`
    const _OrigBF = BrowserFollower;
    BrowserFollower = class extends _OrigBF {
      constructor(...args) { super(...args); globalThis.__armA = this; }
    };
  `, ctx);
  // Patch createBenchRuntime optionally to simulate a tabletop rejection
  if (blockTabletop) {
    vm.runInContext(`
      const _origCBR = createBenchRuntime;
      createBenchRuntime = arm => {
        const b = _origCBR(arm);
        const wrapped = Object.freeze({...b, checkEdge() { throw new Error("Unproved bench step (shoulder_lift): tabletop clearance violated"); }});
        return wrapped;
      };
    `, ctx);
  }
  return {
    ctx,
    pos,
    goals,
    torque,
    writes,
    advanceTime: ms => { nowMs += ms; },
    async connect({hold = holding} = {}) {
      await ctx.api.connectUSB("A", "single");
      const arm = ctx.__armA;
      if (hold) {
        arm.holding = true;
        arm.torqueState = "on";
        arm.holdUnverified = false;
        for (const j of joints) torque[j] = 1;
      }
      return arm;
    },
  };
}

test("pure arm teleop keymap has no chassis overlap, clamps limits, and enforces <= 3 deg hwStep", () => {
  const ctx = loadPureTeleop();
  const chassisKeys = new Set(["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Space", "Escape"]);
  assert.equal(ctx.ARM_TELEOP_JOINTS.length, 6);
  for (const code of ctx.ARM_TELEOP_KEY_CODES) {
    assert.equal(chassisKeys.has(code), false, `arm key ${code} conflicts with chassis`);
  }
  assert.equal(new Set(ctx.ARM_TELEOP_KEY_CODES).size, 12);
  for (const tier of Object.values(ctx.ARM_TELEOP_SPEED_TIERS)) {
    assert.ok(tier.hwStep > 0 && tier.hwStep <= 3.0);
  }

  const single = ctx.computeArmTeleopCommand({keys: new Set(["KeyL"]), speedTier: "medium"});
  assert.equal(single.active, true);
  assert.equal(single.multiKeyBlocked, false);
  assert.equal(single.moves[0].joint, "shoulder_pan");
  assert.equal(single.moves[0].hwStepUnits, 2.0);

  const multi = ctx.computeArmTeleopCommand({keys: new Set(["KeyL", "KeyI"]), speedTier: "fast"});
  assert.equal(multi.multiKeyBlocked, true);
  assert.equal(multi.moves.length, 2);

  const stopCmd = ctx.computeArmTeleopCommand({keys: new Set(["KeyL", "Space"])});
  assert.equal(stopCmd.stopRequested, true);
  assert.equal(stopCmd.active, false);

  const stepped = ctx.stepArmSimPose({gripper: 99, shoulder_pan: 0}, ctx.computeArmTeleopCommand({keys: new Set(["BracketRight", "KeyL"]), speedTier: "fast"}), 1.0);
  assert.equal(stepped.pose.gripper, 100);
  assert.equal(stepped.pose.shoulder_pan, 60);
  assert.deepEqual([...stepped.activeJoints].sort(), ["gripper", "shoulder_pan"]);
});

test("pages-arm arm-jog enforces guards, direction sign, safe clamping, tabletop block, droop watch, and stop race", async () => {
  // 1. Guards: unconfirmed, unverified model_match, holding=false, holdUnverified, tuningUnsafe, bad delta/joint
  const hUnmatched = createArmHarness({matched: false, holding: true});
  await hUnmatched.connect({hold: true});
  await assert.rejects(hUnmatched.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 1, confirmed: false}), /Confirm live USB/i);
  await assert.rejects(hUnmatched.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 1, confirmed: true}), /confirm the model match/i);

  const h = createArmHarness({matched: true, holding: false});
  const arm = await h.connect({hold: false});
  await assert.rejects(h.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 1, confirmed: true}), /holding torque/i);
  arm.holding = true; arm.torqueState = "on"; arm.holdUnverified = true;
  await assert.rejects(h.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 1, confirmed: true}), /holding torque/i);
  arm.holdUnverified = false; arm.tuningUnsafe = true;
  await assert.rejects(h.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 1, confirmed: true}), /unsafe motor/i);
  arm.tuningUnsafe = false;
  await assert.rejects(h.ctx.api.request("arm-jog", {label: "A", joint: "bad_joint", delta_units: 1, confirmed: true}), /valid arm joint/i);
  await assert.rejects(h.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 0, confirmed: true}), /non-zero/i);
  await assert.rejects(h.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 3.5, confirmed: true}), /±3°/);

  // 2. Happy path (+1 direction) moves shoulder_pan by ~2° and updates arm.initial
  for (const j of joints) h.torque[j] = 1;
  const startPan = h.pos.shoulder_pan;
  const res = await h.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 2.0, confirmed: true});
  assert.equal(res.clamped, false);
  assert.ok(h.pos.shoulder_pan > startPan);
  assert.equal(arm.initial.shoulder_pan, h.pos.shoulder_pan);

  // 3. Reversed (-1) direction moves raw encoder negatively for positive delta_units
  const hRev = createArmHarness({matched: true, holding: true, directions: Object.fromEntries(joints.map(j => [j, -1]))});
  await hRev.connect({hold: true});
  const startRev = hRev.pos.shoulder_pan;
  await hRev.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 2.0, confirmed: true});
  assert.ok(hRev.pos.shoulder_pan < startRev);

  // 4. Safe limit clamping near range_max (allows inward escape, blocks outward)
  const cal = structuredClone(fixture.calibration);
  cal.shoulder_pan.range_min = 1900;
  cal.shoulder_pan.range_max = 2200;
  const hLim = createArmHarness({matched: true, holding: true, calibration: cal});
  await hLim.connect({hold: true});
  const margin = Math.floor(5 / (360 / 4095)); // 56 ticks
  const safeMax = 2200 - margin; // 2144
  hLim.pos.shoulder_pan = safeMax - 5;
  const clampedRes = await hLim.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 2.0, confirmed: true});
  assert.equal(clampedRes.clamped, true);
  assert.equal(hLim.pos.shoulder_pan, safeMax);
  const blockedRes = await hLim.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 2.0, confirmed: true});
  assert.equal(blockedRes.clamped, true);
  assert.equal(hLim.pos.shoulder_pan, safeMax);
  // Inward escape succeeds
  const backRes = await hLim.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: -2.0, confirmed: true});
  assert.equal(backRes.clamped, false);
  assert.ok(hLim.pos.shoulder_pan < safeMax);

  // 5. Tabletop clearance rejection aborts BEFORE writing register 42 and preserves holding=true
  const hTbl = createArmHarness({matched: true, holding: true, blockTabletop: true});
  const armTbl = await hTbl.connect({hold: true});
  await assert.rejects(hTbl.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_lift", delta_units: 1.0, confirmed: true}), err => {
    assert.match(err.message, /Unproved bench step/i);
    assert.equal(err.soft_boundary, true);
    return true;
  });
  assert.equal(hTbl.writes.filter(w => w.reg === 42).length, 0);
  assert.equal(armTbl.holding, true);

  // 5b. ServoRangeError (measured position outside calibrated limits) must NEVER be flagged soft_boundary
  const hOor = createArmHarness({matched: true, holding: true});
  await hOor.connect({hold: true});
  hOor.pos.shoulder_pan = 50; // outside calibrated range
  await assert.rejects(hOor.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 1.0, confirmed: true}), err => {
    assert.equal(err.code, "JOINT_OUT_OF_RANGE");
    assert.notEqual(err.soft_boundary, true);
    return true;
  });

  // 6. Armed droop-band watch on shoulder_lift is preserved while jogging shoulder_pan
  const hWatch = createArmHarness({matched: true, holding: true});
  const armWatch = await hWatch.connect({hold: true});
  hWatch.pos.shoulder_lift = 2047 + 8; // within 1.0° (11 ticks) droop band
  armWatch.watches.shoulder_lift = {
    state: "armed", target_raw: 2047, expected_raw: 2047,
    band_deg: 1.0, band_ticks: 11, s_eff: 1, alerted: false,
  };
  const panBefore = hWatch.pos.shoulder_pan;
  await hWatch.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 1.0, confirmed: true});
  assert.ok(hWatch.pos.shoulder_pan > panBefore);
  assert.equal(armWatch.watches.shoulder_lift.state, "armed");

  // 7. Concurrent LeKiwi base driving blocks arm-jog
  const hBase = createArmHarness({matched: true, holding: true});
  await hBase.connect({hold: true});
  hBase.ctx.navigator.serial.requestPort = async () => ({id: "B-base", getInfo: () => ({usbVendorId: 2}), connected: true});
  await hBase.ctx.api.request("lekiwi-base-connect");
  await hBase.ctx.api.request("lekiwi-base-drive", {x_mps: 0.2, y_mps: 0, theta_degps: 0});
  await assert.rejects(hBase.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 1.0, confirmed: true}), /Stop the LeKiwi base/i);

  // 8. Stop race: arm-jog waiting behind scan/stopRevision bump is rejected without moving
  await hBase.ctx.api.request("lekiwi-base-stop", {reason: "test_done"});
  let releaseScan;
  const origPos = hBase.ctx.__armA.bus.positions;
  hBase.ctx.__armA.bus.positions = () => new Promise(res => { releaseScan = () => origPos().then(res); });
  const pendingPoll = hBase.ctx.api.request("telemetry");
  const queuedJog = hBase.ctx.api.request("arm-jog", {label: "A", joint: "shoulder_pan", delta_units: 1.0, confirmed: true});
  await Promise.resolve();
  const stopPromise = hBase.ctx.api.request("stop", {reason: "user_stop"});
  releaseScan();
  await stopPromise;
  await pendingPoll.catch(() => {});
  await assert.rejects(queuedJog, /stopped/i);
  hBase.ctx.__armA.bus.positions = origPos;
});

test("createStudioArmTeleopUI enforces typing suppression, dialog suppression, confirmation gate, auto-disarm, and soft boundary retention", async () => {
  const flush = async () => { for (let i = 0; i < 10; i++) await Promise.resolve(); };
  const winListeners = new Map();
  const docListeners = new Map();
  let dialogOpen = false;
  const host = makeArmFakeElement("div");
  const findById = (n, id) => { if (!n || typeof n === "string") return null; if (n.id === id) return n; for (const c of n.children ?? []) { const f = findById(c, id); if (f) return f; } return null; };
  const q = id => findById(host, id);

  const ctx = vm.createContext({
    Option: function(t, v) { const o = makeArmFakeElement("option"); o.textContent = t; o.value = v; return o; },
    document: {
      hidden: false,
      createElement: tag => makeArmFakeElement(tag),
      querySelector: sel => (sel === "dialog[open]" && dialogOpen ? {} : null),
      addEventListener: (t, fn) => docListeners.set(t, fn),
      removeEventListener: () => {},
    },
    window: {
      addEventListener: (t, fn) => { if (!winListeners.has(t)) winListeners.set(t, []); winListeners.get(t).push(fn); },
      removeEventListener: () => {},
    },
  });
  vm.runInContext(fs.readFileSync(path.join(root, "so101-route-settings.js"), "utf8"), ctx);
  vm.runInContext("const LIMITS = SO101_ROUTE_SETTINGS.limits; const GRIP_HOME = 33;", ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "studio-arm-teleop.js"), "utf8"), ctx);

  let confirmed = false;
  let confirmCalls = 0;
  let stopCalls = 0;
  let jogError = null;
  let jogErrObj = null;
  let activeLabel = "A";
  let visible = true;
  let joggedLabels = [];
  let refreshCalls = 0;
  const errors = [];
  const jogCalls = [];
  let snap = {label: "A", holding: true, hold_unverified: false, bench: {model_match: "confirmed"}, pose: Object.fromEntries(joints.map(j => [j + ".pos", 0])), model_pose: {}};

  const ui = ctx.createStudioArmTeleopUI({
    container: host,
    idPrefix: "test-arm",
    api: async (action, data) => {
      if (action === "arm-jog") {
        jogCalls.push(data);
        if (jogErrObj) throw jogErrObj;
        if (jogError) throw new Error(jogError);
        return {arm: snap, arms: {[activeLabel]: snap}, reading: {joint: data.joint}, clamped: false};
      }
      return {};
    },
    confirmAction: async () => { confirmCalls++; return confirmed; },
    showStudioError: m => errors.push(m),
    getArmLabel: () => activeLabel,
    getArmSnapshot: () => snap,
    isHardwareBlocked: () => false,
    onArmJogged: l => joggedLabels.push(l),
    onRefreshArm: () => { refreshCalls++; },
    onStopAll: () => { stopCalls++; },
    isVisible: () => visible,
    defaultKeyboardEnabled: true,
  });

  const fireKey = (type, evt) => { for (const fn of winListeners.get(type) ?? []) fn({preventDefault() {}, ...evt}); };

  // 1. Typing in INPUT, open dialog, and modifier keys are ignored
  fireKey("keydown", {code: "KeyL", target: {tagName: "INPUT"}});
  assert.equal(ui.tick(10, 0.1), false);
  dialogOpen = true;
  fireKey("keydown", {code: "KeyL", target: {tagName: "BODY"}});
  assert.equal(ui.tick(20, 0.1), false);
  dialogOpen = false;
  fireKey("keydown", {code: "KeyL", ctrlKey: true, target: {tagName: "BODY"}});
  assert.equal(ui.tick(30, 0.1), false);

  // 2. Offline sim moves on KeyL
  fireKey("keydown", {code: "KeyL", target: {tagName: "BODY"}});
  assert.equal(ui.tick(100, 0.1), true);
  assert.ok(ui.getSimPose().shoulder_pan > 0);
  fireKey("keyup", {code: "KeyL"});

  // 3. Hardware USB gate: cancelled confirm stays in sim
  await q("test-arm-target-usb").onclick();
  assert.equal(confirmCalls, 1);
  assert.equal(ui.isHardwareArmed(), false);

  // 4. Confirmed USB arming works, soft_boundary keeps armed, onArmJogged fires on move
  confirmed = true;
  await q("test-arm-target-usb").onclick();
  assert.equal(confirmCalls, 2);
  assert.equal(ui.isHardwareArmed(), true);

  jogErrObj = Object.assign(new Error("Unproved bench step (shoulder_lift): tabletop clearance"), {soft_boundary: true});
  fireKey("keydown", {code: "KeyI", target: {tagName: "BODY"}});
  ui.tick(200, 0.05);
  await flush();
  assert.equal(jogCalls.length, 1);
  assert.equal(ui.isHardwareArmed(), true); // structured soft_boundary keeps armed
  assert.match(q("test-arm-status").textContent, /Blocked/i);

  // Opposite direction (KeyK) succeeds and calls onArmJogged
  jogErrObj = null;
  fireKey("keyup", {code: "KeyI"});
  fireKey("keydown", {code: "KeyK", target: {tagName: "BODY"}});
  ui.tick(300, 0.05);
  await flush();
  assert.equal(jogCalls.length, 2);
  assert.equal(jogCalls[1].delta_units, -2.0);
  assert.deepEqual(joggedLabels, ["A"]);

  // Regression Finding #2: ServoRangeError (even matching "calibrated limits" prose) MUST disarm & refresh
  jogErrObj = Object.assign(new Error("Shoulder lift measured position is outside its calibrated limits"), {code: "JOINT_OUT_OF_RANGE"});
  ui.tick(400, 0.05);
  await flush();
  assert.equal(ui.isHardwareArmed(), false);
  assert.equal(errors.length, 1);
  assert.equal(refreshCalls, 1);
  jogErrObj = null;

  // Regression Finding #1a: switching active arm A -> B while armed MUST immediately disarm & stop
  await q("test-arm-target-usb").onclick();
  assert.equal(ui.isHardwareArmed(), true);
  const stopsBeforeSwitch = stopCalls;
  activeLabel = "B";
  ui.sync();
  assert.equal(ui.isHardwareArmed(), false);
  assert.equal(stopCalls, stopsBeforeSwitch + 1);
  activeLabel = "A";

  // Regression Finding #1b: leaving view (isVisible true -> false) disarms & stops
  await q("test-arm-target-usb").onclick();
  assert.equal(ui.isHardwareArmed(), true);
  const stopsBeforeHide = stopCalls;
  visible = false;
  ui.tick(500, 0.05);
  assert.equal(ui.isHardwareArmed(), false);
  assert.equal(stopCalls, stopsBeforeHide + 1);
  visible = true;
  ui.sync();

  // Blur while armed disarms and stops
  await q("test-arm-target-usb").onclick();
  assert.equal(ui.isHardwareArmed(), true);
  const stopsBefore = stopCalls;
  for (const fn of winListeners.get("blur") ?? []) fn();
  assert.equal(ui.isHardwareArmed(), false);
  assert.equal(stopCalls, stopsBefore + 1);

  // Regression Finding #3: modal dialog opening while armed disarms & stops
  await q("test-arm-target-usb").onclick();
  assert.equal(ui.isHardwareArmed(), true);
  const stopsBeforeDialog = stopCalls;
  dialogOpen = true;
  ui.tick(600, 0.05);
  assert.equal(ui.isHardwareArmed(), false);
  assert.equal(stopCalls, stopsBeforeDialog + 1);
  dialogOpen = false;

  // Regression Low: 3 simultaneous keys (J+L+I) cancel nothing and block USB hardware jog
  await q("test-arm-target-usb").onclick();
  const jogsBefore3Key = jogCalls.length;
  fireKey("keydown", {code: "KeyJ", target: {tagName: "BODY"}});
  fireKey("keydown", {code: "KeyL", target: {tagName: "BODY"}});
  fireKey("keydown", {code: "KeyI", target: {tagName: "BODY"}});
  ui.tick(700, 0.05);
  await flush();
  assert.equal(jogCalls.length, jogsBefore3Key);
  assert.match(q("test-arm-status").textContent, /one arm joint key at a time/i);
});
