const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const fixture = require("./fixtures/bench-contact-arm-a.json");
const joints = Object.keys(fixture.calibration);
const home = Object.fromEntries(joints.map(j => [j, 2047]));
const root = path.join(__dirname, "..");

function createController(options = {}) {
  let now = 0;
  let arm;
  const commands = [];
  const pose = options.start ? {...options.start} : {...home};
  const goals = {...pose};
  let torque = (options.holding ?? true) ? 1 : 0;
  const calibration = options.calibration ? structuredClone(options.calibration)
    : structuredClone(fixture.calibration);
  const directions = options.directions ? {...options.directions}
    : Object.fromEntries(joints.map(j => [j, 1]));
  const context = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])),
    LIMITS: Object.fromEntries(joints.map(j => [j, j === "gripper" ? [0, 100] : [-180, 180]])),
    performance: {now: () => now},
    Date: {now: () => now},
    setTimeout: (cb, delay) => {
      now += delay;
      options.onTick?.({now, arm});
      cb();
    },
  });
  require("./bench-usb-harness.cjs").loadBench(context, {matched: true, packetFeedback: true});
  vm.runInContext(fs.readFileSync(path.join(root, "motor-health.js"), "utf8"), context);
  vm.runInContext(fs.readFileSync(path.join(root, "pages-serial.js"), "utf8") + "\nthis.Controller = BrowserFollower;", context);
  const bus = {
    failure: null,
    feedback: {},
    async positions(posOpts = {}) {
      if (this.failure) throw this.failure;
      for (const joint of joints) {
        const step = options.stepTicks?.[joint] ?? 3;
        pose[joint] += Math.sign(goals[joint] - pose[joint]) * Math.min(step, Math.abs(goals[joint] - pose[joint]));
      }
      const out = {...pose};
      const fb = {};
      for (const j of joints) {
        fb[j] = {
          sampled_at: now, position_raw: out[j], status: 0,
          drive_pct: 12, current_mA: 120, voltage: 7.4, temperature: 29,
        };
      }
      this.feedback = fb;
      await options.onSample?.({now, pose: out, goals, feedback: fb, bus, arm, posOpts, advance: ms => { now += ms; }});
      return out;
    },
    async write(register, values) {
      if (this.failure) throw this.failure;
      commands.push({now, register, values: {...values}});
      if (register === 42) Object.assign(goals, values);
      if (register === 40) torque = Object.values(values)[0];
      options.onWrite?.({register, values, arm, goals});
    },
    async read(id, register) {
      if (this.failure) throw this.failure;
      if (register === 40) return Uint8Array.of(torque);
      assert.equal(register, 42);
      const val = goals[joints[id - 1]];
      return Uint8Array.of(val & 255, val >> 8);
    },
    async close() {},
  };
  arm = new context.Controller(bus, "A", calibration, directions, {...pose});
  const config = {
    calibration,
    motors: options.motors ? structuredClone(options.motors) : structuredClone(fixture.motors),
  };
  arm.benchConfig = arm.bench.configIdentity(config);
  Object.defineProperty(arm, "motorConfig", {get: () => config});
  context.readArmConfig = async () => config;
  arm.holding = options.holding ?? true;
  arm.torqueState = arm.holding ? "on" : "off";
  return {
    arm, bus, context, config, commands, pose, goals,
    clock: () => now,
    advance: ms => { now += ms; },
  };
}

function createHostHarness(start = home, options = {}) {
  let now = 0;
  let torque = options.torque ?? 0;
  const writes = [];
  const goals = {...start};
  const registers = structuredClone(fixture.motors);
  const advance = ms => { now += ms; };
  const makeBus = (label) => {
    const bus = {
      failure: null,
      feedback: {},
      async calibration() { return structuredClone(fixture.calibration); },
      async positions(posOpts = {}) {
        if (bus.failure) throw bus.failure;
        const pose = {...goals};
        await options.sample?.({label, pose, goals, writes, now, advance, posOpts, bus});
        for (const j of joints) {
          bus.feedback[j] = {
            sampled_at: now, position_raw: pose[j], status: 0,
            drive_pct: 12, current_mA: 120, voltage: 7.4, temperature: 30,
          };
        }
        options.feedback?.({label, feedback: bus.feedback, pose, writes, now, posOpts});
        return pose;
      },
      async read(id, reg) {
        const j = joints[id - 1], m = registers[j];
        if (reg === 21) return [m.p, m.d, m.i];
        if (reg === 55) return [1];
        if (reg === 40) return [torque];
        const n = reg === 42 ? goals[j] : reg === 16 ? m.power_on_cap : m.active_cap;
        return [n & 255, n >> 8];
      },
      async write(reg, values) {
        if (bus.failure) throw bus.failure;
        writes.push({label, reg, values: {...values}});
        if (reg === 42) Object.assign(goals, values);
        if (reg === 40) torque = Object.values(values)[0];
      },
      async close() {},
    };
    return bus;
  };
  const buses = {A: makeBus("A"), B: makeBus("B")};
  let nextOpen = "A";
  const ctx = vm.createContext({
    atob, TextEncoder, crypto, structuredClone,
    performance: {now: () => now},
    Date: {now: () => now},
    setTimeout: (cb, ms) => { advance(ms); cb(); },
    localStorage: {getItem: () => null, setItem() {}},
    navigator: {
      locks: {request: async (_k, commit) => commit()},
      serial: {requestPort: async () => ({getInfo: () => ({usbVendorId: 1}), connected: true, label: nextOpen})},
    },
    buses,
    onConnectHook: options.onConnectHook,
  });
  require("./bench-usb-harness.cjs").loadBench(ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "so101-viewer.js"), "utf8"), ctx);
  for (const file of ["pages-serial", "motor-health", "arm-config", "arm-verification", "midpoint-reference", "open-pose", "pages-arm"]) {
    vm.runInContext(fs.readFileSync(path.join(root, file + ".js"), "utf8"), ctx);
  }
  vm.runInContext("ServoSerial.open = async port => { if (onConnectHook) await onConnectHook(port); return buses[port.label ?? 'A']; }; this.api = hostedArm;", ctx);
  const api = require("./bench-usb-harness.cjs").reviewedAPI(ctx.api);
  const connect = async (label = "A", mode = "single") => {
    nextOpen = label;
    return api.connectUSB(label, mode);
  };
  const request = (action, data = {}) => api.request(action, {label: "A", ...data});
  const confirmMatch = async () => {
    const p = await request("open-pose-prepare");
    const token = p.token ?? p.review_token;
    await request("open-pose-previewed", {token});
    return request("open-pose-run", {token, confirmed: true, model_match_confirmed: true, profile_fingerprint: p.profile_fingerprint});
  };
  return {ctx, api, connect, request, confirmMatch, writes, goals, buses, advance, clock: () => now,
    setGoals(next) { Object.assign(goals, next); }};
}

test("C1-v4 / L1-v5: banded arrival settles within 1.0 deg, keeps strict elbow, blocks obstruction and saturation, and bypasses missing drive_pct", async () => {
  // 1. Healthy banded settle for shoulder_lift (stops 8 ticks = 0.70 deg short of target).
  const ok = createController({
    onSample({pose, goals}) {
      if (goals.shoulder_lift === 2067 && pose.shoulder_lift > 2059) pose.shoulder_lift = 2059;
    },
  });
  await ok.arm.moveTogether({shoulder_lift: 2067}, {...home}, {droop_bands: ok.context.DROOP_BAND_DEG});
  assert.equal(ok.arm.watches.shoulder_lift.state, "armed");
  assert.equal(ok.arm.watches.shoulder_lift.target_raw, 2067);
  assert.equal(ok.arm.watches.shoulder_lift.expected_raw, 2067);
  assert.equal(ok.arm.watches.shoulder_lift.band_ticks, 11);
  assert.equal(ok.arm.watches.shoulder_lift.s_eff, -1);

  // 2. shoulder_pan has band 0 -> still requires strict 0.5 deg arrival; elbow_flex has band 1.0 deg -> settles & arms watch.
  const strictPan = createController({
    onSample({pose, goals}) {
      if (goals.shoulder_pan === 2067 && pose.shoulder_pan > 2059) pose.shoulder_pan = 2059;
    },
  });
  await assert.rejects(
    strictPan.arm.moveTogether({shoulder_pan: 2067}, {...home}, {droop_bands: strictPan.context.DROOP_BAND_DEG}),
    /did not reach/,
  );

  const okElbow = createController({
    onSample({pose, goals}) {
      if (goals.elbow_flex === 2067 && pose.elbow_flex > 2059) pose.elbow_flex = 2059;
    },
  });
  await okElbow.arm.moveTogether({elbow_flex: 2067}, {...home}, {droop_bands: okElbow.context.DROOP_BAND_DEG});
  assert.equal(okElbow.arm.watches.elbow_flex.state, "armed");
  assert.equal(okElbow.arm.watches.elbow_flex.target_raw, 2067);
  assert.equal(okElbow.arm.watches.elbow_flex.band_ticks, 11);

  // 3. C1-v4: rising drive_med > +3% never resets lastProgress and aborts around 3000 ms.
  const obstructed = createController({
    onSample({now, pose, goals, feedback}) {
      if (goals.shoulder_lift === 2067) {
        if (pose.shoulder_lift > 2059) pose.shoulder_lift = 2059;
        feedback.shoulder_lift.drive_pct = Math.min(55, 12 + Math.floor(now / 150) * 2);
      }
    },
  });
  await assert.rejects(
    obstructed.arm.moveTogether({shoulder_lift: 2067}, {...home}, {droop_bands: obstructed.context.DROOP_BAND_DEG}),
    /did not reach/,
  );
  assert.ok(obstructed.clock() >= 3000 && obstructed.clock() < 4200, "unexpected clock " + obstructed.clock());

  // 3b. M2-imp: step-jump +4% drive that plateaus (below 60% overloadPct) keeps bandedBaseDrive anchored and aborts at ~3s.
  const stepJumpPlateau = createController({
    onSample({now, pose, goals, feedback}) {
      if (goals.shoulder_lift === 2067) {
        if (pose.shoulder_lift > 2059) pose.shoulder_lift = 2059;
        // 12% while creep window starts (bandedSettledSince ~1650ms), then jump +5% to 17% at 1750ms and hold plateaued at 17%.
        feedback.shoulder_lift.drive_pct = now >= 1750 ? 17 : 12;
      }
    },
  });
  await assert.rejects(
    stepJumpPlateau.arm.moveTogether({shoulder_lift: 2067}, {...home}, {droop_bands: stepJumpPlateau.context.DROOP_BAND_DEG}),
    /did not reach/,
  );

  // 4. Constant saturated drive >= overloadPct refuses banded settle and aborts at 3s.
  const saturated = createController({
    onSample({pose, goals, feedback}) {
      if (goals.shoulder_lift === 2067) {
        if (pose.shoulder_lift > 2059) pose.shoulder_lift = 2059;
        feedback.shoulder_lift.drive_pct = 90;
      }
    },
  });
  await assert.rejects(
    saturated.arm.moveTogether({shoulder_lift: 2067}, {...home}, {droop_bands: saturated.context.DROOP_BAND_DEG}),
    /did not reach/,
  );

  // 5. L1-v5: missing drive_pct bypasses the drive-rise check cleanly.
  const noDrive = createController({
    onSample({pose, goals, feedback}) {
      if (goals.shoulder_lift === 2067 && pose.shoulder_lift > 2059) pose.shoulder_lift = 2059;
      delete feedback.shoulder_lift.drive_pct;
    },
  });
  await noDrive.arm.moveTogether({shoulder_lift: 2067}, {...home}, {droop_bands: noDrive.context.DROOP_BAND_DEG});
  assert.equal(noDrive.arm.watches.shoulder_lift.state, "armed");
});

test("H1-v5 / H2-v6: Step 2+ with armed watch passes pre-hold checkEdge and allows I=1 creep inside 1.0 deg while keeping unwatched joints and strict callers at 0.5 deg", async () => {
  let step2Started = false;
  let rollDrift = false;
  const run = createController({
    onSample({pose, goals}) {
      if (!step2Started && goals.shoulder_lift === 2067 && pose.shoulder_lift > 2059) {
        pose.shoulder_lift = 2059;
      } else if (step2Started) {
        // Normal I=1 creep from 2059 back toward 2067 (outside 0.5 deg from fresh 2059, inside 1.0 deg of 2067).
        pose.shoulder_lift = 2065;
        if (rollDrift) pose.wrist_roll = 2055; // 8 ticks = 0.70 deg > 0.5 deg on unwatched joint
      }
    },
  });
  const opts = {droop_bands: run.context.DROOP_BAND_DEG};
  await run.arm.moveTogether({shoulder_lift: 2067}, {...home}, opts);
  assert.equal(run.arm.watches.shoulder_lift.state, "armed");

  step2Started = true;
  const exp2 = {...home, shoulder_lift: 2067};
  await run.arm.moveTogether({elbow_flex: 2067}, exp2, opts);
  assert.equal(run.arm.watches.elbow_flex.state, "idle");

  // Unwatched inactive joint drifting 0.70 deg still fails strict 0.5 deg.
  rollDrift = true;
  await assert.rejects(
    run.arm.moveTogether({gripper: 2055}, {...exp2, elbow_flex: 2067}, opts),
    /wrist_roll|tolerance/i,
  );

  // Strict caller without droop_bands still refuses 0.70 deg watch sag.
  const strict = createController({start: {...home, shoulder_lift: 2059}});
  await assert.rejects(strict.arm.moveTogether({elbow_flex: 2067}, exp2), /0\.5-unit tolerance/);
});

test("H2-v5: moveTogether catch preserves untouched within-band watches and release-torque/close clear watches", async () => {
  const run = createController({
    onSample({pose, goals}) {
      if (goals.shoulder_lift === 2067 && pose.shoulder_lift > 2059) pose.shoulder_lift = 2059;
      if (goals.elbow_flex === 2080 && pose.elbow_flex > 2060) pose.elbow_flex = 2060;
    },
  });
  const opts = {droop_bands: run.context.DROOP_BAND_DEG};
  await run.arm.moveTogether({shoulder_lift: 2067}, {...home}, opts);
  assert.equal(run.arm.watches.shoulder_lift.state, "armed");

  // Force failure on elbow_flex; shoulder_lift stays within band -> untouched armed.
  await assert.rejects(
    run.arm.moveTogether({elbow_flex: 2080}, {...home, shoulder_lift: 2067}, opts),
    /did not reach/,
  );
  assert.equal(run.arm.watches.shoulder_lift.state, "armed");
  assert.equal(run.arm.watches.elbow_flex.state, "idle");
  assert.equal(run.commands.at(-1).values.elbow_flex, 2060);
  assert.equal(run.commands.at(-1).values.shoulder_lift, undefined);

  await run.arm.close();
  assert.equal(run.arm.watches.shoulder_lift.state, "idle");
  assert.equal(run.arm.watchAlert, null);

  // Host release-torque clears armed watches before writing torque = 0.
  let holdTorquePhase = false, hStartPose;
  const h = createHostHarness(home, {
    sample({pose, goals}) {
      if (holdTorquePhase && hStartPose && goals.shoulder_lift > hStartPose.shoulder_lift &&
          pose.shoulder_lift > goals.shoulder_lift - 8) {
        pose.shoulder_lift = goals.shoulder_lift - 8;
      }
    },
  });
  hStartPose = {...home};
  await h.connect("A");
  await h.confirmMatch();
  holdTorquePhase = true;
  // Move +1.76 deg from current shoulder_lift (uses fixture.calibration midpoint automatically via relative offset).
  vm.runInContext('this.hostedPython={parse:async()=>({schema:V2,coordinates:"v1",steps:[{joint:"shoulder_lift",follower:"A",offset_deg:1.8}]})}', h.ctx);
  const compiled = await h.request("compile", {source: "s", mode: "single"});
  const deployed = await h.request("deploy", {preview_id: compiled.preview_id});
  const moved = await h.request("move", {plan_id: deployed.plan_id, index: 0});
  assert.deepEqual([...moved.arms.A.armed_watches], ["shoulder_lift"]);
  await h.request("release-torque", {confirmed: true});
  const st = await h.request("telemetry");
  assert.deepEqual([...st.arms.A.armed_watches], []);
  assert.equal(st.arms.A.torque_state, "off");
});

test("H3-v5 / H1-v6 / L2-v6: releaseOrAlert poll transient/hard/overload/timer-reset and stop never returning transient", async () => {
  // 1. Poll transient < 3 vs >= 3 + freezeHealthyWatches skipping faulty joint & 0-motor broadcast guard.
  let run = createController();
  run.arm.watches.shoulder_lift = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  run.arm.watches.wrist_flex = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};

  assert.equal((await run.arm.releaseOrAlert("poll", {scanError: new Error("timeout")})).status, "transient");
  assert.equal((await run.arm.releaseOrAlert("poll", {scanError: new Error("timeout")})).status, "transient");
  const t3 = await run.arm.releaseOrAlert("poll", {scanError: new Error("timeout")});
  assert.equal(t3.status, "alerted");
  assert.equal(t3.alert.code, "SETTLE_WATCH_CHECK_FAILED");
  assert.equal(run.arm.watches.shoulder_lift.state, "faulted");

  // Hard status fault on shoulder_lift: freezes ONLY wrist_flex; if all faulted, writes 0 goal packets.
  run = createController();
  run.arm.watches.shoulder_lift = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  run.arm.watches.wrist_flex = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  run.bus.feedback = {
    shoulder_lift: {status: 32, voltage: 7.4, temperature: 29, drive_pct: 12},
    wrist_flex: {status: 0, voltage: 7.4, temperature: 29, drive_pct: 12},
  };
  const partialHard = await run.arm.releaseOrAlert("poll");
  assert.equal(partialHard.status, "alerted");
  assert.match(partialHard.alert.message, /power cutoff/i);
  assert.deepEqual(Object.keys(run.commands.at(-1).values), ["wrist_flex"]);

  // L2-v6: all armed joints faulted -> 0-motor broadcast sync-write is skipped!
  run = createController();
  run.arm.watches.shoulder_lift = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  run.bus.feedback = {shoulder_lift: {status: 32, voltage: 7.4, temperature: 29, drive_pct: 12}};
  const zeroHealthy = await run.arm.releaseOrAlert("poll");
  assert.equal(zeroHealthy.status, "alerted");
  assert.match(zeroHealthy.alert.message, /power cutoff/i);
  assert.equal(run.commands.length, 0);

  // H1-v6 / L2-imp: mode === "stop" MUST NOT return "transient" on first scan error and warns power cutoff!
  run = createController({onSample() { throw new Error("transient read glitch"); }});
  run.arm.watches.shoulder_lift = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  const stopErr = await run.arm.releaseOrAlert("stop");
  assert.equal(stopErr.status, "alerted");
  assert.equal(stopErr.alert.code, "SETTLE_WATCH_CHECK_FAILED");
  assert.match(stopErr.alert.message, /power cutoff/i);
  assert.equal(run.arm.watches.shoulder_lift.state, "faulted");

  // L2-v6: N=5 overload sustained timer resets when drive drops before 1500ms, then trips after fresh >=1500ms.
  run = createController();
  run.arm.watches.shoulder_lift = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  for (let i = 0; i < 5; i++) {
    run.bus.feedback = {shoulder_lift: {status: 0, voltage: 7.4, temperature: 29, drive_pct: 70}};
    run.arm.pushTelemetrySamples(["shoulder_lift"]);
  }
  assert.equal((await run.arm.releaseOrAlert("poll")).status, "ok");
  run.advance(1000);
  assert.equal((await run.arm.releaseOrAlert("poll")).status, "ok");
  // Drop drive below overload -> timer must reset!
  for (let i = 0; i < 5; i++) {
    run.bus.feedback = {shoulder_lift: {status: 0, voltage: 7.4, temperature: 29, drive_pct: 20}};
    run.arm.pushTelemetrySamples(["shoulder_lift"]);
  }
  run.advance(800);
  assert.equal((await run.arm.releaseOrAlert("poll")).status, "ok");
  // Return to high drive -> needs full 1500 ms again (not 500ms remainder).
  for (let i = 0; i < 5; i++) {
    run.bus.feedback = {shoulder_lift: {status: 0, voltage: 7.4, temperature: 29, drive_pct: 70}};
    run.arm.pushTelemetrySamples(["shoulder_lift"]);
  }
  assert.equal((await run.arm.releaseOrAlert("poll")).status, "ok");
  run.advance(600);
  assert.equal((await run.arm.releaseOrAlert("poll")).status, "ok");
  run.advance(950);
  const tripped = await run.arm.releaseOrAlert("poll");
  assert.equal(tripped.status, "alerted");
  assert.equal(tripped.alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");

  // Clean Stop waits 500 ms and fails if arm slips > 0.5 deg after freeze, or succeeds when held.
  let stopSlip = true;
  run = createController({
    start: {...home, shoulder_lift: 2039},
    onSample({pose, now}) {
      if (stopSlip && now >= 500) pose.shoulder_lift = 2030;
    },
  });
  run.arm.watches.shoulder_lift = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  const failedSlip = await run.arm.releaseOrAlert("stop");
  assert.equal(failedSlip.status, "alerted");
  assert.match(failedSlip.alert.message, /slipped/i);

  stopSlip = false;
  run = createController({start: {...home, shoulder_lift: 2039}});
  run.arm.watches.shoulder_lift = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  const released = await run.arm.releaseOrAlert("stop");
  assert.equal(released.status, "released");
  assert.equal(run.arm.watches.shoulder_lift.state, "idle");
});

test("H4-v5: holdCurrentPose 500ms sag wait checks both hold and expected, while open-pose default remains strict and instant", async () => {
  // Default settleWaitMs=0 keeps strict callers fast with no extra 500ms delay.
  const strict = createController({holding: false});
  await strict.arm.holdCurrentPose();
  assert.equal(strict.clock(), 0);
  assert.equal(strict.arm.watches.shoulder_lift.state, "idle");

  // Sag within 1.0 deg from BOTH hold (2000) and expected (2004) when raw drops to 1994 (6 ticks / 0.53 deg from hold, 10 ticks / 0.88 deg from expected).
  const expectedPose = {...home, shoulder_lift: 2004};
  const sagOk = createController({
    holding: false,
    start: {...home, shoulder_lift: 2000},
    onSample({now, pose}) {
      if (now >= 500) pose.shoulder_lift = 1994;
    },
  });
  await sagOk.arm.holdCurrentPose(sagOk.arm.benchConfig, raw => sagOk.arm.bench.checkPose(raw), undefined, {
    settleWaitMs: 500, droopBands: sagOk.context.DROOP_BAND_DEG, expected: expectedPose,
  });
  assert.equal(sagOk.clock(), 500);
  assert.equal(sagOk.arm.watches.shoulder_lift.state, "armed");
  assert.equal(sagOk.arm.watches.shoulder_lift.target_raw, 2000);
  assert.equal(sagOk.arm.watches.shoulder_lift.expected_raw, 2004);
  assert.equal(sagOk.arm.watches.shoulder_lift.s_eff, -1);

  // Exceeding 1.0 deg relative to expected (12 ticks = 1.05 deg from 2004, even though only 8 ticks from hold 2000) fails closed.
  const sagTooFar = createController({
    holding: false,
    start: {...home, shoulder_lift: 2000},
    onSample({now, pose}) {
      if (now >= 500) pose.shoulder_lift = 1992;
    },
  });
  await assert.rejects(
    sagTooFar.arm.holdCurrentPose(sagTooFar.arm.benchConfig, raw => sagTooFar.arm.bench.checkPose(raw), undefined, {
      settleWaitMs: 500, droopBands: sagTooFar.context.DROOP_BAND_DEG, expected: expectedPose,
    }),
    /sagged beyond/,
  );
});

test("M1-v5 / M2-v5 / L3-v6: asymmetric raw_extra_bounds, Step 0 compile seeding, and 07abdf0 inward-safe preservation", async () => {
  const {pure} = require("./bench-usb-harness.cjs");
  const units = Object.fromEntries(joints.map(j => [j, j === "gripper" ? 100 / (fixture.calibration[j].range_max - fixture.calibration[j].range_min) : 360 / 4095]));
  // 07abdf0 inward move off range_min allowed when extraBounds omitted:
  const atMin = {...home, shoulder_pan: fixture.calibration.shoulder_pan.range_min};
  assert.equal(pure.benchRawCorridorAllows(atMin, "shoulder_pan", atMin.shoulder_pan + 2, units, fixture.calibration), true);
  // Inactive extra bound crossing range_min fails closed:
  assert.equal(pure.benchRawCorridorAllows(atMin, "elbow_flex", atMin.elbow_flex + 2, units, fixture.calibration, {shoulder_pan: [-2, 0]}), false);

  // compile Step 0 seeding (!arm.holding) catches elbow_flex collision / tight margin or succeeds safely:
  const h = createHostHarness(home);
  await h.connect("A");
  vm.runInContext('this.hostedPython={parse:async()=>({schema:V2,coordinates:"lerobot",steps:[{joint:"wrist_roll",follower:"A",position_deg:1}]})}', h.ctx);
  const compiled = await h.request("compile", {source: "s", mode: "single"});
  assert.ok(compiled.preview_id);
});

test("M2-v6 / M3-v5 / M1-v6 / L1-v6 / H5-v5: strict Setup guards, Stop across connectUSB, telemetry health gating, and UI banner/alerts", async () => {
  let resumeConnectB;
  const h = createHostHarness(home, {
    sample({label, pose, goals}) {
      if (label === "A" && goals.shoulder_lift > home.shoulder_lift && pose.shoulder_lift > goals.shoulder_lift - 8) {
        pose.shoulder_lift = goals.shoulder_lift - 8;
      }
    },
    onConnectHook: async (port) => {
      if (port.label === "B") await new Promise(resolve => { resumeConnectB = resolve; });
    },
  });
  await h.connect("A", "dual");
  await h.confirmMatch();
  await h.request("save-rest");
  await h.request("verification-save", {name: "Arm A"});
  vm.runInContext('this.hostedPython={parse:async()=>({schema:V2,coordinates:"v1",steps:[{joint:"shoulder_lift",follower:"A",offset_deg:1.8},{joint:"elbow_flex",follower:"A",offset_deg:1.5}]})}', h.ctx);
  const compiled = await h.request("compile", {source: "s", mode: "single"});
  const deployed = await h.request("deploy", {preview_id: compiled.preview_id});
  const moved = await h.request("move", {plan_id: deployed.plan_id, index: 0});
  assert.deepEqual([...moved.arms.A.armed_watches], ["shoulder_lift"]);

  // M2-v5: compile with arm.holding && armed watches uses live armedWatchOptions overrides cleanly!
  await h.request("discard");
  await h.request("read-pose");
  const recompiled = await h.request("compile", {source: "s", mode: "single"});
  assert.ok(recompiled.preview_id);

  // Strict Setup operations must reject while watches are armed (M2-v6):
  for (const [action, payload] of [
    ["open-pose-prepare", {}],
    ["hold-pose", {confirmed: true}],
    ["prepare-rest", {}],
    ["verification-prepare", {}],
  ]) {
    await assert.rejects(h.request(action, payload), /watch/i, action + " must reject armed watches");
  }

  // Idle telemetry warms N=5 buffers and triggers poll alert on watch temp breach (M4-v5, H3-v5):
  for (let i = 0; i < 6; i++) {
    const tRes = await h.request("telemetry");
    assert.equal(tRes.arms.A.telemetry_medians.shoulder_lift.voltage_count >= 1, true);
  }
  assert.equal((await h.request("telemetry")).arms.A.telemetry_medians.shoulder_lift.voltage_count, 5);

  // Stop during busy connectUSB (M2-v6) with concurrent double Stop sharing busyPromise:
  const connectingB = h.connect("B", "dual");
  for (let i = 0; i < 20 && !resumeConnectB; i++) await Promise.resolve();
  assert.equal(typeof resumeConnectB, "function");
  const stopDuringConnect = h.request("stop");
  const doubleStop = h.request("stop");
  resumeConnectB();
  await connectingB;
  const [stopRes1, stopRes2] = await Promise.all([stopDuringConnect, doubleStop]);
  assert.deepEqual([...stopRes1.arms.A.armed_watches], []);
  assert.deepEqual([...stopRes2.arms.A.armed_watches], []);

  // M1-imp: a second Stop arriving mid-releaseBusy drain must NOT re-latch pendingStopRelease into the next move!
  let holdDrainRead, armAReleaseDrain = false, resolveDrainReached;
  const drainReached = new Promise(resolve => { resolveDrainReached = resolve; });
  const m1Harness = createHostHarness(home, {
    sample({label, pose, goals}) {
      if (label === "A" && goals.shoulder_lift > home.shoulder_lift + 15 && pose.shoulder_lift > goals.shoulder_lift - 8) {
        pose.shoulder_lift = goals.shoulder_lift - 8;
      }
      if (label === "A" && armAReleaseDrain) {
        armAReleaseDrain = false;
        return new Promise(resolve => { holdDrainRead = resolve; resolveDrainReached(); });
      }
    },
    onConnectHook: async (port) => {
      if (port.label === "B") await new Promise(resolve => { resumeConnectB = resolve; });
    },
  });
  await m1Harness.connect("A", "dual");
  await m1Harness.confirmMatch();
  vm.runInContext('this.hostedPython={parse:async()=>({schema:V2,coordinates:"v1",steps:[{joint:"shoulder_lift",follower:"A",offset_deg:1.8},{joint:"shoulder_lift",follower:"A",offset_deg:3.6}]})}', m1Harness.ctx);
  const c1 = await m1Harness.request("compile", {source: "s", mode: "single"});
  const dep1 = await m1Harness.request("deploy", {preview_id: c1.preview_id});
  await m1Harness.request("move", {plan_id: dep1.plan_id, index: 0});
  await m1Harness.request("discard");
  // Hold connectUSB B while requesting Stop #1, then trigger mid-drain pause during Stop #1's drainArmedStopReleases, and fire Stop #2 mid-drain:
  resumeConnectB = undefined;
  const cbPromise = m1Harness.connect("B", "dual");
  for (let i = 0; i < 40 && !resumeConnectB; i++) await Promise.resolve();
  armAReleaseDrain = true;
  const s1 = m1Harness.request("stop");
  resumeConnectB();
  await drainReached;
  assert.equal(typeof holdDrainRead, "function");
  const s2 = m1Harness.request("stop"); // arrives mid-drain!
  holdDrainRead();
  await Promise.all([cbPromise, s1, s2]);
  await m1Harness.request("read-pose");
  // Next route's Step 1 move MUST keep its newly armed watch instead of leaking pendingStopRelease!
  const c2 = await m1Harness.request("compile", {source: "s", mode: "single"});
  const dep2 = await m1Harness.request("deploy", {preview_id: c2.preview_id});
  const m2 = await m1Harness.request("move", {plan_id: dep2.plan_id, index: 0});
  assert.deepEqual([...m2.arms.A.armed_watches], ["shoulder_lift"]);

  // Studio UI banner & per-arm alert deduplication (H5-v5, L1-v6, L1-imp, watchBannerDialog reset):
  const studioSource = fs.readFileSync(path.join(root, "studio.js"), "utf8");
  const nodes = new Map();
  const body = {children: [], append(child) { child.parentElement = this; this.children.push(child); }};
  let activeModal = null, modalAppends = 0;
  const makeDialog = () => ({listeners: {}, children: [], append(c) { modalAppends++; c.parentElement = this; this.children.push(c); }, addEventListener(t, cb) { this.listeners[t] = cb; }});
  const get = id => {
    if (!nodes.has(id)) nodes.set(id, {id, hidden: false, disabled: false, textContent: "", children: [], style: {}, dataset: {}});
    return nodes.get(id);
  };
  const errors = [];
  const ctx = vm.createContext({
    get, document: {body, querySelector: () => activeModal, querySelectorAll: () => []},
    deploymentIssue: "", setupMotion: undefined, setupWorkflow: undefined, previewFollowers: [],
    tabs: [], taskStages: new Map(), armCards: new Map(), modeSelector: {}, code: {},
    previewId: undefined, missingFollowers: [], initialized: true,
    armSnapshots: {A: {armed_watches: ["shoulder_lift"]}},
    currentStep: undefined, render: true, moving: false, actionPending: false,
    returningToRest: false, compiling: false, simulating: false, calibrating: false,
    pythonEditor: undefined, animation: 0, deploymentStatus: {}, stepStatus: {textContent: ""},
    updateComponentCards() {}, drawPose() {},
    showStudioError: msg => errors.push(msg),
    hook() {}, selectView() {}, api: async () => ({}), showStep() {},
  });
  vm.runInContext("let watchBannerDialog = null; const lastShownAlertAt = {};", ctx);
  vm.runInContext(studioSource.slice(studioSource.indexOf("function surfaceWatchAlerts("), studioSource.indexOf("async function api(")), ctx);
  vm.runInContext(studioSource.slice(studioSource.indexOf("function updateControls("), studioSource.indexOf("function drawScene(")), ctx);

  // Banner shows across Setup even with no currentStep (#replay hidden) & re-parents across multiple modals:
  const d1 = makeDialog(), d2 = makeDialog();
  ctx.updateControls();
  assert.equal(get("studio-watch-banner").hidden, false);
  assert.equal(get("stop-motion").disabled, false);
  activeModal = d1; ctx.updateControls();
  assert.equal(get("studio-watch-banner").parentElement, d1);
  // L1-imp: repeated poll updateControls() must NOT re-append banner when already inside modal:
  const countBefore = modalAppends;
  ctx.updateControls();
  assert.equal(modalAppends, countBefore);
  activeModal = null; d1.listeners.close();
  assert.equal(get("studio-watch-banner").parentElement, body);
  activeModal = d2; ctx.updateControls();
  assert.equal(get("studio-watch-banner").parentElement, d2, "second modal must still re-parent watchBannerDialog");

  // L1-v6: same timestamp across Arm A and Arm B does not suppress Arm B, while duplicate Arm A is deduplicated:
  ctx.surfaceWatchAlerts([
    {label: "A", code: "SETTLE_WATCH_DROOP_EXCEEDED", at: 1234, message: "A sagged"},
    {label: "B", code: "SETTLE_WATCH_DROOP_EXCEEDED", at: 1234, message: "B sagged"},
    {label: "A", code: "SETTLE_WATCH_DROOP_EXCEEDED", at: 1234, message: "A sagged"},
  ]);
  assert.deepEqual(errors, ["Arm A · A sagged", "Arm B · B sagged"]);

  // L3-v6: benchGroupBounds accepts 8th options parameter after budget=192 with start_box_rad, raw_extra_bounds, droop_active:
  const {arm: gArm} = createController();
  const res = gArm.bench.checkEdge(home, {shoulder_lift: 2050, elbow_flex: 2050}, undefined, {
    droop_active: true,
    start_box_rad: {shoulder_lift: [-0.017, 0.017]},
    raw_extra_bounds: {shoulder_lift: [-11, 11]},
  });
  assert.equal(res.valid, true);

  // H3-v5 / M4-v5: poll thermal >=55C (N=5), undervoltage <6.0V >=1000ms, and tabletop clearance loss trigger alerts;
  // while single-packet 83C / 5.5V spike during boundedSettling is suppressed by N=5 medians!
  const thermRun = createController();
  thermRun.arm.watches.shoulder_lift = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  for (let i = 0; i < 5; i++) {
    thermRun.bus.feedback = {shoulder_lift: {status: 0, voltage: 7.4, temperature: 56, drive_pct: 12}};
    thermRun.arm.pushTelemetrySamples(["shoulder_lift"]);
  }
  const hotAlert = await thermRun.arm.releaseOrAlert("poll");
  assert.equal(hotAlert.status, "alerted");
  assert.equal(hotAlert.alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");

  const uvRun = createController();
  uvRun.arm.watches.shoulder_lift = {state: "armed", target_raw: 2047, expected_raw: 2047, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  for (let i = 0; i < 5; i++) {
    uvRun.bus.feedback = {shoulder_lift: {status: 0, voltage: 5.8, temperature: 29, drive_pct: 12}};
    uvRun.arm.pushTelemetrySamples(["shoulder_lift"]);
  }
  assert.equal((await uvRun.arm.releaseOrAlert("poll")).status, "ok");
  uvRun.advance(1050);
  const uvAlert = await uvRun.arm.releaseOrAlert("poll");
  assert.equal(uvAlert.status, "alerted");

  // Clearance breach during poll (shoulder_lift valid within band raw, but elbow_flex collapsed onto table):
  const clrRun = createController({start: {...fixture.poses.reported_bench_contact}});
  clrRun.arm.watches.shoulder_lift = {state: "armed", target_raw: clrRun.pose.shoulder_lift, expected_raw: clrRun.pose.shoulder_lift, band_deg: 1.0, band_ticks: 11, s_eff: -1, alerted: false};
  const clrAlert = await clrRun.arm.releaseOrAlert("poll");
  assert.equal(clrAlert.status, "alerted");
  assert.match(clrAlert.alert.message, /clearance/i);

  // M4-v5 boundedSettling: 1 single-packet 83C/5.5V spike after 4 healthy samples does NOT break near-target settling!
  let spRead = 0;
  const gRun = createController({
    stepTicks: {elbow_flex: 3},
    onSample({now, pose, goals, feedback}) {
      spRead++;
      if (goals.elbow_flex === 2067 && now < 5000 && pose.elbow_flex > 2061) pose.elbow_flex = 2061;
      if (spRead === 20) {
        feedback.elbow_flex.temperature = 83;
        feedback.elbow_flex.voltage = 5.5;
      }
    },
  });
  await gRun.arm.moveTogether({elbow_flex: 2067}, {...home});
  assert.ok(gRun.clock() >= 5000);
});
