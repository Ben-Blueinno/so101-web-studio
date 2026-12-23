const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const fixture = require("./fixtures/bench-contact-arm-a.json");
const joints = Object.keys(fixture.calibration);
const home = Object.fromEntries(joints.map(j => [j, 2047]));
const root = path.join(__dirname, "..");

function createOpenPoseHarness(start = home, options = {}) {
  let now = 0;
  let torque = options.torque ?? 0;
  const writes = [];
  const goals = {...start};
  const pose = {...start};
  const registers = options.motors ? structuredClone(options.motors) : structuredClone(fixture.motors);
  const advance = ms => { now += ms; };
  const bus = {
    failure: null,
    feedback: {},
    async calibration() { return structuredClone(fixture.calibration); },
    async positions(posOpts = {}) {
      if (bus.failure) throw bus.failure;
      for (const j of joints) {
        if (options.instantMove ?? true) pose[j] = goals[j];
      }
      const out = {...pose};
      const fb = {};
      for (const j of joints) {
        fb[j] = {
          sampled_at: now, position_raw: out[j], status: 0,
          drive_pct: 12, current_mA: 120, voltage: 7.4, temperature: 29,
        };
      }
      bus.feedback = fb;
      await options.sample?.({pose: out, goals, writes, now, advance, posOpts, bus, torque, registers});
      for (const j of joints) {
        if (bus.feedback[j]) {
          bus.feedback[j] = {
            sampled_at: now, status: 0, drive_pct: 12, current_mA: 120, voltage: 7.4, temperature: 29,
            ...bus.feedback[j],
            position_raw: out[j],
          };
        }
      }
      return out;
    },
    async read(id, reg) {
      if (bus.failure) throw bus.failure;
      const j = joints[id - 1], m = registers[j];
      if (reg === 21) return [m.p, m.d, m.i];
      if (reg === 55) return [1];
      if (reg === 40) return [torque];
      const n = reg === 42 ? goals[j] : reg === 16 ? m.power_on_cap : m.active_cap;
      return [n & 255, n >> 8];
    },
    async write(reg, values) {
      if (bus.failure) throw bus.failure;
      writes.push({now, reg, values: {...values}});
      if (reg === 42) Object.assign(goals, values);
      if (reg === 40) torque = Object.values(values)[0];
      await options.onWrite?.({reg, values, goals, pose, writes, now, bus});
    },
    async close() {},
  };
  const ctx = vm.createContext({
    atob, TextEncoder, crypto, structuredClone,
    performance: {now: () => now},
    Date: {now: () => now},
    setTimeout: (cb, ms) => { advance(ms); options.onTick?.({now, goals, pose, writes}); cb(); },
    localStorage: {getItem: () => null, setItem() {}},
    navigator: {
      locks: {request: async (_k, commit) => commit()},
      serial: {requestPort: async () => ({getInfo: () => ({usbVendorId: 1}), connected: true, label: "A"})},
    },
    bus,
  });
  require("./bench-usb-harness.cjs").loadBench(ctx);
  vm.runInContext(fs.readFileSync(path.join(root, "so101-viewer.js"), "utf8"), ctx);
  for (const file of ["pages-serial", "motor-health", "arm-config", "arm-verification", "midpoint-reference", "open-pose", "pages-arm"]) {
    vm.runInContext(fs.readFileSync(path.join(root, file + ".js"), "utf8"), ctx);
  }
  vm.runInContext("ServoSerial.open = async () => bus; this.api = hostedArm;", ctx);
  const api = require("./bench-usb-harness.cjs").reviewedAPI(ctx.api);
  const request = (action, data = {}) => api.request(action, {label: "A", ...data});
  const connect = () => api.connectUSB("A", "single");
  const prepareAndRun = async () => {
    const p = await request("open-pose-prepare");
    const token = p.token ?? p.review_token;
    await request("open-pose-previewed", {token});
    const r = await request("open-pose-run", {token, confirmed: true, model_match_confirmed: true, profile_fingerprint: p.profile_fingerprint});
    return {prepared: p, result: r};
  };
  return {api, request, connect, prepareAndRun, ctx, bus, pose, goals, writes, registers, clock: () => now, advance};
}

test("live repro: P=24 I=0 wrist_flex 6-tick gravity lag completes Reach open pose, auto-freezes, and enables save-rest + 4 Test on first click", async () => {
  const motors = structuredClone(fixture.motors);
  motors.wrist_flex = {p: 24, d: 32, i: 0, power_on_cap: 1000, active_cap: 1000};
  let wristMoves = 0;
  let freezeObserved = false;
  const h = createOpenPoseHarness(fixture.poses.reported_bench_contact, {
    motors,
    onWrite({reg, values, goals}) {
      if (reg === 42 && Object.hasOwn(values, "wrist_flex") && Object.keys(values).length === 1) {
        if (goals.wrist_flex === 2047) wristMoves++;
        // Freeze write happens after final ordinary step sets goal to measured 2041 (2047 - 6)
        if (wristMoves > 0 && Object.keys(values).length === 1 && values.wrist_flex === 2041) {
          freezeObserved = true;
        }
      }
    },
    sample({pose, goals, bus, torque}) {
      // Simulate P=24 I=0 static 6-tick lag (0.53 deg) once torque is enabled during/after ordinary wrist_flex moves
      if (torque === 1 && wristMoves > 0 && goals.wrist_flex === 2047 && !freezeObserved) {
        pose.wrist_flex = 2041;
      } else if (torque === 1 && !freezeObserved) {
        // Also lag 6 ticks on intermediate ordinary wrist_flex targets toward 2047
        const single = h.writes.filter(w => w.reg === 42 && Object.keys(w.values).length === 1).at(-1);
        if (single?.values.wrist_flex !== undefined && single.values.wrist_flex <= goals.wrist_flex) {
          const dir = Math.sign(2047 - fixture.poses.reported_bench_contact.wrist_flex);
          if (dir !== 0 && Math.abs(goals.wrist_flex - fixture.poses.reported_bench_contact.wrist_flex) > 50) {
            pose.wrist_flex = goals.wrist_flex - dir * 6;
          }
        }
      }
      bus.feedback.wrist_flex.drive_pct = 19.8;
      bus.feedback.wrist_flex.current_mA = 65;
      bus.feedback.wrist_flex.voltage = 7.20;
    },
  });
  await h.connect();
  const {prepared, result} = await h.prepareAndRun();
  assert.equal(prepared.plan.outcome, "checked");
  assert.deepEqual({...prepared.plan.droop_bands}, {...h.ctx.DROOP_BAND_DEG});
  assert.equal(result.report.outcome, "completed", result.report.error);
  assert.equal(result.report.comparison.matched, true);
  assert.equal(freezeObserved, true, "end-of-route H1 auto-freeze must freeze wrist_flex to measured 2041");
  assert.deepEqual([...result.arm.armed_watches], [], "watches must be idle after Reach open pose completes");
  assert.equal(result.arm.holding, true);
  assert.equal(result.report.final_pose.wrist_flex, 2041);
  const expectedWristDeg = (2041 - (fixture.calibration.wrist_flex.range_min + fixture.calibration.wrist_flex.range_max) / 2) * (360 / 4095);
  assert.ok(Math.abs(result.arm.pose["wrist_flex.pos"] - expectedWristDeg) < 1e-6);

  // First click Save rest pose & Continue to Test must work immediately without Stop
  const saved = await h.request("save-rest", {first_open_rest: true});
  assert.equal(saved.holding, true);
  await h.request("verification-save", {name: "Arm A"});
  const testPlan = await h.request("verification-prepare");
  assert.ok(testPlan.token);
});

test("H3 fixtures & adversarial ~11mm elbow_flex=2047 pose plan and validate within max_checks=4000 under droop_bands", async () => {
  const pure = require("./bench-usb-harness.cjs").pure;
  const geo = pure.createBenchGeometry(pure.SO101_MODEL, pure.SO101_ROUTE_SETTINGS);
  const reg = pure.defaultBenchRegistration(pure.SO101_MODEL, pure.SO101_ROUTE_SETTINGS, fixture.calibration, fixture.directions);
  const cfg = {calibration: fixture.calibration, directions: fixture.directions};
  const cases = {
    reported_bench_contact: fixture.poses.reported_bench_contact,
    latest_supported_torque_off_read: fixture.poses.latest_supported_torque_off_read,
    shoulder_lift_min: {...home, shoulder_lift: fixture.calibration.shoulder_lift.range_min},
    adversarial_11mm_elbow_2047: {...home, shoulder_lift: 2213, wrist_flex: 2769},
  };
  for (const [name, start] of Object.entries(cases)) {
    const plan = await pure.buildBenchPlan(cfg, start, home, reg, geo, {droop_bands: pure.DROOP_BAND_DEG});
    assert.equal(plan.outcome, "checked", `${name}: ${plan.reason}`);
    assert.ok(plan.search_checks <= 4000, `${name} checks ${plan.search_checks}`);
    for (const step of plan.steps) {
      if (step.kind === "ordinary") {
        assert.equal(step.max_fresh_units, 3, name);
        const scale = step.joint === "gripper" ? 100 / (fixture.calibration.gripper.range_max - fixture.calibration.gripper.range_min) : 360 / 4095;
        const maxCmd = 3 - Math.max(.5, pure.droopBandDeg(step.joint));
        assert.ok(Math.abs(step.raw_target - step.expected_raw[step.joint]) * scale <= maxCmd + 1e-9, `${name}:${step.joint}`);
      } else {
        assert.equal(step.max_fresh_units, 1, name);
      }
    }
    const val = await pure.validateBenchPlan(cfg, start, home, reg, geo, plan, {droop_bands: pure.DROOP_BAND_DEG});
    assert.equal(val.valid, true, `${name} validate failed: ${val.reason}`);
    assert.deepEqual(val.validated_plan.droop_bands, pure.DROOP_BAND_DEG);
  }
});

test("C3/F4/F5/M1: short-step overshoot containment, near-stop goal pruning, forged droop_bands & benchGroupBounds hardening", async () => {
  const pure = require("./bench-usb-harness.cjs").pure;
  const geo = pure.createBenchGeometry(pure.SO101_MODEL, pure.SO101_ROUTE_SETTINGS);
  const reg = pure.defaultBenchRegistration(pure.SO101_MODEL, pure.SO101_ROUTE_SETTINGS, fixture.calibration, fixture.directions);
  const cfg = {calibration: fixture.calibration, directions: fixture.directions};

  // Short final step: start wrist_flex at 2005 -> intermediate 2037 (droop lags to 2048!) -> final 2047
  // At runtime, raw_rt=2048 crosses to=2047 (+1 tick past goal, still <=11 ticks from 2037). Must pass checkEdge & complete.
  const h = createOpenPoseHarness({...home, wrist_flex: 2015});
  const shortStart = {...home, wrist_flex: 2015};
  const shortPlan = await pure.buildBenchPlan(cfg, shortStart, home, reg, geo, {droop_bands: pure.DROOP_BAND_DEG});
  assert.equal(shortPlan.outcome, "checked");
  assert.equal(shortPlan.steps.length, 2, "2015 -> 2037 -> 2047");
  assert.equal(shortPlan.steps[1].raw_target, 2047);
  await h.connect();
  let step2Wrote2047 = false;
  const origWrite = h.bus.write.bind(h.bus);
  h.bus.write = async (reg, values) => {
    if (reg === 42 && values.wrist_flex === 2047) step2Wrote2047 = true;
    return origWrite(reg, values);
  };
  const origPositions = h.bus.positions.bind(h.bus);
  h.bus.positions = async posOpts => {
    const out = await origPositions(posOpts);
    const singles = h.writes.filter(w => w.reg === 42 && Object.keys(w.values).length === 1);
    // After Step 1 completes (target 2037) and before Step 2 writes 2047, lag/overshoot +11 ticks from 2037 -> 2048 (+1 past 2047)
    if (singles.length === 1 && !step2Wrote2047) {
      out.wrist_flex = 2048;
      h.bus.feedback.wrist_flex.position_raw = 2048;
    }
    return out;
  };
  const runShort = await h.prepareAndRun();
  assert.equal(runShort.result.report.outcome, "completed", runShort.result.report.error);

  // Non-vacuous near-stop goal pruning (Finding #5.1): inward move from range_min+4 to range_min+12 passes strict, pruned under droop_bands
  const nearMinStart = {...home, wrist_flex: fixture.calibration.wrist_flex.range_min + 4};
  const nearMinGoal = {...home, wrist_flex: fixture.calibration.wrist_flex.range_min + 12};
  const strictNearPlan = await pure.buildBenchPlan(cfg, nearMinStart, nearMinGoal, reg, geo, {droop_bands: false});
  assert.equal(strictNearPlan.outcome, "checked");
  const prunedPlan = await pure.buildBenchPlan(cfg, nearMinStart, nearMinGoal, reg, geo, {droop_bands: pure.DROOP_BAND_DEG});
  assert.equal(prunedPlan.outcome, "no_checked_route");

  // validateBenchPlan hardening: reject extra keys, arrays, falsy strings, getter mutation, mutated options, droop_bands:false
  const validPlan = await pure.buildBenchPlan(cfg, {...home, wrist_flex: 2100}, home, reg, geo, {droop_bands: pure.DROOP_BAND_DEG});
  assert.equal(validPlan.outcome, "checked");
  assert.equal((await pure.validateBenchPlan(cfg, {...home, wrist_flex: 2100}, home, reg, geo, validPlan, {droop_bands: false})).valid, false);
  assert.equal((await pure.validateBenchPlan(cfg, {...home, wrist_flex: 2100}, home, reg, geo, validPlan, {droop_bands: {...pure.DROOP_BAND_DEG, injected: 1}})).valid, false);
  assert.equal((await pure.validateBenchPlan(cfg, {...home, wrist_flex: 2100}, home, reg, geo, validPlan, {droop_bands: ""})).valid, false);
  const getterDroop = Object.fromEntries(Object.entries(pure.DROOP_BAND_DEG));
  Object.defineProperty(getterDroop, "wrist_flex", {enumerable: true, get() { return 1.0; }});
  assert.equal((await pure.validateBenchPlan(cfg, {...home, wrist_flex: 2100}, home, reg, geo, validPlan, {droop_bands: getterDroop})).valid, false);

  const mutOpts = {droop_bands: {...pure.DROOP_BAND_DEG}, yield_every: 1, yield_control: async () => { mutOpts.droop_bands.wrist_flex = 0; }};
  assert.equal((await pure.validateBenchPlan(cfg, {...home, wrist_flex: 2100}, home, reg, geo, validPlan, mutOpts)).valid, false);

  // bench-runtime checkEdge rejects unbacked allowed_deg on ordinary step, and benchGroupBounds enforces opposite margin on cross (F4)
  const rtHarness = createOpenPoseHarness({...home, shoulder_pan: 2100});
  await rtHarness.connect();
  const step0 = Object.freeze({joint: "shoulder_pan", raw_target: 2080, expected_raw: {...home, shoulder_pan: 2100}, kind: "ordinary", max_fresh_units: 3});
  assert.throws(() => vm.runInContext(`(() => {
    const a = new BrowserFollower(bus, "A", ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, ${JSON.stringify({...home, shoulder_pan: 2100})});
    const step = Object.freeze(${JSON.stringify(step0)});
    return a.bench.checkEdge({...a.current}, {shoulder_pan: step.raw_target}, step, {droop_active: false, allowed_deg: {wrist_flex: 1.0}});
  })()`, rtHarness.ctx), /droop allowance/i);
  assert.throws(() => vm.runInContext(`(() => {
    const a = new BrowserFollower(bus, "A", ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, ${JSON.stringify({...home, shoulder_pan: 2100})});
    const step = Object.freeze(${JSON.stringify(step0)});
    return a.bench.checkEdge({...a.current}, {shoulder_pan: step.raw_target}, step, {droop_active: true, allowed_deg: {wrist_flex: 1.0}});
  })()`, rtHarness.ctx), /matching start bounds/i);
  // Non-vacuous F4 benchGroupBounds opposite margin (Finding #5.2):
  // range_min+55 -> range_min+58 moves inward (+3 ticks); strict passes cleanly, while with droop [-11,+11] start box crosses to & fails on opposite margin!
  const crossStart = {...home, shoulder_lift: fixture.calibration.shoulder_lift.range_min + 55};
  const crossTargets = {shoulder_lift: fixture.calibration.shoulder_lift.range_min + 58, wrist_roll: 2040};
  const strictCross = vm.runInContext(`(() => {
    const a = new BrowserFollower(bus, "A", ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, ${JSON.stringify(crossStart)});
    return a.bench.checkEdge(${JSON.stringify(crossStart)}, ${JSON.stringify(crossTargets)});
  })()`, rtHarness.ctx);
  assert.equal(strictCross.valid, true);
  assert.throws(() => vm.runInContext(`(() => {
    const a = new BrowserFollower(bus, "A", ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, ${JSON.stringify(crossStart)});
    return a.bench.checkEdge(${JSON.stringify(crossStart)}, ${JSON.stringify(crossTargets)}, undefined, {
      droop_active: true,
      raw_extra_bounds: {shoulder_lift: [-11, 11]},
      start_box_rad: {shoulder_lift: [${-11 * pure.BENCH_TICK_RAD}, ${11 * pure.BENCH_TICK_RAD}]},
    });
  })()`, rtHarness.ctx), /corridor outside raw calibration|model limits/i);
});

test("C2/F2/M2/F6: warning/moveTogether protection aborts, thermal with 0 watches skips SETTLE_WATCH_DROOP_EXCEEDED, Stop 500ms slip & postFreezeSlip & scanErr", async () => {
  // 1. Overheat on armed watch during subsequent open-pose warning loop freezes watches and emits watch_alert
  let armedAtTherm = 0;
  const hTherm = createOpenPoseHarness({...home, wrist_flex: 2069, shoulder_pan: 2075}, {
    sample({pose, goals, bus, torque}) {
      if (torque === 1 && goals.wrist_flex === 2047) {
        pose.wrist_flex = 2041; // 6 ticks lag -> arms watch on wrist_flex once settled!
      }
      if (bus.feedback?.wrist_flex && goals.wrist_flex === 2047 && hTherm.clock() >= 8600) {
        // Step 1 finishes ~8.1s; during Step 2 (shoulder_pan) warning loop, feed 5 hot samples on armed wrist_flex
        if (++armedAtTherm >= 5) bus.feedback.wrist_flex.temperature = 60;
      }
    },
  });
  await hTherm.connect();
  const resTherm = (await hTherm.prepareAndRun()).result;
  assert.equal(resTherm.report.outcome, "failed");
  assert.match(resTherm.report.error, /temperature|60|55/i);
  assert.equal(resTherm.arm.watch_alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");
  assert.deepEqual([...resTherm.arm.armed_watches], []);

  // 2. F6: Thermal breach in moveTogether with ZERO armed watches must NOT emit SETTLE_WATCH_DROOP_EXCEEDED
  let strictHot = 0;
  const hStrictHot = createOpenPoseHarness({...home, shoulder_pan: 2075}, {
    sample({bus, torque}) {
      if (torque === 1 && ++strictHot >= 5) bus.feedback.shoulder_pan.temperature = 58;
    },
  });
  await hStrictHot.connect();
  const resStrictHot = (await hStrictHot.prepareAndRun()).result;
  assert.equal(resStrictHot.report.outcome, "failed");
  assert.equal(resStrictHot.arm.watch_alert ?? null, null);

  // 3. M2: Stationary armed watch overload inside moveTogether (while another joint moves!) freezes both & alerts
  let armedReady = false;
  const hM2 = createOpenPoseHarness({...home, wrist_flex: 2069, shoulder_pan: 2075}, {
    sample({pose, goals, bus, torque}) {
      if (torque === 1 && goals.wrist_flex === 2047) {
        pose.wrist_flex = 2041;
        armedReady = true;
      }
      if (armedReady && hM2.writes.some(w => w.reg === 42 && Object.keys(w.values).length === 1 && Object.hasOwn(w.values, "shoulder_pan"))) {
        pose.shoulder_pan = 2070;
        bus.feedback.wrist_flex.drive_pct = 90;
      }
    },
  });
  await hM2.connect();
  const resM2 = (await hM2.prepareAndRun()).result;
  assert.equal(resM2.report.outcome, "failed");
  assert.match(resM2.report.error, /stationary drive median/i);
  assert.equal(resM2.arm.watch_alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");
  assert.deepEqual([...resM2.arm.armed_watches], []);

  // 4. Stop during open-pose-run while watch is armed runs full 500ms post-stop slip verify (F2) & surfaces alerts in both stop & run (H2)
  let slipOnStop = false, stopSent = false, stopPromise;
  const hStop2 = createOpenPoseHarness({...home, wrist_flex: 2069, shoulder_pan: 2075}, {
    onWrite({reg, values}) {
      if (reg === 42 && Object.keys(values).length === 1 && values.wrist_flex === 2041) slipOnStop = true;
    },
    sample({pose, goals, torque}) {
      if (torque === 1 && goals.wrist_flex === 2047 && !slipOnStop) pose.wrist_flex = 2041;
      if (slipOnStop) pose.wrist_flex = 2033;
    },
    onTick() {
      if (!stopSent && hStop2.writes.some(w => w.reg === 42 && Object.keys(w.values).length === 1 && w.values.wrist_flex === 2047) &&
          hStop2.clock() >= 8600) {
        stopSent = true;
        stopPromise = hStop2.request("stop");
      }
    },
  });
  await hStop2.connect();
  const pStop2 = await hStop2.request("open-pose-prepare");
  await hStop2.request("open-pose-previewed", {token: pStop2.token});
  const resStop2 = await hStop2.request("open-pose-run", {token: pStop2.token, confirmed: true, model_match_confirmed: true, profile_fingerprint: pStop2.profile_fingerprint});
  const stopRes = await stopPromise;
  assert.equal(resStop2.report.outcome, "stopped");
  assert.equal(resStop2.arm.watch_alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");
  assert.match(resStop2.arm.watch_alert.message, /slipped.*power cutoff/i);
  assert.equal(stopRes.arms.A.watch_alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");
  assert.deepEqual([...resStop2.arm.armed_watches], []);

  // 5. Post-freeze slip during H1 500ms finalWindow fails closed with watchAlert + power cutoff notice (F2)
  let freezeHit = false;
  const hPostSlip = createOpenPoseHarness({...home, wrist_flex: 2069}, {
    onWrite({reg, values}) {
      if (reg === 42 && Object.keys(values).length === 1 && values.wrist_flex === 2041) freezeHit = true;
    },
    sample({pose, goals, torque}) {
      if (torque === 1 && goals.wrist_flex === 2047) pose.wrist_flex = 2041;
      if (freezeHit) pose.wrist_flex = 2033;
    },
  });
  await hPostSlip.connect();
  const resPostSlip = (await hPostSlip.prepareAndRun()).result;
  assert.equal(resPostSlip.report.outcome, "failed");
  assert.match(resPostSlip.report.error, /slipped.*0\.5.*power cutoff/i);
  assert.equal(resPostSlip.arm.watch_alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");
  // Finding #2A: post-freeze slip must invalidate holding & set hold_unverified + unknown torque
  assert.equal(resPostSlip.arm.holding, false);
  assert.equal(resPostSlip.arm.hold_unverified, true);
  assert.equal(resPostSlip.arm.torque_state, "unknown");

  // 6. Pre-freeze scan error in open-pose catch marks watches faulted and sets SETTLE_WATCH_CHECK_FAILED (F2)
  let breakScan = false;
  const hScanErr = createOpenPoseHarness({...home, wrist_flex: 2069, shoulder_pan: 2075}, {
    sample({pose, goals, posOpts, torque}) {
      if (torque === 1 && goals.wrist_flex === 2047) pose.wrist_flex = 2041;
      if (breakScan && posOpts?.allowFaults) throw new Error("disconnect during catch scan");
      if (hScanErr.writes.some(w => w.reg === 42 && Object.keys(w.values).length === 1 && w.values.wrist_flex === 2047) &&
          hScanErr.clock() >= 8600) {
        breakScan = true;
        throw new Error("mid-warning fault");
      }
    },
  });
  await hScanErr.connect();
  const resScanErr = (await hScanErr.prepareAndRun()).result;
  assert.equal(resScanErr.report.outcome, "failed");
  assert.match(resScanErr.report.error, /power cutoff/i);
  assert.equal(resScanErr.arm.watch_alert.code, "SETTLE_WATCH_CHECK_FAILED");
  assert.match(resScanErr.arm.watch_alert.message, /power cutoff/i);
  assert.equal(resScanErr.arm.holding, false);
  assert.equal(resScanErr.arm.hold_unverified, true);
  assert.equal(resScanErr.arm.torque_state, "unknown");

  // 7. Finding #2B: holdCurrentPose settleWaitMs excessive sag freezes all 6 joints and invalidates holding
  const hSettleFail = createOpenPoseHarness(home, {torque: 0});
  await hSettleFail.connect();
  await hSettleFail.prepareAndRun();
  const origSettlePos = hSettleFail.bus.positions.bind(hSettleFail.bus);
  hSettleFail.bus.positions = async posOpts => {
    const out = await origSettlePos(posOpts);
    if (hSettleFail.writes.some(w => w.reg === 40 && Object.values(w.values)[0] === 1)) {
      out.shoulder_lift = 2030; // 17 ticks (> 11 tick droop band!) during 500ms settle wait
      hSettleFail.bus.feedback.shoulder_lift.position_raw = 2030;
    }
    return out;
  };
  vm.runInContext("hostedPython = { async parse() { return { schema: 'so101-tabletop-route-v2', coordinates: 'lerobot', steps: [{ follower: 'A', joint: 'elbow_flex', position_deg: 2 }] }; } };", hSettleFail.ctx);
  const cpSettle = await hSettleFail.request("compile", {source: "s", mode: "single"});
  const dpSettle = await hSettleFail.request("deploy", {preview_id: cpSettle.preview_id});
  hSettleFail.writes.length = 0;
  await assert.rejects(hSettleFail.request("move", {plan_id: dpSettle.plan_id, index: 0}), /sagged beyond/i);
  const freezeWrites = hSettleFail.writes.filter(w => w.reg === 42 && Object.keys(w.values).length === 6);
  assert.equal(freezeWrites.length, 2, "initial preload + holdAfterFailure 6-joint freeze");
  assert.equal(freezeWrites[1].values.shoulder_lift, 2030);
  const stSettle = await hSettleFail.request("verification-status");
  assert.equal(stSettle.arm.holding, false);
  assert.equal(stSettle.arm.hold_unverified, true);
  assert.equal(stSettle.arm.torque_state, "unknown");

  // 8. Finding #3: 2-axis moveTogether under 6.5V load completes when sibling enters band after >3.5s
  const hMulti = createOpenPoseHarness(home, {torque: 0});
  await hMulti.connect();
  await hMulti.prepareAndRun();
  let multiStart = null;
  const origMultiPos = hMulti.bus.positions.bind(hMulti.bus);
  hMulti.bus.positions = async posOpts => {
    const out = await origMultiPos(posOpts);
    const grp = hMulti.writes.find(w => w.reg === 42 && Object.keys(w.values).length === 2);
    if (grp) {
      multiStart ??= hMulti.clock();
      // wrist_flex immediately lags 6 ticks inside band while shoulder_pan creeps steadily under 6.5V load and enters <=5 ticks at t=4000ms!
      out.wrist_flex = grp.values.wrist_flex - 6;
      const movedTicks = Math.min(25, Math.floor((hMulti.clock() - multiStart) / 200));
      out.shoulder_pan = grp.values.shoulder_pan - (25 - movedTicks);
      hMulti.bus.feedback.wrist_flex.position_raw = out.wrist_flex;
      hMulti.bus.feedback.shoulder_pan.position_raw = out.shoulder_pan;
      hMulti.bus.feedback.wrist_flex.voltage = 6.5;
      hMulti.bus.feedback.shoulder_pan.voltage = 6.5;
    }
    return out;
  };
  vm.runInContext("hostedPython = { async parse() { return { schema: 'so101-tabletop-route-v2', coordinates: 'lerobot', steps: [{ actions: [{ follower: 'A', joint: 'wrist_flex', position_deg: 2 }, { follower: 'A', joint: 'shoulder_pan', position_deg: 2 }] }] }; } };", hMulti.ctx);
  const cpMulti = await hMulti.request("compile", {source: "s", mode: "single"});
  const dpMulti = await hMulti.request("deploy", {preview_id: cpMulti.preview_id});
  const mvMulti = await hMulti.request("move", {plan_id: dpMulti.plan_id, index: 0});
  assert.deepEqual([...mvMulti.arms.A.armed_watches], ["wrist_flex"]);
});

test("UI & workflow (F3, H2, C1): studio-open-pose surfaces watch_alert without dupes, banner hides during setupMotion, save-rest rejects armed watches", async () => {
  // 1. studio-open-pose surfaces watch_alert on stopped/failed runs via onAlerts and resets stopResult across runs
  const source = fs.readFileSync(path.join(root, "studio-open-pose.js"), "utf8");
  const nodes = new Map();
  const get = id => {
    if (!nodes.has(id)) nodes.set(id, {id, hidden: false, disabled: false, textContent: "", setAttribute() {}});
    return nodes.get(id);
  };
  let shownCount = 0;
  const alertCalls = [], errors = [], armUpdates = [];
  let responder;
  const ctx = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(j => [j, j])),
    SO101_ROUTE_SETTINGS: {gripperAngles: [-0.174533, 1.74533], limits: Object.fromEntries(joints.map(j => [j, [-180, 180]]))},
    confirmAction: async () => true,
    setTimeout: cb => { cb(); return 1; },
    clearTimeout() {},
  });
  vm.runInContext(source + "\nthis.create = createOpenPoseUI;", ctx);
  const ui = ctx.create({
    label: "A", get,
    api: (action, data) => responder(action, data),
    setBusy() {},
    render() {},
    onArm: a => armUpdates.push(a),
    onAlerts: (alerts, arms) => { alertCalls.push({alerts, arms}); shownCount++; return 1; },
    onError: msg => errors.push(msg),
  });
  ui.sync(false, true);

  const prepared = {
    plan: {outcome: "checked", steps: [{joint: "wrist_flex", raw_target: 2047, expected_raw: home, bounds: {minimum_m: 0.02, closest_link: "gripper_link"}}], total_count: 1, start_raw: home, targets_raw: home},
    model_poses: [{wrist_flex: 5}, {wrist_flex: 0}],
    bench: {model_match: "unverified", conservative_clearance_m: 0.02, nominal_clearance_m: 0.02, closest_link: "gripper_link"},
    registration: {tracking_rad: Object.fromEntries(joints.map(j => [j, 0.01]))},
    profile_fingerprint: "fp", requires_model_match: true, token: "t1",
  };
  // Failed run with watch_alert -> onAlerts handles alert (returns 1), onError not double-fired:
  responder = async action => {
    if (action === "open-pose-prepare") return prepared;
    if (action === "open-pose-run") return {
      running: false, arm: {label: "A", armed_watches: [], watch_alert: {code: "SETTLE_WATCH_DROOP_EXCEEDED", message: "Wrist slipped"}},
      bench: prepared.bench, report: {outcome: "failed", error: "Wrist slipped", steps: []},
    };
    return {};
  };
  await get("reach-open-pose").onclick();
  assert.equal(alertCalls.length, 1);
  assert.equal(alertCalls[0].arms.A.watch_alert.message, "Wrist slipped");
  assert.equal(errors.length, 0);

  // Drained Stop result (drained: true) with watch_alert surfaces cleanly even if outcome === "stopped"
  let resolveRun;
  responder = async action => {
    if (action === "open-pose-prepare") return prepared;
    if (action === "open-pose-run") return new Promise(r => { resolveRun = r; });
    if (action === "stop") return {drained: true, arms: {A: {label: "A", armed_watches: [], watch_alert: {code: "SETTLE_WATCH_DROOP_EXCEEDED", message: "Post-stop slip"}}}, alerts: []};
    return {};
  };
  const stoppedRun = get("reach-open-pose").onclick();
  for (let i = 0; i < 20 && !resolveRun; i++) await Promise.resolve();
  await get("open-pose-stop").onclick();
  resolveRun({running: false, arm: {label: "A", armed_watches: ["wrist_flex"]}, bench: prepared.bench, report: {outcome: "stopped", error: "Stopped", steps: []}});
  await stoppedRun;
  assert.equal(armUpdates.at(-1).watch_alert.message, "Post-stop slip");
  assert.ok(alertCalls.some(c => c.arms?.A?.watch_alert?.message === "Post-stop slip"));

  // Finding #1: Early non-drained stop (drained: false) must NOT overwrite fresher value.arm from open-pose-run
  let resolveEarlyRun;
  responder = async action => {
    if (action === "open-pose-prepare") return prepared;
    if (action === "open-pose-run") return new Promise(r => { resolveEarlyRun = r; });
    if (action === "stop") return {drained: false, arms: {A: {label: "A", stale: true}}, alerts: []};
    return {};
  };
  const earlyStoppedRun = get("reach-open-pose").onclick();
  for (let i = 0; i < 20 && !resolveEarlyRun; i++) await Promise.resolve();
  await get("open-pose-stop").onclick();
  resolveEarlyRun({running: false, arm: {label: "A", armed_watches: [], postStopFresh: true}, bench: prepared.bench, report: {outcome: "stopped", error: "Stopped", steps: []}});
  await earlyStoppedRun;
  assert.equal(armUpdates.at(-1).postStopFresh, true);
  assert.equal(armUpdates.at(-1).stale, undefined);

  const beforeNext = armUpdates.length;
  responder = async action => {
    if (action === "open-pose-prepare") return prepared;
    if (action === "open-pose-run") return {running: false, arm: {label: "A", armed_watches: [], fresh: true}, bench: prepared.bench, report: {outcome: "completed", steps: []}};
    return {};
  };
  await get("reach-open-pose").onclick();
  assert.equal(armUpdates.at(-1).fresh, true, "prior stopResult must not overwrite next run");
  assert.equal(armUpdates.length, beforeNext + 1);

  // 2. studio.js updateControls() hides watch banner during setupMotion and shows it once cleared
  const studioSource = fs.readFileSync(path.join(root, "studio.js"), "utf8");
  const sNodes = new Map();
  const sGet = id => { if (!sNodes.has(id)) sNodes.set(id, {id, hidden: false, disabled: false, textContent: "", style: {}, dataset: {}}); return sNodes.get(id); };
  const sCtx = vm.createContext({
    get: sGet, document: {body: {children: [], append() {}}, querySelector: () => null, querySelectorAll: () => []},
    deploymentIssue: "", setupMotion: {label: "A", kind: "reach"}, setupWorkflow: undefined, previewFollowers: [],
    tabs: [], taskStages: new Map(), armCards: new Map(), modeSelector: {}, code: {}, previewId: undefined,
    missingFollowers: [], initialized: true, armSnapshots: {A: {armed_watches: ["wrist_flex"]}},
    currentStep: undefined, render: true, moving: false, actionPending: true, returningToRest: false,
    compiling: false, simulating: false, calibrating: false, pythonEditor: undefined, animation: 0,
    deploymentStatus: {}, stepStatus: {textContent: ""}, updateComponentCards() {},
  });
  vm.runInContext(studioSource.slice(studioSource.indexOf("function updateControls("), studioSource.indexOf("function drawScene(")), sCtx);
  sCtx.updateControls();
  assert.equal(sGet("studio-watch-banner").hidden, true, "banner must stay hidden mid-route during setupMotion");
  sCtx.setupMotion = undefined; sCtx.actionPending = false;
  sCtx.updateControls();
  assert.equal(sGet("studio-watch-banner").hidden, false, "banner must appear once setupMotion ends with armed watches");

  // 3. Genuine H4-v5 (Finding #5.3: hold=2052 !== expected=2051), Finding #4 second-route compile+move, and save-rest watch rejection
  let movePosCount = 0, saggedH4 = false;
  const hSave = createOpenPoseHarness({...home, shoulder_lift: 2051}, {torque: 0});
  await hSave.connect();
  await hSave.prepareAndRun(); // confirm model_match read-only before 5 Program
  const origPos = hSave.bus.positions.bind(hSave.bus);
  hSave.bus.positions = async posOpts => {
    const out = await origPos(posOpts);
    if (hSave.writes.length === 0 && hSave.deployedNow) {
      movePosCount++;
      // Read #1 is verifyFollowers (pages-arm.js:1082), Read #2 is moveTogether (pages-serial.js:979),
      // and Read #3 is holdCurrentPose's first benchPrewrite (pages-serial.js:793) immediately before `let hold = {...this.current}` (pages-serial.js:821) -> hold=2052 !== expected=2051!
      if (movePosCount === 3) {
        out.shoulder_lift = 2052;
        hSave.bus.feedback.shoulder_lift.position_raw = 2052;
      }
    } else if (!saggedH4 && hSave.writes.some(w => w.reg === 40 && Object.values(w.values)[0] === 1)) {
      // Sag to 2059 (+7 from hold 2052, +8 from expected 2051 — both <= 11 ticks!)
      out.shoulder_lift = 2059;
      hSave.bus.feedback.shoulder_lift.position_raw = 2059;
    }
    return out;
  };
  vm.runInContext("hostedPython = { async parse() { return { schema: 'so101-tabletop-route-v2', coordinates: 'lerobot', steps: [{ follower: 'A', joint: 'elbow_flex', position_deg: 2 }, { follower: 'A', joint: 'wrist_roll', position_deg: 2 }] }; } };", hSave.ctx);
  const compiled = await hSave.request("compile", {source: "s", mode: "single"});
  const deployed = await hSave.request("deploy", {preview_id: compiled.preview_id});
  hSave.writes.length = 0;
  hSave.deployedNow = true;
  const m1 = await hSave.request("move", {plan_id: deployed.plan_id, index: 0});
  hSave.deployedNow = false;
  const preload6 = hSave.writes.find(w => w.reg === 42 && Object.keys(w.values).length === 6);
  assert.equal(preload6.values.shoulder_lift, 2052, "holdCurrentPose must capture hold=2052 !== expected=2051 (H4-v5)");
  assert.deepEqual([...m1.arms.A.armed_watches], ["shoulder_lift"]);
  const m2 = await hSave.request("move", {plan_id: deployed.plan_id, index: 1});
  assert.deepEqual([...m2.arms.A.armed_watches], ["shoulder_lift"]);
  // Finding #4: second Python route compiled after read-pose (with armed watch shifted to 2059) executes cleanly without STATIONARY_JOINT_DRIFT
  await hSave.request("discard");
  await hSave.request("read-pose");
  vm.runInContext("hostedPython = { async parse() { return { schema: 'so101-tabletop-route-v2', coordinates: 'lerobot', steps: [{ follower: 'A', joint: 'elbow_flex', position_deg: 0 }] }; } };", hSave.ctx);
  const compiled2 = await hSave.request("compile", {source: "s", mode: "single"});
  const deployed2 = await hSave.request("deploy", {preview_id: compiled2.preview_id});
  const m3 = await hSave.request("move", {plan_id: deployed2.plan_id, index: 0});
  assert.deepEqual([...m3.arms.A.armed_watches], ["shoulder_lift"]);
  saggedH4 = true;
  await assert.rejects(hSave.request("save-rest", {first_open_rest: true}), /watch/i);
});

test("stationary union envelope fixes false fromFresh drift on idle shoulder_lift while preserving bounds, direction, clamping, and fallback safety", async () => {
  const runShoulderGripperCase = async ({
    startGripper = 2100,
    idleJoint = "shoulder_lift",
    freshIdle = 2045,
    duringIdle = 2051,
    expectedIdle = 2047,
    rejectExpanded = false,
  }) => {
    const start = {...home, [idleJoint]: expectedIdle, gripper: startGripper};
    const motors = structuredClone(fixture.motors);
    motors.shoulder_lift = {p: 32, d: 32, i: 1, power_on_cap: 1000, active_cap: 1000};
    let inRun = false;
    let gripperIssued = false;
    let movedDuringGripper = false;
    let capturedArm = null;
    const h = createOpenPoseHarness(start, {
      motors,
      onWrite({reg, values}) {
        if (reg === 42 && Object.keys(values).length === 1 && Object.hasOwn(values, "gripper")) {
          gripperIssued = true;
        }
      },
      sample({pose, bus}) {
        if (!inRun) return;
        if (!gripperIssued) {
          pose[idleJoint] = freshIdle;
          bus.feedback[idleJoint].position_raw = freshIdle;
        } else {
          movedDuringGripper = true;
          pose[idleJoint] = duringIdle;
          bus.feedback[idleJoint].position_raw = duringIdle;
        }
      },
    });
    vm.runInContext(`
      const OrigF = BrowserFollower;
      globalThis.__unionArms = [];
      BrowserFollower = class extends OrigF {
        constructor(...args) {
          super(...args);
          ${rejectExpanded ? `
          const origEdge = this.bench.checkEdge;
          const wrappedBench = {...this.bench, checkEdge: (raw, targets, step, opts) => {
            if (opts?.raw_extra_bounds?.[${JSON.stringify(idleJoint)}]) throw new Error("Unproved bench step (gripper): stubbed tight tabletop clearance");
            return origEdge(raw, targets, step, opts);
          }};
          this.bench = Object.freeze(wrappedBench);
          ` : ""}
          globalThis.__unionArms.push(this);
        }
      };
    `, h.ctx);
    await h.connect();
    capturedArm = h.ctx.__unionArms.at(-1);
    const p = await h.request("open-pose-prepare");
    const token = p.token ?? p.review_token;
    await h.request("open-pose-previewed", {token});
    inRun = true;
    const r = await h.request("open-pose-run", {token, confirmed: true, model_match_confirmed: true, profile_fingerprint: p.profile_fingerprint});
    return {res: {prepared: p, result: r}, capturedArm, movedDuringGripper};
  };

  // (a) Exact screenshot repro: shoulder_lift idle at 2045 (-2 ticks from 2047), shifts to 2051 (+4 from 2047, +6 = 0.53 deg from fresh 2045)
  const okRepro = await runShoulderGripperCase({freshIdle: 2045, duringIdle: 2051});
  assert.equal(okRepro.movedDuringGripper, true);
  assert.equal(okRepro.capturedArm.watches.shoulder_lift.state, "idle");
  assert.equal(okRepro.res.result.report.outcome, "completed", okRepro.res.result.report.error);

  // (b1) Non-droop wrist_roll drifting +6 ticks (2053) or -6 ticks (2039) STILL fails strictly at 0.50 deg
  const failRollHigh = await runShoulderGripperCase({idleJoint: "wrist_roll", freshIdle: 2045, duringIdle: 2053});
  assert.equal(failRollHigh.res.result.report.outcome, "failed");
  assert.equal(failRollHigh.capturedArm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.match(failRollHigh.res.result.report.error, /Wrist roll/i);

  const failRollLow = await runShoulderGripperCase({idleJoint: "wrist_roll", freshIdle: 2045, duringIdle: 2039});
  assert.equal(failRollLow.res.result.report.outcome, "failed");
  assert.equal(failRollLow.capturedArm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.match(failRollLow.res.result.report.error, /Wrist roll/i);

  // (b2) Droop joint shoulder_lift drifting >1.0 deg (2059 / 2035) STILL fails with STATIONARY_JOINT_DRIFT
  const failHigh = await runShoulderGripperCase({freshIdle: 2045, duringIdle: 2059});
  assert.equal(failHigh.res.result.report.outcome, "failed");
  assert.equal(failHigh.capturedArm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.match(failHigh.res.result.report.error, /Shoulder lift/i);

  const failLow = await runShoulderGripperCase({freshIdle: 2045, duringIdle: 2035});
  assert.equal(failLow.res.result.report.outcome, "failed");
  assert.equal(failLow.capturedArm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.match(failLow.res.result.report.error, /Shoulder lift/i);

  // (c) Near-stop clamping: stationaryRaw = range_max, fresh = range_max - 2 clamps hi = 0 and never throws raw corridor error
  const unitHarness = createOpenPoseHarness(home);
  await unitHarness.connect();
  const clampedOut = vm.runInContext(`(() => {
    const a = new BrowserFollower(bus, "A", ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, ${JSON.stringify(home)});
    const rMax = a.calibration.shoulder_lift.range_max;
    const raw = {...a.current, shoulder_lift: rMax - 2};
    const stat = {...a.current, shoulder_lift: rMax};
    return a.stationaryUnionOptions(raw, stat, {gripper: 2047}, null);
  })()`, unitHarness.ctx);
  assert.equal(clampedOut.expanded, false);
  assert.equal(clampedOut.merged.raw_extra_bounds.shoulder_lift, undefined);

  // (d) Negative direction (-1) produces valid start_box_rad with box[0] <= 0 && box[1] >= 0 (no -0)
  const negDirs = {...fixture.directions, shoulder_lift: -1};
  const negOut = vm.runInContext(`(() => {
    const a = new BrowserFollower(bus, "A", ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(negDirs)}, ${JSON.stringify(home)});
    const raw = {...a.current, shoulder_lift: 2045};
    const stat = {...a.current, shoulder_lift: 2047};
    return a.stationaryUnionOptions(raw, stat, {gripper: 2047}, null);
  })()`, unitHarness.ctx);
  assert.equal(negOut.expanded, true);
  assert.deepEqual([...negOut.merged.raw_extra_bounds.shoulder_lift], [0, 2]);
  assert.ok(negOut.merged.start_box_rad.shoulder_lift[0] < 0);
  assert.equal(Object.is(negOut.merged.start_box_rad.shoulder_lift[1], 0), true);
  assert.ok(Math.abs(negOut.merged.start_box_rad.shoulder_lift[0] + 2 * (2 * Math.PI / 4095)) < 1e-12);

  // (e) Tight-clearance fallback: when checkEdge rejects expanded merged box with Unproved bench step, fallback drops idle slack so 2045 -> 2051 STILL fails
  const fallbackFail = await runShoulderGripperCase({freshIdle: 2045, duringIdle: 2051, rejectExpanded: true});
  assert.equal(fallbackFail.res.result.report.outcome, "failed");
  assert.equal(fallbackFail.capturedArm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.match(fallbackFail.res.result.report.error, /Shoulder lift.*2051.*2045/i);

  // (f) Additional auditor edge cases: fresh > stationaryRaw, partial range_max/range_min clamps, gripper mult, multi-axis benchGroupBounds, and armed-watch preservation
  const edgeCases = vm.runInContext(`(() => {
    const a = new BrowserFollower(bus, "A", ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, ${JSON.stringify(home)});
    const baseDrift = Math.floor((.5 + 1e-9) / a.scale("shoulder_lift"));
    const rMax = a.calibration.shoulder_lift.range_max;
    const rMin = a.calibration.shoulder_lift.range_min;
    const down = a.stationaryUnionOptions({...a.current, shoulder_lift: 2049}, {...a.current, shoulder_lift: 2047}, {gripper: 2047}, null);
    const partialMax = a.stationaryUnionOptions({...a.current, shoulder_lift: rMax - baseDrift - 1}, {...a.current, shoulder_lift: rMax - baseDrift + 2}, {gripper: 2047}, null);
    const partialMin = a.stationaryUnionOptions({...a.current, shoulder_lift: rMin + baseDrift + 1}, {...a.current, shoulder_lift: rMin + baseDrift - 2}, {gripper: 2047}, null);
    const gScale = a.scale("gripper");
    const gStat = Math.floor(0.4 / gScale);
    const origMult = a.bench.registration.jaw_rad_per_motor_rad;
    const customArm = Object.create(a);
    customArm.bench = {...a.bench, registration: {...a.bench.registration, jaw_rad_per_motor_rad: 2.0}};
    const gripOut = customArm.stationaryUnionOptions({...a.current, gripper: 2047 - gStat}, {...a.current, gripper: 2047}, {shoulder_pan: 2050}, null);
    // Multi-axis simultaneous benchGroupBounds check with expanded idle shoulder_lift
    const grp = a.bench.checkEdge({...a.current, shoulder_lift: 2045}, {shoulder_pan: 2060, wrist_roll: 2060}, undefined,
      a.stationaryUnionOptions({...a.current, shoulder_lift: 2045}, {...a.current, shoulder_lift: 2047}, {shoulder_pan: 2060, wrist_roll: 2060}, null).merged);
    // Armed watch joint must NOT appear in addedSlack
    a.watches.shoulder_lift = {state: "armed", target_raw: 2052, expected_raw: 2051, band_ticks: 11, band_deg: 1.0};
    const baseWatch = a.armedWatchOptions({...a.current, shoulder_lift: 2055}, {droopActive: true, expected: {...a.current, shoulder_lift: 2059}, exactExpected: false});
    const armedOut = a.stationaryUnionOptions({...a.current, shoulder_lift: 2055}, {...a.current, shoulder_lift: 2059}, {elbow_flex: 2060}, baseWatch);
    return {down, partialMax, partialMin, gStat, origMult, gripOut, grpValid: grp.valid, armedAdded: Object.keys(armedOut.addedSlack)};
  })()`, unitHarness.ctx);
  assert.deepEqual([...edgeCases.down.addedSlack.shoulder_lift], [-2, 0]);
  assert.equal(Object.is(edgeCases.down.merged.start_box_rad.shoulder_lift[1], 0), true);
  assert.deepEqual([...edgeCases.partialMax.addedSlack.shoulder_lift], [0, 1]);
  assert.deepEqual([...edgeCases.partialMin.addedSlack.shoulder_lift], [-1, 0]);
  assert.ok(edgeCases.gStat >= 1);
  assert.ok(Math.abs(edgeCases.gripOut.merged.start_box_rad.gripper[1] - edgeCases.gStat * (2 * Math.PI / 4095) * 2.0) < 1e-12);
  assert.equal(edgeCases.grpValid, true);
  assert.deepEqual([...edgeCases.armedAdded], []);

  // (g) Non-exact Python route with armed watch: fresh=2055, expected=2059, target=2052 (band [2041,2062]) drifting to 2063 MUST still fail!
  let armWatchTest = null;
  let pyMoving = false;
  let pyMoved = false;
  const hw = createOpenPoseHarness({...home, shoulder_lift: 2059}, {torque: 1});
  vm.runInContext(`
    const OrigFW = BrowserFollower;
    globalThis.__watchArms = [];
    BrowserFollower = class extends OrigFW {
      constructor(...args) { super(...args); globalThis.__watchArms.push(this); }
    };
  `, hw.ctx);
  await hw.connect();
  armWatchTest = hw.ctx.__watchArms.at(-1);
  await hw.prepareAndRun(); // confirm model_match read-only before Python route
  const origPosW = hw.bus.positions.bind(hw.bus);
  hw.bus.positions = async posOpts => {
    const out = await origPosW(posOpts);
    if (pyMoving) {
      const val = pyMoved ? 2063 : 2055;
      out.shoulder_lift = val;
      hw.bus.feedback.shoulder_lift.position_raw = val;
    }
    return out;
  };
  const origWriteW = hw.bus.write.bind(hw.bus);
  hw.bus.write = async (reg, vals) => {
    if (reg === 42 && pyMoving && Object.hasOwn(vals, "elbow_flex")) pyMoved = true;
    return origWriteW(reg, vals);
  };
  armWatchTest.watches.shoulder_lift = {state: "armed", target_raw: 2052, expected_raw: 2051, band_ticks: 11, band_deg: 1.0};
  armWatchTest.holding = true;
  armWatchTest.torqueState = "on";
  pyMoving = true;
  await assert.rejects(
    armWatchTest.moveTogether({elbow_flex: 2060}, {...home, shoulder_lift: 2059}, {droop_bands: hw.ctx.DROOP_BAND_DEG}),
    /Shoulder lift.*2063.*2055/i,
  );
  assert.equal(armWatchTest.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.deepEqual(Object.keys(armWatchTest.motionTrace.at(-1).fresh_slack), []);
});

test("holding countdown allows certified 1.0 deg gravity sag, rejects >1.0 deg, cleans up on Stop, and smooth continuation enforces strict safety guards", async () => {
  const start = {...home, shoulder_lift: 2067, elbow_flex: 2080};
  const makeCountdownHarness = ({sagTicks, sagSequence = null, faultOtherAtTick = -1, hotAtTick = -1, invalidPoseAtTick = -1, stopAfterSag = false}) => {
    let torqueOn = false;
    let firstSingleWrite = false;
    let countdownTick = 0;
    let stopSent = false;
    let posePatched = false;
    const h = createOpenPoseHarness(start, {
      torque: 0,
      onWrite({reg, values}) {
        if (reg === 40 && Object.values(values)[0] === 1) torqueOn = true;
        if (reg === 42 && Object.keys(values).length === 1) firstSingleWrite = true;
      },
      sample({pose, bus}) {
        if (torqueOn && countdownTick >= 1 && !firstSingleWrite) {
          const activeSag = sagSequence
            ? sagSequence[Math.min(countdownTick - 1, sagSequence.length - 1)]
            : sagTicks;
          pose.shoulder_lift = 2067 + activeSag;
          bus.feedback.shoulder_lift.position_raw = 2067 + activeSag;
          if (faultOtherAtTick > 0 && countdownTick >= faultOtherAtTick) {
            bus.feedback.elbow_flex.status = 0x04;
          }
          if (hotAtTick > 0 && countdownTick >= hotAtTick) {
            bus.feedback.shoulder_lift.temperature = 65;
          }
        }
      },
      onTick({now}) {
        if (torqueOn && now > 0) {
          countdownTick++;
          if (invalidPoseAtTick > 0 && countdownTick >= invalidPoseAtTick && !posePatched) {
            const arm = h.ctx.__holdArms?.at(-1);
            if (arm?.bench) {
              posePatched = true;
              arm.bench = {...arm.bench, pose: () => ({valid: false, reasons: ["below 10 mm ordinary clearance"]})};
            }
          }
          if (stopAfterSag && countdownTick === 2 && !stopSent) {
            stopSent = true;
            void h.request("stop");
          }
        }
      },
    });
    vm.runInContext(`
      const OrigFH = BrowserFollower;
      globalThis.__holdArms = [];
      BrowserFollower = class extends OrigFH {
        constructor(...args) { super(...args); globalThis.__holdArms.push(this); }
      };
    `, h.ctx);
    return {h, getArm: () => h.ctx.__holdArms.at(-1)};
  };

  // (a) Exact screenshot repro: +6 ticks (0.53 deg) sag during holding_countdown completes cleanly with watches cleared
  const okSag = makeCountdownHarness({sagTicks: 6});
  await okSag.h.connect();
  const rOk = await okSag.h.prepareAndRun();
  assert.equal(rOk.result.report.outcome, "completed", rOk.result.report.error);
  assert.deepEqual([...rOk.result.arm.armed_watches], []);

  // (b) 6 -> 12 ticks (arms watch first, then exceeds 1.0 deg) fails, invalidates hold, sets watchAlert, and cleans up watches
  const failSag = makeCountdownHarness({sagSequence: [6, 12]});
  await failSag.h.connect();
  const rFail = await failSag.h.prepareAndRun();
  assert.equal(rFail.result.report.outcome, "failed");
  const drift = rFail.result.report.final_snapshot.motion_failure.review_drift;
  assert.equal(drift.phase, "holding_countdown");
  assert.equal(drift.joints[0].joint, "shoulder_lift");
  assert.equal(drift.joints[0].tolerance, 1.0);
  assert.equal(rFail.result.arm.holding, false);
  assert.equal(rFail.result.arm.watch_alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");
  assert.deepEqual([...rFail.result.arm.armed_watches], []);
  const driftSingles = failSag.h.writes.filter(w => w.reg === 42 && Object.keys(w.values).length === 1);
  assert.deepEqual(driftSingles.map(w => w.values), [{shoulder_lift: 2079}], "only measured freeze write after drift");

  // (b2) Non-armed joint status!=0 fault while shoulder_lift watch is armed marks hold unverified & watch faulted
  const faultOther = makeCountdownHarness({sagTicks: 6, faultOtherAtTick: 2});
  await faultOther.h.connect();
  const rFaultOther = await faultOther.h.prepareAndRun();
  assert.equal(rFaultOther.result.report.outcome, "failed");
  assert.equal(rFaultOther.result.arm.holding, false);
  assert.equal(rFaultOther.result.arm.watch_alert.code, "SETTLE_WATCH_CHECK_FAILED");
  assert.equal(faultOther.getArm().watches.shoulder_lift.state, "faulted");

  // (b3) Thermal watchBreach during holding_countdown sets SETTLE_WATCH_DROOP_EXCEEDED alert and clears watches
  const hotSag = makeCountdownHarness({sagTicks: 6, hotAtTick: 2});
  await hotSag.h.connect();
  const rHot = await hotSag.h.prepareAndRun();
  assert.equal(rHot.result.report.outcome, "failed");
  assert.equal(rHot.result.arm.watch_alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");
  assert.deepEqual([...rHot.result.arm.armed_watches], []);

  // (b4) Non-throwing bench.pose() returning valid:false on a non-drift failure invalidates hold & faults watch
  const badPose = makeCountdownHarness({sagTicks: 6, hotAtTick: 2, invalidPoseAtTick: 2});
  await badPose.h.connect();
  const rBadPose = await badPose.h.prepareAndRun();
  assert.equal(rBadPose.result.report.outcome, "failed");
  assert.equal(rBadPose.result.arm.holding, false);
  assert.equal(badPose.getArm().watches.shoulder_lift.state, "faulted");
  assert.match(rBadPose.result.arm.watch_alert.message, /power cutoff/i);

  // (c) Stop during holding_countdown after 6-tick sag stops cleanly, clears watches, and emits zero staged targets
  const stopSag = makeCountdownHarness({sagTicks: 6, stopAfterSag: true});
  await stopSag.h.connect();
  const rStop = await stopSag.h.prepareAndRun();
  assert.equal(rStop.result.report.outcome, "stopped");
  assert.deepEqual([...rStop.result.arm.armed_watches], []);
  const stopSingleWrites = stopSag.h.writes.filter(w => w.reg === 42 && Object.keys(w.values).length === 1);
  assert.deepEqual(stopSingleWrites.map(w => w.values), [{shoulder_lift: 2073}], "only measured watch-freeze write, no staged targets after stop");

  // (d) Smooth continuation criteria guards & lift_away isolation + obstructed droop block
  const pure = require("./bench-usb-harness.cjs").pure;
  const geo = pure.createBenchGeometry(pure.SO101_MODEL, pure.SO101_ROUTE_SETTINGS);
  const reg = pure.defaultBenchRegistration(pure.SO101_MODEL, pure.SO101_ROUTE_SETTINGS, fixture.calibration, fixture.directions);
  const cfg = {calibration: fixture.calibration, directions: fixture.directions};
  const contHarness = createOpenPoseHarness({...home, wrist_flex: 2100}, {torque: 1});
  vm.runInContext(`
    const OrigFC = BrowserFollower;
    globalThis.__contArms = [];
    BrowserFollower = class extends OrigFC {
      constructor(...args) { super(...args); globalThis.__contArms.push(this); }
    };
  `, contHarness.ctx);
  await contHarness.connect();
  const contArm = contHarness.ctx.__contArms.at(-1);
  // Reject hold_ms: 0 without continuous: true, and continuous: true on non-ordinary / multi-joint moves
  await assert.rejects(contArm.moveTogether({wrist_flex: 2090}, {...home, wrist_flex: 2100}, {hold_ms: 0}), /Invalid movement verification criteria/i);
  await assert.rejects(contArm.moveTogether({wrist_flex: 2090}, {...home, wrist_flex: 2100}, {continuous: true, hold_ms: 0}), /Invalid movement verification criteria/i);
  const liftStep = Object.freeze({joint: "wrist_flex", raw_target: 2099, expected_raw: {...home, wrist_flex: 2100}, kind: "lift_away", max_fresh_units: 1});
  await assert.rejects(contArm.moveTogether({wrist_flex: 2099}, {...home, wrist_flex: 2100}, {continuous: true, hold_ms: 0, bench_step: liftStep}), /Invalid movement verification criteria/i);
  const multiStep = Object.freeze({joint: "wrist_flex", raw_target: 2090, expected_raw: {...home, wrist_flex: 2100}, kind: "ordinary", max_fresh_units: 3});
  await assert.rejects(contArm.moveTogether({wrist_flex: 2090, elbow_flex: 2050}, {...home, wrist_flex: 2100}, {continuous: true, hold_ms: 0, bench_step: multiStep}), /Invalid movement verification criteria/i);

  // Obstructed droop joint (rising drive BELOW 60% overloadPct: 20% -> 28%) must NOT pass through on continuous: true
  let issuedWrist = false;
  let obsStarted = null;
  const hObs = createOpenPoseHarness({...home, wrist_flex: 2100}, {
    torque: 0,
    onWrite({reg: r, values}) {
      if (r === 42 && Object.keys(values).length === 1 && Object.hasOwn(values, "wrist_flex")) {
        issuedWrist = true;
        obsStarted ??= hObs.clock();
      }
    },
    sample({pose, goals, bus, now}) {
      if (issuedWrist) {
        pose.wrist_flex = goals.wrist_flex + 6; // inside 11-tick droop band, moved forward from 2100
        bus.feedback.wrist_flex.position_raw = pose.wrist_flex;
        // Flat 20% during creep window, then rises to 28% (still well below overloadPct 60%, >3% rise!)
        bus.feedback.wrist_flex.drive_pct = (now - obsStarted) >= 220 ? 28 : 20;
        bus.feedback.wrist_flex.current_mA = 350;
      }
    },
  });
  vm.runInContext(`
    const OrigFO = BrowserFollower;
    globalThis.__obsArms = [];
    BrowserFollower = class extends OrigFO {
      constructor(...args) { super(...args); globalThis.__obsArms.push(this); }
    };
  `, hObs.ctx);
  await hObs.connect();
  const pObs = await hObs.request("open-pose-prepare");
  assert.equal(pObs.plan.outcome, "checked");
  assert.ok(pObs.plan.steps.length >= 2);
  await hObs.request("open-pose-previewed", {token: pObs.token});
  const rObs = await hObs.request("open-pose-run", {token: pObs.token, confirmed: true, model_match_confirmed: true, profile_fingerprint: pObs.profile_fingerprint});
  assert.equal(rObs.report.outcome, "failed");
  assert.match(rObs.report.error, /Wrist flex did not reach the target/i);
  assert.ok(obsStarted !== null);
  assert.ok(hObs.writes.filter(w => w.reg === 42 && Object.keys(w.values).length === 1).length <= 2, "must not glide past rising-drive obstructed step");

  // 0-tick stall on a 10-tick (<= 11-tick droop band) continuous step must NOT pass through
  let stallIssued = false;
  const hStall = createOpenPoseHarness({...home, wrist_flex: 2060}, {
    torque: 1,
    onWrite({reg: r, values}) {
      if (r === 42 && Object.keys(values).length === 1 && Object.hasOwn(values, "wrist_flex")) {
        stallIssued = true;
      }
    },
    sample({pose, bus}) {
      if (stallIssued) {
        pose.wrist_flex = 2060; // 0 ticks moved from before=2060 on a 10-tick continuous step!
        bus.feedback.wrist_flex.position_raw = 2060;
        bus.feedback.wrist_flex.drive_pct = 15;
      }
    },
  });
  vm.runInContext(`
    const OrigFS = BrowserFollower;
    globalThis.__stallArms = [];
    BrowserFollower = class extends OrigFS {
      constructor(...args) { super(...args); globalThis.__stallArms.push(this); }
    };
  `, hStall.ctx);
  await hStall.connect();
  await hStall.prepareAndRun(); // confirm model_match first
  const stallArm = hStall.ctx.__stallArms.at(-1);
  // Reset pose back to 2060 & test direct 10-tick continuous ordinary step
  hStall.pose.wrist_flex = 2060;
  hStall.goals.wrist_flex = 2060;
  stallArm.current = {...home, wrist_flex: 2060};
  stallArm.holding = true;
  stallArm.torqueState = "on";
  stallArm.stopped = false;
  stallIssued = false;
  const shortPlan = await pure.buildBenchPlan(cfg, {...home, wrist_flex: 2060}, {...home, wrist_flex: 2050}, reg, geo, {droop_bands: pure.DROOP_BAND_DEG});
  assert.equal(shortPlan.outcome, "checked");
  const shortStep = Object.freeze(shortPlan.steps[0]);
  await assert.rejects(
    stallArm.moveTogether({wrist_flex: shortStep.raw_target}, {...shortStep.expected_raw}, {
      continuous: true, hold_ms: 0, tolerance: .5,
      stationary_raw: {...shortStep.expected_raw}, stationary_reference: "reviewed_intermediate_pose",
      bench_step: shortStep, bench_config: stallArm.benchConfig, droop_bands: hStall.ctx.DROOP_BAND_DEG,
    }),
    /Wrist flex did not reach the target/i,
  );

  // Confirm lift_away recovery step in open-pose runner always gets full 1s warning & hold_ms=500, never continuous
  const recPlan = {
    outcome: "checked",
    steps: Object.freeze([
      Object.freeze({joint: "shoulder_lift", raw_target: 2048, expected_raw: {...home}, kind: "lift_away", max_fresh_units: 1}),
      Object.freeze({joint: "shoulder_lift", raw_target: 2049, expected_raw: {...home, shoulder_lift: 2048}, kind: "lift_away", max_fresh_units: 1}),
    ]),
    total_count: 2,
    start_raw: {...home},
    targets_raw: {...home, shoulder_lift: 2049},
  };
  const recCriteria = [];
  let recWarnings = 0;
  let recClock = 0;
  const fakeRecArm = {
    current: {...home}, stopped: false, calibration: fixture.calibration, directions: fixture.directions,
    watches: {}, hasArmedWatches: () => false, armedWatchJoints: () => [],
    scale: j => j === "gripper" ? 100 / (fixture.calibration.gripper.range_max - fixture.calibration.gripper.range_min) : 360 / 4095,
    validatePositions() {}, snapshot: () => ({}), bus: {async positions() { return {...fakeRecArm.current}; }},
    bench: {startFeedbackWindow: () => ({}), readSample: (_p, w) => { if (w) w.observed_through = recClock; return {read_at: recClock}; }, checkPose() {}},
    recordMotionFailure() {},
    async moveTogether(t, e, cr) { recCriteria.push(cr); Object.assign(fakeRecArm.current, t); return [{no_write: false, command_start_raw: {...e}}]; },
  };
  await hObs.ctx.runOpenPosePlan({
    arm: fakeRecArm,
    configuration: {schema_version: 1, robot_model: "so101_follower", calibration: fixture.calibration, directions: fixture.directions, motors: fixture.motors},
    plan: recPlan,
    validated: Object.freeze(recPlan),
    benchConfig: "id",
    delay: async ms => { recClock += ms; },
    monotonic: () => recClock,
    onWarning: () => { recWarnings++; },
  });
  assert.equal(recWarnings, 2);
  assert.equal(recCriteria.length, 2);
  assert.ok(recCriteria.every(c => c.hold_ms === 500 && !c.continuous));
  void geo; void reg; void cfg;
});

test("dynamic idle-droop watch arming handles elbow_flex coupling while enforcing bounds, clearance, protection, finalWindow, and open-pose cleanup", async () => {
  const runElbowCoupling = async ({
    start = {...home, shoulder_lift: 1094}, // ~-83.78 deg matching Ben's screenshot
    idleJoint = "elbow_flex",
    freshIdle = null,
    duringIdle = 2053,
    duringSequence = null,
    rejectElbowEdge = false,
    rejectPreFreezePose = false,
    hotOnCoupling = false,
    warnSag = false,
    finalWindowSag = false,
    faultWristAtFreeze = false,
    badPoseAtCleanup = false,
    preFreezeSag = false,
  } = {}) => {
    let inRun = false;
    let liftIssued = false;
    let freezeWritten = false;
    let stepStarted = false;
    let warnTicks = 0;
    let torqueOnAt = null;
    let liftSamples = 0;
    let enteredFinal = false;
    let postMoveReads = 0;
    const h = createOpenPoseHarness(start, {
      torque: 0,
      onWrite({reg, values, now}) {
        if (reg === 40 && Object.values(values)[0] === 1 && torqueOnAt === null) {
          torqueOnAt = now;
        }
        if (reg === 42 && Object.keys(values).length === 1) {
          if (Object.hasOwn(values, "shoulder_lift")) {
            liftIssued = true;
            stepStarted = true;
          }
          if (Object.hasOwn(values, idleJoint) && values[idleJoint] === duringIdle) {
            freezeWritten = true;
          }
        }
      },
      sample({pose, goals, bus, now}) {
        if (!inRun) return;
        const postCountdown = torqueOnAt !== null && now - torqueOnAt >= 5100;
        const allAtTarget = Object.values(goals).every(v => v === 2047) || freezeWritten;
        const activeArm = h.ctx.__dynArms?.at(-1);
        if (stepStarted && activeArm && !activeArm.moving && allAtTarget) {
          postMoveReads++;
        }
        if (finalWindowSag) {
          if (postMoveReads >= 2) {
            pose[idleJoint] = duringIdle;
            bus.feedback[idleJoint].position_raw = duringIdle;
          }
        } else if (preFreezeSag) {
          if (postMoveReads >= 1 && !freezeWritten) {
            pose[idleJoint] = duringIdle;
            bus.feedback[idleJoint].position_raw = duringIdle;
          }
        } else if (warnSag && postCountdown && !stepStarted && !freezeWritten) {
          pose[idleJoint] = duringIdle;
          bus.feedback[idleJoint].position_raw = duringIdle;
        } else if (liftIssued && !freezeWritten) {
          const val = duringSequence
            ? duringSequence[Math.min(liftSamples++, duringSequence.length - 1)]
            : duringIdle;
          pose[idleJoint] = val;
          bus.feedback[idleJoint].position_raw = val;
          if (hotOnCoupling) bus.feedback[idleJoint].temperature = 65;
        } else if (freshIdle !== null && postCountdown && !stepStarted && !freezeWritten) {
          pose[idleJoint] = freshIdle;
          bus.feedback[idleJoint].position_raw = freshIdle;
        }
        if (faultWristAtFreeze && activeArm?.watches?.elbow_flex?.state === "armed") {
          bus.feedback.wrist_roll.status = 0x04;
        }
        if (freezeWritten && !finalWindowSag && !badPoseAtCleanup) {
          pose[idleJoint] = duringIdle;
          bus.feedback[idleJoint].position_raw = duringIdle;
        }
        if (hotOnCoupling && pose[idleJoint] === duringIdle && bus.feedback[idleJoint] &&
            (!badPoseAtCleanup || activeArm?.watches?.elbow_flex?.state === "armed")) {
          bus.feedback[idleJoint].temperature = 65;
        }
      },
      onTick({now}) {
        if (inRun && now > 0) warnTicks++;
        if (freezeWritten) enteredFinal = true;
      },
    });
    vm.runInContext(`
      const OrigFD = BrowserFollower;
      globalThis.__dynArms = [];
      BrowserFollower = class extends OrigFD {
        constructor(...args) {
          super(...args);
          const origEdge = this.bench.checkEdge;
          const origPose = this.bench.pose;
          this.bench = Object.freeze({
            ...this.bench,
            checkEdge: (raw, targets, step, opts) => {
              if (${rejectElbowEdge} && opts?.raw_extra_bounds?.elbow_flex) {
                throw new Error("Unproved bench step (shoulder_lift): stubbed tight tabletop clearance");
              }
              return origEdge(raw, targets, step, opts);
            },
            pose: (raw, opts) => {
              if (${rejectPreFreezePose} && opts?.start_box_rad?.elbow_flex) {
                return {valid: false, reasons: ["below 10 mm ordinary clearance"]};
              }
              if (${badPoseAtCleanup} && this.watches?.elbow_flex?.state === "armed" && this.bus.feedback?.elbow_flex?.temperature >= 65) {
                return {valid: false, reasons: ["below 10 mm ordinary clearance"]};
              }
              return origPose(raw, opts);
            },
          });
          globalThis.__dynArms.push(this);
        }
      };
    `, h.ctx);
    await h.connect();
    const p = await h.request("open-pose-prepare");
    assert.equal(p.plan.outcome, "checked", p.plan.reason);
    const token = p.token ?? p.review_token;
    await h.request("open-pose-previewed", {token});
    inRun = true;
    const r = await h.request("open-pose-run", {token, confirmed: true, model_match_confirmed: true, profile_fingerprint: p.profile_fingerprint});
    return {h, arm: h.ctx.__dynArms.at(-1), prepared: p, result: r, freezeWritten: () => freezeWritten, enteredFinal: () => enteredFinal};
  };

  // 1. Exact Ben screenshot repro: shoulder_lift lifts from 1094 (-83.78 deg) while elbow_flex sags 2047 -> 2053 (+6 ticks = 0.53 deg)
  const ok = await runElbowCoupling();
  assert.equal(ok.result.report.outcome, "completed", ok.result.report.error);
  assert.equal(ok.freezeWritten(), true, "end-of-route H1 auto-freeze must freeze elbow_flex to 2053");
  assert.deepEqual([...ok.result.arm.armed_watches], []);
  assert.equal(ok.result.report.final_pose.elbow_flex, 2053);
  assert.ok(ok.result.report.steps[0].snapshot.motion_trace.some(t => t.certified_idle_droop?.includes("elbow_flex")));

  // 2. Direct >1.0 deg jump (2047 -> 2059) refuses to arm, fails STATIONARY_JOINT_DRIFT, and preserves existing 2047 hold
  const over = await runElbowCoupling({duringIdle: 2059});
  assert.equal(over.result.report.outcome, "failed");
  assert.equal(over.arm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.equal(over.h.goals.elbow_flex, 2047);
  assert.deepEqual([...over.result.arm.armed_watches], []);

  // 2b. Armed at 2053 (+6 ticks) then exceeds 1.0 deg (2059, +12 ticks) fails STATIONARY_JOINT_DRIFT and freezes measured 2059 (no snap-back)
  const overAfterArm = await runElbowCoupling({duringSequence: [2053, 2059]});
  assert.equal(overAfterArm.result.report.outcome, "failed");
  assert.match(overAfterArm.result.report.error, /midpoint band|Elbow flex/i);
  assert.equal(overAfterArm.h.goals.elbow_flex, 2059);
  assert.deepEqual([...overAfterArm.result.arm.armed_watches], []);

  // 3. Non-droop wrist_roll +6 ticks mid-step still fails strictly at 0.50 deg
  const roll = await runElbowCoupling({idleJoint: "wrist_roll", duringIdle: 2053});
  assert.equal(roll.result.report.outcome, "failed");
  assert.equal(roll.arm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.match(roll.result.report.error, /Wrist roll/i);

  // 4. Tight tabletop clearance fallback: checkEdge rejects elbow_flex extra bound -> +6 ticks fails strictly at 0.50 deg
  const tight = await runElbowCoupling({rejectElbowEdge: true});
  assert.equal(tight.result.report.outcome, "failed");
  assert.equal(tight.arm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.match(tight.result.report.error, /Elbow flex/i);

  // 5. Sudden 12-tick jump from fresh (fresh=2045 -> 2057, 10 ticks from 2047 but 12 from fresh) refuses to arm
  const jump = await runElbowCoupling({freshIdle: 2045, duringIdle: 2057});
  assert.equal(jump.result.report.outcome, "failed");
  assert.equal(jump.arm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.deepEqual([...jump.result.arm.armed_watches], []);

  // 6. Thermal 65C on dynamically armed elbow_flex immediately triggers SETTLE_WATCH_DROOP_EXCEEDED and cleans up watches
  const hot = await runElbowCoupling({hotOnCoupling: true});
  assert.equal(hot.result.report.outcome, "failed");
  assert.equal(hot.result.arm.watch_alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");
  assert.deepEqual([...hot.result.arm.armed_watches], []);

  // 7a. Inter-step 1s warning sag (open-pose.js Place B) live-certifies, arms, and completes with H1 auto-freeze
  const warn = await runElbowCoupling({start: {...home, shoulder_lift: 2020}, warnSag: true});
  assert.equal(warn.result.report.outcome, "completed", warn.result.report.error);
  assert.equal(warn.freezeWritten(), true);
  assert.deepEqual([...warn.result.arm.armed_watches], []);

  // 7b. finalWindow sag (allowIdleArm = false) fails closed without leaving an armed watch
  const finSag = await runElbowCoupling({start: {...home, shoulder_lift: 2020}, finalWindowSag: true});
  assert.equal(finSag.result.report.outcome, "failed");
  assert.deepEqual([...finSag.result.arm.armed_watches], []);

  // 7c. Step-less preFreeze certification passes options.start_box_rad to bench.pose (verified by rejecting tight pose)
  const preTight = await runElbowCoupling({start: {...home, shoulder_lift: 2020}, preFreezeSag: true, rejectPreFreezePose: true});
  assert.equal(preTight.result.report.outcome, "failed");
  assert.deepEqual([...preTight.result.arm.armed_watches], []);

  // 7c-direct: Confirm real bench-runtime.js forwards options.start_box_rad to geometry.pose
  const rtCheck = createOpenPoseHarness(home);
  await rtCheck.connect();
  const rtResult = vm.runInContext(`(() => {
    const a = new BrowserFollower(bus, "A", ${JSON.stringify(fixture.calibration)}, ${JSON.stringify(fixture.directions)}, ${JSON.stringify(home)});
    const wide = {elbow_flex: [-1.5, 1.5]};
    const ok = a.bench.pose(${JSON.stringify(home)});
    const bad = a.bench.pose(${JSON.stringify(home)}, {start_box_rad: wide});
    return {okValid: ok.valid, badValid: bad.valid};
  })()`, rtCheck.ctx);
  assert.equal(rtResult.okValid, true);
  assert.equal(rtResult.badValid, false, "bench-runtime.js must forward options to geometry.pose");

  // 8a. Hardened open-pose.js catch cleanup: non-armed wrist_roll status 0x04 marks hold unverified & elbow_flex watch faulted
  const faultCatch = await runElbowCoupling({warnSag: true, hotOnCoupling: true, faultWristAtFreeze: true});
  assert.equal(faultCatch.result.report.outcome, "failed");
  assert.equal(faultCatch.result.arm.holding, false);
  assert.equal(faultCatch.arm.watches.elbow_flex.state, "faulted");
  assert.match(faultCatch.result.arm.watch_alert.message, /power cutoff/i);

  // 8b. Hardened open-pose.js catch cleanup: bench.pose(sinkRaw) returning valid:false marks hold unverified & elbow_flex watch faulted
  const badPoseCatch = await runElbowCoupling({warnSag: true, hotOnCoupling: true, badPoseAtCleanup: true});
  assert.equal(badPoseCatch.result.report.outcome, "failed");
  assert.equal(badPoseCatch.result.arm.holding, false);
  assert.equal(badPoseCatch.arm.watches.elbow_flex.state, "faulted");
  assert.match(badPoseCatch.result.arm.watch_alert.message, /power cutoff/i);

  // 8c. Positive preFreeze / post-step path: elbow_flex sags 2047 -> 2053 strictly at step-less read #1 -> certifies, freezes, and completes
  const preOk = await runElbowCoupling({start: {...home, shoulder_lift: 2020}, preFreezeSag: true});
  assert.equal(preOk.result.report.outcome, "completed", preOk.result.report.error);
  assert.equal(preOk.freezeWritten(), true);
  assert.equal(preOk.result.report.final_pose.elbow_flex, 2053);
  assert.deepEqual([...preOk.result.arm.armed_watches], []);

  // 8d. Negative-direction sag (-11 ticks passes, -12 ticks fails)
  const negOk = await runElbowCoupling({duringIdle: 2036});
  assert.equal(negOk.result.report.outcome, "completed", negOk.result.report.error);
  assert.equal(negOk.result.report.final_pose.elbow_flex, 2036);
  const negOver = await runElbowCoupling({duringIdle: 2035});
  assert.equal(negOver.result.report.outcome, "failed");
  assert.equal(negOver.arm.motionFailure.code, "STATIONARY_JOINT_DRIFT");
  assert.deepEqual([...negOver.result.arm.armed_watches], []);

  // 8e. Hardened open-pose.js catch cleanup: out-of-range validatePositions throws -> unverified, faulted, power cutoff
  // Inject explicit out-of-range wrist_roll during open-pose.js catch scan
  const runOor = async () => {
    let inRun = false, torqueOnAt = null, postArmed = false;
    const h = createOpenPoseHarness({...home, shoulder_lift: 2020}, {
      torque: 0,
      onWrite({reg, values, now}) { if (reg === 40 && Object.values(values)[0] === 1 && torqueOnAt === null) torqueOnAt = now; },
      sample({pose, bus, now}) {
        if (!inRun || torqueOnAt === null || now - torqueOnAt < 5100) return;
        pose.elbow_flex = 2053;
        bus.feedback.elbow_flex.position_raw = 2053;
        const a = h.ctx.__dynArms?.at(-1);
        if (a?.watches?.elbow_flex?.state === "armed") {
          bus.feedback.elbow_flex.temperature = 65;
          if (postArmed) { pose.wrist_roll = 4096; bus.feedback.wrist_roll.position_raw = 4096; }
          postArmed = true;
        }
      },
    });
    vm.runInContext(`const OrigO=BrowserFollower; globalThis.__dynArms=[]; BrowserFollower=class extends OrigO{constructor(...args){super(...args);globalThis.__dynArms.push(this);}};`, h.ctx);
    await h.connect();
    const p = await h.request("open-pose-prepare");
    await h.request("open-pose-previewed", {token: p.token});
    inRun = true;
    const r = await h.request("open-pose-run", {token: p.token, confirmed: true, model_match_confirmed: true, profile_fingerprint: p.profile_fingerprint});
    return {r, arm: h.ctx.__dynArms.at(-1)};
  };
  const oor = await runOor();
  assert.equal(oor.r.report.outcome, "failed");
  assert.equal(oor.r.arm.holding, false);
  assert.equal(oor.arm.watches.elbow_flex.state, "faulted");
  assert.match(oor.r.arm.watch_alert.message, /power cutoff/i);
});

test("audit regressions: mid-step protectionAbort cleanup, unequal expected rejection, negative dir, greedy fallback, and elbow holding countdown", async () => {
  // 1. Mid-step protectionAbort inside moveTogether (NO warnSag) with non-armed wrist_roll status=0x04
  const runMidProtection = async ({faultWrist = false, badPose = false}) => {
    let inRun = false, liftIssued = false;
    const h = createOpenPoseHarness({...home, shoulder_lift: 1094}, {
      torque: 0,
      onWrite({reg, values}) {
        if (reg === 42 && Object.keys(values).length === 1 && Object.hasOwn(values, "shoulder_lift")) liftIssued = true;
      },
      sample({pose, bus}) {
        if (!inRun || !liftIssued) return;
        pose.elbow_flex = 2053;
        bus.feedback.elbow_flex.position_raw = 2053;
        bus.feedback.elbow_flex.temperature = 65;
        const a = h.ctx.__midArms?.at(-1);
        if (faultWrist && a?.watches?.elbow_flex?.state === "armed") bus.feedback.wrist_roll.status = 0x04;
      },
    });
    vm.runInContext(`
      const OrigMP = BrowserFollower;
      globalThis.__midArms = [];
      BrowserFollower = class extends OrigMP {
        constructor(...args) {
          super(...args);
          if (${badPose}) {
            const origPose = this.bench.pose;
            this.bench = Object.freeze({...this.bench, pose: (raw, opts) => {
              if (this.watches?.elbow_flex?.state === "armed" && this.bus.feedback?.elbow_flex?.temperature >= 65) {
                return {valid: false, reasons: ["below 10 mm ordinary clearance"]};
              }
              return origPose(raw, opts);
            }});
          }
          globalThis.__midArms.push(this);
        }
      };
    `, h.ctx);
    await h.connect();
    const p = await h.request("open-pose-prepare");
    await h.request("open-pose-previewed", {token: p.token});
    inRun = true;
    const r = await h.request("open-pose-run", {token: p.token, confirmed: true, model_match_confirmed: true, profile_fingerprint: p.profile_fingerprint});
    return {h, r, arm: h.ctx.__midArms.at(-1)};
  };

  const midFault = await runMidProtection({faultWrist: true});
  assert.equal(midFault.r.report.outcome, "failed");
  assert.equal(midFault.r.arm.holding, false);
  assert.equal(midFault.arm.watches.elbow_flex.state, "faulted");
  assert.match(midFault.r.arm.watch_alert.message, /power cutoff/i);
  assert.ok(!midFault.h.writes.some(w => w.reg === 42 && Object.keys(w.values).length === 1 && Object.hasOwn(w.values, "wrist_roll")), "must not write goal to faulting wrist_roll");

  const midBadPose = await runMidProtection({badPose: true});
  assert.equal(midBadPose.r.report.outcome, "failed");
  assert.equal(midBadPose.r.arm.holding, false);
  assert.equal(midBadPose.arm.watches.elbow_flex.state, "faulted");
  assert.match(midBadPose.r.arm.watch_alert.message, /power cutoff/i);

  // 2. idleDroopCandidates rejects unequal expected !== stationaryRaw; mergeIdleDroopOptions handles dir=-1 and avoids -0
  const uH = createOpenPoseHarness(home);
  await uH.connect();
  const unit = vm.runInContext(`(() => {
    const hPose = ${JSON.stringify(home)};
    const negDirs = {...${JSON.stringify(fixture.directions)}, elbow_flex: -1};
    const a = new BrowserFollower(bus, "A", ${JSON.stringify(fixture.calibration)}, negDirs, hPose);
    const unequal = a.idleDroopCandidates(hPose, hPose, {...hPose, elbow_flex: 2050}, {shoulder_pan: 2055}, DROOP_BAND_DEG);
    const valid = a.idleDroopCandidates(hPose, hPose, hPose, {shoulder_pan: 2055}, DROOP_BAND_DEG);
    const merged = a.mergeIdleDroopOptions(null, hPose, valid);
    const oneSided = a.mergeIdleDroopOptions(null, hPose, [{joint: "elbow_flex", minLegal: 2047, maxLegal: 2058}]);
    return {
      unequalJoints: unequal.map(x => x.joint),
      validJoints: valid.map(x => x.joint),
      elbowBox: merged.start_box_rad.elbow_flex,
      oneSidedLo: oneSided.start_box_rad.elbow_flex[0],
      oneSidedHi: oneSided.start_box_rad.elbow_flex[1],
    };
  })()`, uH.ctx);
  assert.ok(!unit.unequalJoints.includes("elbow_flex"), "must reject unequal expected !== stationaryRaw");
  assert.ok(unit.validJoints.includes("elbow_flex"));
  assert.ok(unit.elbowBox[0] < 0 && unit.elbowBox[1] > 0);
  assert.ok(unit.oneSidedLo < 0 && Object.is(unit.oneSidedHi, 0), "negative dir with rawLo=0 must yield exact +0");

  // 3. Greedy checkEdge fallback: shoulder_lift + elbow_flex both eligible; elbow_flex rejects, shoulder_lift stays certified
  const gH = createOpenPoseHarness({...home, shoulder_pan: 2080}, {torque: 0});
  vm.runInContext(`
    const OrigG = BrowserFollower;
    BrowserFollower = class extends OrigG {
      constructor(...args) {
        super(...args);
        const origEdge = this.bench.checkEdge;
        this.bench = Object.freeze({...this.bench, checkEdge: (raw, targets, step, opts) => {
          if (opts?.raw_extra_bounds?.elbow_flex) throw new Error("Unproved bench step (shoulder_pan): elbow tight");
          return origEdge(raw, targets, step, opts);
        }});
      }
    };
  `, gH.ctx);
  await gH.connect();
  const gP = await gH.request("open-pose-prepare");
  await gH.request("open-pose-previewed", {token: gP.token});
  const gR = await gH.request("open-pose-run", {token: gP.token, confirmed: true, model_match_confirmed: true, profile_fingerprint: gP.profile_fingerprint});
  assert.equal(gR.report.outcome, "completed", gR.report.error);
  const step0Trace = gR.report.steps[0].snapshot.motion_trace;
  assert.ok(step0Trace.some(t => t.certified_idle_droop?.includes("shoulder_lift") && !t.certified_idle_droop?.includes("elbow_flex")));

  // 4. holding_countdown with elbow_flex: +11 ticks passes, 6 -> 12 ticks fails closed with tolerance 1.0
  const mkElbowCd = seq => {
    let torqueOn = false, firstSingle = false, tick = 0;
    const h = createOpenPoseHarness({...home, shoulder_lift: 2067, elbow_flex: 2080}, {
      torque: 0,
      onWrite({reg, values}) {
        if (reg === 40 && Object.values(values)[0] === 1) torqueOn = true;
        if (reg === 42 && Object.keys(values).length === 1) firstSingle = true;
      },
      sample({pose, bus}) {
        if (torqueOn && tick >= 1 && !firstSingle) {
          const sag = Array.isArray(seq) ? seq[Math.min(tick - 1, seq.length - 1)] : seq;
          pose.elbow_flex = 2080 + sag;
          bus.feedback.elbow_flex.position_raw = 2080 + sag;
        }
      },
      onTick({now}) { if (torqueOn && now > 0) tick++; },
    });
    return h;
  };
  const eOk = mkElbowCd(11);
  await eOk.connect();
  const rEOk = await eOk.prepareAndRun();
  assert.equal(rEOk.result.report.outcome, "completed", rEOk.result.report.error);
  assert.deepEqual([...rEOk.result.arm.armed_watches], []);

  const eFail = mkElbowCd([6, 12]);
  await eFail.connect();
  const rEFail = await eFail.prepareAndRun();
  assert.equal(rEFail.result.report.outcome, "failed");
  assert.equal(rEFail.result.arm.holding, false);
  assert.equal(rEFail.result.arm.watch_alert.code, "SETTLE_WATCH_DROOP_EXCEEDED");
  assert.equal(rEFail.result.arm.motion_failure.review_drift.joints[0].tolerance, 1.0);
  assert.deepEqual([...rEFail.result.arm.armed_watches], []);
});

test("continuous ordinary step coast overshoot on active droop joint live-certifies at before read and benchPrewrite, rejects >1.0 deg and tight clearance", async () => {
  // Repro of live task-4350 Step 31: elbow_flex coasts 7 ticks (0.62 deg) past expected_raw toward raw_target
  const runCoast = async ({phase, overshootTicks, rejectEdge = false}) => {
    let step1Done = false, step2Prewrite = false, injected = false, capturedArm = null;
    const h = createOpenPoseHarness({...home, elbow_flex: 2080}, {
      torque: 0,
      onWrite({reg, values}) {
        if (reg === 42 && Object.keys(values).length === 1 && values.elbow_flex === 2058) step1Done = true;
      },
      sample({pose, bus}) {
        const arm = h.ctx.__coastArms?.at(-1);
        if (phase === "before" && step1Done && arm && !arm.moving && !injected && pose.elbow_flex === 2058) {
          injected = true;
          pose.elbow_flex = 2058 - overshootTicks;
          bus.feedback.elbow_flex.position_raw = pose.elbow_flex;
        }
        if (phase === "prewrite" && step2Prewrite && !injected) {
          injected = true;
          pose.elbow_flex = 2058 - overshootTicks;
          bus.feedback.elbow_flex.position_raw = pose.elbow_flex;
        }
      },
    });
    vm.runInContext(`
      const OrigC = BrowserFollower;
      globalThis.__coastArms = [];
      BrowserFollower = class extends OrigC {
        constructor(...args) {
          super(...args);
          if (${rejectEdge}) {
            const origEdge = this.bench.checkEdge;
            this.bench = Object.freeze({...this.bench, checkEdge: (raw, targets, step, opts) => {
              if (opts?.raw_extra_bounds?.elbow_flex) throw new Error("Unproved bench step (elbow_flex): stubbed tight clearance");
              return origEdge(raw, targets, step, opts);
            }});
          }
          globalThis.__coastArms.push(this);
        }
      };
    `, h.ctx);
    await h.connect();
    capturedArm = h.ctx.__coastArms.at(-1);
    const origCheck = capturedArm.bench.checkConfig.bind(capturedArm.bench);
    capturedArm.bench = Object.freeze({...capturedArm.bench, checkConfig: async (...args) => {
      if (step1Done && phase === "prewrite") step2Prewrite = true;
      return origCheck(...args);
    }});
    const p = await h.request("open-pose-prepare");
    assert.equal(p.plan.steps.length, 2);
    await h.request("open-pose-previewed", {token: p.token});
    const r = await h.request("open-pose-run", {token: p.token, confirmed: true, model_match_confirmed: true, profile_fingerprint: p.profile_fingerprint});
    return {r, arm: capturedArm, injected};
  };

  // 1. before read 7-tick coast overshoot completes cleanly with armed_watches []
  const okBefore = await runCoast({phase: "before", overshootTicks: 7});
  assert.equal(okBefore.injected, true);
  assert.equal(okBefore.r.report.outcome, "completed", okBefore.r.report.error);
  assert.deepEqual([...okBefore.r.arm.armed_watches], []);

  // 2. before read 12-tick coast (>1.0 deg) fails closed
  const badBefore = await runCoast({phase: "before", overshootTicks: 12});
  assert.equal(badBefore.r.report.outcome, "failed");
  assert.deepEqual([...badBefore.r.arm.armed_watches], []);

  // 3. before read 7-tick coast with tight clearance fails closed
  const tightBefore = await runCoast({phase: "before", overshootTicks: 7, rejectEdge: true});
  assert.equal(tightBefore.r.report.outcome, "failed");
  assert.deepEqual([...tightBefore.r.arm.armed_watches], []);

  // 4. benchPrewrite 7-tick coast completes cleanly via armPrewriteDroop
  const okPrewrite = await runCoast({phase: "prewrite", overshootTicks: 7});
  assert.equal(okPrewrite.injected, true);
  assert.equal(okPrewrite.r.report.outcome, "completed", okPrewrite.r.report.error);
  assert.deepEqual([...okPrewrite.r.arm.armed_watches], []);

  // 5. benchPrewrite 7-tick coast rejected by checkEdge rolls back watches.elbow_flex to idle & fails closed
  const tightPrewrite = await runCoast({phase: "prewrite", overshootTicks: 7, rejectEdge: true});
  assert.equal(tightPrewrite.r.report.outcome, "failed");
  assert.equal(tightPrewrite.arm.watches.elbow_flex?.state ?? "idle", "idle");
  assert.deepEqual([...tightPrewrite.r.arm.armed_watches], []);
});
