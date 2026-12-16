const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const context = vm.createContext({});
const file = __dirname + "/../setup-workflow.js";
if (fs.existsSync(file)) vm.runInContext(fs.readFileSync(file, "utf8"), context);

test("each new connection requires its own calibration review before preparation", () => {
  assert.equal(typeof context.createSetupSession, "function");
  const arm = context.createSetupSession(), other = context.createSetupSession();
  const profile = {id:"bench", calibration_file:"calibrations/bench.json"};
  assert.equal(arm.stage, "connect");
  arm.observe(true, profile);
  assert.equal(arm.stage, "calibrate");
  assert.equal(arm.accepted, false);
  arm.accept();
  assert.equal(arm.stage, "prepare");
  arm.observe(true, {...profile});
  assert.equal(arm.accepted, true);
  other.observe(true, profile);
  assert.equal(other.accepted, false);
  arm.observe(false, profile);
  assert.equal(arm.accepted, false);
  arm.observe(true, profile);
  arm.accept();
  arm.observe(true, {...profile, id:"replacement"});
  assert.equal(arm.accepted, false);
  assert.equal(arm.stage, "calibrate");
});

test("recovery preserves the USB error and routes only calibration diagnoses to Calibrate", () => {
  assert.equal(typeof context.createSetupSession, "function");
  for (const [message, expected] of [
    ["Shoulder lift needs calibration. Open Calibration and choose Calibrate new or Restore saved calibration.", "calibrate"],
    ["The servo calibration differs from the selected copy.", "calibrate"],
    ["A motor EEPROM is unlocked. Support the arm and power-cycle motor power before reconnecting.", "connect"],
    ["Shoulder lift saved rest is outside the current calibration", "connect"],
    ["Shoulder lift measured position is outside its calibrated limits", "connect"],
    ["USB adapter timed out", "connect"]]) {
    const arm = context.createSetupSession();
    arm.failedConnection(new Error(message));
    arm.observe(false, {});
    assert.equal(arm.message, message);
    assert.equal(arm.stage, expected);
  }
});

test("the primary step action follows reviewed preparation and test state", () => {
  assert.equal(typeof context.setupNextAction, "function");
  const state = {connected:true, accepted:true};
  const action = (stage, next, extra={}) => context.setupNextAction(stage, state, {next, ...extra}).action;
  assert.equal(action("prepare","reach"), "verify-next");
  assert.equal(action("prepare","save-rest"), "verify-next");
  assert.equal(action("prepare","name"), "test");
  assert.equal(action("test","name"), "verify-next");
  assert.equal(action("test","preview"), "verify-next");
  assert.equal(action("test","preview",{reviewed:true}), "run");
  assert.equal(action("test","preview",{completed:true}), "program");
  assert.equal(action("test","rest"), "prepare");
  assert.equal(action("test","preview",{completed:false,reviewed:false}), "verify-next");
});

test("Studio mounts the five stages with the existing editor, review and measured movement controls", () => {
  const html = fs.readFileSync(__dirname + "/../index.html","utf8");
  assert.deepEqual([...html.matchAll(/data-setup-stage="([^"]+)"/g)].map(m=>m[1]), ["connect","calibrate","prepare","test","program"]);
  assert.match(html, /data-setup-arm="A"/);
  assert.match(html, /data-setup-arm="B"/);
  assert.doesNotMatch(html, /<select id="setup-arm"/);
  assert.match(html, /id="setup-dock-stop"/);
  const adapter = fs.readFileSync(__dirname + "/../studio-setup-workflow.js","utf8");
  assert.match(adapter, /get\("program"\)/);
  assert.match(adapter, /get\("deployment"\)/);
  assert.match(adapter, /renderRest/);
});
