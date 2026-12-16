const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");

const joints = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"];
function config() {
  const motors = Object.fromEntries(joints.map(j => [j, {p: 24, i: 0, d: 32, power_on_cap: 1000, active_cap: 1000}]));
  motors.shoulder_lift = {p: 24, i: 1, d: 32, power_on_cap: 300, active_cap: 300};
  motors.elbow_flex = {p: 32, i: 1, d: 32, power_on_cap: 250, active_cap: 250};
  motors.gripper = {p: 16, i: 0, d: 32, power_on_cap: 500, active_cap: 500};
  return {schema_version: 1, robot_model: "so101_follower",
    calibration: Object.fromEntries(joints.map((j, i) => [j, {id: i + 1, drive_mode: 0, homing_offset: 0, range_min: 100, range_max: 4000}])), motors};
}

function fixture() {
  const nodes = new Map(), fields = new Map(), calls = [];
  const node = tag => {
    let value = "";
    return {tag, textContent: "", hidden: false, dataset: {}, children: [], validity: {valid: true},
      get value() { return value; }, set value(v) { value = String(v); },
      append() {}, replaceChildren(...items) { this.children = items; },
      setAttribute(k, v) { if (k === "aria-label") fields.set(v, this); }};
  };
  const context = vm.createContext({SERIAL_JOINTS: joints, SERVO_ID: Object.fromEntries(joints.map((j, i) => [j, i + 1])),
    JOINTS: Object.fromEntries(joints.map(j => [j, j])), document: {createElement: node}, confirmAction: async () => true,
    validateBenchMap: r => r});
  vm.runInContext(["arm-config.js", "motor-health.js", "studio-arm-config.js"].map(f => fs.readFileSync(__dirname + "/../" + f, "utf8")).join("\n") +
    "\nthis.createUI=createArmTuningUI;", context);
  const get = id => { if (!nodes.has(id)) nodes.set(id, node()); return nodes.get(id); };
  const actual = config();
  const api = async (action, data) => { calls.push([action, data]); return {configuration: actual, configurations: {A: actual}}; };
  let ui;
  ui = context.createUI({label: "A", get, api, onSettings: r => ui.update(r), setBusy() {}, onError() {}});
  ui.update({configurations: {A: actual}, measured_configs: {A: actual}});
  return {ui, get, fields, calls, context};
}

test("recommended values only edit the draft and list every change", async () => {
  const f = fixture();
  await f.get("tuning-recommend").onclick();
  assert.deepEqual(f.calls, [], "no API call, so no save and no servo write");
  assert.equal(Number(f.fields.get("Arm A shoulder_lift power on cap percent").value), 100);
  assert.equal(Number(f.fields.get("Arm A shoulder_lift active cap percent").value), 100);
  assert.equal(Number(f.fields.get("Arm A shoulder_lift p").value), 32);
  assert.equal(Number(f.fields.get("Arm A elbow_flex active cap percent").value), 100);
  assert.equal(Number(f.fields.get("Arm A gripper active cap percent").value), 50);
  assert.equal(Number(f.fields.get("Arm A wrist_flex p").value), 24);
  const status = f.get("tuning-status").textContent;
  assert.match(status, /shoulder_lift active cap 30% → 100%/);
  assert.match(status, /Hardware unchanged/);
  await f.get("tuning-recommend").onclick();
  assert.match(f.get("tuning-status").textContent, /already uses the recommended values/);
});

test("recommended values then reviewed apply writes the preset", async () => {
  const f = fixture();
  let review;
  f.context.confirmAction = async message => { review = message; return true; };
  await f.get("tuning-recommend").onclick();
  await f.get("tuning-apply").onclick();
  assert.match(review, /shoulder_lift power on cap: 30 → 100%/);
  const applied = f.calls.find(([action]) => action === "config-apply")[1].configuration;
  assert.equal(applied.motors.shoulder_lift.active_cap, 1000);
  assert.equal(applied.motors.elbow_flex.power_on_cap, 1000);
  assert.equal(applied.motors.gripper.active_cap, 500);
});

test("health list renders findings and hides when empty", () => {
  const f = fixture();
  const findings = f.context.assessMotorHealth(config());
  f.ui.showHealth(findings);
  const list = f.get("tuning-health");
  assert.equal(list.hidden, false);
  assert.equal(list.children.length, findings.length);
  assert.equal(list.children[0].dataset.level, "warning");
  assert.match(list.children[0].textContent, /^Warning: /);
  assert.match(list.children.find(item => item.dataset.level === "info").textContent, /^Note: /);
  const rendered = list.children;
  f.ui.showHealth(f.context.assessMotorHealth(config()));
  assert.equal(list.children, rendered, "unchanged findings do not re-render");
  f.ui.showHealth([]);
  assert.equal(list.hidden, true);
  f.ui.sync(false, true);
  assert.equal(f.get("tuning-recommend").disabled, false);
  f.ui.sync(true, true);
  assert.equal(f.get("tuning-recommend").disabled, true);
});
