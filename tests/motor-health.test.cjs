const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");

const joints = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"];
const names = {shoulder_pan: "Shoulder pan", shoulder_lift: "Shoulder lift", elbow_flex: "Elbow flex",
  wrist_flex: "Wrist flex", wrist_roll: "Wrist roll", gripper: "Gripper"};

function load() {
  const ctx = vm.createContext({JOINTS: names});
  vm.runInContext(fs.readFileSync(__dirname + "/../motor-health.js", "utf8"), ctx);
  return ctx;
}

// Settings read from the classroom arm on 2026-12-16 before the fix.
function measured() {
  const motors = Object.fromEntries(joints.map(j => [j, {p: 24, i: 0, d: 32, power_on_cap: 1000, active_cap: 1000}]));
  motors.shoulder_lift = {p: 24, i: 1, d: 32, power_on_cap: 300, active_cap: 300};
  motors.elbow_flex = {p: 32, i: 1, d: 32, power_on_cap: 250, active_cap: 250};
  motors.gripper = {p: 16, i: 0, d: 32, power_on_cap: 500, active_cap: 500};
  return {schema_version: 1, robot_model: "so101_follower", motors};
}

const packet = (voltage, extra = {}) => ({voltage, temperature: 28, status: 0, ...extra});

test("flags low output caps on gravity joints and low P, ignores the gripper cap", () => {
  const {assessMotorHealth} = load();
  const findings = assessMotorHealth(measured());
  const codes = [...findings.map(f => `${f.code}:${f.joint}`)].sort();
  assert.deepEqual(codes, ["CAP_LOW:elbow_flex", "CAP_LOW:shoulder_lift", "P_LOW:shoulder_lift"]);
  assert.match(findings.find(f => f.joint === "shoulder_lift" && f.code === "CAP_LOW").message, /capped at 30%.*Load recommended values/);
});

test("healthy settings and rest voltage produce no findings", () => {
  const {assessMotorHealth, summarizeMotorHealth} = load();
  const config = measured();
  for (const j of ["shoulder_lift", "elbow_flex"]) config.motors[j] = {p: 32, i: 1, d: 32, power_on_cap: 1000, active_cap: 1000};
  const feedback = Object.fromEntries(joints.map(j => [j, packet(7.4)]));
  assert.deepEqual([...assessMotorHealth(config, feedback)], []);
  assert.equal(summarizeMotorHealth([]), "Read from motors · no issues found");
});

test("feedback faults, heat and supply sag are reported once per cause", () => {
  const {assessMotorHealth, summarizeMotorHealth} = load();
  const feedback = {shoulder_pan: packet(6.5), elbow_flex: packet(7.0, {status: 0b100000, temperature: 60})};
  const findings = assessMotorHealth({motors: {}}, feedback);
  assert.deepEqual([...findings.map(f => f.code)].sort(), ["FAULT", "HOT", "LOW_VOLTAGE"]);
  assert.match(findings.find(f => f.code === "FAULT").message, /overload/);
  assert.match(findings.find(f => f.code === "LOW_VOLTAGE").message, /6\.5 V while idle.*power connections.*5 A/);
  assert.equal(summarizeMotorHealth(findings), "Read from motors · 3 warnings · see Motor tuning");
});

const summary = (last, extra = {}) => ({peak_drive_pct: last.drive_pct, min_voltage: last.voltage, faults: 0, last: {status: 0, ...last}, ...extra});
const full = {p: 32, power_on_cap: 1000, active_cap: 1000};

test("explains a stall at the output cap (measured 30% case)", () => {
  const {explainMotionStop} = load();
  const text = explainMotionStop({joint: "shoulder_lift", errorUnits: 11.6,
    summary: summary({drive_pct: 30, voltage: 7.0}), motor: measured().motors.shoulder_lift});
  assert.equal(text, "Likely cause: its drive is at the 30% output cap (raise it in Motor tuning).");
});

test("uses the lower of start and active caps", () => {
  const {explainMotionStop, assessMotorHealth} = load();
  const motor = {p: 32, power_on_cap: 1000, active_cap: 400};
  assert.match(explainMotionStop({joint: "elbow_flex", errorUnits: 8, summary: summary({drive_pct: 39, voltage: 7.2}), motor}), /40% output cap/);
  assert.match(assessMotorHealth({motors: {elbow_flex: motor}})[0].message, /capped at 40%/);
});

test("a brief peak at the cap is not blamed when the last packet is below it", () => {
  const {explainMotionStop} = load();
  const text = explainMotionStop({joint: "shoulder_lift", errorUnits: 2.6,
    summary: summary({drive_pct: 20, voltage: 7.2}, {peak_drive_pct: 30, min_voltage: 6.0}), motor: measured().motors.shoulder_lift});
  assert.doesNotMatch(text, /output cap|sagged/);
  assert.match(text, /settled 2\.6° short/);
});

test("explains gravity droop when no cap, sag or fault applies", () => {
  const {explainMotionStop} = load();
  const text = explainMotionStop({joint: "shoulder_lift", errorUnits: 2.6,
    summary: summary({drive_pct: 35, voltage: 7.0}), motor: {p: 24, power_on_cap: 1000, active_cap: 1000}});
  assert.equal(text, "Likely cause: it settled 2.6° short, typical of holding against gravity (P 24; 32 reduces this).");
});

test("explains full output, faults and supply sag; empty when nothing is known", () => {
  const {explainMotionStop} = load();
  assert.match(explainMotionStop({joint: "wrist_flex", errorUnits: 9, summary: summary({drive_pct: 100, voltage: 7.2}), motor: full}), /full output/);
  assert.match(explainMotionStop({joint: "wrist_flex", errorUnits: 9, summary: summary({drive_pct: 40, voltage: 7.2}, {faults: 0b100000}), motor: full}), /overload fault/);
  assert.match(explainMotionStop({joint: "wrist_flex", errorUnits: 9, summary: summary({drive_pct: 40, voltage: 5.7}), motor: full}), /sagged to 5\.7 V under load.*power connections.*5 A/);
  assert.equal(explainMotionStop({joint: "wrist_flex", errorUnits: 9, summary: summary({drive_pct: 40, voltage: 6.2}), motor: full}), "");
  assert.equal(explainMotionStop({joint: "wrist_flex", errorUnits: 9, summary: summary({drive_pct: 40, voltage: 7.2}), motor: full}), "");
  assert.equal(explainMotionStop({joint: "wrist_flex", errorUnits: 9}), "");
});

test("measured jumper-wire gravity stop explains droop without false supply nag", () => {
  const {explainMotionStop} = load();
  const text = explainMotionStop({joint: "shoulder_lift", errorUnits: 2.3,
    summary: summary({drive_pct: 35, voltage: 6.3}), motor: full});
  assert.equal(text, "Likely cause: it settled 2.3° short, typical of holding against gravity.");
});

test("stale feedback is ignored and unknown status bits are reported raw", () => {
  const {assessMotorHealth} = load();
  const feedback = {shoulder_pan: {voltage: 6.0, temperature: 30, status: 0, sampled_at: 0},
    elbow_flex: {voltage: 7.3, temperature: 30, status: 0b10000, sampled_at: 9000}};
  const findings = assessMotorHealth({motors: {}}, feedback, {now: 10000});
  assert.deepEqual([...findings.map(f => f.code)], ["FAULT"]);
  assert.match(findings[0].message, /status 0x10/);
});

test("summary counts warnings only; tuning tips alone are not warnings", () => {
  const {assessMotorHealth, summarizeMotorHealth} = load();
  const tips = assessMotorHealth({motors: {shoulder_lift: {p: 16, i: 0, d: 32, power_on_cap: 1000, active_cap: 1000}}});
  assert.deepEqual([...tips.map(f => f.code)], ["P_LOW"]);
  assert.equal(summarizeMotorHealth(tips), "Read from motors · no warnings · tuning tips in Motor tuning");
});

test("recommended tuning raises arm caps and gravity P, keeps gripper and other gains", () => {
  const {recommendedMotorTuning} = load();
  const before = measured();
  const {configuration, changes} = recommendedMotorTuning(before);
  assert.equal(before.motors.shoulder_lift.active_cap, 300, "input is not mutated");
  assert.deepEqual({...configuration.motors.shoulder_lift}, {p: 32, i: 1, d: 32, power_on_cap: 1000, active_cap: 1000});
  assert.deepEqual({...configuration.motors.elbow_flex}, {p: 32, i: 1, d: 32, power_on_cap: 1000, active_cap: 1000});
  assert.deepEqual({...configuration.motors.gripper}, {...before.motors.gripper});
  assert.equal(configuration.motors.wrist_flex.p, 24);
  assert.deepEqual([...changes], ["Shoulder lift start cap 30% → 100%", "Shoulder lift active cap 30% → 100%",
    "Shoulder lift P 24 → 32", "Elbow flex start cap 25% → 100%", "Elbow flex active cap 25% → 100%"]);
});

test("medians suppress single-packet thermal and voltage glitches while FAULT fires immediately", () => {
  const {assessMotorHealth} = load();
  const feedback = {
    shoulder_pan: packet(5.5, {temperature: 83, status: 0, sampled_at: 9900}),
    elbow_flex: packet(7.3, {temperature: 29, status: 0, sampled_at: 9900}),
  };
  const medians = {
    shoulder_pan: {voltage_count: 5, voltage_med: 7.3, temp_count: 5, temp_med: 29},
    elbow_flex: {voltage_count: 5, voltage_med: 7.3, temp_count: 5, temp_med: 29},
    wrist_flex: {voltage_count: 5, voltage_med: 5.5, temp_count: 5, temp_med: 70},
  };
  // Healthy medians suppress single-packet glitches; stale/absent wrist_flex in packets cannot fire M1-v6.
  assert.deepEqual([...assessMotorHealth({motors: {}}, feedback, {now: 10000, medians})], []);

  // FAULT fires immediately even when medians are healthy.
  feedback.shoulder_pan.status = 0b100;
  const faultOnly = assessMotorHealth({motors: {}}, feedback, {now: 10000, medians});
  assert.deepEqual([...faultOnly.map(f => f.code)], ["FAULT"]);

  // Fewer than 5 samples never trigger median-gated HOT or LOW_VOLTAGE.
  feedback.shoulder_pan.status = 0;
  medians.shoulder_pan = {voltage_count: 4, voltage_med: 5.5, temp_count: 4, temp_med: 75};
  assert.deepEqual([...assessMotorHealth({motors: {}}, feedback, {now: 10000, medians})], []);

  // At 5+ samples, median HOT and LOW_VOLTAGE trigger on fresh joints.
  medians.shoulder_pan = {voltage_count: 5, voltage_med: 6.4, temp_count: 5, temp_med: 58};
  const both = assessMotorHealth({motors: {}}, feedback, {now: 10000, medians});
  assert.deepEqual([...both.map(f => f.code)].sort(), ["HOT", "LOW_VOLTAGE"]);
});
