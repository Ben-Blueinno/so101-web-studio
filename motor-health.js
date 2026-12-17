"use strict";

// Plain-language motor health checks for STS3215 7.4 V followers.
// Thresholds come from measured SO-101 trials (2026-12-16): a 30% output cap
// on shoulder lift stalled a 25° lift 11.6° short; 100% cap with P 32 settled
// 2.3–3° short against gravity; keeping jumper supply wiring reads 7.3–7.5 V
// idle and ~6.2–6.5 V at 0.4–0.5 A holding current.
// Read-only: nothing here writes to servos.
const MOTOR_HEALTH = Object.freeze({
  gravityJoints: Object.freeze(["shoulder_lift", "elbow_flex"]),
  recommendedP: 32,
  lowCapPercent: 70,
  lowVoltage: 6.8,
  loadLowVoltage: 6.0,
  hotCelsius: 55,
  capMarginPercent: 2,
  fullDrivePercent: 98,
  droopUnits: 4,
  staleFeedbackMs: 1500,
});

// STS status register (65): documented bits; any other set bit is reported raw.
const MOTOR_FAULT_BITS = Object.freeze([[0, "voltage"], [1, "angle sensor"], [2, "overheat"], [3, "overcurrent"], [5, "overload"]]);

function motorFaultNames(status) {
  const names = MOTOR_FAULT_BITS.filter(([bit]) => status >> bit & 1).map(([, name]) => name);
  const known = MOTOR_FAULT_BITS.reduce((mask, [bit]) => mask | 1 << bit, 0);
  if (status & ~known & 255) names.push(`status 0x${(status & ~known & 255).toString(16)}`);
  return names;
}

function motorJointName(joint) {
  return typeof JOINTS === "object" && JOINTS[joint] ? JOINTS[joint] : joint;
}

// `feedback` is the latest per-joint packet set. Pass it only while the arm is
// idle: supply sag under load is expected and is explained on failures instead.
// With `now`, packets older than staleFeedbackMs are ignored.
function assessMotorHealth(config, feedback = {}, {now, medians} = {}) {
  const findings = [];
  const motors = config?.motors ?? {};
  for (const [joint, motor] of Object.entries(motors)) {
    if (joint === "gripper") continue;
    const name = motorJointName(joint), gravity = MOTOR_HEALTH.gravityJoints.includes(joint);
    const cap = Math.min(motor.power_on_cap, motor.active_cap) / 10;
    if (cap < MOTOR_HEALTH.lowCapPercent) {
      findings.push({level: "warning", joint, code: "CAP_LOW", message: gravity
        ? `${name} output is capped at ${cap}%. Against gravity it can stall short of its target and stop the route. Use Load recommended values in Motor tuning.`
        : `${name} output is capped at ${cap}%. It may move slowly or stop short. Review Motor tuning.`});
    }
    if (gravity && motor.p < MOTOR_HEALTH.recommendedP) {
      findings.push({level: "info", joint, code: "P_LOW", message:
        `${name} P is ${motor.p}. Under gravity it settles a few degrees short; P ${MOTOR_HEALTH.recommendedP} reduces this.`});
    }
  }
  const packets = Object.entries(feedback ?? {}).filter(([, packet]) => packet && Number.isFinite(packet.voltage) &&
    (now === undefined || !Number.isFinite(packet.sampled_at) || now - packet.sampled_at <= MOTOR_HEALTH.staleFeedbackMs));
  const useMedians = medians !== undefined && medians !== null;
  for (const [joint, packet] of packets) {
    const faults = motorFaultNames(packet.status ?? 0);
    if (faults.length) findings.push({level: "warning", joint, code: "FAULT",
      message: `${motorJointName(joint)} reports a ${faults.join(" and ")} fault.`});
    if (useMedians) {
      const m = medians?.[joint];
      if (m && m.temp_count >= 5 && Number.isFinite(m.temp_med) && m.temp_med >= MOTOR_HEALTH.hotCelsius) {
        findings.push({level: "warning", joint, code: "HOT",
          message: `${motorJointName(joint)} is ${m.temp_med.toFixed(0)}°C. Let it cool before moving.`});
      }
    } else if (packet.temperature >= MOTOR_HEALTH.hotCelsius) {
      findings.push({level: "warning", joint, code: "HOT",
        message: `${motorJointName(joint)} is ${packet.temperature}°C. Let it cool before moving.`});
    }
  }
  if (packets.length) {
    let lowest = Infinity;
    if (useMedians) {
      for (const [joint] of packets) {
        const m = medians?.[joint];
        if (m && m.voltage_count >= 5 && Number.isFinite(m.voltage_med)) lowest = Math.min(lowest, m.voltage_med);
      }
    } else {
      lowest = Math.min(...packets.map(([, packet]) => packet.voltage));
    }
    if (Number.isFinite(lowest) && lowest < MOTOR_HEALTH.lowVoltage) findings.push({level: "warning", joint: null, code: "LOW_VOLTAGE",
      message: `Motor supply reads ${lowest.toFixed(1)} V while idle. Check the supply setting, power connections, and that the current limit is at least 5 A.`});
  }
  return findings;
}

function summarizeMotorHealth(findings) {
  const warnings = findings.filter(item => item.level === "warning").length;
  if (warnings) return `Read from motors · ${warnings} warning${warnings === 1 ? "" : "s"} · see Motor tuning`;
  if (findings.length) return "Read from motors · no warnings · tuning tips in Motor tuning";
  return "Read from motors · no issues found";
}

// Explain why an axis did not reach its target from the drive feedback the
// controller already records. Cap and sag use the last packet before the stop,
// so a brief acceleration peak is not blamed. Returns "" when nothing is known.
function explainMotionStop({joint, errorUnits, summary, motor}) {
  if (!summary) return "";
  const causes = [], last = summary.last ?? {};
  const faults = motorFaultNames((summary.faults ?? 0) | (last.status ?? 0));
  if (faults.length) causes.push(`the motor reported a ${faults.join(" and ")} fault`);
  const cap = motor ? Math.min(motor.power_on_cap, motor.active_cap) / 10 : undefined;
  if (Number.isFinite(last.drive_pct)) {
    if (cap !== undefined && cap < 100 && last.drive_pct >= cap - MOTOR_HEALTH.capMarginPercent) {
      causes.push(`its drive is at the ${cap}% output cap (raise it in Motor tuning)`);
    } else if (last.drive_pct >= MOTOR_HEALTH.fullDrivePercent) {
      causes.push("the motor is at full output (blocked, or too weak for this load)");
    }
  }
  if (Number.isFinite(last.voltage) && last.voltage < MOTOR_HEALTH.loadLowVoltage) {
    causes.push(`the supply sagged to ${last.voltage.toFixed(1)} V under load (check power connections and that the supply current limit is at least 5 A)`);
  }
  if (!causes.length && MOTOR_HEALTH.gravityJoints.includes(joint) &&
      Number.isFinite(errorUnits) && errorUnits <= MOTOR_HEALTH.droopUnits) {
    const p = motor?.p;
    causes.push(`it settled ${errorUnits.toFixed(1)}° short, typical of holding against gravity` +
      (p !== undefined && p < MOTOR_HEALTH.recommendedP ? ` (P ${p}; ${MOTOR_HEALTH.recommendedP} reduces this)` : ""));
  }
  if (!causes.length) return "";
  return `Likely cause: ${causes.join("; ")}.`;
}

// Draft-only preset: full output caps on arm joints, P 32 on gravity joints.
// The gripper keeps its caps (LeRobot limits it to protect the jaw).
function recommendedMotorTuning(config) {
  const configuration = JSON.parse(JSON.stringify(config)), changes = [];
  for (const [joint, motor] of Object.entries(configuration.motors)) {
    if (joint === "gripper") continue;
    const name = motorJointName(joint);
    for (const [field, label] of [["power_on_cap", "start"], ["active_cap", "active"]]) {
      if (motor[field] !== 1000) { changes.push(`${name} ${label} cap ${motor[field] / 10}% → 100%`); motor[field] = 1000; }
    }
    if (MOTOR_HEALTH.gravityJoints.includes(joint) && motor.p < MOTOR_HEALTH.recommendedP) {
      changes.push(`${name} P ${motor.p} → ${MOTOR_HEALTH.recommendedP}`);
      motor.p = MOTOR_HEALTH.recommendedP;
    }
  }
  return {configuration, changes};
}
