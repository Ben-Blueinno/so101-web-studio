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

function resolveMotorHealth(profile) {
  if (!profile || typeof profile !== "object") return MOTOR_HEALTH;
  return {
    ...MOTOR_HEALTH,
    ...(Number.isFinite(profile.lowVoltage) ? {lowVoltage: profile.lowVoltage} : {}),
    ...(Number.isFinite(profile.loadLowVoltage) ? {loadLowVoltage: profile.loadLowVoltage} : {}),
    ...(Number.isFinite(profile.maxVoltage) ? {maxVoltage: profile.maxVoltage} : {}),
    ...(Number.isFinite(profile.nominalVoltage) ? {nominalVoltage: profile.nominalVoltage} : {}),
    ...(Number.isFinite(profile.hotCelsius) ? {hotCelsius: profile.hotCelsius} : {}),
    ...(Number.isInteger(profile.recommendedP) ? {recommendedP: profile.recommendedP} : {}),
    ...(Number.isFinite(profile.lowCapPercent) ? {lowCapPercent: profile.lowCapPercent} : {}),
    ...(Number.isFinite(profile.armCapPercent) ? {armCapPercent: profile.armCapPercent} : {}),
    ...(Number.isFinite(profile.gripperCapPercent) ? {gripperCapPercent: profile.gripperCapPercent} : {}),
    ...(profile.jointOverrides && typeof profile.jointOverrides === "object" ? {jointOverrides: profile.jointOverrides} : {}),
  };
}

function jointHealthSpec(health, joint) {
  const ov = health.jointOverrides?.[joint];
  const isGripper = joint === "gripper";
  return {
    recommendedP: Number.isInteger(ov?.recommended_p) ? ov.recommended_p : health.recommendedP,
    targetCapPct: Number.isFinite(ov?.torque_cap_pct)
      ? ov.torque_cap_pct
      : isGripper ? health.gripperCapPercent : (health.armCapPercent ?? 100),
  };
}

// `feedback` is the latest per-joint packet set. Pass it only while the arm is
// idle: supply sag under load is expected and is explained on failures instead.
// With `now`, packets older than staleFeedbackMs are ignored.
function assessMotorHealth(config, feedback = {}, {now, medians, profile} = {}) {
  const health = resolveMotorHealth(profile);
  const findings = [];
  const motors = config?.motors ?? {};
  for (const [joint, motor] of Object.entries(motors)) {
    if (joint === "gripper") continue;
    const name = motorJointName(joint), gravity = health.gravityJoints.includes(joint);
    const {recommendedP} = jointHealthSpec(health, joint);
    const cap = Math.min(motor.power_on_cap, motor.active_cap) / 10;
    if (cap < health.lowCapPercent) {
      findings.push({level: "warning", joint, code: "CAP_LOW", message: gravity
        ? `${name} output is capped at ${cap}%. Against gravity it can stall short of its target and stop the route. Use Load recommended values in Motor tuning.`
        : `${name} output is capped at ${cap}%. It may move slowly or stop short. Review Motor tuning.`});
    }
    if (gravity && motor.p < recommendedP) {
      findings.push({level: "info", joint, code: "P_LOW", message:
        `${name} P is ${motor.p}. Under gravity it settles a few degrees short; P ${recommendedP} reduces this.`});
    }
  }
  const packets = Object.entries(feedback ?? {}).filter(([, packet]) => packet && Number.isFinite(packet.voltage) &&
    (now === undefined || !Number.isFinite(packet.sampled_at) || now - packet.sampled_at <= health.staleFeedbackMs));
  const useMedians = medians !== undefined && medians !== null;
  for (const [joint, packet] of packets) {
    const faults = motorFaultNames(packet.status ?? 0);
    if (faults.length) findings.push({level: "warning", joint, code: "FAULT",
      message: `${motorJointName(joint)} reports a ${faults.join(" and ")} fault.`});
    if (useMedians) {
      const m = medians?.[joint];
      if (m && m.temp_count >= 5 && Number.isFinite(m.temp_med) && m.temp_med >= health.hotCelsius) {
        findings.push({level: "warning", joint, code: "HOT",
          message: `${motorJointName(joint)} is ${m.temp_med.toFixed(0)}°C. Let it cool before moving.`});
      }
    } else if (packet.temperature >= health.hotCelsius) {
      findings.push({level: "warning", joint, code: "HOT",
        message: `${motorJointName(joint)} is ${packet.temperature}°C. Let it cool before moving.`});
    }
  }
  if (packets.length) {
    let lowest = Infinity, highest = -Infinity;
    if (useMedians) {
      for (const [joint] of packets) {
        const m = medians?.[joint];
        if (m && m.voltage_count >= 5 && Number.isFinite(m.voltage_med)) {
          lowest = Math.min(lowest, m.voltage_med);
          highest = Math.max(highest, m.voltage_med);
        }
      }
    } else {
      const voltages = packets.map(([, packet]) => packet.voltage);
      lowest = Math.min(...voltages);
      highest = Math.max(...voltages);
    }
    if (Number.isFinite(highest) && Number.isFinite(health.maxVoltage) && highest > health.maxVoltage + 0.3) {
      findings.push({level: "warning", joint: null, code: "OVER_VOLTAGE",
        message: `Motor supply reads ${highest.toFixed(1)} V, above the configured ${health.maxVoltage.toFixed(1)} V maximum. Disconnect power immediately and check you did not attach a 12 V supply to a 7.4 V rail.`});
    }
    if (Number.isFinite(lowest) && lowest < health.lowVoltage) findings.push({level: "warning", joint: null, code: "LOW_VOLTAGE",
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
function explainMotionStop({joint, errorUnits, summary, motor, profile}) {
  if (!summary) return "";
  const health = resolveMotorHealth(profile);
  const causes = [], last = summary.last ?? {};
  const faults = motorFaultNames((summary.faults ?? 0) | (last.status ?? 0));
  if (faults.length) causes.push(`the motor reported a ${faults.join(" and ")} fault`);
  const cap = motor ? Math.min(motor.power_on_cap, motor.active_cap) / 10 : undefined;
  if (Number.isFinite(last.drive_pct)) {
    if (cap !== undefined && cap < 100 && last.drive_pct >= cap - health.capMarginPercent) {
      causes.push(`its drive is at the ${cap}% output cap (raise it in Motor tuning)`);
    } else if (last.drive_pct >= health.fullDrivePercent) {
      causes.push("the motor is at full output (blocked, or too weak for this load)");
    }
  }
  if (Number.isFinite(last.voltage) && last.voltage < health.loadLowVoltage) {
    causes.push(`the supply sagged to ${last.voltage.toFixed(1)} V under load (check power connections and that the supply current limit is at least 5 A)`);
  }
  if (!causes.length && health.gravityJoints.includes(joint) &&
      Number.isFinite(errorUnits) && errorUnits <= health.droopUnits) {
    const p = motor?.p;
    const {recommendedP} = jointHealthSpec(health, joint);
    causes.push(`it settled ${errorUnits.toFixed(1)}° short, typical of holding against gravity` +
      (p !== undefined && p < recommendedP ? ` (P ${p}; ${recommendedP} reduces this)` : ""));
  }
  if (!causes.length) return "";
  return `Likely cause: ${causes.join("; ")}.`;
}

// Draft-only preset: full output caps on arm joints, P 32 on gravity joints.
// The gripper keeps its caps unless a build profile explicitly overrides it.
function recommendedMotorTuning(config, {profile} = {}) {
  const health = resolveMotorHealth(profile);
  const configuration = JSON.parse(JSON.stringify(config)), changes = [];
  for (const [joint, motor] of Object.entries(configuration.motors)) {
    const {recommendedP, targetCapPct} = jointHealthSpec(health, joint);
    if (joint === "gripper" && !Number.isFinite(targetCapPct)) continue;
    const name = motorJointName(joint);
    const targetCapRaw = Math.round(targetCapPct * 10);
    if (joint !== "gripper" || Number.isFinite(targetCapPct)) {
      for (const [field, label] of [["power_on_cap", "start"], ["active_cap", "active"]]) {
        if (motor[field] !== targetCapRaw) {
          changes.push(`${name} ${label} cap ${motor[field] / 10}% → ${targetCapRaw / 10}%`);
          motor[field] = targetCapRaw;
        }
      }
    }
    if (health.gravityJoints.includes(joint) && motor.p < recommendedP) {
      changes.push(`${name} P ${motor.p} → ${recommendedP}`);
      motor.p = recommendedP;
    }
  }
  return {configuration, changes};
}
