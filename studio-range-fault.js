"use strict";

function createRangeFaultUI({confirm, canPrompt, navigate}) {
  const seen = new Set();
  let pending, showing = false, timer;
  function faultFrom(value) {
    const visited = new Set();
    while (value && visited.size < 8 && !visited.has(value)) {
      visited.add(value);
      const fault = value.range_fault ?? (value.code === "JOINT_OUT_OF_RANGE" ? value : undefined);
      if (fault?.code === "JOINT_OUT_OF_RANGE" && ["A", "B"].includes(fault.label) && Object.hasOwn(JOINTS, fault.joint)
          && ["current", "saved_rest", "target", "reference"].includes(fault.source) && Number.isInteger(fault.raw)
          && (fault.source !== "current" || (fault.raw >= 0 && fault.raw <= 4095))
          && Number.isInteger(fault.minimum_raw) && Number.isInteger(fault.maximum_raw)
          && fault.minimum_raw >= 0 && fault.maximum_raw <= 4095 && fault.minimum_raw < fault.maximum_raw
          && (fault.raw < fault.minimum_raw || fault.raw > fault.maximum_raw)) return fault;
      value = value.cause;
    }
  }
  const key = fault => JSON.stringify([fault.label, fault.source, fault.joint, fault.minimum_raw, fault.maximum_raw]);
  function queue(value) {
    const fault = faultFrom(value);
    if (!fault || fault.source === "target") return;
    const identity = key(fault);
    if (pending && key(pending) === identity) { pending = fault; return; }
    if (seen.has(identity) || pending) return;
    seen.add(identity); pending = fault;
    clearTimeout(timer); timer = setTimeout(drain, 0);
  }
  async function drain() {
    if (!pending || showing) return;
    if (!canPrompt()) { timer = setTimeout(drain, 100); return; }
    const fault = pending; pending = undefined; showing = true;
    const measured = fault.source === "current";
    const reference = fault.source === "reference";
    const detail = `Arm ${fault.label} · ${JOINTS[fault.joint]}: ${fault.raw} ticks; allowed ${fault.minimum_raw}–${fault.maximum_raw} ticks.`;
    const units = [fault.actual, fault.minimum, fault.maximum].every(Number.isFinite)
      ? ` ${measured ? "Measured" : reference ? "Open-pose reference" : "Saved rest"} value ${fault.actual.toFixed(2)}${fault.unit}; allowed ${fault.minimum.toFixed(2)}–${fault.maximum.toFixed(2)}${fault.unit}.` : "";
    const message = measured
      ? `${detail}${units}\nA measured joint is outside its calibrated range. Movement is blocked. Review calibration before continuing; support and disconnect connected arms in Robot before starting calibration. This will only open Calibration, without moving or disconnecting the arm.`
      : reference ? `${detail}${units}\nThe default open-pose reference is outside this arm’s calibration. This does not show that its measured position is out of range. Review calibration before reaching open pose. This only opens Calibration; it does not start calibration, move the arm, or expand limits.`
      : `${detail}${units}\nThe saved rest is outside the current calibration. This does not show that the physical arm is out of range. Review the saved pose and calibration before reconnecting; once connected, capture a new supported rest if needed. The existing rest is preserved.`;
    try {
      const calibration = measured || reference;
      const title = measured ? "Joint outside calibration" : reference ? "Open-pose reference outside calibration" : "Saved rest outside calibration";
      if (await confirm(message, calibration ? "Review calibration" : "Review rest", undefined, "Not now", title)) {
        navigate(fault.label, calibration ? "calibration" : "hardware");
      }
    } finally {
      showing = false;
      if (pending) timer = setTimeout(drain, 0);
    }
  }
  function corrected(label, source = "current") {
    for (const identity of [...seen]) {
      const parts = JSON.parse(identity);
      if (parts[0] === label && parts[1] === source) seen.delete(identity);
    }
    if (pending?.label === label && pending.source === source) pending = undefined;
  }
  return {
    error: queue,
    retry(label) {
      for (const source of ["current", "saved_rest", "reference"]) corrected(label, source);
      if (pending?.label === label) pending = undefined;
    },
    result(action, value) {
      const arms = value?.arms ? Object.values(value.arms) : value?.arm ? [value.arm] : value?.label && value?.pose ? [value] : [];
      const fresh = ["read-pose", "read-poses", "save-rest", "connect"].includes(action) || (action === "telemetry" && value.live === true);
      for (const arm of arms) {
        if (arm.range_fault) queue(arm);
        else if (fresh && Object.hasOwn(arm, "range_fault") && arm.range_fault === null) corrected(arm.label);
      }
      if (action === "midpoint-reference" && value?.label && value.range_fault === null) corrected(value.label);
      if (action === "verification-run" || action === "open-pose-run") {
        if (value?.report?.range_fault) queue({range_fault: value.report.range_fault});
        for (const step of value?.report?.steps ?? []) if (step.snapshot?.range_fault) queue(step.snapshot);
      }
    },
  };
}
