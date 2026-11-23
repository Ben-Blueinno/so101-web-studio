"use strict";

// Guided SO-101 calibration places the captured posture at encoder tick 2047.
// This checks that captured reference, not physical alignment or collision safety.
const MIDPOINT_JOINTS = Object.freeze(["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]);
function checkMidpointReference(raw, calibration) {
  const joints = {}, unreached = [];
  for (const joint of MIDPOINT_JOINTS) {
    const {range_min: low, range_max: high} = calibration?.[joint] ?? {};
    if (![low, high].every(Number.isInteger) || low < 0 || high > 4095 || low >= high || low > 2047 || high < 2047) {
      throw new Error(`${joint}: captured midpoint is outside the calibration range.`);
    }
    const actual = raw?.[joint];
    if (!Number.isInteger(actual) || actual < 0 || actual > 4095) throw new Error(`${joint}: position readback is unavailable.`);
    const error_percent = (actual - 2047) * 100 / (high - low);
    const reached = Math.abs(actual - 2047) <= (high - low) * .005;
    joints[joint] = {actual_raw: actual, target_raw: 2047, error_percent, tolerance_percent: .5, reached};
    if (!reached) unreached.push(joint);
  }
  return {joints, unreached, matched: !unreached.length};
}

function midpointReferenceModel(raw, calibration, directions) {
  checkMidpointReference(raw, calibration);
  return Object.fromEntries(MIDPOINT_JOINTS.map(joint => {
    const sign = directions?.[joint];
    if (sign !== 1 && sign !== -1) throw new Error(`${joint}: model direction is unverified.`);
    const delta = sign * (raw[joint] - 2047);
    return [joint, joint === "gripper"
      ? Math.max(0, Math.min(100, 50 + delta * 100 / (calibration[joint].range_max - calibration[joint].range_min)))
      : -(SO101_ROUTE_SETTINGS.home[joint] ?? 0) * 180 / Math.PI + delta * 360 / 4095];
  }));
}
