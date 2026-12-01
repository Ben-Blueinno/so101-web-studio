"use strict";

// LeRobot's SO-follower homing diagram: upright upper arm, level forearm.
// The viewer adds a route HOME offset; cancelling it renders URDF zero.
// This reference is independent of unverified encoder/calibration values.
function manualMidpointPose() {
  const home = SO101_ROUTE_SETTINGS.home;
  return Object.fromEntries(["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"].map(joint => [joint,
    joint === "gripper" ? 50 : -(home[joint] ?? 0) * 180 / Math.PI]));
}

function createManualPoseGuide(get, prefix) {
  const root = get(prefix), canvas = get(prefix + "-canvas");
  let draw;
  return {show(kind, pose) {
    root.hidden = !kind;
    if (!kind) return;
    const measured = kind === "support" && pose;
    get(prefix + "-title").textContent = kind === "open-target" ? "Open-pose reference" : kind === "range" ? "Range capture · starting posture" : kind === "midpoint" ? "Midpoint reference · place by hand"
      : kind === "support" ? "Support the current pose" : "Open rest reference · choose a clear pose";
    get(prefix + "-description").textContent = kind === "open-target"
      ? "Illustrated calibration midpoint. Only joints outside the ±0.5% band will move along the previewed path after confirmation; the other joints hold position. Keep hands and supports outside that path. This does not replace the saved rest pose."
      : measured
      ? "Keep the arm in its current pose while supporting it. This is the last measured pose; no movement is commanded by this guide."
      : kind === "support" ? "Pose readback unavailable. Support the actual arm where it is; do not reposition it until torque is confirmed off. The image is illustrative only, not a target or movement command."
      : kind === "range" ? "Starting reference, not live feedback. With torque off, support the arm and gently sweep shoulder pan, shoulder lift, elbow flex, wrist flex and gripper through their usable travel, one at a time. Skip wrist roll. Keep clear of the bench and do not force a stop; return to a supported posture before saving."
      : "Reference only, not measured feedback or a movement command. Keep the upper arm upright and the forearm level, pointing away from the base; align the wrist and open the gripper halfway. With torque off, support the arm and gently position each joint near mid-travel. Do not force a joint or copy an angle from an old calibration. Keep the forearm and gripper clear of the bench and supports.";
    try {
      canvas.hidden = false;
      draw ??= createViewer(canvas, SO101_MODEL, null);
      draw(measured ? pose : manualMidpointPose());
    } catch {
      canvas.hidden = true;
      // Text instructions remain usable when WebGL is unavailable.
    }
  }};
}
