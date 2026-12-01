"use strict";

function createTorqueReleaseUI({label, buttons, statuses, api, confirm, setBusy, onArm, onReleaseStart}) {
  let locked = false, connected = false, active = false, lastVerifiedOff = false;
  function controls() {
    for (const button of buttons) button.disabled = locked || !connected || active;
  }
  function message(text) {
    for (const status of statuses) { status.hidden = false; status.textContent = text; }
  }
  async function release() {
    if (active || locked || !connected) return;
    lastVerifiedOff = false;
    active = true; controls(); setBusy(true);
    try {
      if (!await confirm(`Support Arm ${label} firmly before continuing. This turns off holding torque on all six motors; the arm may drop. Keep supporting it after release.`, "Release torque")) {
        message("Torque release cancelled. No changes were requested.");
        return;
      }
      onReleaseStart();
      message("Releasing holding torque · keep the arm supported…");
      const arm = await api("release-torque", {confirmed: true});
      onArm(arm);
      if (arm.torque_released !== true || arm.torque_state !== "off") {
        throw new Error("The six motor torque-off readings were not verified.");
      }
      lastVerifiedOff = true;
      message(`All six motor holding torques are verified off. Keep Arm ${label} supported.${arm.pose_read_error ? " Pose readback unavailable: " + arm.pose_read_error : ""}`);
    } catch (error) {
      if (error.arm) onArm(error.arm);
      message(`Torque release not verified · ${error.message} Keep Arm ${label} supported; torque state may be unknown.`);
    } finally {
      active = false; setBusy(false); controls();
    }
  }
  for (const button of buttons) {
    button.setAttribute("aria-label", `Release torque on arm ${label}`);
    button.onclick = release;
  }
  return {sync(isLocked, isConnected, arm) {
    locked = isLocked; connected = isConnected; controls();
    if (active) return;
    if (!connected) {
      lastVerifiedOff = false;
      for (const status of statuses) status.hidden = true;
    } else if (lastVerifiedOff && arm && (arm.torque_released !== true || arm.torque_state !== "off")) {
      lastVerifiedOff = false;
      if (arm.torque_state === "unknown" || arm.hold_unverified) message(`Torque state is unknown. Keep Arm ${label} supported.`);
      else for (const status of statuses) status.hidden = true;
    }
  }};
}
