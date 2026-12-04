"use strict";

function createTorqueReleaseUI({label, buttons, statuses, api, confirm, setBusy, onArm, onReleaseStart, onError}) {
  let locked = false, connected = false, active = false, stateNotice = false;
  function controls() {
    for (const button of buttons) button.disabled = locked || !connected || active;
  }
  function message(text) {
    for (const status of statuses) { status.hidden = false; status.textContent = text; }
  }
  async function release() {
    if (active || locked || !connected) return;
    stateNotice = false;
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
      stateNotice = true;
      message(`All six motor holding torques are verified off. Keep Arm ${label} supported.${arm.pose_read_error ? " Pose readback unavailable: " + arm.pose_read_error : ""}`);
    } catch (error) {
      if (error.arm) onArm(error.arm);
      stateNotice = true;
      message(`Torque release not verified · ${error.message} Keep Arm ${label} supported; torque state may be unknown.`);
      onError?.(statuses[0].textContent);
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
      stateNotice = false;
      for (const status of statuses) status.hidden = true;
    } else if (stateNotice && arm) {
      const verifiedOff = arm.torque_released === true && arm.torque_state === "off" && !arm.hold_unverified;
      const verifiedOn = arm.holding === true && arm.torque_state === "on" && !arm.hold_unverified;
      if (verifiedOn) {
        stateNotice = false;
        for (const status of statuses) status.hidden = true;
      } else if (verifiedOff) {
        message(`All six motor holding torques are verified off. Keep Arm ${label} supported.${arm.pose_read_error ? " Pose readback unavailable: " + arm.pose_read_error : ""}`);
      } else if (arm.torque_state === "on") {
        message(`All six motor torque registers read on. Position hold is not verified. Keep Arm ${label} supported.`);
      } else if (!statuses[0]?.textContent?.includes("Torque release not verified")) {
        message(`Torque state is unknown. Keep Arm ${label} supported.`);
      }
    }
  }};
}
