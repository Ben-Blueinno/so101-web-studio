"use strict";

// Only this connection's review is transient. Calibration, profiles and rest belong to hostedArm.
function createSetupSession() {
  let identity;
  return {
    stage: "connect", connected: false, accepted: false, message: "", reconnect: false,
    observe(connected, profile, calibration) {
      const key = JSON.stringify([profile, calibration]);
      const changed = connected !== this.connected || (connected && identity !== key);
      if (changed) {
        this.accepted = false;
        this.reconnect = false;
        this.message = "";
        if (this.stage !== "program" && (connected || this.stage !== "calibrate")) this.stage = connected ? "calibrate" : "connect";
      } else if (!connected && identity !== undefined && identity !== key) {
        this.reconnect = false;
      }
      this.connected = connected;
      identity = key;
      return changed;
    },
    accept() {
      if (!this.connected) return;
      this.accepted = true;
      this.stage = "prepare";
      this.message = "";
    },
    failedConnection(error) {
      this.message = error.message;
      this.stage = /needs calibration|calibration differs from the selected copy/i.test(error.message) ? "calibrate" : "connect";
    },
  };
}

function setupNextAction(stage, session, verification) {
  const result = (action, label) => ({action, label});
  if (stage === "connect") return session.connected ? result("calibrate", "Review calibration") : result("connect-usb", "Connect USB");
  if (stage === "calibrate") {
    if (session.connected) return result("accept", "Use current calibration");
    return session.reconnect ? result("connect-usb", "Reconnect and read arm") : result("cal-start", "Calibrate new arm");
  }
  if (stage === "program") return result("program", "Program");
  if (!session.connected) return result("connect", "Connect arm");
  if (!session.accepted) return result("calibrate", "Review calibration");
  const {next, reviewed, completed} = verification;
  const ready = next === "name" || next === "preview";
  if (stage === "prepare" && ready) return result("test", "Continue to Test");
  if (stage === "test") {
    if (!ready) return result("prepare", "Review preparation");
    if (reviewed) return result("run", "Confirm and run test");
    if (completed) return result("program", "Continue to Program");
  }
  const labels = {reach:"Preview open-pose route", hold:"Hold current pose", "save-rest":"Save reached pose as rest",
    rest:"Review return to rest", tuning:"Review motor tuning", name:"Name this arm", preview:"Preview joint checks"};
  return result("verify-next", labels[next] ?? "Read arm setup");
}
