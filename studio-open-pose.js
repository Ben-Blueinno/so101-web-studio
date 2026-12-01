"use strict";

function createOpenPoseUI({label, get, api, setBusy, render, onArm = () => {}, onRunStart = () => {}, confirm = confirmAction}) {
  const button = get("reach-open-pose"), stop = get("open-pose-stop"), status = get("open-pose-status");
  button.setAttribute("aria-label", `Reach open pose on arm ${label}`);
  stop.setAttribute("aria-label", `Stop reaching open pose on arm ${label}`);
  let phase, token, cancelled = false, pollTimer, locked = false, connected = false, operation = 0;
  const active = () => Boolean(phase);
  function controls() {
    button.disabled = active() || locked || !connected;
    stop.hidden = !active();
    stop.disabled = !active() || cancelled;
  }
  function show(value) {
    const step = value.warning?.joint ? value.warning : value.progress?.step;
    if (value.model_pose) render(value.model_pose, step ? {joint: step.joint, mode: "physical"} : undefined);
    if (value.arm) onArm(value.arm);
    if (phase !== "running") return;
    if (cancelled) status.textContent = "Stop requested · waiting for measured feedback.";
    else if (value.warning?.holding && !value.warning.joint) {
      const seconds = Number.isFinite(value.warning.deadline_ms) ? Math.max(0, Math.ceil((value.warning.deadline_ms - Date.now()) / 1000)) : undefined;
      status.textContent = seconds === 0 ? "Holding verified · checking live feedback before the first movement."
        : `Holding verified · ${seconds === undefined ? "5-second countdown" : "first movement in " + seconds + " seconds"}. Keep hands and supports clear; Stop remains available.`;
    } else if (value.warning?.joint && value.phase !== "moving") {
      const seconds = Number.isFinite(value.warning.deadline_ms) ? Math.max(0, Math.ceil((value.warning.deadline_ms - Date.now()) / 1000))
        : Number.isFinite(value.warning.remaining_ms) ? Math.max(0, Math.ceil(value.warning.remaining_ms / 1000)) : undefined;
      const first = value.warning.delay_ms >= 5000;
      const warning = seconds === 0 ? "Checking live feedback before movement" : seconds !== undefined ? `moving in ${seconds} seconds` : first ? "5-second first-move warning" : "1-second movement warning";
      status.textContent = `${value.arm?.holding || value.warning.holding ? "Holding verified · " : ""}${warning} · ${JOINTS[step.joint]} → ${step.target.toFixed(2)}${step.joint === "gripper" ? "%" : "°"} · raw ${step.raw_target}`;
    } else {
      const measured = step && value.arm?.pose?.[step.joint + ".pos"];
      const detail = Number.isFinite(measured) ? ` · ${JOINTS[step.joint]} ${measured.toFixed(2)}${step.joint === "gripper" ? "%" : "°"} · error ${Math.abs(step.target - measured).toFixed(2)}` : "";
      status.textContent = `Reaching open pose · ${value.progress?.completed ?? 0}/${value.progress?.total ?? "?"} verified moves${detail}`;
    }
  }
  async function poll() {
    const current = operation;
    try {
      const value = await api("open-pose-status");
      if (current === operation && phase === "running") show(value);
    } catch (error) { if (current === operation && phase === "running") status.textContent = `Feedback unavailable · ${error.message}`; }
    if (current === operation && phase === "running") pollTimer = setTimeout(poll, 200);
  }
  async function cancelOffer() {
    const offered = token; token = undefined;
    await api("open-pose-cancel", offered ? {token: offered} : {});
  }
  async function stopOperation(message = "Stop requested · waiting for measured feedback.") {
    if (!active()) return;
    cancelled = true;
    status.textContent = message;
    controls();
    try {
      await api("stop");
      if (phase !== "running") await cancelOffer();
    } catch (error) { status.textContent = `Stop requested · ${error.message}`; }
  }
  stop.onclick = () => stopOperation();
  button.onclick = async () => {
    if (active() || locked || !connected) return;
    operation++;
    phase = "preparing"; cancelled = false; token = undefined;
    status.hidden = false; status.textContent = "Preparing a read-only preview of the path to open pose…";
    controls(); setBusy(true);
    try {
      const prepared = await api("open-pose-prepare");
      token = prepared.token;
      if (cancelled) { await cancelOffer(); return; }
      if (!Array.isArray(prepared.model_poses) || prepared.model_poses.length !== prepared.plan.steps.length + 1) {
        throw new Error("The open-pose preview is incomplete. Prepare it again before moving.");
      }
      if (prepared.already_reached) {
        if (prepared.model_poses[0]) render(prepared.model_poses[0]);
        status.textContent = "All six joints already match the open reference within ±0.5% of calibrated travel. No movement or torque change was requested.";
        return;
      }
      phase = "previewing";
      for (let index = 0; index < prepared.model_poses.length; index++) {
        if (cancelled) { await cancelOffer(); return; }
        const step = prepared.plan.steps[index - 1];
        render(prepared.model_poses[index], step ? {joint: step.joint, mode: "simulation"} : undefined);
        status.textContent = `Preview only · ${index}/${prepared.plan.total_count} moves${step ? " · " + JOINTS[step.joint] : " · current pose"}`;
        await new Promise(resolve => setTimeout(resolve, 80));
      }
      if (cancelled) { await cancelOffer(); return; }
      await api("open-pose-previewed", {token});
      if (cancelled) { await cancelOffer(); return; }
      phase = "confirming";
      const joints = [...new Set(prepared.plan.steps.map(step => step.joint))].map(joint => JOINTS[joint]).join(", ") || "already at target";
      const message = `Reach open pose on Arm ${label}? This enables holding torque if needed, then moves the highlighted, out-of-band joints toward the captured calibration midpoint (2047 ticks). The other joints hold their current positions.\nEntire previewed path: ${prepared.plan.total_count} verified moves, one joint at a time, no more than 3° / 3 percentage points per command. Joints: ${joints}.\nAfter holding is verified, a 5-second countdown precedes the first move so hands and supports can leave the movement path. Later moves have a 1-second warning. Keep the arm secured and watch feedback; Stop remains available. No calibration, gains or saved rest will change.`;
      const approved = await confirm(message, "Reach open pose", {kind: "open-target"});
      if (!approved || cancelled) {
        await cancelOffer();
        status.textContent = "Open-pose movement cancelled. No movement was started.";
        return;
      }
      const reviewed = token; token = undefined;
      phase = "running";
      status.textContent = "Enabling holding torque if needed · watch the arm and keep clear.";
      onRunStart();
      pollTimer = setTimeout(poll, 200);
      const value = await api("open-pose-run", {token: reviewed, confirmed: true});
      show(value);
      const report = value.report;
      status.textContent = report?.outcome === "completed"
        ? "Open pose reached and verified. The saved rest has not changed."
        : `Open-pose movement ${report?.outcome ?? "ended"}${report?.error ? " · " + report.error : " · review the measured feedback before continuing."}`;
    } catch (error) {
      status.textContent = error.message;
      if (token) { try { await cancelOffer(); } catch {} }
    } finally {
      clearTimeout(pollTimer);
      phase = undefined; token = undefined;
      controls(); setBusy(false);
    }
  };
  return {
    active,
    sync(isLocked, isConnected) {
      locked = isLocked; connected = isConnected;
      if (!connected && active()) void stopOperation("Connection changed · stopping the open-pose operation.");
      controls();
    },
    invalidate() { if (active()) void stopOperation("Settings or program changed · preview open pose again."); },
  };
}
