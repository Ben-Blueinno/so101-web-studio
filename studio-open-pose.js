"use strict";

function createOpenPoseUI({label, get, api, setBusy, render, onArm = () => {}, onRunStart = () => {}, onResult = () => {}, confirm = confirmAction}) {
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
  const clearance = get("open-pose-clearance");
  const mm = metres => Number.isFinite(metres) ? (metres * 1000).toFixed(1) + " mm" : "unavailable";
  const linkName = name => name?.replace(/_so101_v1|_link$/g, "").replace(/_/g, " ");
  let route;
  function routeSummary(prepared) {
    const closest = linkName(prepared.closest_link ?? prepared.bench?.closest_link);
    const suffix = closest ? " · closest buffered link " + closest : "";
    if (prepared.recovery_label) return [
      "Recovery under supervision · nominal starting clearance " + mm(prepared.nominal_initial_clearance_m) + ".",
      "Full-buffer diagnostic across the route " + mm(prepared.minimum_clearance_m) + suffix + ". Recovery lacks the required 10 mm full-buffer clearance.",
      "Ordinary segment conservative minimum " + mm(prepared.ordinary_minimum_m) + ".",
    ].join(" ");
    return "Ordinary route · conservative minimum " + mm(prepared.ordinary_minimum_m) + suffix + ".";
  }
  function showClearance(bench, step, measured = false) {
    const bounds = step?.bounds;
    const recovery = step?.kind === "lift_away" || (!step && route?.recovery_label && phase !== "running");
    const link = measured ? bench?.closest_link : (bounds?.full_envelope ?? bounds)?.closest_link ?? bench?.closest_link;
    const value = measured || !bounds ? recovery ? bench?.nominal_clearance_m : bench?.conservative_clearance_m
      : recovery ? bounds.nominal_minimum_m : bounds.minimum_m;
    const basis = recovery ? "Recovery under supervision · nominal" : "Ordinary full-buffer";
    clearance.hidden = false;
    clearance.textContent = [basis + (measured ? " current " : " clearance ") + mm(value),
      recovery && "nominal start " + mm(route?.nominal_initial_clearance_m),
      Number.isFinite(route?.ordinary_minimum_m) && "ordinary route minimum " + mm(route.ordinary_minimum_m),
      link && "closest buffered link " + linkName(link)].filter(Boolean).join(" · ");
    return link;
  }
  function showRecord(prepared, report, bench) {
    const targets = prepared.plan.targets_raw;
    const final = report?.final_pose;
    const errorTicks = final && targets && Object.fromEntries(Object.keys(targets).map(joint => [joint, final[joint] - targets[joint]]));
    get("verification-feedback").textContent = JSON.stringify({
      operation:"Reach open pose", outcome:report?.outcome ?? prepared.plan.outcome, model_match:bench?.model_match,
      contract:prepared.contract, nominal_initial_clearance_m:prepared.nominal_initial_clearance_m,
      full_buffer_minimum_m:prepared.minimum_clearance_m, ordinary_minimum_m:prepared.ordinary_minimum_m,
      registration:prepared.registration, start_raw:prepared.plan.start_raw, targets_raw:targets,
      final_raw:final, error_ticks:errorTicks, final_read_error:report?.final_read_error,
      motion_failure:report?.final_snapshot?.motion_failure, error:report?.error,
    }, null, 2);
  }
  function show(value) {
    const step = value.warning?.joint ? value.warning : value.progress?.step;
    const report = value.already_reached || value.running ? undefined : value.report;
    const failed = report?.outcome === "failed" || report?.outcome === "stopped";
    const completed = value.progress?.completed ?? report?.steps?.filter(s => s.outcome === "completed").length ?? 0;
    const checkedStep = step ?? ((value.running || failed) ? route?.plan.steps[completed] : undefined);
    const activeJoint = step?.joint ?? (failed && report.final_snapshot?.motion_failure ? checkedStep?.joint : undefined);
    const closestLink = showClearance(value.bench, checkedStep, true);
    if (value.model_pose) render(value.model_pose, activeJoint || closestLink ? {joint:activeJoint, closestLink, mode: "physical"} : undefined);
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
    phase = "preparing"; cancelled = false; token = undefined; route = undefined; clearance.hidden = true;
    status.hidden = false; status.textContent = "Preparing a read-only preview of the path to open pose…";
    controls(); setBusy(true);
    try {
      const prepared = await api("open-pose-prepare");
      token = prepared.token ?? prepared.review_token;
      if (cancelled) { await cancelOffer(); return; }
      if (prepared.plan.outcome !== "checked") {
        if (prepared.model_poses?.[0]) render(prepared.model_poses[0], {closestLink:prepared.bench?.closest_link});
        showRecord(prepared, undefined, prepared.bench);
        status.textContent = "No checked route · " + (prepared.plan.reason ?? "unknown planner outcome");
        clearance.hidden = false;
        clearance.textContent = "Measured start · nominal model clearance " + mm(prepared.bench?.nominal_clearance_m)
          + " · closest buffered link " + (linkName(prepared.bench?.closest_link) ?? "unavailable");
        onResult(false);
        return;
      }
      route = prepared;
      showRecord(prepared, undefined, prepared.bench);
      if (!Array.isArray(prepared.model_poses) || prepared.model_poses.length !== prepared.plan.steps.length + 1) {
        throw new Error("The open-pose preview is incomplete. Prepare it again before moving.");
      }
      if (prepared.already_reached && !token && !prepared.requires_model_match) {
        if (prepared.model_poses[0]) render(prepared.model_poses[0]);
        status.textContent = "All six joints already match the open reference within ±0.5% of calibrated travel. No movement or torque change was requested.";
        showClearance(prepared.bench);
        onResult(true);
        return;
      }
      if (!token) throw new Error("The checked preview has no review token. Prepare it again.");
      phase = "previewing";
      for (let index = 0; index < prepared.model_poses.length; index++) {
        if (cancelled) { await cancelOffer(); return; }
        const step = prepared.plan.steps[index - 1];
        const closestLink = showClearance(prepared.bench, step);
        render(prepared.model_poses[index], {joint:step?.joint, mode:"simulation", closestLink});
        status.textContent = `Preview only · ${index}/${prepared.plan.total_count} moves${step ? " · " + JOINTS[step.joint] : " · current pose"}`;
        await new Promise(resolve => setTimeout(resolve, 80));
      }
      if (cancelled) { await cancelOffer(); return; }
      await api("open-pose-previewed", {token});
      if (cancelled) { await cancelOffer(); return; }
      phase = "confirming";
      const actual = prepared.model_poses[0];
      render(actual, {closestLink:prepared.bench?.closest_link});
      showClearance(prepared.bench);
      const readOnly = prepared.already_reached;
      const summary = routeSummary(prepared);
      const prompt = readOnly
        ? "All six joints already match the midpoint. This review reads the encoders without changing goals or torque."
        : `Review all ${prepared.plan.total_count} checked moves on Arm ${label}, including any temporary detours. Confirming enables holding torque if needed. After holding is verified, clear hands and supports during the 5-second countdown. Each movement has a 1-second warning. Watch the arm and keep Stop within reach.`;
      const recovery = prepared.recovery_label
        ? " Supervised lift-away checks the nominal path only, up to 1° or 1 gripper percentage point per command. Feedback can detect a deviation after it happens." : "";
      const match = prepared.requires_model_match
        ? " Compare this measured starting pose, including the jaw opening, with the physical arm. Check that the base sits flat on the fixed tabletop shown. Cancel if anything differs." : "";
      const title = readOnly ? "Model matches · Finish review" : prepared.requires_model_match ? "Model matches · Run route" : "Run checked route";
      const approved = await confirm([prompt, summary + recovery, match.trim()].filter(Boolean).join("\n"), title, {kind:"measured",pose:actual});
      if (!approved || cancelled) {
        await cancelOffer();
        status.textContent = "Open-pose movement cancelled. No movement was started.";
        return;
      }
      const reviewed = token; token = undefined;
      phase = "running";
      status.textContent = "Enabling holding torque if needed · watch the arm and keep clear.";
      if (!readOnly) onRunStart();
      pollTimer = setTimeout(poll, 200);
      if (readOnly) status.textContent = "Checking measured pose and registration…";
      const value = await api("open-pose-run", {token:reviewed, confirmed:true,
        profile_fingerprint:prepared.profile_fingerprint, model_match_confirmed:prepared.requires_model_match === true});
      show(value);
      if (value.already_reached) {
        showRecord(prepared, undefined, value.bench);
        status.textContent = "Measured open pose and model match confirmed. No movement or torque change was requested.";
        onResult(true);
        return;
      }
      const report = value.report;
      showRecord(prepared, report, value.bench);
      onResult(report?.outcome === "completed");
      status.textContent = report?.outcome === "completed"
        ? "Open pose reached and verified."
        : `Open-pose movement ${report?.outcome ?? "ended"}${report?.error ? " · " + report.error : " · review the measured feedback before continuing."}`;
    } catch (error) {
      onResult(false);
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
      if (!isConnected && connected && !active()) { status.hidden = true; clearance.hidden = true; route = undefined; }
      locked = isLocked; connected = isConnected;
      if (!connected && active()) void stopOperation("Connection changed · stopping the open-pose operation.");
      controls();
    },
    invalidate() { if (active()) void stopOperation("Settings or program changed · preview open pose again."); },
  };
}
