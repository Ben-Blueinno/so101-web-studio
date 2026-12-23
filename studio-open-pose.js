"use strict";

function createOpenPoseUI({label, get, api, setBusy, render, onArm = () => {}, onRunStart = () => {}, onResult = () => {}, onAlerts = () => 0, onError, confirm = confirmAction}) {
  const button = get("reach-open-pose"), stop = get("open-pose-stop"), status = get("open-pose-status"), loading = get("open-pose-loading");
  button.setAttribute("aria-label", `Reach open pose on arm ${label}`);
  stop.setAttribute("aria-label", `Stop reaching open pose on arm ${label}`);
  let phase, token, cancelled = false, pollTimer, locked = false, connected = false, operation = 0;
  let pendingStop, stopResult, stopError = "";
  const active = () => Boolean(phase);
  function controls() {
    button.disabled = active() || locked || !connected;
    stop.hidden = !active();
    stop.disabled = !active() || cancelled;
    loading.hidden = phase !== "preparing" || cancelled;
  }
  const clearance = get("open-pose-clearance");
  const mm = metres => Number.isFinite(metres) ? (metres * 1000).toFixed(1) + " mm" : "unavailable";
  const linkName = name => name?.replace(/_so101_v1|_link$/g, "").replace(/_/g, " ");
  let route, lastPose, openPoseRecordText;
  const withViewerNotice = message => lastPose ? message : message + " Viewer may show an earlier pose; it is not live.";
  function draw(pose, highlight) {
    lastPose = pose;
    render(pose, highlight);
  }
  function clearClearance() {
    clearance.hidden = true;
    clearance.textContent = "";
  }
  function routeSummary(prepared) {
    const closest = linkName(prepared.closest_link ?? prepared.bench?.closest_link);
    const suffix = closest ? " · closest buffered link " + closest : "";
    if (prepared.recovery_label) return [
      "Recovery under supervision · nominal starting clearance " + mm(prepared.nominal_initial_clearance_m) + ".",
      "Full-buffer diagnostic across the route " + mm(prepared.minimum_clearance_m) + suffix + ". Recovery lacks the required 10 mm full-buffer clearance.",
      "Ordinary segment checked full-corridor minimum " + mm(prepared.ordinary_minimum_m) + ".",
    ].join(" ");
    return "Ordinary route · checked full-corridor minimum " + mm(prepared.ordinary_minimum_m) + suffix + ".";
  }
  function showClearance({bench, step, sample, unavailable}) {
    const bounds = step?.bounds;
    const recovery = step?.kind === "lift_away";
    const link = sample ? bench?.closest_link : unavailable ? undefined : (bounds?.full_envelope ?? bounds)?.closest_link;
    clearance.hidden = false;
    clearance.textContent = [
      unavailable,
      sample && sample + " · conservative static clearance estimate " + mm(bench?.conservative_clearance_m),
      sample && (!route || route.recovery_label) && Number.isFinite(bench?.nominal_clearance_m)
        && "nominal static estimate " + mm(bench.nominal_clearance_m),
      recovery && bounds && "Recovery under supervision · checked nominal edge minimum " + mm(bounds.nominal_minimum_m),
      step?.kind === "ordinary" && bounds && "Checked ordinary edge · full-corridor minimum " + mm(bounds.minimum_m),
      route?.plan.steps.length && Number.isFinite(route.ordinary_minimum_m)
        && "Checked ordinary route · full-corridor minimum " + mm(route.ordinary_minimum_m),
      link && (sample ? "closest buffered link in sample " : recovery ? "edge diagnostic closest buffered link " : "closest buffered link on edge ") + linkName(link),
    ].filter(Boolean).join(" · ");
    return link;
  }
  function modelLimitDiagnostics(prepared) {
    const reasons = prepared.bench?.reasons ?? [];
    const [gripLo, gripHi] = SO101_ROUTE_SETTINGS.gripperAngles;
    const jawRange = SO101_ROUTE_SETTINGS.benchJawAngles ?? SO101_ROUTE_SETTINGS.gripperAngles;
    return Object.entries(SO101_ROUTE_SETTINGS.limits).flatMap(([joint, limits]) => {
      const reason = joint + " outside registered model limits";
      const angle = prepared.model_poses?.[0]?.[joint], tracking = prepared.registration?.tracking_rad?.[joint];
      if (!reasons.includes(reason) || !prepared.plan.reason?.includes(reason) ||
          !Number.isFinite(angle) || !Number.isFinite(tracking) || tracking < 0) return [];
      const gripper = joint === "gripper";
      const reportedLimits = gripper ? jawRange.map(rad => (rad - gripLo) * 100 / (gripHi - gripLo))
        : (SO101_ROUTE_SETTINGS.benchLimits?.[joint] ?? limits);
      const uncertainty = gripper ? tracking * 100 / (gripHi - gripLo)
        : tracking * 180 / Math.PI;
      return [{joint, projected_angle:angle, limits:[...reportedLimits], uncertainty, unit:gripper ? "%" : "°"}];
    });
  }
  function showRecord(prepared, report, bench) {
    const targets = prepared.plan.targets_raw;
    const final = report?.final_pose;
    const failure = report?.final_snapshot?.motion_failure;
    const errorTicks = final && targets && Object.fromEntries(Object.keys(targets).map(joint => [joint, final[joint] - targets[joint]]));
    openPoseRecordText = JSON.stringify({
      record_status:`Snapshot from the Reach open pose ${report ? "run and its preview" : "preview"}; not live.` +
        (connected ? "" : " Historical: disconnected; previous evidence retained."),
      operation:"Reach open pose", outcome:report?.outcome ?? prepared.plan.outcome, model_match:bench?.model_match,
      contract:prepared.contract, nominal_initial_clearance_m:prepared.nominal_initial_clearance_m,
      full_buffer_minimum_m:prepared.minimum_clearance_m, ordinary_minimum_m:prepared.ordinary_minimum_m,
      registration:prepared.registration, start_raw:prepared.plan.start_raw, targets_raw:targets,
      model_limit_diagnostics:modelLimitDiagnostics(prepared),
      final_raw:final, final_read_at:report?.final_read_at, error_ticks:errorTicks, final_read_error:report?.final_read_error,
      fault_clearance:failure?.measurement_source === "incomplete_scan" ? "Unavailable for the incomplete encoder scan." : undefined,
      motion_failure:failure, error:report?.error,
    }, null, 2);
    get("verification-feedback").textContent = openPoseRecordText;
  }
  function markRecordHistorical(reason) {
    const feedback = get("verification-feedback");
    if (!openPoseRecordText || feedback.textContent !== openPoseRecordText) return;
    const record = JSON.parse(openPoseRecordText);
    record.record_status = record.record_status.split(" Historical:")[0] + " Historical: " + reason + "; previous evidence retained.";
    feedback.textContent = openPoseRecordText = JSON.stringify(record, null, 2);
  }
  function show(value) {
    const step = value.warning?.joint ? value.warning : value.progress?.step;
    const report = value.already_reached || value.running ? undefined : value.report;
    const failed = report?.outcome === "failed" || report?.outcome === "stopped";
    const completed = value.progress?.completed ?? report?.steps?.filter(s => s.outcome === "completed").length ?? 0;
    const checkedStep = step ?? ((value.running || failed) ? route?.plan.steps[completed] : undefined);
    const failure = report?.final_snapshot?.motion_failure;
    const failedHold = failure?.phase === "holding" || failure?.phase === "holding_countdown";
    const activeJoint = step?.joint ?? (failed && failure && !failedHold ? checkedStep?.joint : undefined);
    const finalUnavailable = report?.final_pose === null || report?.final_read_error;
    const lastSampleLabel = value.arm?.pose_source === "last_complete_scan" ? "Last complete pose before the interrupted scan" : "Last reported encoder sample";
    const closestLink = finalUnavailable
      ? showClearance({unavailable:"Final clearance unavailable · final encoder read failed. Viewer may show earlier feedback."})
      : showClearance({
        bench:value.bench, step:value.running ? step : undefined,
        sample:value.already_reached ? "Read-only measured sample" : report?.final_pose ? "Final measured sample" : lastSampleLabel,
      });
    if (value.model_pose || lastPose) draw(value.model_pose ?? lastPose,
      activeJoint || closestLink ? {joint:activeJoint, closestLink, mode:"physical"} : undefined);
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
    } catch (error) {
      if (current === operation && phase === "running") {
        status.textContent = `Feedback unavailable · ${error.message}`;
        showClearance({unavailable:"Clearance sample unavailable · viewer shows earlier feedback."});
        if (lastPose) draw(lastPose);
      }
    }
    if (current === operation && phase === "running") pollTimer = setTimeout(poll, 200);
  }
  async function cancelOffer() {
    const offered = token; token = undefined;
    await api("open-pose-cancel", offered ? {token: offered} : {});
  }
  function stopOperation(message) {
    if (!active()) return;
    cancelled = true;
    status.textContent = withViewerNotice(message ?? (phase === "running" ? "Stop requested · waiting for measured feedback." : "Stopping the open-pose preview…"));
    if (phase === "previewing" && route?.model_poses?.[0]) {
      const closestLink = showClearance({bench:route.bench, sample:"Measured start before preview (not live)"});
      draw(route.model_poses[0], {closestLink});
    }
    controls();
    pendingStop = api("stop").then(async res => {
      stopResult = res;
      stopError = "";
      if (phase !== "running") await cancelOffer();
      return true;
    }).catch(error => {
      stopError = "Stop requested · " + error.message;
      status.textContent = withViewerNotice(stopError);
      onError?.(status.textContent);
      return false;
    });
    return pendingStop;
  }
  stop.onclick = () => stopOperation();
  button.onclick = async () => {
    if (active() || locked || !connected) return;
    markRecordHistorical("a new read was requested");
    operation++;
    onResult(false);
    phase = "preparing"; cancelled = false; pendingStop = undefined; stopResult = undefined; stopError = ""; token = undefined; route = lastPose = undefined; clearClearance();
    let runSettledArm = false;
    status.hidden = false; status.textContent = "";
    controls(); setBusy(true);
    status.textContent = withViewerNotice("Reading the arm and planning a read-only open-pose preview…");
    try {
      const prepared = await api("open-pose-prepare");
      phase = "previewing"; controls();
      token = prepared.token ?? prepared.review_token;
      if (cancelled) { await cancelOffer(); return; }
      if (prepared.plan.outcome !== "checked") {
        const closestLink = showClearance({bench:prepared.bench, sample:"Measured start"});
        if (prepared.model_poses?.[0]) draw(prepared.model_poses[0], {closestLink});
        showRecord(prepared, undefined, prepared.bench);
        const diagnostics = modelLimitDiagnostics(prepared);
        const details = diagnostics.map(({joint, projected_angle, limits, uncertainty, unit}) => joint === "gripper"
          ? `${JOINTS[joint]}: projected model jaw aperture ${projected_angle.toFixed(2)}%, model aperture range ${limits[0].toFixed(2)} to ${limits[1].toFixed(2)}%, with ±${uncertainty.toFixed(2)} percentage points uncertainty applied (values rounded). This is different from the calibration-based controller percent.`
          : `${JOINTS[joint] ?? joint}: projected starting angle ${projected_angle.toFixed(2)}${unit}, model range ${limits[0].toFixed(2)} to ${limits[1].toFixed(2)}${unit}, with ±${uncertainty.toFixed(2)}${unit} uncertainty applied (values rounded).`).join(" ");
        status.textContent = withViewerNotice("No checked route · " + (prepared.plan.reason ?? "unknown planner outcome") +
          (details ? " " + details + " Preview is blocked. Check calibration, direction and model mapping against the physical arm." +
            (prepared.bench?.model_match !== "confirmed" ? " Physical model match is unverified." : "") : ""));
        onError?.(status.textContent);
        onResult(false);
        return;
      }
      route = prepared;
      showRecord(prepared, undefined, prepared.bench);
      if (!Array.isArray(prepared.model_poses) || prepared.model_poses.length !== prepared.plan.steps.length + 1) {
        throw new Error("The open-pose preview is incomplete. Prepare it again before moving.");
      }
      if (prepared.already_reached && !token && !prepared.requires_model_match) {
        const closestLink = showClearance({bench:prepared.bench, sample:"Read-only measured sample"});
        if (prepared.model_poses[0]) draw(prepared.model_poses[0], {closestLink});
        status.textContent = "Read-only check found all six joints already within ±0.5% of the open reference. It requested no movement or torque change.";
        onResult(true);
        return;
      }
      if (!token) throw new Error("The checked preview has no review token. Prepare it again.");
      for (let index = 0; index < prepared.model_poses.length; index++) {
        if (cancelled) { await cancelOffer(); return; }
        const step = prepared.plan.steps[index - 1];
        const closestLink = step ? showClearance({step}) : showClearance({bench:prepared.bench, sample:"Measured start"});
        draw(prepared.model_poses[index], {joint:step?.joint, mode:"simulation", closestLink});
        if (cancelled) { await cancelOffer(); return; }
        status.textContent = `Preview only · ${index}/${prepared.plan.total_count} moves${step ? " · " + JOINTS[step.joint] : " · current pose"}`;
        await new Promise(resolve => setTimeout(resolve, 80));
      }
      if (cancelled) { await cancelOffer(); return; }
      await api("open-pose-previewed", {token});
      if (cancelled) { await cancelOffer(); return; }
      phase = "confirming";
      const actual = prepared.model_poses[0];
      const closestLink = showClearance({bench:prepared.bench, sample:"Measured start"});
      draw(actual, {closestLink});
      const readOnly = prepared.already_reached;
      const summary = readOnly ? "" : routeSummary(prepared);
      const prompt = readOnly
        ? "All six joints already match the midpoint. This review reads the encoders without changing goals or torque."
        : `Review all ${prepared.plan.total_count} checked moves on Arm ${label}, including any temporary detours. Confirming enables holding torque if needed. After holding is verified, clear hands and supports during the 5-second countdown. Consecutive same-joint, same-direction ordinary moves run continuously after the initial 1-second warning; joint switches, reversals, and recovery steps each pause for 1 second. Watch the arm and keep Stop within reach.`;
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
      if (value?.arm) runSettledArm = true;
      const shownAlerts = onAlerts(value?.alerts, value?.arm ? {[label]: value.arm} : undefined) ?? 0;
      if (value.already_reached) {
        showRecord(prepared, undefined, value.bench);
        status.textContent = "Read-only review confirmed the measured open pose and model match. It requested no movement or torque change.";
        onResult(true);
        return;
      }
      const report = value.report;
      showRecord(prepared, report, value.bench);
      onResult(report?.outcome === "completed");
      status.textContent = report?.outcome === "completed"
        ? "Open pose reached and verified."
        : `Open-pose movement ${report?.outcome ?? "ended"}${report?.error ? " · " + report.error : " · review the measured feedback before continuing."}`;
      if (report?.outcome === "failed" && !shownAlerts) onError?.(status.textContent);
    } catch (error) {
      onResult(false);
      status.textContent = withViewerNotice(error.message);
      if (!cancelled) onError?.(status.textContent);
      if (cancelled && phase !== "running" && !stopError) stopError = error.message;
      if (phase === "running") {
        showClearance({unavailable:"Final clearance unavailable · viewer may show earlier feedback."});
        if (lastPose) draw(lastPose);
      }
      if (token) { try { await cancelOffer(); } catch {} }
    } finally {
      clearTimeout(pollTimer);
      await pendingStop;
      if (stopResult?.arms?.[label] && (!runSettledArm || stopResult.drained === true)) onArm(stopResult.arms[label]);
      if (stopResult) onAlerts(stopResult.alerts, stopResult.arms);
      if (cancelled && phase !== "running")
        status.textContent = withViewerNotice((stopError ? stopError + " " : "") + "Open-pose preview stopped. Preview again before moving.");
      else if (stopError) status.textContent = stopError + " " + status.textContent;
      phase = undefined; token = undefined;
      controls(); setBusy(false);
    }
  };
  return {
    active, clearClearance,
    sync(isLocked, isConnected) {
      if (!isConnected && connected) markRecordHistorical("disconnected");
      if (!isConnected && connected && !active()) { status.hidden = true; clearClearance(); route = lastPose = undefined; }
      locked = isLocked; connected = isConnected;
      if (!connected && active()) void stopOperation("Connection changed · stopping the open-pose operation.");
      controls();
    },
    invalidate() { if (active()) void stopOperation("Settings or program changed · preview open pose again."); },
  };
}
