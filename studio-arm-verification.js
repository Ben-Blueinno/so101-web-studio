"use strict";

function createArmVerificationUI({label, get, api, setBusy, setOpenPoseBusy = setBusy, onArm, onOpenPoseRunStart, onChange = () => {}, onAlerts = () => 0, onError, navigate, prepare}) {
  const status = get("verification-status"), rows = new Map();
  let token, report, running = false, cancelled = false, draw, pollTimer, dirty = false, lastRefresh = 0, prerequisites = {}, lastLocked = false, lastConnected = false, hasSettings = false;
  let prepareVisible = false, pendingStop, stopError = "";
  let reachResult, durableStatus = "", completed = false, refreshRevision = 0;
  let referencePose, alignmentOwnsFrame = false, openPoseFrame;
  const alignment = createMidpointReferenceUI({get, api,
    onPose(pose, joints) { referencePose = pose; render(pose, {joints, mode: "alignment"}); alignmentOwnsFrame = true; },
    onClear() { if (alignmentOwnsFrame) render(referencePose); }});
  const openPose = createOpenPoseUI({label, get, api, setBusy: setOpenPoseBusy, onArm, onAlerts, onError, onRunStart: onOpenPoseRunStart,
    render(pose, highlight) {
      alignmentOwnsFrame = false;
      openPoseFrame = JSON.stringify(pose);
      drawPose(pose, highlight);
    },
    onResult(reached) { reachResult = reached; }});
  const fields = ["amplitude", "tolerance", "hold_ms", "step_size", "endpoint_inset"];
  let nextAction = "connect", currentArm, previewing = false;
  function invalidate() {
    token = undefined;
    dirty = true;
    durableStatus = "";
    completed = false;
    get("verification-run").disabled = true;
    status.textContent = "Changes will be saved when you preview. Previous results are historical.";
    sync(lastLocked, lastConnected, false);
  }
  get("verification-name").oninput = invalidate;
  for (const key of fields) get("verification-" + key).oninput = invalidate;
  for (const joint of SERIAL_JOINTS) {
    const row = document.createElement("tr"), heading = document.createElement("th"), selected = document.createElement("input");
    selected.type = "checkbox";
    selected.checked = true;
    selected.setAttribute("aria-label", `Arm ${label} test ${JOINTS[joint]}`);
    selected.onchange = invalidate;
    heading.scope = "row";
    heading.textContent = JOINTS[joint];
    const choice = document.createElement("label");
    choice.append(selected, document.createTextNode ? document.createTextNode(" " + JOINTS[joint]) : JOINTS[joint]);
    get("verification-joints").append(choice);
    row.append(heading);
    const limits = [0, 1].map(index => {
      const cell = document.createElement("td"), input = document.createElement("input");
      const isGripper = joint === "gripper";
      if (typeof applyInputFieldSpec === "function") {
        applyInputFieldSpec(input, isGripper ? "percent" : "angle", isGripper ? {min: 0, max: 100, step: "any"} : {step: "any"});
      } else {
        input.type = "number"; input.step = "any";
        input.setAttribute("data-input-type", isGripper ? "percent" : "angle");
        input.setAttribute("inputmode", "decimal");
        if (isGripper) { input.min = "0"; input.max = "100"; }
      }
      input.setAttribute("aria-label", `Arm ${label} ${JOINTS[joint]} ${index ? "upper" : "lower"} test limit`);
      input.oninput = invalidate;
      cell.append(input); row.append(cell); return input;
    });
    rows.set(joint, {selected, limits});
    get("verification-body").append(row);
  }
  function collect() {
    const settings = {schema_version: 1, joints: [], limits: {}};
    for (const [joint, row] of rows) if (row.selected.checked) {
      settings.joints.push(joint);
      settings.limits[joint] = row.limits.map(input => {
        if (!String(input.value).trim()) throw new Error("Enter both limits for each selected joint in Test options.");
        return Number(input.value);
      });
    }
    for (const field of fields) settings[field] = Number(get("verification-" + field).value);
    return settings;
  }
  function populate(value) {
    if (value.name) get("verification-name").value = value.name;
    if (value.settings) {
      for (const field of fields) get("verification-" + field).value = value.settings[field];
      for (const [joint, row] of rows) {
        row.selected.checked = value.settings.joints.includes(joint);
        const limits = value.settings.limits[joint] ?? value.defaults?.limits[joint];
        if (limits) row.limits.forEach((input, index) => { input.value = limits[index]; });
      }
    }
    dirty = false;
    if (typeof syncTypedInputWidgets === "function") syncTypedInputWidgets(typeof document !== "undefined" ? document : undefined);
  }
  function render(pose, joint) {
    alignmentOwnsFrame = false;
    openPoseFrame = undefined;
    openPose.clearClearance();
    drawPose(pose, joint);
  }
  function drawPose(pose, joint) {
    get("verification-viewer").hidden = false;
    get("verification-empty").hidden = true;
    draw ??= createViewer(get("verification-viewer"), SO101_MODEL, null);
    draw(pose, typeof joint === "string" ? {joint, mode: running ? "physical" : "simulation"} : joint);
  }
  function show(value) {
    completed = Boolean(value.current && value.report?.outcome === "completed" && !dirty && !cancelled);
    report = value.report ?? report;
    get("verification-export").disabled = !report;
    get("verification-report").textContent = report ? `${value.current && !dirty ? "Current" : "Historical"} · ${report.outcome} · ${report.steps.length}/${report.plan?.total_count ?? report.steps.length} commands · ${report.at_rest ? "rest verified" : "rest not verified"}${report.error ? "\n" + report.error : ""}` : "Setup needed · no movement report yet.";
    if (value.persistence_error) get("verification-report").textContent += "\n" + value.persistence_error;
    prerequisites = value.prerequisites ?? prerequisites;
    currentArm = value.arm;
    hasSettings = Boolean(value.settings);
    if (value.settings_need_save && !running && !durableStatus) status.textContent = "Rest or calibration changed. Review the new small limits, then Preview test. Previous results are historical.";
    if (!value.running && value.arm?.model_pose && reachResult !== false && !lastLocked && !previewing && !alignment.active() && !openPose.active()
      && JSON.stringify(value.arm.model_pose) !== openPoseFrame) render(value.arm.model_pose);
    if (value.running) {
      const warning = value.warning, progress = value.progress;
      status.textContent = warning && value.phase !== "moving"
        ? `Moving in 1 second · ${JOINTS[warning.joint]} · ${warning.phase} · goal ${warning.target.toFixed(2)}${warning.joint === "gripper" ? "%" : "°"} · raw ${warning.raw_target}`
        : `Moving / verifying arm ${label} · ${progress?.completed ?? 0}/${progress?.total ?? "?"} commands`;
      if (value.arm?.model_pose) render(value.arm.model_pose, warning?.joint ?? progress?.step?.joint);
      const joint = warning?.joint ?? progress?.step?.joint;
      if (joint) {
        const target = warning?.target ?? progress?.step?.target, actual = value.arm?.pose?.[joint + ".pos"], feedback = value.arm?.feedback?.[joint];
        const fmt = (v, unit = "") => Number.isFinite(v) ? v.toFixed(2) + unit : "—";
        const unit = joint === "gripper" ? "%" : "°";
        get("verification-live").textContent = `${JOINTS[joint]} · goal ${fmt(target, unit)} · measured ${fmt(actual, unit)} · error ${fmt(Math.abs(target - actual), unit)} · drive ${fmt(feedback?.drive_pct, "%")} · ${fmt(feedback?.voltage, " V")} · ${fmt(feedback?.current_mA, " mA")} · ${fmt(feedback?.temperature, " °C")} · fault ${feedback?.status ?? "—"}`;
      }
      get("verification-feedback").textContent = JSON.stringify({pose: value.arm?.pose, feedback: value.arm?.feedback, motion: value.arm?.motion_summary}, null, 2);
    }
  }
  async function refresh() {
    const revision = ++refreshRevision;
    const value = await api("verification-status");
    if (revision !== refreshRevision) return value;
    if (!dirty) populate(value);
    show(value);
    sync(lastLocked, lastConnected, false);
    return value;
  }
  async function polling() {
    try { const value = await api("verification-status"); if (running && !cancelled) show(value); } catch (error) { if (running && !cancelled) status.textContent = error.message; }
    if (running) pollTimer = setTimeout(polling, 200);
  }
  function action(id, fn) {
    get(id).onclick = async () => {
      durableStatus = "";
      setBusy(true, id);
      try { await fn(); } catch (error) { durableStatus = status.textContent = error.message; onError?.(error.message); }
      finally { setBusy(false); }
    };
  }
  action("verification-read", async () => { await refresh(); status.textContent = "Saved test options loaded."; });
  action("verification-save", async () => {
    const hasLimits = [...rows.values()].some(row => String(row.limits[0].value).trim());
    const value = await api("verification-save", {name: get("verification-name").value, ...(hasLimits ? {settings: collect()} : {})});
    populate(value); show(value); token = undefined;
    status.textContent = value.persistence_error ?? "Options saved. Preview the test when ready.";
    get("verification-run").disabled = true;
  });
  async function previewTest() {
    cancelled = false; stopError = ""; token = undefined; completed = false;
    previewing = true;
    get("verification-stop").disabled = false;
    get("verification-stop").hidden = false;
    try {
      await reviewTestPreview();
    } catch (error) {
      if (!cancelled) throw error;
      durableStatus = error.message;
    } finally {
      await pendingStop;
      previewing = false;
      if (cancelled) {
        const detail = [stopError, durableStatus].filter(Boolean).join(" ");
        durableStatus = status.textContent = (detail ? detail + " " : "") + "Test preview stopped. Preview again before running.";
      }
    }
  }
  async function reviewTestPreview() {
    get("verification-run").disabled = true;
    const selected = [...rows].filter(([, row]) => row.selected.checked).map(([joint]) => joint);
    if (!selected.length) throw new Error("Select at least one joint to test.");
    const name = get("verification-name").value;
    const hasLimits = selected.some(joint => rows.get(joint).limits.some(input => String(input.value).trim()));
    let value;
    if (!hasLimits) {
      const initialized = await api("verification-save", {name});
      if (cancelled) return;
      const settings = {...initialized.settings, joints: selected,
        limits: Object.fromEntries(selected.map(joint => [joint, initialized.settings.limits[joint]]))};
      value = await api("verification-save", {name, settings});
    } else value = await api("verification-save", {name, settings: collect()});
    if (cancelled) return;
    populate(value);
    const prepared = await api("verification-prepare");
    for (let index = 0; index < prepared.model_poses.length; index++) {
      if (cancelled) return;
      const step = prepared.plan.steps[index - 1];
      render(prepared.model_poses[index], step?.joint);
      status.textContent = `Preview only · ${index}/${prepared.plan.total_count}${step ? " · " + JOINTS[step.joint] + " · " + step.target.toFixed(2) + " · raw " + step.raw_target : " · saved rest"}`;
      await new Promise(resolve => setTimeout(resolve, 80));
    }
    if (cancelled) return;
    await api("verification-previewed", {token: prepared.token});
    if (cancelled) return;
    token = prepared.token;
    get("verification-run").disabled = false;
    status.textContent = `Preview ready · ${prepared.plan.total_count} small moves. Run test to review and confirm.`;
  }
  action("verification-preview", previewTest);
  get("verification-next").onclick = async () => {
    durableStatus = "";
    const action = nextAction;
    if (action === "reach") {
      await get("reach-open-pose").onclick();
      try { await refresh(); } catch (error) { status.textContent = error.message; }
      return;
    }
    if (action === "name") { get("verification-name").focus?.(); return; }
    let failure;
    setBusy(true, action === "preview" ? "verification-preview" : action);
    try {
      if (action === "preview") return await previewTest();

      if (prepare) await prepare(action);
      else navigate(action);
      await refresh();
    } catch (error) {
      try { await refresh(); } catch {}
      failure = error.message;
    } finally {
      setBusy(false);
      if (failure) { durableStatus = status.textContent = failure; onError?.(failure); }
    }
  };
  action("verification-run", async () => {
    if (!token) throw new Error("Complete a fresh preview first.");
    const reviewed = token;
    if (!await confirmAction(`Test physical arm ${get("verification-name").value || label}? Confirm the working pose and entire test path are unobstructed by the bench, supports, people and objects. Watch the arm and keep the power cutoff accessible. Only arm ${label} will move, one joint at a time, returning to saved rest between excursions. Each command has a 1 second warning. Stop ends the test and retains the report.`, "Run supervised test")) {
      token = undefined;
      durableStatus = status.textContent = "Test cancelled. Preview the joint checks again before running.";
      return;
    }
    if (cancelled || token !== reviewed) return;
    token = undefined; running = true;
    get("verification-run").disabled = true; get("verification-stop").disabled = false;
    // Start polling before awaiting the long request. Status uses cached readings.
    pollTimer = setTimeout(polling, 200);
    try {
      const value = await api("verification-run", {token: reviewed, confirmed: true});
      show(value);
      durableStatus = status.textContent = value.report ? `Test ${value.report.outcome}${value.report.error ? " · " + value.report.error : " · review the measured report."}` : "Test ended.";
      if (value.report?.outcome === "failed") onError?.(status.textContent);
    } finally {
      await pendingStop;
      if (stopError) durableStatus = status.textContent = stopError + " " + (durableStatus || status.textContent);
      running = false; clearTimeout(pollTimer); get("verification-stop").disabled = true;
      await refresh();
    }
  });
  get("verification-stop").onclick = () => {
    cancelled = true; token = undefined; completed = false; get("verification-run").disabled = true;
    status.textContent = running ? "Stop requested · waiting for the final measured report." : "Stopping the test preview…";
    pendingStop = api("stop").then(() => { stopError = ""; }, error => {
      stopError = status.textContent = error.message;
      onError?.("Stop requested · " + error.message);
      return false;
    });
    return pendingStop;
  };
  get("verification-export").onclick = () => {
    if (report) downloadArmJSON(report, `so101-arm-${label.toLowerCase()}-verification.json`);
  };
  for (const target of ["connect", "calibration", "tuning", "hold", "rest"]) get("verification-link-" + target).onclick = () => navigate(target);
  function sync(locked, connected = true, requestRefresh = true) {
    if (!connected && lastConnected) { token = undefined; reachResult = undefined; durableStatus = ""; completed = false; ++refreshRevision; }
    lastLocked = locked; lastConnected = connected;
    openPose.sync(locked || prerequisites.unsafe === true, connected);
    if (requestRefresh && !running && Date.now() - lastRefresh > 500) {
      lastRefresh = Date.now();
      refresh().catch(error => { status.textContent = error.message; });
    }
    for (const id of ["verification-name", ...fields.map(key => "verification-" + key), "verification-read", "verification-save", "verification-preview"]) get(id).disabled = locked || !connected;
    const ready = connected && prerequisites.saved_rest !== false && prerequisites.tuning_read !== false && !prerequisites.unsafe;
    const modelMatched = currentArm?.bench?.model_match === "confirmed";
    const atOpen = prerequisites.at_open_reference === true;
    const needsReach = !modelMatched || reachResult === false || (!prerequisites.saved_rest && (!atOpen || !reachResult));
    const canHold = atOpen || (currentArm?.at_rest && prerequisites.saved_rest);
    nextAction = !connected ? "connect" : prerequisites.unsafe ? "tuning" : needsReach ? "reach"
      : !prerequisites.holding ? (canHold ? "hold" : "reach")
      : !prerequisites.saved_rest ? "save-rest" : currentArm?.at_rest === false ? "rest"
      : !get("verification-name").value.trim() ? "name" : "preview";
    syncAlignment();
    status.hidden = openPose.active();
    get("reach-open-pose").hidden = !connected || nextAction === "reach" || openPose.active();
    const labels = {connect:"Connect USB", tuning:"Review motor settings", reach:"Reach open pose", hold:"Hold current pose",
      "save-rest":"Save rest pose", rest:"Choose rest pose", name:"Name arm", preview:"Preview test"};
    const nextButton = get("verification-next");
    nextButton.textContent = labels[nextAction];
    nextButton.title = nextAction === "hold" ? "Enable holding torque at the current supported pose" : labels[nextAction];
    nextButton.setAttribute("aria-label", nextButton.title);
    if (nextAction === "hold") {
      const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
      for (const [name, value] of Object.entries({viewBox:"0 0 24 24", fill:"none", stroke:"currentColor", "stroke-width":"1.8", "stroke-linecap":"round", "stroke-linejoin":"round", "aria-hidden":"true", focusable:"false"})) svg.setAttribute(name, value);
      const icon = document.createElementNS("http://www.w3.org/2000/svg", "use");
      icon.setAttribute("href", "#glyph-lock");
      svg.append(icon);
      nextButton.append(svg);
    }
    get("verification-next").disabled = locked;
    get("verification-next").hidden = running;
    get("verification-next").setAttribute("data-secondary", token ? "true" : "false");
    get("verification-run").hidden = !token && !running;
    get("verification-stop").hidden = !running && !previewing;
    const setupNeeded = ["reach", "hold", "save-rest", "rest", "tuning"].includes(nextAction);
    const activeStep = !connected ? "connect" : setupNeeded && !running && !previewing ? "prepare" : "test";
    for (const step of ["connect", "prepare", "test"]) {
      get("verification-step-" + step).setAttribute("aria-current", step === activeStep ? "step" : "false");
    }
    for (const id of ["verification-save", "verification-preview"]) {
      get(id).disabled = locked || !ready || (id === "verification-preview" && (!hasSettings || prerequisites.holding === false));
      get(id).title = !ready || prerequisites.holding === false ? "Complete the preparation step above first" : id === "verification-save" ? "Save test options" : "Preview movement test in 3D";
    }
    if (!connected) {
      openPoseFrame = undefined;
      alignmentOwnsFrame = false;
      get("verification-viewer").hidden = true;
      get("verification-empty").hidden = false;
      get("verification-empty").textContent = "Connect USB to read the arm.";
    } else if (!draw) get("verification-empty").textContent = "Preview test shows the planned moves here.";
    if (durableStatus && !running && !previewing) status.textContent = durableStatus;
    else if (!running && !previewing && !openPose.active()) {
      if (!connected) status.textContent = "Connect your arm’s USB controller to begin.";
      else if (nextAction === "reach") status.textContent = "Preview the path from the measured pose to the captured midpoint.";
      else if (nextAction === "hold") status.textContent = "Hold the current pose to continue setup. Review the stationary hold before enabling torque.";
      else if (nextAction === "save-rest") status.textContent = "Holding is verified. Select Save rest pose to record this measured open position.";
      else if (nextAction === "tuning") status.textContent = "Review the motor settings before preparing this arm.";
      else if (nextAction === "rest") status.textContent = "The arm is away from saved rest. Choose a rest pose before testing.";
      else if (nextAction === "name") status.textContent = "Name this physical arm, then choose the joints to test.";
    }
    for (const row of rows.values()) {
      row.selected.disabled = locked || !connected;
      for (const input of row.limits) input.disabled = locked || !connected || !hasSettings;
    }
    for (const field of fields) get("verification-" + field).disabled = locked || !connected || !hasSettings;
    get("verification-run").disabled = locked || !ready || !modelMatched || !token;
    for (const target of ["connect", "calibration", "tuning", "hold", "rest"]) get("verification-link-" + target).disabled = locked;
    if (typeof syncTypedInputWidgets === "function") syncTypedInputWidgets(typeof document !== "undefined" ? document : undefined);
    onChange();
  }
  function syncAlignment() {
    alignment.sync(prepareVisible && lastConnected && reachResult !== false && !lastLocked && !running && !previewing && !openPose.active());
  }
  return {refresh, sync,
    setPrepareVisible(visible) {
      if (prepareVisible === visible) return;
      prepareVisible = visible;
      syncAlignment();
    },
    state: () => ({next:nextAction, reviewed:Boolean(token), completed, running, previewing}),
    renderRest(arm, joints, live) {
      if (arm?.model_pose) drawPose(arm.model_pose, {joint:joints?.[0], mode:"physical"});
      get("verification-live").textContent = (live ? "Live encoder pose" : "Last measured pose") + " · return to saved rest";
    },
    invalidateOpenPose: () => openPose.invalidate(),
    invalidatePreparedMovements() {
      token = undefined;
      get("verification-run").disabled = true;
      get("verification-run").hidden = !running;
      openPose.invalidate();
    },
  };
}
