"use strict";

const code = get("code");
const key = "so101-web-studio:programs:v1";
const programStatus = get("program-status");
const deploymentStatus = get("deployment-status");
const previewStatus = get("preview-status");
const stepStatus = get("step-status");
const motorStatus = get("active-motor");
const programLibrary = get("program-library");
let render, initialized, currentStep, previewId;
let armSnapshots = {}, simulatedPoses = {}, missingFollowers = [];
let animation = 0, settings, moving = false, calibrating = false, actionPending = false;
const servoSummaries = {};
let compiling = false;
let simulating = false;
let returningToRest = false;
let setupWorkflow, setupMotion, lekiwiUI, programArmTeleop;
let programArmRaf = 0, programArmLastMs = 0;
let previewFollowers = [];
let deploymentIssue = "";
let routeStopped = false;
let pythonEditor;
let watchBannerDialog = null, stoppingWatchHold = false;
const lastShownAlertAt = {};
const errorNotice = get("studio-error-notice");
const errorMessage = get("studio-error-message");
const errorToggle = get("studio-error-toggle");
const errorDismiss = get("studio-error-dismiss");
let errorNoticeDialog, errorMinimizeTimer, errorNoticeCount = 0, errorNoticePinned = false, errorNoticeUserExpanded = false;
function clearErrorTimer() {
  if (errorMinimizeTimer !== undefined && typeof clearTimeout === "function") clearTimeout(errorMinimizeTimer);
  errorMinimizeTimer = undefined;
}
function setErrorMinimized(minimized) {
  if (errorNotice.dataset) errorNotice.dataset.minimized = minimized ? "true" : "false";
  if (!errorToggle) return;
  const label = errorNoticeCount > 1 ? `Alert (${errorNoticeCount}) · Read` : "Alert · Read";
  errorToggle.textContent = minimized ? label : "Minimize";
  errorToggle.setAttribute?.("aria-expanded", minimized ? "false" : "true");
  errorToggle.setAttribute?.("aria-controls", "studio-error-message");
  errorToggle.setAttribute?.("aria-label", minimized ? `${label} notification` : "Minimize notification");
}
function scheduleErrorMinimize() {
  clearErrorTimer();
  if (errorNoticePinned || typeof setTimeout !== "function") return;
  if (typeof document !== "undefined" && document.hidden) return;
  errorMinimizeTimer = setTimeout(() => {
    errorMinimizeTimer = undefined;
    if (!errorNotice.hidden && !errorNoticePinned && !(typeof document !== "undefined" && document.hidden)) {
      setErrorMinimized(true);
    }
  }, 5000);
}
function showStudioError(message, {autoMinimize = true} = {}) {
  const modal = document.querySelector("dialog:modal");
  if (modal) {
    modal.append(errorNotice);
    if (errorNoticeDialog !== modal) {
      errorNoticeDialog = modal;
      modal.addEventListener("close", () => {
        if (errorNotice.parentElement === modal) document.body.append(errorNotice);
        if (errorNoticeDialog === modal) errorNoticeDialog = undefined;
      }, {once:true});
    }
  } else if (errorNotice.parentElement !== document.body) document.body.append(errorNotice);
  errorNoticeCount = errorNotice.hidden ? 1 : errorNoticeCount + 1;
  if (!autoMinimize) errorNoticePinned = true;
  errorNoticeUserExpanded = false;
  errorNotice.hidden = false;
  errorMessage.textContent = message;
  setErrorMinimized(false);
  scheduleErrorMinimize();
}
if (errorToggle) {
  errorToggle.onclick = () => {
    clearErrorTimer();
    const nextMinimized = errorNotice.dataset?.minimized !== "true";
    errorNoticeUserExpanded = !nextMinimized;
    setErrorMinimized(nextMinimized);
  };
}
if (errorDismiss) {
  errorDismiss.onclick = () => {
    clearErrorTimer();
    errorNoticeCount = 0;
    errorNoticePinned = false;
    errorNoticeUserExpanded = false;
    setErrorMinimized(false);
    errorNotice.hidden = true;
    errorMessage.textContent = "";
  };
}
if (typeof document !== "undefined" && typeof document.addEventListener === "function") {
  document.addEventListener("visibilitychange", () => {
    if (!document.hidden && !errorNotice.hidden && errorNotice.dataset?.minimized !== "true" && !errorNoticePinned && !errorNoticeUserExpanded) {
      scheduleErrorMinimize();
    }
  });
}
const modeSelector = get("robot-mode");
const taskStages = new Map([...document.querySelectorAll("[data-task-stage]")].map(stage => [
  stage.dataset.taskStage, stage,
]));
let activeMode = "single";
let cleanProgram, guideDraw, guideFrame;

function surfaceWatchAlerts(alerts, arms) {
  const list = [];
  if (Array.isArray(alerts)) {
    for (const alert of alerts) {
      if (alert?.message) list.push([alert.label ?? "A", alert]);
    }
  }
  if (arms && typeof arms === "object") {
    for (const [label, arm] of Object.entries(arms)) {
      if (arm?.watch_alert?.message) list.push([label, arm.watch_alert]);
    }
  }
  let shown = 0;
  for (const [label, alert] of list) {
    const key = `${alert.at ?? ""}:${alert.code ?? ""}:${alert.message}`;
    if (lastShownAlertAt[label] === key) continue;
    lastShownAlertAt[label] = key;
    showStudioError(`Arm ${label} · ${alert.message}`, {autoMinimize: false});
    shown++;
  }
  return shown;
}

async function api(action, data = {}) {
  if (action === "open-pose-prepare") rangeFaultUI.retry(data.label);
  let result;
  try { result = await hostedArm.request(action, data); }
  catch (error) { rangeFaultUI.error(error); throw error; }
  rangeFaultUI.result(action, result);
  if (result?.profiles) {
    settings = result;
    for (const card of armCards.values()) card.setSettings(result);
    setupWorkflow?.observe();
  }
  return result;
}

function isCancelledUsbChoice(id, error) {
  return (id === "connect-usb" || id === "cal-start" || id === "cal-apply") &&
    (error.name === "NotFoundError" || error.message === "No USB port was selected.");
}
function hook(id, fn, status = programStatus) {
  get(id).onclick = async () => {
    try {
      return await fn();
    } catch (error) {
      status.textContent = error.message;
      showStudioError(error.message);
      return false;
    }
  };
}

let confirmationPoseGuide;
function confirmAction(message, buttonText = "Continue", poseGuide, cancelText = "Cancel", title = "Confirm action") {
  const dialog = get("confirm-dialog");
  dialog.returnValue = "";
  get("confirm-title").textContent = title;
  dialog.querySelector('button[value="confirm"]').textContent = buttonText;
  dialog.querySelector('button[value="cancel"]').textContent = cancelText;
  get("confirm-message").textContent = message;
  confirmationPoseGuide ??= createManualPoseGuide(get, "confirm-pose");
  if (confirmationPoseGuide.show(poseGuide?.kind, poseGuide?.pose) === false && poseGuide?.kind === "measured")
    throw new Error("The measured model could not be displayed. Open the preview with 3D graphics enabled before reviewing.");
  return new Promise(resolve => {
    dialog.addEventListener("close", () => resolve(dialog.returnValue === "confirm"), {once: true});
    dialog.showModal();
  });
}

const rangeFaultUI = createRangeFaultUI({
  confirm: confirmAction,
  canPrompt: () => !moving && !returningToRest && !calibrating && !actionPending
    && !compiling && !simulating && !get("confirm-dialog").open,
  navigate(label, view) {
    selectView("setup");
    setupWorkflow.visit(view === "calibration" ? "calibrate" : "connect", label);
    if (view === "hardware") setupWorkflow.openMaintenance(label, "rest");
  },
});

const tabs = [...document.querySelectorAll('[role="tab"]:not([hidden])')];
const setupViews = {hardware:"connect", calibration:"calibrate", settings:"prepare", program:"program", deployment:"program"};
function selectView(view) {
  const stage = setupViews[view];
  if (setupWorkflow?.locked() && !(view === "deployment" && !get("setup").hidden)) return;
  programArmTeleop?.clearInputs?.();
  programArmTeleop?.disarmHardware?.("View changed · USB arm control disarmed.");
  lekiwiUI?.disarmArmTeleop?.("View changed · USB arm control disarmed.");
  closeStudioDropdown();
  const target = stage ? "setup" : view;
  for (const tab of tabs) {
    const current = tab.dataset.view === target;
    get(tab.dataset.view).hidden = !current;
    tab.setAttribute("aria-selected", current);
    tab.tabIndex = current ? 0 : -1;
  }
  if (stage && !(view === "deployment" && setupWorkflow?.locked())) setupWorkflow?.visit(stage);
  if (view === "settings") setupWorkflow?.openMaintenance(setupWorkflow.selected(), "tuning");
  if (view === "deployment") {
    setCodebook(false);
    expandEditor(false);
    get("deployment-status").scrollIntoView({block:"nearest"});
  }
  setupWorkflow?.sync();
  if (view === "getting-started") {
    initGuideDemo();
    resetGuideDemo();
  } else cancelAnimationFrame(guideFrame);
}

for (const [index, tab] of tabs.entries()) {
  tab.onclick = () => selectView(tab.dataset.view);
  tab.onkeydown = event => {
    const direction = {ArrowLeft: -1, ArrowRight: 1}[event.key];
    const next = event.key === "Home" ? 0 : event.key === "End" ? tabs.length - 1
      : direction ? (index + direction + tabs.length) % tabs.length : undefined;
    if (next === undefined) return;
    event.preventDefault();
    if (tabs[next].disabled) return;
    selectView(tabs[next].dataset.view);
    tabs[next].focus();
  };
}
for (const button of document.querySelectorAll("[data-open-tab]")) {
  button.onclick = () => {
    const tab = get("tab-" + button.dataset.openTab);
    if (tab.disabled) return;
    selectView(tab.dataset.view);
    (tab.hidden ? get("setup-title") : tab).focus();
  };
}

function setCodebook(open) {
  get("codebook-switch").setAttribute("aria-checked", open);
  get("program").classList.toggle("has-codebook", open);
  get("codebook-panel").hidden = !open;
  if (open) {
    expandEditor(false);
    initCodebookModel();
  } else {
    pythonEditor?.refresh();
  }
}

get("codebook-switch").onclick = () => {
  const opening = get("codebook-panel").hidden;
  setCodebook(opening);
  if (opening && matchMedia("(max-width: 820px)").matches) get("codebook-title").focus();
};
get("close-codebook").onclick = () => {
  setCodebook(false);
  get("codebook-switch").focus();
};

document.addEventListener("click", event => {
  const button = event.target.closest("[data-help-view]");
  if (!button || setupMotion) return;
    const view = button.dataset.helpView;
    const titles = {program:"Program", deployment:"Deployment review", settings:"Motor tuning and arm profile", calibration:"Calibrate", verification: "Setup and test", hardware: "Connect and control", "calibration-files": "Calibration files", preview: "3D preview", codebook: "Python Codebook", lekiwi: "LeKiwi build & base"};
    const label = button.dataset.helpComponent ?? "";
    const title = titles[view] ?? tabs.find(tab => tab.dataset.view === view)?.textContent ?? "Help";
    get("help-title").textContent = title + (label ? " · Arm " + label : "");
    get("help-content").replaceChildren(get("help-" + view).content.cloneNode(true));
    const helpMode = activeMode === "dual" ? "dual" : "single";
    for (const item of get("help-content").querySelectorAll("[data-mode]")) {
      if (item.dataset.mode !== helpMode) item.remove();
    }
    get("help-dialog").addEventListener("close", () => button.focus(), {once: true});
    get("help-dialog").showModal();
});

function sceneFollowers(labels, prefix, poses, active, mode) {
  get(prefix + "-label-b").hidden = labels.length < 2;
  return labels.map((label, index) => {
    const badge = get(prefix + "-label-" + (index ? "b" : "a"));
    const side = labels.length === 2 ? (label === "A" ? " · Right" : " · Left") : "";
    const name = "Follower " + label + side;
    if (badge.textContent !== name) badge.textContent = name;
    return {label, pose: poses[label], badge, motor: {joints: active[label] ?? [], mode}};
  });
}

function resetGuideDemo() {
  cancelAnimationFrame(guideFrame);
  if (!guideDraw) return;
  get("guide-play").disabled = false;
  get("guide-status").textContent = "";
  const labels = activeMode === "dual" ? ["A", "B"] : ["A"];
  guideDraw.scene(sceneFollowers(labels, "guide", {}, {}, "simulation"));
}

function initGuideDemo() {
  if (guideDraw || get("guide-camera").disabled) return;
  const play = get("guide-play"), status = get("guide-status");
  try {
    guideDraw = createViewer(get("guide-model"), SO101_MODEL, get("guide-camera"));
    resetGuideDemo();
    play.onclick = () => {
      play.disabled = true;
      const labels = activeMode === "dual" ? ["A", "B"] : ["A"];
      const active = Object.fromEntries(labels.map(label => [label, ["wrist_roll"]]));
      status.textContent = labels.length === 2 ? "Both wrists turn together, then return." : "Wrist roll turns, then returns.";
      let started;
      function frame(now) {
        started ??= now;
        const progress = Math.min(1, (now - started) / 1600);
        const amount = 5 * (1 - Math.abs(2 * progress - 1));
        const poses = Object.fromEntries(labels.map((label, index) => [label, {wrist_roll: index ? amount : -amount}]));
        guideDraw.scene(sceneFollowers(labels, "guide", poses, progress < 1 ? active : {}, "simulation"));
        if (progress < 1) guideFrame = requestAnimationFrame(frame);
        else {
          play.disabled = false;
          status.textContent = "Starter complete.";
        }
      }
      guideFrame = requestAnimationFrame(frame);
    };
  } catch {
    get("guide-camera").disabled = true;
    status.textContent = "3D preview is unavailable in this browser.";
  }
}

function updateControls() {
  for (const tab of tabs) tab.disabled = Boolean(setupWorkflow?.locked()) && tab.dataset.view !== "setup";
  const unreviewed = setupWorkflow?.unreviewed(previewFollowers) ?? [];
  get("deploy").hidden = !previewId || compiling || simulating;
  get("deploy").disabled = !previewId || unreviewed.length > 0 || missingFollowers.length > 0 || (!initialized && !Object.keys(armSnapshots).length)
    || Boolean(currentStep) || moving || actionPending || compiling || simulating || calibrating;
  get("deploy").title = missingFollowers.length
    ? `Connect ${missingFollowers.join(" and ")} and preview again to prepare deployment`
    : unreviewed.length ? "Review calibration for " + unreviewed.join(" and ") : "Prepare deployment";
  if (!currentStep && !moving && !actionPending) {
    deploymentStatus.textContent = deploymentIssue || (previewId && missingFollowers.length ? `Connect ${missingFollowers.map(label => "follower " + label).join(" and ")} and preview again.`
      : unreviewed.length ? "Review calibration for " + unreviewed.join(" and ") + " before deploying."
      : !previewId ? "Simulate your program to prepare a route."
      : "Select Prepare deployment beside Play to review the joint targets.");
  }
  get("preview").disabled = !render || compiling || moving || Boolean(currentStep) || actionPending;
  const modeLocked = compiling || simulating || moving || calibrating || Boolean(currentStep) || actionPending;
  modeSelector.disabled = modeLocked;
  for (const stage of taskStages.values()) {
    if (!stage.dataset.requires) stage.querySelector("[data-stage-action]").disabled = modeLocked;
  }
  const hasArmedWatches = Object.values(armSnapshots).some(arm => arm?.armed_watches?.length);
  get("move").disabled = moving || !currentStep || get("route-targets").hidden;
  get("stop-motion").disabled = !hasArmedWatches && (!moving || !currentStep);
  get("discard").disabled = moving || !currentStep;
  const watchBanner = get("studio-watch-banner");
  if (watchBanner) {
    const showBanner = Boolean(hasArmedWatches && !moving && !(typeof setupMotion !== "undefined" && setupMotion));
    const watchMessage = get("studio-watch-message");
    if (showBanner && watchMessage && !(typeof stoppingWatchHold !== "undefined" && stoppingWatchHold)) {
      watchMessage.textContent = "Holding within gravity-droop band · Press Stop to freeze and clear watches.";
    }
    if (typeof document !== "undefined" && typeof document.querySelector === "function" &&
        typeof document.body !== "undefined") {
      const modal = document.querySelector("dialog:modal");
      if (showBanner && modal && typeof modal.append === "function") {
        if (watchBanner.parentElement !== modal) modal.append(watchBanner);
        if (typeof watchBannerDialog !== "undefined" && watchBannerDialog !== modal &&
            typeof modal.addEventListener === "function") {
          watchBannerDialog = modal;
          modal.addEventListener("close", () => {
            if (watchBanner.parentElement === modal) document.body.append(watchBanner);
            if (watchBannerDialog === modal) watchBannerDialog = null;
          }, {once: true});
        }
      } else if (watchBanner.parentElement !== document.body && typeof document.body.append === "function") {
        document.body.append(watchBanner);
      }
    }
    watchBanner.hidden = !showBanner;
  }
  code.readOnly = Boolean(currentStep) || actionPending || moving || Boolean(setupMotion);
  for (const button of document.querySelectorAll("[data-help-view]")) button.disabled = Boolean(setupMotion);
  get("program-editor").inert = Boolean(setupMotion);
  get("codebook-panel").inert = Boolean(setupMotion);
  for (const id of ["program-save", "program-files", "expand-editor", "codebook-switch"]) get(id).disabled = code.readOnly;
  if (pythonEditor && pythonEditor.getOption("readOnly") !== code.readOnly) pythonEditor.setOption("readOnly", code.readOnly);
  updateComponentCards();
  for (const card of armCards.values()) card.sync();
  if (typeof syncLeKiwiLayout === "function") syncLeKiwiLayout(false);
  setupWorkflow?.sync();
  if (typeof lekiwiUI !== "undefined" && lekiwiUI) lekiwiUI.sync();
  if (typeof programArmTeleop !== "undefined" && programArmTeleop) programArmTeleop.sync();
  if (typeof syncTypedInputWidgets === "function") syncTypedInputWidgets(document);

}

function drawScene(poses, active = {}, mode) {
  const selected = "A";
  const labels = activeMode === "dual" ? ["A", "B"] : [selected];
  if (render) render.scene(sceneFollowers(labels, "viewer", poses, active, mode));
  const motors = Object.entries(active).flatMap(([label, joints]) =>
    joints.map(joint => `${label} · ${JOINTS[joint]}`));
  motorStatus.hidden = !motors.length;
  motorStatus.dataset.mode = mode ?? "";
  motorStatus.textContent = motors.length
    ? `${mode === "physical" ? "Physical move" : "Simulation"} · ${motors.join(", ")}` : "";
}

const liveModels = () => Object.fromEntries(Object.entries(armSnapshots).map(([label, arm]) => [label, arm.model_pose]));
function drawPose(pose, joints, mode) {
  const label = "A";
  const poses = liveModels();
  if (pose && (initialized || !Object.keys(poses).length)) poses[label] = pose;
  const active = Array.isArray(joints) ? joints : joints ? [joints] : [];
  drawScene(poses, active.length ? {[label]: active} : {}, mode);
}

const targetText = ({follower, joint, target}) => `${follower ? follower + " · " : ""}${JOINTS[joint]} → ${Number(target.toFixed(2))}${joint === "gripper" ? "%" : "°"}`;

function resetPreview(resetModel = true) {
  animation++;
  simulating = false;
  previewId = undefined;
  previewFollowers = [];
  missingFollowers = [];
  get("stop-preview").disabled = true;
  if (resetModel) {
    simulatedPoses = {};
    drawPose(initialized?.model_pose ?? {});
  }
  updateControls();
}

const codeLines = get("code-lines");
function updateLineNumbers() {
  codeLines.textContent = Array.from({length: code.value.split("\n").length}, (_, i) => i + 1).join("\n");
  codeLines.scrollTop = code.scrollTop;
}
code.onscroll = () => { codeLines.scrollTop = code.scrollTop; };

function expandEditor(expanded) {
  get("program").classList.toggle("editor-expanded", expanded);
  const button = get("expand-editor");
  button.setAttribute("aria-pressed", expanded);
  button.setAttribute("aria-label", expanded ? "Collapse editor" : "Expand editor");
  button.querySelector("use").setAttribute("href", expanded ? "#glyph-collapse" : "#glyph-expand");
  pythonEditor?.refresh();
}
hook("expand-editor", () => {
  const expanded = get("expand-editor").getAttribute("aria-pressed") !== "true";
  if (expanded) setCodebook(false);
  expandEditor(expanded);
  (pythonEditor ?? code).focus();
});

code.oninput = () => {
  for (const card of armCards.values()) card.invalidateOpenPose?.();
  updateLineNumbers();
  const wasSimulating = simulating;
  resetPreview(false);
  if (wasSimulating) {
    const live = liveModels();
    drawScene({...simulatedPoses, ...live});
    get("live-pose-status").hidden = !Object.keys(live).length;
  }
  programStatus.textContent = "";
  previewStatus.textContent = "Program changed. Preview the current version.";
};
code.onkeydown = event => {
  if (event.key === "Escape") {
    event.preventDefault();
    get("expand-editor").focus();
    return;
  }
  if (event.key === "Enter" && (event.metaKey || event.ctrlKey)) {
    event.preventDefault();
    get("preview").click();
    return;
  }
  if (code.readOnly || event.altKey || event.isComposing || event.ctrlKey || event.metaKey) return;
  const {value, selectionStart: start, selectionEnd: end} = code;
  const lineStart = value.slice(0, start).lastIndexOf("\n") + 1;
  if (event.key === "Enter" && !event.shiftKey) {
    const before = value.slice(lineStart, start);
    const indent = before.match(/^[ \t]*/)[0];
    const more = before.trimEnd().endsWith(":") ? "    " : "";
    event.preventDefault();
    code.setRangeText("\n" + indent + more, start, end, "end");
  } else if (event.key === "Tab" && (event.shiftKey || start !== end)) {
    event.preventDefault();
    const block = value.slice(lineStart, end);
    const contents = block.replace(/^[^\n]+/gm, line =>
      event.shiftKey ? line.replace(/^(?: {1,4}|\t)/, "") : "    " + line);
    code.setRangeText(contents, lineStart, end, start === end ? "end" : "select");
  } else if (event.key === "Tab") {
    event.preventDefault();
    code.setRangeText("    ", start, end, "end");
  } else {
    return;
  }
  code.dispatchEvent(new Event("input"));
};

function animate(route, id, missing) {
  const generation = animation;
  const defaultLabel = "A";
  const labelFor = action => action.follower ?? defaultLabel;
  const routedLabels = new Set(route.steps.flatMap(step => routeActions(step).map(labelFor)));
  const labels = new Set([...Object.keys(armSnapshots), ...routedLabels]);
  const starts = Object.fromEntries([...labels].map(label => [label, armSnapshots[label]?.preview_start ?? {}]));
  const poses = Object.fromEntries([...labels].map(label => [label, {...starts[label]}]));
  simulatedPoses = Object.fromEntries(Object.entries(poses).filter(([label]) => !armSnapshots[label]));
  simulating = true;
  get("live-pose-status").hidden = true;
  drawScene(poses);
  get("stop-preview").disabled = false;
  function finish() {
    if (generation !== animation) return;
    simulating = false;
    const live = liveModels();
    drawScene({...simulatedPoses, ...live});
    previewId = id;
    previewFollowers = [...routedLabels];
    missingFollowers = missing;
    get("stop-preview").disabled = true;
    get("live-pose-status").hidden = !Object.keys(live).length;
    previewStatus.textContent = missing.length
      ? `Preview complete. Connect ${missing.map(label => "follower " + label).join(" and ")} to deploy.`
      : "Preview complete. Select Prepare deployment beside Play to review the route.";
    updateControls();
  }
  function next(index) {
    if (generation !== animation) return;
    if (index === route.steps.length) {
      if ([...routedLabels].some(label => armSnapshots[label])) {
        // Give the last simulated frame time to paint before switching back to live readings.
        previewStatus.textContent = "Final simulated pose. Returning to live readings…";
        setTimeout(finish, 450);
      } else {
        finish();
      }
      return;
    }
    const active = {};
    const axes = routeActions(route.steps[index]).map((action, i) => {
      const {joint} = action;
      const follower = labelFor(action);
      (active[follower] ??= []).push(joint);
      const target = action[field(joint)];
      const isGripper = joint === "gripper";
      return {follower, joint, from: poses[follower][joint] ?? (isGripper ? GRIP_HOME : 0),
        end: isGripper ? target : (starts[follower][joint] ?? 0) + target,
        target: route.fixed_angles?.[index]?.[i] ?? target};
    });
    const duration = Math.max(550, Math.min(2700, Math.max(...axes.map(axis => Math.abs(axis.end - axis.from))) * 85));
    let started;
    previewStatus.textContent = `Step ${index + 1}/${route.steps.length} · ${axes.map(targetText).join(" · ")}`;
    function frame(now) {
      if (generation !== animation) return;
      started ??= now;
      const progress = Math.min(1, (now - started) / duration);
      for (const {follower, joint, from, end} of axes) poses[follower][joint] = from + (end - from) * progress;
      drawScene(poses, active, "simulation");
      if (progress === 1) next(index + 1);
      else requestAnimationFrame(frame);
    }
    requestAnimationFrame(frame);
  }
  next(0);
}

hook("preview", async () => {
  if (currentStep) return;
  deploymentIssue = "";
  expandEditor(false);
  resetPreview(false);
  compiling = true;
  updateControls();
  const version = animation;
  try {
    if (hostedArm.mode === "usb") acceptArms((await api("read-poses")).arms);
    else if (initialized) connected(await api("read-pose"));
    const result = await api("compile", {source: code.value, mode: activeMode});
    if (version !== animation) return;
    programStatus.textContent = `Validated ${result.route.steps.length} moves.`;
    if (!get("program").hidden && (!get("codebook-panel").hidden || matchMedia("(max-width: 820px)").matches)) {
      get("side-panel-heading").scrollIntoView({block: "nearest"});
    }
    animate(result.route, result.preview_id, result.missing ?? (initialized ? [] : ["A"]));
  } finally {
    compiling = false;
    updateControls();
  }
});
hook("stop-preview", () => {
  resetPreview();
  previewStatus.textContent = "Preview stopped.";
});

function showStep(step) {
  currentStep = step?.plan_id ? step : undefined;
  get("replay").hidden = !step;
  const list = get("route-targets");
  if (!currentStep) {
    list.replaceChildren();
    list.hidden = true;
  } else if (step.targets) {
    const items = step.targets.slice(step.index).map(group => {
      const item = document.createElement("li");
      item.textContent = routeActions(group).map(targetText).join(" · ");
      return item;
    });
    list.replaceChildren(...items);
    list.start = step.index + 1;
    list.hidden = moving;
  }
  if (currentStep) {
    const labels = new Set((step.targets ?? [step]).flatMap(group => routeActions(group)
      .map(action => action.follower ?? "A")));
    stepStatus.textContent = moving
      ? `Running step ${step.index + 1}/${step.count}.`
      : `Follower ${[...labels].join(" and ")} will move. Targets are sent directly at the servos’ configured speed. Check the full paths, including clearance between the arms. Keep hands clear before confirming.`;
    if (list.hidden && !moving) stepStatus.textContent = "Update and reconnect the Studio bridge to review and run a full route.";
  } else if (step?.done) {
    stepStatus.textContent = `Route complete. Verified ${step.count} of ${step.count} moves from encoder readings.`;
  }
  updateControls();
}

hook("deploy", async () => {
  updateControls();
  if (get("deploy").disabled) return;
  selectView("deployment");
  actionPending = true;
  const owner = setupMotion = {kind:"program", preparing:true};
  deploymentStatus.textContent = "Preparing route…";
  updateControls();
  try {
    get("move-result").textContent = "";
    const plan = await api("deploy", {preview_id: previewId});
    if (owner.stopped) {
      await api("discard");
      deploymentIssue = "Deployment stopped. Simulate the route again before preparing deployment.";
      resetPreview();
      return;
    }
    showStep(plan);
    deploymentStatus.textContent = "Route ready. Servo speed can differ from the preview.";
  } catch (error) {
    deploymentIssue = error.message + " Simulate the route again before preparing deployment.";
    if (!owner.stopped) showStudioError(deploymentIssue);
    resetPreview(false);
  } finally {
    setupMotion = undefined;
    actionPending = false;
    updateControls();
  }
}, deploymentStatus);

hook("move", async () => {
  if (!currentStep || moving || get("route-targets").hidden) return;
  actionPending = true;
  moving = true;
  routeStopped = false;
  setupMotion = {kind:"program"};
  get("route-targets").hidden = true;
  get("move-result").textContent = "";
  const feedback = get("route-feedback");
  feedback.hidden = false;
  updateControls();
  try {
    while (currentStep && !routeStopped) {
      const {plan_id, index, count} = currentStep;
      showRouteFeedback();
      const active = {};
      for (const {follower, joint} of routeActions(currentStep)) {
        (active[follower ?? "A"] ??= []).push(joint);
      }
      drawScene(liveModels(), active, "physical");
      const response = await api("move", {plan_id, index});
      if (response.arms) acceptArms(response.arms);
      else connected(response.arm);
      drawScene(liveModels());
      for (const result of response.results ?? [response.result]) {
        const unit = result.joint === "gripper" ? "%" : "°";
        get("move-result").textContent += `Step ${index + 1} · ${result.follower ? result.follower + " · " : ""}${JOINTS[result.joint]} · measured ${result.measured.toFixed(2)}${unit}, target ${result.target.toFixed(2)}${unit}.\n`;
      }
      showStep({...response, count});
    }
    if (routeStopped) {
      await api("discard");
      showStep({});
      resetPreview();
      stepStatus.textContent = "Route stopped. Read the arm pose before preparing another route.";
    }
  } catch (error) {
    const t = await api("telemetry").catch(() => null);
    if (t?.arms) acceptArms(t.arms);
    const shownAlerts = surfaceWatchAlerts(t?.alerts, t?.arms ?? armSnapshots);
    drawPose(initialized?.model_pose ?? {});
    showStep({});
    resetPreview();
    stepStatus.textContent = error.message;
    if (!routeStopped && !shownAlerts) showStudioError(error.message);
  } finally {
    feedback.hidden = true;
    setupMotion = undefined;
    moving = false;
    actionPending = false;
    updateControls();
  }
}, stepStatus);

function showRouteFeedback(pose, live) {
  if (!currentStep || !moving || routeStopped) return;
  const {index, count} = currentStep;
  const actions = routeActions(currentStep);
  const status = `Running step ${index + 1}/${count} · ${actions.map(targetText).join(" · ")}.`;
  if (stepStatus.textContent !== status) stepStatus.textContent = status;
  const readings = actions.map(({follower, joint}) => ({
    follower, joint, target: (follower ? armSnapshots[follower]?.pose : pose)?.[joint + ".pos"],
  }));
  const drive = actions.flatMap(({follower, joint}) => {
    const feedback = armSnapshots[follower ?? "A"]?.feedback?.[joint];
    if (!feedback || performance.now() - feedback.sampled_at > 1500) return [];
    return [`${follower ?? "A"} · ${JOINTS[joint]} · drive duty ${feedback.drive_pct.toFixed(1)}% · phase current ${feedback.current_mA.toFixed(0)}mA · ${feedback.voltage.toFixed(2)}V · ${feedback.temperature}°C · status 0x${feedback.status.toString(16)}`];
  });
  get("route-feedback").textContent = live && readings.every(({target}) => Number.isFinite(target))
    ? `Live encoder readings · ${readings.map(targetText).join(" · ")}${drive.length ? " · " + drive.join(" · ") : ""}`
    : "Waiting for live encoder feedback…";
}

async function handleStopMotion() {
  routeStopped = true;
  if (setupMotion) setupMotion.stopped = true;
  programArmTeleop?.clearInputs?.();
  programArmTeleop?.disarmHardware?.("Arm keyboard stopped.");
  lekiwiUI?.disarmArmTeleop?.("Arm keyboard stopped.");
  if (currentStep) stepStatus.textContent = "Stopping route…";
  const watchMessage = get("studio-watch-message");
  if (watchMessage) watchMessage.textContent = "Stopping watch hold…";
  stoppingWatchHold = true;
  try {
    const res = await api("stop");
    if (res?.arms) acceptArms(res.arms);
    if (res && Object.hasOwn(res, "base")) lekiwiUI?.setBaseStatus?.(res.base);
    surfaceWatchAlerts(res?.alerts, res?.arms);
  } finally {
    stoppingWatchHold = false;
    updateControls();
  }
}
hook("stop-motion", handleStopMotion, stepStatus);
hook("stop-watch-hold", handleStopMotion);

hook("discard", async () => {
  await api("discard");
  showStep();
  programStatus.textContent = "Remaining steps discarded.";
});

function listing() {
  return JSON.parse(localStorage.getItem(key) || "[]");
}
function routeToPython(route) {
  return validateRoute(route).map(step => step.joint === "gripper"
    ? `grip(${step.position_pct})`
    : `move(${JSON.stringify(step.joint)}, ${step.offset_deg})`).join("\n") + "\n";
}

function migrateSavedMoveSets() {
  const oldKey = "so101-route-lab:move-sets:v1";
  const old = localStorage.getItem(oldKey);
  if (!old) return;
  const drafts = JSON.parse(old);
  const programs = listing();
  for (const draft of drafts) {
    if (typeof draft?.name !== "string" || !draft.name.trim()) throw new Error("Invalid saved move set name.");
    const text = routeToPython(draft);
    let name = draft.name;
    let copy = 2;
    while (programs.some(program => program.name === name && program.text !== text)) {
      name = `${draft.name} (${copy++})`;
    }
    if (!programs.some(program => program.name === name)) programs.push({name, text});
  }
  localStorage.setItem(key, JSON.stringify(programs));
  localStorage.removeItem(oldKey);
}

function listPrograms(selected = "") {
  const programs = listing();
  programLibrary.replaceChildren(new Option(programs.length ? "Choose a program…" : "No saved programs", ""));
  for (const item of programs) programLibrary.add(new Option(item.name, item.name));
  selectStudioValue(programLibrary, selected);
  updateSavedProgramActions();
}
hook("program-save", async () => {
  const name = get("program-name").value.trim();
  if (!name) throw new Error("Enter a program name.");
  const programs = listing();
  const existing = programs.findIndex(item => item.name === name);
  if (existing >= 0 && !await confirmAction(`Replace “${name}”?`)) return;
  if (existing >= 0) programs[existing].text = code.value;
  else programs.push({name, text: code.value});
  localStorage.setItem(key, JSON.stringify(programs));
  get("program-name").value = name;
  markProgramClean();
  listPrograms(name);
  programStatus.textContent = `Saved “${name}” in this browser.`;
});
function markProgramClean() {
  cleanProgram = {text: code.value, name: get("program-name").value};
}

function openCode(text, name) {
  if (code.readOnly) throw new Error("Finish or discard the active deployment first.");
  if (pythonEditor) pythonEditor.setValue(text);
  else {
    code.value = text;
    code.dispatchEvent(new Event("input"));
  }
  get("program-name").value = name.slice(0, 60);
}

const savedProgramsDialog = get("saved-programs-dialog");
const savedProgramsStatus = get("saved-programs-status");
function updateSavedProgramActions() {
  get("program-open").disabled = get("program-delete").disabled = !programLibrary.value;
}
programLibrary.onchange = updateSavedProgramActions;
get("saved-programs").onclick = () => {
  savedProgramsStatus.textContent = "";
  try {
    listPrograms(programLibrary.value);
  } catch {
    savedProgramsStatus.textContent = "Could not read saved programs.";
  }
  savedProgramsDialog.showModal();
};
hook("program-open", () => {
  const saved = listing().find(item => item.name === programLibrary.value);
  if (!saved) throw new Error("Choose a saved program.");
  openCode(saved.text, saved.name);
  markProgramClean();
  savedProgramsDialog.close();
}, savedProgramsStatus);
hook("program-delete", async () => {
  const name = programLibrary.value;
  if (!name || !await confirmAction(`Delete “${name}” from this browser?`)) return;
  localStorage.setItem(key, JSON.stringify(listing().filter(item => item.name !== name)));
  listPrograms();
  savedProgramsStatus.textContent = `Deleted “${name}”.`;
}, savedProgramsStatus);
function downloadPython(source, filename) {
  const url = URL.createObjectURL(new Blob([source], {type: "text/plain"}));
  const link = document.createElement("a");
  link.download = filename + ".py";
  link.href = url;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
hook("program-download", async () => {
  const filename = get("program-name").value.replace(/[^\w-]/g, "-") || "my-route";
  const result = await exportWithBenchReview(api, "export-configurations", {mode: activeMode}, confirmAction);
  if (!result) return;
  const {configurations} = result;
  downloadPython(armConfigSource(code.value, configurations), filename);
});
const exportDialog = get("export-dialog");
const exportStatus = get("export-status");
const exportCode = get("export-code");
const exportFrame = get("export-frame");
const exportLoading = get("export-loading");
let exportEditor, exportGeneration = 0;

get("generate-function").onclick = async () => {
  const source = code.value;
  const generation = ++exportGeneration;
  const isCurrent = () => generation === exportGeneration && exportDialog.open;
  exportStatus.textContent = "";
  exportFrame.hidden = true;
  exportLoading.hidden = false;
  get("copy-function").disabled = get("download-function").disabled = true;
  exportDialog.showModal();
  try {
    const result = await exportWithBenchReview(api, "export-lerobot", {source, label: "A", mode: activeMode}, confirmAction);
    if (!result) { if (isCurrent()) exportDialog.close(); return; }
    const {code: generated} = result;
    if (!isCurrent()) return;
    exportCode.value = generated;
    exportFrame.hidden = false;
    if (exportEditor) {
      exportEditor.setValue(generated);
      exportEditor.clearHistory();
    } else {
      exportEditor = attachPythonEditor(exportCode, {escape: () => exportDialog.close()});
      exportFrame.classList.toggle("enhanced", Boolean(exportEditor));
    }
    exportEditor?.refresh();
    get("copy-function").disabled = get("download-function").disabled = false;
  } catch (error) {
    if (isCurrent()) { exportStatus.textContent = error.message; showStudioError(error.message); }
  } finally {
    if (isCurrent()) exportLoading.hidden = true;
  }
};

function generatedCode() {
  return exportEditor?.getValue() ?? exportCode.value;
}

hook("copy-function", async () => {
  try {
    await navigator.clipboard.writeText(generatedCode());
    if (exportDialog.open) exportStatus.textContent = "Copied.";
  } catch {
    if (!exportDialog.open) return;
    if (exportEditor) {
      exportEditor.focus();
      exportEditor.execCommand("selectAll");
    } else {
      exportCode.focus();
      exportCode.select();
    }
    exportStatus.textContent = "Code selected. Copy it with Ctrl+C or Command+C.";
  }
}, exportStatus);
hook("download-function", () => {
  const filename = get("program-name").value.replace(/\W+/g, "_").replace(/^\d/, "_$&") || "my_route";
  downloadPython(generatedCode(), filename + "_lerobot");
}, exportStatus);
hook("program-import", () => get("program-file").click());
get("program-file").onchange = async event => {
  const file = event.target.files[0];
  event.target.value = "";
  if (!file) return;
  try {
    if (file.size > 16020000) throw new Error("This file is too large.");
    let text = await file.text();
    if (/\.json$/i.test(file.name)) text = routeToPython(JSON.parse(text));
    const executable = armConfigExecutableSource(text);
    const configurations = armConfigFromSource(text);
    if (configurations) {
      const labels = Object.keys(configurations).filter(label => configurations[label].bench_map);
      const expected_bench_maps = {};
      if (labels.length) {
        const settings = await api("settings");
        for (const label of labels) expected_bench_maps[label] = settings.bench_maps?.[label] ?? null;
      }
      const replacements = labels.filter(label => expected_bench_maps[label]);
      if (replacements.length && !await confirmAction(`Replace the saved tabletop estimates for Arm ${replacements.join(" and Arm ")} with the imported unverified estimates?`, "Replace estimates")) return;
      await api("config-import", {bundle: {schema_version: 1, arms: configurations},
        replace: replacements.length > 0, expected_bench_maps});
    }
    openCode(executable, file.name.replace(/\.(py|json)$/i, ""));
  } catch (error) {
    programStatus.textContent = error.message;
    showStudioError(error.message);
  }
};

function refreshConnectionBadge() {
  const labels = Object.keys(armSnapshots).sort();
  const baseConnected = Boolean(lekiwiUI?.isBaseConnected?.());
  const status = labels.length && baseConnected
    ? `Connected · ${labels.join(" and ")} + LeKiwi base`
    : baseConnected
      ? "Connected · LeKiwi base"
      : labels.length
        ? `Connected · ${labels.join(" and ")}`
        : "Browser simulator";
  if (get("connection").textContent !== status) get("connection").textContent = status;
}
function syncLeKiwiLayout(resyncWorkflow = true) {
  const inLeKiwi = activeMode === "lekiwi";
  const scope = inLeKiwi ? (lekiwiUI?.getScope?.() ?? "both") : "both";
  const hideArmSetup = inLeKiwi && scope === "chassis";
  const scopePicker = get("lekiwi-scope-picker");
  if (scopePicker) scopePicker.hidden = !inLeKiwi;
  const setupStages = document.querySelector(".setup-stages");
  const setupStep = document.querySelector(".setup-step");
  if (setupStages) setupStages.hidden = hideArmSetup;
  if (setupStep) setupStep.hidden = hideArmSetup;
  if (resyncWorkflow) setupWorkflow?.sync?.();
}
function acceptArms(arms) {
  armSnapshots = arms;
  setupWorkflow?.observe();
  initialized = arms.A;
  if (typeof refreshConnectionBadge === "function") refreshConnectionBadge();
  else {
    const labels = Object.keys(arms).sort();
    const status = labels.length ? `Connected · ${labels.join(" and ")}` : "Browser simulator";
    if (get("connection").textContent !== status) get("connection").textContent = status;
  }
  for (const label of ["A", "B"]) {
    const indicator = get("usb-status-" + label);
    const arm = arms[label];
    const text = arm ? (arm.torque_state === "unknown" ? "Torque unknown · Keep supported"
      : arm.torque_released === true && arm.torque_state === "off" && !arm.hold_unverified ? "Torque off"
      : arm.holding && !arm.hold_unverified ? (arm.at_rest ? "Holding torque · At rest" : "Holding torque · Away from rest") : arm.torque_state === "on" ? "Torque enabled · Hold not verified" : "Torque unknown · Keep supported") : "Disconnected";
    if (indicator.textContent !== text) indicator.textContent = text;
  }
  updateControls();
}
function connected(arm) {
  const label = "A";
  const arms = {...armSnapshots};
  if (arm) arms[arm.label] = arm;
  else delete arms[label];
  acceptArms(arms);
}

async function pollLivePose() {
  const status = get("live-pose-status");
  try {
    if (Object.keys(armSnapshots).length) {
      const previous = armSnapshots;
      const result = await api("telemetry");
      surfaceWatchAlerts(result.alerts, result.arms ?? (result.arm ? {[result.arm.label ?? "A"]: result.arm} : null));
      if (armSnapshots === previous && (result.arms || result.arm)) {
        if (result.arms) acceptArms(result.arms);
        else connected(result.arm);
        showRouteFeedback(result.arm?.pose, result.live);
        if (!simulating) {
          const active = result.active ?? {[result.arm?.label ?? "A"]: result.joints ?? (result.joint ? [result.joint] : [])};
          drawScene({...simulatedPoses, ...liveModels()}, active, "physical");
          setupWorkflow?.renderRest(setupMotion, armSnapshots, active, result.live);
        }
        lekiwiUI?.refreshArmPose?.();
        programArmTeleop?.sync?.();
        status.hidden = simulating;
        const source = result.live ? "Live encoder pose" : "Last measured pose";
        const details = Object.values(armSnapshots).map(arm => `${arm.label} ${arm.at_rest ? "at rest" : "away from rest"}`);
        const message = `${source} · ${details.join(" · ")}`;
        if (status.textContent !== message) status.textContent = message;
      }
    } else {
      status.hidden = true;
    }
  } catch {
    showRouteFeedback();
    status.hidden = false;
    status.textContent = "Live readings unavailable. Showing the last measured poses.";
  }
  setTimeout(pollLivePose, 300);
}
function mountArmCards(label) {
  for (const [kind, target] of [["controls", document.getElementById("component-" + label)],
    ["calibration", document.getElementById("calibration")], ["settings", document.getElementById("settings")]]) {
    const content = document.getElementById("arm-" + kind + "-template").content.cloneNode(true);
    const wrapper = document.createElement("div");
    wrapper.id = "arm-" + kind + "-" + label;
    wrapper.className = kind === "calibration" ? "arm-calibration-group" : "arm-" + kind;
    if (kind === "calibration") {
      wrapper.setAttribute("role", "group");
      wrapper.setAttribute("aria-labelledby", label + "-calibration-title");
    }
    wrapper.append(content);
    for (const element of wrapper.querySelectorAll("[data-field]")) element.id = label + "-" + element.dataset.field;
    for (const element of wrapper.querySelectorAll("[for], [aria-controls], [aria-labelledby]")) {
      for (const attribute of ["for", "aria-controls", "aria-labelledby"]) {
        if (element.hasAttribute(attribute)) element.setAttribute(attribute,
          element.getAttribute(attribute).split(" ").map(id => label + "-" + id).join(" "));
      }
    }
    for (const heading of wrapper.querySelectorAll("h2")) heading.tabIndex = -1;
    for (const help of wrapper.querySelectorAll("[data-help-view]")) help.dataset.helpComponent = label;
    target.append(wrapper);
  }
}

function updateComponentCards() {
  const locked = calibrating || actionPending || compiling || simulating || Boolean(currentStep) || moving;
  const labels = activeMode === "dual" ? ["A", "B"] : ["A"];
  get("component-count").textContent = labels.filter(label => armSnapshots[label]).length + " of " + labels.length + " connected";
  for (const label of ["A", "B"]) {
    const card = get("component-" + label);
    card.hidden = !labels.includes(label);
    get("component-title-" + label).textContent = activeMode === "dual" ? (label === "A" ? "Right arm · A" : "Left arm · B") : "Arm A";
    get("component-servo-" + label).textContent = "Servo settings · " + (armSnapshots[label] ? servoSummaries[label] ?? "Read from motors" : "Not checked");
    const file = settings?.profiles[label]?.calibration_file;
    get("component-calibration-" + label).textContent = "Calibration file · " + (file ? file.split(/[/\\]/).at(-1) : "None selected");
    card.dataset.connected = Boolean(armSnapshots[label]);
    for (const button of card.querySelectorAll("[data-component-action]")) {
      button.disabled = locked || (button.dataset.componentAction === "connect" && (Boolean(armSnapshots[label]) || !hostedArm.supportsUSB));
      if (button.dataset.componentAction === "connect") button.textContent = armSnapshots[label] ? "Connected" : "Connect USB";
    }
  }
}
for (const button of document.querySelectorAll("[data-component-action]")) {
  button.onclick = () => {
    const label = button.dataset.component, action = button.dataset.componentAction, card = armCards.get(label);
    card.controls.hidden = false;
    get("component-controls-trigger-" + label).setAttribute("aria-expanded", "true");
    if (action === "connect") document.getElementById(label + "-connect-usb").click();
    else card.controls.scrollIntoView({block: "nearest"});
  };
}

const armCards = new Map();
function createArmCards(label, data) {
  const armId = label;
  const get = id => document.getElementById(armId + "-" + id);
  let initialized, settings = data, lastCalibrationError = false;
  const armStatus = get("arm-status"), calStatusMessage = get("cal-status-message");
  const settingsStatus = get("settings-status"), calibrationLibrary = get("cal-library");
  const armApi = (action, data = {}) => api(action, {...data, label: armId});
  const calibrationPoseGuide = createManualPoseGuide(get, "cal-pose");
  const armName = () => activeMode === "dual" ? (armId === "A" ? "Right arm · A" : "Left arm · B") : "Arm A";
  function hook(id, fn, status = armStatus) {
    get(id).onclick = async () => {
      try { return await fn(); } catch (error) {
        status.textContent = error.message;
        if (!isCancelledUsbChoice(id, error)) showStudioError(`Arm ${label} · ${error.message}`);
        return false;
      }
    };
  }
  function connected(arm) {
    const arms = {...armSnapshots};
    if (arm) arms[armId] = arm;
    else delete arms[armId];
    acceptArms(arms);
  }
  function armAction(id, fn, status = armStatus) {
    hook(id, async () => {
      actionPending = true;
      updateControls();
      try {
        await fn();
      } finally {
        actionPending = false;
        updateControls();
      }
    }, status);
  }
  const armLabel = () => ({label: armId});
  armAction("read-torque", async () => {
    try {
      const arm = await armApi("read-torque");
      connected(arm);
      armStatus.textContent = arm.torque_state === "off" ? "All six torque registers read off. Keep the arm supported."
        : arm.torque_state === "on" ? "All six torque registers read on. Position holding is not verified; keep the arm supported."
        : "Motor torque states are mixed or unknown. Keep the arm supported.";
    } catch (error) { if (error.arm) connected(error.arm); throw error; }
  });
  armAction("read-pose", async () => {
    connected(await armApi("read-pose"));
    resetPreview();
    previewStatus.textContent = "Preview updated from the arm. Run your program from this pose.";
    armStatus.textContent = "Read all six joints and updated the 3D starting pose.";
  });
  armAction("hold-pose", async () => {
    if (!await confirmAction(`Hold the current pose of ${armName()}? Keep the arm supported while current encoder goals are written, checked, and torque is enabled on all six motors. Torque can settle the arm. Remove supports from the movement path only after hold is verified.`, "Enable holding torque", {kind: "support", pose: armSnapshots[label]?.model_pose})) return;
    connected(await armApi("hold-pose", {confirmed: true}));
    armStatus.textContent = "Holding torque verified on all six motors. Check the arm holds its pose, then clear supports from the full test path before saving rest or moving.";
  });
  armAction("save-rest", async () => {
    if (!await confirmAction(`Save the current position of ${armName()} as its rest pose?`, "Save rest", {kind: "support", pose: armSnapshots[label]?.model_pose})) return;
    connected(await armApi("save-rest"));
    armStatus.textContent = "Saved the current position as rest for this follower.";
  });
  armAction("return-rest", async () => {
    const owner = setupMotion = {label, kind:"rest"};
    setupWorkflow?.renderRest(owner, armSnapshots, {}, false);
    updateControls();
    try {
      const plan = await armApi("prepare-rest");
      if (owner.stopped) { armStatus.textContent = "Return to rest stopped. Review a fresh return before moving."; return; }
      connected(plan.arm);
      if (!plan.token) {
        armStatus.textContent = "The arm is already at rest.";
        return;
      }
      const order = plan.steps ? plan.steps.map((step, index) => `${index + 1}. ${JOINTS[step.joint]} → ${step.target.toFixed(2)}${step.joint === "gripper" ? "%" : "°"} (raw ${step.raw_target})`).join("\n") : plan.joints.map(joint => JOINTS[joint]).join(", ");
      if (!await confirmAction(`${armName()} will move to its rest pose, one joint at a time in steps of at most 3° / 3 percentage points:\n${order}\nConfirm the entire path is clear before continuing.`)) {
        armStatus.textContent = "Return to rest cancelled.";
        return;
      }
      if (owner.stopped) return;
      returningToRest = moving = true;
      resetPreview();
      armStatus.textContent = "Returning to rest…";
      connected(await armApi("return-rest", {token: plan.token, confirmed: true}));
      drawScene(liveModels());
      armStatus.textContent = "The arm reached its rest pose. Preview your route again before deployment.";
    } finally {
      returningToRest = moving = false;
      setupMotion = undefined;
    }
  });
  hook("stop-rest", async () => {
    if (setupMotion) setupMotion.stopped = true;
    const res = await armApi("stop");
    if (res && Object.hasOwn(res, "base")) lekiwiUI?.setBaseStatus?.(res.base);
    armStatus.textContent = "Stop requested.";
  }, armStatus);
  armAction("disconnect", async () => {
    if (!await confirmAction(`Support ${armName()} before disconnecting. Continue?`, "Disconnect", {kind: "support", pose: armSnapshots[label]?.model_pose})) return;
    const result = await armApi("disconnect");
    if (result?.arms) acceptArms(result.arms);
    else connected();
    if (result && Object.hasOwn(result, "base")) lekiwiUI?.setBaseStatus?.(result.base);
    showStep();
    resetPreview();
    previewStatus.textContent = "Follower disconnected. Preview again before deploying.";
    get("pose-sample").textContent = "";
    armStatus.textContent = "Arm disconnected.";
  });
  armAction("cal-read", async () => {
    const result = await armApi("cal-read", armLabel());
    get("cal-name").value = result.name;
    get("cal-text").value = result.text;
    calFilesStatus.textContent = "Review the readback, then save a copy if needed.";
    get("cal-text").focus();
  }, calStatusMessage);
  armAction("cal-apply", async () => {
    if (!await confirmAction(`Restore the assigned calibration file to ${armName()}? Support this arm before continuing because torque will be released.`, "Restore calibration", {kind: "support", pose: armSnapshots[label]?.model_pose})) return;
    calStatusMessage.textContent = (await armApi("cal-apply", {...armLabel(), confirmed: true})).message;
    setupWorkflow?.calibrated(label);
  }, calStatusMessage);
  armAction("cal-start", async () => {
    if (!await confirmAction(`Calibrate ${armName()}? Support this arm. Calibration releases torque and requires moving its joints by hand. Match the midpoint reference after torque is off.`, "Start calibration", {kind: "midpoint"})) return;
    lastCalibrationError = false;
    await armApi("cal-start", {...armLabel(), confirmed: true});
    calibrating = true;
    updateControls();
    pollCalibration();
  }, calStatusMessage);
  hook("cal-next", async () => {
    get("cal-next").disabled = true;
    await armApi("cal-next");
  }, calStatusMessage);
  hook("cal-cancel", async () => {
    get("cal-cancel").disabled = true;
    await armApi("cal-cancel");
  }, calStatusMessage);

  async function pollCalibration() {
    try {
      const {phase, message, sample, file} = await armApi("cal-status");
      calStatusMessage.textContent = message;
      if (phase === "error" && !lastCalibrationError) showStudioError(`Arm ${label} · ${message}`);
      lastCalibrationError = phase === "error";
      calibrationPoseGuide.show(["midpoint", "range"].includes(phase) ? phase : null);
      get("arm-sample").textContent = sample;
      calibrating = !["done", "error", "idle"].includes(phase);
      get("cal-controls").hidden = !calibrating;
      get("cal-next").textContent = phase === "range" ? "Save range" : "Capture midpoint";
      get("cal-next").disabled = !["midpoint", "range"].includes(phase);
      get("cal-cancel").disabled = !calibrating;
      updateControls();
      if (phase === "done" && hostedArm.mode !== "bridge") {
        showSettings(await armApi("settings"), file ?? calibrationLibrary.value);
        setupWorkflow?.calibrated(label);
        updateControls();
      }
    } catch (error) {
      calStatusMessage.textContent = error.message;
      if (!lastCalibrationError) showStudioError(`Arm ${label} · ${error.message}`);
      lastCalibrationError = true;
    }
    if (calibrating) setTimeout(pollCalibration, 400);
  }

  const profileFields = {id: "profile-id"};
  for (const [joint, name] of Object.entries(JOINTS)) {
    const id = "direction-" + joint;
    const label = document.createElement("label");
    label.htmlFor = armId + "-" + id;
    label.textContent = name + " direction";
    const select = document.createElement("select");
    select.id = id;
    select.add(new Option("Unverified", ""));
    select.add(new Option("Same (+1)", "1"));
    select.add(new Option("Reversed (−1)", "-1"));
    select.id = armId + "-" + id;
    get("joint-fields").append(label, select);
    profileFields[joint] = id;
  }
  function populateProfile() {
    if (!settings) return;
    const profile = settings.profiles[label];
    for (const [fieldName, id] of Object.entries(profileFields)) selectStudioValue(get(id), profile[fieldName]);
  }
  function assignedCalibration() {
    return settings?.profiles[label]?.calibration_file ?? "";
  }
  function showArmSetup() {
    const file = assignedCalibration();
    get("component-controls-title").textContent = armName() + " · Pose and rest";
    get("calibration-title").textContent = armName() + " · Calibration";
    get("settings-title").textContent = armName() + " · Settings";
    get("profile-save").setAttribute("aria-label", "Save arm " + armId + " profile");
    get("profile-actions").setAttribute("aria-label", "Arm " + armId + " profile actions");
    get("cal-follower").textContent = "";
    get("calibration-files-title").textContent = "Calibration files";
    get("cal-saved-title").textContent = armName() + " · Saved calibrations";
    get("cal-use").querySelector("span").textContent = "Use for arm " + armId;
    get("disconnect").setAttribute("aria-label", "Disconnect arm " + armId);
    get("return-rest").setAttribute("aria-label", "Return arm " + armId + " to rest");
    get("save-rest").setAttribute("aria-label", "Save arm " + armId + " pose as rest");
    get("read-pose").setAttribute("aria-label", "Read arm " + armId + " pose");
    get("profile-calibration").textContent = file ? file.split(/[/\\]/).at(-1) : "None selected";
    get("profile-calibration").title = file;
    get("cal-default").hidden = !file;
    get("cal-name").placeholder = "follower-" + label.toLowerCase();
    get("connection-instructions").textContent = "";
    get("calibration-instructions").textContent = Object.keys(armSnapshots).length
      ? "Support and disconnect all connected arms before changing calibration."
      : "";
  }
  async function saveFollowerFields(label, fields) {
    const values = {...settings.profiles[label], ...fields};
    showSettings(await armApi("profile-save", {label, values}), calibrationLibrary.value);
    updateControls();
  }
  function showSettings(data, selection = calibrationLibrary.value) {
    settings = data;
    calibrationLibrary.replaceChildren(new Option("Select calibration…", ""));
    for (const name of data.files) calibrationLibrary.add(new Option(name, name));
    selectStudioValue(calibrationLibrary, selection || "");
    get("cal-view").disabled = !calibrationLibrary.value;
    showArmSetup();
    tuningUI.update(data);
  }
  hook("profile-save", async () => {
    const values = Object.fromEntries(Object.entries(profileFields).map(([f, id]) => [f, get(id).value]));
    await saveFollowerFields(label, values);
    settingsStatus.textContent = `Follower ${label} saved.`;
  }, settingsStatus);
  hook("profile-remove", async () => {
    if (!await confirmAction(`Remove follower ${label}'s saved profile?`)) return;
    showSettings(await armApi("profile-remove", {label}), calibrationLibrary.value);
    populateProfile();
    updateControls();
    settingsStatus.textContent = `Follower ${label} removed.`;
  }, settingsStatus);
  const calFilesStatus = get("cal-files-status");
  get("cal-saved-dialog").addEventListener("close", () => get("cal-files").focus());
  hook("cal-saved", () => {
    get("cal-saved-status").textContent = "";
    get("cal-view").disabled = !calibrationLibrary.value;
    get("cal-saved-dialog").showModal();
  }, calFilesStatus);
  calibrationLibrary.onchange = () => {
    get("cal-view").disabled = !calibrationLibrary.value;
  };
  hook("cal-view", async () => {
    const name = calibrationLibrary.value;
    if (!name) throw new Error("Select a calibration file first.");
    get("cal-text").value = (await armApi("cal-view", {name})).text;
    get("cal-name").value = name.replace(/\.json$/i, "");
    get("cal-saved-dialog").close();
  }, get("cal-saved-status"));
  hook("cal-import", () => get("cal-file").click(), calFilesStatus);
  get("cal-file").onchange = async event => {
    const file = event.target.files[0];
    event.target.value = "";
    if (!file) return;
    try {
      if (file.size > 16384) throw new Error("Calibration file is too large.");
      get("cal-text").value = await file.text();
      get("cal-name").value = file.name.replace(/\.json$/i, "");
      calFilesStatus.textContent = "Save calibration to create a managed copy.";
    } catch (error) {
      calFilesStatus.textContent = error.message;
      showStudioError(`Arm ${label} · ${error.message}`);
    }
  };
  hook("cal-new", () => {
    get("cal-text").value = "";
    get("cal-name").value = "";
    get("cal-name").focus();
    calFilesStatus.textContent = "";
  }, calFilesStatus);
  hook("cal-save", async () => {
    const name = get("cal-name").value.trim();
    const replace = settings.files.some(file => file.toLowerCase() === (name + ".json").toLowerCase());
    if (replace && !await confirmAction("Replace this copy and archive the earlier version?")) return;
    showSettings(await armApi("cal-save", {name, text: get("cal-text").value, replace}), name + ".json");
    calFilesStatus.textContent = "Calibration copy saved.";
  }, calFilesStatus);
  armAction("cal-use", async () => {
    const file = calibrationLibrary.value;
    if (!file) throw new Error("Select a saved calibration file.");
    await saveFollowerFields(label, {calibration_file: "calibrations/" + file});
    calFilesStatus.textContent = `Assigned to follower ${label}. Use Restore saved calibration to write it to the arm.`;
  }, calFilesStatus);
  armAction("cal-default", async () => {
    await saveFollowerFields(label, {calibration_file: ""});
    calStatusMessage.textContent = "File assignment cleared. Servo settings will be read when connecting.";
  }, calStatusMessage);
  hook("cal-archive", async () => {
    const name = calibrationLibrary.value;
    if (!name || !await confirmAction(`Archive ${name}?`)) return;
    showSettings(await armApi("cal-archive", {name}));
    calFilesStatus.textContent = "Calibration copy archived.";
  }, calFilesStatus);

  async function connectArm() {
    rangeFaultUI.retry(label);
    setupWorkflow?.retry(label);
    let result;
    try { result = await hostedArm.connectUSB(label, activeMode); }
    catch (error) { rangeFaultUI.error(error); setupWorkflow?.failedConnection(label, error); throw error; }
    rangeFaultUI.result("connect", result);
    showSettings(await armApi("settings"));
    populateProfile();
    connected(result);
    resetPreview();
    armStatus.textContent = `Follower ${result.label} connected. Preview your route before deploying.`;
  }
  armAction("connect-usb", connectArm);


  get("verification-title").textContent = `Arm ${label} · Setup and test`;
  const verificationUI = createArmVerificationUI({label, get, api: armApi,
    onError(message) { showStudioError(`Arm ${label} · ${message}`); },
    onAlerts: surfaceWatchAlerts,
    onChange: () => setupWorkflow?.sync(),
    setBusy(value, action) {
      if (value && ["verification-preview","verification-run"].includes(action)) setupMotion = {label, kind:"test"};
      if (!value && setupMotion?.kind === "test") setupMotion = undefined;
      actionPending = value; updateControls();
    },
    setOpenPoseBusy(value) {
      setupMotion = value ? {label, kind:"reach"} : undefined;
      actionPending = value; updateControls();
    },
    onArm: connected,
    onOpenPoseRunStart: () => resetPreview(false),
    async prepare(target) {
      if (target === "connect") return connectArm();
      if (target === "hold") {
        if (!await confirmAction(`Support Arm ${label}. Enable holding torque at its current position? Keep supporting it until hold is verified, then remove supports from the movement path.`, "Hold current pose", {kind: "support", pose: armSnapshots[label]?.model_pose})) return;
        connected(await armApi("hold-pose", {confirmed: true}));
        resetPreview();
        return;
      }
      if (target === "save-rest") {
        connected(await armApi("read-pose"));
        if (!await confirmAction(`Save Arm ${label}'s current open pose as rest? The arm must hold this pose with the bench and supports clear of the movement path.`, "Save rest", {kind: "support", pose: armSnapshots[label]?.model_pose})) return;
        connected(await armApi("save-rest", {first_open_rest:true}));
        resetPreview();
        return;
      }
      selectView(target === "tuning" ? "settings" : "hardware");
      if (target === "rest") {
        get("component-controls").hidden = false;
        document.getElementById("component-controls-trigger-" + label).setAttribute("aria-expanded", "true");
        get("return-rest").focus();
      } else get("tuning-read").focus();
    },
    navigate(target) {
      setupWorkflow.navigateVerification(label, target);
    }});
  let benchViewer, benchVisible = false;
  const benchMap = createBenchMapUI({label, get, api:armApi,
    onError(message) { showStudioError(`Arm ${label} · Tabletop mapping: ${message}`); },
    viewer(estimate) {
      if (!benchVisible) return;
      try {
        benchViewer ||= createViewer(get("bench-viewer"), SO101_MODEL, null);
        benchViewer.scene([{label, pose:armSnapshots[label]?.model_pose ?? {}}]);
        benchViewer.benchEstimate(estimate);
      } catch (error) { get("bench-status").textContent = error.message; }
    },
    onChange(value) { actionPending = value; updateControls(); },
    onSkip() { document.getElementById("setup-next").click(); },
  });
  benchMap.visible = visible => {
    if (visible === benchVisible) return;
    benchVisible = visible;
    if (visible) benchMap.open(); else benchViewer?.benchEstimate(null);
  };
  const torqueReleaseUI = createTorqueReleaseUI({label,
    buttons: [get("release-torque"), get("verification-release-torque")],
    statuses: [get("torque-release-status"), get("verification-release-status")],
    api: armApi, confirm: confirmAction,
    setBusy(value) { actionPending = value; updateControls(); },
    onError(message) { showStudioError(`Arm ${label} · ${message}`); },
    onArm: connected,
    onReleaseStart() { verificationUI.invalidatePreparedMovements(); resetPreview(false); },
  });
  verificationUI.refresh().catch(error => { get("verification-status").textContent = error.message; });
  const tuningUI = createArmTuningUI({label: armId, get, api: armApi, onSettings: showSettings,
    getHealthProfile: () => (activeMode === "lekiwi" && label === "A" ? lekiwiUI?.getArmHealthProfile?.() : undefined),
    onError(message) { showStudioError(`Arm ${label} · ${message}`); },
    setBusy(value) { actionPending = value; updateControls(); }});
  for (const trigger of document.querySelectorAll('[id^="' + armId + '-"][data-studio-menu]')) {
    attachStudioDropdown(trigger, document.getElementById(trigger.getAttribute("aria-controls")));
  }
  for (const select of document.querySelectorAll('select[id^="' + armId + '-"]')) attachStudioSelect(select);
  showSettings(data);
  populateProfile();
  get("component-controls-close").onclick = () => {
    get("component-controls").hidden = true;
    document.getElementById("component-controls-trigger-" + armId).setAttribute("aria-expanded", "false");
    document.getElementById("component-controls-trigger-" + armId).focus();
  };
  function sync() {
    initialized = armSnapshots[armId];
    const locked = compiling || simulating || moving || calibrating || actionPending || Boolean(currentStep);
    const anyConnected = Object.keys(armSnapshots).length > 0;
    for (const id of ["connect-usb", "read-pose", "read-torque", "hold-pose", "disconnect", "save-rest", "return-rest"]) {
      get(id).disabled = locked || (id === "connect-usb" ? Boolean(initialized) || !hostedArm.supportsUSB : !initialized);
    }
    for (const id of ["cal-read", "cal-apply", "cal-start", "cal-default", "cal-use", "cal-save", "cal-archive", "profile-save", "profile-remove"]) {
      get(id).disabled = locked || anyConnected || (id === "cal-apply" && !assignedCalibration());
    }
    benchMap.sync(locked, Boolean(initialized), settings);
    tuningUI.sync(locked, Boolean(initialized));
    verificationUI.sync(locked, Boolean(initialized));
    torqueReleaseUI.sync(locked, Boolean(initialized), initialized);
    get("profile-id").disabled = locked;
    for (const joint of Object.keys(JOINTS)) get("direction-" + joint).disabled = locked;
    get("hold-pose").disabled ||= Boolean(initialized?.holding);
    get("rest-actions").hidden = !initialized && !returningToRest;
    get("stop-rest").hidden = !returningToRest || !initialized;
    get("pose-sample").textContent = initialized ? Object.entries(initialized.pose).map(([key, value]) =>
      JOINTS[key.replace(".pos", "")] + " " + value.toFixed(2) + (key === "gripper.pos" ? "%" : "°")).join("\n") : "";
    get("component-controls-close").disabled = locked;
    // Idle feedback only: supply sag during motion is explained on failures instead.
    const measuredConfig = settings?.measured_configs?.[armId];
    const healthProfile = activeMode === "lekiwi" && label === "A" ? lekiwiUI?.getArmHealthProfile?.() : undefined;
    const health = initialized && measuredConfig && typeof assessMotorHealth === "function"
      ? assessMotorHealth(measuredConfig, moving || initialized.moving ? {} : initialized.feedback,
        {now: performance.now(), medians: moving || initialized.moving ? {} : initialized.telemetry_medians, ...(healthProfile ? {profile: healthProfile} : {})}) : [];
    tuningUI.showHealth?.(health);
    servoSummaries[label] = initialized ? (measuredConfig && typeof summarizeMotorHealth === "function" ? summarizeMotorHealth(health) : "Read from motors") : "Not checked";
    get("servo-settings").textContent = servoSummaries[label];
    showArmSetup();
  }
  return {sync, benchMap, verification:verificationUI, invalidateReviewed: () => verificationUI.invalidatePreparedMovements(), setSettings: showSettings, invalidateOpenPose: () => verificationUI.invalidateOpenPose(), controls: get("component-controls"),
    calibration: document.getElementById("arm-calibration-" + armId),
    profile: document.getElementById("arm-settings-" + armId)};
}
const dualStarter = `def route(robot):
    robot.send_action({"A.wrist_roll.pos": -5, "B.wrist_roll.pos": 5})
    robot.send_action({"A.wrist_roll.pos": 0, "B.wrist_roll.pos": 0})
`;

function taskTitle(stage) {
  return stage.querySelector("[data-stage-action]").textContent.trim();
}

function showMode() {
  const dual = activeMode === "dual";
  const helpMode = dual ? "dual" : "single";
  get("mode-status").textContent = taskTitle(taskStages.get(activeMode));
  get("guide-model").setAttribute("aria-label", dual
    ? "Two SO-101 arms in the XLeRobot layout. Drag or use arrow keys to orbit."
    : "One SO-101 arm. Drag or use arrow keys to orbit.");
  get("viewer").setAttribute("aria-label", get("guide-model").getAttribute("aria-label"));
  get("guide-calibrate-step").textContent = dual ? "Connect, reach open pose and test each arm." : "Connect, reach open pose and test A.";
  get("guide-simulate-step").textContent = dual ? "Use A. and B. keys. Preview and save." : "Use A. keys. Preview and save.";
  get("development-status").hidden = STUDIO_RELEASE.channel !== "dev";
  get("component-B").hidden = !dual;
  get("codebook-dual-example").hidden = !dual;
  for (const section of get("codebook-panel").querySelectorAll("[data-mode]")) section.hidden = section.dataset.mode !== helpMode;
  updateCodebookMode(dual);
  for (const [label, card] of armCards) {
    card.controls.hidden = true;
    get("component-controls-trigger-" + label).setAttribute("aria-expanded", "false");
    card.calibration.hidden = card.profile.hidden = label === "B" && !dual;
  }
  updateControls();
  resetGuideDemo();
}

async function chooseMode(id) {
  selectStudioValue(modeSelector, activeMode);
  const stage = taskStages.get(id);
  if (!stage || id === activeMode) return;
  get("mode-message").textContent = "";
  if (stage.dataset.requires) {
    get("task-title").textContent = taskTitle(stage) + " · Coming soon";
    get("task-description").textContent = stage.querySelector("p").textContent;
    get("task-requirements").textContent = stage.dataset.requires;
    get("task-details").showModal();
    return;
  }
  if (modeSelector.disabled) return;
  if (id !== "dual" && armSnapshots.B) {
    get("mode-message").textContent = "Support and disconnect follower B before leaving two-follower mode.";
    return;
  }
  if ((activeMode === "lekiwi") !== (id === "lekiwi") && armSnapshots.A) {
    get("mode-message").textContent = "Support and disconnect follower A before switching into or out of LeKiwi mode.";
    return;
  }
  if (activeMode === "lekiwi" && id !== "lekiwi" && lekiwiUI?.isBaseConnected?.()) {
    get("mode-message").textContent = "Disconnect the LeKiwi base USB before switching away from LeKiwi mode.";
    return;
  }
  if (id === "lekiwi" && hostedArm.mode === "bridge") {
    get("mode-message").textContent = "LeKiwi mode uses direct USB. End the bridge session before switching.";
    return;
  }
  if (id === "dual" && hostedArm.mode === "bridge") {
    get("mode-message").textContent = "Two-follower mode uses direct USB. End the bridge session before switching.";
    return;
  }
  if (code.value !== cleanProgram.text || get("program-name").value !== cleanProgram.name) {
    const proceed = await confirmAction(
      "You have unsaved changes. Switching mode replaces the editor with the new starter. To keep your changes, cancel and save in Program.",
      "Switch mode",
    );
    if (!proceed) return;
  }
  activeMode = id;
  programArmTeleop?.clearInputs?.();
  programArmTeleop?.disarmHardware?.("Mode changed · USB arm control disarmed.");
  lekiwiUI?.disarmArmTeleop?.("Mode changed · USB arm control disarmed.");
  selectStudioValue(modeSelector, id);
  const dual = id === "dual";
  openCode(dual ? dualStarter : hostedPython.example, dual ? "two-followers" : "one-follower");
  markProgramClean();
  programStatus.textContent = "";
  previewStatus.textContent = "Starter loaded. Run it to see the route.";
  showMode();
  resetPreview();
}

for (const [id, stage] of taskStages) {
  if (id === "dual") {
    if (STUDIO_RELEASE.modes.includes("dual")) {
      delete stage.dataset.requires;
      stage.querySelector(".stage-status").textContent = "Development preview";
    } else {
      stage.dataset.requires = "Two-arm mode is being tested on the dev branch. It is Coming soon on the main site.";
      stage.querySelector(".stage-status").textContent = "Coming soon";
    }
  }
  if (id === "lekiwi") {
    if (STUDIO_RELEASE.modes.includes("lekiwi")) {
      delete stage.dataset.requires;
      stage.querySelector(".stage-status").textContent = STUDIO_RELEASE.channel === "dev" ? "Development preview" : "Available now";
    } else {
      stage.dataset.requires = "LeKiwi mode is being tested on the dev branch. It is Coming soon on the main site.";
      stage.querySelector(".stage-status").textContent = "Coming soon";
    }
  }
  const title = taskTitle(stage) + (stage.dataset.requires ? " · Coming soon" : "");
  const option = new Option(title, id);
  option.disabled = Boolean(stage.dataset.requires);
  modeSelector.add(option);
  stage.querySelector("[data-stage-action]").onclick = () => {
    if (!stage.dataset.requires) {
      selectView("setup");
      get("robot-mode-trigger").focus();
    }
    return chooseMode(id);
  };
}
modeSelector.onchange = () => chooseMode(modeSelector.value);

async function boot() {
  code.value = hostedPython.example;
  get("program-name").value = "one-follower";
  markProgramClean();
  pythonEditor = attachPythonEditor(code, {
    preview: () => get("preview").click(),
    escape: () => get("expand-editor").focus(),
    dualFollower: () => activeMode === "dual",
  });
  get("editor-frame").classList.toggle("enhanced", Boolean(pythonEditor));
  updateLineNumbers();
  settings = await api("settings");
  for (const label of ["A", "B"]) {
    mountArmCards(label);
    armCards.set(label, createArmCards(label, settings));
  }
  try {
    migrateSavedMoveSets();
  } catch {
    programStatus.textContent = "Previous move sets could not be imported.";
  }
  try {
    listPrograms();
  } catch {
    programStatus.textContent = "Browser storage is unavailable. You can download your program.";
  }
  setupWorkflow = createStudioSetupWorkflow();
  setupWorkflow.observe();
  if (typeof createStudioLeKiwiUI === "function") {
    let lastBaseStateKey = "";
    lekiwiUI = createStudioLeKiwiUI({
      api, get, confirmAction, showStudioError,
      onBuildChanged: () => { if (activeMode === "lekiwi") updateControls(); },
      onScopeChanged: () => { if (activeMode === "lekiwi") updateControls(); },
      onBaseStatusChanged: base => {
        refreshConnectionBadge();
        const key = `${Boolean(base?.connected)}:${Boolean(base?.voltage_unsafe)}:${Boolean(base?.needs_velocity_mode)}:${Boolean(base?.driving)}:${Boolean(base?.standalone)}`;
        if (key !== lastBaseStateKey) {
          lastBaseStateKey = key;
          updateControls();
        }
      },
      onStopAll: () => handleStopMotion(),
      isArmMoving: () => Boolean(moving || setupMotion || returningToRest || calibrating || actionPending || currentStep || programArmTeleop?.isHardwareBusy?.() || lekiwiUI?.isArmJogging?.()),
      isArmConnected: () => Boolean(armSnapshots.A),
      getArmPose: () => armSnapshots.A?.model_pose ?? {},
      getArmSnapshot: () => armSnapshots.A ?? null,
      onArmSnapshot: arms => { if (arms) acceptArms(arms); },
      onArmJogged: label => {
        resetPreview(false);
        armCards.get(label)?.invalidateReviewed?.();
        armCards.get(label)?.invalidateOpenPose?.();
      },
      onRefreshArm: () => api("telemetry").then(t => { if (t?.arms) acceptArms(t.arms); surfaceWatchAlerts(t?.alerts, t?.arms); }).catch(() => {}),
    });
  }
  const programArmHost = get("arm-teleop-panel");
  if (programArmHost && typeof createStudioArmTeleopUI === "function") {
    programArmTeleop = createStudioArmTeleopUI({
      container: programArmHost,
      idPrefix: "arm-teleop",
      api,
      confirmAction,
      showStudioError,
      getArmLabel: () => setupWorkflow?.selected?.() ?? "A",
      getArmSnapshot: () => armSnapshots[setupWorkflow?.selected?.() ?? "A"] ?? null,
      isHardwareBlocked: () => Boolean(moving || setupMotion || returningToRest || calibrating || actionPending || compiling || simulating || currentStep || lekiwiUI?.isBaseDriving?.()),
      onArmPoseChanged: (pose, highlight) => {
        const label = setupWorkflow?.selected?.() ?? "A";
        if (!armSnapshots[label] && !simulating) {
          simulatedPoses[label] = pose;
          drawScene({...simulatedPoses, ...liveModels()}, highlight?.joints?.length ? {[label]: highlight.joints} : {}, highlight?.mode);
        }
      },
      onArmSnapshot: arms => { if (arms) acceptArms(arms); },
      onArmJogged: label => {
        resetPreview(false);
        armCards.get(label)?.invalidateReviewed?.();
        armCards.get(label)?.invalidateOpenPose?.();
      },
      onRefreshArm: () => api("telemetry").then(t => { if (t?.arms) acceptArms(t.arms); surfaceWatchAlerts(t?.alerts, t?.arms); }).catch(() => {}),
      onStopAll: () => handleStopMotion(),
      isVisible: () => activeMode !== "lekiwi" && !get("setup").hidden && !get("setup-program").hidden && !get("viewer-panel").hidden,
      defaultKeyboardEnabled: false,
    });
    const tickProgramArm = now => {
      const dt = programArmLastMs ? Math.min(0.1, (now - programArmLastMs) / 1000) : 0;
      programArmLastMs = now;
      programArmTeleop?.tick?.(now, dt);
      programArmRaf = requestAnimationFrame(tickProgramArm);
    };
    programArmRaf = requestAnimationFrame(tickProgramArm);
  }
  if (typeof enhanceStudioInputFields === "function") enhanceStudioInputFields(document);
  render = createViewer(get("viewer"), SO101_MODEL);
  showMode();
  drawPose({});
  const views = {"#codebook": "program", "#simulation": "program", "#coming-soon": "roadmap", "#about": "about"};
  selectView(views[location.hash] ?? "setup");
  if (location.hash === "#codebook") setCodebook(true);
  pollLivePose();

  updateControls();
}

function startLimitPreview(payload) {
  get("studio").hidden = true;
  get("limit-preview").hidden = false;
  const status = get("limit-status");
  const {rest, ranges} = JSON.parse(payload);
  const joints = Object.keys(JOINTS);
  if (!rest || !Array.isArray(ranges) || ranges.length !== joints.length ||
      !joints.every(joint => Number.isFinite(rest[joint]) &&
        ranges.filter(range => range.joint === joint).length === 1) ||
      !ranges.every(({min, max, low, high}) =>
        [min, max, low, high].every(Number.isFinite) && min <= max)) {
    throw new Error("The preview needs a saved rest pose and calibrated limits for all six joints.");
  }

  get("limit-viewer").firstElementChild.append(get("camera"));
  get("limit-viewer").append(get("viewer"), motorStatus);
  const draw = createViewer(get("viewer"), SO101_MODEL);
  const selection = get("limit-joint");
  const play = get("play-limits");
  const stop = get("stop-limits");
  const format = (value, joint) => value.toFixed(2) + (joint === "gripper" ? "%" : "°");
  let frame = 0;

  for (const {joint, min, max} of ranges) {
    selection.add(new Option(JOINTS[joint], joint));
    const item = document.createElement("li");
    item.textContent = `${JOINTS[joint]} · ${format(min, joint)} to ${format(max, joint)}`;
    get("limit-ranges").append(item);
  }

  function reset(message) {
    cancelAnimationFrame(frame);
    draw(rest);
    motorStatus.hidden = true;
    play.disabled = selection.disabled = false;
    stop.disabled = true;
    status.textContent = message;
  }

  play.onclick = () => {
    const selected = ranges.filter(({joint}) => selection.value === "all" || selection.value === joint);
    const segments = selected.flatMap(({joint, min, max, low, high}) => [
      {joint, from: rest[joint], to: low, label: `Minimum ${format(min, joint)}`},
      {joint, from: low, to: rest[joint], label: "Return to saved rest"},
      {joint, from: rest[joint], to: high, label: `Maximum ${format(max, joint)}`},
      {joint, from: high, to: rest[joint], label: "Return to saved rest"},
    ]);
    let index = 0;
    let started;
    play.disabled = selection.disabled = true;
    stop.disabled = false;

    function tick(now) {
      const {joint, from, to, label} = segments[index];
      if (started === undefined) {
        started = now;
        motorStatus.textContent = JOINTS[joint];
        motorStatus.hidden = false;
        status.textContent = label;
      }
      const elapsed = now - started;
      const progress = Math.min(elapsed / 650, 1);
      draw({...rest, [joint]: from + (to - from) * progress}, {joint, mode: "simulation"});
      if (elapsed >= 1000) {
        index++;
        started = undefined;
        if (index === segments.length) {
          reset("Preview complete. All six joints are shown at saved rest.");
          return;
        }
      }
      frame = requestAnimationFrame(tick);
    }

    frame = requestAnimationFrame(tick);
  };
  stop.onclick = () => reset("Preview stopped at saved rest.");
  reset("Ready at the saved rest pose.");
}

for (const trigger of document.querySelectorAll("[data-studio-menu]")) {
  attachStudioDropdown(trigger, get(trigger.getAttribute("aria-controls")));
}
for (const select of document.querySelectorAll("select:not(#setup-arm)")) {
  attachStudioSelect(select);
}

const limitPayload = new URLSearchParams(location.hash.slice(1)).get("limit-preview");
if (limitPayload !== null) {
  try {
    startLimitPreview(limitPayload);
  } catch (error) {
    get("limit-status").textContent = error.message;
  }
} else {
  boot().catch(error => { programStatus.textContent = error.message; });
}
