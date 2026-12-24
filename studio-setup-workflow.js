"use strict";

function createStudioSetupWorkflow() {
  let selected = "A", next, dockOwner, restoreViewport;
  const arms = new Map();
  const stages = [...document.querySelectorAll("[data-setup-stage]")];
  const disconnects = [...document.querySelectorAll("[data-disconnect-arm]")];
  const armButtons = [...document.querySelectorAll("[data-setup-arm]")];
  const title = get("setup-title"), primary = get("setup-next");
  const setText = (node, text) => { if (node.textContent !== text) node.textContent = text; };

  function disclosure(summary, ...children) {
    const details = document.createElement("details"), label = document.createElement("summary");
    details.className = "setup-disclosure";
    label.textContent = summary;
    details.append(label, ...children);
    return details;
  }
  for (const [label, card] of armCards) {
    const root = document.createElement("div");
    const [verification, ...remaining] = card.calibration.children;
    const bench = card.benchMap ? remaining.shift() : null;
    const [calibration, files] = remaining;
    const library = disclosure("Saved calibration files", files);
    const cal = disclosure("New calibration or restore", calibration, library);
    const maintenance = disclosure("Torque, pose and rest", get("component-" + label), get(label + "-reach-open-pose"));
    const tuning = disclosure("Motor tuning and arm profile", card.profile);
    root.append(verification, cal, maintenance, tuning);
    if (bench) root.append(bench);
    get("setup-arms").append(root);
    arms.set(label, {label, card, root, verification, library, cal, maintenance, tuning, bench, session:createSetupSession()});
    if (bench) bench.ontoggle = () => sync();
    cal.ontoggle = () => sync();
  }
  const program = get("program"), deployment = get("deployment");
  get("setup-program").append(program, deployment);
  for (const panel of [program, deployment]) {
    panel.removeAttribute("role");
    panel.removeAttribute("aria-labelledby");
    panel.hidden = false;
  }
  const arm = () => arms.get(selected);
  const control = id => get(selected + "-" + id);
  const locked = () => Boolean(setupMotion || moving || calibrating || actionPending || compiling || simulating || currentStep);
  function visit(stage, label = selected, focus = true) {
    if (locked() || !arms.has(label) || (label === "B" && activeMode !== "dual")) return;
    const previous = arm();
    if (label !== selected || previous.session.stage !== stage) {
      previous.card.invalidateReviewed();
      if (typeof programArmTeleop !== "undefined" && programArmTeleop) {
        programArmTeleop.clearInputs?.();
        programArmTeleop.disarmHardware?.("Active arm or stage changed · USB arm control disarmed.");
      }
    }
    selected = label;
    arm().session.stage = stage;
    sync();
    if (focus) title.focus();
    if (stage === "program") pythonEditor?.refresh();
  }
  function openMaintenance(label, part) {
    const item = arms.get(label);
    if (part === "tuning") {
      item.tuning.open = true;
      const target = get(label + "-tuning-read");
      (target.disabled ? item.tuning.children[0] : target).focus();
    } else {
      item.maintenance.open = true;
      item.card.controls.hidden = false;
      get("component-controls-trigger-" + label).setAttribute("aria-expanded", "true");
      const target = get(label + "-" + (part === "rest" ? "return-rest" : part === "hold" ? "hold-pose" : "read-pose"));
      (target.disabled ? item.maintenance.children[0] : target).focus();
    }
  }
  function navigateVerification(label, target) {
    if (locked() || !arms.has(label) || (label === "B" && activeMode !== "dual")) return;
    const stage = target === "calibration" ? "calibrate" : target === "tuning" ? "prepare" : "connect";
    visit(stage, label, false);
    if (target === "calibration") {
      arms.get(label).cal.open = true;
      get(label + "-calibration-title").focus();
    } else if (target === "connect") {
      (primary.disabled ? title : primary).focus();
    } else {
      openMaintenance(label, target === "rest" ? "pose" : target);
    }
  }
  function updateDock(owner) {
    const dock = get("setup-dock");
    if (owner !== dockOwner) {
      restoreViewport?.();
      restoreViewport = undefined;
      dockOwner = owner;
      dock.hidden = !owner;
      document.body.classList.toggle("setup-moving", Boolean(owner));
      if (owner) {
        const viewport = owner.kind === "program" ? get("viewer").parentElement : get(owner.label + "-verification-viewer");
        const marker = document.createComment("movement preview");
        viewport.before(marker);
        let loading, loadingMarker, reachStatus, statusMarker;
        if (owner.kind === "reach") {
          loading = get(owner.label + "-open-pose-loading");
          loadingMarker = document.createComment("open-pose loading");
          loading.before(loadingMarker);
          get("setup-dock-viewport").append(loading);
          reachStatus = get(owner.label + "-open-pose-status");
          statusMarker = document.createComment("open-pose status");
          reachStatus.before(statusMarker);
          get("setup-dock-viewport").append(reachStatus);
        }
        get("setup-dock-viewport").append(viewport);
        restoreViewport = () => { marker.replaceWith(viewport); loadingMarker?.replaceWith(loading); statusMarker?.replaceWith(reachStatus); };
        const names = {reach:"Open-pose route", test:"Joint checks", rest:"Return to rest", program:"Python route"};
        setText(get("setup-dock-title"), names[owner.kind] + (owner.label ? " · Arm " + owner.label : ""));
      }
    }
    if (!owner) return;
    const message = owner.kind === "program" ? get("step-status").textContent
      : owner.kind === "rest" ? get(owner.label + "-verification-live").textContent
      : get(owner.label + (owner.kind === "reach" ? "-open-pose-status" : "-verification-status")).textContent;
    const dockStatus = get("setup-dock-status");
    dockStatus.hidden = owner.kind === "reach" && !owner.stopError;
    if (owner.stopError) dockStatus.setAttribute("role", "status");
    else dockStatus.removeAttribute("role");
    setText(dockStatus, owner.stopError || message);
    get("setup-dock-stop").disabled = Boolean(owner.stopPending || owner.stopSent);
  }
  get("setup-dock-stop").onclick = async () => {
    const owner = dockOwner;
    if (!owner || owner.stopPending || owner.stopSent) return;
    owner.stopped = owner.stopPending = true;
    get("setup-dock-stop").disabled = true;
    const id = {reach:"open-pose-stop", test:"verification-stop", rest:"stop-rest"}[owner.kind];
    const stop = id ? get(owner.label + "-" + id) : get("stop-motion");
    // Stop must work even before preflight has made the original button visible.
    try {
      owner.stopSent = await stop.onclick() !== false;
      if (!owner.stopSent) owner.stopError = "Stop could not be verified. Keep the arm supported and use the power cutoff if needed. Retry Stop.";
    } finally {
      owner.stopPending = false;
      if (owner === dockOwner) updateDock(owner);
    }
  };
  function sync() {
    if (selected === "B" && activeMode !== "dual") selected = "A";
    const {session, card, root, verification, cal, bench} = arm();
    const stage = session.stage, busy = locked();
    const armSetupHidden = Boolean(document.querySelector?.(".setup-step")?.hidden);
    for (const [label, item] of arms) {
      const visible = Boolean(label === selected && stage === "calibrate" && item.session.connected && item.bench?.open && !get("setup").hidden && !armSetupHidden);
      item.card.benchMap?.visible(visible);
    }
    for (const [label, item] of arms) {
      item.root.hidden = label !== selected;
      item.card.profile.hidden = false;
      item.card.verification.setPrepareVisible(label === selected && stage === "prepare" && session.accepted && !get("setup").hidden && !armSetupHidden);
    }
    get("setup-arm").value = selected;
    get("setup-arm").disabled = busy;
    get("setup-arm-picker").hidden = activeMode !== "dual";
    for (const button of armButtons) {
      button.disabled = busy;
      button.setAttribute("aria-pressed", String(button.dataset.setupArm === selected));
    }
    for (const button of document.querySelectorAll?.("#lekiwi-scope-picker button") ?? []) button.disabled = busy;
    root.dataset.stage = stage;
    for (const button of stages) {
      button.disabled = busy;
      button.setAttribute("aria-current", button.dataset.setupStage === stage ? "step" : "false");
    }
    const state = card.verification.state();
    const inProgram = stage === "program", inCal = stage === "calibrate";
    const preparing = stage === "prepare" || stage === "test";
    get("setup-program").hidden = !inProgram;
    get("codebook-switch").hidden = !inProgram || get("setup").hidden;
    get("setup-arms").hidden = inProgram;
    verification.hidden = !preparing || !session.accepted;
    cal.hidden = !inCal;
    if (bench) bench.hidden = !inCal || !session.connected;
    cal.inert = Boolean(setupMotion);
    const calBlock = inCal && [...arms.values()].some(item => item.session.connected);
    get("setup-disconnects").hidden = !calBlock;
    if (inCal && get("setup-disconnects").parentElement !== cal) cal.append(get("setup-disconnects"));
    for (const button of disconnects) {
      button.hidden = !arms.get(button.dataset.disconnectArm).session.connected;
      button.disabled = busy;
    }
    const connectedArms = [...arms.values()].filter(item=>item.session.connected).map(item=>item.label).join(" and ");
    const help = {
      connect:session.connected ? "USB is connected. Review this arm’s calibration to continue." : "Choose this follower’s USB controller to read all six motors.",
      calibrate:session.connected ? "This arm’s current calibration is available. Review it before preparing movement."
        : session.reconnect ? "Calibration is ready. Reconnect to check the motor settings."
        : calBlock ? "Support and disconnect " + connectedArms + " before starting calibration."
        : "Use this arm’s saved calibration or capture its midpoint and range.",
      prepare:!session.connected ? "Connect this arm before preparing movement." : !session.accepted ? "Review this arm’s calibration before preparing movement." : "Review the starting pose and path. Save rest after holding is verified.",
      test:!session.connected ? "Connect this arm before checking its joints." : !session.accepted ? "Review this arm’s calibration before checking its joints." : !["name","preview"].includes(state.next) ? "Prepare this arm and save a verified rest pose before checking its joints." : "Select joints, preview their movements, then run the checked route.",
      program:"Simulate your Python route, then prepare deployment to review the physical targets.",
    };
    const heading = stage.charAt(0).toUpperCase() + stage.slice(1);
    setText(title, inProgram ? "Program" : heading + " · Arm " + selected);
    setText(get("setup-help"), help[stage]);
    setText(get("setup-diagnosis"), session.message);
    get("setup-diagnosis").hidden = !session.message || inProgram;
    next = setupNextAction(stage, session, state);
    setText(primary, next.label);
    if (next.action === "verify-next" && state.next === "hold" && !primary.querySelector("svg")) {
      const lock = control("verification-next").querySelector("svg");
      if (lock) primary.append(lock.cloneNode(true));
    }
    control("reach-open-pose").disabled ||= !session.accepted;
    primary.hidden = inProgram || calibrating;
    const id = {"connect-usb":"connect-usb","cal-start":"cal-start",run:"verification-run","verify-next":"verification-next"}[next.action];
    primary.disabled = busy || Boolean(id && control(id).disabled);
    get("setup-reconnect").hidden = !inCal || session.connected || session.reconnect || calibrating;
    get("setup-reconnect").disabled = busy || control("connect-usb").disabled;
    get("setup-files").hidden = !inCal || calibrating;
    get("setup-files").disabled = busy;
    get("setup-restore").hidden = !inCal || session.connected || !settings?.profiles[selected]?.calibration_file || calibrating;
    get("setup-restore").disabled = busy || control("cal-apply").disabled;
    get("setup-retest").hidden = stage !== "test" || next.action !== "program";
    get("setup-retest").disabled = busy;
    // Idle maintenance remains available at every hardware step. A moving canvas lives in the dock.
    arm().maintenance.inert = arm().tuning.inert = busy;
    updateDock(setupMotion);
  }
  for (const [label, item] of arms) if (item.bench) get(label + "-bench-profile").onclick = () => openMaintenance(label, "tuning");
  for (const b of stages) b.onclick = () => visit(b.dataset.setupStage);
  for (const button of armButtons) button.onclick = () => {
    const label = button.dataset.setupArm;
    visit(arms.get(label).session.stage, label);
  };
  get("setup-arm").onchange = event => {
    const label = event.target.value;
    visit(arms.get(label).session.stage, label);
  };
  for (const b of disconnects) b.onclick = () => get(b.dataset.disconnectArm + "-disconnect").click();
  get("setup-reconnect").onclick = () => control("connect-usb").click();
  get("setup-files").onclick = () => {
    arm().cal.open = arm().library.open = true;
    control("cal-files").focus();
  };
  get("setup-restore").onclick = () => { arm().cal.open = true; control("cal-apply").click(); };
  get("setup-retest").onclick = () => control("verification-next").click();
  primary.onclick = () => {
    if (locked()) return;
    const {action} = next;
    if (action === "accept") {
      arm().session.accept(); sync(); title.focus(); return;
    }
    if (["connect","calibrate","prepare","test","program"].includes(action)) { visit(action); return; }
    if (action === "cal-start") arm().cal.open = true;
    if (action === "verify-next") {
      const target = arm().card.verification.state().next;
      if (target === "rest") { openMaintenance(selected,"rest"); control("return-rest").click(); return; }
      if (target === "tuning") { openMaintenance(selected,"tuning"); return; }
    }
    control({"verify-next":"verification-next",run:"verification-run"}[action] ?? action).click();
  };
  function observe() {
    for (const [label, item] of arms) {
      if (item.session.observe(Boolean(armSnapshots[label]), settings?.profiles[label], settings?.configurations?.[label]?.calibration)) {
        item.card.invalidateReviewed();
      }
    }
  }
  return {
    sync, observe, visit, openMaintenance, navigateVerification, locked,
    failedConnection(label, error) { const item = arms.get(label); item.session.failedConnection(error); item.cal.open = item.session.stage === "calibrate"; sync(); },
    calibrated(label) { const item = arms.get(label); item.session.reconnect = true; item.session.message = ""; sync(); },
    retry(label) { arms.get(label).session.message = ""; sync(); },
    unreviewed(labels) { return labels.filter(label => !arms.get(label)?.session.accepted); },
    renderRest(owner, snapshots, active, live) {
      if (owner?.kind === "rest") arms.get(owner.label).card.verification.renderRest(snapshots[owner.label], active[owner.label], live);
    },
    selected: () => selected,
  };
}
