"use strict";

// Keyboard and hold-button teleop controller for the SO-101 arm.
// Works offline in 3D simulation and, after explicit confirmation + holding
// torque + tabletop model match, issues bounded <= 3° / 3% single-joint
// hardware jogs through pages-arm.js ("arm-jog").

const ARM_TELEOP_JOINTS = Object.freeze([
  Object.freeze({joint: "shoulder_pan", label: "Shoulder pan", negCode: "KeyJ", posCode: "KeyL", negKey: "J", posKey: "L", unit: "°"}),
  Object.freeze({joint: "shoulder_lift", label: "Shoulder lift", negCode: "KeyK", posCode: "KeyI", negKey: "K", posKey: "I", unit: "°"}),
  Object.freeze({joint: "elbow_flex", label: "Elbow flex", negCode: "KeyU", posCode: "KeyO", negKey: "U", posKey: "O", unit: "°"}),
  Object.freeze({joint: "wrist_flex", label: "Wrist flex", negCode: "KeyH", posCode: "KeyY", negKey: "H", posKey: "Y", unit: "°"}),
  Object.freeze({joint: "wrist_roll", label: "Wrist roll", negCode: "KeyN", posCode: "KeyM", negKey: "N", posKey: "M", unit: "°"}),
  Object.freeze({joint: "gripper", label: "Gripper", negCode: "BracketLeft", posCode: "BracketRight", negKey: "[", posKey: "]", unit: "%"}),
]);

const ARM_TELEOP_KEY_CODES = Object.freeze(
  ARM_TELEOP_JOINTS.flatMap(spec => [spec.negCode, spec.posCode]),
);

const ARM_TELEOP_SPEED_TIERS = Object.freeze({
  slow: Object.freeze({simRate: 18, hwStep: 1.0, label: "Slow (1°)"}),
  medium: Object.freeze({simRate: 36, hwStep: 2.0, label: "Medium (2°)"}),
  fast: Object.freeze({simRate: 60, hwStep: 3.0, label: "Fast (3°)"}),
});

function defaultArmSimPose() {
  const gripHome = typeof GRIP_HOME === "number" && Number.isFinite(GRIP_HOME) ? GRIP_HOME : 33;
  return {
    shoulder_pan: 0,
    shoulder_lift: 0,
    elbow_flex: 0,
    wrist_flex: 0,
    wrist_roll: 0,
    gripper: gripHome,
  };
}

function armTeleopLimits() {
  if (typeof LIMITS === "object" && LIMITS) return LIMITS;
  if (typeof SO101_ROUTE_SETTINGS === "object" && SO101_ROUTE_SETTINGS?.limits) return SO101_ROUTE_SETTINGS.limits;
  return {
    shoulder_pan: [-110, 110],
    shoulder_lift: [-60, 140],
    elbow_flex: [-131, 62],
    wrist_flex: [-166, 23],
    wrist_roll: [-157, 163],
    gripper: [0, 100],
  };
}

function computeArmTeleopCommand({keys = new Set(), padJoint = null, speedTier = "medium"} = {}) {
  if (keys.has("Escape") || keys.has("Space")) {
    return {
      stopRequested: true,
      active: false,
      moves: [],
      multiKeyBlocked: false,
      source: "keyboard_stop",
      tier: ARM_TELEOP_SPEED_TIERS.slow,
    };
  }
  const tier = Object.hasOwn(ARM_TELEOP_SPEED_TIERS, speedTier)
    ? ARM_TELEOP_SPEED_TIERS[speedTier]
    : ARM_TELEOP_SPEED_TIERS.medium;
  const hwStep = Math.min(3.0, tier.hwStep);
  const moves = [];
  if (padJoint && padJoint.joint && (padJoint.dir === 1 || padJoint.dir === -1)) {
    const spec = ARM_TELEOP_JOINTS.find(j => j.joint === padJoint.joint);
    if (spec) {
      moves.push({
        joint: spec.joint,
        dir: padJoint.dir,
        simDeltaPerSec: padJoint.dir * tier.simRate,
        hwStepUnits: padJoint.dir * hwStep,
      });
    }
    return {
      stopRequested: false,
      active: moves.length > 0,
      moves,
      multiKeyBlocked: false,
      source: moves.length ? "pad" : "idle",
      tier,
    };
  }
  for (const spec of ARM_TELEOP_JOINTS) {
    const dir = (keys.has(spec.posCode) ? 1 : 0) - (keys.has(spec.negCode) ? 1 : 0);
    if (dir !== 0) {
      moves.push({
        joint: spec.joint,
        dir,
        simDeltaPerSec: dir * tier.simRate,
        hwStepUnits: dir * hwStep,
      });
    }
  }
  return {
    stopRequested: false,
    active: moves.length > 0,
    moves,
    multiKeyBlocked: moves.length > 1,
    source: moves.length ? "keyboard" : "idle",
    tier,
  };
}

function stepArmSimPose(pose, cmd, dt, limits = armTeleopLimits()) {
  const next = {...defaultArmSimPose(), ...(pose ?? {})};
  const activeJoints = [];
  let changed = false;
  if (!cmd || !cmd.active || !Number.isFinite(dt) || dt <= 0) {
    return {pose: next, activeJoints, changed};
  }
  for (const move of cmd.moves ?? []) {
    const bounds = limits?.[move.joint];
    const lo = Array.isArray(bounds) && Number.isFinite(bounds[0]) ? bounds[0] : (move.joint === "gripper" ? 0 : -180);
    const hi = Array.isArray(bounds) && Number.isFinite(bounds[1]) ? bounds[1] : (move.joint === "gripper" ? 100 : 180);
    const cur = Number.isFinite(next[move.joint]) ? next[move.joint] : (move.joint === "gripper" ? 33 : 0);
    const clamped = Math.max(lo, Math.min(hi, cur + move.simDeltaPerSec * dt));
    activeJoints.push(move.joint);
    if (Math.abs(clamped - cur) > 1e-6) {
      next[move.joint] = clamped;
      changed = true;
    }
  }
  return {pose: next, activeJoints, changed};
}

function createStudioArmTeleopUI({
  container,
  idPrefix = "arm-teleop",
  api,
  confirmAction,
  showStudioError,
  getArmLabel = () => "A",
  getArmSnapshot = () => null,
  isHardwareBlocked = () => false,
  onArmPoseChanged,
  onArmSnapshot,
  onArmJogged,
  onRefreshArm,
  onStopAll,
  isVisible = () => true,
  defaultKeyboardEnabled = true,
} = {}) {
  if (!container || typeof document === "undefined") return null;

  let simPose = defaultArmSimPose();
  let target = "sim"; // "sim" | "usb"
  let hwConfirmedLabel = null;
  let wasVisible = Boolean(isVisible());
  let speedTier = "medium";
  let keyboardEnabled = Boolean(defaultKeyboardEnabled);
  let padJoint = null; // {joint, dir} | null
  let jogInFlight = false;
  let stopLatched = false;
  let blockedMove = null; // {joint, dir} | null
  let activeHighlight = null; // {joints, mode} | null
  let lastStatusMsg = "";
  const keys = new Set();
  const valueEls = new Map();
  const btnMap = new Map();

  const el = (tag, attrs = {}, ...children) => {
    const node = document.createElement(tag);
    for (const [k, v] of Object.entries(attrs)) {
      if (k === "className") node.className = v;
      else if (k === "hidden") node.hidden = Boolean(v);
      else if (k === "disabled") node.disabled = Boolean(v);
      else if (k.startsWith("on") && typeof v === "function") node[k] = v;
      else if (v !== undefined && v !== null) node.setAttribute(k, String(v));
    }
    for (const ch of children) {
      if (ch === undefined || ch === null || ch === false) continue;
      node.append(ch);
    }
    return node;
  };

  const targetSimBtn = el("button", {type: "button", id: `${idPrefix}-target-sim`, "aria-pressed": "true"}, "Offline 3D arm");
  const targetUsbBtn = el("button", {type: "button", id: `${idPrefix}-target-usb`, "aria-pressed": "false"}, "Hardware arm USB");
  const speedSelect = el("select", {id: `${idPrefix}-speed`, "aria-label": "Arm keyboard speed tier"});
  for (const [key, spec] of Object.entries(ARM_TELEOP_SPEED_TIERS)) {
    speedSelect.add(new Option(spec.label, key));
  }
  speedSelect.value = speedTier;
  const kbdToggleBtn = el("button", {
    type: "button",
    id: `${idPrefix}-kbd-toggle`,
    "aria-pressed": String(keyboardEnabled),
  }, keyboardEnabled ? "Keyboard arm on" : "Keyboard arm off");
  const resetBtn = el("button", {type: "button", id: `${idPrefix}-reset`}, "Reset 3D arm");
  const stopBtn = el("button", {type: "button", id: `${idPrefix}-stop`, className: "stop"}, "Stop arm");
  const statusEl = el("p", {id: `${idPrefix}-status`, className: "arm-teleop-status status", role: "status"},
    "Offline 3D arm · hold J/L, I/K, U/O, Y/H, N/M, [/].");

  const makeJointBtn = (spec, dir) => {
    const keyLabel = dir < 0 ? spec.negKey : spec.posKey;
    const text = dir < 0 ? `${keyLabel} −` : `+ ${keyLabel}`;
    const aria = `${dir < 0 ? "Decrease" : "Increase"} ${spec.label} (${keyLabel})`;
    const btn = el("button", {
      type: "button",
      id: `${idPrefix}-${spec.joint}-${dir < 0 ? "neg" : "pos"}`,
      className: "arm-teleop-btn",
      "data-arm-joint": spec.joint,
      "data-arm-dir": String(dir),
      "aria-pressed": "false",
      "aria-label": aria,
    }, text);
    const start = e => {
      if (e && e.button !== undefined && e.button !== 0) return;
      e?.preventDefault?.();
      if (btn.disabled) return;
      keys.clear();
      clearPadButtons();
      padJoint = {joint: spec.joint, dir};
      blockedMove = null;
      stopLatched = false;
      btn.setAttribute("aria-pressed", "true");
    };
    const end = () => {
      if (padJoint?.joint === spec.joint && padJoint?.dir === dir) {
        padJoint = null;
        blockedMove = null;
        btn.setAttribute("aria-pressed", "false");
        if (target === "sim") {
          activeHighlight = null;
          onArmPoseChanged?.(simPose, null);
        }
      } else {
        btn.setAttribute("aria-pressed", "false");
      }
    };
    btn.addEventListener("pointerdown", start);
    btn.addEventListener("pointerup", end);
    btn.addEventListener("pointerleave", end);
    btn.addEventListener("pointercancel", end);
    btnMap.set(`${spec.joint}:${dir}`, btn);
    return btn;
  };

  const rows = ARM_TELEOP_JOINTS.map(spec => {
    const val = el("span", {id: `${idPrefix}-val-${spec.joint}`, className: "arm-teleop-val"}, "0.0" + spec.unit);
    valueEls.set(spec.joint, val);
    return el("div", {className: "arm-teleop-row"},
      el("span", {className: "arm-teleop-name"}, spec.label),
      val,
      el("div", {className: "arm-teleop-btns"}, makeJointBtn(spec, -1), makeJointBtn(spec, 1)),
    );
  });

  const root = el("section", {
    id: `${idPrefix}-root`,
    className: "arm-teleop",
    "aria-label": "SO-101 arm keyboard control",
  },
    el("div", {className: "arm-teleop-header"},
      el("h4", {}, "SO-101 arm keyboard control"),
      el("div", {className: "actions"}, targetSimBtn, targetUsbBtn, speedSelect, kbdToggleBtn, resetBtn, stopBtn),
    ),
    el("div", {className: "arm-teleop-grid"}, ...rows),
    statusEl,
  );
  container.replaceChildren(root);

  function setStatus(text) {
    if (lastStatusMsg === text) return;
    lastStatusMsg = text;
    statusEl.textContent = text;
  }

  function clearPadButtons() {
    padJoint = null;
    for (const btn of btnMap.values()) btn.setAttribute("aria-pressed", "false");
  }

  function clearInputs() {
    keys.clear();
    clearPadButtons();
    blockedMove = null;
    stopLatched = true;
    if (activeHighlight) {
      activeHighlight = null;
      onArmPoseChanged?.(getActivePose(), null);
    }
  }

  function isArmedForCurrent() {
    return target === "usb" && hwConfirmedLabel !== null && hwConfirmedLabel === getArmLabel();
  }

  function disarmHardware(reason = "") {
    const wasArmed = target === "usb" || hwConfirmedLabel !== null;
    hwConfirmedLabel = null;
    target = "sim";
    blockedMove = null;
    targetSimBtn.setAttribute("aria-pressed", "true");
    targetUsbBtn.setAttribute("aria-pressed", "false");
    if (wasArmed && reason) setStatus(reason);
    sync();
  }

  function hardwareEligible(snap = getArmSnapshot?.()) {
    if (!snap) return {ok: false, reason: "Connect Arm " + getArmLabel() + " by USB first."};
    if (!snap.holding || snap.hold_unverified) return {ok: false, reason: "Verify holding torque in Prepare before enabling USB keyboard arm control."};
    if (snap.bench?.model_match !== "confirmed") return {ok: false, reason: "Confirm the model match in Reach open pose before enabling USB keyboard arm control."};
    if (snap.watch_alert?.message) return {ok: false, reason: "Support the arm and release torque to clear the watch alert before enabling USB keyboard arm control."};
    if (isHardwareBlocked?.()) return {ok: false, reason: "Stop active arm or base motion before enabling USB keyboard arm control."};
    return {ok: true, reason: ""};
  }

  function getActivePose() {
    const snap = getArmSnapshot?.();
    return snap?.model_pose && target === "usb" ? snap.model_pose : simPose;
  }

  function isTypingTarget(node) {
    if (!node) return false;
    const tag = node.tagName;
    return tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || Boolean(node.isContentEditable) || Boolean(node.closest?.(".CodeMirror"));
  }

  function hasOpenDialog() {
    return Boolean(document.querySelector?.("dialog[open]"));
  }

  function renderValues() {
    const snap = getArmSnapshot?.();
    const useLive = Boolean(snap?.pose);
    for (const spec of ARM_TELEOP_JOINTS) {
      const elVal = valueEls.get(spec.joint);
      if (!elVal) continue;
      const v = useLive ? snap.pose[spec.joint + ".pos"] : simPose[spec.joint];
      elVal.textContent = Number.isFinite(v) ? `${v.toFixed(1)}${spec.unit}` : `—${spec.unit}`;
    }
  }

  function sync() {
    const vis = Boolean(isVisible());
    if (wasVisible && !vis) {
      wasVisible = false;
      const hadActive = hwConfirmedLabel !== null || keys.size > 0 || Boolean(padJoint) || jogInFlight;
      if (hadActive) {
        clearInputs();
        if (hwConfirmedLabel !== null) {
          hwConfirmedLabel = null;
          target = "sim";
          setStatus("Arm view changed · USB arm control disarmed.");
          onStopAll?.();
        }
      }
    } else {
      wasVisible = vis;
    }
    const curLabel = getArmLabel();
    if (hwConfirmedLabel !== null && curLabel !== hwConfirmedLabel) {
      clearInputs();
      hwConfirmedLabel = null;
      target = "sim";
      setStatus(`Switched to Arm ${curLabel} · USB arm control disarmed.`);
      onStopAll?.();
    }
    const snap = getArmSnapshot?.();
    const elig = hardwareEligible(snap);
    if (target === "usb" && hwConfirmedLabel !== null && !elig.ok && !jogInFlight) {
      hwConfirmedLabel = null;
      target = "sim";
      clearInputs();
      setStatus(elig.reason);
    }
    const armed = isArmedForCurrent();
    targetSimBtn.setAttribute("aria-pressed", String(target === "sim"));
    targetUsbBtn.setAttribute("aria-pressed", String(armed));
    resetBtn.disabled = target === "usb" || Boolean(snap);
    const tier = ARM_TELEOP_SPEED_TIERS[speedTier] ?? ARM_TELEOP_SPEED_TIERS.medium;
    const usbDisabled = !elig.ok && !armed;
    targetUsbBtn.disabled = Boolean(usbDisabled);
    if (armed) {
      if (!blockedMove && !jogInFlight) {
        setStatus(`Hardware arm USB armed (Arm ${curLabel}) · bounded ≤${tier.hwStep.toFixed(1)}°/${tier.hwStep.toFixed(1)}% steps · tabletop guard active.`);
      }
    } else if (!lastStatusMsg || lastStatusMsg.startsWith("Offline 3D arm") || lastStatusMsg.startsWith("Hardware arm USB armed")) {
      setStatus(keyboardEnabled
        ? "Offline 3D arm · hold J/L, I/K, U/O, Y/H, N/M, [/]."
        : "Arm keyboard off · toggle on or hold the joint buttons below.");
    }
    renderValues();
  }

  speedSelect.onchange = () => {
    speedTier = Object.hasOwn(ARM_TELEOP_SPEED_TIERS, speedSelect.value) ? speedSelect.value : "medium";
    sync();
  };
  kbdToggleBtn.onclick = () => {
    keyboardEnabled = !keyboardEnabled;
    kbdToggleBtn.setAttribute("aria-pressed", String(keyboardEnabled));
    kbdToggleBtn.textContent = keyboardEnabled ? "Keyboard arm on" : "Keyboard arm off";
    if (!keyboardEnabled) {
      keys.clear();
      blockedMove = null;
      if (!padJoint) {
        activeHighlight = null;
        onArmPoseChanged?.(getActivePose(), null);
      }
    }
    sync();
  };
  resetBtn.onclick = () => {
    simPose = defaultArmSimPose();
    activeHighlight = null;
    blockedMove = null;
    onArmPoseChanged?.(simPose, null);
    renderValues();
  };
  stopBtn.onclick = async () => {
    clearInputs();
    disarmHardware("Arm keyboard stopped.");
    await onStopAll?.();
  };
  targetSimBtn.onclick = () => {
    clearInputs();
    disarmHardware("Offline 3D arm · hold J/L, I/K, U/O, Y/H, N/M, [/].");
  };
  targetUsbBtn.onclick = async () => {
    clearInputs();
    const elig = hardwareEligible();
    if (!elig.ok) {
      setStatus(elig.reason);
      showStudioError?.(elig.reason);
      sync();
      return;
    }
    const label = getArmLabel();
    const ok = await confirmAction?.(
      `Enable live USB keyboard control for Arm ${label}?\n\nEach held key/button sends bounded single-joint steps (≤3° / ≤3%) with full tabletop clearance, calibration corridor, and droop-watch checks. Release to stop. Keep hands clear and power cutoff accessible.`,
      "Enable USB arm control",
    );
    if (!ok) {
      setStatus("USB arm control cancelled · staying in offline 3D mode.");
      sync();
      return;
    }
    if (!isVisible() || document.hidden || hasOpenDialog() || getArmLabel() !== label) {
      setStatus("View or arm changed during confirmation · USB arm control not enabled.");
      sync();
      return;
    }
    const after = hardwareEligible();
    if (!after.ok) {
      setStatus(after.reason);
      showStudioError?.(after.reason);
      sync();
      return;
    }
    hwConfirmedLabel = label;
    target = "usb";
    stopLatched = false;
    blockedMove = null;
    sync();
  };

  const isButtonLikeTarget = node => {
    const tag = node?.tagName;
    return tag === "BUTTON" || tag === "SUMMARY" || tag === "A";
  };
  const onKeyDown = event => {
    if (!isVisible()) return;
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    const armed = isArmedForCurrent();
    if (event.code === "Escape") {
      if (armed || keys.size || padJoint || jogInFlight) {
        if (!hasOpenDialog()) event.preventDefault?.();
        clearInputs();
        disarmHardware("Arm keyboard stopped.");
        onStopAll?.();
      }
      return;
    }
    if (isTypingTarget(event.target) || hasOpenDialog()) return;
    if (event.code === "Space") {
      const shouldStop = armed || jogInFlight || (!isButtonLikeTarget(event.target) && (keys.size > 0 || Boolean(padJoint)));
      if (!shouldStop) return;
      event.preventDefault?.();
      clearInputs();
      disarmHardware("Arm keyboard stopped.");
      onStopAll?.();
      return;
    }
    if (!keyboardEnabled) return;
    if (ARM_TELEOP_KEY_CODES.includes(event.code)) {
      event.preventDefault?.();
      stopLatched = false;
      keys.add(event.code);
    }
  };
  const onKeyUp = event => {
    keys.delete(event.code);
    if (blockedMove && !keys.size && !padJoint) blockedMove = null;
  };
  const onPointerRelease = () => {
    if (!padJoint) return;
    clearPadButtons();
    blockedMove = null;
    stopLatched = true;
    if (target === "sim") {
      activeHighlight = null;
      onArmPoseChanged?.(simPose, null);
    }
  };
  const onBlur = () => {
    if (!keys.size && !padJoint && hwConfirmedLabel === null) return;
    clearInputs();
    if (hwConfirmedLabel !== null) {
      disarmHardware("Window lost focus · USB arm control disarmed.");
      onStopAll?.();
    }
  };
  const onVisibility = () => {
    if (!document.hidden) return;
    if (!keys.size && !padJoint && hwConfirmedLabel === null) return;
    clearInputs();
    if (hwConfirmedLabel !== null) {
      disarmHardware("Tab hidden · USB arm control disarmed.");
      onStopAll?.();
    }
  };

  const addWin = (t, fn) => typeof window !== "undefined" && window.addEventListener?.(t, fn);
  const remWin = (t, fn) => typeof window !== "undefined" && window.removeEventListener?.(t, fn);
  addWin("keydown", onKeyDown);
  addWin("keyup", onKeyUp);
  addWin("pointerup", onPointerRelease);
  addWin("pointercancel", onPointerRelease);
  addWin("blur", onBlur);
  document.addEventListener?.("visibilitychange", onVisibility);

  function tick(_now, dt) {
    const vis = Boolean(isVisible());
    if (wasVisible && !vis) {
      wasVisible = false;
      const hadArmed = hwConfirmedLabel !== null;
      clearInputs();
      if (hadArmed) {
        disarmHardware("Arm view changed · USB arm control disarmed.");
        onStopAll?.();
      }
      return false;
    }
    wasVisible = vis;
    if (!vis) return false;

    if (hwConfirmedLabel !== null && getArmLabel() !== hwConfirmedLabel) {
      clearInputs();
      disarmHardware("Active arm changed · USB arm control disarmed.");
      onStopAll?.();
      return false;
    }
    if (hasOpenDialog()) {
      if (keys.size || padJoint || hwConfirmedLabel !== null) {
        const hadArmed = hwConfirmedLabel !== null;
        clearInputs();
        if (hadArmed) {
          disarmHardware("Dialog opened · USB arm control disarmed.");
          onStopAll?.();
        }
      }
      return false;
    }

    const cmd = computeArmTeleopCommand({
      keys: keyboardEnabled ? keys : new Set(),
      padJoint,
      speedTier,
    });
    if (cmd.stopRequested) {
      clearInputs();
      disarmHardware("Arm keyboard stopped.");
      onStopAll?.();
      return false;
    }
    if (!cmd.active) {
      stopLatched = false;
      blockedMove = null;
      if (activeHighlight) {
        activeHighlight = null;
        onArmPoseChanged?.(getActivePose(), null);
      }
      return false;
    }
    if (stopLatched) return false;

    if (!isArmedForCurrent()) {
      const stepped = stepArmSimPose(simPose, cmd, dt);
      simPose = stepped.pose;
      activeHighlight = stepped.activeJoints.length ? {joints: stepped.activeJoints, mode: "simulation"} : null;
      renderValues();
      onArmPoseChanged?.(simPose, activeHighlight);
      return true;
    }

    if (cmd.multiKeyBlocked || (!padJoint && keys.size > 1)) {
      setStatus("Hold one arm joint key at a time on USB hardware.");
      return false;
    }
    const move = cmd.moves[0];
    if (blockedMove && blockedMove.joint === move.joint && blockedMove.dir === move.dir) {
      return false;
    }
    if (jogInFlight) return true;
    if (isHardwareBlocked?.()) {
      setStatus("Stop chassis or active arm movement before jogging Arm " + getArmLabel() + ".");
      return false;
    }
    const snap = getArmSnapshot?.();
    if (!snap || !snap.holding || snap.hold_unverified || snap.bench?.model_match !== "confirmed" || snap.watch_alert?.message) {
      disarmHardware("Arm hold, model match, or watch state changed · USB arm control disarmed.");
      return false;
    }

    jogInFlight = true;
    activeHighlight = {joints: [move.joint], mode: "physical"};
    const label = getArmLabel();
    const spec = ARM_TELEOP_JOINTS.find(s => s.joint === move.joint);
    const unit = spec?.unit ?? "";
    api?.("arm-jog", {
      label,
      joint: move.joint,
      delta_units: move.hwStepUnits,
      confirmed: true,
    }).then(res => {
      if (res?.arms) onArmSnapshot?.(res.arms);
      else if (res?.arm) onArmSnapshot?.({[res.arm.label ?? label]: res.arm});
      if (res?.reading || !res?.clamped) onArmJogged?.(label);
      if (res?.clamped) {
        blockedMove = {joint: move.joint, dir: move.dir};
        setStatus(res.reason || `${move.joint} reached its safe calibrated limit.`);
      } else {
        setStatus(`Jogged ${spec?.label ?? move.joint} (${move.hwStepUnits > 0 ? "+" : ""}${move.hwStepUnits.toFixed(1)}${unit}).`);
      }
      renderValues();
    }).catch(err => {
      const msg = String(err?.message ?? err);
      const isSoftBoundary = err?.soft_boundary === true && err?.code !== "JOINT_OUT_OF_RANGE" && !err?.range_fault;
      if (isSoftBoundary) {
        blockedMove = {joint: move.joint, dir: move.dir};
        setStatus(`Blocked · ${msg}`);
      } else {
        clearInputs();
        disarmHardware(`USB arm control disarmed · ${msg}`);
        showStudioError?.(`Arm ${label} · ${msg}`);
        onRefreshArm?.();
      }
    }).finally(() => {
      jogInFlight = false;
      if (!padJoint && !keys.size) {
        activeHighlight = null;
        onArmPoseChanged?.(getActivePose(), null);
      }
    });
    return true;
  }

  function destroy() {
    remWin("keydown", onKeyDown);
    remWin("keyup", onKeyUp);
    remWin("pointerup", onPointerRelease);
    remWin("pointercancel", onPointerRelease);
    remWin("blur", onBlur);
    document.removeEventListener?.("visibilitychange", onVisibility);
  }

  sync();
  return {
    getSimPose: () => ({...simPose}),
    getActiveHighlight: () => (activeHighlight ? {joints: [...activeHighlight.joints], mode: activeHighlight.mode} : null),
    isHardwareArmed: isArmedForCurrent,
    isHardwareBusy: () => jogInFlight,
    hasActiveInput: () => keys.size > 0 || Boolean(padJoint) || jogInFlight,
    disarmHardware,
    clearInputs,
    sync,
    tick,
    destroy,
  };
}
