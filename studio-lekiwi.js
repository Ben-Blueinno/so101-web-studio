"use strict";

function createStudioLeKiwiUI({api, get, confirmAction, showStudioError, onBuildChanged, onStopAll, isArmMoving, getArmPose, getArmSnapshot, onArmSnapshot, onArmJogged, onRefreshArm, onScopeChanged, onBaseStatusChanged, isArmConnected}) {
  const root = get("lekiwi-workspace");
  if (!root) return null;

  let build = defaultLeKiwiBuild();
  let savedBuild = defaultLeKiwiBuild();
  let validation = validateLeKiwiBuild(build);
  let baseStatus = null;
  let testScope = "both"; // "both" | "chassis" | "arm"
  let wheelJog = null; // {wheel, dir} | null
  let driveTarget = "sim"; // "sim" | "usb"
  let speedTier = "medium";
  let visible = false;
  let viewer = null;
  let rafId = 0;
  let lastFrameMs = 0;
  let lastUsbSendMs = 0;
  let lastUsbZeroSent = true;
  let lastUsbPollMs = 0;
  let usbBusy = false;
  let driveActive = false;
  let driveInFlight = false;
  let pollInFlight = false;
  let stopInFlight = false;
  let stopInFlightPromise = null;
  let pendingStopReason = null;
  let baseStatusRev = 0;
  let stopLatched = false;
  let lastShownBaseAlertKey = "";
  let lastShownPollErr = "";
  let lastTypedDisabledKey = "";
  let simState = {x: 0, y: 0, yaw: 0, wheelAngles: [0, 0, 0]};
  let simVel = {x_mps: 0, y_mps: 0, theta_degps: 0};
  const fbTracker = createLeKiwiFeedbackTracker();
  let armTeleop = null;
  let lastLiveFeedback = {live: false, stale: false, bodyVel: {x_mps: 0, y_mps: 0, theta_degps: 0}, wheelVelRaw: {left: 0, back: 0, right: 0}};
  const keys = new Set();
  const padState = {x: 0, y: 0, theta: 0};
  const mixer = createLeKiwiTeleopMixer(() => build);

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
      node.append(typeof ch === "string" ? ch : ch);
    }
    return node;
  };

  const makeField = (labelText, control) => {
    const cleanText = String(labelText);
    if (control?.id) {
      return el("div", {className: "lekiwi-field"}, el("label", {for: control.id}, cleanText), control);
    }
    return el("label", {className: "lekiwi-field"}, el("span", {}, cleanText), control);
  };
  const tagSpec = (input, typeName, overrides = {}) => {
    if (typeof applyInputFieldSpec === "function") return applyInputFieldSpec(input, typeName, overrides);
    input.setAttribute("data-input-type", typeName);
    if (overrides.optional) input.setAttribute("data-optional", "true");
    if (overrides.min !== undefined) input.setAttribute("min", String(overrides.min));
    if (overrides.max !== undefined) input.setAttribute("max", String(overrides.max));
    if (overrides.step !== undefined) input.setAttribute("step", String(overrides.step));
    return input;
  };
  const makeNumber = (attrs, specType = null, specOverrides = {}) => {
    const input = el("input", {type: "number", ...attrs});
    if (specType) tagSpec(input, specType, specOverrides);
    return input;
  };

  // --- Header ---
  const designerBadge = el("span", {id: "lekiwi-valid-badge", className: "stage-status"}, "Valid");
  const statusLine = el("p", {id: "lekiwi-status", className: "status", role: "status"}, "Design your SO-101 arm motors, omni chassis, and USB wiring. Test offline in 3D without hardware.");

  // --- Arm Designer Card ---
  const buildNameInput = tagSpec(el("input", {id: "lekiwi-build-name", type: "text", maxlength: "80", "aria-label": "LeKiwi build name"}), "name");
  const armPresetSelect = el("select", {id: "lekiwi-arm-preset", "aria-label": "SO-101 arm motor preset"});
  for (const [key, preset] of Object.entries(SO101_MOTOR_PRESETS)) {
    armPresetSelect.add(new Option(preset.label, key));
  }
  const armRatioInput = tagSpec(el("input", {id: "lekiwi-arm-ratio", type: "text", list: "lekiwi-ratio-list", "aria-label": "Arm gear ratio"}), "gear-ratio");
  const ratioList = el("datalist", {id: "lekiwi-ratio-list"}, ...LEKIWI_GEAR_RATIOS.map(r => el("option", {value: r})));
  const armNominalV = makeNumber({id: "lekiwi-arm-nominal-v", step: "0.1", min: "4.5", max: "16"}, "voltage", {min: 4.5, max: 16, step: "0.1"});
  const armIdleMinV = makeNumber({id: "lekiwi-arm-idle-min-v", step: "0.1", min: "4.5", max: "16"}, "voltage", {min: 4.5, max: 16, step: "0.1"});
  const armLoadMinV = makeNumber({id: "lekiwi-arm-load-min-v", step: "0.1", min: "4.5", max: "16"}, "voltage", {min: 4.5, max: 16, step: "0.1"});
  const armMaxV = makeNumber({id: "lekiwi-arm-max-v", step: "0.1", min: "4.5", max: "16"}, "voltage", {min: 4.5, max: 16, step: "0.1"});
  const armCapPct = makeNumber({id: "lekiwi-arm-cap", step: "any", min: "10", max: "100"}, "percent-int", {min: 10, max: 100, step: "any", stepDelta: 5});
  const armGripperCapPct = makeNumber({id: "lekiwi-arm-gripper-cap", step: "any", min: "10", max: "100"}, "percent-int", {min: 10, max: 100, step: "any", stepDelta: 5});
  const armRecP = makeNumber({id: "lekiwi-arm-rec-p", step: "1", min: "1", max: "254"}, "gain", {min: 1, max: 254, step: "1"});
  const armHotC = makeNumber({id: "lekiwi-arm-hot-c", step: "1", min: "35", max: "80"}, "temp-c", {min: 35, max: 80, step: "1"});

  const overrideBody = el("tbody", {id: "lekiwi-joint-overrides-body"});
  const overrideInputs = new Map();
  for (const joint of LEKIWI_ARM_JOINTS) {
    const ratio = tagSpec(el("input", {type: "text", list: "lekiwi-ratio-list", placeholder: "Default", "aria-label": `${JOINTS[joint]} gear ratio override`}), "gear-ratio", {optional: true});
    const cap = makeNumber({min: "10", max: "100", step: "any", placeholder: "Default", "aria-label": `${JOINTS[joint]} torque cap override`}, "percent-int", {min: 10, max: 100, step: "any", optional: true, slider: false});
    const pGain = makeNumber({min: "1", max: "254", step: "1", placeholder: "Default", "aria-label": `${JOINTS[joint]} P gain override`}, "gain", {min: 1, max: 254, step: "1", optional: true});
    overrideInputs.set(joint, {ratio, cap, pGain});
    overrideBody.append(el("tr", {}, el("th", {scope: "row"}, JOINTS[joint]), el("td", {}, ratio), el("td", {}, cap), el("td", {}, pGain)));
  }
  const mixedPresetBtn = el("button", {type: "button", id: "lekiwi-mixed-arm-btn"}, "Load 1:345 shoulder/elbow + 1:191 wrist/gripper");
  const clearOverridesBtn = el("button", {type: "button", id: "lekiwi-clear-overrides-btn"}, "Clear overrides");

  const armCard = el("section", {className: "panel lekiwi-card", "aria-labelledby": "lekiwi-arm-heading"},
    el("h3", {id: "lekiwi-arm-heading"}, "SO-101 arm motors"),
    makeField("Build name", buildNameInput),
    makeField("Motor preset", armPresetSelect),
    el("div", {className: "lekiwi-fields-2"},
      makeField("Gear ratio", armRatioInput),
      makeField("Nominal (V)", armNominalV),
      makeField("Idle min (V)", armIdleMinV),
      makeField("Load min (V)", armLoadMinV),
      makeField("Max safe (V)", armMaxV),
      makeField("Arm cap (%)", armCapPct),
      makeField("Gripper cap (%)", armGripperCapPct),
      makeField("Recommended P", armRecP),
      makeField("Hot limit (°C)", armHotC),
    ),
    el("details", {className: "setup-disclosure"},
      el("summary", {}, "Per-joint motor overrides"),
      el("p", {className: "lekiwi-note"}, "Leave blank to inherit the arm defaults above."),
      el("div", {className: "actions"}, mixedPresetBtn, clearOverridesBtn),
      el("table", {className: "lekiwi-override-table"},
        el("thead", {}, el("tr", {}, el("th", {scope: "col"}, "Joint"), el("th", {scope: "col"}, "Gear ratio"), el("th", {scope: "col"}, "Cap %"), el("th", {scope: "col"}, "P"))),
        overrideBody,
      ),
    ),
  );

  // --- Chassis Designer Card ---
  const chassisPresetSelect = el("select", {id: "lekiwi-chassis-preset", "aria-label": "LeKiwi chassis motor preset"});
  for (const [key, preset] of Object.entries(LEKIWI_CHASSIS_PRESETS)) {
    chassisPresetSelect.add(new Option(preset.label, key));
  }
  const chRatioInput = tagSpec(el("input", {id: "lekiwi-chassis-ratio", type: "text", list: "lekiwi-ratio-list", "aria-label": "Chassis gear ratio"}), "gear-ratio");
  const chNominalV = makeNumber({id: "lekiwi-chassis-nominal-v", step: "0.1", min: "4.5", max: "16"}, "voltage", {min: 4.5, max: 16, step: "0.1"});
  const chIdleMinV = makeNumber({id: "lekiwi-chassis-idle-min-v", step: "0.1", min: "4.5", max: "16"}, "voltage", {min: 4.5, max: 16, step: "0.1"});
  const chLoadMinV = makeNumber({id: "lekiwi-chassis-load-min-v", step: "0.1", min: "4.5", max: "16"}, "voltage", {min: 4.5, max: 16, step: "0.1"});
  const chMaxV = makeNumber({id: "lekiwi-chassis-max-v", step: "0.1", min: "4.5", max: "16"}, "voltage", {min: 4.5, max: 16, step: "0.1"});
  const chWheelRadiusMm = makeNumber({id: "lekiwi-wheel-radius", step: "any", min: "15", max: "150"}, "distance-mm", {min: 15, max: 150, step: "any", stepDelta: 5});
  const chBaseRadiusMm = makeNumber({id: "lekiwi-base-radius", step: "any", min: "60", max: "400"}, "distance-mm", {min: 60, max: 400, step: "any", stepDelta: 5});
  const chMaxWheelRaw = makeNumber({id: "lekiwi-max-wheel-raw", step: "1", min: "200", max: "7000"}, "velocity-raw", {min: 200, max: 7000, step: "1", stepDelta: 100});
  const chMaxLinear = makeNumber({id: "lekiwi-max-linear", step: "any", min: "0.05", max: "1.0"}, "speed-linear", {min: 0.05, max: 1.0, step: "any", stepDelta: 0.05});
  const chMaxAngular = makeNumber({id: "lekiwi-max-angular", step: "any", min: "10", max: "240"}, "speed-angular", {min: 10, max: 240, step: "any", stepDelta: 5});
  const wheelIdInputs = {};
  const wheelDirSelects = {};
  for (const w of LEKIWI_WHEEL_ORDER) {
    wheelIdInputs[w] = makeNumber({id: `lekiwi-wheel-id-${w}`, step: "1", min: "1", max: "253", "aria-label": `${w} wheel servo ID`}, "servo-id", {min: 1, max: 253, step: "1"});
    const dir = el("select", {id: `lekiwi-wheel-dir-${w}`, "aria-label": `${w} wheel direction`});
    dir.add(new Option("+1 normal", "1"));
    dir.add(new Option("-1 reverse", "-1"));
    wheelDirSelects[w] = dir;
  }
  const ids789Btn = el("button", {type: "button", id: "lekiwi-ids-789"}, "IDs 7, 8, 9 (standard)");
  const ids123Btn = el("button", {type: "button", id: "lekiwi-ids-123"}, "IDs 1, 2, 3 (standalone)");

  const chassisCard = el("section", {className: "panel lekiwi-card", "aria-labelledby": "lekiwi-chassis-heading"},
    el("h3", {id: "lekiwi-chassis-heading"}, "LeKiwi 3-wheel omni chassis"),
    makeField("Wheel motor preset (velocity mode)", chassisPresetSelect),
    el("div", {className: "lekiwi-fields-2"},
      makeField("Gear ratio", chRatioInput),
      makeField("Nominal (V)", chNominalV),
      makeField("Idle min (V)", chIdleMinV),
      makeField("Load min (V)", chLoadMinV),
      makeField("Max safe (V)", chMaxV),
      makeField("Wheel radius (mm)", chWheelRadiusMm),
      makeField("Base radius (mm)", chBaseRadiusMm),
      makeField("Max wheel raw", chMaxWheelRaw),
      makeField("Max linear (m/s)", chMaxLinear),
      makeField("Max turn (deg/s)", chMaxAngular),
    ),
    el("div", {className: "actions"}, ids789Btn, ids123Btn),
    el("div", {className: "lekiwi-fields-3"},
      ...LEKIWI_WHEEL_ORDER.map(w => el("div", {className: "lekiwi-wheel-group"},
        makeField(`${w[0].toUpperCase() + w.slice(1)} ID`, wheelIdInputs[w]),
        makeField("Direction", wheelDirSelects[w]),
      )),
    ),
  );

  // --- Connection & Safety Card ---
  const topologySelect = el("select", {id: "lekiwi-topology", "aria-label": "USB connection topology"});
  topologySelect.add(new Option("Dual direct USB (isolated 7.4V / 12V, no Pi)", "dual_usb"));
  topologySelect.add(new Option("Single shared USB (same voltage only)", "single_usb"));
  const controllerSelect = el("select", {id: "lekiwi-controller", "aria-label": "Base teleop input"});
  controllerSelect.add(new Option("Web Gamepad (PS2-to-USB) + Keyboard", "gamepad_and_keyboard"));
  controllerSelect.add(new Option("Keyboard only (WASD / QE)", "keyboard_only"));
  const watchdogInput = makeNumber({id: "lekiwi-watchdog", step: "1", min: "150", max: "1500"}, "duration-ms", {min: 150, max: 1500, step: "1", stepDelta: 50});
  const deadzoneInput = makeNumber({id: "lekiwi-deadzone", step: "any", min: "0.02", max: "0.40"}, "ratio-01", {min: 0.02, max: 0.40, step: "any", stepDelta: 0.01});
  const validationBox = el("div", {id: "lekiwi-validation", className: "lekiwi-validation", role: "status", "aria-live": "polite"});
  const wiringList = el("div", {id: "lekiwi-wiring", className: "lekiwi-wiring"});
  const saveBuildBtn = el("button", {type: "button", id: "lekiwi-save-build", className: "primary"}, "Save build");
  const exportBuildBtn = el("button", {type: "button", id: "lekiwi-export-build"}, "Export JSON");
  const importBuildBtn = el("button", {type: "button", id: "lekiwi-import-build"}, "Import JSON");
  const importBuildFile = el("input", {type: "file", id: "lekiwi-import-file", accept: ".json", hidden: true});
  const resetBuildBtn = el("button", {type: "button", id: "lekiwi-reset-build"}, "Reset defaults");

  const connCard = el("section", {className: "panel lekiwi-card", "aria-labelledby": "lekiwi-conn-heading"},
    el("h3", {id: "lekiwi-conn-heading"}, "Connection & electrical safety"),
    makeField("USB topology", topologySelect),
    makeField("Base controller", controllerSelect),
    el("div", {className: "lekiwi-fields-2"},
      makeField("Watchdog (ms)", watchdogInput),
      makeField("Stick deadzone", deadzoneInput),
    ),
    validationBox,
    wiringList,
    el("div", {className: "actions"}, saveBuildBtn, exportBuildBtn, importBuildBtn, resetBuildBtn, importBuildFile),
  );

  // --- Simulator & Base Drive Card ---
  const targetSimBtn = el("button", {type: "button", id: "lekiwi-target-sim", "aria-pressed": "true"}, "Offline 3D simulator");
  const targetUsbBtn = el("button", {type: "button", id: "lekiwi-target-usb", "aria-pressed": "false"}, "Hardware base USB");
  const speedSelect = el("select", {id: "lekiwi-speed-tier", "aria-label": "Drive speed tier"});
  speedSelect.add(new Option("Slow (35%)", "slow"));
  speedSelect.add(new Option("Medium (65%)", "medium"));
  speedSelect.add(new Option("Fast (100%)", "fast"));
  speedSelect.value = "medium";
  const keyboardToggle = el("button", {type: "button", id: "lekiwi-kbd-toggle", "aria-pressed": "true"}, "Keyboard WASD/QE on");
  const resetPoseBtn = el("button", {type: "button", id: "lekiwi-reset-pose"}, "Reset 3D pose");
  const stopAllBtn = el("button", {type: "button", id: "lekiwi-stop-all", className: "stop"}, "Stop base & arm");

  const usbConnectBtn = el("button", {type: "button", id: "lekiwi-base-connect", className: "primary"}, "Connect base USB");
  const usbModeBtn = el("button", {type: "button", id: "lekiwi-base-config-mode", hidden: true}, "Switch wheels to velocity mode");
  const usbReleaseBtn = el("button", {type: "button", id: "lekiwi-base-release", hidden: true}, "Release wheel torque");
  const usbDisconnectBtn = el("button", {type: "button", id: "lekiwi-base-disconnect", hidden: true}, "Disconnect base");
  const usbStatusLine = el("p", {id: "lekiwi-base-usb-status", className: "status", role: "status"}, "Base USB disconnected · use Offline 3D simulator without hardware.");
  const usbControls = el("div", {id: "lekiwi-usb-controls", className: "lekiwi-usb-controls", hidden: true},
    el("div", {className: "actions"}, usbConnectBtn, usbModeBtn, usbReleaseBtn, usbDisconnectBtn),
    usbStatusLine,
  );

  const viewerCanvas = el("canvas", {id: "lekiwi-viewer", width: "760", height: "460", tabindex: "0", "aria-label": "LeKiwi 3D omni chassis preview. Drag or use arrow keys to orbit."});
  const viewerResetBtn = el("button", {type: "button", id: "lekiwi-viewer-reset", className: "icon-action preview-reset", "aria-label": "Reset LeKiwi camera"}, "↺");
  const simSourceBadge = el("span", {id: "lekiwi-sim-source", className: "stage-status lekiwi-sim-source", "data-source": "sim"}, "Sim: Offline 3D estimate");
  const gamepadStatus = el("p", {id: "lekiwi-gamepad-status", className: "status"}, "No gamepad detected · press a button on your PS2-to-USB adapter or use WASD/QE.");
  const readout = el("pre", {id: "lekiwi-readout", className: "lekiwi-readout"}, "x 0.00 m/s · y 0.00 m/s · turn 0 deg/s\nLeft 0 · Back 0 · Right 0 ticks/s");

  let keyboardEnabled = true;
  const makePadButton = (label, vec, ariaLabel) => {
    const btn = el("button", {type: "button", className: "lekiwi-pad-btn", "aria-label": ariaLabel}, label);
    const start = e => {
      e.preventDefault();
      padState.x = vec.x; padState.y = vec.y; padState.theta = vec.theta;
      btn.setAttribute("aria-pressed", "true");
    };
    const end = () => {
      padState.x = 0; padState.y = 0; padState.theta = 0;
      btn.setAttribute("aria-pressed", "false");
    };
    btn.addEventListener("pointerdown", start);
    btn.addEventListener("pointerup", end);
    btn.addEventListener("pointerleave", end);
    btn.addEventListener("pointercancel", end);
    return btn;
  };
  const drivePad = el("div", {className: "lekiwi-pad", role: "group", "aria-label": "Hold to drive omni base"},
    makePadButton("↺ Q", {x: 0, y: 0, theta: 1}, "Turn left"),
    makePadButton("↑ W", {x: 1, y: 0, theta: 0}, "Drive forward"),
    makePadButton("↻ E", {x: 0, y: 0, theta: -1}, "Turn right"),
    makePadButton("← A", {x: 0, y: 1, theta: 0}, "Strafe left"),
    makePadButton("↓ S", {x: -1, y: 0, theta: 0}, "Drive backward"),
    makePadButton("→ D", {x: 0, y: -1, theta: 0}, "Strafe right"),
  );

  const wheelMetaEls = {};
  const wheelStatusEls = {};
  const jogButtons = [];
  function clearWheelJog() {
    wheelJog = null;
    for (const btn of jogButtons) btn.setAttribute("aria-pressed", "false");
  }
  function clearAllMotionInputs() {
    keys.clear();
    padState.x = padState.y = padState.theta = 0;
    clearWheelJog();
    stopLatched = true;
    simVel = {x_mps: 0, y_mps: 0, theta_degps: 0};
  }
  const makeJogButton = (wheel, dir, label, ariaLabel) => {
    const btn = el("button", {
      type: "button",
      id: `lekiwi-jog-${wheel}-${dir > 0 ? "fwd" : "rev"}`,
      className: "lekiwi-jog-btn",
      "data-jog-wheel": wheel,
      "data-jog-dir": String(dir),
      "aria-pressed": "false",
      "aria-label": ariaLabel,
    }, label);
    jogButtons.push(btn);
    const start = e => {
      if (e && e.button !== undefined && e.button !== 0) return;
      e?.preventDefault?.();
      if (btn.disabled) return;
      keys.clear();
      padState.x = padState.y = padState.theta = 0;
      clearWheelJog();
      wheelJog = {wheel, dir};
      btn.setAttribute("aria-pressed", "true");
      drawSim();
    };
    const end = () => {
      if (wheelJog?.wheel === wheel && wheelJog?.dir === dir) {
        clearWheelJog();
        stopLatched = true;
        drawSim();
        if (driveTarget === "usb" && baseStatus?.connected) sendStop("jog_release");
      } else {
        btn.setAttribute("aria-pressed", "false");
      }
    };
    btn.addEventListener("pointerdown", start);
    btn.addEventListener("pointerup", end);
    btn.addEventListener("pointerleave", end);
    btn.addEventListener("pointercancel", end);
    return btn;
  };
  const wheelBenchRows = LEKIWI_WHEEL_ORDER.map(w => {
    const title = w[0].toUpperCase() + w.slice(1);
    const meta = el("span", {className: "lekiwi-wheel-meta"}, `${title} · ID ${build.chassis.wheel_ids[w]} · +1`);
    const st = el("span", {id: `lekiwi-wheel-status-${w}`, className: "lekiwi-wheel-status"}, "Offline 3D · 0 ticks/s");
    wheelMetaEls[w] = meta;
    wheelStatusEls[w] = st;
    return el("div", {className: "lekiwi-wheel-row"},
      meta,
      st,
      el("div", {className: "lekiwi-wheel-actions"},
        makeJogButton(w, -1, "◀ Rev", `Reverse ${w} wheel`),
        makeJogButton(w, 1, "Fwd ▶", `Forward ${w} wheel`),
      ),
    );
  });
  const wheelBench = el("div", {id: "lekiwi-wheel-bench", className: "lekiwi-wheel-bench", role: "group", "aria-label": "Per-wheel bench test"},
    el("h4", {}, "Per-wheel bench test (hold to spin one wheel)"),
    el("p", {className: "lekiwi-note"}, "Verifies servo ID, direction (+1/-1), operating mode, voltage, and temperature. Bench jog is capped at 1200 ticks/s; the other two wheels hold at 0 ticks/s."),
    ...wheelBenchRows,
  );

  const driveNote = el("p", {className: "lekiwi-note"}, "Keys: W/S forward/back, A/D strafe, Q/E rotate, Space/Esc stop. Hardware USB uses a 500 ms watchdog and locks out while Arm A moves.");
  const provisionedWheels = {};
  let provisionBlockedByConnect = false;
  const provisionMetaEls = {};
  const provisionStateEls = {};
  const provisionBtns = {};
  const defaultProvisionStatus = "Disconnect base USB, then plug in one new motor at a time.";
  const provisionStatusLine = el("p", {id: "lekiwi-provision-status", className: "status", role: "status"}, defaultProvisionStatus);
  const scanBusBtn = el("button", {type: "button", id: "lekiwi-scan-bus-btn"}, "Scan bus (1–20)");
  const motorSetupSummary = el("summary", {}, "Optional: New wheel motor setup (set IDs 7, 8, 9 & velocity mode)");
  const provisionRows = LEKIWI_WHEEL_ORDER.map(w => {
    const title = w[0].toUpperCase() + w.slice(1);
    const meta = el("strong", {className: "lekiwi-provision-meta"}, `${title} wheel → ID ${build.chassis.wheel_ids[w]}`);
    const state = el("span", {id: `lekiwi-provision-state-${w}`, className: "lekiwi-wheel-status"}, "Not set in this session");
    const btn = el("button", {type: "button", id: `lekiwi-provision-${w}`, "data-provision-wheel": w}, `Set ${title} → ID ${build.chassis.wheel_ids[w]}`);
    provisionMetaEls[w] = meta;
    provisionStateEls[w] = state;
    provisionBtns[w] = btn;
    return el("div", {className: "lekiwi-provision-row"}, meta, state, btn);
  });
  const motorSetupDetails = el("details", {id: "lekiwi-motor-setup", className: "setup-disclosure lekiwi-motor-setup"},
    motorSetupSummary,
    el("p", {className: "lekiwi-note"}, "Brand-new STS3215 wheel motors ship at factory ID 1 in position mode. Plug in ONLY ONE wheel motor at a time (unplug the other two, keep chassis power on, wheels lifted), set Left, Back, and Right one by one, then daisy-chain all three and click Connect base USB. Scan checks IDs 1–20 plus configured wheel IDs (unknown motors at IDs 21–253 are not scanned)."),
    el("div", {className: "lekiwi-provision-list"}, ...provisionRows),
    el("div", {className: "actions"}, scanBusBtn),
    provisionStatusLine,
  );
  function extraScanIds(source = build) {
    return [...new Set(
      LEKIWI_WHEEL_ORDER
        .map(w => source?.chassis?.wheel_ids?.[w])
        .filter(id => Number.isInteger(id) && id > 20 && id <= 253),
    )].sort((a, b) => a - b);
  }
  function scanRangeText(source = build) {
    const extra = extraScanIds(source);
    return extra.length ? `1–20, ${extra.join(", ")}` : "1–20";
  }
  const driveSide = el("div", {className: "lekiwi-drive-side"},
    simSourceBadge,
    gamepadStatus,
    drivePad,
    readout,
    driveNote,
  );
  const armTeleopHost = el("div", {id: "lekiwi-arm-teleop-host", className: "arm-teleop-panel"});
  const driveHeading = el("h3", {id: "lekiwi-drive-heading"}, "3D omni simulator & base drive");
  const driveCard = el("section", {className: "panel lekiwi-drive-card", "aria-labelledby": "lekiwi-drive-heading"},
    el("div", {className: "rail"},
      driveHeading,
      el("div", {className: "actions"}, targetSimBtn, targetUsbBtn, speedSelect, keyboardToggle, resetPoseBtn, stopAllBtn),
    ),
    usbControls,
    motorSetupDetails,
    el("div", {className: "lekiwi-drive-layout"},
      el("div", {className: "preview-stage"}, viewerCanvas, viewerResetBtn),
      driveSide,
    ),
    armTeleopHost,
    wheelBench,
  );

  if (root.dataset) root.dataset.scope = testScope;
  root.replaceChildren(
    ratioList,
    el("div", {className: "rail lekiwi-header"},
      el("div", {}, el("h2", {}, "LeKiwi build designer & omni base"), statusLine),
      el("div", {className: "actions"},
        designerBadge,
        el("button", {type: "button", className: "icon-action card-help", "data-help-view": "lekiwi", "aria-label": "Help with LeKiwi designer", "aria-haspopup": "dialog"}, "?"),
      ),
    ),
    el("div", {className: "lekiwi-grid"}, armCard, chassisCard, connCard),
    driveCard,
  );
  if (typeof enhanceStudioInputFields === "function") enhanceStudioInputFields(root);
  if (typeof createStudioArmTeleopUI === "function") {
    armTeleop = createStudioArmTeleopUI({
      container: armTeleopHost,
      idPrefix: "lekiwi-arm-teleop",
      api,
      confirmAction,
      showStudioError,
      getArmLabel: () => "A",
      getArmSnapshot: () => getArmSnapshot?.() ?? null,
      isHardwareBlocked: () => Boolean(driveActive || driveInFlight || pollInFlight || baseStatus?.driving || isArmMoving?.()),
      onArmPoseChanged: () => drawSim(),
      onArmSnapshot: arms => onArmSnapshot?.(arms),
      onArmJogged: label => onArmJogged?.(label),
      onRefreshArm: () => onRefreshArm?.(),
      onStopAll: async () => {
        clearAllMotionInputs();
        await onStopAll?.();
        await sendStop("arm_teleop_stop");
      },
      isVisible: () => visible && testScope !== "chassis",
      defaultKeyboardEnabled: true,
    });
  }

  function populateForm() {
    buildNameInput.value = build.name;
    armPresetSelect.value = build.arm.preset;
    armRatioInput.value = build.arm.gear_ratio;
    armNominalV.value = String(build.arm.nominal_v);
    armIdleMinV.value = String(build.arm.idle_min_v);
    armLoadMinV.value = String(build.arm.load_min_v);
    armMaxV.value = String(build.arm.max_v);
    armCapPct.value = String(build.arm.torque_cap_pct);
    armGripperCapPct.value = String(build.arm.gripper_cap_pct);
    armRecP.value = String(build.arm.recommended_p);
    armHotC.value = String(build.arm.hot_c);
    for (const joint of LEKIWI_ARM_JOINTS) {
      const ov = build.arm.joint_overrides[joint] ?? {};
      const inputs = overrideInputs.get(joint);
      inputs.ratio.value = ov.gear_ratio ?? "";
      inputs.cap.value = ov.torque_cap_pct !== undefined ? String(ov.torque_cap_pct) : "";
      inputs.pGain.value = ov.recommended_p !== undefined ? String(ov.recommended_p) : "";
    }
    chassisPresetSelect.value = build.chassis.preset;
    chRatioInput.value = build.chassis.gear_ratio;
    chNominalV.value = String(build.chassis.nominal_v);
    chIdleMinV.value = String(build.chassis.idle_min_v);
    chLoadMinV.value = String(build.chassis.load_min_v);
    chMaxV.value = String(build.chassis.max_v);
    chWheelRadiusMm.value = String(build.chassis.wheel_radius_mm);
    chBaseRadiusMm.value = String(build.chassis.base_radius_mm);
    chMaxWheelRaw.value = String(build.chassis.max_wheel_raw);
    chMaxLinear.value = String(build.chassis.max_linear_mps);
    chMaxAngular.value = String(build.chassis.max_angular_degps);
    for (const w of LEKIWI_WHEEL_ORDER) {
      wheelIdInputs[w].value = String(build.chassis.wheel_ids[w]);
      wheelDirSelects[w].value = String(build.chassis.wheel_directions[w]);
    }
    topologySelect.value = build.connection.topology;
    controllerSelect.value = build.connection.controller;
    watchdogInput.value = String(build.connection.watchdog_ms);
    deadzoneInput.value = String(build.connection.deadzone);
    if (typeof syncTypedInputWidgets === "function") syncTypedInputWidgets(root);
  }

  function readForm() {
    const joint_overrides = {};
    for (const joint of LEKIWI_ARM_JOINTS) {
      const {ratio, cap, pGain} = overrideInputs.get(joint);
      const entry = {};
      if (ratio.value.trim()) entry.gear_ratio = ratio.value.trim();
      if (cap.value.trim()) entry.torque_cap_pct = Number(cap.value);
      if (pGain.value.trim()) entry.recommended_p = Number(pGain.value);
      if (Object.keys(entry).length) joint_overrides[joint] = entry;
    }
    return normalizeLeKiwiBuild({
      schema: LEKIWI_BUILD_SCHEMA,
      name: buildNameInput.value,
      arm: {
        preset: armPresetSelect.value,
        gear_ratio: armRatioInput.value,
        nominal_v: armNominalV.value,
        idle_min_v: armIdleMinV.value,
        load_min_v: armLoadMinV.value,
        max_v: armMaxV.value,
        torque_cap_pct: armCapPct.value,
        gripper_cap_pct: armGripperCapPct.value,
        recommended_p: armRecP.value,
        hot_c: armHotC.value,
        joint_overrides,
      },
      chassis: {
        type: "lekiwi_3wheel_omni",
        preset: chassisPresetSelect.value,
        gear_ratio: chRatioInput.value,
        nominal_v: chNominalV.value,
        idle_min_v: chIdleMinV.value,
        load_min_v: chLoadMinV.value,
        max_v: chMaxV.value,
        wheel_ids: Object.fromEntries(LEKIWI_WHEEL_ORDER.map(w => [w, wheelIdInputs[w].value])),
        wheel_directions: Object.fromEntries(LEKIWI_WHEEL_ORDER.map(w => [w, wheelDirSelects[w].value])),
        wheel_radius_mm: chWheelRadiusMm.value,
        base_radius_mm: chBaseRadiusMm.value,
        max_wheel_raw: chMaxWheelRaw.value,
        max_linear_mps: chMaxLinear.value,
        max_angular_degps: chMaxAngular.value,
      },
      connection: {
        topology: topologySelect.value,
        controller: controllerSelect.value,
        arm_mount: "single_center",
        watchdog_ms: watchdogInput.value,
        deadzone: deadzoneInput.value,
      },
    });
  }

  function renderValidation() {
    validation = validateLeKiwiBuild(build);
    designerBadge.textContent = validation.valid
      ? (validation.warnings.length ? `Valid · ${validation.warnings.length} note${validation.warnings.length === 1 ? "" : "s"}` : "Valid")
      : `${validation.errors.length} error${validation.errors.length === 1 ? "" : "s"}`;
    designerBadge.dataset.state = validation.valid ? (validation.warnings.length ? "warn" : "ok") : "error";

    const items = [];
    for (const e of validation.errors) {
      items.push(el("p", {className: "lekiwi-msg lekiwi-status-error"}, `Error · ${e.message}`));
    }
    for (const w of validation.warnings) {
      items.push(el("p", {className: `lekiwi-msg ${w.level === "warning" ? "lekiwi-status-warn" : "lekiwi-status-info"}`},
        `${w.level === "warning" ? "Caution" : "Note"} · ${w.message}`));
    }
    if (!items.length) {
      items.push(el("p", {className: "lekiwi-msg lekiwi-status-ok"}, "Electrical rails and motor IDs are consistent."));
    }
    validationBox.replaceChildren(...items);

    wiringList.replaceChildren(...validation.wiring.buses.map(bus =>
      el("div", {className: "lekiwi-bus-card"},
        el("strong", {}, `${bus.slot} · ${bus.nominal_v.toFixed(1)} V`),
        el("span", {}, `${bus.psu_range} · IDs: ${bus.motor_ids.join(", ")}`),
        el("small", {}, bus.devices.join(" · ")),
      )));

    const summaryIds = LEKIWI_WHEEL_ORDER.map(w => (Number.isInteger(build.chassis.wheel_ids[w]) ? build.chassis.wheel_ids[w] : "?"));
    motorSetupSummary.textContent = `Optional: New wheel motor setup (set IDs ${summaryIds.join(", ")} & velocity mode)`;
    scanBusBtn.textContent = `Scan bus (${scanRangeText(build)})`;
    for (const w of LEKIWI_WHEEL_ORDER) {
      const title = w[0].toUpperCase() + w.slice(1);
      const dirLabel = build.chassis.wheel_directions[w] === -1 ? "-1 rev" : "+1";
      wheelMetaEls[w].textContent = `${title} · ID ${build.chassis.wheel_ids[w]} · ${dirLabel}`;
      const tid = Number.isInteger(build.chassis.wheel_ids[w]) ? build.chassis.wheel_ids[w] : "?";
      provisionMetaEls[w].textContent = `${title} wheel → ID ${tid}`;
      provisionBtns[w].textContent = `Set ${title} → ID ${tid}`;
    }
    driveNote.textContent = `Keys: W/S forward/back, A/D strafe, Q/E rotate, Space/Esc stop. Hardware USB uses a ${build.connection.watchdog_ms} ms watchdog and locks out while Arm A moves.`;
    renderUsbState();
    onBuildChanged?.(build, validation);
  }

  function updateSimSourceBadge() {
    if (driveTarget === "usb" && baseStatus?.connected) {
      simSourceBadge.textContent = lastLiveFeedback?.stale
        ? "Sim: USB feedback stale"
        : "Sim: Live USB motor feedback";
      simSourceBadge.setAttribute("data-source", lastLiveFeedback?.stale ? "waiting" : "usb");
    } else if (driveTarget === "usb") {
      simSourceBadge.textContent = "Sim: Waiting for base USB";
      simSourceBadge.setAttribute("data-source", "waiting");
    } else {
      simSourceBadge.textContent = "Sim: Offline 3D estimate";
      simSourceBadge.setAttribute("data-source", "sim");
    }
  }
  function resetFeedbackTracker({keepAnchor = false} = {}) {
    if (keepAnchor && baseStatus?.connected && baseStatus?.wheels) {
      const wheels = baseStatus.wheels;
      fbTracker.prevPos = {
        left: Number.isInteger(wheels.left?.position_raw) ? wheels.left.position_raw : null,
        back: Number.isInteger(wheels.back?.position_raw) ? wheels.back.position_raw : null,
        right: Number.isInteger(wheels.right?.position_raw) ? wheels.right.position_raw : null,
      };
      fbTracker.integratedTicks = {left: 0, back: 0, right: 0};
      fbTracker.bodyVel = {x_mps: 0, y_mps: 0, theta_degps: 0};
      fbTracker.wheelVelRaw = {left: 0, back: 0, right: 0};
      fbTracker.wheelRadps = [0, 0, 0];
      lastLiveFeedback = {live: false, stale: false, bodyVel: {x_mps: 0, y_mps: 0, theta_degps: 0}, wheelVelRaw: {left: 0, back: 0, right: 0}};
      return;
    }
    Object.assign(fbTracker, createLeKiwiFeedbackTracker());
    lastLiveFeedback = {live: false, stale: false, bodyVel: {x_mps: 0, y_mps: 0, theta_degps: 0}, wheelVelRaw: {left: 0, back: 0, right: 0}};
  }
  function renderUsbState() {
    const connected = Boolean(baseStatus?.connected);
    const armOnly = testScope === "arm";
    usbControls.hidden = armOnly || (driveTarget !== "usb" && testScope !== "chassis");
    updateSimSourceBadge();
    usbConnectBtn.hidden = connected;
    usbModeBtn.hidden = !connected || !baseStatus.needs_velocity_mode;
    usbReleaseBtn.hidden = !connected;
    usbDisconnectBtn.hidden = !connected;
    usbConnectBtn.disabled = !validation.valid || connected || usbBusy;
    saveBuildBtn.disabled = usbBusy;
    if (!connected) {
      usbStatusLine.textContent = "Base USB disconnected · use Offline 3D simulator without hardware.";
    } else if (baseStatus.voltage_unsafe) {
      usbStatusLine.textContent = `Blocked · ${baseStatus.voltage_warning}`;
    } else if (baseStatus.needs_velocity_mode) {
      usbStatusLine.textContent = "Connected · wheel servos need velocity mode (Operating Mode 1) before driving.";
    } else {
      const vs = LEKIWI_WHEEL_ORDER.map(w => baseStatus.wheels?.[w]?.voltage?.toFixed(1) ?? "?").join("/");
      const ts = LEKIWI_WHEEL_ORDER.map(w => baseStatus.wheels?.[w]?.temperature ?? "?").join("/");
      const label = baseStatus.standalone ? "Standalone chassis USB" : baseStatus.shared_bus ? "Shared USB" : "Isolated USB #2";
      usbStatusLine.textContent = `${label} ready · ${vs} V · ${ts}°C${baseStatus.driving ? " · driving" : ""}`;
    }
    if (baseStatus?.alert?.message) {
      usbStatusLine.textContent += ` · Alert: ${baseStatus.alert.message}`;
    }
    const setupDisabled = connected || usbBusy || Boolean(isArmMoving?.());
    scanBusBtn.disabled = setupDisabled;
    const blockingCodes = new Set(["CHASSIS_VOLTAGE_INVALID", "INVALID_WHEEL_ID", "DUPLICATE_WHEEL_IDS", "SINGLE_BUS_ID_COLLISION"]);
    const hasProvisionBlock = validation.errors.some(e => blockingCodes.has(e.code));
    for (const w of LEKIWI_WHEEL_ORDER) {
      const tid = build.chassis.wheel_ids[w];
      const validTid = Number.isInteger(tid) && tid >= 1 && tid <= 253;
      provisionBtns[w].disabled = setupDisabled || !validTid || hasProvisionBlock;
      const done = provisionedWheels[w];
      if (done) {
        if (done.id === tid) {
          provisionStateEls[w].textContent = `✓ ID ${done.id} · Velocity mode 1 · ${done.voltage.toFixed(1)} V · ${done.temperature}°C`;
          provisionStateEls[w].className = "lekiwi-wheel-status lekiwi-provision-done";
        } else {
          provisionStateEls[w].textContent = `Last set to ID ${done.id} (target now ID ${Number.isInteger(tid) ? tid : "?"})`;
          provisionStateEls[w].className = "lekiwi-wheel-status";
        }
      }
    }
    if (connected && !usbBusy) {
      provisionBlockedByConnect = true;
      provisionStatusLine.textContent = "Disconnect base USB to run single-motor ID setup or bus scan.";
    } else if (!connected && provisionBlockedByConnect) {
      provisionBlockedByConnect = false;
      provisionStatusLine.textContent = defaultProvisionStatus;
    }
    const jogDisabled = (driveTarget === "usb" && (!connected || Boolean(baseStatus?.voltage_unsafe) || Boolean(baseStatus?.needs_velocity_mode) || usbBusy)) || Boolean(isArmMoving?.());
    for (const btn of jogButtons) btn.disabled = jogDisabled;
    for (const w of LEKIWI_WHEEL_ORDER) {
      const wh = baseStatus?.wheels?.[w];
      if (!connected) {
        wheelStatusEls[w].textContent = driveTarget === "usb" ? "Disconnected · 0 ticks/s" : "Offline 3D · 0 ticks/s";
      } else if (!wh) {
        wheelStatusEls[w].textContent = "No telemetry";
      } else {
        const modeText = `Mode ${wh.mode ?? "?"}${wh.mode !== 1 ? " (needs velocity)" : ""}`;
        const vText = Number.isFinite(wh.voltage) ? `${wh.voltage.toFixed(1)} V` : "? V";
        const tText = Number.isFinite(wh.temperature) ? `${wh.temperature}°C` : "?°C";
        const velText = `${wh.velocity_raw ?? 0} ticks/s`;
        const faultText = wh.status ? ` · Fault 0x${wh.status.toString(16)}` : "";
        wheelStatusEls[w].textContent = `${modeText} · ${vText} · ${tText} · ${velText}${faultText}`;
      }
    }
    const disabledKey = `${Boolean(usbBusy)}:${Boolean(connected)}`;
    if (disabledKey !== lastTypedDisabledKey) {
      lastTypedDisabledKey = disabledKey;
      if (typeof syncTypedInputWidgets === "function") syncTypedInputWidgets(root);
    }
    armTeleop?.sync?.();
  }

  function refreshFromForm() {
    build = readForm();
    renderValidation();
    drawSim();
  }

  armPresetSelect.onchange = () => {
    const preset = SO101_MOTOR_PRESETS[armPresetSelect.value];
    if (!preset) return;
    build = readForm();
    build.arm = {...build.arm, ...preset, preset: armPresetSelect.value, joint_overrides: build.arm.joint_overrides};
    populateForm();
    renderValidation();
  };
  chassisPresetSelect.onchange = () => {
    const preset = LEKIWI_CHASSIS_PRESETS[chassisPresetSelect.value];
    if (!preset) return;
    build = readForm();
    build.chassis = {...build.chassis, ...preset, preset: chassisPresetSelect.value};
    populateForm();
    renderValidation();
    drawSim();
  };
  mixedPresetBtn.onclick = () => {
    build = applyMixedArmJointPreset(readForm());
    populateForm();
    renderValidation();
  };
  clearOverridesBtn.onclick = () => {
    build = readForm();
    build.arm.joint_overrides = {};
    populateForm();
    renderValidation();
  };
  ids789Btn.onclick = () => {
    build = readForm();
    build.chassis.wheel_ids = {left: 7, back: 8, right: 9};
    populateForm();
    renderValidation();
  };
  ids123Btn.onclick = () => {
    build = readForm();
    build.chassis.wheel_ids = {left: 1, back: 2, right: 3};
    populateForm();
    renderValidation();
  };

  for (const input of root.querySelectorAll("input, select")) {
    if ([armPresetSelect, chassisPresetSelect, importBuildFile, speedSelect].includes(input)) continue;
    if (input.getAttribute?.("data-studio-slider-for")) continue;
    if (input.closest?.(".arm-teleop")) continue;
    input.addEventListener("input", refreshFromForm);
    input.addEventListener("change", refreshFromForm);
  }
  speedSelect.onchange = () => { speedTier = speedSelect.value; };
  keyboardToggle.onclick = () => {
    keyboardEnabled = !keyboardEnabled;
    keyboardToggle.setAttribute("aria-pressed", String(keyboardEnabled));
    keyboardToggle.textContent = keyboardEnabled ? "Keyboard WASD/QE on" : "Keyboard WASD/QE off";
    if (!keyboardEnabled) keys.clear();
  };
  resetPoseBtn.onclick = () => {
    simState = {x: 0, y: 0, yaw: 0, wheelAngles: [0, 0, 0]};
    simVel = {x_mps: 0, y_mps: 0, theta_degps: 0};
    resetFeedbackTracker({keepAnchor: true});
    drawSim();
  };
  function surfaceBaseAlert(base) {
    const alert = base?.alert;
    if (!alert?.message) {
      lastShownBaseAlertKey = "";
      return;
    }
    const key = `${alert.at ?? ""}:${alert.code ?? ""}:${alert.message}`;
    if (key === lastShownBaseAlertKey) return;
    lastShownBaseAlertKey = key;
    statusLine.textContent = "Base alert · " + alert.message;
    showStudioError?.("LeKiwi base · " + alert.message);
  }
  function sendStop(reason) {
    baseStatusRev++;
    if (stopInFlight) {
      pendingStopReason = reason;
      return stopInFlightPromise ?? Promise.resolve();
    }
    stopInFlight = true;
    const run = async (why) => {
      let currentReason = why;
      while (currentReason !== null) {
        try {
          const r = await api("lekiwi-base-stop", {reason: currentReason});
          driveActive = false;
          lastUsbZeroSent = true;
          if (r?.base) baseStatus = r.base;
          surfaceBaseAlert(r?.base);
          renderUsbState();
          onBaseStatusChanged?.(baseStatus);
        } catch (err) {
          lastUsbZeroSent = false;
          usbStatusLine.textContent = err.message;
        }
        currentReason = pendingStopReason;
        pendingStopReason = null;
      }
    };
    stopInFlightPromise = run(reason).finally(() => {
      stopInFlight = false;
      stopInFlightPromise = null;
    });
    return stopInFlightPromise;
  }
  const hasOpenDialog = () => Boolean(typeof document !== "undefined" && document.querySelector?.("dialog[open]"));
  function emergencyStopAll(reason, disarmMsg = "Arm keyboard stopped.", {onlyIfActive = false} = {}) {
    const wasArmActive = Boolean(armTeleop?.isHardwareArmed?.() || armTeleop?.isHardwareBusy?.());
    const wasBaseConnected = Boolean(baseStatus?.connected);
    const wasBaseDriving = Boolean(driveActive || driveInFlight || baseStatus?.driving);
    const wasLocalMotion = Boolean(keys.size || wheelJog || padState.x || padState.y || padState.theta);
    clearAllMotionInputs();
    armTeleop?.clearInputs?.();
    armTeleop?.disarmHardware?.(disarmMsg);
    if (!onlyIfActive || wasArmActive || wasBaseDriving) {
      onStopAll?.();
    }
    if (!onlyIfActive || wasBaseConnected || wasBaseDriving) {
      return sendStop(reason);
    }
    return wasLocalMotion ? Promise.resolve() : Promise.resolve();
  }
  function validateBuildFormInputs() {
    const formInputs = root.querySelectorAll?.("input") ?? [];
    for (const inp of formInputs) {
      if (inp.getAttribute?.("data-studio-slider-for") || inp.closest?.(".arm-teleop")) continue;
      if (!inp.getAttribute?.("data-input-type")) continue;
      if (inp.validity?.badInput) {
        const msg = "Fix invalid numeric entries before saving the LeKiwi build.";
        statusLine.textContent = msg;
        showStudioError?.(msg);
        return false;
      }
      const optional = inp.getAttribute?.("data-optional") === "true";
      if (!optional && !String(inp.value ?? "").trim()) {
        const label = inp.getAttribute?.("aria-label") || inp.id || "field";
        const msg = `Enter a value for ${label} before saving the LeKiwi build.`;
        statusLine.textContent = msg;
        showStudioError?.(msg);
        return false;
      }
      if (typeof validateTypedInput === "function") {
        const res = validateTypedInput(inp);
        if (!res.valid) {
          const msg = res.message || "Fix invalid build fields before saving.";
          statusLine.textContent = msg;
          showStudioError?.(msg);
          return false;
        }
      }
    }
    return true;
  }
  stopAllBtn.onclick = async () => {
    clearAllMotionInputs();
    armTeleop?.clearInputs?.();
    armTeleop?.disarmHardware?.("Arm keyboard stopped.");
    await onStopAll?.();
    await sendStop("ui_stop");
  };
  targetSimBtn.onclick = () => {
    clearAllMotionInputs();
    driveTarget = "sim";
    resetFeedbackTracker();
    targetSimBtn.setAttribute("aria-pressed", "true");
    targetUsbBtn.setAttribute("aria-pressed", "false");
    usbControls.hidden = testScope !== "chassis";
    renderUsbState();
    sendStop("switch_to_sim");
  };
  targetUsbBtn.onclick = () => {
    clearAllMotionInputs();
    driveTarget = "usb";
    resetFeedbackTracker();
    targetSimBtn.setAttribute("aria-pressed", "false");
    targetUsbBtn.setAttribute("aria-pressed", "true");
    usbControls.hidden = testScope === "arm";
    renderUsbState();
  };
  function setScope(nextScope) {
    if (!["both", "chassis", "arm"].includes(nextScope)) return false;
    if (nextScope === "chassis" && isArmMoving?.()) {
      showStudioError?.("Finish or stop Arm A movement before switching to Chassis only.");
      return false;
    }
    if (nextScope !== testScope) {
      clearAllMotionInputs();
      resetFeedbackTracker();
      if (nextScope === "chassis") {
        armTeleop?.clearInputs?.();
        armTeleop?.disarmHardware?.("Switched to Chassis only · USB arm control disarmed.");
      }
      sendStop(nextScope === "arm" ? "scope_arm_only" : "scope_change");
    }
    testScope = nextScope;
    const armOnly = testScope === "arm";
    const chassisOnly = testScope === "chassis";
    if (root.dataset) root.dataset.scope = testScope;
    armCard.hidden = chassisOnly;
    chassisCard.hidden = armOnly;
    driveCard.hidden = false;
    driveHeading.textContent = armOnly ? "3D arm simulator & keyboard control" : "3D omni simulator & base drive";
    targetSimBtn.hidden = armOnly;
    targetUsbBtn.hidden = armOnly;
    speedSelect.hidden = armOnly;
    keyboardToggle.hidden = armOnly;
    resetPoseBtn.hidden = armOnly;
    motorSetupDetails.hidden = armOnly;
    driveSide.hidden = armOnly;
    wheelBench.hidden = armOnly;
    armTeleopHost.hidden = chassisOnly;
    usbControls.hidden = armOnly || (driveTarget !== "usb" && !chassisOnly);
    const picker = get("lekiwi-scope-picker");
    for (const btn of picker?.querySelectorAll?.("button[data-lekiwi-scope]") ?? []) {
      btn.setAttribute("aria-pressed", String(btn.dataset?.lekiwiScope === testScope || btn.getAttribute?.("data-lekiwi-scope") === testScope));
    }
    statusLine.textContent = testScope === "chassis"
      ? "Chassis-only bench test · connect base USB directly or test each wheel in 3D without Arm A."
      : testScope === "arm"
        ? "Arm-only test · Arm A uses the SO-101 motor & voltage profile below while base drive is parked."
        : "Design your SO-101 arm motors, omni chassis, and USB wiring. Test offline in 3D without hardware.";
    renderUsbState();
    drawSim();
    onScopeChanged?.(testScope);
    return true;
  }
  const scopePickerEl = get("lekiwi-scope-picker");
  for (const btn of scopePickerEl?.querySelectorAll?.("button[data-lekiwi-scope]") ?? []) {
    btn.addEventListener("click", () => {
      setScope(btn.dataset?.lekiwiScope ?? btn.getAttribute?.("data-lekiwi-scope"));
    });
  }

  saveBuildBtn.onclick = async () => {
    if (!validateBuildFormInputs()) return;
    build = readForm();
    renderValidation();
    try {
      const res = await api("lekiwi-build-save", {build});
      build = res.build;
      savedBuild = JSON.parse(JSON.stringify(res.build));
      validation = res.validation;
      populateForm();
      renderValidation();
      statusLine.textContent = validation.valid
        ? "LeKiwi build saved in browser."
        : "Draft saved · fix the highlighted electrical/ID errors before connecting base USB.";
    } catch (error) {
      statusLine.textContent = error.message;
      showStudioError?.(error.message);
    }
  };
  exportBuildBtn.onclick = () => {
    if (!validateBuildFormInputs()) return;
    build = readForm();
    renderValidation();
    const slug = (build.name || "lekiwi-build").toLowerCase().replace(/[^a-z0-9]+/g, "-").replace(/^-|-$/g, "") || "lekiwi-build";
    downloadArmJSON(build, `${slug}.json`);
    statusLine.textContent = "Build JSON exported.";
  };
  importBuildBtn.onclick = () => importBuildFile.click();
  importBuildFile.onchange = async event => {
    const file = event.target.files?.[0];
    event.target.value = "";
    if (!file) return;
    try {
      if (file.size > 65536) throw new Error("LeKiwi build JSON must be 64 KB or smaller.");
      const parsed = JSON.parse(await file.text());
      if (!parsed || typeof parsed !== "object" || Array.isArray(parsed) || parsed.schema !== LEKIWI_BUILD_SCHEMA) {
        throw new Error(`Choose a valid "${LEKIWI_BUILD_SCHEMA}" JSON file.`);
      }
      const nextBuild = normalizeLeKiwiBuild(parsed);
      const res = await api("lekiwi-build-save", {build: nextBuild});
      build = res.build;
      savedBuild = JSON.parse(JSON.stringify(res.build));
      validation = res.validation;
      populateForm();
      renderValidation();
      statusLine.textContent = validation.valid
        ? "Imported LeKiwi build JSON."
        : "Imported draft with errors · fix the highlighted electrical/ID issues before connecting USB.";
    } catch (error) {
      statusLine.textContent = error.message;
      showStudioError?.(error.message);
    }
  };
  resetBuildBtn.onclick = async () => {
    if (!await confirmAction("Reset the LeKiwi build designer to 7.4 V SO-101 arm + 12 V omni chassis on dual isolated USB?", "Reset defaults")) return;
    try {
      const res = await api("lekiwi-build-reset");
      build = res.build;
      savedBuild = JSON.parse(JSON.stringify(res.build));
      validation = res.validation;
      populateForm();
      renderValidation();
      statusLine.textContent = "Reset to default LeKiwi build.";
    } catch (error) {
      statusLine.textContent = error.message;
      showStudioError?.(error.message);
    }
  };

  async function usbAction(fn) {
    usbBusy = true;
    renderUsbState();
    try { await fn(); }
    catch (error) {
      usbStatusLine.textContent = error.message;
      showStudioError?.(error.message);
    } finally {
      usbBusy = false;
      renderUsbState();
    }
  }
  usbConnectBtn.onclick = () => usbAction(async () => {
    if (!validateBuildFormInputs()) return;
    clearAllMotionInputs();
    resetFeedbackTracker();
    lastShownPollErr = "";
    baseStatusRev++;
    const res = await api("lekiwi-build-save", {build: readForm(), require_valid: true});
    build = res.build;
    savedBuild = JSON.parse(JSON.stringify(res.build));
    validation = res.validation;
    const standalone = testScope === "chassis" && build.connection.topology === "single_usb" && !isArmConnected?.();
    const connected = await api("lekiwi-base-connect", {standalone});
    baseStatus = connected.base;
    if (testScope === "chassis" && driveTarget === "sim") {
      driveTarget = "usb";
      targetSimBtn.setAttribute("aria-pressed", "false");
      targetUsbBtn.setAttribute("aria-pressed", "true");
    }
    renderValidation();
    onBaseStatusChanged?.(baseStatus);
  });
  usbModeBtn.onclick = () => usbAction(async () => {
    clearAllMotionInputs();
    baseStatusRev++;
    if (!await confirmAction("All three wheel servos must have torque off. Unlock EEPROM, switch Operating Mode to Velocity (1), verify readback, and relock EEPROM?", "Switch to velocity mode")) return;
    const res = await api("lekiwi-base-configure-mode", {confirmed: true});
    baseStatus = res.base;
    onBaseStatusChanged?.(baseStatus);
  });
  usbReleaseBtn.onclick = () => usbAction(async () => {
    clearAllMotionInputs();
    baseStatusRev++;
    if (!await confirmAction("Stop the wheels and disable holding torque on all three LeKiwi base servos?", "Release wheel torque")) return;
    const res = await api("lekiwi-base-release-torque", {confirmed: true});
    baseStatus = res.base;
    onBaseStatusChanged?.(baseStatus);
  });
  usbDisconnectBtn.onclick = () => usbAction(async () => {
    clearAllMotionInputs();
    resetFeedbackTracker();
    lastShownPollErr = "";
    baseStatusRev++;
    const res = await api("lekiwi-base-disconnect");
    baseStatus = res.base;
    onBaseStatusChanged?.(baseStatus);
  });
  scanBusBtn.onclick = () => usbAction(async () => {
    clearAllMotionInputs();
    baseStatusRev++;
    const draft = readForm();
    const extra_ids = LEKIWI_WHEEL_ORDER
      .map(w => draft.chassis.wheel_ids[w])
      .filter(id => Number.isInteger(id) && id >= 1 && id <= 253);
    const rangeLabel = scanRangeText(draft);
    provisionBlockedByConnect = false;
    provisionStatusLine.textContent = `Scanning IDs ${rangeLabel}…`;
    try {
      const res = await api("lekiwi-bus-scan", {extra_ids});
      const servos = res?.servos ?? [];
      const collisions = res?.collisions ?? [];
      if (collisions.length) {
        provisionStatusLine.textContent = `Collision detected on ID ${collisions.join(", ")} — multiple motors likely share the same ID (e.g. factory ID 1). Unplug other motors so only one is connected.`;
      } else if (!servos.length) {
        provisionStatusLine.textContent = `No motors responded on IDs ${rangeLabel}. Check chassis power, 3-pin cable, and USB port (unknown motors at IDs 21–253 are not scanned).`;
      } else {
        const list = servos.map(s => {
          if (s.model === null && s.status) return `ID ${s.id} (Fault 0x${s.status.toString(16)})`;
          const modelNote = s.model && s.model !== 777 ? `model ${s.model}, ` : "";
          const faultNote = s.status ? `, fault 0x${s.status.toString(16)}` : "";
          return `ID ${s.id} (${modelNote}Mode ${s.mode ?? "?"}, ${Number.isFinite(s.voltage) ? s.voltage.toFixed(1) + "V" : "?V"}, ${Number.isFinite(s.temperature) ? s.temperature + "°C" : "?°C"}${faultNote})`;
        }).join(" · ");
        provisionStatusLine.textContent = `Found ${servos.length} motor(s): ${list}`;
      }
    } catch (error) {
      provisionStatusLine.textContent = error.message;
      throw error;
    }
  });
  for (const w of LEKIWI_WHEEL_ORDER) {
    provisionBtns[w].onclick = () => usbAction(async () => {
      clearAllMotionInputs();
      baseStatusRev++;
      provisionBlockedByConnect = false;
      const failProvision = msg => {
        provisionStatusLine.textContent = msg;
        throw new Error(msg);
      };
      for (const [label, rawVal] of [
        ["chassis idle min voltage", chIdleMinV.value],
        ["chassis max safe voltage", chMaxV.value],
        ...LEKIWI_WHEEL_ORDER.map(name => [`${name} wheel ID`, wheelIdInputs[name].value]),
      ]) {
        if (typeof rawVal !== "string" || !rawVal.trim() || !Number.isFinite(Number(rawVal))) {
          failProvision(`Enter a valid ${label} before setting wheel motor IDs.`);
        }
      }
      const draft = readForm();
      const title = w[0].toUpperCase() + w.slice(1);
      const targetId = draft.chassis.wheel_ids[w];
      if (!Number.isInteger(targetId) || targetId < 1 || targetId > 253) {
        failProvision(`Invalid target ID for ${w} wheel. Choose an integer from 1 to 253.`);
      }
      const draftCheck = validateLeKiwiBuild(draft);
      const blockingCodes = new Set(["CHASSIS_VOLTAGE_INVALID", "INVALID_WHEEL_ID", "DUPLICATE_WHEEL_IDS", "SINGLE_BUS_ID_COLLISION"]);
      const blockingErr = draftCheck.errors.find(e => blockingCodes.has(e.code));
      if (blockingErr) failProvision(blockingErr.message);
      if (draft.chassis.idle_min_v < 4.5 || draft.chassis.max_v > 16 || draft.chassis.idle_min_v >= draft.chassis.max_v) {
        failProvision("Chassis voltage bounds must satisfy 4.5 V <= idle min < max safe <= 16 V.");
      }
      const rangeLabel = scanRangeText(draft);
      const ok = await confirmAction(
        `Plug ONLY the ${title} wheel motor into the chassis USB controller (unplug the other two wheels and keep the arm unplugged). Studio scans IDs ${rangeLabel} (unknown motors at IDs 21–253 are not scanned), checks for collisions (10 clean reads), unlocks EEPROM, sets ID ${targetId} and Velocity Mode (1), verifies readback, and relocks EEPROM.`,
        `Set ${title} wheel to ID ${targetId}`,
      );
      if (!ok) return;
      provisionStatusLine.textContent = `Provisioning ${title} wheel → ID ${targetId}…`;
      try {
        const res = await api("lekiwi-wheel-provision", {wheel: w, confirmed: true, build: draft});
        const p = res.provisioned;
        provisionedWheels[w] = p;
        const unsaved = JSON.stringify(draft.chassis.wheel_ids) !== JSON.stringify(savedBuild.chassis.wheel_ids) ||
          draft.chassis.idle_min_v !== savedBuild.chassis.idle_min_v ||
          draft.chassis.max_v !== savedBuild.chassis.max_v;
        provisionStatusLine.textContent = `${title} wheel set to ID ${p.id} (was ID ${p.previous_id}) · Velocity Mode 1 · EEPROM locked · ${p.voltage.toFixed(1)} V · ${p.temperature}°C. Unplug it and connect the next wheel.${unsaved ? " Click Save build to keep these wheel IDs." : ""}`;
      } catch (error) {
        provisionStatusLine.textContent = error.message;
        throw error;
      }
    });
  }

  function isTypingTarget(target) {
    if (!target) return false;
    const tag = target.tagName;
    return tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || target.isContentEditable || Boolean(target.closest?.(".CodeMirror"));
  }
  window.addEventListener("keydown", event => {
    if (!visible) return;
    if (event.code === "Escape") {
      if (hasOpenDialog() && !driveActive && !armTeleop?.isHardwareArmed?.() && !armTeleop?.hasActiveInput?.() && !keys.size && !wheelJog) return;
      emergencyStopAll("escape", "Arm keyboard stopped.", {onlyIfActive: true});
      return;
    }
    if (testScope === "arm" || !keyboardEnabled || isTypingTarget(event.target) || hasOpenDialog()) return;
    if (event.code === "Space") {
      const btnLike = ["BUTTON", "SUMMARY", "A"].includes(event.target?.tagName);
      const activeMotion = driveActive || keys.size > 0 || Boolean(wheelJog) || Boolean(padState.x || padState.y || padState.theta) || Boolean(armTeleop?.isHardwareArmed?.());
      if (btnLike && !activeMotion) return;
      event.preventDefault();
      stopLatched = true;
      emergencyStopAll("space_stop", "Arm keyboard stopped.", {onlyIfActive: true});
      return;
    }
    if (["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"].includes(event.code)) {
      event.preventDefault();
      keys.add(event.code);
    }
  });
  window.addEventListener("keyup", event => { keys.delete(event.code); });
  const releaseGlobalJog = () => {
    if (!wheelJog) return;
    clearWheelJog();
    stopLatched = true;
    drawSim();
    if (driveTarget === "usb" && baseStatus?.connected) sendStop("jog_release");
  };
  window.addEventListener("pointerup", releaseGlobalJog);
  window.addEventListener("pointercancel", releaseGlobalJog);
  window.addEventListener("blur", () => {
    emergencyStopAll("window_blur", "Window lost focus · USB arm control disarmed.", {onlyIfActive: true});
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      emergencyStopAll("tab_hidden", "Tab hidden · USB arm control disarmed.", {onlyIfActive: true});
    }
  });

  function ensureViewer() {
    if (viewer || !visible) return;
    try {
      viewer = createViewer(viewerCanvas, SO101_MODEL, viewerResetBtn);
    } catch {
      gamepadStatus.textContent = "3D preview is unavailable in this browser. Designer and controls still work.";
    }
  }

  function drawSim() {
    if (!viewer) return;
    const armConnected = Boolean(isArmConnected?.());
    const livePose = armConnected ? (getArmPose?.() ?? {}) : (armTeleop?.getSimPose?.() ?? getArmPose?.() ?? {});
    const motor = armTeleop?.getActiveHighlight?.() ?? undefined;
    viewer.scene([{label: "A", pose: livePose, ...(motor ? {motor} : {})}]);
    if (testScope === "arm") {
      viewer.base({visible: false});
      return;
    }
    viewer.base({
      visible: true,
      showArm: testScope !== "chassis",
      highlightWheel: wheelJog ? LEKIWI_WHEEL_ORDER.indexOf(wheelJog.wheel) : -1,
      x: simState.x,
      y: simState.y,
      yaw: simState.yaw,
      wheelAngles: simState.wheelAngles,
      wheelRadiusM: build.chassis.wheel_radius_mm / 1000,
      baseRadiusM: build.chassis.base_radius_mm / 1000,
    });
  }

  function currentGamepad() {
    if (build.connection.controller === "keyboard_only" || typeof navigator.getGamepads !== "function") return null;
    const list = navigator.getGamepads();
    for (const gp of list ?? []) {
      if (gp && gp.connected) return gp;
    }
    return null;
  }

  function pollBaseInBackground(now) {
    if (isArmMoving?.() || armTeleop?.isHardwareArmed?.() || armTeleop?.hasActiveInput?.()) return;
    const watchdogMs = Number.isFinite(savedBuild.connection?.watchdog_ms) ? savedBuild.connection.watchdog_ms : 500;
    const pollIntervalMs = driveActive
      ? Math.max(400, Math.min(1000, watchdogMs - 150))
      : ((driveTarget === "usb" && testScope !== "arm" && visible) ? 200 : 1000);
    if (driveActive && (watchdogMs < 350 || now - lastUsbSendMs > 50)) return;
    if (baseStatus?.connected && !usbBusy && !driveInFlight && !pollInFlight && !stopInFlight && now - lastUsbPollMs >= pollIntervalMs) {
      lastUsbPollMs = now;
      pollInFlight = true;
      const rev = baseStatusRev;
      api("lekiwi-base-poll").then(r => {
        if (rev !== baseStatusRev) return;
        lastShownPollErr = "";
        if (r?.base) {
          baseStatus = r.base;
          driveActive = Boolean(r.base.driving);
        }
        surfaceBaseAlert(r?.base);
        renderUsbState();
        if (visible && driveTarget === "usb") drawSim();
        onBaseStatusChanged?.(baseStatus);
      }).catch(err => {
        if (rev !== baseStatusRev) return;
        driveActive = false;
        const msg = String(err?.message ?? "Base poll failed");
        usbStatusLine.textContent = `Base poll error · ${msg}`;
        if (msg !== lastShownPollErr) {
          lastShownPollErr = msg;
          showStudioError?.(`LeKiwi base · ${msg}`);
        }
        updateSimSourceBadge();
      }).finally(() => {
        pollInFlight = false;
      });
    }
  }
  function tick(now) {
    if (!visible) { rafId = 0; return; }
    const dt = lastFrameMs ? Math.min(0.1, (now - lastFrameMs) / 1000) : 0;
    lastFrameMs = now;
    if (hasOpenDialog()) {
      if (driveActive || keys.size || wheelJog || padState.x || padState.y || padState.theta || armTeleop?.isHardwareArmed?.() || armTeleop?.hasActiveInput?.()) {
        emergencyStopAll("dialog_open", "Dialog opened · USB arm control disarmed.", {onlyIfActive: true});
      }
      rafId = requestAnimationFrame(tick);
      return;
    }
    if (testScope === "arm") {
      armTeleop?.tick?.(now, dt);
      pollBaseInBackground(now);
      rafId = requestAnimationFrame(tick);
      return;
    }
    if (testScope !== "chassis") armTeleop?.tick?.(now, dt);
    const gp = currentGamepad();
    const cmd = mixer.compute({keys: keyboardEnabled ? keys : new Set(), gamepad: gp, speedTier, pad: padState});
    if (gp) {
      gamepadStatus.textContent = `Gamepad connected: ${gp.id} · LX ${cmd.axes.lx.toFixed(2)} · LY ${cmd.axes.ly.toFixed(2)} · Turn ${cmd.axes.rx.toFixed(2)}`;
    } else if (build.connection.controller === "keyboard_only") {
      gamepadStatus.textContent = "Gamepad disabled by build profile · use WASD/QE or the hold buttons.";
    } else {
      gamepadStatus.textContent = "No gamepad detected · press a button on your PS2-to-USB adapter or use WASD/QE.";
    }

    if (!cmd.active && !wheelJog && !cmd.stopRequested) stopLatched = false;
    if (cmd.stopRequested) {
      clearAllMotionInputs();
    }
    const blocked = cmd.stopRequested || stopLatched || Boolean(isArmMoving?.()) || Boolean(armTeleop?.isHardwareBusy?.());
    const activeJog = !blocked && wheelJog ? wheelJog : null;
    const activeVel = blocked || activeJog
      ? {x_mps: 0, y_mps: 0, theta_degps: 0}
      : {x_mps: cmd.x_mps, y_mps: cmd.y_mps, theta_degps: cmd.theta_degps};
    simVel = activeVel;
    let wheelRaw;
    let jogSignedRaw = 0;
    const activeSpec = driveTarget === "usb" ? savedBuild : build;
    if (activeJog) {
      const tierScale = speedTier === "slow" ? 0.35 : speedTier === "fast" ? 1.0 : 0.65;
      const benchMag = Math.round(Math.min(LEKIWI_BENCH_JOG_MAX_RAW, Math.max(200, activeSpec.chassis.max_wheel_raw)) * tierScale);
      jogSignedRaw = activeJog.dir * benchMag;
      const dirSign = activeSpec.chassis.wheel_directions[activeJog.wheel] === -1 ? -1 : 1;
      wheelRaw = {left: 0, back: 0, right: 0};
      wheelRaw[activeJog.wheel] = jogSignedRaw * dirSign;
    } else {
      wheelRaw = leKiwiBodyToWheelRaw(activeVel.x_mps, activeVel.y_mps, activeVel.theta_degps, activeSpec.chassis);
    }

    if (driveTarget === "sim") {
      if (activeJog) {
        const idx = LEKIWI_WHEEL_ORDER.indexOf(activeJog.wheel);
        const dirSign = activeSpec.chassis.wheel_directions[activeJog.wheel] === -1 ? -1 : 1;
        const radps = ((wheelRaw[activeJog.wheel] * dirSign) / (4096 / 360)) * (Math.PI / 180);
        simState.wheelAngles[idx] += radps * dt;
      } else {
        const c = Math.cos(simState.yaw), s = Math.sin(simState.yaw);
        simState.x = Math.max(-1.0, Math.min(1.0, simState.x + (activeVel.x_mps * c - activeVel.y_mps * s) * dt));
        simState.y = Math.max(-1.0, Math.min(1.0, simState.y + (activeVel.x_mps * s + activeVel.y_mps * c) * dt));
        simState.yaw += activeVel.theta_degps * (Math.PI / 180) * dt;
        const order = ["left", "back", "right"];
        for (let i = 0; i < 3; i++) {
          const dirSign = activeSpec.chassis.wheel_directions[order[i]] === -1 ? -1 : 1;
          const radps = ((wheelRaw[order[i]] * dirSign) / (4096 / 360)) * (Math.PI / 180);
          simState.wheelAngles[i] += radps * dt;
        }
      }
      drawSim();
    } else {
      const fb = stepLeKiwiFeedbackSim(simState, fbTracker, baseStatus, savedBuild.chassis, dt, now, savedBuild.connection.watchdog_ms);
      lastLiveFeedback = fb;
      updateSimSourceBadge();
      if (baseStatus?.connected && !usbBusy) {
        const wantMotion = Boolean(activeJog || cmd.active);
        const canSendDrive = wantMotion && !blocked && !baseStatus.needs_velocity_mode && !baseStatus.voltage_unsafe;
        if (!canSendDrive && (driveActive || !lastUsbZeroSent)) {
          sendStop(cmd.stopRequested ? cmd.source : blocked ? "interlock" : "idle");
        } else if (canSendDrive && !driveInFlight && !pollInFlight && !stopInFlight && now - lastUsbSendMs >= 100) {
          lastUsbSendMs = now;
          lastUsbZeroSent = false;
          driveActive = true;
          driveInFlight = true;
          const req = activeJog
            ? api("lekiwi-base-jog-wheel", {wheel: activeJog.wheel, speed_raw: jogSignedRaw})
            : api("lekiwi-base-drive", activeVel);
          req.then(r => {
            if (r?.stale || !r?.driving) driveActive = false;
          }).catch(err => {
            driveActive = false;
            usbStatusLine.textContent = err.message;
          }).finally(() => {
            driveInFlight = false;
          });
        }
        drawSim();
      } else if (activeJog) {
        drawSim();
      }
    }
    pollBaseInBackground(now);

    if (driveTarget === "usb" && baseStatus?.connected) {
      const fb = lastLiveFeedback;
      const measuredLine = `Live USB feedback · x ${fb.bodyVel.x_mps.toFixed(2)} m/s · y ${fb.bodyVel.y_mps.toFixed(2)} m/s · turn ${fb.bodyVel.theta_degps.toFixed(0)} deg/s${fb.stale ? " (stale)" : ""}\nMeasured: Left ${fb.wheelVelRaw.left} · Back ${fb.wheelVelRaw.back} · Right ${fb.wheelVelRaw.right} ticks/s`;
      const cmdLine = (activeJog || cmd.active)
        ? `\nCmd: Left ${wheelRaw.left} · Back ${wheelRaw.back} · Right ${wheelRaw.right} ticks/s`
        : "";
      readout.textContent = measuredLine + cmdLine;
    } else {
      readout.textContent = activeJog
        ? `Wheel bench test (${activeJog.wheel} ID ${build.chassis.wheel_ids[activeJog.wheel]})\nLeft ${wheelRaw.left} · Back ${wheelRaw.back} · Right ${wheelRaw.right} ticks/s`
        : `x ${activeVel.x_mps.toFixed(2)} m/s · y ${activeVel.y_mps.toFixed(2)} m/s · turn ${activeVel.theta_degps.toFixed(0)} deg/s (${cmd.source})\nLeft ${wheelRaw.left} · Back ${wheelRaw.back} · Right ${wheelRaw.right} ticks/s`;
    }
    rafId = requestAnimationFrame(tick);
  }

  function setVisible(next) {
    if (visible === next) return;
    visible = next;
    root.hidden = !visible;
    if (visible) {
      ensureViewer();
      populateForm();
      renderValidation();
      renderUsbState();
      drawSim();
      lastFrameMs = 0;
      if (!rafId) rafId = requestAnimationFrame(tick);
    } else {
      cancelAnimationFrame(rafId);
      rafId = 0;
      emergencyStopAll("panel_hidden", "LeKiwi workspace hidden · USB arm control disarmed.", {onlyIfActive: true});
    }
  }

  async function loadInitial() {
    try {
      const res = await api("lekiwi-build-get");
      if (res?.build) {
        build = normalizeLeKiwiBuild(res.build);
        savedBuild = JSON.parse(JSON.stringify(build));
        populateForm();
        renderValidation();
      }
      const st = await api("lekiwi-base-status");
      baseStatus = st?.base ?? null;
      renderUsbState();
      onBaseStatusChanged?.(baseStatus);
    } catch { /* Offline fallback keeps defaults. */ }
  }
  loadInitial();

  return {
    getBuild: () => JSON.parse(JSON.stringify(savedBuild)),
    getDraftBuild: () => JSON.parse(JSON.stringify(build)),
    getValidation: () => validation,
    getArmHealthProfile: () => leKiwiArmHealthProfile(savedBuild),
    getScope: () => testScope,
    setScope,
    isBaseConnected: () => Boolean(baseStatus?.connected),
    isBaseDriving: () => Boolean(driveActive || driveInFlight || baseStatus?.driving),
    isArmJogging: () => Boolean(armTeleop?.isHardwareBusy?.()),
    disarmArmTeleop: reason => { armTeleop?.clearInputs?.(); armTeleop?.disarmHardware?.(reason); },
    refreshArmPose() { armTeleop?.sync?.(); if (visible) drawSim(); },
    setBaseStatus(next) {
      baseStatusRev++;
      baseStatus = next ?? null;
      if (!baseStatus?.connected) resetFeedbackTracker();
      surfaceBaseAlert(baseStatus);
      renderUsbState();
      onBaseStatusChanged?.(baseStatus);
    },
    sync() {
      const shouldShow = activeMode === "lekiwi" && !get("setup").hidden;
      setVisible(shouldShow);
      if (shouldShow) { renderUsbState(); drawSim(); }
    },
  };
}
