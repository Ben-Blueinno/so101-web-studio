"use strict";

// Declarative, data-specified input field definitions, validation, and
// progressive enhancement (unit pills, steppers, synchronized range sliders,
// and gear-ratio quick-pick chips). Zero hard DOM dependency for apply/validate.

const STUDIO_INPUT_TYPES = Object.freeze({
  voltage: Object.freeze({
    htmlType: "number", inputmode: "decimal", unit: "V",
    min: 4.5, max: 16, step: "0.1", stepDelta: 0.1,
    stepper: true, hint: "Voltage (4.5–16 V)",
  }),
  percent: Object.freeze({
    htmlType: "number", inputmode: "decimal", unit: "%",
    min: 0, max: 100, step: "0.1", stepDelta: 1,
    hint: "Percent (0–100%)",
  }),
  "percent-int": Object.freeze({
    htmlType: "number", inputmode: "decimal", unit: "%",
    min: 10, max: 100, step: "any", stepDelta: 5,
    integer: false, slider: true, hint: "Percent (10–100%)",
  }),
  gain: Object.freeze({
    htmlType: "number", inputmode: "numeric", unit: "",
    min: 0, max: 254, step: "1", stepDelta: 1,
    integer: true, hint: "Register gain (0–254)",
  }),
  "temp-c": Object.freeze({
    htmlType: "number", inputmode: "numeric", unit: "°C",
    min: 35, max: 80, step: "1", stepDelta: 1,
    integer: true, stepper: true, hint: "Overheat threshold (35–80 °C)",
  }),
  "distance-mm": Object.freeze({
    htmlType: "number", inputmode: "decimal", unit: "mm",
    min: 15, max: 400, step: "any", stepDelta: 5,
    integer: false, stepper: true, hint: "Millimeters",
  }),
  "velocity-raw": Object.freeze({
    htmlType: "number", inputmode: "numeric", unit: "ticks/s",
    min: 200, max: 7000, step: "1", stepDelta: 100,
    integer: true, slider: true, hint: "Wheel speed cap (200–7000 ticks/s)",
  }),
  "speed-linear": Object.freeze({
    htmlType: "number", inputmode: "decimal", unit: "m/s",
    min: 0.05, max: 1.0, step: "any", stepDelta: 0.05,
    slider: true, hint: "Linear speed (0.05–1.0 m/s)",
  }),
  "speed-angular": Object.freeze({
    htmlType: "number", inputmode: "decimal", unit: "deg/s",
    min: 10, max: 240, step: "any", stepDelta: 5,
    integer: false, slider: true, hint: "Rotation speed (10–240 deg/s)",
  }),
  "servo-id": Object.freeze({
    htmlType: "number", inputmode: "numeric", unit: "ID",
    min: 1, max: 253, step: "1", stepDelta: 1,
    integer: true, stepper: true, hint: "Servo ID (1–253)",
  }),
  "duration-ms": Object.freeze({
    htmlType: "number", inputmode: "numeric", unit: "ms",
    min: 150, max: 5000, step: "1", stepDelta: 50,
    integer: true, slider: true, hint: "Milliseconds",
  }),
  "ratio-01": Object.freeze({
    htmlType: "number", inputmode: "decimal", unit: "",
    min: 0.02, max: 0.40, step: "any", stepDelta: 0.01,
    slider: true, hint: "Normalized deadzone (0.02–0.40)",
  }),
  "angle-or-pct": Object.freeze({
    htmlType: "number", inputmode: "decimal", unit: "°/%",
    step: "any", stepDelta: 0.5, stepper: true,
    hint: "Degrees or gripper %",
  }),
  angle: Object.freeze({
    htmlType: "number", inputmode: "decimal", unit: "°",
    step: "any", stepDelta: 1, hint: "Joint angle (°)",
  }),
  "gear-ratio": Object.freeze({
    htmlType: "text", inputmode: "text", unit: "ratio",
    pattern: "^\\d+(?:\\.\\d+)?:\\d+(?:\\.\\d+)?$",
    presets: Object.freeze(["1:345", "1:191", "1:147"]),
    hint: "Gear ratio (e.g. 1:345)",
  }),
  identifier: Object.freeze({
    htmlType: "text", inputmode: "text", unit: "",
    pattern: "^[A-Za-z0-9_-]{1,60}$",
    hint: "Letters, numbers, _ or -",
  }),
  name: Object.freeze({
    htmlType: "text", inputmode: "text", unit: "",
    hint: "Text label",
  }),
});

function studioInputAttr(input, key) {
  if (!input) return null;
  if (typeof input.getAttribute === "function") return input.getAttribute(key);
  return input.attributes?.[key] ?? null;
}

function studioInputSetAttr(input, key, value) {
  if (!input || value === undefined || value === null) return;
  const s = String(value);
  if (typeof input.setAttribute === "function") input.setAttribute(key, s);
  else {
    input.attributes ??= {};
    input.attributes[key] = s;
  }
  if (key === "type" && typeof input === "object") {
    try { input.type = s; } catch { /* Read-only mock property. */ }
  }
}

function studioInputParseNum(raw) {
  if (raw === undefined || raw === null) return NaN;
  const s = String(raw).trim();
  if (!s) return NaN;
  return Number(s);
}

function studioInputDecimals(stepValue) {
  if (!Number.isFinite(stepValue) || stepValue <= 0) return 0;
  const s = String(stepValue);
  const dot = s.indexOf(".");
  return dot >= 0 ? Math.min(6, s.length - dot - 1) : 0;
}

function studioFormatNumeric(value, stepDelta) {
  if (!Number.isFinite(value)) return "";
  const decimals = studioInputDecimals(stepDelta);
  const factor = Math.pow(10, decimals);
  const rounded = Math.round(value * factor) / factor;
  return decimals > 0 ? rounded.toFixed(decimals).replace(/\.?0+$/, "") : String(Math.round(rounded));
}

function applyInputFieldSpec(input, typeName, overrides = {}) {
  const spec = Object.hasOwn(STUDIO_INPUT_TYPES, typeName) ? STUDIO_INPUT_TYPES[typeName] : null;
  if (!input || !spec) return input;
  const htmlType = overrides.htmlType ?? spec.htmlType;
  const inputmode = overrides.inputmode ?? spec.inputmode;
  const unit = overrides.unit !== undefined ? overrides.unit : spec.unit;
  const min = overrides.min !== undefined ? overrides.min : spec.min;
  const max = overrides.max !== undefined ? overrides.max : spec.max;
  const step = overrides.step !== undefined ? overrides.step : spec.step;
  const stepDelta = overrides.stepDelta !== undefined ? overrides.stepDelta : (spec.stepDelta ?? (Number.isFinite(Number(step)) ? Number(step) : 1));
  const pattern = overrides.pattern !== undefined ? overrides.pattern : spec.pattern;
  const slider = overrides.slider !== undefined ? overrides.slider : Boolean(spec.slider);
  const stepper = overrides.stepper !== undefined ? overrides.stepper : Boolean(spec.stepper);
  const hint = overrides.hint ?? spec.hint;

  studioInputSetAttr(input, "data-input-type", typeName);
  studioInputSetAttr(input, "type", htmlType);
  if (inputmode) studioInputSetAttr(input, "inputmode", inputmode);
  if (unit !== undefined && unit !== "") studioInputSetAttr(input, "data-unit", unit);
  if (min !== undefined && min !== null && min !== "") studioInputSetAttr(input, "min", min);
  if (max !== undefined && max !== null && max !== "") studioInputSetAttr(input, "max", max);
  if (step !== undefined && step !== null && step !== "") studioInputSetAttr(input, "step", step);
  if (stepDelta !== undefined && Number.isFinite(Number(stepDelta))) {
    studioInputSetAttr(input, "data-step", stepDelta);
  }
  if (spec.integer || overrides.integer) studioInputSetAttr(input, "data-integer", "true");
  if (slider) studioInputSetAttr(input, "data-slider", "true");
  if (stepper) studioInputSetAttr(input, "data-stepper", "true");
  if (overrides.optional) studioInputSetAttr(input, "data-optional", "true");
  if (pattern) studioInputSetAttr(input, "pattern", pattern);
  if (htmlType === "text") {
    if (!studioInputAttr(input, "autocomplete")) studioInputSetAttr(input, "autocomplete", "off");
    if (!studioInputAttr(input, "spellcheck")) studioInputSetAttr(input, "spellcheck", "false");
  }
  if (hint && !studioInputAttr(input, "title")) studioInputSetAttr(input, "title", hint);
  return input;
}

function validateTypedInput(input) {
  if (!input) return {valid: true, message: ""};
  const typeName = studioInputAttr(input, "data-input-type");
  const spec = typeName && Object.hasOwn(STUDIO_INPUT_TYPES, typeName) ? STUDIO_INPUT_TYPES[typeName] : null;
  if (!spec) return {valid: true, message: ""};

  const raw = String(input.value ?? "");
  const trimmed = raw.trim();
  const optional = studioInputAttr(input, "data-optional") === "true";
  const applyState = (validity, msg) => {
    studioInputSetAttr(input, "data-validity", validity);
    if (validity === "invalid") studioInputSetAttr(input, "aria-invalid", "true");
    else if (typeof input.removeAttribute === "function") input.removeAttribute("aria-invalid");
    else if (input.attributes) delete input.attributes["aria-invalid"];
    return {valid: validity !== "invalid", message: msg};
  };

  if (!trimmed) {
    if (input.validity?.badInput) return applyState("invalid", "Enter a valid number.");
    if (optional) return applyState("empty", "");
    return applyState("empty", spec.hint ? `${spec.hint} is required.` : "Value is required.");
  }

  const unit = studioInputAttr(input, "data-unit") ?? spec.unit ?? "";
  const unitSuffix = unit && unit !== "ratio" && unit !== "ID" ? ` ${unit}` : "";

  if (spec.htmlType === "number") {
    if (input.validity?.badInput) return applyState("invalid", "Enter a valid number.");
    const num = Number(trimmed);
    if (!Number.isFinite(num)) return applyState("invalid", "Enter a valid number.");
    const isInteger = studioInputAttr(input, "data-integer") === "true" || Boolean(spec.integer);
    if (isInteger && !Number.isInteger(num)) {
      return applyState("invalid", "Enter a whole number.");
    }
    const min = studioInputParseNum(studioInputAttr(input, "min"));
    const max = studioInputParseNum(studioInputAttr(input, "max"));
    if (Number.isFinite(min) && num < min - 1e-9) {
      return applyState("invalid", `Must be at least ${min}${unitSuffix}.`);
    }
    if (Number.isFinite(max) && num > max + 1e-9) {
      return applyState("invalid", `Must be at most ${max}${unitSuffix}.`);
    }
    return applyState("valid", "");
  }

  const pattern = studioInputAttr(input, "pattern") ?? spec.pattern;
  if (pattern) {
    const body = pattern.startsWith("^") && pattern.endsWith("$") ? pattern.slice(1, -1) : pattern;
    const re = new RegExp(`^(?:${body})$`);
    if (!re.test(trimmed)) {
      return applyState("invalid", spec.hint ? `Expected: ${spec.hint}.` : "Invalid format.");
    }
  }
  const maxLen = studioInputParseNum(studioInputAttr(input, "maxlength"));
  if (Number.isFinite(maxLen) && trimmed.length > maxLen) {
    return applyState("invalid", `Must be ${maxLen} characters or fewer.`);
  }
  return applyState("valid", "");
}

function dispatchInputUpdate(input) {
  if (typeof Event === "function" && typeof input.dispatchEvent === "function") {
    input.dispatchEvent(new Event("input", {bubbles: true}));
    input.dispatchEvent(new Event("change", {bubbles: true}));
  } else if (typeof input.dispatch === "function") {
    input.dispatch("input");
    input.dispatch("change");
  } else {
    input.oninput?.({target: input});
    input.onchange?.({target: input});
  }
}

const enhancedInputMeta = new WeakMap();

function syncOneEnhancedInput(input) {
  validateTypedInput(input);
  const meta = enhancedInputMeta.get(input);
  if (!meta) return;
  const disabled = Boolean(input.disabled || input.readOnly);
  if (meta.slider) {
    const val = studioInputParseNum(input.value);
    const min = studioInputParseNum(studioInputAttr(input, "min"));
    const max = studioInputParseNum(studioInputAttr(input, "max"));
    if (Number.isFinite(val)) {
      const clamped = Number.isFinite(min) && Number.isFinite(max) ? Math.max(min, Math.min(max, val)) : val;
      meta.slider.value = String(clamped);
    }
    meta.slider.disabled = disabled;
  }
  if (meta.decBtn) meta.decBtn.disabled = disabled;
  if (meta.incBtn) meta.incBtn.disabled = disabled;
  if (meta.chips) {
    const cur = String(input.value ?? "").trim();
    for (const chip of meta.chips) {
      const active = cur === chip.dataset?.ratioPreset || cur === studioInputAttr(chip, "data-ratio-preset");
      studioInputSetAttr(chip, "aria-pressed", String(active));
      chip.disabled = disabled;
    }
  }
}

function syncTypedInputWidgets(root) {
  const scope = root ?? (typeof document !== "undefined" ? document : null);
  const inputs = scope?.querySelectorAll?.("input") ?? [];
  for (const input of inputs) {
    if (!studioInputAttr(input, "data-input-type")) continue;
    syncOneEnhancedInput(input);
  }
}

function enhanceStudioInputFields(root) {
  const scope = root ?? (typeof document !== "undefined" ? document : null);
  if (!scope || typeof document === "undefined") return;
  const inputs = scope.querySelectorAll?.("input") ?? [];
  for (const input of inputs) {
    if (studioInputAttr(input, "data-studio-slider-for")) continue;
    const typeName = studioInputAttr(input, "data-input-type");
    if (!typeName || !Object.hasOwn(STUDIO_INPUT_TYPES, typeName)) continue;
    if (studioInputAttr(input, "data-input-enhanced") === "true") {
      syncOneEnhancedInput(input);
      continue;
    }
    const spec = STUDIO_INPUT_TYPES[typeName];
    const existingOverrides = {
      ...(studioInputAttr(input, "min") !== null ? {min: studioInputAttr(input, "min")} : {}),
      ...(studioInputAttr(input, "max") !== null ? {max: studioInputAttr(input, "max")} : {}),
      ...(studioInputAttr(input, "step") !== null ? {step: studioInputAttr(input, "step")} : {}),
      ...(studioInputAttr(input, "data-step") !== null ? {stepDelta: Number(studioInputAttr(input, "data-step"))} : {}),
      ...(studioInputAttr(input, "data-unit") !== null ? {unit: studioInputAttr(input, "data-unit")} : {}),
      ...(studioInputAttr(input, "pattern") !== null ? {pattern: studioInputAttr(input, "pattern")} : {}),
      ...(studioInputAttr(input, "data-slider") !== null ? {slider: studioInputAttr(input, "data-slider") === "true"} : {}),
      ...(studioInputAttr(input, "data-stepper") !== null ? {stepper: studioInputAttr(input, "data-stepper") === "true"} : {}),
      ...(studioInputAttr(input, "data-optional") !== null ? {optional: studioInputAttr(input, "data-optional") === "true"} : {}),
    };
    applyInputFieldSpec(input, typeName, existingOverrides);
    studioInputSetAttr(input, "data-input-enhanced", "true");

    const addListener = (evt, fn) => {
      if (typeof input.addEventListener === "function") input.addEventListener(evt, fn);
    };
    if (spec.htmlType === "number") {
      const minNum = studioInputParseNum(studioInputAttr(input, "min"));
      const isInteger = studioInputAttr(input, "data-integer") === "true" || Boolean(spec.integer);
      addListener("keydown", event => {
        if (!event || event.ctrlKey || event.metaKey || event.altKey) return;
        const k = event.key;
        if (k === "e" || k === "E" || k === "+") {
          event.preventDefault?.();
        } else if (k === "-" && Number.isFinite(minNum) && minNum >= 0) {
          event.preventDefault?.();
        } else if (k === "." && isInteger) {
          event.preventDefault?.();
        }
      });
    }
    const onValueChange = () => syncOneEnhancedInput(input);
    addListener("input", onValueChange);
    addListener("change", onValueChange);
    addListener("blur", onValueChange);

    // Preserve exact table-cell DOM structure (existing tests index td.children[0]).
    const inTableCell = Boolean(input.closest?.("td"));
    const canWrap = !inTableCell && !input.hidden && studioInputAttr(input, "type") !== "hidden" &&
      input.parentNode && typeof input.parentNode.insertBefore === "function";
    if (!canWrap) {
      validateTypedInput(input);
      continue;
    }

    const wrap = document.createElement("span");
    wrap.className = "studio-typed-field-wrap";
    const controlRow = document.createElement("span");
    controlRow.className = "studio-typed-control";
    input.parentNode.insertBefore(wrap, input);
    controlRow.append(input);
    wrap.append(controlRow);

    const unit = studioInputAttr(input, "data-unit") ?? spec.unit ?? "";
    if (unit && unit !== "ratio") {
      const badge = document.createElement("span");
      badge.className = "studio-input-unit";
      badge.textContent = unit;
      studioInputSetAttr(badge, "aria-hidden", "true");
      controlRow.append(badge);
    }

    const meta = {};
    const stepDeltaRaw = studioInputParseNum(studioInputAttr(input, "data-step"));
    const stepDelta = Number.isFinite(stepDeltaRaw) && stepDeltaRaw > 0 ? stepDeltaRaw : (spec.stepDelta ?? 1);
    const min = studioInputParseNum(studioInputAttr(input, "min"));
    const max = studioInputParseNum(studioInputAttr(input, "max"));

    if (studioInputAttr(input, "data-stepper") === "true" && spec.htmlType === "number") {
      const steppers = document.createElement("span");
      steppers.className = "studio-input-steppers";
      const makeBtn = (delta, text, label) => {
        const btn = document.createElement("button");
        btn.type = "button";
        btn.className = "studio-stepper-btn";
        btn.textContent = text;
        studioInputSetAttr(btn, "tabindex", "-1");
        studioInputSetAttr(btn, "aria-label", label);
        const onClick = () => {
          if (input.disabled || input.readOnly) return;
          const base = studioInputParseNum(input.value);
          const cur = Number.isFinite(base) ? base : (Number.isFinite(min) ? min : 0);
          let next = cur + delta;
          if (Number.isFinite(min)) next = Math.max(min, next);
          if (Number.isFinite(max)) next = Math.min(max, next);
          input.value = studioFormatNumeric(next, stepDelta);
          dispatchInputUpdate(input);
          syncOneEnhancedInput(input);
        };
        if (typeof btn.addEventListener === "function") btn.addEventListener("click", onClick);
        else btn.onclick = onClick;
        return btn;
      };
      const baseLabel = studioInputAttr(input, "aria-label") || input.id || typeName;
      meta.decBtn = makeBtn(-stepDelta, "−", `Decrease ${baseLabel}`);
      meta.incBtn = makeBtn(stepDelta, "+", `Increase ${baseLabel}`);
      steppers.append(meta.decBtn, meta.incBtn);
      controlRow.append(steppers);
    }

    if (studioInputAttr(input, "data-slider") === "true" && spec.htmlType === "number" &&
        Number.isFinite(min) && Number.isFinite(max) && max > min) {
      const slider = document.createElement("input");
      studioInputSetAttr(slider, "type", "range");
      slider.className = "studio-input-slider";
      studioInputSetAttr(slider, "data-studio-slider-for", input.id || studioInputAttr(input, "data-field") || typeName);
      studioInputSetAttr(slider, "min", min);
      studioInputSetAttr(slider, "max", max);
      studioInputSetAttr(slider, "step", spec.integer ? 1 : stepDelta);
      const baseLabel = studioInputAttr(input, "aria-label") || input.id || typeName;
      studioInputSetAttr(slider, "aria-label", `${baseLabel} slider`);
      const onSlide = () => {
        if (input.disabled || input.readOnly) return;
        const val = studioInputParseNum(slider.value);
        if (!Number.isFinite(val)) return;
        input.value = studioFormatNumeric(val, stepDelta);
        dispatchInputUpdate(input);
        syncOneEnhancedInput(input);
      };
      if (typeof slider.addEventListener === "function") {
        slider.addEventListener("input", onSlide);
        slider.addEventListener("change", onSlide);
      } else {
        slider.oninput = onSlide;
      }
      meta.slider = slider;
      wrap.append(slider);
    }

    if (typeName === "gear-ratio" && Array.isArray(spec.presets) && spec.presets.length) {
      const chipsWrap = document.createElement("span");
      chipsWrap.className = "studio-ratio-chips";
      meta.chips = [];
      for (const preset of spec.presets) {
        const chip = document.createElement("button");
        chip.type = "button";
        chip.className = "studio-ratio-chip";
        chip.textContent = preset;
        studioInputSetAttr(chip, "data-ratio-preset", preset);
        studioInputSetAttr(chip, "aria-pressed", "false");
        const onPick = () => {
          if (input.disabled || input.readOnly) return;
          input.value = preset;
          dispatchInputUpdate(input);
          syncOneEnhancedInput(input);
        };
        if (typeof chip.addEventListener === "function") chip.addEventListener("click", onPick);
        else chip.onclick = onPick;
        meta.chips.push(chip);
        chipsWrap.append(chip);
      }
      wrap.append(chipsWrap);
    }

    enhancedInputMeta.set(input, meta);
    syncOneEnhancedInput(input);
  }
}
