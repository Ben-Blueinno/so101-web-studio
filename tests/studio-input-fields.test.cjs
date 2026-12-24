const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const root = path.join(__dirname, "..");

function makeDomNode(tag = "div") {
  let value = "";
  let text = "";
  const node = {
    tagName: String(tag).toUpperCase(),
    id: "",
    className: "",
    type: "",
    hidden: false,
    disabled: false,
    readOnly: false,
    parentNode: null,
    children: [],
    attributes: {},
    listeners: new Map(),
    get dataset() {
      const ds = {};
      for (const [k, v] of Object.entries(this.attributes)) {
        if (k.startsWith("data-")) {
          ds[k.slice(5).replace(/-([a-z])/g, (_, ch) => ch.toUpperCase())] = v;
        }
      }
      return ds;
    },
    get value() { return value; },
    set value(v) { value = String(v ?? ""); },
    get textContent() { return text; },
    set textContent(v) { text = String(v ?? ""); },
    setAttribute(k, v) {
      const s = String(v);
      this.attributes[k] = s;
      if (k === "id") this.id = s;
      if (k === "type") this.type = s;
    },
    getAttribute(k) { return Object.hasOwn(this.attributes, k) ? this.attributes[k] : null; },
    removeAttribute(k) { delete this.attributes[k]; },
    append(...nodes) {
      for (const n of nodes) {
        if (n && typeof n === "object") {
          if (n.parentNode && Array.isArray(n.parentNode.children)) {
            const idx = n.parentNode.children.indexOf(n);
            if (idx >= 0) n.parentNode.children.splice(idx, 1);
          }
          n.parentNode = this;
        }
        this.children.push(n);
      }
    },
    insertBefore(newNode, refNode) {
      const idx = this.children.indexOf(refNode);
      if (newNode && typeof newNode === "object") newNode.parentNode = this;
      if (idx < 0) this.children.push(newNode);
      else this.children.splice(idx, 0, newNode);
    },
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, []);
      this.listeners.get(type).push(fn);
    },
    dispatchEvent(event) {
      for (const fn of this.listeners.get(event.type) ?? []) {
        fn({target: this, preventDefault() { event.defaultPrevented = true; }, ...event});
      }
    },
    dispatch(type, extra = {}) {
      const evt = {type, defaultPrevented: false, target: this, preventDefault() { evt.defaultPrevented = true; }, ...extra};
      for (const fn of this.listeners.get(type) ?? []) fn(evt);
      if (typeof this["on" + type] === "function") this["on" + type](evt);
      return evt;
    },
    closest(sel) {
      let cur = this;
      while (cur) {
        if (cur.tagName === sel.toUpperCase()) return cur;
        cur = cur.parentNode;
      }
      return null;
    },
    querySelectorAll(sel) {
      const wanted = String(sel).trim().toUpperCase();
      const out = [];
      const walk = n => {
        if (!n || typeof n !== "object") return;
        if (n.tagName === wanted) out.push(n);
        for (const ch of n.children) walk(ch);
      };
      for (const ch of this.children) walk(ch);
      return out;
    },
  };
  return node;
}

function loadInputContext() {
  const ctx = vm.createContext({
    document: {createElement: tag => makeDomNode(tag)},
    Event: function(type) { this.type = type; },
  });
  vm.runInContext(fs.readFileSync(path.join(root, "studio-input-fields.js"), "utf8"), ctx);
  vm.runInContext("this.TYPES = STUDIO_INPUT_TYPES;", ctx);
  return ctx;
}

test("applyInputFieldSpec sets semantic HTML types, inputmode, unit, bounds, and pattern for all specs", () => {
  const ctx = loadInputContext();
  for (const name of Object.keys(ctx.TYPES)) {
    const input = makeDomNode("input");
    ctx.applyInputFieldSpec(input, name);
    assert.equal(input.getAttribute("data-input-type"), name);
    assert.ok(["number", "text"].includes(input.getAttribute("type")));
    assert.ok(input.getAttribute("inputmode"));
  }
  const v = makeDomNode("input");
  ctx.applyInputFieldSpec(v, "voltage", {min: 5, max: 16, step: "0.1"});
  assert.equal(v.getAttribute("type"), "number");
  assert.equal(v.getAttribute("inputmode"), "decimal");
  assert.equal(v.getAttribute("data-unit"), "V");
  assert.equal(v.getAttribute("min"), "5");
  assert.equal(v.getAttribute("max"), "16");

  const ratio = makeDomNode("input");
  ctx.applyInputFieldSpec(ratio, "gear-ratio");
  assert.equal(ratio.getAttribute("pattern"), "^\\d+(?:\\.\\d+)?:\\d+(?:\\.\\d+)?$");
  assert.equal(ratio.getAttribute("autocomplete"), "off");
  assert.equal(ratio.getAttribute("spellcheck"), "false");
});

test("validateTypedInput validates numeric bounds, integer rules, patterns, and optional fields", () => {
  const ctx = loadInputContext();

  const idInput = makeDomNode("input");
  ctx.applyInputFieldSpec(idInput, "servo-id");
  idInput.value = "7";
  assert.equal(ctx.validateTypedInput(idInput).valid, true);
  assert.equal(idInput.getAttribute("data-validity"), "valid");
  idInput.value = "7.5";
  assert.equal(ctx.validateTypedInput(idInput).valid, false);
  assert.equal(idInput.getAttribute("aria-invalid"), "true");
  idInput.value = "300";
  assert.equal(ctx.validateTypedInput(idInput).valid, false);
  // Audit Finding #12: badInput ("abc" in number field) MUST be invalid even when value is ""
  idInput.value = "";
  idInput.validity = {badInput: true};
  assert.equal(ctx.validateTypedInput(idInput).valid, false);
  delete idInput.validity;

  const ratio = makeDomNode("input");
  ctx.applyInputFieldSpec(ratio, "gear-ratio");
  ratio.value = "1:345";
  assert.equal(ctx.validateTypedInput(ratio).valid, true);
  ratio.value = "1:";
  assert.equal(ctx.validateTypedInput(ratio).valid, false);
  ratio.value = "abc";
  assert.equal(ctx.validateTypedInput(ratio).valid, false);

  // Audit Finding #11: unanchored pattern attribute must still reject partial matches
  const unanchored = makeDomNode("input");
  ctx.applyInputFieldSpec(unanchored, "identifier", {pattern: "[A-Za-z0-9_-]{1,60}"});
  unanchored.value = "bad name!";
  assert.equal(ctx.validateTypedInput(unanchored).valid, false);
  unanchored.value = "foo/bar";
  assert.equal(ctx.validateTypedInput(unanchored).valid, false);
  unanchored.value = "follower-a_1";
  assert.equal(ctx.validateTypedInput(unanchored).valid, true);

  // Audit Finding #12: decimal cap allowed (matches lekiwi-build.js & 0.1% STS3215 cap registers)
  const capPct = makeDomNode("input");
  ctx.applyInputFieldSpec(capPct, "percent-int");
  capPct.value = "52.5";
  assert.equal(ctx.validateTypedInput(capPct).valid, true);

  const opt = makeDomNode("input");
  ctx.applyInputFieldSpec(opt, "identifier", {optional: true});
  opt.value = "";
  assert.equal(ctx.validateTypedInput(opt).valid, true);
  assert.equal(opt.getAttribute("data-validity"), "empty");
  opt.value = "bad name!";
  assert.equal(ctx.validateTypedInput(opt).valid, false);
});

test("enhanceStudioInputFields wraps non-table inputs with unit, stepper, slider, and ratio chips while preserving td > input", () => {
  const ctx = loadInputContext();
  const rootEl = makeDomNode("div");

  // 1. Slider + unit (% int)
  const cap = makeDomNode("input");
  cap.id = "cap-pct";
  cap.value = "50";
  ctx.applyInputFieldSpec(cap, "percent-int");
  rootEl.append(cap);

  // 2. Stepper + unit (voltage)
  const volt = makeDomNode("input");
  volt.id = "volt-in";
  volt.value = "7.4";
  ctx.applyInputFieldSpec(volt, "voltage", {min: 5, max: 16, step: "0.1"});
  rootEl.append(volt);

  // 3. Gear ratio chips
  const ratio = makeDomNode("input");
  ratio.id = "ratio-in";
  ratio.value = "1:345";
  ctx.applyInputFieldSpec(ratio, "gear-ratio");
  rootEl.append(ratio);

  // 4. Table-cell input MUST stay directly at td.children[0]
  const td = makeDomNode("td");
  const tdInput = makeDomNode("input");
  tdInput.value = "3";
  ctx.applyInputFieldSpec(tdInput, "angle");
  td.append(tdInput);
  rootEl.append(td);

  ctx.enhanceStudioInputFields(rootEl);

  // Idempotent second call does not double-wrap
  ctx.enhanceStudioInputFields(rootEl);
  assert.equal(td.children[0], tdInput);
  assert.equal(td.children.length, 1);

  // Slider syncs bidirectionally and mirrors disabled
  const capWrap = cap.parentNode.parentNode;
  const slider = capWrap.children.find(n => n.getAttribute?.("type") === "range");
  assert.ok(slider);
  assert.equal(slider.value, "50");
  slider.value = "75";
  slider.dispatch("input");
  assert.equal(cap.value, "75");
  cap.disabled = true;
  ctx.syncTypedInputWidgets(rootEl);
  assert.equal(slider.disabled, true);
  cap.disabled = false;
  ctx.syncTypedInputWidgets(rootEl);
  assert.equal(slider.disabled, false);

  // Stepper adjusts and clamps voltage
  const voltControl = volt.parentNode;
  const steppers = voltControl.children.find(n => n.className === "studio-input-steppers");
  assert.ok(steppers);
  steppers.children[1].dispatch("click");
  assert.equal(volt.value, "7.5");
  volt.value = "16";
  steppers.children[1].dispatch("click");
  assert.equal(volt.value, "16");

  // Keystroke filtering on voltage (unsigned number) blocks "e"; percent-int allows decimals now
  const eEvt = volt.dispatch("keydown", {key: "e"});
  assert.equal(eEvt.defaultPrevented, true);
  const dotEvt = cap.dispatch("keydown", {key: "."});
  assert.equal(dotEvt.defaultPrevented, false);

  // Gear ratio chip updates value & aria-pressed
  const ratioWrap = ratio.parentNode.parentNode;
  const chips = ratioWrap.children.find(n => n.className === "studio-ratio-chips");
  assert.ok(chips);
  assert.equal(chips.children[0].getAttribute("aria-pressed"), "true");
  chips.children[1].dispatch("click");
  assert.equal(ratio.value, "1:191");
  assert.equal(chips.children[1].getAttribute("aria-pressed"), "true");
  assert.equal(chips.children[0].getAttribute("aria-pressed"), "false");
});

test("every visible text/number input in index.html declares data-input-type", () => {
  const html = fs.readFileSync(path.join(root, "index.html"), "utf8");
  const matches = [...html.matchAll(/<input\b([^>]*)>/gi)];
  assert.ok(matches.length > 0);
  const missing = [];
  for (const [, attrs] of matches) {
    const typeMatch = attrs.match(/\btype\s*=\s*"([^"]+)"/i);
    const t = typeMatch ? typeMatch[1].toLowerCase() : "text";
    if (["hidden", "file", "checkbox", "radio", "range"].includes(t)) continue;
    if (!/\bdata-input-type\s*=\s*"[^"]+"/i.test(attrs)) missing.push(attrs.trim());
  }
  assert.deepEqual(missing, []);
});
