"use strict";

function downloadArmJSON(value, filename) {
  const url = URL.createObjectURL(new Blob([JSON.stringify(value, null, 2) + "\n"], {type: "application/json"}));
  const link = document.createElement("a");
  link.href = url;
  link.download = filename;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

async function exportWithBenchReview(api, action, data, confirm) {
  try { return await api(action, data); }
  catch (error) {
    if (error.code !== "STALE_BENCH_MAPS" || !error.bench_maps || !Object.keys(error.bench_maps).length) throw error;
    const labels = Object.keys(error.bench_maps).sort();
    if (!await confirm(`The saved tabletop estimate for Arm ${labels.join(" and Arm ")} does not match the current setup. Export without ${labels.length === 1 ? "this estimate" : "these estimates"}? The saved data stays in this browser.`, "Export without estimate")) return null;
    return api(action, {...data, omit_bench_maps:error.bench_maps});
  }
}

function createArmTuningUI({label, get, api, onSettings, setBusy, onError, getHealthProfile}) {
  const inputs = new Map(), hardware = new Map(), status = get("tuning-status");
  let draft, measured, dirty = false, healthKey;
  const copy = value => value ? JSON.parse(JSON.stringify(value)) : undefined;
  const fields = ["p", "i", "d", "power_on_cap", "active_cap"];
  for (const joint of SERIAL_JOINTS) {
    const row = document.createElement("tr"), name = document.createElement("th");
    name.scope = "row";
    name.textContent = JOINTS[joint];
    row.append(name);
    for (const field of fields) {
      const cell = document.createElement("td"), input = document.createElement("input");
      const cap = field.endsWith("cap");
      if (typeof applyInputFieldSpec === "function") {
        applyInputFieldSpec(input, cap ? "percent" : "gain", {min: 0, max: cap ? 100 : 254, step: cap ? "0.1" : "1"});
      } else {
        input.type = "number";
        input.min = "0";
        input.max = cap ? "100" : "254";
        input.step = cap ? "0.1" : "1";
        input.setAttribute("data-input-type", cap ? "percent" : "gain");
        input.setAttribute("inputmode", cap ? "decimal" : "numeric");
        if (cap) input.setAttribute("data-unit", "%");
      }
      input.placeholder = "—";
      input.setAttribute("aria-label", `Arm ${label} ${JOINTS[joint]} ${field.replaceAll("_", " ")}${cap ? " percent" : ""}`);
      input.oninput = () => { dirty = true; status.textContent = "Edited draft · save in browser or review before applying to hardware."; };
      inputs.set(joint + "." + field, input);
      cell.append(input);
      row.append(cell);
    }
    const actual = document.createElement("td");
    actual.textContent = "Not read";
    hardware.set(joint, actual);
    row.append(actual);
    get("tuning-body").append(row);
  }
  for (const [id, name] of [["tuning-read", "Read motor tuning"], ["tuning-recommend", "Load recommended values into draft"], ["tuning-use-usb", "Use USB settings as draft"], ["tuning-save", "Save motor tuning in browser"], ["tuning-apply", "Review and apply motor tuning"]]) {
    get(id).setAttribute("aria-label", `Arm ${label} · ${name}`);
    get(id).title = name;
  }
  function populate() {
    for (const joint of SERIAL_JOINTS) {
      for (const field of fields) inputs.get(joint + "." + field).value = draft ? draft.motors[joint][field] / (field.endsWith("cap") ? 10 : 1) : "";
      const m = measured?.motors[joint];
      hardware.get(joint).textContent = m ? `${m.p}/${m.i}/${m.d} · ${m.power_on_cap / 10}/${m.active_cap / 10}%` : "Not read";
    }
    if (typeof syncTypedInputWidgets === "function") syncTypedInputWidgets(typeof document !== "undefined" ? document : undefined);
  }
  function collect() {
    if (!draft) throw new Error("Read this arm or import its configuration first. No default tuning is assumed.");
    const result = copy(draft);
    for (const joint of SERIAL_JOINTS) for (const field of fields) {
      const input = inputs.get(joint + "." + field);
      if (!input.value || !input.validity.valid) throw new Error(`${JOINTS[joint]}: enter a valid ${field.replaceAll("_", " ")}.`);
      result.motors[joint][field] = Number(input.value) * (field.endsWith("cap") ? 10 : 1);
      result.motors[joint][field] = Math.round(result.motors[joint][field] * 1e6) / 1e6;
    }
    return validateArmConfig(result);
  }
  function action(id, fn) {
    get(id).onclick = async () => {
      setBusy(true);
      try { await fn(); } catch (error) { status.textContent = error.message; onError?.(error.message); }
      finally { setBusy(false); }
    };
  }
  action("tuning-read", async () => {
    const result = await api("config-read");
    measured = copy(result.configuration);
    draft ??= copy(measured);
    if (!dirty) populate();
    status.textContent = dirty ? "Hardware refreshed · edited draft retained." : "Hardware read · no settings changed. Save keeps a browser copy.";
    onSettings(result);
  });
  action("tuning-recommend", async () => {
    // Draft-only: Save and the reviewed Apply flow remain the only writers.
    const profile = typeof getHealthProfile === "function" ? getHealthProfile() : undefined;
    const {configuration, changes} = recommendedMotorTuning(collect(), profile ? {profile} : undefined);
    if (!changes.length) { status.textContent = "The draft already uses the recommended values. Hardware unchanged."; return; }
    draft = copy(validateArmConfig(configuration));
    dirty = true;
    populate();
    status.textContent = `Recommended values loaded into the draft:\n${changes.join("\n")}\nHardware unchanged. Save in browser, then Review and apply with the arm supported and torque off.`;
  });
  action("tuning-use-usb", async () => {
    const result = await api("config-read"), actual = result.configuration;
    const configuration = validateArmConfig({schema_version: actual.schema_version, robot_model: actual.robot_model,
      calibration: actual.calibration, motors: actual.motors});
    const profile = result.profiles?.[label];
    if (profile && SERIAL_JOINTS.every(joint => ["1", "-1"].includes(profile[joint]))) {
      configuration.directions = Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, Number(profile[joint])]));
    }
    const changes = [];
    for (const joint of SERIAL_JOINTS) {
      if (draft) {
        const calibration = Object.keys(configuration.calibration[joint]).filter(key => draft.calibration[joint][key] !== configuration.calibration[joint][key]);
        if (calibration.length) changes.push(`${JOINTS[joint]} calibration: ${calibration.map(key => `${key.replaceAll("_", " ")}: ${draft.calibration[joint][key]} → ${configuration.calibration[joint][key]}`).join(", ")}`);
        if (draft.directions?.[joint] !== configuration.directions?.[joint]) changes.push(`${JOINTS[joint]} profile direction: ${draft.directions?.[joint] ?? "not set"} → ${configuration.directions?.[joint] ?? "not set"}`);
      }
      const motors = fields.flatMap(field => {
        const input = inputs.get(joint + "." + field), cap = field.endsWith("cap"), divisor = cap ? 10 : 1;
        const before = input.value && input.validity.valid ? Number(input.value) : undefined;
        const after = configuration.motors[joint][field] / divisor;
        return before === after ? [] : [`${field.replaceAll("_", " ")}: ${before ?? "empty or invalid"} → ${after}${cap ? "%" : ""}`];
      });
      if (motors.length) changes.push(`${JOINTS[joint]} tuning: ${motors.join(", ")}`);
    }
    const detail = changes.length ? changes.join("\n") : "Calibration and tuning already match the current draft.";
    const warning = dirty ? "Your unsaved draft edits will be replaced.\n\n" : "";
    const message = `Arm ${label} · Use current USB settings as the browser draft?\n\n${warning}${detail}\n\nSaved pose, test and tabletop evidence are not copied into this draft. The saved browser configuration stays unchanged until you Save. No servo settings will be written.`;
    if (!await confirmAction(message, "Use USB settings as draft")) {
      onSettings(result);
      status.textContent = "USB read · current draft retained.";
      return;
    }
    draft = copy(configuration);
    measured = copy(actual);
    dirty = true;
    populate();
    onSettings(result);
    status.textContent = "USB settings loaded as an unsaved draft. Save in browser before exporting. Hardware unchanged.";
  });
  action("tuning-save", async () => {
    const configuration = collect();
    const result = await api("config-save", {configuration});
    dirty = false;
    draft = copy(configuration);
    onSettings(result);
    status.textContent = "Saved in browser · hardware unchanged.";
  });
  action("tuning-apply", async () => {
    const configuration = collect();
    const result = await api("config-read");
    measured = copy(result.configuration);
    const changes = SERIAL_JOINTS.flatMap(joint => fields.filter(field => measured.motors[joint][field] !== configuration.motors[joint][field]).map(field => {
      const cap = field.endsWith("cap"), divisor = cap ? 10 : 1;
      return `${JOINTS[joint]} ${field.replaceAll("_", " ")}: ${measured.motors[joint][field] / divisor} → ${configuration.motors[joint][field] / divisor}${cap ? "%" : ""}`;
    }));
    if (!changes.length) { draft = copy(configuration); status.textContent = "Hardware already matches the draft. No settings written."; populate(); return; }
    if (!await confirmAction(`Arm ${label} tuning changes:\n${changes.join("\n")}\n\nKeep the arm supported and all torques off. Save these settings on the servos? No movement will be commanded.`, "Apply settings")) return;
    const applied = await api("config-apply", {configuration, confirmed: true});
    measured = copy(applied.configuration);
    draft = copy(configuration);
    onSettings(applied);
    populate();
    status.textContent = "Written and read back · EEPROM locked. Save also keeps an exportable browser copy.";
  });
  action("config-export", async () => {
    const result = await exportWithBenchReview(api, "export-configurations", {label}, confirmAction);
    if (!result) return;
    const saved = result.configurations[label];
    const configuration = dirty ? collect() : saved ?? measured;
    if (!configuration) throw new Error("Read and save motor tuning before exporting this arm.");
    if (dirty) delete configuration.bench_map;
    if (dirty && saved?.bench_map) {
      const settings = await api("settings"), map = saved.bench_map, profile = settings.profiles?.[label];
      configuration.directions ??= copy(saved.directions);
      const matching = profile?.id === map.profile_id && map.arm === label && SERIAL_JOINTS.every(j =>
        ["id","drive_mode","homing_offset","range_min","range_max"].every(k => configuration.calibration[j][k] === map.identity.calibration[j][k]) &&
        configuration.directions?.[j] === map.identity.directions[j] &&
        (profile[j] ?? "") === map.identity.direction_configured?.[j]);
      if (!matching) throw new Error("The saved tabletop estimate does not match this configuration or profile. Review it before exporting.");
      configuration.bench_map = copy(map);
    }
    downloadArmJSON({schema_version: 1, arms: {[label]: validateArmConfig(configuration)}}, `so101-arm-${label.toLowerCase()}-config.json`);
    status.textContent = "Configuration exported · hardware unchanged.";
  });
  get("config-import").onclick = () => get("config-file").click();
  get("config-file").onchange = async event => {
    const file = event.target.files[0];
    event.target.value = "";
    if (!file) return;
    setBusy(true);
    try {
      if (file.size > 16100000) throw new Error("Configuration file is too large.");
      const bundle = JSON.parse(await file.text());
      const configurations = validateArmBundle(bundle);
      if (!configurations[label] || Object.keys(configurations).length !== 1) throw new Error(`Choose a configuration for arm ${label} only.`);
      let replace = false, expected_bench_map;
      if (configurations[label].bench_map) expected_bench_map = (await api("settings")).bench_maps?.[label] ?? null;
      if (expected_bench_map) {
        if (!await confirmAction(`Replace Arm ${label}’s saved tabletop estimate with the imported unverified estimate?`, "Replace estimate")) return;
        replace = true;
      }
      const result = await api("config-import", {bundle, replace, expected_bench_map});
      dirty = false;
      draft = copy(configurations[label]);
      onSettings(result);
      populate();
      status.textContent = "Imported to this browser · hardware unchanged. Compare with USB before applying.";
    } catch (error) { status.textContent = error.message; onError?.(error.message); }
    finally { setBusy(false); }
  };
  return {
    update(settings) {
      if (settings.imported_configurations?.includes(label)) {
        dirty = false;
        draft = copy(settings.configurations[label]);
      }
      measured = copy(settings.measured_configs?.[label] ?? measured);
      if (measured && status.textContent.startsWith("Connect USB")) status.textContent = "Hardware read · draft is a browser copy. Apply requires torque off.";
      if (!dirty) draft = copy(settings.configurations?.[label] ?? draft ?? measured);
      // Do not overwrite edited input values when another card refreshes settings.
      if (!dirty) populate();
      else for (const joint of SERIAL_JOINTS) {
        const m = measured?.motors[joint];
        hardware.get(joint).textContent = m ? `${m.p}/${m.i}/${m.d} · ${m.power_on_cap / 10}/${m.active_cap / 10}%` : "Not read";
      }
    },
    showHealth(findings) {
      // Called on every control refresh; re-render only when findings change.
      const key = findings.map(finding => finding.level + ":" + finding.message).join("\n");
      if (key === healthKey) return;
      healthKey = key;
      const list = get("tuning-health");
      list.replaceChildren(...findings.map(finding => {
        const item = document.createElement("li");
        item.dataset.level = finding.level;
        item.textContent = (finding.level === "warning" ? "Warning: " : "Note: ") + finding.message;
        return item;
      }));
      list.hidden = !findings.length;
    },
    sync(locked, connected) {
      get("tuning-read").disabled = locked || !connected;
      get("tuning-use-usb").disabled = locked || !connected;
      get("tuning-recommend").disabled = locked || !draft || typeof recommendedMotorTuning !== "function";
      get("tuning-apply").disabled = locked || !connected || !draft;
      get("tuning-save").disabled = locked || !draft;
      get("config-import").disabled = locked || connected;
      get("config-export").disabled = locked;
      for (const input of inputs.values()) input.disabled = locked || !draft;
    },
  };
}
