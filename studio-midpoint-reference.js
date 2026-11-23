"use strict";

function createMidpointReferenceUI({get, api, onPose, onClear}) {
  const panel = get("midpoint-alignment"), status = get("midpoint-alignment-status"), rows = new Map();
  let enabled = false, pending = false, timer, expiry, generation = 0, hasSample = false;
  const visible = () => document.visibilityState !== "hidden" && !panel.closest?.("[hidden]");
  for (const joint of MIDPOINT_JOINTS) {
    const row = document.createElement("li"), name = document.createElement("strong"), values = document.createElement("span"), state = document.createElement("span");
    name.textContent = JOINTS[joint];
    row.append(name, state, values);
    get("midpoint-alignment-joints").append(row);
    rows.set(joint, {row, values, state});
  }
  function clear(message) {
    hasSample = false;
    clearTimeout(expiry);
    status.textContent = message;
    panel.setAttribute("data-matched", "false");
    for (const {row, values, state} of rows.values()) {
      row.removeAttribute("data-reached"); state.textContent = "Not checked"; values.textContent = "Waiting for fresh USB feedback";
    }
    onClear();
  }
  function schedule() {
    clearTimeout(timer);
    if (enabled) timer = setTimeout(read, 400);
  }
  async function read() {
    if (!enabled || pending) return;
    if (!visible()) { clear("Paused · open this tab for live midpoint alignment."); schedule(); return; }
    const expected = generation;
    pending = true;
    try {
      const value = await api("midpoint-reference");
      if (expected !== generation || !enabled || !visible()) return;
      if (!Number.isFinite(value.sampled_at) || Date.now() - value.sampled_at > 1500 || value.sampled_at > Date.now() + 100) {
        throw new Error("Feedback is stale. Waiting for a fresh USB read.");
      }
      clearTimeout(expiry);
      hasSample = true;
      panel.setAttribute("data-matched", String(value.matched));
      status.textContent = value.matched ? "Matches captured midpoint · all six within ±0.5% of calibrated travel"
        : `${value.unreached.length} of 6 joints outside ±0.5% · highlighted motors are outside the captured midpoint`;
      for (const [joint, {row, values, state}] of rows) {
        const item = value.joints[joint];
        row.setAttribute("data-reached", String(item.reached));
        state.textContent = item.reached ? "Reached" : "Not reached";
        values.textContent = `${item.actual_raw} / ${item.target_raw} ticks · error ${item.error_percent >= 0 ? "+" : ""}${item.error_percent.toFixed(3)}% of travel`;
      }
      onPose(value.model_pose, value.unreached);
      expiry = setTimeout(() => { if (hasSample) clear("Feedback stale · midpoint is not verified. Waiting for USB."); }, Math.max(0, 1500 - (Date.now() - value.sampled_at)));
    } catch (error) {
      if (expected === generation && enabled) clear(`Not verified · ${error.message}`);
    } finally { pending = false; schedule(); }
  }
  if (typeof MutationObserver !== "undefined") {
    new MutationObserver(() => {
      if (enabled && !visible() && hasSample) { generation++; clear("Paused · open this tab for live midpoint alignment."); }
    }).observe(document.body, {subtree: true, attributes: true, attributeFilter: ["hidden"]});
  }
  document.addEventListener?.("visibilitychange", () => {
    if (!visible()) { generation++; clear("Paused · return to this tab for live midpoint alignment."); }
  });
  return {
    active: () => enabled && visible(),
    sync(active) {
      panel.hidden = !active;
      if (enabled === active) return;
      enabled = active; generation++;
      clearTimeout(timer);
      clear(active ? "Reading live midpoint alignment…" : "Paused · midpoint is not verified.");
      if (active) schedule();
    },
  };
}
