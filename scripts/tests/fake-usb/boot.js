"use strict";

(() => {
  if (location.origin !== "http://127.0.0.1:8784" || !document.getElementById("fake-usb-panel"))
    throw new Error("FAKE USB needs its dedicated loopback QA launcher.");
  const get = id => document.getElementById(id), chooser = get("fake-case");
  const adapter = get("fake-adapter");
  const scenario = new URL(location.href).searchParams.get("case") ?? "ordinary";
  chooser.value = scenario;
  const reset = () => {
    const target = new URL("/",location.origin);
    target.searchParams.set("case",chooser.value);
    location.assign(target.href);
  };
  chooser.onchange = reset;
  get("fake-reset").onclick = reset;
  // Programs, rest and reports live only in this QA document. A reload resets
  // all of them, even when browser storage previously existed on this port.
  const data = new Map();
  Object.defineProperty(window,"localStorage",{value:Object.freeze({
    getItem:key => data.get(key) ?? null, setItem:(key,value) => data.set(key,String(value)), removeItem:key => data.delete(key),
  })});
  const poseButtons = ["low","midpoint","high"].map(pose => [pose,get(`fake-pose-${pose}`)]);
  function display(label, state) {
    if (adapter.value !== label) return;
    const torqueOn = Object.values(state.torque).filter(Boolean).length;
    get("fake-counts").textContent = `Adapter ${label} · Goal writes ${state.goalWrites} · Torque writes ${state.torqueWrites} · Calibration writes ${state.calibrationWrites} · ${torqueOn}/6 torque on`;
    get("fake-measurement").textContent = JSON.stringify({actual_raw:state.actual, goals_raw:state.goals, last_goal:state.lastGoal ?? null},null,2);
    for (const [,button] of poseButtons) button.disabled = torqueOn > 0;
  }
  const ports = fetch("/tests/fixtures/bench-contact-arm-a.json").then(async response => {
    if (!response.ok) throw new Error("Could not load recorded FAKE USB fixture.");
    const fixture = await response.json();
    return Object.fromEntries(["A","B"].map(label =>
      [label,createFakeBenchPort(fixture,scenario,state => display(label,state))]));
  });
  async function refresh() {
    get("fake-manual-status").textContent = "";
    const label = adapter.value;
    try { display(label,(await ports)[label].snapshot()); }
    catch (error) { get("fake-counts").textContent = error.message; }
  }
  adapter.onchange = refresh;
  for (const [pose,button] of poseButtons) button.onclick = async () => {
    const label = adapter.value;
    try {
      (await ports)[label].setManualPose(pose);
      get("fake-manual-status").textContent = `Adapter ${label} positioned at ${pose}.`;
    } catch (error) { get("fake-manual-status").textContent = error.message; }
  };
  refresh();
  Object.defineProperty(navigator,"serial",{value:Object.freeze({
    requestPort() {
      const label = adapter.value;
      return ports.then(ready => ready[label]);
    },
  })});
})();
