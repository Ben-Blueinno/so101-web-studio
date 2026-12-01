"use strict";

(() => {
  if (location.origin !== "http://127.0.0.1:8784" || !document.getElementById("fake-usb-panel"))
    throw new Error("FAKE USB needs its dedicated loopback QA launcher.");
  const get = id => document.getElementById(id), chooser = get("fake-case");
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
  function display(state) {
    get("fake-counts").textContent = `Goal writes ${state.goalWrites} · Torque writes ${state.torqueWrites} · ${Object.values(state.torque).filter(Boolean).length}/6 torque on`;
    get("fake-measurement").textContent = JSON.stringify({actual_raw:state.actual, goals_raw:state.goals, last_goal:state.lastGoal ?? null},null,2);
  }
  const port = fetch("/tests/fixtures/bench-contact-arm-a.json").then(async response => {
    if (!response.ok) throw new Error("Could not load recorded FAKE USB fixture.");
    const result = createFakeBenchPort(await response.json(),scenario,display);
    display(result.snapshot());
    return result;
  });
  Object.defineProperty(navigator,"serial",{value:Object.freeze({requestPort:() => port})});
})();
