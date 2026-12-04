"use strict";

// This controller only calls bench-map actions. The estimate is never sent to motion APIs.
function createBenchMapUI({label, get, api, viewer, onChange, onSkip, onError}) {
  let connected = false, locked = false, pending = false, capturePending = false, opened = false, failed = false, draftTrusted = false, generation = 0;
  let state = {draft:null, record:null, stale:false, review_required:false}, settingsKey;
  const node = name => get("bench-" + name);
  const draft = () => state.draft;
  function preview() {
    if (!opened || !connected || failed) return viewer(null);
    const currentDraft = draftTrusted ? draft() : null;
    if (!currentDraft && (state.stale || state.review_required)) return viewer(null);
    const source = currentDraft || state.record;
    if (!source) return viewer({label, points:[], plane:null, marker:BENCH_MAP_MARKER});
    const points = (source.contacts || []).map(contact => contact?.point_m ?? null);
    let plane = null;
    try { if (points.length === 3 && points.every(Boolean)) plane = fitBenchMap(points); } catch (_) { /* explain below */ }
    viewer({label, points, plane, marker:BENCH_MAP_MARKER, check:source.check?.point_m});
  }
  function paint() {
    const draftContacts = (draftTrusted && draft()?.contacts) || [];
    const contacts = draftTrusted ? draftContacts : (state.record?.contacts || []);
    let plane;
    try { if (contacts.length === 3 && contacts.every(Boolean)) plane = fitBenchMap(contacts.map(c => c.point_m)); }
    catch (error) { if (!failed) node("status").textContent = error.message; }
    for (let i = 0; i < 4; i++) {
      const contact = i === 3 ? (draftTrusted ? draft()?.check : state.record?.check) : contacts[i];
      node("point-" + i).textContent = contact ? "Captured" : "Not captured";
      node("capture-" + i).disabled = locked || pending || !connected || (i === 3 && (!draftTrusted || !plane));
      node("retake-" + i).disabled = locked || pending || !connected || !draftTrusted || !contact;
    }
    node("save").disabled = locked || pending || !connected || !draftTrusted || !plane;
    node("cancel").disabled = (!capturePending && (locked || pending)) || !connected;
    node("review").hidden = !state.record || !state.review_required || state.stale;
    node("review").disabled = locked || pending || !connected;
    node("confirm").disabled = locked || pending || !connected;
    node("save-confirm").disabled = node("review-confirm").disabled = locked || pending || !connected;
    node("skip").disabled = locked || pending || !connected;
    node("mount").disabled = locked || pending || !connected || Boolean(draftContacts.some(Boolean));
    const check = (draftTrusted && draft()?.check) || (!draftTrusted && !state.stale && !state.review_required && state.record?.check);
    const distance = check && plane ? checkBenchMapPoint(plane, check.point_m) : check?.distance_m;
    node("check-result").textContent = Number.isFinite(distance)
      ? `Optional check: ${(distance * 1000).toFixed(1)} mm signed model-relative distance. Model alignment is unverified.` : "";
    preview();
  }
  async function run(action, data = {}) {
    const revision = generation;
    pending = true; capturePending = action === "capture"; onChange?.(true); paint();
    try {
      const result = await api("bench-map-" + action, {label, ...data});
      if (revision !== generation || !connected) return;
      state = result; failed = false;
      if (action === "capture") draftTrusted = true;
      if (action === "save") draftTrusted = false;
      node("status").textContent = action === "capture" ? "Contact captured. Keep the arm supported."
        : state.stale ? "Saved estimate is stale. Capture a new map."
        : state.review_required ? "Review the saved estimate after reconnecting, or capture a new map."
        : action === "save" ? "Estimated bench saved for preview only. Model alignment is unverified."
        : action === "cancel" ? "Draft cancelled. The saved estimate is unchanged."
        : "Estimated bench — model alignment unverified.";
      if (action === "capture" && draft()?.contacts?.length === 3 && draft().contacts.every(Boolean)) {
        try { fitBenchMap(draft().contacts.map(contact => contact.point_m)); }
        catch (error) { onError?.(error.message); }
      }
    } catch (error) {
      if (revision === generation) {
        failed = true; node("status").textContent = error.message;
        if (action !== "status") onError?.(error.message);
        viewer(null);
      }
    } finally {
      if (revision === generation) { pending = capturePending = false; onChange?.(false); paint(); }
    }
  }
  for (let i = 0; i < 4; i++) {
    node("capture-" + i).onclick = async () => {
      if (!node("confirm").checked) { node("status").textContent = "Confirm that the marked point is touching the surface before each capture."; onError?.(node("status").textContent); node("confirm").focus(); return; }
      node("confirm").checked = false;
      opened = true;
      await run("capture", {index:i, contact_confirmed:true, mount_label:node("mount").value.trim()});
    };
    node("retake-" + i).onclick = () => run("retake", {index:i});
  }
  node("save").onclick = async () => {
    if (!node("save-confirm").checked) { node("status").textContent = "Confirm your review before saving."; node("save-confirm").focus(); return; }
    node("save-confirm").checked = false;
    await run("save", {reviewed:true});
  };
  node("cancel").onclick = async () => {
    generation++; draftTrusted = false;
    pending = true; capturePending = false; onChange?.(true); paint();
    try {
      state = await api("bench-map-cancel", {label});
      node("status").textContent = "Draft cancelled. The saved estimate is unchanged.";
    } catch (error) { node("status").textContent = error.message; onError?.(error.message); }
    finally { opened = false; pending = false; onChange?.(false); viewer(null); paint(); }
  };
  node("skip").onclick = async () => { await node("cancel").onclick(); onSkip?.(); };
  node("review").onclick = async () => {
    if (!node("review-confirm").checked) { node("status").textContent = "Confirm that the mount and surface are unchanged before review."; node("review-confirm").focus(); return; }
    node("review-confirm").checked = false;
    await run("review", {confirmed:true});
  };
  return {
    sync(isLocked, isConnected, settings) {
      locked = isLocked;
      const wasConnected = connected;
      connected = isConnected;
      if (wasConnected && !connected) {
        generation++; draftTrusted = false; state = {draft:null,record:null,stale:false,review_required:false}; opened = false; viewer(null);
        if (pending) { pending = capturePending = false; onChange?.(false); }
      }
      const key = JSON.stringify([settings?.profiles?.[label], settings?.configurations?.[label], settings?.bench_maps?.[label]]);
      const changed = settingsKey !== undefined && settingsKey !== key;
      settingsKey = key;
      if (changed) draftTrusted = false;
      if (changed && opened && connected && !pending) { failed = true; viewer(null); run("status"); }
      paint();
    },
    async open() {
      opened = true;
      if (connected) await run("status"); else paint();
    },
  };
}
