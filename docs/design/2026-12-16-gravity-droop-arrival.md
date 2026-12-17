# Gravity-Droop Arrival, Safe Holding, and Protection · Design Spec v7

**Status:** draft v7 implemented & audited (closes v6 review findings `H1-v6`–`H2-v6`, `M1-v6`–`M2-v6`, `L1-v6`–`L3-v6`, plus Phase 1 safety audit findings `M1-imp`–`M2-imp`, `L1-imp`–`L3-imp`); preserves `07abdf0` inward-safe corridors & `contract_version: 1` `profile_fingerprint` · **Date:** 2026-12-17 · **Branch:** `dev` (post-`daea657`)
**Hardware:** SO-101 follower, 7.4 V STS3215 servos, 7.4–7.5 V bench supply, `keep jumper` wiring
**Evidence & prior reviews:** [Motor strength trial](../reviews/2026-12-16-motor-strength-trial.md) · [Phase 0 G0/G1/G2 survey](../reviews/2026-12-16-phase0-g0-g1-survey.md) · [v1](./2026-12-16-gravity-droop-arrival-review.md) · [v2](./2026-12-16-gravity-droop-arrival-rereview.md) · [v3](./2026-12-16-gravity-droop-arrival-review-v3.md) · [v4](./2026-12-16-gravity-droop-arrival-review-v4.md) · [v5](./2026-12-16-gravity-droop-arrival-review-v5.md) · [v6](./2026-12-16-gravity-droop-arrival-review-v6.md)

---

## 0. Changes from v6 (v6 Review Closure Matrix)

All prior v5 items (`H1-v5`–`H5-v5`, `M1-v5`–`M4-v5`, `L1-v5`–`L3-v5`) and v4 closures remain preserved. v7 closes every finding from [v6 review](./2026-12-16-gravity-droop-arrival-review-v6.md) and preserves `07abdf0` inward-safe raw/model limit envelopes:

| ID | Fix in v7 | Section |
|---|---|---|
| `H1-v6` | Restricted Step 3 `{ status: "transient" }` return strictly to `mode === "poll"`; in `mode === "stop"`, any entry `scanError` immediately freezes healthy watches, sets `watchAlert` (`SETTLE_WATCH_CHECK_FAILED` + power-cutoff notice), marks armed watches `"faulted"`, and returns `{ status: "alerted", alert }` | §4.1 |
| `H2-v6` | Built dynamic armed-watch `{ allowed_deg, start_box_rad, raw_extra_bounds, droop_active }` inside `moveTogether`'s `checkEdge` helper (`pages-serial.js`) when `criteria.droop_bands && !step` so Step 2+ passes pre-write & `benchPrewrite` while keeping Step 1 `:497` and `holdCurrentPose` strict `0.5°` | §4.1, §4.3 |
| `M1-v6` | Added `pushTelemetrySamples(SERIAL_JOINTS)` after `bus.positions()` in `moveTogether` and `benchPrewrite` (including `checkpoint`); gated `studio.js:1361` `medians` on `!(moving || initialized.moving)`; restricted `HOT`/`LOW_VOLTAGE` median evaluation in `assessMotorHealth` to joints present in fresh `packets` | §4.1, §4.4 |
| `M2-v6` | Rejected strict Setup actions (`open-pose-prepare`, `open-pose-run`, `verification-prepare`, `verification-run`, `hold-pose`, `prepare-rest`, `return-rest`) while `arm.hasArmedWatches()` is true; coordinated `Stop` via shared `busyPromise` entry/exit barrier across `request()` and `connectUSB()`, clearing `pendingStopRelease = false` before draining inside inner `try/catch` | §3.1, §4.2 |
| `L1-v6` | Keyed `lastShownAlertAt[label]` per arm label (`update` in both Stop handlers and `pollLivePose`); refreshed `telemetry`, called `acceptArms`, and surfaced alerts *before* `drawPose` / `resetPreview` in `hook("move")` `catch` | §4.2 |
| `L2-v6` | Guarded `freezeHealthyWatches` against empty `healthy.length === 0` sync-writes and returned non-null `holdErr` if any armed joint was skipped; reset sustained `armedOverloadSince`/`armedLowVoltageSince` timers on recovery, `"moving"`/`"idle"` transition, and `clearWatches()` | §4.1, §4.4 |
| `L3-v6` | Passed explicit `budget = 192` in `checkEdge` -> `benchGroupBounds(..., 192, options)`; exported `DROOP_BAND_DEG`, `DROOP_BAND_TICKS`, `droopBandDeg`, `droopBandTicks` in both `tests/bench-usb-harness.cjs:8` and `scripts/check-droop-band-refusals.cjs:30` | §2, §3.4 |

### Prior v5 Closure Matrix (Preserved)

Prior v4 items `C1-v4`, `H4-v4`, `H5-v4`, `M1-v4`, `M4-v4`, `L1-v4`, and `L2-v4` passed in v5 and remain preserved. v6 closes every remaining v5 item:

| ID | Fix in v6 | Section |
|---|---|---|
| `H1-v5` | Step 2+ `fromFresh` (`pages-serial.js:565`) checks armed watched joints at `band_deg` (`1.0°`) under `droop_bands && !stationary_raw` so normal `I = 1` creep does not false-abort | §4.1 |
| `H2-v5` | Added `clearWatches()` for `release-torque` (`pages-arm.js:1367`) & `close()` (`:631`); `moveTogether` `catch` (`:623`) marks frozen joints `"idle"` (`"faulted"` on hold fail) | §4.1 |
| `H3-v5` | `releaseOrAlert` uses non-throwing `this.bench.pose(sinkRaw)`, non-throwing `freezeHealthyWatches()`, sets `this.watchAlert` & `"faulted"`/`"idle"` on all armed watches, and runs fresh scan + full post-500ms fault checks in `"stop"` | §4.1 |
| `H4-v5` | Passed BOTH `hold` and `expected` into `sampleDroopState(hold, expected, { droopBands })`; arms watches if sag exceeds `0.5°` relative to either reference | §4.3 |
| `H5-v5` | `#studio-watch-banner` shows whenever `hasArmedWatches && !moving` regardless of `#replay.hidden`, modal-aware like `showStudioError` (`studio.js:27-37`) | §4.2 |
| `M1-v5` | Replaced clamped `raw_extra_ticks` with asymmetric `raw_extra_bounds` (`[rawLo, rawHi]`) across `benchRawCorridorAllows` (`bench-planner.js:86-98`) & `benchGroupBounds` (`bench-runtime.js:182-185`) | §3.3, §3.4 |
| `M2-v5` | Seeded `compile` (`pages-arm.js:850`) Step `0` with all `droopBandDeg(j) > 0` joints when `!arm.holding`, plus active `arm.watches` bounds around `arm.initial` | §3.3 |
| `M3-v5` | Wrapped `pendingStopRelease` drain in `try/finally { busy = false; }`, serialized concurrent `Stop` returns (`{ arms, alerts }`), refreshed snapshots on `hook("move")` catch, and deduplicated alerts in `pollLivePose` | §4.2 |
| `M4-v5` | Pushed `N = 5` samples on ALL `telemetry` polls (idle or armed), `read-pose`, `read-poses`, `connectUSB`; passed `medians` at `studio.js:1361` with `count >= 5` gating in `assessMotorHealth` | §4.2, §4.4 |
| `L1-v5` | Fixed `arm-config.js:254` citation, `if (sweeping)` `unitRad` scope, `motor` declaration order, per-field `telemetryHistory` + `current_mA < 800`/`status === 0`/`sampled_at` in `boundedSettling`, and zero-`drive_pct` bypass | §3.2, §4.1, §4.4 |
| `L2-v5`, `L3-v5` | Added `tests/bench-usb-harness.cjs:8` `pure` export requirement; noted `check-droop-band-refusals.cjs:101` `Math.ceil` (`18` ticks) vs runtime `16` ticks rounding | §2, §5.1 |

---

## 1. Problem, Goal & Scope

Under 7.4–7.5 V bench supply and `keep jumper` leads, `shoulder_lift` and `elbow_flex` run `100%` torque limits and `P = 32` (`I = 1, D = 32`) with all 9 hardware protection registers enabled (`G0`). Hardware measurements (`G1`) still show two gaps against `pages-serial.js`'s `0.53°` (`6`-tick) arrival bar (`tests/pages-serial.test.cjs:391-459`):

1. **Residual gravity/deadband lag**: Under `35 °/s` ramps, `shoulder_lift` lags `0.62°` (7 ticks) at 3 s before integral creep (`1.34 t/s`) pulls to `0.44°` at 8 s, and `wrist_flex` (`P = 24, I = 0`) holds at `0.53°` (6 ticks); fast +25° steps droop `2.3–3.0°`.
2. **Telemetry spikes & safety invariants**: STS3215 single-packet ADC reads emit isolated `75–83 °C` temperature glitches and `5.5 V` voltage dips while steady holds stay at `28–29 °C` and `7.2–7.4 V`.

**Scope**: Phase 1 updates only classic browser scripts (`so101-route-settings.js`, `bench-geometry.js`, `bench-planner.js`, `bench-runtime.js`, `motor-health.js`, `pages-serial.js`, `pages-arm.js`, `studio.js`, `index.html`, `tests/bench-usb-harness.cjs`) plus Node/browser tests. Python `so101-lab` scripts and servo EEPROM stay untouched unless future payload increases require re-running `survey_phase0.py`. **No Phase 1 JS files are edited in this spec milestone.**

---

## 2. Classic-Script Constants, Resolution & Units (`H4-v4`, `L1-v4`, `L2-v5`, `M4-v4`)

All browser modules load via classic `<script>` tags (`index.html:708-739`, `tests/bench-usb-harness.cjs:7-13`, `tests/pages-serial.test.cjs:33`). **Never use ES `export` syntax.** Define shared droop constants in **`so101-route-settings.js`** (loaded at `index.html:709` and first in `tests/bench-usb-harness.cjs:7`, prior to `bench-geometry.js`, `bench-planner.js`, `bench-runtime.js`, `pages-serial.js`, `motor-health.js`). Because `tests/bench-usb-harness.cjs:8` and `scripts/check-droop-band-refusals.cjs:30` evaluate `so101-route-settings.js` inside `Function(...)` and export an explicit map into `ctx`, add `DROOP_BAND_DEG`, `DROOP_BAND_TICKS`, `droopBandDeg`, and `droopBandTicks` (and `BENCH_DEG_RAD` in `bench-usb-harness.cjs`) to their `return { ... }` lists (`L2-v5`, `L3-v6`).

Every module uses **`4095`** (`BENCH_TICK_RAD = 2 * Math.PI / 4095`, `TICK_DEGREES = 360 / 4095 ≈ 0.08791°/tick`):

```js
// Defined in so101-route-settings.js (classic script globals; loaded before bench-geometry.js).
const DROOP_BAND_DEG = Object.freeze({
  shoulder_pan: 0, shoulder_lift: 1.0, elbow_flex: 0,
  wrist_flex: 1.0, wrist_roll: 0, gripper: 0,
});
// floor(1.0 / (360 / 4095)) = 11 ticks (0.967° <= 1.0°).
const DROOP_BAND_TICKS = Object.freeze({
  shoulder_pan: 0, shoulder_lift: 11, elbow_flex: 0,
  wrist_flex: 11, wrist_roll: 0, gripper: 0,
});
function droopBandDeg(joint) { return DROOP_BAND_DEG[joint] ?? 0; }
function droopBandTicks(joint) { return DROOP_BAND_TICKS[joint] ?? 0; }
```

- **Sizing (`G1`)**: `B_deg = ceil_0.5(1.25 * p95_lag_3s)` when `p95_lag_3s > 0.50°`, else `0.0°` -> `shoulder_lift: 1.0°` (`p95_3s = 0.62°`), `elbow_flex: 0.0°` (`p95_3s = 0.35°`), `wrist_flex: 1.0°` (`p95_3s = 0.53°`).
- **No stacked `RELEASE_CAP` double-count (`M4-v4`)**: G1 measured `d_release = 0.00°` across all 3 joints. Stationary watches check `|current[j] - T_j| <= droopBandTicks(j)` (and `<= bandTicks` from `expected_raw`); explicit `Stop` release (`goal = pBefore`) checks `|pAfter - pBefore| * scale(j) <= 0.5 + 1e-9`.
- **Symmetry rationale (`G1`)**: Live `side_gap_pct` was `20% / 40% / 83.3%` and `side_match_pct` was `66.7% / 75.0% / 0.0%`. Planning/arrival bound magnitude up to `B_deg`, while stationary holding infers `s_eff` only from measured displacement (`§4.1`).

---

## 3. Caller Gating, Geometry & Planning Contracts

### 3.1 Caller Gating (`M1-v4`, `H3-v4`)
- **Droop-enabled (`droop_bands: DROOP_BAND_DEG`)**: ONLY student routes — **`pages-arm.js:850`** (`compile` preview) and **`pages-arm.js:1302`** (`move` calling `arm.moveTogether(targets, replay.expected[label], { bench_config: replay.identities[label], droop_bands: DROOP_BAND_DEG })`).
- **Strictly `0.5°` (`droop_bands` omitted) & armed-watch guard (`M2-v6`)**: **`open-pose.js`** & **`pages-arm.js`** (`open-pose-prepare`, `open-pose-run`, `hold-pose`, `verification-prepare`, `verification-run`, `prepare-rest`, `return-rest`), **`arm-verification.js`**, **`pages-serial.js`** (`holdCurrentPose` pre-torque check), **`pages-serial.js`** Step 1 pre-hold (`tests/pages-serial.test.cjs:529`), **`bench-planner.js`** (`buildBenchPlan`/`benchProblem`/`benchSearch`/`benchReplay`/`profile_fingerprint` `contract_version: 1`), and callers omitting `criteria.droop_bands` (`tests/pages-serial.test.cjs:391-459, 490-545`). Strict Setup actions (`open-pose-prepare`, `open-pose-run`, `hold-pose`, `verification-prepare`, `verification-run`, `prepare-rest`, `return-rest`) reject immediately while `arm.hasArmedWatches()` is true (`M2-v6`).

### 3.2 `bench-geometry.js:158-290` (`evaluate`, `pose`, `sweep`, `recoverySweep`) (`H1-v4`, `L1-v5`)
Preserves `profile.tracking_rad[name]` (`0.5°`), `.5 * unitRad` (`0.5°` where `unitRad` is declared inside `if (sweeping)` as `name === "gripper" ? jawUnit : BENCH_DEG_RAD`, `:175`), and point-cloud chord bounds (`2 * r * Math.sin(Math.min(Math.PI, drift[name]) / 2)` at `:204`).

Add trailing `options = {}` (`{ start_box_rad = null, droop_active = false }`) to `evaluate`, `pose`, `sweep`, and `recoverySweep`:
1. Clone `evalAngles = { ...angles }`.
2. For each `{ name, limits }`:
   - `drift[name] = allowance(profile?.tracking_rad?.[name], name + " tracking_rad");`
   - Read `[negRad, posRad] = options?.start_box_rad?.[name] ?? [0, 0]` (`negRad <= 0 <= posRad`).
   - Inside `if (sweeping)`, declare `const unitRad = name === "gripper" ? jawUnit : BENCH_DEG_RAD;` (`L1-v5`). Compute `baseExtra = sweeping ? .5 * (name === "gripper" ? jawUnit : BENCH_DEG_RAD) : 0`.
   - **Inactive joint (`!sweeping || name !== active`)**:
     `evalAngles[name] = q + (negRad + posRad) / 2;`
     `drift[name] += baseExtra + (posRad - negRad) / 2;`
     `lo = hi = evalAngles[name];` -> `:190` covers `[q + negRad - baseDrift, q + posRad + baseDrift]`, and `frames(evalAngles)` + `:204` cover the full box.
   - **Active joint (`sweeping && name === active`)**:
     Keep `evalAngles[active] = q`, `drift[active] = profile.tracking_rad[active]`. If `options?.droop_active`, `bActive = droopBandDeg(active) * BENCH_DEG_RAD`, `endNeg = Math.min(0, Math.sign(q - end)) * bActive`, `endPos = Math.max(0, Math.sign(q - end)) * bActive` (else `0, 0`). Expand `:183-184` outward around `.5 * unitRad`:
     `lo = Math.min(q - .5 * unitRad + negRad, end + endNeg) - margin;`
     `hi = Math.max(q + .5 * unitRad + posRad, end + endPos) + margin;`
3. Evaluate `world = frames(evalAngles)` and `basis` from `evalAngles`. (`recoverySweep` ignores `start_box_rad`/`droop_active`.)

### 3.3 Runtime & Compile `start_box_rad` + Asymmetric `raw_extra_bounds` (`M1-v5`, `M2-v5`, `M3-v4`)
- **Runtime armed-watch helper** for armed watch `w` on `k` (`q = raw[k]`, `bandTicks = droopBandTicks(k)`):
  `minLegal = Math.max(w.target_raw, w.expected_raw ?? w.target_raw) - bandTicks;`
  `maxLegal = Math.min(w.target_raw, w.expected_raw ?? w.target_raw) + bandTicks;`
  `rawLo = Math.min(0, minLegal - q);` `rawHi = Math.max(0, maxLegal - q);`
  `raw_extra_bounds[k] = [rawLo, rawHi];` (unclamped asymmetric interval, `rawLo <= 0 <= rawHi`)
  `r1 = directions[k] * rawLo * BENCH_TICK_RAD; r2 = directions[k] * rawHi * BENCH_TICK_RAD;`
  `start_box_rad[k] = [Math.min(r1, r2), Math.max(r1, r2)];`
- **Compile preview (`pages-arm.js:850`, `M2-v5`)**:
  - Maintain `movedDroopJoints = new Set()` per `label`. **Step `0` seeding**: if `!arm.holding` (so Step `1` will run `holdCurrentPose` + `500 ms` sag wait), seed `movedDroopJoints` with ALL joints where `droopBandDeg(j) > 0`; if `arm.holding`, seed Step `0` with any active `arm.watches` bounds around `arm.initial[k]` (plus `movedDroopJoints` excluding already-overwritten targets on later steps).
  - For each `k` in `movedDroopJoints` without explicit per-watch override: `start_box_rad[k] = [-droopBandDeg(k) * BENCH_DEG_RAD, droopBandDeg(k) * BENCH_DEG_RAD]` and `raw_extra_bounds[k] = [-droopBandTicks(k), droopBandTicks(k)]`.
  - Pass `{ start_box_rad, raw_extra_bounds, droop_active: true }` to `arm.bench.checkEdge(expected[label], targets, undefined, previewOpts)`, then add commanded joints with `droopBandDeg(j) > 0` to `movedDroopJoints`.

### 3.4 `bench-runtime.js` & `bench-planner.js:86-98` (`H1-v4`, `M1-v5`, `M2`)
- **`benchRawCorridorAllows(raw, joint, to, units, calibration, extraBounds = null)` (`bench-planner.js:86-98`)**:
  `const baseDrift = Math.floor((.5 + 1e-9) / units[j]);`
  `const [extraLo, extraHi] = extraBounds?.[j] ?? [0, 0];`
  `let lo = raw[j] - baseDrift + extraLo, hi = raw[j] + baseDrift + extraHi;`
- **`benchGroupBounds(arm, raw, targets, geometry, registration, angles, budget = 192, options = {})` (`bench-runtime.js:177-210`)**:
  - `:182` `const baseDrift = Math.floor((.5 + 1e-9) / scale), [extraLo, extraHi] = options?.raw_extra_bounds?.[j] ?? [0, 0];`
    check `Math.min(raw[j] - baseDrift + extraLo, to) - margin < range_min || Math.max(raw[j] + baseDrift + extraHi, to) + margin > range_max`.
  - `:187` `[negRad, posRad] = options?.start_box_rad?.[j] ?? [0, 0]`; `bActive = (active && options?.droop_active) ? droopBandDeg(j) * BENCH_DEG_RAD : 0`; `endNeg = Math.min(0, Math.sign(a[j] - b[j])) * bActive`; `endPos = Math.max(0, Math.sign(a[j] - b[j])) * bActive`;
    `box[j] = [Math.min(a[j] - fresh + negRad, b[j] + endNeg) - path, Math.max(a[j] + fresh + posRad, b[j] + endPos) + path];`.
- **`checkExpected(actual, expected, allowedDeg = null)` (`bench-runtime.js:94-99`)**: checks `Math.abs(actual[j] - expected[j]) * arm.scale(j) > (allowedDeg?.[j] ?? 0.5) + 1e-9` (strict `0.5` when `allowedDeg` omitted; armed watches pass `Math.max(0.5, w.band_deg)` = `1.0°`).
- **`checkEdge(raw, targets, step, options = {})` (`bench-runtime.js:101-121`, `L3-v6`)**: plumbs `options` to `benchGroupBounds(..., 192, options)` (explicit `budget = 192`), `benchRawCorridorAllows(..., edgeOpts?.raw_extra_bounds)`, `checkExpected(raw, step ? step.expected_raw : ...)` (`step ? null : options.allowed_deg` via `checkExpected(raw, expected, allowed_deg)`), and `geometry.sweep(..., edgeOpts)` (`recoverySweep` ignores options). When `07abdf0` inward-safe limits apply (`end > q` or `end < q`), `benchRawCorridorAllows`, `evaluate`, and `benchGroupBounds` preserve inward-safe bounds while adding `extraLo`/`extraHi`/`negRad`/`posRad`.

---

## 4. Runtime Arrival, Watches, Holding Verification & Protection

### 4.1 Arrival, Step 2+ `fromFresh`, Watch Cleanup & `releaseOrAlert` (`C1-v4`, `H1-v5`, `H2-v5`, `H3-v5`, `L1-v5`)
Classic constants in `pages-serial.js` (keeping `moveTogether` `holdMS` `500..5000` check at `:467-470` intact):

```js
const SETTLE = Object.freeze({
  min_wait_ms: 350, banded_hold_ms: 500, creep_window_ms: 1500,
  creep_min_ticks: 2, release_wait_ms: 500, drive_rise_pct: 3.0,
  overload_ms: 1500, undervoltage_ms: 1000,
});
```

- **Arrival (`moveTogether:577-613`)**:
  - Strict exit (`|p - T| <= tolerance`, always active when `!criteria.droop_bands` or `droopBandTicks(j) === 0`): existing `settledSince` + `holdMS` (`500 ms`).
  - Banded exit (`criteria.droop_bands` present, `!recovery`, `bandTicks = droopBandTicks(j) > 0`, `tolerance < |p - T| <= bandTicks`): requires `now - start >= SETTLE.min_wait_ms` (`350 ms`), no inward error reduction `>= SETTLE.creep_min_ticks` (`2` ticks vs `axis.creepRefError`, updated ONLY when `error <= axis.creepRefError - 2`) within trailing `1500 ms`, AND if `this.telemetryHistory[j].drive_pct.length > 0`, `drive_med` within `<= +SETTLE.drive_rise_pct` (`+3.0%`) of its value at `bandedSettledSince` (bypassing the drive-rise check ONLY when no finite `drive_pct` samples have arrived, `L1-v5`); settles once `observedThrough - bandedSettledSince >= 500 ms`.
  - **`C1-v4` safety rule**: **`axis.lastProgress` (3 s stall timer at `:596`) resets ONLY on position progress toward `T_j` (`(progressing && error <= tolerance) || error < axis.bestError`), NEVER on rising `drive_med`!** Rising `drive_med > +3.0%` only clears `bandedSettledSince`.
- **Scoped `isMovingOrFar` & Watch Cleanup (`H2-v5`)**:
  - `isMovingOrFar(j, activeTargets)` returns `true` ONLY for `Object.hasOwn(activeTargets, j)` OR (`this.watches[j]?.state && this.watches[j].state !== "idle"` && (`this.watches[j].state === "moving"` || `Math.abs(this.current[j] - this.watches[j].target_raw) > this.watches[j].band_ticks` || (this.watches[j].expected_raw !== undefined && `Math.abs(this.current[j] - this.watches[j].expected_raw) > this.watches[j].band_ticks`))).
  - Add `clearWatches(state = "idle", { clearAlert = false } = {})` on `BrowserFollower`. Call `arm.clearWatches("idle", { clearAlert: true })` in **`release-torque` (`pages-arm.js:1367`, before writing `torque = 0` at `:1372`)** and in **`BrowserFollower.close()` (`pages-serial.js:631`)**.
  - In `moveTogether` `catch` (`:616-625`): compute `freezeJoints = issued ? [...new Set([...Object.keys(targets), ...SERIAL_JOINTS.filter(j => this.isMovingOrFar(j, targets))])] : watch?.issued ? [watch.joint] : []`; call `await this.holdAfterFailure(freezeJoints, error)`. On success, set `this.watches[j] = { state: "idle" }` for every `j` in `freezeJoints` (preserving untouched within-band `"armed"` watches); if `holdAfterFailure` throws, set `this.watches[j] = { state: "faulted" }` for `freezeJoints`.
- **Step 2+ `stationary`, `fromFresh` & dynamic `checkEdge` (`H1-v5`, `H2-v6`, `M1-v6`)**:
  - Call `this.pushTelemetrySamples(SERIAL_JOINTS)` after `this.bus.positions()` in `moveTogether` and `benchPrewrite` (including `checkpoint`) (`M1-v6`).
  - Inside `moveTogether`'s `checkEdge(raw)` (`H2-v6`): when `criteria.droop_bands && !step`, construct `{ allowed_deg, start_box_rad, raw_extra_bounds, droop_active: true }` dynamically from currently `"armed"` `this.watches` entries and pass into `checkExpected(raw, expected, allowed_deg)` and `checkEdge(raw, targets, undefined, options)`. Step 1 pre-torque-on `:497` and `holdCurrentPose` stay strict `0.5°`, while Step 1 `benchPrewrite` and Step 2+ automatically allow armed-watch bounds.
  - When `criteria.droop_bands && !criteria.stationary_raw`: for any inactive joint `j` with `this.watches[j]?.state === "armed"`, check BOTH `stationary` (`expected[j]`) AND `fromFresh` (`fresh[j]`) at `Math.max(0.5, this.watches[j].band_deg)` (`1.0°`) so normal `I = 1` creep back toward `T_j` cannot abort Step 2+; unwatched inactive joints and strict callers stay at `0.5°`. Step 1 pre-hold stays strict `0.5°`.
- **Exception-safe `releaseOrAlert(mode, { scanError = null } = {})` (`mode: "poll" | "stop"`, `H3-v5`, `H1-v6`, `L2-v6`, `M4-v4`)**:
  Zero automatic `torque_off`. Uses non-throwing helper `freezeHealthyWatches(armedJoints, sinkRaw)` which filters to joints where `!this.bus.failure`, `(this.bus.feedback?.[j]?.status ?? 0) === 0`, and `Number.isInteger(sinkRaw[j])` inside calibrated `[range_min, range_max]`, skips `this.bus.write` when `healthy.length === 0` (`L2-v6`), writes `SERIAL_REG.goal = sinkRaw[j]` and verifies readbacks inside `try/catch`, returning non-null `Error` if write/readback fails OR if any `armedJoints` member was skipped (`L2-v6`).
  - If `"stop"` and `!this.hasArmedWatches()`, return `{ status: "idle" }`. If `"stop"` and watches are armed, run fresh entry scan (`try { this.current = await this.bus.positions({ allowFaults: true }); this.pushTelemetrySamples(SERIAL_JOINTS); } catch (err) { scanError = err; }`).
  - `armedJoints = SERIAL_JOINTS.filter(j => this.watches[j]?.state === "armed")`.
  - **Step 1 (`this.bus.failure`)**: build `alert` (`SETTLE_WATCH_CHECK_FAILED` + power-cutoff guidance), set `this.watchAlert = alert`, set all `armedJoints` `{ state: "faulted", alerted: true }`, return `{ status: "alerted", alert }`.
  - **Step 2 (Hard status / range / invalid pos fault — 0 frames)**: `sinkRaw = { ...this.current, ...(scanError?.incomplete_scan?.actual_raw ?? {}) }`; check any `this.bus.feedback?.[j]?.status !== 0` or invalid/out-of-range present entry in `sinkRaw` (and full `validatePositions(sinkRaw)` when `!scanError`). On hard fault: `holdErr = await freezeHealthyWatches(armedJoints, sinkRaw)`, set `this.watchAlert = alert` (`SETTLE_WATCH_CHECK_FAILED`, appending power-cutoff notice if `holdErr`), mark all `armedJoints` `{ state: "faulted", alerted: true }`, return `{ status: "alerted", alert }`.
  - **Step 3 (Transient `scanError` with `!bus.failure` and no hard fault, `H1-v6`)**: increment `this.incompleteWatchScans`. Strictly **`if (mode === "poll" && this.incompleteWatchScans < 3) return { status: "transient" };`**. In `mode === "stop"` (any entry scan error) OR `"poll"` with `>= 3`, immediately call `holdErr = await freezeHealthyWatches(armedJoints, sinkRaw)`, assign `this.watchAlert = alert` (`SETTLE_WATCH_CHECK_FAILED` + power-cutoff notice), mark all `armedJoints` `{ state: "faulted", alerted: true }`, and return `{ status: "alerted", alert }`. (Reset `incompleteWatchScans = 0` on clean scan.)
  - **Step 4 (Clearance via exported `this.bench.pose(sinkRaw)` + droop + `N = 5` protection)**: call `poseBound = this.bench.pose(sinkRaw)` (`bench-runtime.js:168`, NOT private `angles()` or throwing `checkPose()`) inside `try/catch`; an unexpected exception becomes Step 2/3 `SETTLE_WATCH_CHECK_FAILED` + freeze + `"faulted"`. Evaluate ALL `armedJoints`: infer `w.s_eff = Math.sign(sinkRaw[j] - w.target_raw)` when `0`; collect `breaches` when `|sinkRaw[j] - w.target_raw| > w.band_ticks`, `w.expected_raw !== undefined && |sinkRaw[j] - w.expected_raw| > w.band_ticks`, `!poseBound.valid`, or `N = 5` protection tripped (`§4.4`). If `breaches.length`: `holdErr = await freezeHealthyWatches(armedJoints, sinkRaw)`, set `this.watchAlert = { code: "SETTLE_WATCH_DROOP_EXCEEDED", joint: breaches[0].joint, message, at: Date.now() }` (including power-cutoff text if `holdErr`), mark ALL `armedJoints` `{ state: holdErr ? "faulted" : "idle", alerted: true }`, return `{ status: "alerted", alert }`.
  - **Step 5 (Pass branches)**:
    - `mode === "poll"`: return `{ status: "ok" }` (watches remain `"armed"`).
    - `mode === "stop"`: `pBefore = { ...sinkRaw }`; `holdErr = await freezeHealthyWatches(armedJoints, pBefore)` (on `holdErr`, assign `this.watchAlert` `SETTLE_WATCH_CHECK_FAILED`, mark `"faulted"`, return `{ status: "alerted", alert }`); `await serialDelay(SETTLE.release_wait_ms)` (`500 ms`); run post-release scan `positions({ allowFaults: true })` + `pushTelemetrySamples(SERIAL_JOINTS)` inside `try/catch`; verify `!bus.failure`, all `status === 0`, `validatePositions(this.current)`, `N = 5` checks, `this.bench.pose(this.current).valid`, and `|this.current[j] - pBefore[j]| * scale(j) <= 0.5 + 1e-9` for every released joint; mark released watches `"idle"` (or `"faulted"` on bus/status/range fault); set `this.watchAlert` & return `{ status: "alerted", alert }` on failure, else `{ status: "released" }`.

### 4.2 Watch Lifecycle, `allowFaults: true` Telemetry, Serialized `Stop` & Global UI (`H5-v5`, `M3-v5`, `M4-v5`)
- **Synchronous `"moving"` transition**: before `await this.bus.write(SERIAL_REG.goal, targets, 2)` (`:520`), set `this.watches[j].state = "moving"` and clear `this.watchAlert`. Clean exit inside `(tolerance, bandTicks]` under `criteria.droop_bands` sets `"armed"`; `<= tolerance` sets `"idle"`.
- **Telemetry polling & idle sampling (`pages-arm.js:1508-1525`, `M4-v5`)**:
  - Push `arm.pushTelemetrySamples(SERIAL_JOINTS)` on **every** `telemetry` poll (both idle and armed, plus `read-pose`, `read-poses` `:1330`, `connectUSB`) so `N = 5` buffers stay warm continuously.
  - When `arm.hasArmedWatches()` is true, poll using `positions({ allowFaults: true })`, pass any caught error via `releaseOrAlert("poll", { scanError })`, and collect non-null `alert`s into `alerts` without throwing out of `telemetry`.
- **`BrowserFollower.snapshot()` (`pages-serial.js:271-277`)**: Expose `armed_watches` (`string[]`), `watch_alert` (`object | null`), and `telemetry_medians` (flat numeric per-joint `{ drive_count, drive_med, voltage_count, voltage_med, temp_count, temp_med }`). Leave `bus.feedback[j]` flat/numeric (`arm-config.js:254`).
- **Serialized `Stop` & `busyPromise` barrier (`M3-v5`, `M2-v6`)**:
  - `action === "stop"` synchronously sets `stopRevision++`, `openOffer = offer = preview = undefined`, `motionRequest.stopRequested = true`, `stopFollowers()`.
  - Share `busyPromise` created whenever `busy = true` is acquired (`acquireBusy` across `request()` and `connectUSB()`) and resolved only after cleanup in `finally`.
    - When `busy === true` and drain is needed (`busyAction === "move"` or any arm has armed watches): set `pendingStopRelease = true`, `await busyPromise`, and return `{ arms: snapshots(), alerts }`.
    - When `busy === false` and any arm has armed watches: acquire `acquireBusy("stop")`, wait for `scan`, run `alerts = await drainArmedStopReleases()` inside `try/finally { await releaseBusy(alerts); }` and return `{ arms: snapshots(), alerts }`.
    - Inside `releaseBusy()`: inside `try`, if `pendingStopRelease`, clear `pendingStopRelease = false` first, wait for `scan`, run `drainArmedStopReleases()` in inner `try/catch`; in `finally`, set `busy = false` and resolve `busyPromise` with `alerts` (`M3-v5`, `M2-v6`).
- **UI surfacing, `#studio-watch-banner` & `visibilitychange` (`H5-v5`, `M3-v5`, `L1-v6`)**:
  - Add global `<div id="studio-watch-banner" hidden>` (`index.html`, button `#stop-watch-hold` calling the same Stop handler). In `studio.js`, `hasArmedWatches = Object.values(armSnapshots).some(a => a?.armed_watches?.length)`; set `get("stop-motion").disabled = !moving && !hasArmedWatches`; show `#studio-watch-banner` whenever **`hasArmedWatches && !moving`** regardless of `#replay.hidden` (so Setup stage transitions and top tabs never hide Stop!), and re-parent it into `document.querySelector("dialog:modal")` when a modal is open (`studio.js:27-37` pattern).
  - Key `lastShownAlertAt[label]` per arm (`L1-v6`). In `hook("move")` `catch`: refresh `api("telemetry")`, call `acceptArms(t.arms)` and `surfaceWatchAlerts(t.alerts, t.arms)` *before* `drawPose` and `resetPreview()` (`L1-v6`). In Stop handlers (`hook("stop-motion")` & `#stop-watch-hold`): call `acceptArms(res.arms)`, `surfaceWatchAlerts(res.alerts, res.arms)`, `updateControls()`. In `pollLivePose`: call `surfaceWatchAlerts(result.alerts, result.arms)` BEFORE/OUTSIDE `if (armSnapshots === previous)`.
  - In `hostedArm` (`pages-arm.js`): `if (typeof document !== "undefined" && typeof document.addEventListener === "function") document.addEventListener("visibilitychange", () => { if (document.hidden && ([...followers.values()].some(a => a.moving || a.hasArmedWatches()))) request("stop", { reason: "tab_hidden" }).catch(() => {}); });`.

### 4.3 Torque-On `500 ms` Sag Wait & `sampleDroopState(hold, expected)` (`H4-v5`, `H2-v6`, `L3`)
`holdCurrentPose` (`pages-serial.js`) stays strict until `torque = 1` is verified. **ONLY AFTER** `torque = 1` is verified and ONLY when passed `{ settleWaitMs: SETTLE.release_wait_ms, droopBands, expected }` from droop-enabled `moveTogether` (default `settleWaitMs = 0`, preserving strict callers & `tests/pages-serial.test.cjs:533-546`):
1. Sleep `500 ms` in `100 ms` slices checking `if (this.stopped) throw new Error("Hold stopped.");`.
2. Call `this.sampleDroopState(hold, expected, { droopBands })`:
   - `raw = await this.bus.positions()`, update `this.current = raw`, call **`this.validatePositions(raw)`** immediately (`L3`), `this.pushTelemetrySamples(SERIAL_JOINTS)`, `this.bench.readSample(raw)`, `this.bench.checkPose(raw)`.
   - For each `j` (`band = droopBands?.[j] ? droopBandDeg(j) : 0`, `maxAllowed = Math.max(0.5, band)`):
     - `errHold = Math.abs(raw[j] - hold[j]) * this.scale(j);`
     - `errExpected = expected ? Math.abs(raw[j] - expected[j]) * this.scale(j) : errHold;`
     - Throw if `errHold > maxAllowed + 1e-9 || errExpected > maxAllowed + 1e-9`.
     - If `band > 0 && (errHold > 0.5 + 1e-9 || errExpected > 0.5 + 1e-9)`, arm `this.watches[j]` (`{ state: "armed", target_raw: hold[j], expected_raw: expected?.[j] ?? hold[j], band_deg: band, band_ticks: droopBandTicks(j), s_eff: Math.sign(raw[j] - hold[j]), alerted: false }`), else `{ state: "idle" }`.
3. `moveTogether`'s `checkEdge(raw)` then passes armed-watch `allowed_deg` / `start_box_rad` / `raw_extra_bounds` / `droop_active` dynamically whenever `criteria.droop_bands && !step` (`H2-v6`). `open-pose` and all strict callers remain strict `0.5°`.

### 4.4 Per-Field `N = 5` History, `boundedSettling` & `assessMotorHealth` (`M2-v4`, `M4-v5`, `L1-v5`)
- Store **per-field** circular arrays (`maxLen = 5`, finite numbers only, so missing synthetic fields like `drive_pct` in `tests/bench-usb-harness.cjs:32` never block `voltage_med` / `temp_med`) inside **`this.telemetryHistory[j] = { drive_pct: [], voltage: [], temperature: [], current_mA: [] }`** on **`BrowserFollower`** (leaving `bus.feedback[j]` flat/numeric for **`arm-config.js:254`**).
- Fallback config: `const HEALTH_DEFAULTS = Object.freeze({ lowVoltage: 6.8, loadLowVoltage: 6.0, hotCelsius: 55, capMarginPercent: 2, fullDrivePercent: 98 });` via `typeof MOTOR_HEALTH !== "undefined" ? MOTOR_HEALTH : HEALTH_DEFAULTS`.
- **Armed-watch / active-move trip rules (`field.length >= 5`)**:
  - `temp_med >= health.hotCelsius` (`55 °C`) -> immediate abort / watch alert (`SETTLE_WATCH_DROOP_EXCEEDED`).
  - `voltage_med < health.loadLowVoltage` (`6.0 V`) sustained `>= 1000 ms` during armed hold -> watch alert.
  - **Stationary armed-watch overload only**:
    `const motor = this.motorConfig?.motors?.[j];`
    `const cap = motor ? Math.min(motor.power_on_cap, motor.active_cap) / 10 : 100;`
    `const overloadPct = Math.min(60, Math.max(20, cap - health.capMarginPercent));`
    `drive_med >= overloadPct` sustained `>= 1500 ms` -> `SETTLE_WATCH_DROOP_EXCEEDED` + `freezeHealthyWatches` (no `torque_off`). Reset per-joint `armedOverloadSince` / `armedLowVoltageSince` timers whenever conditions clear, on `"moving"`/`"idle"` transition, and in `clearWatches()` (`L2-v6`).
- **Single-packet cleanup**:
  - `boundedSettling` (`pages-serial.js`): ALWAYS retain `!recovery && joint !== "gripper" && error * axis.scale <= 1 && now - start < 8000 && feedback && now - feedback.sampled_at >= 0 && now - feedback.sampled_at <= 500 && feedback.status === 0 && feedback.current_mA >= 0 && feedback.current_mA < 800` (`tests/pages-serial.test.cjs:417`), and evaluate `drive <= 30`, `7 <= voltage <= 8`, `temp < 50` using `med.drive_med` / `med.voltage_med` / `med.temp_med` whenever each per-field buffer count `>= 5` (raw `feedback` only while `< 5`).
  - `assessMotorHealth(config, feedback = {}, { now, medians } = {})` (`motor-health.js`, called at **`studio.js:1361`** with `{ now: performance.now(), medians: moving || initialized.moving ? {} : initialized.telemetry_medians }`, `M1-v6`): emit `FAULT` bits immediately; when `medians !== undefined`, evaluate `HOT` ONLY for joints present in fresh `packets` with `medians[j]?.temp_count >= 5` (`temp_med >= hotCelsius`), and `LOW_VOLTAGE` ONLY across joints present in fresh `packets` with `medians[j]?.voltage_count >= 5` (`voltage_med < lowVoltage`); preserve raw fallback when `medians === undefined` for `tests/motor-health.test.cjs`.

---

## 5. Phase 0 Survey Results & Phase 1 Verification Plan

### 5.1 Phase 0 Complete Summary (`G0` ✅ · `G1` ✅ · `G2` ✅)
- **G0 (`so101-lab/logs/g0-audit-20261216-133154.json`, PASS)**: All 9 STS3215 protection registers verified across IDs 1–6 at `7.4–7.5 V` idle (`4.0–8.0 V`, `70 °C`, `Protective_Torque 20%`, `2000 ms` timers, `Unloading_Condition 0x2C`, arm caps `100%` / `3250 mA` / `80%`, gripper `50%` / `1625 mA` / `25%`).
- **G1 (`so101-lab/logs/g1-survey-20261216-133636.json`, PASS)**:
  - `shoulder_lift`: `p95_3s = 0.62°`, `p95_8s = 0.44°`, `max_creep = 1.34 t/s`, `p95_drive = 14.1%`, `min_v_p05 = 7.2 V`, `d_release = 0.00°` -> **`DROOP_BAND_DEG = 1.0°` (`11` ticks)**.
  - `elbow_flex`: `p95_3s = 0.35°`, `p95_8s = 0.35°`, `max_creep = 0.13 t/s`, `p95_drive = 12.8%`, `min_v_p05 = 7.2 V`, `d_release = 0.00°` -> **`DROOP_BAND_DEG = 0.0°` (`0` ticks)**.
  - `wrist_flex`: `p95_3s = 0.53°`, `p95_8s = 0.53°`, `max_creep = 0.0 t/s`, `p95_drive = 4.6%`, `min_v_p05 = 7.1 V`, `d_release = 0.00°` -> **`DROOP_BAND_DEG = 1.0°` (`11` ticks)**.
  - Single-packet ADC glitches (`75–83 °C` temp spikes at `28–29 °C` median; `5.5 V` dips) observed live.
- **G2 (`scripts/check-droop-band-refusals.cjs`, PASS)**:
  - Conservative `{3.0°, 1.5°}` (`30.0 mm` gripper cost, `budget = 192`): `0/10` (`0%`) `codebook_examples`, `8/125` (`6.40%`, max `3.67 mm`) `student_300`, `2/4` (`50%`) `near_table_20`.
  - Final `{1.0°, 0.0°, 1.0°}` (`10.3 mm` gripper cost, `budget = 192`): `cand_1_0_1_preview` -> **`0/10` (`0%`)** `codebook_examples`, **`1/125` (`0.8%`, 1 clearance, max `3.55 mm`)** `student_300`, **`0/4` (`0%`, max `1.66 mm`)** `near_table_20`; `cand_1_0_1_runtime2x` -> **`0/10` (`0%`)** `codebook_examples`, **`5/125` (`4.0%`, max `2.86 mm`)** `student_300`, **`0/4` (`0%`, max `1.72 mm`)** `near_table_20`.
  - Note (`L3-v5`): `check-droop-band-refusals.cjs:101` uses `Math.ceil((0.5 + 1.0 - 1e-9) / s)` (`18` ticks) vs runtime `5 + 11 = 16` ticks (`Math.floor`), so runtime refusal rates are strictly `<=` G2's reported figures.

### 5.2 Exact Touchpoints & Phase 1 Acceptance Tests
- **Code touchpoints**: `so101-route-settings.js:1-2`; `bench-geometry.js:158-290`; `bench-planner.js:86-98`; `bench-runtime.js:94-120, 177-210`; `motor-health.js:39-71`; `arm-config.js:254`; `pages-serial.js:188-209, 271-277, 324, 331-405, 443-464, 466-637`; `pages-arm.js:229-268, 850, 1285-1322, 1330, 1367, 1431-1466, 1499-1573`; `studio.js:27-37, 116, 268, 487, 581-593, 615-620, 854-884, 1361`; `index.html:293-301, 704-718`; `tests/bench-usb-harness.cjs:7-13`.
- **Phase 1 unit & browser tests**: cover `C1-v4`/`L1-v5` (`I = 1` obstruction + `drive_pct` missing bypass), `H1-v5` (Step 2+ `I = 1` creep inside `1.0°` without `fromFresh` false abort + strict `tests/pages-serial.test.cjs:391-459, 469, 490-546` non-regression), `H2-v5` (`release-torque`, `close()`, `moveTogether` catch cleanup), `H3-v5` (non-throwing `releaseOrAlert` + `pose()` + `"stop"` 500 ms re-read fault checks), `H4-v5` (`hold` vs `expected` in `sampleDroopState`), `H5-v5`/`M3-v5` (`#studio-watch-banner` visible across Setup/tab switches & modals + busy `Stop` / `finally` / alert refresh), `M1-v5`/`M2-v5` (asymmetric `raw_extra_bounds` + `!arm.holding` Step `0` `compile`), `M4-v5` (idle `telemetry` -> `assessMotorHealth` single-packet `83 °C`/`5.5 V` spike immunity), and live WebSerial `/dev/cu.usbmodem5B790152221` hardware gate.
