# Re-review · Gravity droop and arrival acceptance (draft v3)

Fresh-context re-review, 2026-12-16, against `docs/design/2026-12-16-gravity-droop-arrival.md` (v3) on `feat/motor-health`.

**Verdict: APPROVE WITH CHANGES**
- **Phase 0 (`G0`, `G1`):** **READY** to run on classroom hardware (`G2` complete; `keep jumper` + `motor-health.js` aligned).
- **Phase 1 implementation (§5.8):** **NOT READY (BLOCKED)** on C1, H1–H4 below.

## Critical

- **C1 · `holdAfterFailure` Rule 1 + `releaseOrAlert` Step 3 leaves large active targets live after Stop/obstruction (`gravity-droop-arrival.md:160-166`).** Rule 1 calls `releaseOrAlert` for `User Stop` or unsettled/obstructed active joints. Near the table or limit, Step 3 keeps `G` instead of writing `goal=measured`. For an unsettled active move, `G` is `T` (up to 30° away), so the arm keeps driving after Stop or pushing into a hand/block.
  *Fix:* Only keep a *stationary* `G` when `!this.stopped && |current - G| <= B` (and not a rising/full-drive obstruction pushing into an obstacle); unsettled active moves (`|current - G| > B`) or `User Stop` must stop motion (write `goal=measured`, or hold `current` if safe) and never leave `T` live.

## High

- **H1 · Single-joint `geometry.sweep` omits inactive `s_k !== 0` joints (`gravity-droop-arrival.md:146`, `bench-geometry.js:169-195`).** §5.4 passes `envelope.start_box_rad = {j: [lo, hi]}` only for active `j`, leaving inactive drooped joints `k` at `angles[k] ± 0.5u` (`bench-geometry.js:187`). This breaks the proof-box invariant whenever a single-joint move runs while `shoulder_lift`/`elbow_flex` holds a droop. §5.8 Step 1 also omits `preview_band` plumbing in `bench-runtime.js:100-120`.
  *Fix:* Pass full `start_box_rad` for all `s !== 0` joints into `evaluate` (re-centering inactive `angles[k]` to `(lo+hi)/2` and adding `(hi-lo)/2` to `drift[k]`) and specify `preview_band` in `bench-runtime.js`.
- **H2 · `releaseOrAlert` single-joint `sinkPose`, mid-air `"droop_exceeded"` spam, and `s_j=0` gravity moves (`gravity-droop-arrival.md:160-173`, `studio.js:883`).** (a) `bench.pose(sinkPose)` mutates only one joint, under-bounding simultaneous release (`shoulder_lift + elbow_flex`) and ignoring other armed joints' `±B` band. (b) `"p outside accept"` passes `allowTowardTable: false`, forcing Step 3 even in mid-air (`SETTLE_WATCH_HOLD_NEAR_TABLE` + `"close to the table"` alert) and re-triggering every 300 ms while `settleWatch` stays armed. (c) An unsettled gravity joint with `s_j = 0` at step start has `s=0`/no `d_release_cap_j`, skipping sink checks.
  *Fix:* Check composite `sinkPose` + armed-joint `tracking_rad`, separate `"droop_exceeded"` hold/alert latch from `NEAR_TABLE`, and infer `s = Math.sign(current - T)` for `s_j=0` gravity joints.
- **H3 · `holdAfterFailure` Rule 2 `settleWatch` sync, `busy && !moving` Stop, and missing `H-10` UI Stop (`gravity-droop-arrival.md:158,167,169,206`, `pages-arm.js:1499-1506,1536`, `studio.js:268`).** (a) Rule 2 keeps `G = T_new` on an active settled joint when a sibling fails, but `:158` arms `settleWatch` only at step end — leaving `settleWatch` unarmed (Step 1) or stale at `G_old` (Step 2+). (b) `stop` during `busy && !moving` (e.g., `verifyFollowers` at `pages-arm.js:1297`) runs neither `holdAfterFailure` nor idle Stop. (c) `studio.js:268` disables `stop-motion` when `!moving`, so `H-10` has no UI button.
  *Fix:* Disarm/mark `"moving"` on `Goal_Position` write, arm/refresh `settleWatch` in Rule 2 with kept `G`, handle Stop after `busy` preflight failures, and enable Stop while watches are armed.
- **H4 · Torque-off route start enables hold before validating pose (`gravity-droop-arrival.md:117-120`, `pages-serial.js:484-500`).** Running `holdCurrentPose` before `:489-492` (`positions`, `validatePositions`, `verifyStartingPose`) and `bench.requireMatch()` writes goals and energizes torque on unvalidated/drifted poses (`tests/pages-serial.test.cjs:217,529`).
  *Fix:* Run `positions`, `validatePositions`, strict `verifyStartingPose`, and `requireMatch()` first; then `holdCurrentPose`, `serialDelay(500)`, `sampleDroopState`, banded `verifyStartingPose(..., s)`, and `checkEdge`.

## Medium

- **M1 · Partial-scan `incomplete_scan` extraction in `telemetry` (`gravity-droop-arrival.md:171`, `pages-serial.js:72-80,188-209`).** `positions({allowFaults:true})` only throws on timeout/`position > 4095` (leaving `arm.current` stale, `incomplete_scan.actual_raw` partial, and `bus.failure` latched on timeout). *Fix:* Inspect `error.incomplete_scan` safely (missing joints fall back or hit Step 3), and guard writes if `bus.failure` is set.
- **M2 · `checkExpectedBand` fallback on strict callers (`gravity-droop-arrival.md:141-143`, `bench-runtime.js:94-109`, `pages-serial.js:389`).** Replacing `checkExpected` globally would break strict `holdCurrentPose:389`, `open-pose`, and `return-rest`. Also `:142` must use `s_j !== 0 ? Math.max(0.5, B_j) : 0.5`. *Fix:* Keep strict `checkExpected` when `droop` is omitted.
- **M3 · Rolling buffers, creep `p_ref` advance, drive-rise action, and cap/test guards (`gravity-droop-arrival.md:126-135`, `pages-serial.js:535`, `motor-health.js:45`).** Maintain `N=5` `drive_pct` and `voltage` buffers across all 6 joints (inactive joints need `D_accept`); require `>= 5` samples before `settled` starts; explicitly advance `p_ref = p` when `(p - p_ref) * dir_to_T > 0`; specify `drive_med_end - drive_med_start > 3` action (reset `settledSince` + `drive_med_start`); use `Math.min(power_on_cap, active_cap)/10`; guard `typeof MOTOR_HEALTH !== "undefined"` (`tests/pages-serial.test.cjs:32`).
- **M4 · `visibilitychange` wiring & preview/runtime mismatch (`gravity-droop-arrival.md:87,153,174`).** Gate `document` listener for Node `vm` tests and serialize `visibilitychange` release with `scan`/`busy` in `pages-arm.js` (pending Q5). Note non-gravity routes skip `preview_band` at `compile` and can still refuse at runtime if already holding drooped near the table.

## Low

- **L1 · Minor `file:line` discrepancies in §3:** `bench-planner.js:101-122` is `benchStep` (`3u`/`1u` ceiling); `expected_raw` continuity is in `benchReplay` at `:235`. `benchRawCorridorAllows` is defined at `bench-planner.js:86-98` (called at `bench-runtime.js:106`). `motor-health.js` `explainMotionStop` is `:83-107`; `tests/pages-serial.test.cjs:391-458` runs to `:459`.
- **L2 · Minor constant/G2 nits:** `SETTLE.warn_voltage` (`:105`) is unused; clarify how `motor-health.js` reads `DROOP_BAND_UNITS`; G2 table matches `scripts/check-droop-band-refusals.cjs` output (note `near_table_20` still has 2/4 `budget` refusals at `budget=512`).
- **L3 · `verifyFollowers` (`pages-arm.js:992-1005`):** Explicitly call `arm.validatePositions(arm.current)` after `sampleDroopState`.

## v2 ID → Status

| v2 ID | Status | Notes |
|---|---|---|
| `keep jumper` | **Resolved** | `motor-health.js` (`6.0`/`6.8 V`), `SETTLE`, G0/G1/H-1..H-10 updated. |
| `H-A` | **Partially resolved** | `sampleDroopState` added; fix H4 (`!arm.holding` order) & M2 (`checkExpectedBand` fallback). |
| `H-B` | **Partially resolved** | Disarm rules fixed; regressed on C1 (unsettled Stop near table) & H3 (Rule 2 refresh, `busy` Stop, `H-10` UI). |
| `H-C` | **Partially resolved** | `d_release` + `bench.pose` added; fix H2 (multi-joint sink, mid-air `"droop_exceeded"` alert loop, `s=0` sink). |
| `H-D` | **Mostly resolved** | `allowFaults:true`, G0 9 registers, 100%-cap claim removed; fix M1 (`incomplete_scan`) & M4 (`visibilitychange`). |
| `M-1` | **Resolved** | `still_ticks: 3` unified, directional creep reset; clarify `p_ref` advance & drive-rise reset (M3). |
| `M-2` | **Mostly resolved** | `drive_med` `N=5`, `D_accept` re-baseline, sibling suspension added; track all 6 joints & `voltage_med` (M3). |
| `M-3` | **Resolved** | §5.6 gated (`return-rest`, `open-pose`, verification preserved); disarm `settleWatch` on non-gravity goal writes. |
| `M-4` | **Mostly resolved** | All `s_j !== 0` armed at step end; also arm/refresh in Rule 2 (H3). |
| `M-5` | **Resolved** | Ceiling `min(60, active_cap - capMarginPercent)` (use `min(power_on_cap, active_cap)/10`, M3). |
| `M-6` | **Resolved** | Concrete Fail→Action gate table, C+D `boundedSettling` values, G2 `1x`/`2x` & `budget=512`. |
| `M-7` | **Mostly resolved** | H-3 non-vacuous; H-8/H-9/H-10 & unit tests added; `H-10` needs UI Stop enabled (H3). |
| `M-8` | **Partially resolved** | Added `holdCurrentPose` + 500 ms sag + `sampleDroopState`; fix pre-hold validation order (H4). |
| `L-a..L-d` | **Resolved** | Anchors (`T`/`G`), `scan`-serialized release, wrist `0`, `close():631-637` fixed (minor line ref nits in L1). |
