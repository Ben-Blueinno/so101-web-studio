# Gravity droop and arrival acceptance

Status: draft v3 · **Phase 0 (G0/G1) approved; Phase 1 blocked on C1, H1–H4** ([v3 review](2026-12-16-gravity-droop-arrival-review-v3.md)) · Branch: `feat/motor-health` · Date: 2026-12-16 · Scope: design only.
History: [v1 review](2026-12-16-gravity-droop-arrival-review.md) (rejected) → [v2 re-review](2026-12-16-gravity-droop-arrival-rereview.md) (Phase 0 approved, Phase 1 blocked on H-A..H-D) → [v3 review](2026-12-16-gravity-droop-arrival-review-v3.md) (Phase 0 ready, Phase 1 blocked on C1, H1–H4).

## 0. Changes since v2

| ID | Resolution in v3 |
|---|---|
| `keep jumper` | Classroom arm keeps jumper supply leads (7.3–7.5 V idle, ~6.2–6.4 V holding at 0.4–0.5 A). Phase 0 G0 audits jumper baseline + STS protections instead of rewiring; `SETTLE` adds jumper floors (`6.0 V` median, `5.5 V` hard). `motor-health.js` already updated (`loadLowVoltage: 6.0`). |
| H-A / M-8 | Added `arm.sampleDroopState(expected, {gravity_settle})` before `verifyStartingPose` (`pages-serial.js:492`) and `checkEdge` (`:497`), and in `verifyFollowers` (`pages-arm.js:992-1005`, called by `deploy:1285` and `move:1297`). Torque-off starts enable hold (`:389` strict), wait `500 ms` for sag, then sample `G, s`. |
| H-B | Disarming happens ONLY on a verified goal write, `release-torque`, or `disconnect` — never on Stop/failure when `G` is kept. `holdAfterFailure` covers active + armed joints; idle `action === "stop"` runs `releaseOrAlert` under the `scan`/USB gate (`pages-arm.js:1553`). |
| H-C | Added `arm.releaseOrAlert(joint, reason, {allowTowardTable})`: before writing `goal = measured`, checks tabletop clearance (`bench.pose`) at `p + s·d_release` (measured in G1, provisional `B_j`) and `[range_min, range_max]`. Near-table/out-of-band keeps `G`, keeps watch armed, and prompts supported Release torque. |
| H-D | While any watch is armed, `telemetry` (`pages-arm.js:1517-1521`) uses `positions({allowFaults: true})` and evaluates partial scans inside `scan`. G0 audits all 9 STS protection registers; removed false 100%-cap backstop claim; documented tab-throttling and `visibilitychange` guard. |
| M-1 | Unified `still_ticks: 3` across §5.2/§5.3/§5.6. Confirmation resets `p_ref` only on motion away from `T` (>3 ticks), so monotonic integral creep (~3.5 ticks/s) converges instead of resetting. G1 records creep rate. |
| M-2 | All drive comparisons use the rolling median of the last `N = 5` samples (`drive_med`). `D_accept` is re-baselined at each arrival; inactive-joint rise trigger is suspended while a sibling joint moves (ceiling/fault/temp stay active). |
| M-3 | §5.6 kept-goal policy is strictly gated on `criteria.gravity_settle` or armed `settleWatch`; Return to rest, open-pose, and verification remain unchanged (`tests/pages-serial.test.cjs:435-447`). |
| M-4 | At the end of each `gravity_settle` step, every joint with `s_j !== 0` (active, inactive, or route-start drooped) is armed/refreshed in `settleWatch`. |
| M-5 | Effective drive ceiling is `min(SETTLE.max_drive_pct, active_cap_pct - MOTOR_HEALTH.capMarginPercent)`. |
| M-6 | Added concrete Pass/Fail → Action rules for G0–G2 and H-3, concrete `boundedSettling` values on the C+D exit ramp, and both `1x` preview and `2x` runtime box numbers in G2. |
| M-7 | Made H-3 non-vacuous; added H-8 (plateau obstruction), H-9 (release-sink measurement), H-10 (idle Stop while armed), plus unit tests for H-A..H-D and M-1..M-5. |
| L-a..L-d | Anchored `p ∈ accept` (`T` active, `G` inactive); release runs inside `scan` (`:1553`); wrist band `0` consistently until G1 proves >0.5°; cited `benchRawCorridorAllows` (`bench-runtime.js:106`) and `close()` (`pages-serial.js:631-637`). |
| G2 script | Ran `scripts/check-droop-band-refusals.cjs`: `{3, 1.5}` costs `30.0 mm` at `gripper_link` and hits `benchGroupBounds` `budget=192` on 3 `student_300` routes (1 at `budget=512`). Preview widens only routes commanding gravity joints, and raises band-mode subdivision budget to `512`. |

## 1. Context and measured evidence

The SO-101 follower uses Feetech STS3215 7.4 V servos in position mode powered through jumper supply leads (user decision `keep jumper`). Measured on the classroom arm (2026-12-16, `docs/reviews/2026-12-16-motor-strength-trial.md`, `so101-lab/logs/`):

| Measurement | Result |
|---|---|
| Idle bus, 100% cap, jumper leads | 7.3–7.5 V at motors (`~0 A`), 0 faults, 27–32 °C |
| `shoulder_lift` +25°, P=32, I=1, 100% cap | 3.0° short at 0.25 s; **2.3°** at 2.5 s (~3.5 ticks/s integral creep). Holding drive ~35% (92% peak start), 0.4–0.5 A joint (1.07 A total peak), bus p05 **6.2 V** (4.8 V single-read dip) |
| `shoulder_lift` +25°, P=24, 100% cap | 6.0° short, 73% peak drive |
| `shoulder_lift` +25°, P=24/32, 30% cap | Stalled **11.6° / 11.1°** short, drive pinned at 30% |
| `elbow_flex` −20° (toward rest), P=32, 100% | **0.5°** in 0.21 s, 97% peak; at 25% cap: 1.1° in 0.50 s |
| `wrist_flex` | No hardware lag data yet |

Arrival today (`pages-serial.js:577, 603-610`) requires every active joint within `max(1 tick, 0.5 unit)` for `500 ms`. `boundedSettling` (`:591-595`) extends only for `error ≤ 1°`, `drive ≤ 30%`, `< 800 mA`, `7–8 V`. Under jumper supply (~6.2–6.5 V, ~35% drive, 2–3° droop), gravity-loaded student routes stop with "did not reach the target".

## 2. Goals and non-goals

**Goals:** (1) student routes complete when gravity joints settle safely under load; (2) every accepted configuration lies inside a pre-write proof box starting from the measured pose; (3) blocked joints never push unobserved, and releasing a joint never drops it outside tabletop clearance.
**Non-goals:** weakening collision/clearance proofs, corridor bounds, or fault/gap checks; changing open-pose, range verification, or Return to rest in phase 1; changing default P/I/caps in firmware; releasing to `main`.

## 3. Current behaviour map (HEAD `e91797e`)

- **`pages-serial.js`**: `:188-202` `positions({allowFaults})` throws on any `status !== 0` unless `allowFaults:true`; `:266-269` `atRest` `0.5u`; `:315-318` `ServoRangeError`; `:324-329` `verifyStartingPose` (2°/3%); `:331-358` `benchPrewrite` (no goal reads); `:360-405` `holdCurrentPose` (returns early at `:361` if holding, checks `:389` at `0.5u`); `:443-464` `holdAfterFailure` writes `goal=measured` only for active `joints` (`:455-456`); `:483-487` `checkEdge` closure (called at `:497` and via `checkPrewrite` at `:498-500`); `:503-507` `pathMargin = floor(5/scale) = 56 ticks (4.92°)`; `:537-566` inactive samples (`reviewed_start` 2°, `stationary` `min(.5,tol)`, `bench_start` `0.5u`); `:591-601` `boundedSettling`, 3 s throw, and `explainMotionStop` hint (`:598-600`); `:603-610` `observed_through` hold timer; `:631-637` `close()`.
- **`bench-runtime.js`**: `:94-99` `checkExpected` (`0.5u`); `:100-120` `checkEdge` (single-joint `benchRawCorridorAllows` `:106`, continuity `:109`, sweep `:117`); `:155-162` recovery stationary (`0.5u`); `:177-210` `benchGroupBounds` (`budget = 192`, `fresh` box ±0.5u unfloored at `:186`, range `drift` floored at `:182-185`).
- **`bench-geometry.js`**: `:172-188` `evaluate` (`q±0.5u + 5u` active, `tracking + 0.5u` inactive); `:190` model limits; `:203-204` lever chord; `:264` 10 mm ordinary clearance.
- **`bench-planner.js`**: `:9` 0.5° tracking; `:86-98` `benchRawCorridorAllows`; `:101-122` exact `expected_raw` continuity (`3u` / `1u` ceiling); `:227-249` replay.
- **`pages-arm.js`**: `:83-98`, `:229-231` open-pose `0.5u`; `:415-417` `stopFollowers`; `:845-853` preview `compile` (`arm.initial` seed, chained `checkEdge`); `:992-1005` `verifyFollowers` (`verifyStartingPose` at `:998`, called by `deploy:1285` & `move:1297`); `:1278`, `:1302-1304` deploy/move `expected` chain; `:1418`, `:1431-1466` Return to rest (`0.5u`); `:1499-1506` `stop`; `:1508-1525` `telemetry` scan (`scan` promise awaited at `:1553`).
- **Other**: `open-pose.js:24,48-57,75-76,84-85,97-99` & `arm-verification.js:27-28,173-195,200` (strict `0.5u`); `motor-health.js:9-19,83-105` (`loadLowVoltage: 6.0`, `lowVoltage: 6.8`); `studio.js:571` result line, `:854-884` 300 ms telemetry poll.

## 4. Approaches considered

- **A (band anchored to read-back goal `G`)** + **YAGNI simplifications (adopted)**: measured polarity-free side evidence, evidence-sized bands, no centroid model or drive-direction rule, plus safe release (`releaseOrAlert`), fault-capable watchdog, and pre-check `sampleDroopState`.
- **A′ (propagate measured pose as next start)**: rejected — breaks `bench-planner.js` replay and preview-to-run correspondence, and still needs a band for load shifts on inactive joints.
- **B (goal feed-forward)**: rejected — URDF lacks inertials, compensation drifts with jumper voltage/temperature and overshoots with `I=1`, and changes goal readback semantics.
- **C+D (supply/tuning + diagnostics only)**: necessary baseline (`motor-health.js` shipped). Becomes Phase 0 exit ramp if G1 shows `p95 ≤ 0.5°` within 8 s on jumper leads.

## 5. Design

### 5.1 Phase 0: evidence gates (before Phase 1 code)

- **G0 — Jumper baseline & STS protection audit (no rewiring).**
  - Keep jumper power leads; confirm bench PSU `7.4–7.5 V`, current limit `≥ 5 A`.
  - Pass: idle bus `≥ 7.0 V` (measured `7.3–7.5 V`), 5th-percentile holding voltage `≥ 6.0 V` during a 25° `shoulder_lift` lift at 100% cap (measured `6.2 V`), and zero STS status faults.
  - Record all 9 STS protection registers on IDs 1–6 before citing hardware protection as a backstop: 4 already recorded in `doctor-20261216-112711.txt` (`Min_Voltage_Limit 4.0 V`, `Max_Voltage_Limit 8.0 V`, `Protection_Current 3250 mA` / `1625 mA`, `Overload_Torque 80%` / `25%`), plus the remaining 5 (`Max_Temperature_Limit`, `Protective_Torque`, `Protection_Time`, `Over_Current_Protection_Time`, `Unloading_Condition`).
- **G1 — Droop, creep-rate, and release-sink survey (jumper leads, P=32, I=1, 100% cap).**
  - Poses: `shoulder_lift −60…+60°` in 15° steps; `elbow_flex` at 5 poses; `wrist_flex` at 3 poses; approach each from both directions.
  - Record per pose: lag at 3 s and 8 s, integral creep rate (`ticks/s`), median holding drive/current, p05 voltage, pre-move lag `< 3` ticks share (side-gap metric), and **release sink `d_release_j`** (while holding under load, write `goal = measured`, wait 3 s, measure extra sink).
  - Band rule: `B_j = min(cap_j, ceil_0.5(1.25 * p95_lag_3s))` with provisional caps `shoulder_lift: 3`, `elbow_flex: 1.5`, `wrist_flex: 0` (strict until G1 proves wrist `p95 > 0.5°`, max cap `1`). Set `d_release_cap_j = max(B_j, ceil_0.5(1.25 * max_release_sink))`.
- **G2 — Offline refusal analysis (`scripts/check-droop-band-refusals.cjs`, COMPLETE).**
  - Fixture `tests/fixtures/bench-contact-arm-a.json`. Note: raw `latest_supported_torque_off_read` is `-19.0 mm` tabletop contact (`0/20` baseline ordinary routes), and `sl=1500` fails baseline 5° sweep `pathMargin`; lifting `shoulder_lift` to `1300` (`74.8 mm` nominal, `58.4 mm` baseline conservative) yields valid near-table baseline routes.
  - Also note: none of the 5 single-arm `index.html` codebook examples (`1,2,3,4,6`) command `shoulder_lift` or `elbow_flex`.
  - Measured clearance delta on `gripper_link` for `{3°, 1.5°}` is **`30.0 mm`** across heights (`sl=1400`: `54.1 mm` nominal, `37.8 mm` baseline → `7.9 mm < 10 mm` with bands; `sl=1350`: `48.0 → 18.0 mm`).

| Corpus (baseline pass) | `{3, 1.5}` `1x` `budget=192` | `{3, 1.5}` `1x` `budget=512` | `{3, 1.5}` `2x` (`4B+1°` union) | `{4, 2}` `1x` |
|---|---|---|---|---|
| `codebook_examples` (10/10 at mid & `sl=1300`) | 10/10 (0% extra, 0.79 mm max loss) | 10/10 (0% extra) | 5/10 (50%, 4 clear + 1 budget) | 6/10 (40%, 4 clear) |
| `student_300` (125/300) | 117/125 (**6.40%**: 5 clear, 3 budget; 3.67 mm max) | 118/125 (**5.60%**: 6 clear, 1 budget) | 89/125 (28.8%: 16 clear, 20 budget) | 103/125 (**17.6%**: 10 clear, 12 budget) |
| `near_table_20` from `sl=1300` (4/20) | 2/4 (50%: 2 budget) | 2/4 (50%: 2 budget) | 0/4 (100%: 4 clear) | 2/4 (50%: 2 budget) |

  - Findings from G2:
    1. `{3, 1.5}` passes `≤ 10%` on `student_300` (`5.6–6.4%`) while `{4, 2}` fails (`17.6%`).
    2. Widening 2 gravity axes turns 2D `benchGroupBounds` into 3D/4D and exhausts `budget=192`; design specifies `budget = 512` when a droop band is active (bounded `< 100 ms`).
    3. Near-table routes within ~57 mm nominal of the tabletop (`sl ≥ 1400`) ARE refused under `{3, 1.5}` because `30.0 mm` lever-arm cost applies even on non-gravity steps unless preview is scoped conditionally. Therefore **`compile` (`pages-arm.js:850`) applies `preview_band` only to routes that command `shoulder_lift` or `elbow_flex`** (giving 0% preview penalty on non-gravity routes at any height, while runtime still checks `sampleDroopState` live if already drooped).
    4. Preview box width (`2B + 1°`) is wider than a single one-sided runtime box (`B + 1°` once `s` is known), whereas the `2x` column (`4B + 1°`) is an overly wide symmetric union over both directions.

- **Gate Pass/Fail → Action Table (M-6):**

| Gate | Fail condition | Action |
|---|---|---|
| G0 | Idle `< 7.0 V`, lift p05 `< 6.0 V`, status fault, or missing protection read | Stop Phase 1; inspect PSU current limit/leads or adjust protection registers first. |
| G1 (exit ramp) | All gravity joints achieve `p95 ≤ 0.5°` within 8 s on jumpers | Ship **no band** (C+D only): retune `boundedSettling` to `voltage >= G1_p05_V - 0.2`, `drive <= min(50, ceil(1.5 * G1_p95_drive))`. |
| G1 (cap/ceiling) | `p95_3s > cap_j` or `ceil(1.5 * p95_drive) > 60%` | Do not raise caps blindly; test higher P / lower load or shrink route step range, then re-run G1. |
| G1 (side gap) | >20% of gravity steps have pre-move lag `< 3` ticks | Surface Q5 to human for optional Phase 1b geometric fallback; otherwise those steps remain strict `0.5°`. |
| G2 | `student_300` extra refusals `> 10%` at `budget=512`, or human rejects near-table `30.0 mm` loss | Reduce `B_j` (or revisit I/P tuning) and re-run G2 before writing Phase 1 code. |
| H-3 | Obstruction drive plateaus `< 60%` without rising `> 10%` | Drop `max_drive_rise_pct` reliance; lower drive ceiling closer to `1.5 * G1_p95_drive` or stay strict on lifting steps. |

### 5.2 Definitions, constants, and `sampleDroopState` (H-A, M-1, M-5, M-8)

- **Constants** (`bench-runtime.js`):
  - `DROOP_BAND_UNITS = Object.freeze({shoulder_lift: 3, elbow_flex: 1.5})` (0 for `wrist_flex` and all other joints until G1 proves otherwise).
  - `SETTLE = Object.freeze({lag_min_ticks: 3, still_ticks: 3, confirm_ms: 1500, max_drive_pct: 60, max_drive_rise_pct: 3, drive_median_n: 5, max_current_mA: 1000, min_voltage_median: 6.0, min_voltage_hard: 5.5, warn_voltage: 7.0, max_temperature: 55, max_settle_ms: 8000, watch_rise_pct: 10, watch_progress_ticks: 3, torque_on_settle_ms: 500})`.
  - Load-time assertion: `ceil(B_j / scale_j) + 10 <= pathMargin (56 ticks)` for every banded joint.
  - `motor-health.js` reads `DROOP_BAND_UNITS` if defined; its `loadLowVoltage` (`6.0 V`) already matches `SETTLE.min_voltage_median`.
- **Single-source helper** `droopBand(joint, G, s, B, scale, calibration)`:
  - `accept`: `hull(G ± floor(0.5/scale), G + s * floor(B/scale)) ∩ [range_min, range_max]`.
  - `proof`: `hull(G ± ceil(0.5/scale), G + s * ceil(B/scale)) ∩ [range_min, range_max]`.
  - When `s === 0`, both are `G ± 0.5u` (strict).
- **Pre-check `arm.sampleDroopState(expected, {gravity_settle})`** (`pages-serial.js`):
  - Read `G_j` (6 × 2-byte `Goal_Position` reads) + two `positions()` scans `50 ms` apart (`prev`, `fresh`), preserving `bus.feedback`.
  - `lag_j = fresh_j - G_j`. `s_j = Math.sign(lag_j)` iff: `B_j > 0`, `|lag_j| >= 3`, `|lag_j| <= floor(B_j / scale_j)`, and `|fresh_j - prev_j| <= 3` (still). Else `s_j = 0` (strict).
  - Called **before** `verifyStartingPose` and `checkEdge`:
    1. In `verifyFollowers(labels, expected, {gravity_settle})` (`pages-arm.js:992-1005`, called by `deploy:1285` and `move:1297`): if `gravity_settle && arm.holding`, run `sampleDroopState` and pass `s` into `verifyStartingPose(expected, arm.current, s)` (allowing `max(2°, B_j)` when `s_j !== 0`, else `2°`/`3%`). If `!arm.holding` (torque-off pre-deploy), run strict `verifyStartingPose`.
    2. At top of `moveTogether` (`pages-serial.js`, before `:492`): if `gravity_settle`:
       - If `!arm.holding` (M-8 torque-off route start): verify `arm.bench.checkPose(this.current)`, run `holdCurrentPose(identity, raw => this.bench.checkPose(raw))` (note `:389` remains strict `0.5u` while writing `goal = current`), wait `500 ms` (`serialDelay(500)`) for initial torque-on sag, then call `sampleDroopState`.
       - Else (`arm.holding`): call `sampleDroopState` directly.
       - Then run `verifyStartingPose(expected, this.current, s)` (`:492`) and `checkEdge(this.current, targets, step, {goal: G, side: s})` (`:497`).
    3. `benchPrewrite` (`:500`) re-reads `G_j` just before the write and throws if any `G_j` changed since step entry, passing `{goal: G, side: s}` to `checkPrewrite`.

### 5.3 Acceptance rule (`moveTogether`, gated on `criteria.gravity_settle`)

- **Eligibility:** per-axis for joints with `s_j !== 0`; rejected if `bench_step`, `recovery`, or `joint === "gripper"` (gripper in a grouped step stays strict).
- **Rolling drive filter (M-2):** maintain a per-joint circular buffer of the last `N = 5` valid `drive_pct` samples; `drive_med` is their median (requires ≥ 5 samples or confirmation duration).
- **Effective drive ceiling (M-5):** `maxDrive = Math.min(SETTLE.max_drive_pct, activeCapPct - MOTOR_HEALTH.capMarginPercent)` (using `this.motorConfig?.motors?.[joint]`, default 100%).
- **Settled predicate** (per sample):
  1. `Math.sign(p - T) === s_j` and `p ∈ accept` (anchored at **`T`** for active joints, **`G`** for inactive joints, L-a);
  2. fresh feedback (`≤ 500 ms`), `status === 0`;
  3. `drive_med <= maxDrive`, `current_mA < 1000`, `temperature < 55`, median window voltage `>= 6.0 V`, single-packet voltage `>= 5.5 V`;
  4. `now - start < 8000`.
- **Creep-safe stillness (M-1):** on entering settled, capture `p_ref = p` and `dir_to_T = Math.sign(T - p)`. Reset `p_ref` and `settledSince` ONLY if `|p - p_ref| > SETTLE.still_ticks` **and** `(p - p_ref) * dir_to_T <= 0` (motion away from `T`, or >3 ticks overshoot past `p_ref`). Monotonic creep toward `T` advances `p_ref` without resetting the timer, letting I-creep converge to strict without hanging.
- **Timer:** reuses `settledSince` / `observed_through` (`:603-610`). Required duration = `hold_ms` when all axes are strict, else `max(hold_ms, 1500)`. Over the window, `drive_med_end - drive_med_start <= 3` per settled axis.
- **3 s exemption:** `:596` skips the 3 s no-progress throw while the axis is settled (`8 s` and overall `timeout` remain). `boundedSettling` (`:591-595`) stays unchanged (`tests/pages-serial.test.cjs:391-458`).
- **Output:** reports `arrival: "within_tolerance" | "settled_under_load"`, `settle_error_units`, `side`, `goal_raw`, `drive_med_pct`, `voltage_med`.

### 5.4 Continuity and runtime proof box (H3, H4, M-3)

- `checkEdge` closure (`:483-487`) passes `{goal: G, side: s}` into `bench.checkEdge(raw, targets, step, droop)`.
- Replace `checkExpected(raw, expected)` with `checkExpectedBand(raw, expected, G, s, calibration)`:
  - Refuse if `|expected_j - G_j| * scale_j > Math.max(0.5, B_j)` ("holding goal differs from reviewed pose").
  - For `s_j !== 0`, require `raw_j ∈ droopBand(j, G_j, s_j, B_j, ...).accept`; for `s_j === 0`, strict `0.5u`.
- Stationary samples (`:537-566`): for inactive `s_j !== 0`, `reviewed_start`, `stationary`, and `bench_start` require `p ∈ accept` (around `G_j`) AND `|p - expected_j| * scale_j <= Math.max(2, B_j)`. All `s_j === 0` joints unchanged.
- **Runtime proof box:** per gravity joint (`s_j !== 0`), box = `hull(fresh ± 0.5u, droopBand(...).proof)`.
  - Single-joint: check widened corridor in `benchRawCorridorAllows` (`bench-runtime.js:106`) and pass `envelope.start_box_rad = {j: [lo, hi]}` to `geometry.sweep` (`bench-geometry.js:169-188`).
  - Multi-joint: `benchGroupBounds` uses the box in `box[j]` (`:186-187`) and range corridor (`:182-185`), with `budget = 512`.
  - Planner callers never pass `droop`, keeping planner fingerprints and replay byte-identical.
- **Property invariant:** for random `(G, s, B, fresh, p)`, every configuration accepted by §5.3–§5.4 lies inside the proof box evaluated at `:497` / `:500`.

### 5.5 Preview (`pages-arm.js:850-852`) and range limits (M4)

- Conditional preview: `compile` passes `preview_band: DROOP_BAND_UNITS` only when the route commands `shoulder_lift` or `elbow_flex`.
- Preview checks `E ± (B_j + 0.5)` (ceil ticks) and refuses any gravity step moving toward a calibrated limit whose target lands within `B_j` of that limit ("leave room for normal sag, or use Return to rest"). At runtime, `accept` is clipped to `[range_min, range_max]`.

### 5.6 Safe release, Stop policy, and Settle watchdog (H-B, H-C, H-D, M-2, M-3, M-4)

- **Arming (M-4):** at the end of every `gravity_settle` step, arm/refresh `arm.settleWatch[j]` for **every** joint with `s_j !== 0` (active, inactive banded, or drooped at start), storing `{G, s, B_j, D_accept: drive_med, p_accept: current_j, T_accept: goal_j}`. Re-baseline `D_accept` on all armed joints at each arrival.
- **Disarming (H-B):** cleared **ONLY** on verified write of a new `Goal_Position` to `j` (next step or `releaseOrAlert`), verified `release-torque`, or `disconnect`/`close()`. Stop/failure **never** disarms a kept goal.
- **Safe release helper `arm.releaseOrAlert(joint, reason, {allowTowardTable = true})`** (H-B + H-C):
  1. Estimate worst-case post-release pose: `sinkPose = {...arm.current, [joint]: arm.current[joint] + s * ceil(d_release_cap_j / scale)}`.
  2. If `allowTowardTable` AND `sinkPose[joint]` is within `[range_min, range_max]` AND `arm.bench.pose(sinkPose).valid === true` (`>= 10 mm` tabletop clearance): write `goal = arm.current[joint]`, verify readback, and **disarm** `settleWatch[joint]`.
  3. Otherwise (near table, range limit, or `"p outside accept"` sag trigger): **do NOT write `goal = measured`**; keep `G`, **keep `settleWatch[joint]` armed**, cancel replay / call `stopFollowers()`, record `SETTLE_WATCH_HOLD_NEAR_TABLE`, and alert: `"Arm is close to the table; support the arm and choose Release torque."`.
- **Active Stop / failure (`holdAfterFailure`, gated strictly on `gravity_settle || armedWatches.size`, M-3):**
  Evaluate `new Set([...activeJoints, ...armedWatchJoints])` per joint in order:
  1. **User Stop (`this.stopped === true`) OR obstruction / fault / unsettled active joint (`drive_med >= maxDrive`, `drive_med - D_ref > 10` with `< 3` ticks progress, `status !== 0`, or joint not settled):** call `releaseOrAlert(j, this.stopped ? "user_stop" : "obstruction_or_unsettled", {allowTowardTable: true})`. (Releasing when clear stops any push against a hand even within `B_j`; near-table keeps `G` and stays armed.)
  2. **Settled droop during another axis's failure (`!this.stopped`, `s_j !== 0`, still ±3 ticks, `p ∈ accept` around `G`):** keep `G`, skip the write, verify readback, and **keep `settleWatch[j]` armed**.
  3. Non-`gravity_settle` paths (`return-rest`, `open-pose`, `arm-verification`): unchanged (`goal = measured` on active `joints`, `tests/pages-serial.test.cjs:435-447`).
- **Idle Stop (`pages-arm.js:1499-1506`, H-B, L-b):** when `!busy` and no follower is `moving`, if any follower has armed watches, chain an async cleanup onto `scan` (`if (scan) await scan.catch(() => {})` before assigning `scan`) that reads `positions({allowFaults:true})` and runs `releaseOrAlert(j, "idle_stop", {allowTowardTable: true})` on each armed joint. (When `busy`, `stopFollowers()` sets `arm.stopped = true` and `holdAfterFailure` runs rule 1 above.)
- **Fault-capable watchdog (`telemetry`, `pages-arm.js:1508-1525`, H-D):**
  - While any `settleWatch` is armed, `telemetry` calls `arm.bus.positions({allowFaults: true})` inside `scan`, and evaluates `settleWatch.check()` on **both** complete and partial scans (before `validatePositions` can reject a partial scan) — and executes `releaseOrAlert` inside the same `scan` promise (`:1517-1521`, serialized with `:1553`).
  - During sibling motion (`arm.moving`), suspend only the `drive_med - D_accept > 10` rise trigger on inactive joints; ceiling, status, temp, and `p outside accept` stay active (M-2).
  - Triggers: `drive_med > maxDrive`, `drive_med - D_accept > 10` with progress toward `G < 3` ticks, `temperature >= 55`, `status !== 0` → `releaseOrAlert(j, reason, {allowTowardTable: true})`; `p outside accept` → `releaseOrAlert(j, "droop_exceeded", {allowTowardTable: false})`.
- **Residual risk & visibility hook (H-D, L-d):** browser timers throttle to ~1/min when hidden, and async WebSerial writes inside `beforeunload` cannot be guaranteed to complete (`close()` is at `pages-serial.js:631-637`). Hardware backstops are ONLY the STS overload/current/temperature registers audited in G0. On `document.visibilitychange` (`hidden`) while armed, trigger immediate `releaseOrAlert` on clear joints or raise a persistent warning notification.

### 5.7 Scope, recovery UX, and wording (M2)

- Phase 1 covers student route `compile`/`deploy`/`move`. Open-pose (`:229-231`), range verification, and Return to rest (`:1450-1466`) stay strict `0.5u`, adding a hint pointing to **Release torque → place at rest by hand → Hold current pose**. Phase 2 (separate review) extends banding to planner-backed Return to rest.
- Student copy (`studio.js:571`): amber `Step N · Shoulder lift · measured 22.7°, target 25.0° — held 2.3° below target under the arm's weight.` Header status while armed: `Holding under load`. Watchdog release: `Shoulder lift was pushing against something, so it was relaxed where it is. Clear the obstacle, then Return to rest.`

### 5.8 Implementation steps & Tests

1. `bench-runtime.js` + `bench-geometry.js` + `bench-planner.js`: constants, `droopBand`, `checkExpectedBand`, `start_box_rad` sweep/corridor, `budget=512` in band mode (default path byte-identical).
2. `pages-serial.js`: `sampleDroopState`, rolling `drive_med`, `gravity_settle` arrival & torque-on start sag wait, `releaseOrAlert`, gated `holdAfterFailure` across active+armed, `settleWatch`.
3. `pages-arm.js`: conditional `preview_band` in `compile`, `gravity_settle:true` in `verifyFollowers`+`move`, `telemetry` `allowFaults:true` + partial-scan watch check & release inside `scan`, idle `stop` cleanup, recovery hints, `visibilitychange` hook.
4. `motor-health.js` + `studio.js`: share `DROOP_BAND_UNITS`, add refusal explanations, amber step result, `Holding under load`.

**Unit & property tests (`M-7`):**
- `tests/pages-serial.test.cjs`: (1) 2.3° short jumper lift (`6.3 V`, `drive_med=35%`, `s=-1`) → `settled_under_load` after `1500 ms`; (2) step 2 after `settled_under_load` passes `verifyFollowers` + `moveTogether`; (3) torque-off route start waits 500 ms after hold, samples `s`, and proceeds; (4) `error > B`, `s=0`, wrong sign, `drive_med > 60%`, `drive_med > active_cap - 2`, `voltage_med < 6.0`, drive rising >3 pts while still → refused; (5) integral creep toward `T` does NOT reset timer; (6) Stop in mid-air while settled → `releaseOrAlert` checks `bench.pose` clear, writes `goal=measured`, disarms; (7) Stop near table → keeps `G`, keeps watch armed, alerts; (8) inactive armed joint stays within band, rise trigger suspended during sibling move; (9) watchdog on `allowFaults:true` partial scan, and `"p outside accept"` never releases toward table; (10) non-`gravity_settle` `boundedSettling` tests `:391-458` & `:404` untouched.
- `tests/bench-runtime.test.cjs`: `droopBand` property test; runtime proof-box containment property test (single + multi-joint); `budget=512` check; planner fingerprints unchanged; range-limit preview refused; conditional preview skips `preview_band` on non-gravity routes.
- `tests/open-pose.test.cjs:49` & `tests/arm-verification.test.cjs:19,97`: pin zero droop/band options.

**Hardware verification (jumper leads, P=32, I=1):**

| Case | Setup | Pass criteria |
|---|---|---|
| H-1 | 25° `shoulder_lift` lift | `settled_under_load` ≤ 4 s; error ≤ `B`; step 2 runs |
| H-2 | Same lift, 30% cap | Refused ≤ 4 s naming output cap; `goal = measured` |
| H-3 | Lift into foam block below cap (30 s) | Must refuse or trigger `SETTLE_WATCH_RELEASED` / `HOLD_NEAR_TABLE` within 30 s; release ≤ 2 s after trigger; temp rise < 5 °C |
| H-4 | Stop while settled in mid-air | `releaseOrAlert` writes `goal=measured`, watch disarms, no push |
| H-5 | 20° `shoulder_lift` lower | Settles past `T` by ≤ `B`; no corridor/range error |
| H-6 | Route start torque-on & torque-off | Both proceed with sag ≤ `B` |
| H-7 | Elbow move while shoulder holds | Shoulder stays inside band; no false rise trigger during elbow move |
| H-8 | Steady-drive plateau obstruction `< 60%` | Refused or released within 30 s per ceiling/gate |
| H-9 | Settled under load → write `goal=measured` | Record sink `d_release` over 3 s; verify `d_release ≤ d_release_cap_j` |
| H-10 | Idle Stop after settled route completes | Armed watch releases (clear) or holds+alerts (near table) |

## 6. Questions for the human

1. **G0/G1 hardware survey:** Confirm keeping jumper leads (`keep jumper`) and authorize running the G0 register audit + G1 pose/creep/release-sink survey on the classroom arm (and who operates the arm).
2. **Bands, voltage & ceiling:** Approve provisional `{shoulder_lift: 3°, elbow_flex: 1.5°, wrist_flex: 0°}`, `6.0 V` median / `5.5 V` hard under-load floors for jumper wires, and `60%` ceiling?
3. **Near-table refusal trade-off (from G2):** G2 passes `student_300` (`5.6% <= 10%` at `budget=512`) and gives `0%` penalty on non-gravity routes, **but** widening `{3°, 1.5°}` reduces `gripper_link` clearance by **`30.0 mm`** (refusing gravity routes below ~57 mm above the table). Is refusing near-table gravity routes in preview acceptable, or should bands be tightened (e.g. via higher P/I or hardware change)?
4. **Phase 1b fallback:** If G1 shows >20% of gravity steps lack ≥3 ticks pre-move lag, approve a separate Phase 1b geometric fallback design?
5. **Hidden tab / Return to rest:** When the browser tab is hidden while `settleWatch` is armed, should Studio automatically relax clear joints (`releaseOrAlert`) or only alert? And should Return to rest move into Phase 1 or remain Phase 2?
