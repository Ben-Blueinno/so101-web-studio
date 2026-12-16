# Gravity droop and arrival acceptance

Status: draft v2 for re-review · Branch: `feat/motor-health` · Date: 2026-12-16 · Scope: design only.
Responds to the [v1 review](2026-12-16-gravity-droop-arrival-review.md).

## 0. Changes since v1

| ID | Resolution in v2 |
|---|---|
| C1 | Accepting a settled joint no longer means pushing forever. Acceptance needs:<br>• an absolute drive ceiling of 60%;<br>• drive that does not rise over a 1500 ms confirmation window.<br>After acceptance, a **settle watchdog** (§5.7) watches every complete scan, both during the route and after it ends (telemetry poll). If the joint pushes without making progress, the watchdog releases it to its measured pose. Hardware test H-3 covers a soft obstruction for 30 s. |
| H1 | The geometric centroid model and the drive-direction criterion are removed. The gravity side now comes from the **measured holding lag before the move**, which does not depend on load-bit polarity (§5.2). If that evidence is missing or disagrees, the joint falls back to strict 0.5. A fully specified geometric fallback is only a phase-1b option behind gate G1 and human approval. |
| H2 | Stop or failure keeps the proved goal G for a still, gravity-side joint inside its band, instead of rewriting it to the measured pose. Pushing that looks like an obstruction is still released (§5.6). Tests are added. |
| H3 | The band is anchored to the **goal register read back** just before each write, not to `expected`. The move is refused if the reviewed `expected` differs from that goal by more than max(0.5, B) (§5.4). Tested at route start with torque on and the arm drooped. |
| H4 | The runtime `checkEdge` closure receives the goal and side. Each gravity joint's proof box becomes hull(fresh±0.5, G±0.5, G+s·B). One helper produces both the acceptance band and the proof box. A property test checks acceptance ⊆ proof (§5.4). |
| H5 | The bands are smaller and evidence-based. Provisional caps are shoulder_lift 3, elbow_flex 1.5 and wrist_flex 0 (strict until measured). Phase 0 adds a supply-fix gate, a droop survey, and an offline measurement of how many routes preview would refuse (§5.1). |
| M1 | All settle semantics are now fixed: the stillness window, how it relates to `hold_ms`, the 3 s exemption, side=0, `boundedSettling` (kept unchanged) and the gripper (§5.3). |
| M2 | Scope is stated. Return to rest and the open-pose holding-goal check stay strict in phase 1. Their failures point to the existing supported Release-torque recovery. Phase 2 is a human question (§5.8). |
| M3 | The invariant is restated as "every accepted configuration ⊆ runtime proof box". Proofs round ticks up and acceptance rounds down. The overshoot headroom is computed explicitly (§5.4). |
| M4 | The band is clipped to the calibrated range. Preview refuses a gravity step that moves toward a limit when its target is within B of that limit (§5.5). |
| M5 | The test list is complete, including numeric pass/fail criteria for the hardware cases (§5.10). |
| L1–L3 | Line references were re-checked on HEAD `277bed4`. The `fresh` box in `benchGroupBounds` is ±0.5 unit and not rounded to ticks. The missed call sites (`checkEdge` closure, `holdCurrentPose`/`benchPrewrite`) are mapped, and `holdCurrentPose:389` stays at 0.5 (§3). |
| YAGNI | Adopted as the base design. Phase 0 also has an exit ramp that ships no band at all (§4, §5.1). |

## 1. Context and measured evidence

The follower uses STS3215 7.4 V servos in position mode. A gravity-loaded joint settles short of its goal by roughly τ_gravity / P.

| Measurement | Result |
|---|---|
| shoulder_lift, 25° step, P=32, I=1, 100% cap | Within 3.0° after 0.25 s; 2.3° after 2.5 s as the I term crept. Drive about 35%, current 0.4–0.5 A, bus 7.4 → 6.2–6.8 V (thin wiring, estimated about 1 Ω) |
| shoulder_lift at P=24 | about 6° short |
| shoulder_lift at a 30% cap | stalled 11.6° short, drive pinned at the cap |
| elbow_flex | 0.5–1.1° short |
| wrist_flex | no data |

The lag does not accumulate. Each goal is followed with a lag d set by the load. Lifting moves stop short of the goal; lowering moves settle past it, on the gravity side.

Arrival currently requires every active joint within 0.5 unit for 500 ms. `boundedSettling` keeps the move alive only while the error is ≤1°, drive ≤30% and voltage is 7–8 V. As a result, gravity-loaded student routes stop with "did not reach the target".

## 2. Goals and non-goals

**Goals**
- Student routes complete when a gravity joint has settled within a small band, backed by evidence.
- Every accepted configuration lies inside the proof that was run, from the measured pose, before the write.
- A blocked joint never keeps pushing unobserved.

**Non-goals**
- Weakening any collision or clearance proof, the path corridor, Stop, fault checks or feedback-gap checks. Proof uncertainty may only grow.
- Changing open-pose, range verification or Return to rest in phase 1.
- Changing default P/I or caps.
- Releasing to `main`.

## 3. Current behaviour map (HEAD 277bed4)

**`pages-serial.js`**
- `:266-269`: `atRest` uses max(0.5 unit, 1 tick).
- `:315-318`: a measured position outside the calibrated range raises `ServoRangeError`.
- `:324-329`: `verifyStartingPose` allows 2° (gripper 3%).
- `:331-358`: `benchPrewrite` does a config check, a torque readback, then a fresh scan and `check(fresh)`. It does not read goal registers.
- `:360-405`: `holdCurrentPose` returns early when already holding (`:361`). When it writes goal=current, it checks `checkExpected(raw,hold)` at 0.5 (`:389`, keep).
- `:443-464`: on Stop or failure, `holdAfterFailure` writes goal=measured for the active joints (`:455-456`).
- `:483-487`: the `checkEdge` closure runs `requireMatch`, `checkExpected(raw, expected)` and `bench.checkEdge(raw, targets, step)`. It is called at `:497` and through `checkPrewrite` at `:498-500`.
- `:503-507`: per-axis tolerance ticks; `pathMargin` is floor(5/scale) = 56 ticks = 4.92°.
- `:537-566`: samples for inactive joints:
  - `reviewed_start` at 2°/3%;
  - `stationary` at min(.5, tol) (`:547`);
  - `bench_start` at 0.5 (`:565`).
  - A failure raises `STATIONARY_JOINT_DRIFT`.
- `:577` arrival; `:581-583` path corridor.
- `:588-601`: `boundedSettling` (≤1°, drive ≤30%, <800 mA, 7–8 V, <50 °C) and the 3 s no-progress or timeout throw, with the `explainMotionStop` hint at `:598`.
- `:603-610`: the hold timer, which uses `observed_through`.

**`bench-runtime.js`**
- `:94-99`: `checkExpected` allows 0.5 on all joints.
- `:100-120`: `checkEdge`.
  - A step's continuity check is at `:109`, the `max_fresh_units` ceiling at `:110`, and the sweep from the measured raw pose at `:112-118`.
- `:155-162`: the stationary check during recovery is 0.5.
- `:177-210`: `benchGroupBounds`.
  - The tick-floored `drift` is used only for the calibrated-range check (`:182-185`).
  - The `fresh` start box is ±0.5 unit and is not floored (`:186`). The active margin is max(5 units, 1 tick).

**`bench-geometry.js`**: `:172-188` active start interval q±0.5 unit plus a 5-unit margin, inactive drift tracking + 0.5 unit; `:190` model limits; `:203-204` chord bound; `:264` the 10 mm ordinary clearance.

**`bench-planner.js`**: `:9` tracking 0.5°; `:84-98` corridor drift 0.5; `:101-122` `expected_raw` is exactly the previous target, ceiling 3 units (lift-away: 1); `:227-249` replay requires exact continuity.

**`pages-arm.js`**
- `:83-98`, `:229-231`: open-pose drift and holding goal, both 0.5.
- `:415-417`: `stopFollowers`.
- `:845`: the preview seeds `expected` from `arm.initial`. `:850-852` chains `checkEdge(expected, targets)` and then sets `expected` to the targets.
- `:992-1005`: `verifyFollowers`, with `verifyStartingPose` at `:998`.
- `:1278`: the deploy seed.
- `:1302-1303`: move, then chain `expected` to the targets.
- `:1418`: rest preview snapping at 0.5.
- `:1431-1466`: return-rest. Checks at `:1450` and `:1456`, `moveTo` with tolerance 0.5 at `:1459`, `expected` chain at `:1460`, `atRest` at `:1465`.
- `:1508-1525`: the `telemetry` scan, which runs only when not `busy`.

**Other files**
- `open-pose.js:24, 48-57, 75-76, 84-85, 97-99`, `arm-verification.js:27-28, 173-195, 200`: strict 0.5, out of scope.
- `motor-health.js:8-18` defines `MOTOR_HEALTH`, with `droopUnits: 4` and `gravityJoints`. `:81-104` is `explainMotionStop`.
- `studio.js:571`: the step result line. `:854-884`: the 300 ms telemetry poll.

## 4. Approaches considered

- **A: settled acceptance with a band anchored to the goal (v1).**
  - Direction: right.
  - v1 gaps (C1, H1–H4): closed in §5.
- **A′: propagate the measured pose as the next start.**
  - Breaks planner replay and the match between preview and run.
  - Still needs the band for load shifts on inactive joints.
  - Rejected.
- **B: feed-forward compensation of the goal.**
  - Needs a gravity model, but the URDF bundle has no inertials. The model would drift with voltage and temperature, and compensation plus the I term overshoots.
  - Changes what the goal readback means.
  - Rejected for now.
- **C: tuning and supply only.**
  - Necessary but not sufficient: 2.3° remains at P=32.
  - Becomes Phase 0.
- **D: strict tolerance plus diagnostics.**
  - Kept as the refusal path, extending `explainMotionStop`.
- **YAGNI (reviewer): adopted as the base design.** It means:
  - fix the supply first;
  - measured, polarity-free side evidence;
  - smaller bands from evidence;
  - no drive-direction criterion and no centroid model.
  - v2 adds only what C1 and H2–H4 require: the watchdog, the Stop policy, goal anchoring and the runtime box.
  - **Exit ramp:** if the Phase 0 survey shows the I term brings every joint within 0.5 unit inside 8 s at p95 with the fixed supply, ship only C+D. That means retuning the `boundedSettling` voltage and drive thresholds to the G1 data, with no band.

## 5. Design

### 5.1 Phase 0: evidence gates (before any code)

- **G0, supply.**
  - Rewire with thick leads and a supply rated ≥5 A.
  - Pass: minimum bus voltage ≥7.0 V during a 25° shoulder_lift lift at a 100% cap (min voltage from motor-health).
  - Otherwise stop. It is a wiring problem.
- **G1, droop survey** at P=32 and I=1, after G0.
  - Poses: shoulder_lift −60…+60° in 15° steps, elbow_flex at 5 poses, wrist_flex at 3 poses. For each, approach from both directions.
  - Record per joint: settled lag after 3 s and after 8 s, holding drive, current, voltage, and whether the pre-move lag was ≥3 ticks.
  - Set the bands with these rules:
    - B_j = min(cap_j, ceil₀.₅(1.25 × p95 lag at 3 s)), with caps shoulder_lift 3, elbow_flex 1.5, wrist_flex 1.
    - A joint with p95 below 0.5 gets B = 0.
    - Confirm that the 60% drive ceiling is ≥1.5 × the p95 holding drive.
  - Report the **side-gap metric**: the share of gravity steps whose pre-move lag is under 3 ticks (§5.2).
- **G2, preview refusals.** A new offline script, `scripts/check-droop-band-refusals.cjs`, modelled on `check-bench-feasibility.cjs`.
  - No hardware.
  - Corpus:
    - every example route in `index.html` (6 of them use `shoulder_lift.pos`) and in `codebook.js`;
    - 300 seeded routes in student style (3–6 steps, 1–2 joints per step, offsets of 10–40°) on the calibration in `tests/fixtures/bench-contact-arm-a.json`, starting from its poses;
    - any student programs the human supplies.
  - Run the `compile` chain with and without bands. Report:
    - the share of routes refused;
    - the extra minimum clearance used at the gripper. The estimate is about 18 mm for shoulder 3° plus about 6 mm for elbow 1.5°.
  - Pass: band-induced extra refusals are ≤10% of the routes that pass today.

### 5.2 Definitions

- **Goal register.** `G_j` is the goal register read back for every joint in a new step of `benchPrewrite`, after the torque readback and before the fresh scan (6 × 2-byte reads).
- **Side evidence (measured, polarity-free).**
  - lag_j = fresh_j − G_j, in raw ticks, taken before the write.
  - s_j = sign(lag_j) if all of these hold:
    - j is in `DROOP_BAND_UNITS` with B_j > 0;
    - |lag_j| ≥ 3 ticks;
    - |lag_j| ≤ B_j in ticks, rounded down;
    - the previous complete scan was within ±1 tick of fresh_j (still).
  - Otherwise s_j = 0, and the joint gets **no band** (strict 0.5, exactly as today).
- **Band helper.** `droopBand(joint, G, s, B, scale, calibration)`, the single source of truth, returns:
  - `accept`: hull(G ± floor(0.5/scale), G + s·floor(B/scale)) ∩ [range_min, range_max];
  - `proof`: hull(G ± ceil(0.5/scale), G + s·ceil(B/scale)) ∩ [range_min, range_max].
  - When s=0, both are G ± 0.5 unit.
- **Constants.** In `bench-runtime.js`:
  - `DROOP_BAND_UNITS = {shoulder_lift:3, elbow_flex:1.5}`, finalised by G1.
  - `SETTLE = {lag_min_ticks:3, still_ticks:3, confirm_ms:1500, max_drive_pct:60, max_drive_rise_pct:3, max_current_mA:1000, min_voltage:6.5, warn_voltage:7.0, max_temperature:55, max_settle_ms:8000, watch_rise_pct:10, watch_progress_ticks:3}`.
  - A load-time assertion requires ceil(B/scale) + 10 ticks ≤ pathMargin (56). This leaves ≥0.9° of transient overshoot headroom beyond the settled band on lowering moves.
  - `motor-health.js` reads its per-joint droop hint from `DROOP_BAND_UNITS` when that is defined.

### 5.3 Acceptance rule (`moveTogether`, only with `criteria.gravity_settle`)

- **Who can use it.** Only joints with s_j ≠ 0 can be "settled". The option is rejected with `bench_step`, recovery, or the gripper (a gripper in a grouped step stays strict).
- **Per-sample state** for each active axis: *strict* (|error| ≤ tolerance, as today) or *settled*. Settled means every one of these holds:
  - sign(p − T) = s_j and p ∈ `accept`;
  - fresh feedback (≤500 ms) with status 0;
  - drive ≤ 60%, current < 1000 mA, voltage ≥ 6.5 V, temperature < 55 °C;
  - elapsed time < 8 s.
- **Stillness.** On entering settled, record p_ref. Any sample with |p − p_ref| > 3 ticks resets p_ref and the confirmation timer. A creep driven by the I term therefore keeps waiting, and may become strict.
- **Timer.** One hold timer, reusing `settledSince` and `observed_through` (`:603-610`). It runs while every axis is strict or settled.
  - The required duration is `hold_ms` when all axes are strict, otherwise max(`hold_ms`, `confirm_ms`=1500).
  - Over that window, drive_end − drive_start ≤ 3 points for each settled axis (rising drive with no motion means pushing).
- **3 s no-progress throw (`:596`).** Exempt while the axis is in the settled state. The 8 s cap and the overall timeout still apply.
- **Unchanged.** `boundedSettling` stays as it is, so the tests at `:391-458` keep passing.
- **Result.** Each axis reports `arrival: "within_tolerance" | "settled_under_load"`, plus `settle_error_units`, `side`, `goal_raw`, `drive_pct` and `voltage`. The decision is recorded in `motionTrace`.

### 5.4 Continuity and the runtime proof box (H3, H4, M3)

- **Start check.** In the `checkEdge` closure (`:483-487`) and in `checkPrewrite`, replace `checkExpected(raw, expected)` with a check against `droopBand(...).accept` per joint, using G and s from §5.2. In addition:
  - refuse if |expected_j − G_j| > max(0.5, B_j) ("the holding goal differs from the reviewed pose");
  - refuse for any joint with s=0 whose error exceeds 0.5, exactly as today.
- **Stationary samples during the move** (`:537-566`). For a gravity joint with s≠0, check `reviewed_start`, `stationary` and `bench_start` against its `accept` band around its own G. All other joints stay unchanged.
- **Runtime proof.** `bench.checkEdge(raw, targets, step, {goal:G, side:s})` builds the box per gravity joint as hull(fresh±0.5, `proof`).
  - It passes this box to `geometry.sweep` through a new optional `envelope.start_box_rad = {joint:[lo,hi]}`.
    - For an inactive joint, the box is centred on the box centre, with drift = tracking + half-width.
    - For the active joint, the start interval is the box, plus the end and the 5-unit margin.
  - The same box goes to `benchGroupBounds`, for both the `box[j]` term (`:186-187`) and the range corridor (`:184-185`).
  - Planner callers never pass it, so fingerprints and replay are unchanged.
- **Invariant**, enforced by a property test: for random (G, s, B, fresh, p), every configuration accepted by §5.3 and §5.4 lies inside the box the runtime proof evaluated.
- **Lowering moves.** For the active joint, `accept` around T is inside the swept corridor [min(fresh−0.5, T) − 5u, max(…)+5u]. This holds by the assertion in §5.2.
- **`holdCurrentPose:389`** stays at 0.5. That path writes goal=current, so no droop band applies.

### 5.5 Preview (`pages-arm.js:850-852`) and range limits (M4)

- **Preview box.** Preview does not know s, so it proves each gravity joint over E ± (B_j + 0.5) (rounded up), where E is the chained `expected`.
  - This covers the runtime box for every step except when the fresh read sits at the very edge of the band. The runtime proof is mandatory, so preview is only an early warning for students.
  - A runtime refusal says: "From where the arm actually stopped, the next move could not be re-checked."
- **Range limits.** Preview refuses a gravity step whose active joint moves toward a calibrated limit when the target is within B_j of that limit. Message: "leave room for the arm's normal sag, or use Return to rest".
  - At runtime `accept` is clipped to the range anyway. A measured pose outside the range still raises `ServoRangeError`, as today.

### 5.6 Stop and failure goal policy (H2)

`holdAfterFailure` decides per active joint, in this order:
1. **Looks like an obstruction:** drive ≥ 60%, or drive rose by >10 points with less than 3 ticks of progress, or status≠0. Write goal=measured, as today. This releases the push.
2. **Settled droop:** s≠0, the joint is still (±3 ticks across the last two scans), and p ∈ `accept` around the current goal. **Keep the goal** (it is the proved, reviewed G): skip the write and verify by readback.
3. **Otherwise:** write goal=measured, as today.

Sink bound: after case 1 or case 3, a gravity joint can sink by at most about d ≤ B_j below p. Because p lies inside the step's corridor and B_j + 0.5 < margin, the sink stays inside the swept corridor. Inactive joints keep their goals, as today.

### 5.7 Settle watchdog (C1)

- **Arming.** `BrowserFollower.settleWatch` is armed for each joint accepted as `settled_under_load`. It records {G, s, D_accept, p_accept, T_accept}.
- **Disarming.** On the next write to that joint's goal, torque release, disconnect, or Stop (which applies §5.6).
- **Evaluation.** On every complete scan: during later `moveTogether` calls (inactive joints) and in the `telemetry` scan (`pages-arm.js:1508-1525`, about 300 ms, only when not `busy`).
- **Triggers:**
  - drive > 60%;
  - drive − D_accept > 10 points with |p − p_accept| toward G < 3 ticks;
  - temperature ≥ 55 °C;
  - status ≠ 0;
  - p outside `accept`.
- **Action.** Write goal=measured for that joint, then:
  - verify the readback;
  - call `stopFollowers()` and cancel the replay;
  - add a `motionFailure` with code `SETTLE_WATCH_RELEASED`;
  - message: "Shoulder lift was pushing against something, so it was relaxed where it is."
- **Residual risk.** When the tab is hidden or closed, timers are throttled or stop. The backstops are the servo's own overload protection and the cap, plus close-time torque-off (`pages-serial.js:629-634`).
  - The UI shows "Holding under load" while any watch is armed (human question 6).

### 5.8 Scope and recovery UX (M2)

- **Phase 1 scope:** only the deploy/move path of student routes.
- **Open-pose, range verification and Return to rest stay strict.**
  - Return to rest already fails under droop today; this design does not cause that.
  - Its failure message, and the open-pose holding-goal mismatch (`:229-231`), get one added hint. It tells the student to support the arm, choose **Release torque**, place the arm at rest by hand, then **Hold current pose**. This is the existing recovery path.
- **Phase 2** (separate review) would apply the band to the planner steps used by Return to rest. That needs banded `expected_raw` continuity and a ceiling of `max_fresh_units` + B.

### 5.9 Implementation steps

1. **`bench-runtime.js`.**
   - Add the constants, `droopBand()`, and `checkExpectedBand()`.
   - `checkEdge(raw, targets, step, droop)` forwards the boxes. `benchGroupBounds` accepts a per-joint box.
2. **`bench-geometry.js` `evaluate`.** Support the optional `envelope.start_box_rad` (`:169-188`). The default path stays byte-identical.
3. **`pages-serial.js`.**
   - `benchPrewrite`: read the goal registers and compute G and s.
   - The `checkEdge` closure and the stationary samples use the band.
   - Add the `gravity_settle` criterion, the settled state, the timer and the result fields.
   - Apply the §5.6 policy in `holdAfterFailure`.
   - Add `settleWatch`.
   - `verifyStartingPose` uses max(2°, B_j) for joints with s≠0.
4. **`pages-arm.js`.**
   - `compile` (`:850`): pass `{preview_band: DROOP_BAND_UNITS}`.
   - move (`:1302`): pass `{gravity_settle:true}`.
   - `telemetry`: run `settleWatch.check()` and the release write.
   - Add the recovery hint to the return-rest and open-pose errors.
5. **`motor-health.js` `explainMotionStop`.** Add refusal causes: band exceeded, wrong side or no side evidence, drive ceiling, drive rising without progress, low voltage.
6. **`studio.js:571`.** Show the amber "held X° below target under the arm's weight" line and the "Holding under load" status.

### 5.10 Tests

**Unit tests**
- **`tests/pages-serial.test.cjs`** (simulated bus and clock):
  - 2.3° short, still, drive 35%, s matches → `settled_under_load` after 1500 ms;
  - error > B → refused;
  - s=0 (lag < 3 ticks) → strict refusal;
  - settled sign opposite to s → refused;
  - drive 61% → refused;
  - drive rising 5 points while still → refused;
  - a creep keeps resetting the timer and then reaches strict;
  - 6.4 V → refused;
  - Stop while settled → no goal write and the readback equals G;
  - Stop while blocked at a high drive → goal=measured;
  - an inactive gravity joint drifting inside the band passes; outside the band, or on the wrong side → `STATIONARY_JOINT_DRIFT`;
  - gripper, wrist_roll and shoulder_pan never get a band;
  - `boundedSettling` tests `:391-458` unchanged;
  - the 0.53° test (`:404`) runs without `gravity_settle` and still passes.
- **Watchdog:**
  - drive rising by 11 points without progress → release write, `SETTLE_WATCH_RELEASED`, replay cancelled;
  - a creep toward G with rising drive → no trigger;
  - disarmed after the next write.
- **`tests/bench-runtime.test.cjs`:**
  - `droopBand` property test (accept ⊆ proof ⊆ calibrated range, floor/ceil rounding);
  - property test: accepted configuration ⊆ runtime proof box, for single-joint sweeps and multi-joint `benchGroupBounds`;
  - the band is forwarded from the `checkEdge` closure;
  - clearance with a box ≤ clearance without one;
  - planner fingerprints and replay are unchanged;
  - the range-limit preview is refused.
- **Route start:** torque on, arm drooped by 2° below G → G read back, the first step proceeds. With |E − G| > B → refused.
- **Pinning tests:** `tests/open-pose.test.cjs:49` and `tests/arm-verification.test.cjs:19,97` assert that no `gravity_settle` or droop option is passed.

**Hardware** (fixed supply, P=32, I=1). Each case passes only if every listed check holds:

| Case | Setup | Must hold |
|---|---|---|
| H-1 | 25° shoulder_lift lift | `settled_under_load` within 4 s; error ≤ B; next step runs |
| H-2 | Same lift, 30% cap | Refused within 4 s, with "output cap"; goal=measured |
| H-3 | Lift into a foam block, below the cap, held for 30 s | Refused, or watchdog release ≤2 s after the trigger; drive never >60% for >1 s; temperature rise <5 °C |
| H-4 | Stop while settled | Goal readback = G; position change ≤2 ticks over 5 s |
| H-5 | 20° shoulder lower | Settles past T by ≤ B; no path or range error |
| H-6 | Route start with torque on and the arm drooped | First step proceeds |
| H-7 | Elbow-only move while the shoulder holds | The shoulder's load shift stays inside its band, or the run is refused with that joint named |

Record traces in `docs/reviews/`.

### 5.11 Student wording

- Amber result: `Step 3 · Shoulder lift · measured 22.7°, target 25.0° — held 2.3° below target under the arm's weight.`
- Refusal: `Shoulder lift stopped 3.6° short, more than its normal 3° sag. Check nothing is blocking it and the power leads are firm (lowest 6.4 V), then preview again.`
- Watchdog release: `Shoulder lift was pushing against something, so it was relaxed where it is. Clear the obstacle, then Return to rest.`

## 6. Questions for the human

1. **Phase 0.** Do you approve Phase 0 as a hard prerequisite (G0 rewiring, G1 survey, G2 script) before any code? Who runs the hardware survey?
2. **Bands and drive ceiling.** Do you accept the band rule (1.25 × p95, caps 3 / 1.5 / 1) and the 60% drive ceiling? Or should P below 32 refuse settled acceptance?
3. **Refusal threshold.** Is a ≤10% extra preview refusal rate the right G2 threshold?
4. **Voltage.** Should the hard floor be 6.5 V with a warning at 7.0 V? Should runs below 7.0 V be blocked until the supply is fixed?
5. **Phase 1b fallback.** If G1 shows more than 20% of gravity steps lack pre-move side evidence (for example, lifting from a supported rest), approve the phase-1b geometric fallback? It is specified as a mean of the distal joint-frame origins and the tool point, with a moment-arm deadband of 25 mm evaluated at T and T±B, mapped to raw through `rawPose`. It applies only when it agrees with any measured lag; otherwise the joint stays strict.
6. **Hidden or closed tab.** Is the residual risk with an armed watchdog acceptable? Or should hiding or unloading the page release settled joints to their measured pose? Such a release sinks at most B, inside the proof.
7. **Return to rest.** Should the band for Return to rest (Phase 2) be pulled into Phase 1?
