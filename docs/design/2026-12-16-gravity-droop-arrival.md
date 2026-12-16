# Gravity droop and arrival acceptance

Status: draft v1 · **rejected in fresh-context review** (see [review](2026-12-16-gravity-droop-arrival-review.md)); revise before implementing · Branch: `feat/motor-health` · Date: 2026-12-16 · Scope: design only

## 1. Context and measured evidence

The SO-101 follower uses Feetech STS3215 7.4 V servos in position mode. When a joint carries the arm's weight, the
servo settles short of its goal. The steady-state error is roughly the gravity torque divided by the P gain. Measured today:

| Joint / setting | Result |
|---|---|
| shoulder_lift, 25° step, P=32, I=1, 100% cap | Within 3.0° after 0.25 s. The I term then crept to 2.3° by 2.5 s. Drive about 35%, joint current 0.4–0.5 A, bus voltage sagging from 7.4 V to 6.2–6.8 V (thin supply wiring) |
| same, P=24 | about 6° short |
| same, 30% torque cap | stalled 11.6° short, drive pinned at exactly the cap |

The error does not build up from step to step. It is a lag behind the current goal, set by the current load.
A run of small steps therefore lags each goal by about the same amount (d). Lifting moves stop short of the goal.
Lowering moves settle past the goal, on the gravity side.

Arrival is currently declared only when every active joint is within `tolerance` (0.5 unit) for 500 ms.
The default `boundedSettling` exception requires error ≤1°, drive ≤30% and voltage 7–8 V. Real droop exceeds all three.
Every gravity-loaded student route therefore ends with "did not reach the target", and students see the route stop "for safety".

## 2. Goals and non-goals

Goals
- Student routes complete when a gravity-loaded joint has visibly settled under load within a bounded droop.
- Every write is still proved from the measured pose. The settled pose must lie inside the corridor proved for that step.
- When acceptance is refused, the message names the cause: blocked, torque cap, low voltage, or droop too large.

Non-goals
- Weakening collision or clearance proofs, path-corridor checks, the 5-unit path margin, stop, fault or feedback-gap checks.
  Proof uncertainty may only *grow* to cover droop.
- Changing open-pose, rest-return or range-verification semantics in phase 1. These are precision procedures (§6).
- Changing default P/I/torque caps. That is a separate tuning decision (approach C).
- Releasing to `main`.

## 3. Current behaviour map

**Arrival and settling** (`pages-serial.js`)
- `:466-470`: default `tolerance` is 0.5 unit. Allowed range is [0.1, 5]. `hold_ms` must be ≥500.
- `:503-507`: per-axis tolerance in ticks, and `pathMargin = max(1 tick, 5 units)`.
- `:577`: arrival requires every axis within its tolerance. `:601-608`: arrival must hold for `hold_ms` of observed feedback.
- `:581-583`: path corridor `[min(before,target)−margin, max(...)+margin]`.
- `:588-599`: `boundedSettling` (≤1°, drive ≤30%, <800 mA, 7–8 V, <50 °C, not gripper, <8 s). Otherwise the move fails after 3 s without progress.
- `:266-269`: `atRest` tolerance is max(0.5 unit, 1 tick).

**Continuity: "the next step starts at the previous target"**
- `pages-serial.js:324-329`: `verifyStartingPose` allows 2° (gripper 3%) between the measured pose and `expected`.
- `pages-serial.js:493-496`: start pose vs `stationary_raw`/target, within `tolerance`.
- `pages-serial.js:537-566`: per-sample checks on inactive joints:
  - `reviewed_start` (2°/3%) against `expected`;
  - `stationary` with `min(.5, tolerance)` against `stationary_raw ?? expected`;
  - `bench_start` (0.5) against the fresh pre-write read.
  - A failure raises `STATIONARY_JOINT_DRIFT`.
- `bench-runtime.js:94-99`: `checkExpected` allows 0.5 unit on all six joints. It runs inside `checkEdge` before every write (`pages-serial.js:485`).
- `bench-runtime.js:107-110`: a planner step also requires `checkExpected(raw, step.expected_raw)` and `|to−raw| ≤ max_fresh_units`.
- `bench-runtime.js:155-162`: in recovery, stationary joints must stay within 0.5 of both start and `expected_raw`.
- `bench-planner.js:120-121`: a step's `expected_raw` is exactly the previous step's target.
  - `:227-243`: replay requires `benchSameRaw` continuity.
  - `:105-106,126`: a step is at most 2.5 units, ceiling 3 (lift-away: 0.5 and 1).
- `pages-arm.js:846-851`: route preview chains `checkEdge(expected, targets)`, then `Object.assign(expected, targets)`.
  - `:1276,1295-1301`: the deploy/move path calls `verifyFollowers` (2°), then `moveTogether` with default criteria, then chains `expected` to the targets.
  - `:1442-1458`: rest return checks 0.5 before each step, calls `moveTo(..., {tolerance:.5, stationary_raw})`, then sets `expected[joint]=raw_target`.
  - `:1463`: final `atRest` check.
- `pages-arm.js:83-98, 229-231`: open-pose drift before hold and the holding-goal match, both 0.5.
- `open-pose.js:24` criteria `tolerance:.5`.
  - `:48-57`: `requireExpected` is 0.5, plus the step ceiling.
  - `:75-76`: `moveTogether` with tolerance 0.5.
  - `:84-85`: the reached pose must be within 0.5 of the target.
  - `:97-99`: final midpoint band check.
- `arm-verification.js:27-28`: default tolerance 0.5.
  - `:173-187`: start error ≤ tolerance and step continuity.
  - `:191-195`: `moveTogether` and post-check errors ≤ tolerance.
  - `:200`: `previousTargets` is set to the target.

**Proofs that depend on the 0.5-unit drift bound**
- `bench-geometry.js:172-188`, `sweep`/`recoverySweep`:
  - The active joint's start interval is `q±0.5 unit`, plus a 5-unit margin.
  - Each inactive joint gets `tracking_rad + 0.5 unit`.
  - The lever-arm chord bound (`:203-204`) turns this into clearance uncertainty.
- `bench-runtime.js:177-188`, `benchGroupBounds`: the fresh-start box is ±0.5 tick-floored, inactive drift is 0.5, and active joints get a 5-unit margin.
- `bench-planner.js:84-98`, `benchRawCorridorAllows`: raw calibration corridor with a 0.5 drift and a 5-unit margin.
- `bench-planner.js:9`: `tracking_rad` is 0.5° per joint. It covers model and encoder error, not servo lag.

**Key observation.** `checkEdge(this.current, …)` (`pages-serial.js:497`) already re-runs the sweep or group proof from the
*measured* pose before each write. What blocks a drooped arm is the continuity gates: `checkExpected` at 0.5 and the stationary 0.5 samples.
The sweep proofs themselves do not block it. They only assume that inactive joints and the fresh start stay within 0.5 unit of the proved pose.

## 4. Candidate approaches

### A. Gravity-aware settled acceptance with a droop band anchored to the goal (recommended)
Add a per-joint droop band `B_j` for gravity-loaded joints. Proposed values: shoulder_lift 4, elbow_flex 4, wrist_flex 2 units; all others 0.
Each `B_j` must be less than the 5-unit path margin, so a settled pose on the "past the goal" side stays inside the proved corridor.
- **Acceptance (per active joint, after the strict path fails):** every condition must hold continuously for `hold_ms` of observed feedback:
  - position still (±3 ticks);
  - |error| ≤ B_j;
  - the error points to the gravity side of the goal (kinematic sign);
  - drive direction pushes toward the goal;
  - drive ≤ (active cap − 5 points);
  - status 0, fresh feedback, voltage ≥6.0 V, temperature <55 °C, current <1000 mA;
  - not gripper, not recovery, settle window <8 s.
- **Continuity:** keep the reviewed chain `expected = previous targets`. This is the servo goal, which preview proved. Replace the 0.5 gates
  with an asymmetric band on gravity joints only: `actual ∈ hull(goal ± 0.5, goal + side·B_j)`. Inactive gravity joints whose load
  shifts while other joints move are judged by the same band against their live goal.
- **Proofs:** widen, never narrow, the uncertainty for gravity joints:
  - the start interval becomes `q ± max(0.5, B_j)`;
  - inactive drift becomes `tracking + max(0.5, B_j)`;
  - the group box grows the same way.
  - Proofs use a symmetric band, so they do not depend on the gravity-sign model. Runtime still re-proves from the measured pose (existing behaviour).
- Safety: the settled pose is inside the proved box by construction. Clearance proofs become *more* conservative.
  Residual risk: an obstruction that stops a lifting joint looks like droop. Mitigations:
  - the B_j cap;
  - the drive-below-cap rule;
  - the torque cap stays the force limiter;
  - the bench proof already excludes table contact within the box.
  The current strict rule is not a reliable contact detector either.
- Cost: routes that pass close to the table may now be refused at preview, because the box is larger. Planner paths are unchanged in phase 1 (the band is opt-in).
- UX: success reads "held 2.3° below target under the arm's weight". Every failure names its cause.

### A'. Settled acceptance plus propagation of the measured pose
Same acceptance as A, but the measured pose becomes the next step's `expected`. Each later step is then proved only from where the arm actually stopped.
- Pros: the continuity gates stay at 0.5 relative to the measured anchor.
- Cons:
  - The reviewed preview no longer describes the executed chain, so runtime proofs can fail where preview passed (a UX regression).
  - Planner continuity (`benchReplay`, `expected_raw`) breaks. Open-pose and rest-return would need per-step replanning plus a new review token.
  - Load shifts on inactive gravity joints still break the 0.5 stationary gate, so the band is needed anyway.
- Rejected as primary. It is useful for planner paths in phase 2.

### B. Feed-forward or overshoot compensation of the goal
Command `target + side·d̂(pose)`, where d̂ is the droop predicted from a gravity model and P, and keep strict arrival.
- Pros: the arm actually reaches the reviewed target. The tolerance stays at 0.5.
- Cons:
  - The URDF bundle has no inertials (`so101-tabletop-model.js`), so a per-arm calibration is needed. d̂ also varies with voltage (6.2–7.4 V), temperature and I-term state.
  - If the arm is supported or the load changes, it settles up to d̂ beyond the target. The proof must cover the compensated goal.
  - The goal readback check (`pages-serial.js:528-530`) and the reported targets change meaning. The I term plus compensation overshoots.
  - Still needs A as a fallback.
- Phase 3 at most.

### C. Tuning only (raise P/I, fix supply) with better diagnostics
- Pros: no proof changes, and the arm is genuinely more accurate.
- Cons:
  - P=32 still leaves 2.3° after 2.5 s. Higher P raises oscillation, heat and current.
  - The voltage sag (torque ∝ V) comes from wiring and cannot be fixed in software.
  - It cannot guarantee 0.5° under load on student hardware.
- Do it anyway as a complement: supply guidance and a documented P/I recommendation.

### D. Keep the strict tolerance and make the failure diagnostic
- Pros: zero proof risk, small change.
- Cons: routes still stop, and students cannot act on the message.
- Ship as part of A: the refusal paths of A *are* D.

| | Routes complete | Proof change | Contact ambiguity | Effort |
|---|---|---|---|---|
| A | yes | widen only | bounded by B_j and cap | medium |
| A' | yes | re-prove per step and replan | same | high |
| B | yes | must cover compensated goal | overshoot risk | high |
| C | partly | none | none | low |
| D | no | none | none | low |

## 5. Recommendation: A (with D's diagnostics and C's supply guidance), student routes only

### Constants (in `bench-runtime.js`, shared by the controller and the proofs)
```js
const BENCH_GRAVITY_BAND_UNITS = Object.freeze({shoulder_lift: 4, elbow_flex: 4, wrist_flex: 2}); // < 5-unit path margin
const GRAVITY_SETTLE = Object.freeze({still_ticks: 3, cap_margin_pct: 5, max_current_mA: 1000,
  min_voltage: 6.0, warn_voltage: 6.8, max_temperature: 55, max_settle_ms: 8000});
```
The invariant `max(B_j) + 0.5 < 5`, which keeps the settled pose inside the margin, is asserted at load time and by a test.

### Steps
1. **`bench-geometry.js` sweep / recoverySweep (`:172-188`).** Accept an optional `envelope.start_drift_units` map that replaces the
   0.5-unit start and inactive drift per joint. Planner callers never pass it, so fingerprints and replays are unchanged.
2. **`bench-runtime.js`.**
   - `checkExpected(actual, expected, band)` applies the asymmetric band per joint when `band` is given, otherwise 0.5.
   - `checkEdge(raw, targets, step, {gravity_band})` forwards the band to the sweep envelope and to `benchGroupBounds`. In `benchGroupBounds`, drift and the fresh box become `max(.5, B_j)`.
   - Add `gravitySide(raw, joint)`: a finite difference of the height of the distal link-point centroid via `geometry.linkPoint`. It returns −1, 0 or +1, with 0 near vertical, where no band applies.
   - `benchRawCorridorAllows` takes an optional drift map.
3. **`pages-serial.js` `moveTogether`.** Add criterion `gravity_settle: true`. It is rejected together with `bench_step`, recovery or gripper.
   - `verifyStartingPose` and the `reviewed_start`/`stationary`/`bench_start` samples use the band per gravity joint, anchored to the goal (`expected`).
   - Add `settledUnderLoad(axis, feedback, history)` next to `boundedSettling`, with the §4A conditions. Read the active cap from the motor config already read by `checkConfig` (expose `live.motors`).
   - The hold timer accepts "strict OR settled", using the same observed-through window.
   - Return `arrival: "within_tolerance" | "settled_under_load"`, `settle_error`, `side`, `drive_pct`, `voltage`. Record the decision in `motionTrace`.
   - Keep `boundedSettling` for non-gravity joints.
4. **Refusal diagnostics (D).** Replace the generic "did not reach" with the first failing criterion, e.g.
   `"Shoulder lift stopped 11.6° short with drive at its 30% torque limit."` / `"…6.1° short, more than the 4° allowed sag."` /
   `"…bus voltage 5.8 V."` / `"…stopped on the wrong side of its target — something may be pushing it."`
   Keep the existing `driveFailureDetails` suffix.
5. **`pages-arm.js`.**
   - compile (`:846-851`): call `checkEdge(expected, targets, undefined, {gravity_band: BENCH_GRAVITY_BAND_UNITS})`. A refusal says
     "too close to the table once the arm's normal sag is allowed for".
   - move (`:1300`): pass `{gravity_settle: true, bench_config}`. `verifyFollowers` (`:990-1003`) gets the band.
   - The `expected` chain stays goal-anchored (`:1301`).
6. **`studio.js:570`.** Show the result wording below. Show the low-voltage warning (<6.8 V) in the step log.
7. **Leave strict:** open-pose, rest-return and arm-verification never pass `gravity_settle` or `gravity_band`. Add tests that pin this.
8. **Hardware acceptance.**
   - Repeat the 25° shoulder_lift step and a 3-step lift/lower route at P=32/I=1 and at P=24.
   - Repeat with a 30% cap and with the shoulder blocked by hand (a refusal is expected).
   - Repeat with thicker supply wiring.
   - Record the traces in `docs/reviews/`.

### Tests
- `tests/pages-serial.test.cjs` (simulated bus and clock), new tests:
  - 2.3° short, still, drive 35%/cap 100%, correct side → resolves with `settled_under_load`;
  - 4.5° > B_j → refusal naming the band;
  - drive pinned at cap → refusal naming the torque limit;
  - wrong side, or drive direction pointing away from the goal → refusal;
  - still creeping → waits, then accepts strict or settled;
  - voltage 5.9 V → refusal;
  - stale or faulted feedback, and Stop during the settle → existing behaviour;
  - gripper, wrist_roll and shoulder_pan never get a band;
  - an inactive gravity joint shifting inside its band passes; outside the band or on the wrong side → `STATIONARY_JOINT_DRIFT`.
- Revise `:403` ("never accepts a persistent 0.53°") so it targets a non-gravity joint or runs without `gravity_settle`. Keep `:390-458` unchanged otherwise.
- `tests/bench-runtime.test.cjs`:
  - a group or sweep proof with a band is at least as conservative (its clearance is ≤ the clearance without a band);
  - a route that clears only without the band is refused at preview;
  - `checkExpected` with a band accepts 2.3° on the gravity side and refuses it on the other side;
  - planner fingerprints are unchanged.
- `tests/open-pose.test.cjs:49`, `tests/arm-verification.test.cjs:19,97`: also assert that no gravity option is passed.
- Route deploy test (pages-arm harness or `fake-bench-port`): step 1 settles short, step 2 runs from the drooped pose and completes. The final result reports `settled_under_load`.

### Student wording
- Success: `Step 3 · Shoulder lift · measured 22.7°, target 25.0° — held 2.3° below target under the arm's weight (allowed up to 4°).`
- Refusal: `Shoulder lift stopped 6.1° short — more than the arm normally sags. Check that nothing is blocking it and that the power supply is firmly connected (lowest voltage 6.2 V), then preview again.`
- Preview refusal: `Step 4 passes too close to the table once normal arm sag is allowed for. Raise the arm earlier in your route.`

## 6. Open questions for the human

1. **Band values.** Are 4/4/2 units right? They come from one arm at P=32. Should the band scale with the live P (droop ∝ 1/P)? Or should P below a floor refuse to run?
2. **Bigger proof box.** A symmetric widening refuses more near-table routes. Is that acceptable, or do you want an asymmetric proof that depends on the gravity-sign model?
3. **Phase 2.** Should rest-return and open-pose get the band? It needs A' replanning or banded `expected_raw` continuity, plus a decision on how the open-pose midpoint band (`open-pose.js:97-99`) treats a drooped shoulder.
4. **Range verification.** Keep the strict 0.5 as a motor-accuracy test, or give it the band too?
5. **Hardware checks.** Confirm the polarity of the drive-direction bit (load bit 10) per joint on hardware before it is used as a contact discriminator.
6. **Power thresholds.** Is a 6.0 V hard floor and 6.8 V warning acceptable? Is 1000 mA right as the settle current ceiling? Should low voltage block runs until the supply wiring is fixed?
7. **UI state.** Should a settled-under-load step show as success (green) or as a warning (amber) in the Studio UI?
8. **Tuning.** Should default P/I or caps change separately (approach C), and who owns that decision?
