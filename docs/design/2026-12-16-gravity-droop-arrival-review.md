# Review · Gravity droop and arrival acceptance (draft v1)

Fresh-context design review, 2026-12-16, checked against the code on `feat/motor-health`. **Verdict: REJECT in current form — approach A is the right direction, but C1, H1, H2, H3/H4 must be fixed in the doc before implementation.**

Units: arm joints in degrees; `TICK_DEGREES = 360/4095`, runtime `pathMargin = floor(5/scale) = 56 ticks = 4.92°`.

## Critical

**C1. Accepting "settled under load" removes the only mechanism that stops a blocked lift from pushing.** Today a miss fails and `holdAfterFailure` rewrites the goal to the measured pose (pages-serial.js:443-460; tests/pages-serial.test.cjs:446). Under A the goal stays at the unreached target; with I=1 the integral winds up toward the cap. None of the proposed mitigations separates droop from obstruction: "drive ≤ cap−5" is 95% at the new 100% caps (holding drive measured ~35%); drive direction always agrees with error in a position loop; the bench proof models only the table plane, not hands/objects. A lift into a hand within B_j is accepted and keeps pushing after the route ends.
Fix: require "drive not rising" over the hold window (e.g. ≤ 1%/100 ms); an evidence-based absolute drive ceiling (e.g. ≤ 60% or ≤ 1.5× expected P·error); a post-acceptance watchdog between steps and after the route that releases to the measured pose if drive climbs; a hardware test lifting into a soft obstruction below the cap for 30 s.

## High

**H1. The geometric gravity-side model is the only discriminator for lowering moves and is under-specified** (unweighted link centroid, URDF has no inertials, unspecified near-vertical deadband/hysteresis, load-bit polarity unknown). Fix: measured, polarity-free side evidence — record the holding lag sign (or load bit when drive ≥ ~10%) before the move and require the settled sign to match; fall back to strict when absent or disagreeing; specify deadband in moment-arm mm with hysteresis; unit-test folded, horizontal, near-vertical, over-the-top poses with inverted directions.

**H2. Stop/holdAfterFailure make a drooped joint sink further, outside any proof.** Goal = measured (pages-serial.js:455-456) on a joint lagging d settles ~2d below the old goal (up to ~8°) toward the table. Fix: for still gravity joints on the gravity side within B_j keep the existing proved goal on Stop; test the goal written on Stop for a drooped joint.

**H3. "expected = servo goal" is false at route start.** Preview/deploy seed expected from `arm.initial` (pages-arm.js:845, :1279); if already holding, `holdCurrentPose` returns early (pages-serial.js:361) so the goal register stays at G while measured is G−d. Fix: anchor the band to the goal register read back in `benchPrewrite`; refuse if expected differs from it by more than B_j; test route start with torque on and arm drooped.

**H4. "Inside the proved box by construction" holds for the preview proof only.** The runtime `checkEdge` closure (pages-serial.js:483-487) is not covered, and its box is centred on the fresh measured pose. Fix: pass the goal into `checkEdge` and build each gravity joint's box as hull(fresh±0.5, G±0.5, G+side·B_j); property-test that every runtime-accepted configuration is inside the runtime proof box.

**H5. Preview cost is unquantified.** Widening by 4°/4°/2° adds roughly 40+ mm of required clearance at the gripper (estimate) on top of the 10 mm minimum (bench-geometry.js:264), and hits calibrated-range corridors (bench-runtime.js:184-185, bench-planner.js:95, bench-geometry.js:190). Bands lack evidence (elbow droop measured 0.5–1.1°, no wrist data). Fix: size bands from measurements (e.g. shoulder 3, elbow 1.5, wrist 1) and report the refusal rate on existing student example routes first.

## Medium

- **M1.** Unspecified: "still ±3 ticks" window semantics; relation to the existing hold_ms timer (pages-serial.js:603-610); exemption from the 3 s no-progress throw (:596); side=0 joints; removing `boundedSettling` breaks tests/pages-serial.test.cjs:391; gripper in grouped steps.
- **M2.** Phase 1 strands students: Return to rest (pages-arm.js:1451, :1457, :1460, atRest :1466) and the open-pose holding-goal check (:229-231) stay strict and fail under the same droop. State UX and a recovery path.
- **M3.** `max(B)+0.5 < 5` only bounds the active joint vs the corridor, leaves ~0.4° for overshoot on lowering moves, and says nothing about inactive joints or spatial clearance. Restate as "every accepted configuration ⊆ proof box"; ceil ticks for proofs, floor for acceptance.
- **M4.** Lowering near range_min can settle past the calibrated limit → `ServoRangeError` mid-route (pages-serial.js:315-318). Refuse at preview when target + side·B_j is out of range.
- **M5.** Test gaps: gravitySide units; runtime band forwarding; route-start anchor; Stop goal; drive rising while settled; multi-joint `benchGroupBounds` with band; range-limit preview; hardware cases with numeric pass/fail.

## Low

- **L1.** Drifted line refs: hold logic :603-610; 0.53° test :404; compile chain pages-arm :848-852; rest return :1445-1461, atRest :1466; move :1303, expected chain :1304.
- **L2.** bench-runtime.js:182-187: the ±0.5 `fresh` box is not tick-floored; floored `drift` is only for the range check.
- **L3.** Missed call sites: `checkEdge` closure (pages-serial.js:483-487) and `holdCurrentPose`/`benchPrewrite` (:499-500); `holdCurrentPose:389` must stay at 0.5.

## Simpler alternative (YAGNI)

Fix the supply first (~1 Ω wiring inferred), then use measured, polarity-free side evidence instead of the centroid model, smaller evidence-based bands, and drop the drive-direction criterion.
