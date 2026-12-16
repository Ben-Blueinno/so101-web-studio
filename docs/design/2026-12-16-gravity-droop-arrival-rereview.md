# Re-review · Gravity droop and arrival acceptance (draft v2)

Fresh-context re-review, 2026-12-16, against HEAD 277bed4. **Verdict: APPROVE WITH CHANGES — Phase 0 (G0–G2) may start now; Phase 1 code stays blocked until H-A to H-D are fixed in the doc.**

## High

- **H-A · G and s are not available where they are first needed.** The doc reads G and s in `benchPrewrite` (pages-serial.js:500). Three checks run earlier and compare against `expected`: pages-arm.js:1297 `verifyFollowers` → :998 `verifyStartingPose` (2°, call site missing from §3); pages-serial.js:492 `verifyStartingPose` (2°); pages-serial.js:497 `checkEdge` → `checkExpected` (0.5). Example: after step 1 is accepted 2.3° short, step 2 throws at :998 before `moveTogether` starts. The torque-off start path (:362/:384) also reads a stale G.
  Fix: read the goal register and a two-scan stillness sample at the top of `moveTogether`, before :492, and do the same in `verifyFollowers` (or skip its 2° check for banded joints). Name every consumer. Test "step 2 after settled_under_load proceeds".
- **H-B · Stop and failure disarm the watchdog but leave the goal.** Idle Stop (pages-arm.js:1499-1506 → :415-417) only sets flags. `holdAfterFailure` runs only from the `moveTogether` catch (pages-serial.js:623) and only for active joints. A kept goal G therefore keeps pushing with nothing watching. Steady push against a hand within B looks like droop.
  Fix: only a goal write, torque release or disconnect disarms. Specify what idle Stop does for each armed joint and test it.
- **H-C · Release-to-measured can sink outside every proof.** From G+s·B, writing goal=p adds up to another P-only lag (3.0° at P=32 measured), so the joint can end near G+s·2B ≈ 6°. The §5.6 bound 2B+0.5 = 6.5° exceeds pathMargin 4.92° (pages-serial.js:507). Inactive joints have no margin. An idle telemetry release has no proof in force. The outside-band trigger releases exactly when sag is worst.
  Fix: measure release sink in G1 and add a hardware case. Either prove G+s·(B+d_release) in the runtime box for every releasable joint, or stop and alert instead of releasing toward the table. Correct §5.6 and Q6.
- **H-D · The watchdog is blind in the fault case and the claimed backstops don't exist.** `positions()` throws on status≠0 without `allowFaults` (pages-serial.js:200), so telemetry (pages-arm.js:1517-1521) never gets a complete scan when overload is reported. Caps are now 100%. Overload-protection registers are neither read nor verified (pages-serial.js:7-8). Hidden-tab throttling can slow timers to about once a minute; unload behaviour of `close()` (:631-637) is unshown.
  Fix: use `allowFaults:true` and evaluate partial scans while a watch is armed. G0 records the STS overload-protection settings before they are cited. Restate the residual risk in Q6.

## Medium

- **M-1** Stillness rejects the measured integral creep (~3.5 ticks/s). Constants disagree: ±1 in §5.2, 3 in the §5.2 constants, ±3 in §5.6. Reset only on motion away from T; G1 records creep rate.
- **M-2** Drive checks use single noisy samples with undefined baselines. Use medians over N samples, define baselines, re-baseline at each arrival, and suspend the rise trigger on inactive joints while another joint moves.
- **M-3** §5.6 is not gated on `gravity_settle`, so it would change Return to rest, open-pose and verification. tests/pages-serial.test.cjs:435-447 asserts goal=measured.
- **M-4** Joints with s≠0 that were never accepted are never armed (inactive banded joints, drooped route start). Arm every s≠0 joint at the end of each step.
- **M-5** The 60% ceiling is meaningless when the active cap is below 60%. Also require drive < active_cap − capMarginPercent (motor-health.js:14).
- **M-6** Gates lack fail actions: G1 ceiling vs 1.5× p95 drive, p95 above caps, G2 >10%, H-3 plateau under obstruction. The exit ramp has no concrete boundedSettling values. G2 under-counts runtime refusals by up to B. Add a pass/fail → action table per gate.
- **M-7** H-3's pass rule is vacuous. Require refusal or release within 30 s. Add steady-drive obstruction, release sink and idle Stop while armed.
- **M-8** Torque-off route start: torque-on sag makes s=0 and the start is strictly refused. Specify settle-and-rescan or document it as a gap.

## Low

- **L-a** State what "p ∈ accept" is anchored to (T for active, G for inactive joints).
- **L-b** The telemetry release write must run inside the `scan` promise (pages-arm.js:1553).
- **L-c** Wrist band: 0 in §0, capped at 1 in §5.1. Single-joint `benchRawCorridorAllows` (bench-runtime.js:106) is not mentioned.
- **L-d** `close()` line ref is :631-637.

## v1 findings status

| v1 ID | Status |
|---|---|
| C1 | Partially resolved (H-B, H-D, M-4, M-6) |
| H1 | Resolved |
| H2 | Partially resolved (H-C) |
| H3 | Partially resolved (H-A) |
| H4 | Resolved in design; release envelope not covered (H-C) |
| H5 | Resolved; gate-failure actions missing (M-6) |
| M1 | Mostly resolved (M-1) |
| M2 | Resolved except §5.6 gating (M-3) |
| M3 | Resolved for acceptance, not release (H-C) |
| M4 | Resolved |
| M5 | Partially resolved (M-7) |
| L1–L3 | Resolved except pages-arm.js:1297 (H-A) |
