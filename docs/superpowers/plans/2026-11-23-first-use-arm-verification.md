# First-use Arm Verification Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task.

**Goal:** Provide a USB-only per-arm first-use workflow with guided existing calibration and automatic measured movement checks.

**Architecture:** Add a pure plan/settings/report module and bounded runner, then integrate it with the existing USB owner and Calibration cards. Test runner owns sequencing and rest checks; UI previews, warns and reports without bypassing backend gates.

**Tech Stack:** Existing vanilla JavaScript, Three.js viewer, Web Serial, Node test runner, existing Python exports.

## Global Constraints

- User approved spec `docs/superpowers/specs/2026-11-23-first-use-arm-verification-design.md` on November 23, 2026.
- Development only; no main/public release. Preserve all existing user files, calibration and rest.
- Default accuracy 0.5 degrees / gripper percentage points, hold500ms. Never relax accuracy to pass.
- No automatic gain increases, mechanical stop finding or blind motor-driven calibration.
- LeRobot calibration remains guided manual midpoint/range capture; wrist roll full encoder.
- Run one physical arm/joint at a time, verify whole-arm rest before next excursion/joint.
- Single route confirmation, visible warning before each physical step, Stop at all times.
- Failed target/rest/fault/USB loss stops sequence without automatic retry or torque release.
- Settings/reports tied to calibration, gains/caps, rest, directions and explicit profile identity.

### Task 1: Pure verification planner and runner

**Files:** Create `arm-verification.js`, `tests/arm-verification.test.cjs`.

**Interfaces:** globals `defaultVerificationSettings(configuration)`, `validateVerificationSettings(input, configuration)`, `verificationFingerprint(configuration, profileId)`, `buildVerificationPlan(configuration, settings)`, `runVerificationPlan({arm, configuration, settings, plan, stopped, onWarning, onProgress, delay, now})`.
Configuration is existing validated arm config: six calibration/motors, optional directions, required rest_raw.
Settings schema1: `joints` unique selected joint names; `limits` per-selected-joint [lower,upper] converted physical units; `amplitude` default3; `tolerance` default0.5; `hold_ms` default500; `step_size` default3; `endpoint_inset` default0.5. Default limits are small +/-3 from saved rest clipped inside calibrated limits, not implicit full sweeps. Values finite and bounded: tolerance0.1..5, hold500..5000, amplitude0.1..10, step_size0.1..5, inset0..10; errors for empty selection, incomplete rest/configuration, non-integer hold, reversed/out-of-calibration limits or rest outside working limits. Initially users define larger limits explicitly.
Plan has `settings`, `steps` (joint, raw target, converted target, phase excursion/return, excursion id), total count, limits. Per selected joint: small checks first, then midpoint-to-endpoint and inset endpoint in each direction, deduplicated; split each path/return into step_size bounded increments, returning exactly to saved rest after every excursion. Max2048 steps. Working limits are test limits only; do not silently change robot calibration or normal route limits.
Runner consumes raw steps and arm's `moveTogether(targets,expected,criteria)`, `bus.positions()`, `validatePositions`, `units`, `scale`, `rest`, `current`, `snapshot`, `atRest`. No native bus writes itself. It validates full saved rest before starting and each new excursion, uses measured expected positions, verifies all six within criteria at each return boundary, issues onWarning before step and waits1000ms through injected delay. Stops before commanding if stopped. Failed target/rest stops immediately, records failed step/unrun count and actual errors/summary/trace; never retries or moves the next joint. Returns schema1 report with immutable configuration/settings snapshot, start/end times, completed/failure/stopped outcome, per-step measured evidence and final fresh pose/rest status. Use try/finally report capture; no configuration writes.

- [x] Write failing tests for first-use defaults, limits/NaN rejection, fingerprint canonical ordering, staged plan, selected arm/joint isolation, failed rest blocking next excursion, Stop during warning, failed target report and report serialization.
- [x] Run `node --test tests/arm-verification.test.cjs` and confirm missing implementation failures.
- [x] Implement the interfaces with strict validation and deterministic planning.
- [x] Run the tests, self-review against global constraints, commit only task files and write report.

### Task 2: USB backend, trace/criteria, Calibration UI and exports

**Files:** Modify `pages-arm.js`, `pages-serial.js`, `arm-config.js`, `lerobot_export.py`, `studio.js`, `index.html`, `studio.css`; create `studio-arm-verification.js` and integration tests.

- [x] Add regression tests before code: runner's criteria are honored without weakening existing defaults; reports/settings round-trip; missing/stale/unconfirmed preview cannot run; shared USB owner refuses conflicting operations; failed rest blocks next joint; two-arm tests only command the selected arm.
- [x] Extend BrowserFollower moveTogether optional `{tolerance,hold_ms}` validated before writes. Defaults unchanged. Record a bounded actual trace (elapsed/raw target/readback goal/actual/error, drive/current/voltage/temp/fault); no increased targets or limits. Provide fresh all-six evidence for test reports.
- [x] Store optional `verification:{settings,report}` in arm config; validate, deep-copy and round-trip metadata in JSON and Python config exports. Imported evidence is historical/unverified, never executes motion or marks an unknown arm verified. Invalidate current status after relevant changes.
- [x] Add backend actions `verification-status`, `verification-save`, `verification-prepare`, `verification-previewed`, `verification-run`. Require explicit saved rest (not constructor default), connected selected arm, no unsafe tuning or other active workflow, freshly matching calibration/tuning/directions/rest/profile fingerprint. Prepare returns token+plan+model poses, no movement; previewed marks only current token. Run requires confirmed/current preview token and fresh at-rest pose; serializes all USB mutations, exposes cached status/warning/progress through verification-status while busy, and supports existing Stop. Runner stores final report even on partial failure/Stop; invalidates stale previews.
- [x] Add one Setup and test card per arm in Calibration, stacked A/B with existing mode hiding. Steps link to existing connect/calibration/tuning/rest cards. Reuse manual LeRobot calibration controls, no second implementation. Provide explicit editable test limits/criteria per joint, compact advanced criteria, preview, single-confirm Run, Stop, JSON report export and current/historical report state. Keep profile name and controls clear, icon buttons with accessible names/tooltips. Use separate mini3D viewer to preview actual plan without clobbering Python editor; during run show live measured selected-arm pose/highlights and full progress/error/voltage feedback, warning before each step.
- [x] Update Start here and help to describe actual controls for both modes; no false fully automatic calibration claims.
- [x] Run Node suite and Python export tests; fake-bus browser tests first, never auto-run on a real port. Commit task files and report.

### Task 3: Review, live diagnostics, and handoff

- [x] Review full diff against approved spec and all safety gates. Fix important findings and rerun covering tests.
- [ ] Inspect local dev UI on desktop/narrow viewport without reloading a torque-holding arm. User support required only before releasing torque; no repeated clearance questions.
- [ ] Continue physical tracking diagnosis with raw goal/readback/time-series before further tuning, warn before commands, preserve existing protections. Record passes/failures, recover saved rest before next joint; do not claim full range if stopped.
- [x] Update hardware evidence/status and report actual software tests and hardware limits. Keep all changes local/dev unless publication explicitly requested.

## Verified completion and remaining physical work

Core and integration independently reviewed; confirmed drift/Stop/export/validation/Help
findings fixed through e8b0055. Final covering suites118Node/10Python pass. Desktop
Chrome help and actual44KB metadata-bearing source preview checked; original program
restored, no fake profile imported. Narrow layout CSS inspected, real Windows/phone
hardware not tested. Physical read-only inspection and passive ID checks are recorded
in hardware-checks; no new actuated test, gain escalation or new rest saved. User
reported prior bench/support contact and approved new open rest, but elbowID3 stayed
100.88 while wristID4 changed during claimed reposition. Resolve physical joint ID
and supported posture before enablingHold/savingrest/running new verification.
