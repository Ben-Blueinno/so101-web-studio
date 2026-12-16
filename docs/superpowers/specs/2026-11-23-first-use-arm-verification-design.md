# First-use SO-101 setup and movement verification

Status: approved by user on November 23, 2026. Development only; no publication to main.

## Choice

Recommended: a guided Setup and test card per arm in Calibration. Reuse the existing
USB calibration, tuning and pose controls; add a stateful movement-test runner and
arm-specific report. This provides an ordered first-use workflow without adding a
second calibration implementation or requiring a local bridge.

Alternative: a standalone test script. Easier to build, but requires installation
and cannot provide the same browser/3D feedback or first-use experience.

A completely hands-off calibration/end-stop search is excluded: LeRobot position
calibration records a manually positioned midpoint and manually swept ranges.
Measured travel, user-selected working limits and physically verified movement
limits are different facts and must remain distinct.

## Workflow

1. Connect USB and name the physical arm. Read six motor IDs/models, calibration,
   gain/cap settings, encoder pose and available diagnostic registers. Do not move
   or change settings on connection. USB identity alone cannot identify an arm;
   a different arm can share a controller and the user can recalibrate the same arm.
2. Offer use/read existing calibration, restore a selected file, or guided new
   calibration. New calibration retains the existing torque-off midpoint and manual
   range capture, with wrist roll treated as the full-turn motor. Show a plain
   explanation of what is saved on the servos and what stays in the browser/file.
3. Read and save P/I/D and power-on/active caps. Applying tuning remains an explicit
   reviewed operation with all torques off, full readback, rollback and EEPROM lock.
   Never copy another arm's tuning or automatically increase gains/caps to force a pass.
4. Provide a separately reviewed Hold current pose initialization action: read a stable
   pose, write/read back those same holding goals, enable/read back all six torques,
   and expose verified holding state. Never enable torque automatically on connection
   or import. Keep physical support until holding is verified, then remove support
   from movement paths. Read and explicitly save a supported, clear rest pose. Existing rest is never
   overwritten automatically. A stale rest is invalid after calibration changes.
5. Define first-use test settings: selected joints, working target limits inside
   calibrated limits, small-check amplitude (default 3 degrees; gripper 3 percentage
   points), endpoint inset, verification error (default 0.5 degrees / 0.5 percentage
   points), continuous hold (500 ms), and a bounded target/timeout policy. Store these
   per physical-arm profile, tied to calibration and tuning. Unsafe, incomplete or
   conflicting values are rejected before preview or motion.
6. Preview the actual planned test route in 3D. Start with small one-joint checks;
   broaden progressively only after success. Keep the other five joints at saved
   rest. Return and verify all six joints at rest between every test excursion and
   before switching joints. If the arm starts away from rest, review a separate
   bounded recovery; do not silently prepend a large movement.
7. One explicit confirmation starts the reviewed movement-test sequence. Show a
   visible warning before each physical excursion/return, active motor highlight,
   raw/converted goal and measured position, error, elapsed time, drive/current,
   voltage, temperature and fault status. Stop remains available throughout.
8. Stop the sequence on a failed target, failed rest return, unexpected stationary
   movement, calibration/tuning mismatch, serial loss or servo fault. Do not proceed
   to the next joint, silently retry, offset a target, relax tolerance, save the
   failed point as a new limit, or release holding torque. Recovery requires a
   separately reviewed route and warning. Failed and unrun points stay distinguishable.
9. Save a browser report with per-target evidence, verified returns, errors,
   diagnostics, exact calibration/tuning/rest/test-settings snapshots, timestamps and
   algorithm version. Export the report/configuration as JSON; retain settings in
   existing Python configuration exports without executing tests on import/run.

## First-use and invalidation

A new/unverified profile displays Setup needed. Calibration, directions, rest,
working limits, criteria, motor identity or tuning changes make prior reports
historical rather than current. Reconnection reads hardware and compares the
recorded identity/configuration. Do not declare an unknown arm verified just because
its joint names, controller or default calibration match. In two-arm dev mode each
component has its own setup, settings and report; only one physical test arm runs
at a time. The other connected arm must not receive movement commands.

## Integration and validation

Use the existing browser serial owner and BrowserFollower feedback/abort checks.
Test-plan generation and report validation are pure functions; the backend owns the
runner and safety gates. UI cannot bypass preview, confirmation or invalidation.
Keep reports/runner separate from calibration and the Python editor. Import/export
validation preserves legacy files and rejects malformed or identity-mismatched data.

Tests cover planning/limit bounds, failed rest blocking the next joint, one-confirm
execution, Stop/fault/disconnect behavior, report completeness, invalidation,
configuration round-trip, and separate arm ownership. Browser checks use fake-arm
simulation first; real-arm checks remain supervised and explicitly recorded.

## Current tracking diagnosis

Elbow P32/I1/D32 at 25% passed small/midrange tests but a return after 20 degrees
missed by 0.53 degrees. Wrist flex P24/I0/D32 reduced error to 0.53 degrees but still
failed. Both were recovered and freshly read at saved rest. More settling time and
P increases have not established a complete fix. Before further tuning, capture
raw commanded/read-back goals and time-series encoder/drive/speed/voltage feedback
and compare the actual servo motion configuration with the reference controller.
Do not label these errors calibration failure or mechanical stops without evidence.

## Evidence and implementation clarification

User subsequently reported bench/support contact during failed elbow/wrist tests.
Those measurements remain evidence of failed targets, not proof of a PID defect
or usable mechanical endpoints. No further gain escalation is justified by them.
The explicit Hold current pose transition addresses the practical gap between
torque-off calibration/tuning and removing physical support for a movement test.

Primary references reviewed November 23, 2026:
- https://raw.githubusercontent.com/huggingface/lerobot/main/src/lerobot/robots/so_follower/so_follower.py
- https://raw.githubusercontent.com/huggingface/lerobot/main/src/lerobot/motors/motors_bus.py
- https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation
