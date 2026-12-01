# Release torque controls

Each arm has a **Release torque** text button in Robot → Pose and rest and in
Calibration → Setup and test. Both controls operate on that component only.
They remain available while connected even if cached holding state is false or
unknown, and are disabled during other operations, previews and calibration.

One confirmation explicitly requires firm physical support: all six motor
holding torques will turn off and the arm may drop. Before approval the UI
sends no API request and changes no prepared movement. Cancel leaves the arm
and previews alone. After approval it sends one `release-torque` request with
`confirmed: true`, invalidates older frontend deployment/test previews, and
updates the displayed snapshot.

Success is claimed only for an explicit `torque_released: true` and
`torque_state: "off"` response. A pose-read error is shown separately from the
verified torque-off result. Failure uses the backend's `error.arm` snapshot,
shows torque as unknown and asks the operator to keep supporting the arm. The
connection badge gives unknown/unverified torque priority over an older
holding claim. A previous all-off status is hidden or replaced if holding is
later enabled, state becomes unknown or the connection closes.

Release is never called by Stop, page connection, preview or another automatic
UI path. Backend gating and six-motor readback remain authoritative. This
control does not save or change calibration, rest poses, gains or Python code.

Eight focused UI tests pass: cancel/no requests, one confirmed call from either
button, lock/disconnect exclusion, partial failure/unknown state, no false
success without explicit verification, no request before deferred approval,
duplicate-click exclusion, badge priority and stale off-status clearing.
JavaScript syntax and diff checks pass. Full-suite and physical test evidence
are recorded by the coordinating agent. This implementation agent performed
no browser or hardware actions.

Backend verification writes only register 40 = 0 to the six connected motors,
then reads back all six values. Goals, calibration, rest, gains and output caps
are unchanged. Any partial failure reports unknown/unverified torque and blocks
movement; it never rolls torque back on. Release remains available for a
supported arm with an unsafe or unverified state, but successful release does
not clear unrelated tuning faults. Fresh holding resets the old all-off claim.
A later valid six-joint position read clears an earlier pose-read error.

Release rejects active movements/replays/calibration and other serial owners.
An already-running read-only reference or telemetry sample may finish first;
Stop or setup changes during that wait invalidate the release intent before the
first torque-off packet. Once the packet is sent, all readback checks finish so
a late Stop does not hide a known all-off result. Stop itself never releases
torque.

The default open-pose direction guard was also corrected: blank profile signs
resolve to the standard +1 mapping, matching connection and Settings behavior.
Explicit signs must still be valid and match the connected arm. The raw profile
and resolved configuration remain in the preview fingerprint. No direction or
profile value is saved by the default preparation/reach operation; standard
mapping does not independently verify physical joint direction.

Final full verification: **232 Node tests and 11 Python tests passed**.
Independent review approved with no P1/P2 findings after 145 focused tests plus
11 Python tests. Syntax and `git diff --check` pass. Core tests include no
unconfirmed write, active-owner rejection, all-six off/readback, partial failure,
no torque-on rollback, Stop before/after the packet, post-release pose failures,
unchanged goals/rest/settings and default-direction guarded execution.

## Live Release acceptance — 1 December 2026

The user confirmed physical support and reconnected Arm A in the updated local
Studio. The coordinating reviewer executed one Release torque confirmation in
Chrome. Fresh accessibility-tree readback showed **Connected A**, **1 of 1
connected**, **Torque off**, and:

> All six motor holding torques are verified off. Keep Arm A supported.

The pose remained readable. Calibration `follower-A-usb-1796096069160.json`
was preserved. No reaching move, gain change, calibration change, rest change
or publication occurred during this acceptance check.

A later read-only pose check displayed **Joint outside calibration**: wrist flex
was 3271 ticks (105.14°), outside 889–3261 ticks (±104.26°). The UI blocked
movement and offered **Review calibration**. No new position target was issued.
The earlier torque-off verification remains valid; this later range fault does
not turn that release result into a failure. Screenshot of the subsequent fault
modal: `/tmp/so101-2026-12-01-release-torque-verified.png`.

Live Release acceptance passed. Live **Reach open pose** acceptance remains
pending; the Release result does not verify automatic reaching or movement
ranges. This hardware evidence was supplied by the coordinating reviewer; the
implementation agent only recorded it in this document.
