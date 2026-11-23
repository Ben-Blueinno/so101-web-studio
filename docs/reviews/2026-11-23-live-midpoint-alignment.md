# Live midpoint alignment

## Reference and accuracy

The check compares fresh motor encoders with the posture captured by guided
calibration. That calibration maps the capture to tick 2047 on each motor.
For each joint, signed error is `100 × (actual − 2047) / (range_max − range_min)`.
Reached means `abs(actual − 2047) <= 0.005 × calibrated_span`, without rounding
the acceptance calculation. A reference outside a recorded range, missing motor
read, changed calibration, or invalid model direction cannot produce success.

The user's ±0.5% request means half a percent of each joint's own calibrated
travel, including the gripper. It does not change movement verification's
existing 0.5° / 0.5-percentage-point and continuous-hold settings.

Matching encoders cannot independently prove that the user matched the
illustration during capture, that mounting is correct, or that a path is clear.
The UI therefore says **Matches captured midpoint**, not physical pose verified.
Imported calibration may use another physical capture posture; this assumption
must be understood before treating its midpoint as the illustrated posture.

The alignment-only measured rendering cancels route HOME angles, then adds
signed encoder displacement from 2047. Its gripper image is centred at 50% and
clipped for display; the raw error calculation remains unclipped. General route,
physical pose conversion, targets, gains, and saved rest semantics are unchanged.

## Workflow and serial ownership

While Calibration's Setup and test card is visible and the arm is connected,
the check reads automatically, including while holding or after saving rest.
Other operations, previews and movement tests pause it. The existing
measured viewer highlights all unreached motors; the separate manual guide
continues to show the target reference. Six text rows give motor name, reached
state, actual/target ticks and signed percentage error. No extra action is
required, and no movement, torque enable, setting write, or rest save occurs.

The new USB action uses the existing central serial gate. It verifies live
calibration, reads positions, and returns a timestamped comparison. Other button
actions wait for an in-flight alignment read to finish, then use their normal
fresh preflight. Alignment cannot overlap route execution or calibration;
Stop and cached verification status remain available. A Stop revision captured before waiting cancels queued Hold, Return to rest, verification-run, deploy and move requests before they can claim the serial gate or clear a stop latch. UI locks pause the check.

Hidden/background tabs do not start reads. Disconnect, locks, tab hiding, read
errors and stale feedback clear matching and highlights. Delayed replies cannot
restore matching after a pause/disconnect. Feedback expires at 1500 ms from its
sample timestamp (captured before the first sequential position read), not from packet receipt. Each arm has its own state and rows.

## Verification

Full automated suites: **151 Node tests and 10 Python tests passed**. Checks
include inclusive boundaries, different calibrated spans, invalid reference,
HOME/direction mapping, no-write API operation, selected-arm isolation,
calibration/read failure, serial exclusion with deferred reads, hidden tabs,
disconnect/delayed replies, stale expiry and the unchanged first-use/movement
workflow. JavaScript syntax and `git diff --check` pass.

Browser and connected-arm visual confirmation are owned by the separate test
agent. These automated results do not claim physical movement or full-range
verification.

Independent review caught and resolved two issues before hardware loading: a
Stop arriving during an alignment wait could previously be lost by a queued
motion request, and timestamps taken after all six reads could make the oldest
motor sample appear newer. Regression tests reproduce the former failure
before the fix and verify zero torque/goal writes afterward. Controlled-clock
tests cover the latter. Movement-preview motor highlighting also retains the
renderer object format when alignment pauses for a test.

Independent re-review approved the resolved changes with no P1/P2 findings;
its 57 focused tests passed. Parent review also reran the full 151-test Node
suite and checked the diff before authorizing browser loading.

## Saved-rest browser acceptance correction

The initial manual-stage-only visibility rule hid alignment after a user
saved rest and reached Preview test. That blocked checking an already held
rest posture. The check now stays available for any connected, idle arm on
the visible Calibration card. Normal operation locks, previews and running
tests still pause it. Out-of-band feedback uses neutral wording and never
instructs hand positioning against holding torque; the note explicitly says
not to force such joints. The separate manual target guide retains its
existing manual-stage restrictions.

A regression test reproduced the hidden-alignment failure while holding at
saved rest, then passed after the visibility change. It also checks operation
locks, resumed idle monitoring and disconnect. Browser loading remains under
the separate test agent's control; no physical commands were sent by this fix.

Follow-up verification: **152 Node tests and 10 Python tests passed**;
`git diff --check` passed. No browser reload or hardware operation was performed
by the implementation agent.
