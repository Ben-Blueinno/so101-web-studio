# Reach open pose

Each connected arm's Calibration → Setup and test card now has **Reach open
pose**. It prepares a read-only plan, renders every bounded step in the existing
3D viewer, then asks once before starting the entire reviewed movement. Only
joints outside the ±0.5% band move toward the captured calibration midpoint;
already-aligned joints hold their initial positions. An already-aligned arm
shows information and receives no torque or movement request.

The confirmation names the affected joints and command count. It states that
holding torque may be enabled, followed by a verified five-second holding
countdown before the first move. Subsequent steps have one-second warnings.
The UI displays the live anchored pose, active motor, measured position,
progress and target error. The first holding countdown has no motor target;
it does not invent a motor highlight. Expired countdowns say that live
feedback is being checked rather than claiming motion has begun.

Stop stays available throughout preview and running. Preview Stop/cancellation
invalidates the offer and never marks it previewed or starts movement. Program
changes and connection loss cancel the local operation; the backend still
performs fresh fingerprint and position checks after confirmation. Incomplete
3D preview data cannot be authorized. Cached replies from an older operation
cannot replace the current display. Other tabs and setup actions are locked
while reaching, and ordinary live alignment polling is paused.

The dedicated operation does not change calibration, limits, gains, the saved
rest pose, Python code or saved programs. Starting an approved physical reach
invalidates an older deployment preview. Pure preview cancellation and an
already-aligned result leave it alone. Reaching open pose is not a collision
planner or a full range test; the whole previewed path still needs physical
clearance.

A default midpoint outside an imported calibration is a distinct `reference`
fault. The UI offers Review calibration without diagnosing the current arm as
out of range. A valid current reading does not dismiss that reference fault;
explicit retry or a changed calibration may re-arm review. Cached/historical
open-pose reports never open review dialogs.

UI verification covers prepare/preview/one-confirm ordering, no-op behavior,
preview cancellation, Stop during preparation and running, initial holding
countdown without a joint, incomplete preview rejection, program invalidation,
frontend deployment-preview invalidation and typed reference-fault handling.
The implementation agent performed no browser or hardware actions. Final full
suite results and connected-arm evidence belong to the coordinating review.

The backend binds each preview token to its connection, resolved configured/default directions,
calibration, fresh motor tuning, reviewed encoder pose and cancellation epoch.
Current and default-reference targets must fit the measured calibration; limits
are never widened or clamped. Only initially unreached joints receive staged
targets. Planned increments reserve 0.5 unit of feedback tolerance inside the
3° / 3-percentage-point command ceiling, and fresh active/inactive poses are
checked before each warning and command. Known zero output caps block movement
with a Settings message; an already-aligned read-only result needs no output.

Holding is checked against all six live torque registers, including when the
browser cached an earlier hold. If torque reset off, the already-approved stable
current-pose protocol restores and verifies it before the five-second countdown.
The countdown continues fresh range/start checks and allows Stop without a new
clearance dialog. The final all-six midpoint band and reviewed final pose must
remain valid for 500 ms of fresh feedback. Existing movement tolerance and
hold criteria are not relaxed. Saved rest, calibration, gains and caps remain
unchanged.

A failed controller attempt is recorded separately from verified completion.
It is not counted as unrun, and the report does not claim a servo packet was
accepted without goal/readback evidence. Controller safety failures remain
failures; a user Stop is reported as stopped. No later step is attempted after
a failure. Stop and cancellation are checked again after a pre-existing
telemetry read so an asynchronously finishing preparation cannot create a new
usable token after cancellation.

Final verification: **217 Node tests and 11 Python tests passed**. Independent
review approved the functional changes after 99 focused tests and three
reproduction checks; the final attempt-reporting regression also passed.
JavaScript syntax and `git diff --check` passed. Tests cover no-write preview,
no-op/cancellation, fresh identity/settings/pose changes, all-six bounds,
intermediate inactive references, hold/queued-read/prewrite Stop, final stable
feedback, preserved rest and deployment-preview cancellation semantics.

The coordinating reviewer also inspected an isolated, disconnected Chrome tab:
Reach open pose is visible and correctly disabled until connection. Screenshot:
`/tmp/so101-2026-12-01-reach-open-pose-button.png`. Only that review tab was
closed. The existing USB tab was left untouched; no live automatic reach,
torque change or arm movement was tested for this feature during this review.


The standard blank direction fields now resolve to +1, matching connection and
Settings behavior. This permits the default open-pose workflow without saving
profile signs first. Explicit configured signs still must be valid and match
the connected arm. The raw profile and resolved configuration remain part of
the reviewed fingerprint; neither is written by preparation or reaching.
Using the standard mapping is not an independent physical direction check.
