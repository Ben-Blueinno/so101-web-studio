# Out-of-range calibration review prompt

A valid measured encoder value outside the motor's calibrated limits now carries
its arm, joint, raw reading, allowed raw range, converted value and source. The
browser asks whether to review calibration. **Review calibration** opens and
focuses the affected arm's Calibration card; **Not now** keeps the current view.
Neither choice opens a serial session, starts calibration, writes motor goals,
changes gains, releases torque, or expands limits. Calibration retains its
separate support confirmation and manual steps.

Saved-rest errors are classified separately. **Review rest** opens that arm's
Pose and rest controls and explains that an invalid saved value does not prove
the current physical arm is outside calibration. If connection itself was
rejected, the user must resolve the stored pose/calibration before reconnecting;
this feature does not bypass that guard or silently replace the rest pose.
A programmed target outside limits remains a programming error. Invalid,
missing or non-integer encoder readings are not diagnosed as calibration faults.
Being outside the live ±0.5% midpoint band while inside the calibrated limits
also does not cause a recalibration prompt.

The UI accepts faults from rejected API/direct-USB connection calls, live arm
snapshots and a newly completed verification run. Historical or imported
verification reports never open a prompt. Error-cause traversal is bounded.
Prompts wait until movement/action handling has settled and an existing dialog
has closed. There is at most one visible and one pending review. Dedupe uses
arm, source, joint and calibration bounds, not the changing raw measurement.
A fresh validated in-range reading, new connection or explicit retry permits a
later warning; missing/cached fields do not. A corrected reading cancels an
undisplayed warning without dismissing a user dialog.

A verification run retains an optional structured `report.range_fault` even
when a later valid sample clears the current live fault. This covers detection
before the first step, final-read failures and errors wrapped during stopping.
The diagnostic is copied from the typed cause through at most eight links.
JavaScript and Python validators check its source, raw bounds and converted
values against the report's configuration. Existing reports without the field
remain valid; no final pose is invented when a read fails. Movement tolerance,
continuous-hold criteria and motor protections are unchanged.

Verification: **178 Node tests and 11 Python tests passed** in the full shared
suite. Independent review approved with no P1/P2 findings and passed 136 focused
Node tests plus 11 Python tests. UI tests cover the real API/direct-connect
error wiring using simulated errors, per-arm navigation, saved-rest behavior,
target/protocol rejection, noisy measurements, pending dialogs, fresh
correction, fresh run-level faults and historical-report exclusion. Core tests
cover no-write connection failures, valid versus invalid midpoint alignment,
fresh-read guards, structured report preservation and export round-trips.
JavaScript syntax and `git diff --check` pass. These tests do not claim a
physical hardware test; that evidence belongs to the separate browser driver.
No hardware action was performed by the implementation agents.
