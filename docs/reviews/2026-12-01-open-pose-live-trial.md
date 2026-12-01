# Open-pose live trial — 1 December 2026

Local development Studio, Arm A, calibration `follower-A-usb-1796096069160.json`.

After the supported torque-release check, a later read had shown wrist flex outside calibration. On this continuation, a fresh six-motor read was valid: shoulder pan 25.89°, shoulder lift −10.59°, elbow 51.03°, wrist flex 61.63°, wrist roll 12.53°, gripper 11.69%. The earlier range warning was not bypassed or used to widen the calibration.

The complete 80-step captured-midpoint route was rendered first. Following the user's standing authorization for warned supervised tests without repeated clearance questions, root warned that holding torque would be enabled and ran the bounded route. The software stopped during the gripper section because a stationary joint left its 0.5-unit reference tolerance. The original diagnostic did not identify that joint. Its accompanying active-joint summary was gripper 30.69%, target 31.37%, error 0.68 percentage points; peak drive 19.2%, peak phase current 52 mA, minimum voltage 7.10 V, faults 0x0.

Post-stop read: shoulder pan 25.98°, shoulder lift −10.51°, elbow 51.03°, wrist flex 61.71°, wrist roll 12.35°, gripper 30.76%. These later readings cannot establish which stationary joint transiently failed. Holding torque remained enabled, and the arm was away from saved rest. The other joints were not range-tested. No calibration, saved rest, gains, output caps or supply setting was changed.

After the stop, the user confirmed physical support. Root used the normal Studio disconnect; the UI verified 0/1 connected and “Arm disconnected”. The diagnostic update was prepared while disconnected.

Screenshot: `/tmp/so101-2026-12-01-open-pose-tracking-stop.png`.

## Diagnostic correction

The movement loop checked stationary drift before appending its sample to the trace. Failure handling then read the motors again for the existing measured-position abort hold. That could leave only later readings and the active motor's summary, losing the decisive stationary sample.

The correction records the sample before either stationary gate, names every failing joint/reference with raw and converted actual/expected positions, error and tolerance, and preserves the structured failure in snapshots. The existing status UI displays this diagnosis and retains the final measured preview. The independent reviewed-start corridor (2° / 3 gripper percentage points) and selected stationary-reference tolerance both remain enforced. The patch adds no USB writes, retries, tolerance relaxation or gain changes.

Automated regression tests cover transient multi-joint drift that disappears on the abort read, preservation through the open-pose report, UI error display, and both independent gates with a deliberately looser tolerance or different references. A new live diagnostic and the six-joint usable-range tests remain pending. The hardware cause is not yet established.

Verification: all 237 Node tests passed; root independently reported 11 Python tests passed and `git diff --check` passed. The new multi-joint evidence test first failed on the original generic message. The two independent-gate regression tests also failed against an intermediate implementation that combined those gates, then passed after both original safeguards were retained.

## Retry with the diagnostic build

The user reconnected Arm A and confirmed physical support. A fresh read returned pan 26.15°, lift −0.75°, elbow 41.98°, wrist flex 61.98°, wrist roll 12.35°, gripper 30.76%. Root previewed the new 65-step midpoint plan, warned before enabling holding torque and movement, then ran it with feedback monitoring.

The gripper and wrist-roll steps completed. The run then stopped on the first wrist-flex step: measured 60.22°, target 59.52°, error 0.70°. The diagnostic reported peak drive 17.0%, peak phase current 46 mA, minimum voltage 7.20 V and faults 0x0. No stationary-joint drift was reported in this retry. The measured 3D view updated during the run and on failure. No later joint step was sent. The open midpoint and saved-rest return were not verified.

A read-only Settings refresh confirmed wrist flex P24/I0/D32 and power-on/active output caps 100%/100%. Other settings read back as pan 24/0/32 · 100/100%, lift 24/1/32 · 30/30%, elbow 32/1/32 · 25/25%, roll 16/0/32 · 100/100%, gripper 16/0/32 · 50/50%. No motor settings, calibration or saved rest were changed in this retry.

The user confirmed that the arm touched the bench or a support during this retry. Although the user also approved the proposed I1/25% wrist-flex comparison, that proposal was conditional on no contact. Root did not apply it: the obstructed result cannot establish a gain or torque deficiency.

With the user's fresh support confirmation, root used Release torque. The UI verified all six motor holding torques off while USB remained connected. Root displayed the rendered Open rest reference and asked the user to position the supported arm away from the contact for a read-only check. Gains, caps, calibration and saved rest remain unchanged. The gain comparison was not run. Six-joint usable-range verification remains incomplete.

Screenshot: `/tmp/so101-2026-12-01-wrist-flex-open-retry.png`.

Torque-off positioning reference: `/tmp/so101-2026-12-01-clear-open-rest-reference.png`.

## Fixed-bench constraint for subsequent tests

The user specified that the arm is fixed on a bench and requested avoiding movements that could hit it. Subsequent physical verification must use a raised, clear open rest, test one joint at a time with the others at rest, and record bench-limited endpoints separately from calibrated/mechanical limits. Do not repeat the distal-first midpoint route from the contacted posture. Contact is not evidence for increasing gain or output caps.

A read-only geometry review found that the viewer draws its decorative bench at model Z = −8 mm, while the static base mesh reaches Z = −2.4 mm. For the earlier raw pose 2302/2006/2474/2760/2050/2044, using the midpoint mapping, all +1 directions and an approximate gripper span of 1463 ticks, decoded gripper geometry reaches Z ≈ −4.01 mm. That is only 3.99 mm above the drawn bench and 1.61 mm below a plane at the base-mesh bottom, consistent with the reported contact. This conditional model calculation is not a physical clearance measurement.

There is no collision checker. Ordinary `BrowserFollower.model()` and `midpointReferenceModel()` also use different encoder-to-model origins. Before a software bench guard could authorize physical motion, model-to-real alignment, the physical mounting plane, conservative swept link geometry and a clearance margin would need validation. Supports, clamps, cables and self-collision are not represented. No automatic collision-avoidance feature was implemented or claimed in this review.

Root's later read-only browser check still showed all six holding torques verified off. A shoulder-lift out-of-range warning had appeared at 807 ticks (minimum 813); the subsequent live read was back inside range at 1742 ticks. No bounds were widened, no holding torque or movement target was enabled, and no saved rest or motor setting changed. The user is still being asked to finish positioning the supported arm near the rendered elevated open-rest reference before a fresh pose check.
