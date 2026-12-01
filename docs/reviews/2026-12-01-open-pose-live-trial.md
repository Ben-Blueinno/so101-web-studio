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
