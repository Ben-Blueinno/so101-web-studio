# Unified workflow real-arm checkpoint — 1 December 2026

## Connection and build

The user confirmed that the physical arm was supported/stable and explicitly authorized testing the connected arm. The old local page initially reported disconnected, then disappeared from Chrome inventory. The available published Studio reported Browser simulator and was left unchanged. After software review and simulated acceptance, root replaced only the old local static server on port 8769 with the reviewed dev checkout, keeping the same browser origin and stored data.

The new page loaded `2026.12.01-first-use-workflow-r2` assets and retained the assigned calibration `follower-A-usb-1796096069160.json`. Chrome initially returned “No USB port was selected.” Root handed Chrome back for its native chooser. The user completed selection and returned control. Studio then reported Connected · A and required Use current calibration before Prepare.

## Fresh measurements

The six motor calibration checks passed. Fresh UI readings and the prepared route record agreed on these starting encoders:

| Joint | Raw ticks | Displayed position |
| --- | ---: | ---: |
| Shoulder pan | 2157 | 13.14° |
| Shoulder lift | 1368 | −56.84° |
| Elbow flex | 2971 | 85.58° |
| Wrist flex | 2640 | 49.67° |
| Wrist roll | 1580 | −41.10° |
| Gripper | 1594 | 8.61% |

Torque state was unknown. Root instructed the user to keep the arm supported. No Hold, torque release, calibration restore, tuning, rest save or movement confirmation was performed.

## Read-only route result

Root warned that route preparation was read-only, then selected Preview open-pose route. The planner returned:

- Outcome: `no_checked_route`.
- Reason: “Starting penetration exceeds the shallow contact depth band.”
- Model match: unverified.
- Nominal initial estimate: −0.006247053226381489 m (−6.247 mm).
- UI conservative static estimate: approximately −22.6 mm; closest buffered link: gripper.
- Full-route and ordinary-segment minima: unavailable; no executable route was offered.
- Requested midpoint reference: 2047 ticks for each joint.

These estimates come from the model and its unverified registration. They are not a physical measurement of bench clearance or proof of actual penetration. Root stopped the physical checkpoint at this clearance failure, as requested. No holding-torque or movement command was requested, no clearance or tracking limit was changed, and no retry was attempted to force a result.

## Earlier shoulder evidence

Before this checkpoint, root inspected the retained prior failure: shoulder lift measured 1472 ticks against the reviewed intermediate reference of 1466 ticks, a six-tick difference of 0.52734375°, beyond the unchanged 0.50° limit. The recorded gripper drive/current/voltage/fault summary cannot establish the shoulder's decisive telemetry or explain the drift. Its hardware cause remains unestablished; the new read-only measurements do not reconstruct that transient.

## Terminal state and limits

Arm A remains connected on the local dev page with the refusal and measured record expanded. Torque remains unknown; the user was told to keep the arm supported. No new calibration, rest, tuning or saved-program data was written by the physical check. The page was kept open for inspection.

The connected read and fail-closed clearance refusal were observed on the real arm. Physical open-pose motion, usable-range excursions, saved-rest returns and tracking acceptance were not established in this checkpoint. Any later physical attempt must start with a supported, clear posture and a fresh reviewed route; this task did not weaken the guard to admit the refused start.
