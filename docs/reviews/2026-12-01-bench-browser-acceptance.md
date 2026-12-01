# Bench-aware open pose: browser acceptance

Date: 1 December 2026. Development branch: `feat/bench-aware-open-pose`.

The root agent exercised the actual Studio UI and STS packet decoder in Chrome against the dedicated FAKE USB server at `http://127.0.0.1:8784/`. The synthetic stream exposed independent position, goal and torque registers. Native serial/USB access was denied on this test origin. These are software results; no physical arm moved during these checks.

The full contact route used the r2 source at `4dbb53b`. Subsequent `1246eb9` changes only the locked calibration-file assignment guard and its tests. Browser checks also exercised the updated first-rest save through Chrome's Web Locks. The existing real-arm page on port8769 was left on its previous build.

## Observed cases

| Case | Observed outcome |
| --- | --- |
| Cancel model review | Zero goal writes and zero torque writes. The measured starting pose and table were shown before confirmation. |
| Short ordinary route | One elbow displacement2075→2047 completed after one route confirmation. Two goal writes including preload, one torque write. |
| Already open | Model review made zero goal/torque writes. Explicit Hold added one preload and one torque command. Explicit Save added no motor writes and advanced to naming. |
| Six-joint small test |48/48 commands completed with rest verified.49 goals including the initial hold, one torque command. All six final encoders were2047. Blue motor highlighting was visible during feedback. |
| Recorded bench contact |90 verified moves completed after one confirmation:44 supervised lift-away and46 ordinary steps.91 goals including preload and one torque command. |
| Deep contact | Refused for starting penetration beyond the shallow band, with zero goal/torque writes and no Save progression. |
| Stalled recovery | The first elbow goal produced no measured separating progress. It failed at measured41.89°, target41.45°, error0.44°, then issued one measured abort hold. Three goals total including preload; one torque command; no next step or Save progression. |
| Stop during countdown | Stopped with one stationary preload and one torque command, before any displacement. A separately reviewed retry completed normally. |
| Updated first-rest save | Accepted in Chrome after a fresh successful reach. No additional motor writes; advanced to naming. |

## Recorded contact result

Motor order: shoulder pan, shoulder lift, elbow flex, wrist flex, wrist roll, gripper.

- Start raw:2302,2006,2474,2760,2050,2044.
- Reviewed target and final raw:2047,2047,2047,2047,2050,2044.
- Signed error against the reviewed target: zero ticks for all six axes. The already-aligned roll and gripper were retained.
- Nominal initial model clearance:−1.609mm. Ordinary route full-corridor minimum:+10.408mm. The unreduced full-buffer diagnostic across startup was−40.434mm; startup was explicitly labelled supervised and was not presented as full-buffer certified.
- Static estimates, current checked-edge bounds and the ordinary route minimum had separate labels. Alignment taking over the shared canvas cleared the Reach annotation. No saved rest was written automatically.

The displayed result was saved from visible feedback DOM to `/tmp/so101-bench-fake-contact-result.json`. Screenshots are `/tmp/so101-bench-fake-contact-recovery.jpg`, `/tmp/so101-bench-fake-contact-ordinary.jpg`, `/tmp/so101-bench-fake-contact-completed.jpg` and `/tmp/so101-bench-fake-range-completed.jpg`.

## Limits and remaining acceptance

An earlier48-step run stopped after9commands on the500ms observation-gap guard after the browser activity was relinquished. A foreground repeat passed all48. Background timing is a possible cause, not an established diagnosis. No feedback bound was loosened.

Browser export-click was attempted, but the download-event tool returned no artifact path. No downloaded-JSON claim is made from that attempt; the visible feedback and offline export tests are separate evidence.

Whole-branch review and the final exact-tree regression suite remain separate checks. Physical/model registration and a separately warned real-arm trial are still required to establish actual tracking and tabletop performance. Supports, clamps, cables, objects and self-collision are outside this tabletop model. No public release is authorized by this implementation task.
