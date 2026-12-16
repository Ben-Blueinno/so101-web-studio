# Automatic open pose with a fixed bench

Status: implementation approved by the user on 1 December 2026. Physical movement still requires the existing reviewed preview, warning and monitoring workflow.

## Outcome

Arm A is fixed to a flat bench. Reach open pose reads its actual position, finds and renders a route around the bench when a checked route exists, and executes it after one confirmation. Students do not position the arm by hand as the normal preparation step. The existing six-joint range-verification goal resumes after the open pose and saved-rest requirements are verified; this feature does not itself prove those ranges.

## Approach

Use a browser-native joint-space planner with the bundled SO-101 geometry. This keeps the USB workflow on Mac and Windows without a bridge or another installation. A fixed joint order is insufficient: at the previously contacted pose, conditional model calculations show that wrist flex toward the midpoint lowers the gripper, while small shoulder-lift or elbow changes can raise it. MoveIt is a possible later integration, but is not required for this feature.

The planner tries checked goal-directed joint orders and raised intermediate waypoints, then a bounded deterministic search within calibrated limits. It may temporarily move a joint that already matches the midpoint, returning it to the reference at the end. Only one joint moves per edge; the other five hold their last verified intermediate positions. Ordinary targets retain the existing 2.5-unit planning increment and hard 3-unit fresh-position ceiling. A search timeout returns “No checked route found,” not a claim that no route exists.

## Geometry and reference

Use one raw-to-geometry convention for this planner, its preview and its live feedback: the correctly captured homing posture at raw 2047 corresponds to the illustrated URDF reference. Correct the inconsistent legacy preview mapping without changing LeRobot position units, imported Python targets, calibration values or saved rest.

For the standard fixed tabletop mounting, derive the bench plane from the bundled base mounting surface, approximately model Z = −2.4 mm. The decorative rectangle at −8 mm is not a collision boundary. Exclude intended fixed base contact, but check the arm, wrist, fixed gripper and moving jaw. Use explicit per-link envelopes for mesh quantization, mounting uncertainty, tracking error and the controller's motion allowance. Ordinary routes require 10 mm separation after these envelopes; report the actual conservative clearance, and do not silently reduce an envelope to make a route pass.

A stored profile must be tied to the current calibration, directions, geometry and mounting convention. A one-time, read-only comparison of the measured preview against the actual arm is required when these are new or changed. This asks the operator to check the existing posture, not place it in a target posture. Obvious disagreement blocks movement and identifies the model/calibration issue. Out-of-range readback keeps the existing recalibration prompt.

Include an explicit gripper-jaw angle/aperture reference at raw 2047 in registration. A range-normalized UI value of 50% is not proof of a physical jaw angle. The geometry mapping must preserve the verified servo-to-jaw angular relationship and reference independently of the UI percentage conversion. Do not clamp an unknown jaw angle to make a collision check succeed.

## Whole-path checks and contact recovery

For a single revolute-joint edge, each descendant vertex's height has the form a + b cos(q) + c sin(q). Evaluate endpoints and interval extrema to check the swept geometry, including the declared uncertainty envelope. Endpoint-only or sampled-frame clearance is insufficient.

Plan ordinary edges above the bench clearance boundary. A start within a shallow contact/uncertainty band needs a separately labelled lift-away segment: it must not deepen any initially offending region, must create no new contact, and must improve clearance until an ordinary route can begin. The band is at most 3 mm below the physical plane and must also fit within the quantitatively declared registration/geometry uncertainty, whichever is smaller. The planner cannot enlarge it. Check the swept path, not merely its final height. Deeper penetration, inconsistent registration or an unprovable escape blocks the run with a specific explanation; there is no unchecked recovery fallback.

The current controller allows an active path corridor of 5 units beyond the start/target interval (degrees for rotational joints, percentage points for the gripper), quantized down to encoder ticks, while arrival tolerance is 0.5 units. The gripper corridor must be converted to its physical jaw angle through the registered mapping. The planner must include that corridor and inactive-joint tolerances in its checks. Any smaller corridor requires an explicit matched controller change, tests and supporting evidence; a narrow geometric plan cannot assume that physical overshoot disappears. A symmetric corridor may prevent every separating first move from an already contacting pose. This is an unresolved feasibility gate for the recorded case, not a solved recovery claim. If so, return to controller/envelope design and evidence before proceeding; do not remove the check or ship refusal alone as completion of automatic reaching.

Supports, clamps, cables, movable objects and self-collision are not covered by a tabletop plane. The planner must state its scene assumptions and must not label a route generally collision-free. The result is model-checked tabletop clearance, subject to correct physical registration.

## Execution and interface

Retain the Reach open pose button. Show the checked route, bench plane, active motor, closest link and minimum model clearance. One confirmation approves holding torque and the complete route, including any explicitly labelled lift-away segment. Keep the existing five-second holding countdown, subsequent movement warnings, Stop, and measured 3D feedback.

Before holding and every new edge, read all six motors and recheck the reviewed start, calibration/configuration fingerprint, raw limits and swept clearance. Invalidate the offer when any relevant input changes. No blind replan/retry occurs after a fault. Preserve the existing 0.5-unit arrival tolerance and 500 ms holding verification, plus final all-six midpoint-band verification. Gains, output caps, protections, calibration and saved rest are not changed by planning or execution.

Use the same bench validator for subsequent range excursions, saved-rest returns and USB Python deployment; those must not bypass it after a checked open-pose reach. Return-to-rest may use the same path search. A user-written route that fails validation identifies its offending step without silently editing the code. Range verification records bench-usable endpoints separately from calibrated limits and leaves unvalidated excursions unrun. Scope is the current single-arm tabletop stage on dev; no two-arm collision-avoidance claim is included.

## Verification and release

Development stays on a feature branch from dev; no public release is implied. First reproduce the recorded contacted pose (raw 2302/2006/2474/2760/2050/2044, with the actual calibration) offline under the full declared envelope. Establish a checked raised route before calling the design feasible for this case. A blocked route is a valid safety result but does not fulfill the requested automatic reach. Tests must cover the reported wrist-first bench approach, an alternative raised route, unsafe intermediate arcs with safe endpoints, both gripper jaws, intended mounting contact, uncertainty/overshoot envelopes, shallow separating recovery and rejected deeper penetration, calibration changes, stale plans, Stop, failed tracking, and zero writes when no checked route exists. Include single-arm browser acceptance and fake-USB integration before a separately warned physical trial.

Record the physical trial's measured targets, errors, clearance assumptions, stopping reason and final pose. Do not claim bench avoidance on the real arm from software tests alone. Do not proceed to the next physical joint test until its required saved-rest return is verified.
