# Unified SO-101 setup workflow

Date: 2026-12-01. Starting source: local dev 872d4e5. Work branch: feat/unified-setup-workflow. Public release is unchanged.

## Checkpoint 1: current flow

First use currently follows Start here → Calibration/setup → Connect → Reach → Save rest → Test, with Robot detours for holding/rest/disconnect, Settings detours for tuning, then Simulation → Deployment for Python. A new calibration owns a separate USB calibration session and requires every follower disconnected. Returning arms retain calibration/rest/tuning/programs but must establish a fresh connection, physical model registration and reviewed preview. Calibration assignment, hardware restore and current motor calibration are distinct.

## Design

Use a single Setup workspace with five numbered stages: Connect, Calibrate, Prepare, Test, Program. Preserve existing element IDs, handlers and backend protocols. Compose original nodes rather than cloning active controls. Maintain separate A/B state; a selected-arm control can switch only while idle. Mode changes retain B data and remain blocked while B is connected.

Connect selects USB and reads six motors. A valid connection offers Use current calibration; this is a session acknowledgement, never an EEPROM write. Invalid/missing calibration provides an inline Calibrate or restore path. Calibrate shows existing library/import/assignment/restore and midpoint/range controls. Calibration still requires all followers disconnected; show connected labels and accessible supported-disconnect controls in-place. On success reconnect to validate the hardware before Prepare. No new permissive connection or calibration path.

Prepare delegates to the existing bench-aware open-pose preview, model match, one confirmation, warnings, countdown, feedback and Stop. Successful reach never implicitly saves rest. Preserve the fresh-read first_open_rest save path. Already-open match can remain read-only until the existing separately confirmed Hold. Saved-rest return stays separately reviewed. Torque, pose/rest and tuning are available within setup as concise maintenance disclosures.

Test delegates to existing verification preview/run/report and checked rest return after every excursion. One primary next action reflects prerequisites, reviewed token and completed test. Changed setup or lost connection makes reports historical and invalidates transient readiness. Stop/failure retains measured diagnosis until an explicit new action. Resuming requires a fresh reviewed preview; no automatic retry or completion.

Program places the original Python editor, simulation and deployment review within the same workspace step. Simulate → prepare deployment → reviewed confirmation → run use existing APIs, source/connection fingerprints and data. Offline practice remains available. Shared program is intentionally not duplicated per arm; target keys remain A/B and deployment checks every target.

## Visibility and recovery

Keep active 3D feedback and Stop in a compact sticky movement area on desktop/mobile. Disable arm/step/mode navigation during hardware movement and preview ownership so the active arm cannot be hidden. Return-to-rest and Python deployment must also retain visible live preview and Stop. Keyboard controls use native buttons, focusable stage headings, labelled arm selectors and visible focus. Announce state changes without repeatedly overwriting errors.

Missing calibration routes to calibration, not an endless Connect retry. A bad live position or saved rest remains a typed fault with review guidance, never widened bounds. Failed movement stays failed with last measured pose; Stop stays stopped. Reconnection clears calibration acknowledgement, tokens and physical registration but retains persisted copies. A/B must not inherit each other's acknowledgement or token. Calibration while another arm is connected explains its blocked state and offers supported disconnect for that named arm.

## Invariants

Preserve so101-web-studio:usb-setup:v1 and so101-web-studio:programs:v1, rest identity, configuration/report history, profile IDs/directions and all Python behavior. No migration, limits, gains, caps, servo timing or backend safety relaxation. Preserve 0.50-unit stationary feedback tolerance, 500 ms arrival hold, bench checks, registration checks, fresh fingerprints and cancellation epochs. No main changes, publishing or pushes.

## Validation and physical checkpoint

Behavioral tests cover first use, missing calibration, returning/reconnected arms, A/B separation, Stop and failed motion recovery, historical reports and Python deployment. Use isolated fake USB for browser normal/error/deep refusal/tracking failure, single/dual, keyboard and mobile checks. Native hardware is inaccessible to the fake origin.

The user confirmed the real arm is supported/stable. Existing port 8769 page visibly reports 0/1 connected and Disconnected; no reload or hardware command has been sent in this task. Before any live retry inspect available decisive shoulder feedback (six ticks = 0.52747° > 0.50°); gripper telemetry cannot explain shoulder drift. Establish a disconnected idle session before loading reviewed dev code. Warn separately before real movement; inspect fresh raw/model/torque data, confirm physical model and full route clearance under supervision, stop on any tracking/clearance failure and record actual results without retuning or retrying a failure.
