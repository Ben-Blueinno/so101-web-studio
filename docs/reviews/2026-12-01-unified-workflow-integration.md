# Unified setup integration review — 1 December 2026

## Outcome

Connect → Calibrate → Prepare → Test → Program now occupies one Setup workspace. Existing arm controls and the Python editor are reparented, preserving their handlers and saved data. Separate transient arm sessions acknowledge validated calibration; reconnect clears acknowledgement without deleting calibration, rest, tuning, reports or programs. Motion owns a fixed measured-preview/Stop dock and locks navigation and unrelated modal launchers.

## Review checkpoints

Mapping and independent design review completed before implementation. The user approved the written design. Development used feature commits acf0ea3, fixture f367f97 and review fix d6854ce. Independent review initially found six issues: movement-time modal launchers, stale deployment preparation after Stop, incomplete preview cancellation messages, disabled name focus, hidden midpoint polling and obsolete recovery instructions. All were reproduced, fixed and approved on re-review. Root independently inspected the submissions and ran covering tests.

Test-only c0084e2 corrected the last old recovery-label assertion without changing its zero-write requirement. Its full 75-test file passed. Browser evidence is recorded separately in 2026-12-01-unified-workflow-browser-acceptance.md.

## Integration

Feature source and evidence integrated into local dev with merge 494cdaa26f5f8c54b828f58eb6aa569bf701432b. Merge tree 74c52b19e2bec52130968f9cb4de140850f2d269 exactly matched the feature tree. Main remains b8934e173da3722c6ee68a81eb3884fdb874660d. No remote branch was pushed and GitHub Pages was not published or reconfigured.

## Validation

Root covering runs passed 42 tests before the review fixes and 77 after them. The implementation agent's final covering run passed 96 tests. Python passed 12/12, and all 27 root JavaScript files passed syntax checks. The first full source run passed 362/363, with only the subsequently repaired old label assertion failing. The complete merged-dev run passed all 363 Node tests, with zero failures, cancellations or skips, in 387.1 seconds. Its log is /tmp/so101-unified-workflow/merged-node.log.

## Native hardware handoff

The user confirmed the physical arm was supported/stable and explicitly authorized connected-arm testing. The initial old local page reported disconnected; it later disappeared from the tab inventory. The existing published Studio also reported Browser simulator. The old loopback static server was replaced with the reviewed dev checkout on the same origin, preserving the assigned calibration filename. The new local page loaded workflow-r2 assets and retained follower-A-usb-1796096069160.json.

Chrome's first connection attempt returned No USB port was selected. A native click attempt timed out without establishing a connection; a fresh read still showed Browser simulator and the same error. No new raw pose, torque change or motion command was obtained. The user then selected the controller and returned control. Fresh raw readings were 2157/1368/2971/2640/1580/1594 in motor order. The read-only planner refused the start with a nominal −6.247 mm and conservative approximately −22.6 mm model estimate. Root stopped at this clearance failure without torque or movement commands. Full physical motion acceptance remains unverified; see 2026-12-01-unified-workflow-real-arm.md.
