# Bench-aware Open Pose Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** Automatically reach the open pose around a fixed tabletop, including a checked lift-away route when feasible, without making hand positioning the normal workflow.

**Architecture:** A pure shared geometry kernel computes calibrated FK and analytic swept tabletop bounds. A bounded single-joint planner consumes those bounds. The existing USB controller and UI share the same checked plan, registration fingerprint and measured feedback.

**Tech Stack:** Existing browser JavaScript/WebGL, native Web Serial, bundled SO-101 URDF/mesh data, Node node:test and existing Python tests. No new browser package installation, bridge or simulator.

## Global Constraints

- Approved spec: docs/superpowers/specs/2026-12-01-bench-aware-open-pose-design.md; user approved implementation in this chat on 1 December 2026.
- Approved amendment: docs/superpowers/specs/2026-12-01-supervised-bench-lift-away-amendment.md; user subsequently selected “Implement supervised lift-away”. Its explicit nominal-geometry/feedback startup contract supersedes the full-envelope recovery gate only; keep full-envelope checking for ordinary motion and never imply full-envelope clearance during recovery.
- Work only in the managed worktree on feat/bench-aware-open-pose, based on dev plus the approved design. No main changes, publication or force push.
- No subagent may access browser/serial hardware or command physical movement. Root owns supervised hardware actions.
- Keep LeRobot numerical units, user Python code, calibration, gains/caps and saved rest unchanged.
- One confirmation for the complete rendered route; actual-feedback monitoring, warnings and Stop remain.
- Preserve 0.5-unit arrival tolerance/500 ms and 2.5-unit planned/3-unit actual step ceilings. Account for the current 5-unit active path corridor (degrees for rotational joints, percentage points for the gripper), quantized down to encoder ticks; never silently remove it to find a path.
- No collision-free physical claim from model-only evidence; no refusal-only implementation counted as satisfying the recorded contact-case automatic reach.
- Whole-path checks cover fixed/moving gripper geometry, ordinary uncertainty-adjusted 10 mm separation, intended base mounting contact exemption, and the specified at-most-3 mm shallow recovery gate.

## Task 1: Geometry kernel and known-case feasibility

**Files:** Create bench-geometry.js, tests/bench-geometry.test.cjs, tests/fixtures/bench-contact-arm-a.json, scripts/check-bench-feasibility.cjs, docs/reviews/2026-12-01-bench-feasibility.md. Do not change the live controller/UI.

**Interfaces:** Pure globals usable in the existing VM/browser script architecture. `createBenchGeometry(model, routeSettings)` returns immutable cached geometry with `pose(anglesRad, profile)` and `sweep(startAnglesRad, joint, endAngleRad, profile, envelope)` methods. Results include `minimum_m`, `closest_link` and per-link minima, with validity reasons. `benchRawPose(raw, calibration, directions, registration)` returns `{angles_rad, model_pose}` without changing raw/LeRobot units. Define the registration/profile schema in this module and document it exactly in the report. A raw2047 jaw reference is explicit; unknown values are rejected rather than clamped.

- [ ] Write failing tests for known FK, axis/transform order, exact interval extrema (safe endpoints but unsafe middle), both jaw meshes, base mounting contact and full active/inactive envelopes. Example numeric anchor under the old midpoint jaw mapping only: pose2302/2006/2474/2760/2050/2044 has gripper minZ≈−0.00401m; don't treat the old jaw mapping as physically verified.
- [ ] Run `node --test tests/bench-geometry.test.cjs` and record the red result.
- [ ] Decode bundled quantized meshes once, reuse pure transforms, and evaluate each descendant vertex height as `a+b*cos(q)+c*sin(q)` over the whole single-joint interval. Evaluate endpoints plus all derivative roots inside it. Include declared mesh/mount/tracking uncertainty and the existing active corridor. No DOM, WebGL or USB dependency.
- [ ] Save the exact calibration supplied in the task brief and two actual recorded raw poses in the fixture. Keep invented fixtures distinguishable from measured records.
- [ ] Run the geometry tests and offline feasibility script. Enumerate every possible bounded first joint direction under the full declared contract; search checked separating escapes if any exist. Show nominal versus envelope results separately. A nominal shoulder/elbow lift is not proof of a checked route.
- [ ] If the recorded contact case has no permissible first edge under the approved contract, report a precise feasibility failure and stop before Task2. Identify what controller/reference evidence would be required; do not weaken a guard. This is a gate requiring root review, not task completion by refusal.
- [ ] Otherwise produce and verify a complete raised route, record its minimum bounds and assumptions, and pass the route fixture to Task2.
- [ ] Commit Task1 and provide a report with commands/results, exact API/schema and remaining limitations. Root obtains independent spec/quality review before Task2.

## Task 2: Deterministic bench-aware path planner

**Files:** Create bench-planner.js and tests/bench-planner.test.cjs; extend bench-geometry.js and tests/bench-geometry.test.cjs with the approved nominal separating recovery check. Existing open-pose/controller integration belongs to Task3. Task1's original contact gate failed; the user's explicit recovery amendment now authorizes this task.

**Interfaces:** async `buildBenchPlan(configuration, startRaw, targetRaw, registration, geometry, options)` returns `{outcome, steps, minimum_clearance_m, closest_link, profile_fingerprint, reason}`; outcome is `checked` or `no_checked_route`. Each step preserves `{joint,raw_target,target,expected_raw}` and adds checked swept bounds and `kind` (`ordinary`/`lift_away`). A `lift_away` result must explicitly state that its bounds are nominal and supervised, not full-envelope certified. Add a separate `validateBenchPlan` function for independent rechecking. Task3 connects these interfaces to `buildOpenPosePlan`/the runner.

- [ ] Add red regression tests for wrist-first failure versus a supervised raised route for both recorded poses, a necessary temporary detour, deterministic search exhaustion, raw-limit and deeper-contact rejection, unknown jaw registration, and false full-envelope success claims.
- [ ] Extend the kernel with an exact nominal recovery sweep: every initially low/offending vertex must not descend through the whole arc and must improve at its end; other vertices must create no new nominal table contact. Enforce the at-most-3 mm initial band and declared mesh/mount uncertainty. Keep the full-envelope result beside it so UI/report cannot conflate the two contracts.
- [ ] Implement deterministic goal-directed ordering, raised waypoints and bounded search with cooperative cancellation/yielding. Recovery commands have a 1-unit hard fresh-position ceiling, with 0.5-unit nominal increments reserving the existing 0.5-unit start tolerance; ordinary increments remain 2.5/3. Use full-envelope ordinary sweeps as soon as a checked ordinary route is available. No fixed wrist-first fallback.
- [ ] Verify every produced plan independently from start to final target, including mode transitions and all affected regions. Preserve unknown physical registration status. Test a registered illustrative default profile with 2 mm declared mounting uncertainty, 0.5-degree per-joint angular registration/tracking uncertainty, mandatory mesh quantization, and explicit standard homing jaw reference of (GRIP_MIN+GRIP_MAX)/2 with direct 1:1 servo-to-jaw ratio. These are declared model assumptions for first-use review, not measured physical bounds.
- [ ] Run `node --test tests/bench-planner.test.cjs tests/bench-geometry.test.cjs` and commit. Report exact API/profile schema and measured search cost for both recorded cases. Independent spec/quality review before Task3.

## Task 3: USB enforcement and physical registration

**Files:** Create bench-runtime.js for focused shared motion policy, plus a separate pure interval helper if needed for grouped targets. Modify pages-arm.js, pages-serial.js, open-pose.js, arm-verification.js, midpoint-reference.js and arm-config.js only where needed. Update index.html script dependency order, not its controls yet. Test in tests/pages-arm-verification.test.cjs, tests/pages-serial.test.cjs and new tests/bench-runtime.test.cjs.

**Interfaces:** Existing open-pose prepare/previewed/run/status/cancel actions remain. Prepare returns checked plan plus current and route model poses, scene/registration identity, closest link, clearance and one-time registration review needs. Run requires the exact immutable offered token/fingerprint and explicit confirmation, with an explicit first-use actual-model-match acknowledgement when needed. Registration review changes no servo tuning. USB motion entry points call the shared bench checker; abort holds at actual positions remain possible without commanding a new path. Document the exact new response/confirmation fields for Task4 in the report.

- [ ] Add red integration tests: changed calibration/directions/scene/start invalidates offer; unknown registration requires preview review; no checked route means zero goals/torque writes; Stop before/after queued reads; later range excursions/returns/Python deployment cannot bypass the bench check.
- [ ] Make snapshots and prepared physical previews use the same canonical physical registration while keeping Python/LeRobot units unchanged. Keep a diagnostic projection for range/model-invalid readings so the measured view does not disappear or silently clamp; invalid geometry still blocks motion. The explicit jaw-angle reference remains separate from UI percentages.
- [ ] Own an immutable plan/validated_plan from Task2 for execution. Public API return objects must not share mutable cached-target arrays. Bind full live motor settings separately from the pure geometry fingerprint. First-use model match must refer to unchanged reviewed assumptions/current pose and connection; do not force a second route preview or confirmation merely because an acknowledgement stamp changes.
- [ ] Recheck fresh all-six positions, bounds, scene and configuration before holding and every edge. Never retry/replan automatically after tracking failure. Protect range excursions, rest returns and direct Python route deployment with the same validator; identify rejected user-code steps without editing their code.
- [ ] Apply the amendment only to explicitly offered lift-away startup steps; user Python routes/range tests cannot use it as an unchecked override. Enforce recovery's actual 1-unit command ceiling and check nominal separating direction on fresh measurements. Retain 0.5-unit/500 ms arrival verification, and require measured separating progress before advancing a recovery step that actually commanded motion; already-reached targets may be recorded without writing a reverse target. Stop on measured worsening beyond the declared uncertainty, absent progress, stale feedback or any ordinary tracking failure. Keep the 5-unit outer fault monitor.
- [ ] Preserve simultaneous multi-joint USB routes where their asynchronous joint box plus declared envelopes can be conservatively checked above the bench. Do not certify a group from endpoints or one chosen linear interpolation; do not silently serialize it. On budget exhaustion return an unproved-step error. A pure interval FK/bounding-box subdivision checker is acceptable.
- [ ] Preserve existing numerical calibration/configuration/Python exports. Any exported bench assumptions must remain distinct from ephemeral physical-match evidence; import/new connection cannot claim already verified hardware. Never add a custom Python package or require get_observation as a starter.
- [ ] Run focused controller/runtime and full Node/Python regressions with honest physical-test status. Commit and hand exact API/fixtures and a fake-USB integration trail to Task4. Independent spec/quality review before Task4.

## Task 4: Automatic workflow, preview and browser acceptance

**Files:** Modify studio-open-pose.js, studio-arm-verification.js, studio.js, so101-viewer.js, index.html, studio.css only as needed, help/README; add focused UI tests and a clearly separated fake-USB browser QA harness under scripts/tests. No hardware actions by the implementer.

**Interfaces:** Consume Task3's documented prepare/run/status and model-review fields. One confirmation supplies the actual-model-match acknowledgement when required without an extra manual-position stage. Existing six motor highlights, Python editor/codebook, component cards and mode availability stay intact.

- [ ] Add red UI tests for first-use match acknowledgement, one full-route confirmation, no hand-position instruction in normal automatic preparation, truthful supervised/full-envelope labels and closest-link/minimum display, failed tracking, Stop, and registration changes. Keep actual manual midpoint/range calibration guidance.
- [ ] Make automatic Reach open pose the normal primary preparation action. Retain optional supported Hold in Robot controls and explicit Save rest after successful automatic reaching; do not automatically overwrite saved rest. Failure must not call the current pose a verified open rest.
- [ ] Render the actual tabletop plane and current/checked path with active motor and closest-link feedback. Distinguish a negative full-envelope diagnostic during supervised recovery from ordinary conservative clearance; never show it as collision-free. Preserve 5-second holding countdown and per-edge warning/Stop.
- [ ] Update current Start here/help cards for the automatic workflow, retaining the existing simple icon/hint/menu design and current one/two-arm release availability. No walkthrough video or unrelated UI redesign. Bump all first-use cache tokens and the dev footer version coherently.
- [ ] Provide a test-only full-browser fake USB harness that clearly says FAKE USB, cannot select a real port, and exercises the actual app/backend path. No production query flag may bypass bench guards. Root uses CUA for browser acceptance; the harness must document launch/case/reset controls and expected results.
- [ ] Run UI-focused tests, complete Node/Python checks and whitespace checks; commit. Whole-branch independent review and fake-browser acceptance precede a separately warned root-owned real trial. Record targets/errors/registration/clearance assumptions and actual final pose; software tests alone do not prove physical success.

## Progress ledger

- [x] Baseline checked: all 237 Node tests passed in the managed worktree.
- [x] Task1 implementation 3c249b4; independent spec and quality review passed, no Critical/Important findings. Report /tmp/so101-bench-task-1-review.md. Minor quantization regression gap fixed in Task2.
- [x] Original known-contact full-envelope gate FAILED for all 704 first targets. User explicitly approved supervised lift-away amendment; proceed under its different, visibly labelled contract, not as a claim the original gate passed.
- [x] Task2 implementation1332da0 + review fixes40e91d7. Independent spec and quality PASS, both Important findings resolved. Report /tmp/so101-bench-task-2-review.md;26focused/263fullNode tests passed. Use deeply frozen validated_plan for execution. Model-only routes:44supervised+48ordinary and41supervised+56ordinary; physical acceptance still pending.
- [x] Task3 implementation47412c6 and fixesedd7207/969b1d1. Independent spec and quality PASS at969b1d1, zero open findings. The review caught and closed recovery-watch handoff reversal, feedback gaps/settling, unreviewed Hold correction and per-packet history resets.305Node/11Python passed; root independently checked three final packet/deadline/ownership regressions. API/report:/tmp/so101-bench-task-3-report.md; review:/tmp/so101-bench-task-3-review.md. Physical behavior remains unverified.
- [x] Task4 implementation5e710ae + fixes1e4c093/4dbb53b/1246eb9. Independent spec and quality PASS at1246eb9, zero open findings. Closed durable rest ownership/failed-write consistency, stale/static clearance labels, canvas handoff, and stale calibration assignment. Covering59/22/18 tests passed. Report/review:/tmp/so101-bench-task-4-{report,review}.md. Root Chrome fake ordinary/zero-edge/Hold/Save,48-step range,90-step contact recovery, refusal, stalled tracking and Stop passed; see docs/reviews/2026-12-01-bench-browser-acceptance.md. Physical behavior remains unverified. One earlier fullNode invocation hung in unchanged Pythonstdin IPC; bounded specific retry passed2/2, final single-worker full suite is running separately from browser motion tests.
- [ ] Whole-branch review and browser acceptance.
- [ ] Physical acceptance and original range-test continuation.
