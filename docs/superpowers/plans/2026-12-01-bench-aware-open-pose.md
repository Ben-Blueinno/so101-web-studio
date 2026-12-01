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

## Task 3: USB enforcement, canonical previews and student workflow

**Files:** Modify pages-arm.js, pages-serial.js, midpoint-reference.js, so101-viewer.js, studio-open-pose.js, studio-arm-verification.js, studio.js, index.html, arm-config.js only where needed; add focused integration/UI tests in the existing named test files. Update help/README and a live acceptance report.

**Interfaces:** Existing open-pose prepare/previewed/run/status/cancel actions remain. Prepare returns checked plan plus current and route model poses, scene/registration identity, closest link, clearance and one-time registration review needs. Run requires the exact offered token/fingerprint and explicit confirmation; registry persistence changes no servo tuning. USB motion entry points call the shared bench checker; abort holds at actual positions remain possible without commanding a new path.

- [ ] Add red integration tests: changed calibration/directions/scene/start invalidates offer; unknown registration requires preview review; no checked route means zero goals/torque writes; Stop before/after queued reads; later range excursions/returns/Python deployment cannot bypass the bench check.
- [ ] Make all measured previews use the same canonical physical registration while keeping Python/LeRobot units unchanged. Render the actual tabletop plane, closest geometry and active motor. The explicit jaw-angle reference must remain separate from UI percentages.
- [ ] Keep one Reach button and one route confirmation. Its first-use review compares actual pose to the rendered pose without asking hand positioning. Show minimum checked clearance and any lift-away label; preserve 5-second holding countdown, per-edge warning, Stop and final measured verification.
- [ ] Recheck fresh all-six positions, bounds, scene and configuration before holding and every edge. Never retry/replan automatically after tracking failure. Protect range excursions, rest returns and direct Python route deployment with the same validator; identify rejected user-code steps without editing their code.
- [ ] Apply the amendment only to explicitly offered lift-away startup steps; user Python routes/range tests cannot use it as an unchecked override. Enforce recovery's actual 1-unit command ceiling and check nominal separating direction on fresh measurements. Retain 0.5-unit/500 ms arrival verification, and require measured separating progress before advancing a recovery step that actually commanded motion; already-reached targets may be recorded without writing a reverse target. Stop on measured worsening beyond the declared uncertainty, absent progress, stale feedback or any ordinary tracking failure. Keep the 5-unit outer fault monitor.
- [ ] Update Start/help text for this single-arm dev stage, bump all first-use asset cache tokens coherently, and distinguish model checks from observed physical acceptance. No public publication.
- [ ] Run the full Node suite, existing Python suite and `git diff --check`. Review the whole branch independently. Test in browser with fake USB before any real arm movement.
- [ ] Root performs a separately warned real trial only when geometry/controller feasibility and registration are supported. Record measured feedback, outcome and remaining original six-joint range goal. Never claim a successful real automatic reach from tests or a blocked route alone.

## Progress ledger

- [x] Baseline checked: all 237 Node tests passed in the managed worktree.
- [x] Task1 implementation 3c249b4; independent spec and quality review passed, no Critical/Important findings. Report /tmp/so101-bench-task-1-review.md. Minor follow-up: assert both moving and base quantization deductions exactly in its regression test.
- [x] Original known-contact full-envelope gate FAILED for all 704 first targets. User explicitly approved supervised lift-away amendment; proceed under its different, visibly labelled contract, not as a claim the original gate passed.
- [ ] Task2 implementation and independent review.
- [ ] Task3 implementation and independent review.
- [ ] Whole-branch review and browser acceptance.
- [ ] Physical acceptance and original range-test continuation.
