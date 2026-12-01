# Bench-aware Open Pose Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** Automatically reach the open pose around a fixed tabletop, including a checked lift-away route when feasible, without making hand positioning the normal workflow.

**Architecture:** A pure shared geometry kernel computes calibrated FK and analytic swept tabletop bounds. A bounded single-joint planner consumes those bounds. The existing USB controller and UI share the same checked plan, registration fingerprint and measured feedback.

**Tech Stack:** Existing browser JavaScript/WebGL, native Web Serial, bundled SO-101 URDF/mesh data, Node node:test and existing Python tests. No new browser package installation, bridge or simulator.

## Global Constraints

- Approved spec: docs/superpowers/specs/2026-12-01-bench-aware-open-pose-design.md; user approved implementation in this chat on 1 December 2026.
- Work only in the managed worktree on feat/bench-aware-open-pose, based on dev plus the approved design. No main changes, publication or force push.
- No subagent may access browser/serial hardware or command physical movement. Root owns supervised hardware actions.
- Keep LeRobot numerical units, user Python code, calibration, gains/caps and saved rest unchanged.
- One confirmation for the complete rendered route; actual-feedback monitoring, warnings and Stop remain.
- Preserve 0.5-unit arrival tolerance/500 ms and 2.5-unit planned/3-unit actual step ceilings. Account for the current 5-degree active path corridor; never silently remove it to find a path.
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

**Files:** Create bench-planner.js and tests/bench-planner.test.cjs; modify open-pose.js and tests/open-pose.test.cjs. Depends on Task1 gate passing.

**Interfaces:** `buildBenchPlan(configuration, startRaw, targetRaw, registration, geometry, options)` returns `{outcome, steps, minimum_clearance_m, closest_link, profile_fingerprint, reason}`; outcome is `checked` or `no_checked_route`. Each step preserves `{joint,raw_target,target,expected_raw}` and adds checked swept bounds and `kind` (`ordinary`/`lift_away`). `buildOpenPosePlan` uses this planner for physical plans, returning the complete reference/expected/criteria fields consumed by the existing runner.

- [ ] Add red regression tests for wrist-first failure versus checked raised route, a necessary temporary detour of an already-aligned joint, deterministic search budget exhaustion, raw-limit rejection, deeper contact rejection, and unknown gripper registration rejection.
- [ ] Implement deterministic goal-directed ordering, raised waypoints and bounded search. Every graph edge uses Task1's whole-path check. Emit one-joint steps no larger than the existing planning ceiling. No fallback to the old unchecked reverse joint order.
- [ ] Verify each produced plan from its actual start through its final pose with independent rechecking, including all lift-away constraints and final all-six midpoint-band tests.
- [ ] Run `node --test tests/bench-planner.test.cjs tests/open-pose.test.cjs` and commit. Report API and measured search cost for the recorded case. Independent spec/quality review before Task3.

## Task 3: USB enforcement, canonical previews and student workflow

**Files:** Modify pages-arm.js, pages-serial.js, midpoint-reference.js, so101-viewer.js, studio-open-pose.js, studio-arm-verification.js, studio.js, index.html, arm-config.js only where needed; add focused integration/UI tests in the existing named test files. Update help/README and a live acceptance report.

**Interfaces:** Existing open-pose prepare/previewed/run/status/cancel actions remain. Prepare returns checked plan plus current and route model poses, scene/registration identity, closest link, clearance and one-time registration review needs. Run requires the exact offered token/fingerprint and explicit confirmation; registry persistence changes no servo tuning. USB motion entry points call the shared bench checker; abort holds at actual positions remain possible without commanding a new path.

- [ ] Add red integration tests: changed calibration/directions/scene/start invalidates offer; unknown registration requires preview review; no checked route means zero goals/torque writes; Stop before/after queued reads; later range excursions/returns/Python deployment cannot bypass the bench check.
- [ ] Make all measured previews use the same canonical physical registration while keeping Python/LeRobot units unchanged. Render the actual tabletop plane, closest geometry and active motor. The explicit jaw-angle reference must remain separate from UI percentages.
- [ ] Keep one Reach button and one route confirmation. Its first-use review compares actual pose to the rendered pose without asking hand positioning. Show minimum checked clearance and any lift-away label; preserve 5-second holding countdown, per-edge warning, Stop and final measured verification.
- [ ] Recheck fresh all-six positions, bounds, scene and configuration before holding and every edge. Never retry/replan automatically after tracking failure. Protect range excursions, rest returns and direct Python route deployment with the same validator; identify rejected user-code steps without editing their code.
- [ ] Update Start/help text for this single-arm dev stage, bump all first-use asset cache tokens coherently, and distinguish model checks from observed physical acceptance. No public publication.
- [ ] Run the full Node suite, existing Python suite and `git diff --check`. Review the whole branch independently. Test in browser with fake USB before any real arm movement.
- [ ] Root performs a separately warned real trial only when geometry/controller feasibility and registration are supported. Record measured feedback, outcome and remaining original six-joint range goal. Never claim a successful real automatic reach from tests or a blocked route alone.

## Progress ledger

- [x] Baseline checked: all 237 Node tests passed in the managed worktree.
- [ ] Task1 implementation and independent review.
- [ ] Known contact-case feasibility gate passed.
- [ ] Task2 implementation and independent review.
- [ ] Task3 implementation and independent review.
- [ ] Whole-branch review and browser acceptance.
- [ ] Physical acceptance and original range-test continuation.
