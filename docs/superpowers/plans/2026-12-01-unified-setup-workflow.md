# Unified student setup implementation plan

> Use subagent-driven-development with root review at each checkpoint.

**Goal:** A coherent Connect → Calibrate → Prepare → Test → Program workspace that reuses existing hardware and Python behavior.

**Architecture:** A pure per-arm workflow state derivation plus a DOM adapter compose existing controls. Existing hostedArm and safety kernels remain authoritative. Program moves original editor/simulation/deployment nodes rather than recreating them.

**Stack:** Plain browser JS, HTML/CSS, Node node:test VM harness, Python unittest, isolated FAKE USB server and Chrome UI verification.

## Global constraints

Preserve all existing persistent keys and rest/config identities. Preserve 0.50-unit stationary tolerance, 500 ms hold, bench registration/clearance, fresh movement fingerprints and Stop epochs. No hardware/backend safety relaxation or automatic calibration/tuning/rest writes. Every calibration arm must be disconnected per existing protocol. Feature branches integrate into local dev only; no main, push or publishing. Native hardware/browser is root-only.

## Task 1: Setup workflow and integration

Files: new setup-workflow.js/studio-setup-workflow.js (combine only if boundary remains clear), tests/setup-workflow.test.cjs, tests/studio-setup-workflow.test.cjs; modify index.html, studio.css, studio.js, studio-arm-verification.js, tests/student-first-use.test.cjs, tests/studio-arm-verification.test.cjs, tests/studio-deployment.test.cjs as needed.

- [x] Write failing behavior coverage for per-arm derivation: disconnected; connected/unreviewed calibration; accepted calibration; fresh Prepare route; rest explicit save; Test; completed/current report → Program. Reconnect and identity/profile change reset transient acknowledgement without deleting data.
- [x] Add distinct recoveries for calibration rejection, file mismatch, current/rest range error, USB failure and EEPROM lock, retaining original error rather than blindly recommending calibration. Every disconnected state has working connect/calibration choices; while B connected, A calibration recovery explains B must disconnect and exposes existing B support-confirmed disconnect.
- [x] Mount unique existing controls into one setup workspace. Use numbered native-button stages and a labelled arm selector; only selected arm's setup visible while idle, independent A/B state/drafts. Keep original IDs/handlers and tests invoking actual callbacks.
- [x] Connect performs existing USB protocol. Use current calibration acknowledges only validated connection; selecting files is separate from restore. After midpoint/range or restore, require fresh connection. Never change the backend calibration ownership contract.
- [x] Prepare/Test use existing createArmVerificationUI/openPose. Show one clear primary next action, existing reviewed token and confirmation semantics. Test success offers Program while allowing explicit retest. Preserve first_open_rest fresh-read save path and separately reviewed saved-rest recovery.
- [x] Keep torque/rest/tuning available in setup disclosures. Expose durable failure/stop text and fresh-preview recovery; status polling cannot overwrite the diagnosis. Cancel/Stop invalidates preview; no automatic retry.
- [x] Compose existing program editor and simulation/deployment review into Program step; keep offline practice and Codebook/save/import/export. selectView/updateControls must cooperate with legacy tab IDs and no hidden deployment preview during setup run.
- [x] Define a movement owner and prevent arm/step/mode/maintenance/editor changes from hiding movement. Compact sticky preview+Stop for open pose, test, rest return, Python run, including preview/preflight/countdown. Render measured rest-return telemetry in visible setup canvas, not only hidden Program viewer.
- [x] Fix existing inconsistent asset versions with one new version across Studio/core/compiler/worker. No stale cached module mixture.
- [x] Run focused Node tests; record failing tests before implementation and passing after. Use meaningful behavior tests for normal setup, reconnect, missing calibration, stopped/failed movement, hidden-arm/motion locks, durable diagnostics, existing saved data and program reuse.
- [x] Self-review and commit; write report /tmp/so101-unified-workflow/implementation-report.md with commits, exact test results and limitations.

## Task 2: Independent review and fixes

- [x] Root inspects source/diff and validates focused behavior. Independent reviewer checks both spec and quality, identity changes, duplicate node IDs, focus/mobile/motion ownership and transient token safety. Use reviewed range 3e43bc9..HEAD and recorded report, not only last commit.
- [x] Implementer resolves findings with covering tests; reviewer rechecks. Root accepts only no unresolved material findings.

## Task 3: Simulated browser acceptance and integration

- [x] Root uses dedicated FAKE USB origin 8784 and confirms native serial/bridge denied. Walk normal short route and already-open, explicit hold/rest, test return, Program simulation/deployment; reconnect; deep refusal; tracking failure; Stop/resume; calibration recovery; both modes; keyboard and mobile.
- [x] Fix discovered defects and rerun covering checks. Add fixture support only if needed, preserving production isolation and no fake entry in normal index.
- [x] Run all Node tests with Node24 and serial concurrency/180000ms test timeout; Python tests with bytecode disabled; JS syntax and git diff --check. Report baseline cache mismatch as fixed only on actual pass.
- [x] Commit review evidence; merge feature into local dev with --no-ff and verify merged tree/tests. Keep main hash b8934e173da3722c6ee68a81eb3884fdb874660d unchanged.

## Task 4: Separately warned supervised hardware checkpoint

- [x] Read decisive recorded shoulder sample before retry. Six ticks corresponds 0.52747°; preserve 0.50° gate and do not infer shoulder load from gripper feedback.
- [x] User already confirmed supported/stable; old page shows disconnected but disabled controls require resolving any pending chooser before reload. Establish idle disconnected session before loading reviewed dev and preserve browser source/storage.
- [ ] Warn before physical movement, inspect fresh calibration/raw/torque and model alignment/clearance under supervision. Do not claim physical model registration from encoder data alone.
- [ ] Perform only reviewed bounded actions with live feedback and Stop. Any tracking or clearance failure stops physical checkpoint; do not tune/retry to force pass. Record measured results, safe terminal state and limitations. If required user physical/chooser input unavailable, leave clear handoff after completing unaffected software work.


## Checkpoint outcomes

- Mapping and design were approved before implementation: spec `3e43bc9`, plan `9d7cbb2`.
- Implementation `acf0ea3`, fixture `f367f97`, review fix `d6854ce` and test-only repair `c0084e2`. Root reviewed the submissions; independent specification and quality review approved all six fixes.
- Root browser acceptance covered 48/48 joint checks with rest verified, 2/2 Python moves, reconnect/history, dual adapters, mobile Stop/resume, manual calibration/restore, clearance refusal and tracking errors. See `docs/reviews/2026-12-01-unified-workflow-browser-acceptance.md`.
- Integrated into local dev at `494cdaa`; the merged tree matched the reviewed feature tree. The final merged suite passed 363/363 Node and 12/12 Python tests. All 27 JavaScript syntax checks and whitespace checks passed. Main and Pages are unchanged.
- The real arm connected after the user selected its native controller. Fresh raw pose: 2157/1368/2971/2640/1580/1594 in motor order. The read-only route was refused: nominal model estimate −6.247 mm, conservative estimate approximately −22.6 mm, model match unverified. The physical checkpoint stopped on this clearance failure. No torque or motion command, calibration/rest/tuning change, or forced retry occurred.
- Physical movement acceptance remains unchecked above because no executable route was offered. The arm remains connected with torque unknown; the user was told to keep it supported, and the refusal remains visible. See `docs/reviews/2026-12-01-unified-workflow-real-arm.md`.
