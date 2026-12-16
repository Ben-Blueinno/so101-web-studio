# Simplified setup: independent student acceptance trial

Date: 2026-11-23, Asia/Hong_Kong
Revision: `166bce6`, branch `feat/simpler-arm-setup`.
Verdict: **PASS for the guided flow with fake hardware; minor usability findings remain. No real-arm acceptance claim.**

## What I actually tried

I first inspected the rendered page using the installed Chrome browser runtime and a new, agent-owned tab at `http://127.0.0.1:8769/index.html`. Requested browser ID 3 was unavailable; the runtime listed Chrome ID 1, which I used. I did not claim, reload, navigate, or close any user-owned tabs. Browser interactions were limited to Calibration navigation, opening/closing setup Help, screenshots, and a temporary 390 × 844 viewport override, reset afterward. No USB, Hold, calibration, Save rest, or Run action was clicked in Chrome. No hidden browser state was read or injected.

Desktop screenshot and DOM inspection showed one visible Connect USB action; the Connect → Prepare → Test progression; disabled arm name and all six joint choices while disconnected; and collapsed Test options, Calibration and motor settings, Results, and feedback. Help describes the new inline flow and the safety confirmations accurately. At 390px the layout becomes one column, the tabs wrap, and joint choices stay readable. Connect USB is near the bottom of the first 844px screen, after all six choices; no horizontal clipping was visible. Existing browser storage displayed an arm name and calibration filename; those were left untouched. The VM trial below used fresh storage.

I then added `tests/student-first-use.test.cjs`. It uses the same fake-bus fixture/simulation pattern as `tests/pages-arm-verification.test.cjs`, loads the actual serial/configuration/verification/hosted-arm modules in a VM, and constructs the actual `createArmVerificationUI`. It extracts the current `async prepare(target)` callback directly from `studio.js`, so Connect, config read/save, Hold confirmation, rest confirmation and rest-control navigation use the real callback body. The harness supplies DOM/viewer/confirmation/control-update stubs; USB opens only a fake bus. It does not open native serial devices.

## Exact first-use path and action count

Fresh VM storage, Arm A, testing only elbow flex:

1. Click primary **Connect USB** → primary changes to **Prepare arm**. Zero motor writes.
2. Click **Prepare arm** → configuration read and browser save occur automatically.
3. Accept **Hold current pose** → measured raw targets are written unchanged, then torque is enabled. Only registers 42 and 40 are written, once each; no gains/caps are changed. Primary becomes **Save rest pose**.
4. Click **Save rest pose** → live pose is read.
5. Accept **Save rest** → explicit saved rest is recorded. Primary becomes **Name arm**.
6. Enter `Student bench A` directly in Arm name → primary becomes **Preview test**. The optional Name arm focus button was not needed.
7–11. Uncheck shoulder pan, shoulder lift, wrist flex, wrist roll, and gripper, leaving elbow flex selected.
12. Click **Preview test** → defaults initialize and selection/settings save automatically (two backend saves on first preview); model frames play; Run test appears. No motor writes occur during preview.
13. Click **Run test**.
14. Accept **Run supervised test**, the sole confirmation for this run → simulated motion finishes at rest; report reads **Current · completed · … · rest verified**.

Count: **14 app interactions** = 5 action-button clicks + 3 confirmations + 1 name edit + 5 checkbox changes. This excludes entering the Calibration tab, optional Help, and browser/OS USB chooser interactions, which were deliberately not exercised. Keeping the default six joints would remove the five checkbox changes (9 app interactions). Backend API calls and automatic settings saves are not counted as user actions.

The unrelated Arm B was separately connected to a second fake bus solely as an isolation witness; those harness steps are not part of the student's path. Arm B received zero writes. The completed report belongs to `Student bench A`, contains only elbow-flex steps, is current, and reports verified rest. All final simulated goal registers equal the saved raw rest (2000).

## Additional acceptance checks

- Re-preview after completion works and makes no motor writes.
- Selecting wrist flex after saving an elbow-only subset invalidates Run until a fresh preview. Preview succeeds using newly available defaults; both joints persist without opening advanced options.
- Declining Hold keeps **Prepare arm** and causes no motor writes.
- Declining Save rest keeps **Save rest pose** and causes no additional motor writes.
- Stop during model preview prevents backend preview completion and leaves Run disabled; preview can be started again.
- Declining Run sends no `verification-run` request and no motor writes.
- Stop while run configuration preflight is paused produces a stopped report without any new motor writes.
- An existing saved rest with a freshly measured away pose selects **Choose rest pose**, opens hardware/rest controls, and focuses Return rest. It neither overwrites rest nor writes motors.
- Covering suites also exercise Stop during warnings, awaited telemetry and controller reads; pose drift; live calibration mismatch; failed Hold readback; bounded rest recovery; quota failure; and Python configuration/report round trips.

One initial recovery assertion used cached status immediately after moving the fake bus externally. I corrected the test to obtain a real `read-pose` before refreshing the UI, matching how the backend acquires current position. This was a harness omission, not evidence of a product defect.

## Findings and suggested changes (product left unchanged)

### P3: stale inline instructions contradict Prepare arm

After fresh Connect, the primary correctly says **Prepare arm**, but `studio-arm-verification.js:219` says: “read tuning and explicitly save a supported rest in Robot before saving test settings.” This sends a novice to an older multi-tab process. The empty-preview copy at line 217 also says “Save setup, then play the movement preview,” although Preview now saves automatically. Some secondary titles/read-helper copy retain the same older workflow wording.

Suggested change: generate short status guidance from the same `nextAction` used for the primary label, e.g. “Support the arm, then select Prepare arm”; after Hold, “Clear the movement path, then save this rest pose”; before Preview, “Name the arm, choose joints, then Preview test.” Update the empty-preview/secondary helper copy consistently. No safety behavior needs changing.

### P3: Start here adds a redundant hardware detour

The rendered Start here checklist first says **Robot — Connect A. Open Pose and rest**, then **Calibration — Connect, prepare and test A**. A student following this literally starts the old hardware workflow before discovering the new guided flow.

Suggested change: make Setup and test the first arm-onboarding route, or explicitly distinguish optional manual controls from the guided setup. Evidence: current rendered Start here DOM and `index.html:71`.

### P3 / optional polish: mobile primary is low in the card

At 390 × 844 the six single-column disabled joint choices and collapsed options precede Connect USB, which appears near the bottom of the first screen. This does not block use, but makes the next step slower to find.

Suggested change: place the current action/status above optional joint selection on narrow screens, or delay disabled choices until connected. Preserve access to Stop during motion.

No blocking functional defect, unintended preview motion, unselected-arm write, or bypass of confirmation was observed.

## Fresh verification evidence

Command:

```sh
node --test tests/student-first-use.test.cjs tests/studio-arm-verification.test.cjs tests/pages-arm-verification.test.cjs tests/arm-verification.test.cjs
```

Result: **61 tests passed, 0 failed, 0 skipped**, exit code 0, approximately 5.06 seconds. Includes **4 new integration acceptance cases**. The near-maximum report case exercised 1,970 steps and a 2,505,343-byte report, including Python validation/export.

Changes made by this trial: the new integration test file and this report only. Product files were not edited; nothing was merged, pushed, published, or installed. Existing untracked Python cache directories were present before this work.

## Limits

This is a scripted student-style acceptance trial by an independent sub-agent, not an observed human usability study. Real browser inspection covers disconnected layout/Help and narrow rendering. Connected actions, confirmation outcomes, name/joint editing, preview rendering calls and motion were exercised in a VM with fake motors and lightweight DOM/viewer stubs, not through Chrome pointer interactions. The harness accelerates simulated time and does not validate real preview smoothness, USB chooser behavior, full-browser focus/race behavior, motor inertia, electrical readback, fixture stability, collision clearance, or emergency power cutoff. Physical-arm support and availability remain unknown; supervised real-hardware validation remains necessary before treating this as a hardware acceptance result.


## Follow-up recheck of parent patch

After the initial report, the parent changed product files in the shared workspace to address the stale stage guidance and mobile action placement. Those edits are the parent's changes; this trial did not modify product files.

I refreshed only my own Chrome tab and repeated the disconnected Calibration inspection at **390 × 844**, then reset the viewport. **PASS:** Connect USB and “Connect your arm’s USB controller to begin” now appear above Joints to test, around the middle of the first screen. The action is readily visible without scrolling; the previous low-action-placement finding is resolved. I did not perform connected browser or hardware actions. Sticky Stop during a long connected page was not browser-tested.

The durable integration test now explicitly checks the updated post-Connect helper (“Support the arm, then select Prepare arm”) and post-Hold helper (“Holding is verified … save the current open pose as rest”). These pass in the same real-backend/fake-bus flow. The contradictory main inline stage guidance is resolved. Secondary tooltip/empty-preview wording described above still retains older language; the Start here detour also remains a minor finding.

Follow-up command: `node --test tests/student-first-use.test.cjs tests/studio-arm-verification.test.cjs`. **9 passed, 0 failed, 0 skipped**, exit code 0 (65ms).

## Final read-only browser resolution check

The earlier temporary trial tab had already been automatically cleaned up, so I created a new owned tab, without claiming any user tab. **PASS:** Start here now has exactly three steps — **Set up arm**, **Simulation**, **Deployment**. Clicking Set up arm opens Calibration's Setup and test card. Start here Help explicitly directs real-arm users through Connect → Prepare → Test and identifies manual calibration/tuning as optional controls. Setup Help describes automatic Preview saving and one Run confirmation. The Start here detour finding is resolved.

At **390 × 844**, Connect USB and current guidance remain visible above joint selection, with no horizontal clipping observed. I reset the viewport afterward and retained the owned tab with `markDeliverable()` showing the final Setup and test screen. No physical USB or motor actions were performed.

Source spot-check confirms the secondary read/save messages, preparation tooltip and empty-preview message now match the automatic-save flow. One rare stale phrase remains at `studio-arm-verification.js:77` (“Rest or calibration changed … Save setup and preview again”); optional wording polish is to say “Preview again to save the new limits.” This is non-blocking and outside the requested final browser path. The parent is running the final full suite; this final check did not repeat the guided motion trial or claim new test results.

## Parent final resolution

All three UX findings were addressed: stage-specific guidance, action/status above
joint controls with sticky Stop, and one Set up arm entry from Start here. Secondary
helper copy and rest-change messaging now describe Preview's automatic settings save.
Incomplete custom limits produce an error instead of silently resetting options.
Final full suites:126Node tests and10Python tests passed. The independent fake-motor
trial and390px browser recheck passed. No real arm was connected or moved for this
UX acceptance trial.
