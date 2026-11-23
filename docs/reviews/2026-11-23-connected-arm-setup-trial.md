# Connected-arm setup trial

Status: in progress; hardware motion has not started in this trial.

## Read-only inspection — 23 November 2026, 17:05 HKT

The test agent claimed the existing local Web Studio Chrome tab at
`http://127.0.0.1:8769/index.html`. It did not reload the page, disconnect USB,
change settings, enable torque, or send a movement command.

The tab showed an older first-use interface with separate Connect USB,
Calibration, Motor tuning, Hold pose and Save rest controls. It had not yet
loaded the simplified Connect → Prepare → Test interface in the current dev
checkout.

Observed state:

- Mode: one tabletop follower; Arm A displayed as connected.
- Robot: **Holding torque · Away from rest**.
- Assigned calibration: `follower-A-usb-1795422179283.json`.
- Calibration status: saved to this follower and verified on all six motors.
  This filename differs from the calibration in the older hardware journal;
  the discrepancy alone does not establish a calibration fault.
- Existing historical movement report: failed, 11/48 commands; rest not
  verified. Shoulder lift measured 8.53° against an 8.00° target (0.53° error).
  Its recorded peak drive was 18.2%, peak phase current 143 mA, minimum voltage
  7.10 V, and faults 0. These are historical results, not a new test.
- Last displayed pose: pan 9.54°, lift 8.62°, elbow 5.89°, wrist flex 1.80°,
  wrist roll 1.27°, gripper 49.52%.

The agent selected **Read arm A pose** once. The fresh read failed with:

> Servo 3 did not respond. Check arm power, cabling, and the selected USB port.

The displayed angles must therefore be treated as stale. No automatic retry
or movement followed. Holding torque may still be active despite the failed
read, so physical support is required before disconnecting or reloading.

The existing Python source was read without editing and retained:

```python
def route(robot):
    robot.send_action({"A.wrist_roll.pos": -5})
    robot.send_action({"A.wrist_roll.pos": 0})
```

## Pending physical workflow

1. Confirm the arm is physically supported before disconnecting/reloading the
   rendered manual-pose guide.
2. Restore healthy USB communication and obtain a fresh six-joint pose and
   calibration readback. Do not treat the historical UI state as live evidence.
3. If performing a new calibration, have the user match the rendered midpoint
   and sweep the required joints by hand with torque off. The agent cannot
   perform these manual actions or infer completion without confirmation.
4. Read back and verify calibration, then prepare an open posture away from
   the bench/support, review Hold current pose, and explicitly save the new
   clear rest pose.
5. Preview small one-joint tests, warn before movement, monitor actual encoder
   feedback, and verify each return to rest before the next joint. Preserve
   the 0.5°/500 ms criteria unless the user explicitly changes them.
6. Expand the reviewed working limits progressively only after small tests
   pass. A complete workspace or mechanical-endpoint test has not been run.
   Stop on failed tracking, unexpected drift, contact, fault or communication
   loss. Previous bench/support contact is not evidence for increasing gains.

No physical calibration, new rest capture, movement, gain change, or full-range
verification has been completed by this trial so far.

## Supported disconnect

After the user confirmed **Arm supported; disconnect and update**, the agent
used Robot → Disconnect arm A and accepted the support reminder. Studio
reported **Browser simulator**, **0 of 1 connected**, and **Disconnected**.
The previous Servo 3 error remained displayed. The UI confirms the connection
was released, but it does not provide fresh torque-register evidence; keep the
arm supported. The agent did not reload pending completion of the new guide.

## Rendered guide and updated connection entry

After the parent confirmed the guide was ready, the agent reloaded the
supported, disconnected tab. Calibration now showed the simplified
Connect → Prepare → Test interface and a rendered **Midpoint reference · place
by hand**. The model visibly has an upright upper arm, level forearm pointing
away from the base, and partly open gripper. The caption distinguishes this
reference from measured feedback and from a movement command, asks for torque
off and support, and cautions against forcing a joint or copying angles from
an old calibration.

The guide was visually inspected at the default desktop viewport and a
390 × 844 mobile viewport. The mobile document width was 375 px within the
390 px viewport; the guide and caption remained visible without horizontal
overflow. The temporary viewport override was reset afterward.

Screenshots: `/tmp/so101-midpoint-guide.jpg` and
`/tmp/so101-midpoint-guide-mobile.jpg`.

The agent then selected Setup and test → Connect USB. The page remained at
Browser simulator with the connect control busy, pending the user's native
Chrome USB serial chooser selection. The agent cannot select the controller
through the page DOM. No calibration write, Hold or movement was sent.

## Healthy reconnect and calibration preparation

The user selected the controller. Studio connected Arm A with **Torque hold
not verified**. A fresh Read arm A pose succeeded: **Read all six joints and
updated the 3D starting pose**. It showed pan 9.54°, lift 8.62°, elbow 5.80°,
wrist flex 1.80°, roll 1.27°, gripper 49.52%. The previous single Servo 3 timeout
did not recur during this fresh read. No holding torque was enabled by the
agent.

With the user's support confirmation still in effect, the agent warned about
connection release, disconnected through Robot's support confirmation, and
opened Calibration → Calibrate new. The rendered midpoint model was visible
inside the calibration confirmation itself; screenshot:
`/tmp/so101-midpoint-dialog.jpg`. After Start calibration, Chrome required a
separate controller selection for the calibration session. The workflow is
waiting for that native chooser selection before midpoint capture. No
midpoint has been captured and no ranges have been recorded by this trial.

## Calibration midpoint handoff

On resuming after the user selected the controller, the page had reached
**Capture midpoint** with the instruction to support the arm and place all six
joints near the middle of usable travel. This phase follows the calibration
backend's verified torque-off writes for all six motors. The rendered midpoint
reference remained visible; current screenshot:
`/tmp/so101-midpoint-current.jpg`.

The agent did not select Capture midpoint. The workflow is waiting for the
user to physically match the reference and confirm that midpoint is ready.
The agent cannot infer manual placement from the continue instruction.

After the user explicitly confirmed **Midpoint ready; capture it**, the agent
selected Capture midpoint. Capture succeeded and Studio advanced to Save
range. Initial recorded ranges were 2047–2047 for shoulder pan, shoulder lift,
elbow flex, wrist flex and gripper. Studio instructed a gentle manual sweep
through usable travel, skipping wrist roll, followed by a return to a supported
pose. The agent is waiting for the user's sweep completion before Save range;
no motor movement was commanded.

## User-completed range save

After the user reported finishing range calibration, the agent inspected the
existing tab before attempting any write. It was already complete, with
**Calibration saved to this follower and verified on all six motors** and new
assigned file `follower-A-usb-1795427231738.json`. The user had completed Save
range; the agent did not repeat it.

The agent opened this file through Files → Saved calibrations → Open selected
calibration file and read the visible JSON. All drive modes were zero:

| Joint | ID | Homing offset | Raw minimum | Raw maximum | Span |
| --- | ---: | ---: | ---: | ---: | ---: |
| Shoulder pan | 1 | -1844 | 1869 | 2365 | 496 ticks / 43.60° |
| Shoulder lift | 2 | -1258 | 820 | 3230 | 2410 ticks / 211.87° |
| Elbow flex | 3 | 906 | 825 | 3151 | 2326 ticks / 204.48° |
| Wrist flex | 4 | 1794 | 844 | 3199 | 2355 ticks / 207.03° |
| Wrist roll | 5 | -2016 | 0 | 4095 | Full encoder range |
| Gripper | 6 | 1387 | 1430 | 2898 | 1468 ticks |

All five manually recorded ranges cross midpoint 2047. Shoulder pan's captured
43.60° span is substantially narrower than the older record; this may be an
intentional usable range or an incomplete sweep. It does not establish full
mechanical travel and must not be expanded automatically. The other captured
joint spans are not proof of collision-free motion in every posture either.

The physical arm name remained **right arm**. The agent selected Connect USB
for normal follower use and retained the tab at Chrome's controller chooser.
No Hold, movement, tuning change or new rest capture followed calibration.
The old saved rest and historical tests must not be treated as verified under
these new calibration values.

## Post-calibration read and incomplete pan sweep

The user completed normal USB connection. The agent verified the assigned
file remained `follower-A-usb-1795427231738.json` and selected Read arm A pose.
All six joints responded and Studio updated the 3D starting pose: pan -12.84°,
lift -104.79°, elbow 97.05°, wrist flex -5.23°, wrist roll -0.04°, gripper
0.20%. Studio reported **Torque hold not verified**. This folded posture near
the recorded ends was not saved as a new rest pose. The preview was captured
at `/tmp/so101-postcalibration-preview.jpg`; the Python source was unchanged.

The user confirmed that the full usable shoulder-pan sweep had been missed.
Therefore, the 43.60° pan range is an incomplete capture, not a validated
physical travel limit. A new full manual calibration was authorized. The
workflow paused for current support confirmation before releasing the normal
USB connection. No gain changes, synthetic endpoint values, Hold or physical
movement commands were used to compensate for this incomplete capture.

After the user confirmed **Arm supported; restart calibration**, the agent
completed the supported disconnect and selected Calibrate new → Start
calibration. The midpoint model was shown again in the confirmation. Chrome
opened the native serial chooser for the new calibration session; controller
selection is pending. No second midpoint was captured yet. The previous
calibration remains available as its separate browser file.

The user selected the controller and the second session reached Capture
midpoint, confirming the verified torque-off prerequisite had succeeded.
The rendered midpoint reference was visible again. The agent is waiting for
the user's actual manual midpoint-positioning confirmation before capture.

## Second calibration saved by the user

The user next reported **range saved**. Read-only inspection showed that the
user had completed midpoint capture, manual sweeps and Save range between
agent observations. The agent did not witness or repeat those actions. Studio
reported calibration saved to the follower and verified on all six motors;
the assigned file was now `follower-A-usb-1795427919564.json`.

The agent opened this latest file through the visible Files library:

| Joint | ID | Homing offset | Raw minimum | Raw maximum | Span |
| --- | ---: | ---: | ---: | ---: | ---: |
| Shoulder pan | 1 | -1816 | 869 | 3040 | 2171 ticks / 190.86° |
| Shoulder lift | 2 | -1236 | 808 | 3205 | 2397 ticks / 210.73° |
| Elbow flex | 3 | 893 | 898 | 3096 | 2198 ticks / 193.23° |
| Wrist flex | 4 | 1752 | 890 | 3232 | 2342 ticks / 205.89° |
| Wrist roll | 5 | -2015 | 0 | 4095 | Full encoder range |
| Gripper | 6 | 1375 | 1475 | 2899 | 1424 ticks |

All drive modes were zero, IDs were 1–6, and the five manual ranges crossed
2047. Pan's recorded span increased from the incomplete 43.60° to 190.86°.
This is recorded calibration travel, not proof that a commanded sweep is
collision-free in every arm posture. The previous calibration file was
retained; no endpoint values were synthesized or extended by the agent.

The agent selected normal Connect USB and retained the native controller
chooser for user selection. Fresh pose read, a new clear supported rest pose,
Hold verification and movement checks remain pending under the latest
calibration. No physical movement command or gain change has been sent.

The user completed normal USB connection under the second calibration. The
agent's fresh Read arm A pose succeeded for all six joints and updated the
3D starting pose: pan -95.34°, lift -72.31°, elbow 96.53°, wrist flex -102.24°,
wrist roll -0.22°, gripper 97.96%. The assigned file matched the second
calibration. Holding torque remained **not verified**; the agent did not
enable it. This posture is near several recorded ends and was not accepted
as the new open rest. The open-rest reference and measured preview were
captured at `/tmp/so101-corrected-calibration-preview.jpg`. The Python route
remained unchanged. Manual supported open positioning and another fresh
read are required before Hold/rest preparation or movement testing.

## Supported open-pose read

The user reported holding the arm in the intended rest posture and requested
a per-motor check against the rendered open reference. The agent read the
actual pose without enabling Hold, saving rest or moving a motor. All six
responded under `follower-A-usb-1795427919564.json`: pan 5.32°, lift 2.77°,
elbow 5.80°, wrist flex 2.99°, wrist roll -0.13°, gripper 39.89%. Pan changed
slightly from the preceding displayed 5.14°, consistent with a hand-supported
pose. Studio still reported **Torque hold not verified**.

The measured preview and open reference were captured at
`/tmp/so101-supported-open-pose.jpg`; Python source was preserved. A match
within the newly requested ±0.5% reference tolerance has not been claimed.
The reference mapping and comparison feature are being reviewed separately.
No saved rest or movement-test result was produced by this read.

## Loading the live midpoint checker

With the arm still supported, the agent disconnected through Robot's support
confirmation and verified zero connected arms before reloading. DOM script
URLs confirmed the new `2026.11.23-first-use-alignment-r1` build, including the
midpoint comparison and live UI modules. No Hold, rest save or movement was
enabled during this update.

The first automatic test could not obtain a normal USB session. Despite the
user reporting a selection, the actual tab still showed Browser simulator
and zero connected arms. A single observed Robot → Connect USB attempt
returned **No USB port was selected**. The agent stopped retrying and handed
the complete in-page Connect USB plus native controller-selection sequence
to the user. This is a browser chooser handoff failure, not a failed motor
position read or evidence of a servo fault. Live alignment/highlight acceptance
has not yet been verified on hardware.

## Connected-tab discrepancy and unexpected concurrent operation

After another user report of Connected, the inspected review tab
`1016288369` still showed zero connected arms and No USB port was selected.
The agent listed same-platform tabs rather than opening another serial port.
The recently active local tab `1016288373` was connected to Arm A. Its DOM
showed **Moving / verifying arm A · 0/48 commands**, with a Stop control and
shoulder-pan goal 4.79°, measured 4.62°, error 0.18°, drive 2.2%, 7.20 V,
0 mA and fault zero. This test had not been started by the agent.

The agent warned that it would stop the unexpected run, but its Stop click
could not find the control: the page changed before the click resolved.
Therefore **Stop was not confirmed delivered**. A subsequent read showed
Robot → Holding torque · At rest, a Save rest confirmation dialog open, and
pose pan 4.79°, lift 2.95°, elbow 4.13°, wrist flex -0.44°, roll -0.13°,
gripper 39.89%. The preceding status said the current position had been saved
as rest. These observations indicate concurrent user activity; they do not
establish the outcome of the observed movement test.

DOM asset URLs in the connected tab confirmed `first-use-alignment-r1`; the
earlier assumption that it might be an older build was corrected. The agent
did not accept or dismiss the open Save rest dialog, disconnect, change Hold,
change gains or command a movement. Screenshot:
`/tmp/so101-connected-user-tab-state.jpg`. The workflow paused to coordinate
exclusive control of the connected tab before further read-only acceptance.

## Supported update to alignment r2

The user explicitly confirmed **Arm supported; disconnect and load update**.
Fresh tab inspection showed the previously connected tab `1016288373` had
been closed. The review tab `1016288369` was now the actual connected owner,
showing Torque hold not verified and the latest calibration. The agent did
not assume that closing the other tab had released physical torque.

Using the fresh support authorization, the agent disconnected the actual
owner through Robot's confirmation, verified Arm disconnected / zero
connected arms, and reloaded that same tab in place. DOM script URLs confirmed
`2026.11.23-first-use-alignment-r2`. The Robot tab was left visible with Connect
USB for the user's own click and native controller selection. No additional
Studio tab was created, no rest was overwritten, and no Hold, movement or
gain change was sent. The latest calibration remained assigned.
