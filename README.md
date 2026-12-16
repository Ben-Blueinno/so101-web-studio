# SO-101 Web Studio

GitHub Pages publishes `main`, the stable one-arm release. Two-arm mode is Coming soon on that site. The `dev` branch enables two-arm testing and is the integration branch for future stages. Camera and base modes remain unavailable until implemented. Release a development stage to `main` only when the user explicitly asks for that release.

For local development, check out `dev` and serve the folder with `python3 -m http.server 8000` on Mac or `py -m http.server 8000` on Windows. Open [localhost](http://localhost:8000/) in desktop Chrome or Edge. The development footer identifies the preview. Local browser programs and profiles belong to that browser origin.

Choose **Robot mode** in **Setup**. Changing mode loads the matching starter after you confirm any unsaved changes. The header shows the active mode and USB connection. **Guide** plays the starter example, and **Program** lets you write Python and simulate it offline. Open **Codebook** in Program for examples and motor ranges. The route parser runs locally in the browser using Pyodide.

Web Studio uses CodeMirror 5.65.21 for Python syntax highlighting and completion. Use several joint keys in the same `robot.send_action({...})` call to move them together in the simulator or through direct USB. The local bridge supports calibration and single-joint moves. After calibrating, reconnect by USB to deploy grouped moves.

Follow **Connect → Calibrate → Prepare → Test → Program** in Setup. In two-follower mode, use **Follower** to select the arm. Each follower keeps its own calibration, rest, profile and test options. The shared Python editor addresses an arm by its prefix, for example `A.wrist_roll.pos`. On the hardware steps, open **Torque, pose and rest** or **Motor tuning and arm profile** for the selected follower’s controls.

On a calibrated tabletop arm, choose **Connect USB** and select its controller. After Studio reads all six motors, choose **Use current calibration**. In Prepare, select **Preview open-pose route**. Watch the checked path and compare the measured starting posture, jaw opening and flat tabletop mount with the physical arm. Cancel on a mismatch. One confirmation covers the route. Clear hands and supports during the 5-second holding countdown and keep Stop within reach. Keep the page visible and the computer awake. An already-aligned arm completes its first model review without motor writes. Use **Hold current pose** when needed, then **Save reached pose as rest**. For an existing rest, review the return before moving. In Test, name the arm, select its joints and preview the checks before confirming the run.

**Recovery under supervision** checks nominal lift-away motion from shallow contact. Its full-buffer diagnostic may be negative. Ordinary steps require at least 10 mm of modeled clearance across the full motion envelope. Closest-link feedback and the model plane reference the base mounting surface. Encoder feedback cannot measure contact force. In **Test options**, the requested limits describe the checked test route. The downloaded report records measured endpoints separately. The test does not discover maximum travel.

Prefix every target key with `A.` or `B.` to choose its arm. Targets in the same call run in one step.

Two-arm example for testing on `dev`

```python
def route(robot):
    robot.send_action({"A.wrist_roll.pos": -5, "B.wrist_roll.pos": 5})
    robot.send_action({"A.wrist_roll.pos": 0, "B.wrist_roll.pos": 0})
```

Preview with your teacher, then select **Prepare deployment** and review each follower’s targets. Check both full paths and the space between the arms. The shared dual-arm preview uses the mount spacing and orientation from [XLeRobot’s ManiSkill URDF](https://github.com/Vector-Wangel/XLeRobot/blob/de51ed34cfe29ba1ca6d910a8e656fff6fd949ae/simulation/Maniskill/assets/xlerobot/xlerobot.urdf) at tabletop height. Both arms face forward, with their base origins 266 mm apart. Follower A is on the robot’s right and follower B on its left. Review both paths yourself since the preview lacks collision detection. **Stop route** stops the active step on both followers. The standalone LeRobot export supports one follower.

To calibrate a new arm, support and disconnect all connected followers. In **Calibrate**, select **Calibrate new arm**, capture the midpoint, move the joints gently through their usable range (skip wrist roll), and select **Save range**. Studio assigns the verified file to the selected follower. To use a saved JSON copy, open **Saved calibration files**, import or choose the file for this physical arm, save it if needed and select **Use for arm A** (or B). **Restore assigned calibration** writes that copy to the motors after confirmation. Select **Reconnect and read arm**, then **Use current calibration** before preparing movement.

After reconnecting, **Calibrate → Map tabletop** is optional. Give the arm profile and mounting a name, support the arm and use the confirmed **Release torque** control; keep supporting it with torque off. Mark the fixed gripper point shown in green. Gently touch that same marked point to three tabletop points at least 50 mm apart, arranged as a triangle, keeping the jaw opening unchanged. Confirm contact and hold the arm still for each capture. A fourth point is an optional check. Review the purple estimate and select **Save estimate**; each arm keeps its own map. After reconnecting, review the saved estimate and confirm that the mount and table are unchanged, or capture again.

The fitted plane is a **preview-only**, model-relative estimate. It does not verify physical alignment or clearance and does not change collision checks or make a blocked route safe. If a saved estimate becomes stale after a setup change, exporting offers an explicit choice to omit it; the saved copy stays in the browser.

The packed geometry and joint frames are adapted from the [SO-101 ROS 2 project](https://github.com/adoodevv/so101_ros2/tree/3fb5182614b8e672ab8784b2a10b50656f976c9c). The browser model quantizes the mesh coordinates and removes degenerate or duplicate triangles. See the [geometry licenses](LICENSE-so101-ros2.txt) and [mesh license](LICENSE-meshes.txt).

## Motor health and recommended tuning

After USB connection, **Servo settings** summarizes a read-only motor health check, and **Motor tuning** lists each finding. It flags arm-joint output caps below 70% (shoulder lift and elbow flex can stall short of their targets under gravity), P below 32 on those two joints, motor faults, motors at 55°C or hotter, and a supply below 6.8 V while the arm is idle. A measured trial found a 30% shoulder-lift cap stopped a 25° lift 11.6° short; 100% with P 32 settled 2.3° short ([trial notes](docs/reviews/2026-12-16-motor-strength-trial.md)).

**Load recommended values into draft** (sliders icon in Motor tuning) changes only the draft: start and active caps 100% on the five arm joints, P 32 on shoulder lift and elbow flex. The gripper keeps its caps and the other gains stay unchanged. Save and **Review and apply** remain the only steps that write servo settings, with the arm supported and torques off.

When a joint does not reach its target, the failure message adds a likely cause from the last drive feedback before the stop: drive at the output cap or at full output, supply below 6.0 V under load (normal jumper-wire holding voltage is ~6.2–6.5 V), a motor fault, or a gravity-loaded joint that settled a few degrees short. The arrival tolerance itself is unchanged.

## USB direct-target controller

Each reviewed route step sends the complete target positions once in one
synchronized write, using the same goal-position command approach as Bambot.
There is no software ramp or command-lead cap. The existing servo speed and
acceleration settings determine physical speed; this update does not write
those settings, PID gains, torque limits or protection parameters. Multi-joint
targets start together, but servos may reach their targets at different times.
The simulation illustrates the route and does not guarantee physical timing.

Encoder readings remain authoritative. All moving joints must stay within the
existing half-unit tolerance for 500 milliseconds before the next step. Sending
a command successfully does not count as reaching its target. Calibrated limits,
reviewed starting pose, stationary-joint checks, three-second no-progress checks,
and an overall timeout remain active. Active joints must remain within their
individual start-to-target intervals plus a five-unit margin (degrees, or gripper
percentage points); this is not collision checking or a speed/force limit.

Stop and failure attempt to replace active goals with fresh measured positions
and read the goal registers back, keeping torque enabled. If communication
prevents verification, Studio reports that it could not establish the hold.
Software monitoring cannot guarantee an immediate mechanical stop.

These behaviours have software regression coverage. They do not establish that
a physical servo can achieve the requested accuracy; supervised hardware testing
is still required before classroom deployment.

### Drive diagnostics

Each USB position scan reads the servo feedback block at addresses 56–70 in one
read per motor. During deployment, live feedback adds drive duty, motor phase
current, voltage, temperature and fault status. The controller retains the sampled
peak duty/current, lowest sampled voltage and observed fault bits for each moving
joint. Failed moves include these readings and measured target error in the error
message before replacing the failed goal with a measured holding goal.

Drive duty is a motor-control output, not a measurement of shaft torque. Motor
phase current is not the bench supply's input-current reading. Minima and peaks
are sampled, so they cannot exclude brief events between reads. Missing or stale
feedback is not shown as a fresh reading. Any reported servo fault fails the read;
no torque/protection/gain settings are changed by diagnostic reads.
