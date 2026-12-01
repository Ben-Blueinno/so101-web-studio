# SO-101 Web Studio

GitHub Pages publishes `main`, the stable one-arm release. Two-arm mode is Coming soon on that site. The `dev` branch enables two-arm testing and is the integration branch for future stages. Camera and base modes remain unavailable until implemented. Release a development stage to `main` only when the user explicitly asks for that release.

For local development, check out `dev` and serve the folder with `python3 -m http.server 8000` on Mac or `py -m http.server 8000` on Windows. Open [localhost](http://localhost:8000/) in desktop Chrome or Edge. The development footer identifies the preview. Local browser programs and profiles belong to that browser origin.

The browser simulator supports Python routes, browser-local saves, and downloads. Choose **Robot mode** in **Start here**. Changing an available mode loads its matching starter after warning about unsaved edits. The right-hand viewer plays the starter, and the header shows the active mode and USB connection status. Future modes are disabled in the selector. Their Coming soon entries show requirements. Use the **Codebook** switch in **Simulation** to open Python examples and motor ranges. The 3D preview moves below the editor. The Python route parser runs locally in the browser using Pyodide.

Web Studio uses CodeMirror 5.65.21 for Python syntax highlighting and completion. Use several joint keys in the same `robot.send_action({...})` call to move them together in the simulator or through direct USB. The local bridge supports calibration and single-joint moves. After calibrating, reconnect by USB to deploy grouped moves.

Open **Start here** for arm setup, simulation and deployment. **Robot** shows a card for each arm, with Connect USB and Pose and rest buttons. Calibration and Settings have their own tabs. Arm A and B are stacked vertically in Robot, Calibration, and Settings. Each arm’s calibration controls and file editor are grouped together. The Files menu offers saved calibrations, import, new files, assignment, and archive actions. Every component has separate inputs and feedback. Each operating card has a help icon in its top-right corner. Single-follower mode shows A; two-follower mode shows both A and B. Every Python action key must name its arm, for example `A.wrist_roll.pos`. Missing arm names produce an error. Calibrate one arm at a time with both disconnected. The UI distinguishes servo-register readback from the JSON calibration file saved in this browser. A disconnected arm displays Servo settings · Not checked.

For a calibrated tabletop arm, select **Set up arm → Connect USB → Reach open pose**. Watch the checked path and compare its measured starting posture, jaw opening and fixed tabletop mount with the physical arm. Cancel on a mismatch. One confirmation covers the whole route. Clear hands and supports during the 5-second holding countdown and keep Stop within reach. Keep the page visible and computer awake. An already-aligned arm completes its first model review without motor writes. Use **Hold current pose** when needed, then **Save rest pose** explicitly. Setup preserves an existing rest.

**Recovery under supervision** checks nominal lift-away motion from shallow contact. Its full-buffer diagnostic may be negative. Ordinary steps require at least 10 mm of modeled clearance across the full motion envelope. Closest-link feedback and the model plane reference the base mounting surface. Encoder feedback cannot measure contact force. In **Test options**, the requested limits describe the checked test route. The downloaded report records measured endpoints separately. The test does not discover maximum travel.

Prefix every target key with `A.` or `B.` to choose its arm. Targets in the same call run in one step.

Two-arm example for testing on `dev`

```python
def route(robot):
    robot.send_action({"A.wrist_roll.pos": -5, "B.wrist_roll.pos": 5})
    robot.send_action({"A.wrist_roll.pos": 0, "B.wrist_roll.pos": 0})
```

Preview with your teacher, then select **Prepare deployment** and review each follower’s targets. Check both full paths and the space between the arms. The shared dual-arm preview uses the mount spacing and orientation from [XLeRobot’s ManiSkill URDF](https://github.com/Vector-Wangel/XLeRobot/blob/de51ed34cfe29ba1ca6d910a8e656fff6fd949ae/simulation/Maniskill/assets/xlerobot/xlerobot.urdf) at tabletop height. Both arms face forward, with their base origins 266 mm apart. Follower A is on the robot’s right and follower B on its left. Review both paths yourself since the preview lacks collision detection. **Stop route** stops the active step on both followers. The standalone LeRobot export supports one follower.

In **Calibration**, use **Calibrate new** to capture the midpoint and usable range on an assembled SO-101. Studio assigns the verified file to that follower. Servo settings are read from the motors during connection. The selected JSON calibration file is shown separately. To restore calibration, use that arm’s Calibration files card to import, save, and assign its JSON. Open the arm’s calibration actions menu and choose Restore saved calibration. **Settings** holds each follower’s LeRobot ID and joint directions.

The packed geometry and joint frames are adapted from the [SO-101 ROS 2 project](https://github.com/adoodevv/so101_ros2/tree/3fb5182614b8e672ab8784b2a10b50656f976c9c). The browser model quantizes the mesh coordinates and removes degenerate or duplicate triangles. See the [geometry licenses](LICENSE-so101-ros2.txt) and [mesh license](LICENSE-meshes.txt).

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
