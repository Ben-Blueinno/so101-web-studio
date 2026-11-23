# Manual positioning reference

The midpoint illustration follows the [LeRobot SO-follower homing diagram](https://github.com/huggingface/lerobot/blob/main/src/lerobot/robots/so_follower/so_follower.py): upper arm upright, forearm level, wrist pointing forward. The [SO-101 calibration guide](https://huggingface.co/docs/lerobot/so101#calibrate) asks the user to position joints near mid-travel, then move them through their travel by hand. Neither illustration proves that a particular installation is clear of obstacles.

The bundled SO-101 URDF at zero joint angles has its elbow about 0.113 m above the shoulder and wrist about 0.135 m forward of the elbow, at nearly the same height. The viewer normally adds the route HOME angles. `manualMidpointPose()` cancels those offsets before rendering, producing the intended URDF reference without relying on an old calibration or live encoder values. Its returned numbers are viewer offsets, not commands for a physical arm. Gripper opening is illustrated halfway; wrist-roll orientation is illustrative.

Calibration shows this reference before starting and while awaiting manual midpoint capture. Range capture explains the manual sweep, names all five joints, and excludes wrist roll, following LeRobot's full-turn treatment. Setup displays an open posture reference before preparing; holding, rest-save, disconnect, and restore confirmations show the last measured pose where available, with explicit instructions to support the arm where it is. If pose readback is unavailable, the image is explicitly illustrative and the user is told not to reposition until torque is confirmed off.

The renderer has no serial/API access. Illustrations neither command motion nor prove clearance, valid calibration, or a safe rest. Manual guides retain text instructions if graphics cannot load. Both arm cards use their own guide instances.

Verification: automated tests cover HOME cancellation, reference link geometry, measured support rendering, missing-readback guidance, range instructions, graphics fallback, and the existing first-use cancellation/no-preview-writes flow. Physical workflow evidence is reported separately.

Final checks: all 132 Node tests and 10 Python tests pass. JavaScript syntax and `git diff --check` pass. Independent review found no P1/P2 issues and checked reference geometry, per-arm scoping, render-only behavior, and cache integration. The graphics fallback has an explicit hidden-canvas CSS rule so its text remains visible without an empty canvas.
