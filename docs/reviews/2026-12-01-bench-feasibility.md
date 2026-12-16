# Arm A tabletop feasibility, 1 December 2026

**Gate failed under the current controller contract.** For each recorded start, all 352 bounded single-joint first targets admit an integer encoder state that deepens contact of the fixed gripper in the registered rotary model. No ordering, smaller initial step, or temporary detour can eliminate that first-edge witness. Automatic reaching from the reported contact remains unresolved. This was an offline check.

## Measurements and geometry

The fixture reproduces the supplied Arm A calibration, directions, motor settings and two observations byte for byte. The operator reported contact at the first observation. The second was a supported, torque-off reading after repositioning. Its physical contact status was not observed by this check. Directions are configured +1. Physical rotary alignment, base mounting and jaw reference still need verification.

The minimum transformed base-mesh Z places the nominal plane at −2.40026 mm. All moving link visuals, including motors, the fixed gripper and moving jaw, are checked. At the reported start the fixed gripper reaches model Z −4.00952 mm, or −1.60926 mm relative to the plane. At the supported reading its relative clearance is −2.62881 mm. Both fixed-gripper values are independent of jaw angle. Under the illustrative legacy jaw mapping, the moving jaw has +4.15 and +12.45 mm clearance respectively.

All six stationary joints at exactly their measured readings are included in each counterexample except the one joint named in the witness. A lower fixed-gripper minimum than its initial negative minimum entails deeper penetration at an offending region or new contact elsewhere. An admissible intermediate state suffices to disprove the guarantee. The controller need never stop or reverse the commanded joint in normal operation for the mathematical objection to apply.

Each arm direction allows 28 ticks per 2.5-degree increment. Each gripper direction allows 36 ticks per 2.5 percentage points. The script computes an analytic sweep for each of the 704 individual targets across both starts. The table lists the longest step in each direction, ordered negative then positive. Clearances are in mm. “End” is nominal fixed-gripper clearance. “Sweep” is the global nominal minimum. “Bound” includes the full controller corridor and the illustrative profile. The final column gives one common counterexample for both directions and every smaller raw target in that row.

### Reported contact

| Active joint | End − / + | Sweep − / + | Bound − / + | Witness joint, raw, clearance |
|---|---:|---:|---:|---|
| shoulder_pan | -1.61 / -1.61 | -1.61 / -1.61 | -19.18 / -19.18 | shoulder_lift, 2011, -2.439 |
| shoulder_lift | 3.17 / -6.16 | -1.61 / -6.16 | -33.59 / -39.54 | shoulder_lift, 2062, -10.489 |
| elbow_flex | 2.38 / -5.16 | -1.61 / -5.16 | -32.08 / -36.88 | elbow_flex, 2530, -8.277 |
| wrist_flex | -2.62 / -0.30 | -2.62 / -1.61 | -24.12 / -23.77 | wrist_flex, 2704, -3.326 |
| wrist_roll | -1.61 / -1.61 | -1.61 / -1.61 | -22.50 / -22.50 | shoulder_lift, 2011, -2.439 |
| gripper | -1.61 / -1.61 | -1.61 / -1.61 | -24.36 / -23.41 | shoulder_lift, 2011, -2.439 |

### Supported torque-off reading

| Active joint | End − / + | Sweep − / + | Bound − / + | Witness joint, raw, clearance |
|---|---:|---:|---:|---|
| shoulder_pan | -2.63 / -2.63 | -2.63 / -2.63 | -20.20 / -20.20 | shoulder_lift, 1750, -3.248 |
| shoulder_lift | 0.90 / -6.08 | -2.63 / -6.08 | -28.19 / -30.55 | shoulder_lift, 1801, -9.324 |
| elbow_flex | 2.09 / -7.06 | -2.63 / -7.06 | -31.10 / -33.89 | elbow_flex, 2780, -11.075 |
| wrist_flex | -2.96 / -2.15 | -2.96 / -2.63 | -23.34 / -23.34 | wrist_flex, 2637, -2.987 |
| wrist_roll | -2.63 / -2.63 | -2.63 / -2.63 | -23.51 / -23.51 | shoulder_lift, 1750, -3.248 |
| gripper | -2.63 / -2.63 | -2.63 / -2.63 | -24.43 / -24.43 | shoulder_lift, 1750, -3.248 |

## How the witness applies to every step

From the contacted start, nominal negative shoulder lift raises the fixed gripper from −1.609 to +3.17 mm and negative elbow flex raises it to +2.38 mm. Wrist flex toward the midpoint lowers it. Under the existing two-sided guard, positive shoulder lift by 56 ticks is admitted even for a negative shoulder goal, starting at the exact reviewed reading. Fixed-gripper clearance then reaches −10.489 mm. Positive elbow flex by 56 ticks gives −8.277 mm. With pan, roll or jaw active, +5 inactive shoulder-lift ticks are admitted while the active joint remains at its starting reading. That gives −2.439 mm. Every witness is inside the actual raw calibration and the model's joint limits. The script checks those conditions before accepting it.

The guard in pages-serial.js permits at least one tick and otherwise rounds five controller units down. For this calibration that is 56 rotary ticks (4.923 degrees) or 73 jaw ticks (4.990 percentage points). Inactive drift at 0.5 units admits 5 rotary or 7 gripper ticks. Arrival and the 500 ms hold constrain the end of a step. They do not establish a one-sided start. The witnesses use exact integers permitted by the guard and need no extra allowance for registration, tracking, mounting or encoder quantization. The choices of diagnostic jaw reference and illustrative physical allowances cannot remove these fixed-gripper witnesses.

The shallower of 3 mm and the declared registration/geometry uncertainty limits the recovery band. For example, with the illustrative 1 mm vertical mounting error plus 0.693 mm each for moving geometry and mounting-surface quantization, that geometric band is at most 2.386 mm. The supported reading is below that illustrative band even nominally. The reported contact fits the illustrative nominal band but fails the swept no-deepening requirement even with perfect tracking and a precisely known plane. The conservative static lower bounds are −10.47 and −11.49 mm with the full illustrative profile. Uncertainty values in this report have no physical sign-off.

A guard on sampled feedback does not establish a bound on motion between samples or after a stop request. A new controller/reference design would need measured, load-specific limits on reverse travel at startup, holding drift of every inactive joint, encoder error, backlash, latency and stopping travel. A proof would need to include their simultaneous effects at each potentially contacting region. One-sided commands, delay reduction or smaller increments alone do not establish those limits. Verify physical rotary alignment, fixed mount/bench plane, shape tolerances, jaw angle at 2047, transmission ratio and directions before using a measured pose for physical decisions. The model covers a flat plane only. Cables, clamps, obstacles and self-collision require separate evidence.

## Kernel interfaces

Load so101-route-settings.js and so101-viewer.js for the existing pure column-major matrix routines, plus the bundled model script and bench-geometry.js. No DOM, canvas, WebGL or USB object is created by the kernel.

- `benchRawPose(raw, calibration, directions, registration)` returns `{angles_rad, model_pose}`. The first object contains absolute URDF radians. The second is compatible with the existing viewer (five offset angles in degrees and jaw aperture as percent of the URDF angle interval). Inputs use the six existing joint names. Raw values must be integers inside inclusive calibrated bounds. Each calibration entry supplies integer `range_min` and `range_max` within 0…4095 containing 2047. Each direction must be +1 or −1.
- Registration has two required finite numbers. `jaw_at_2047_rad` is within the bundled jaw limits. `jaw_rad_per_motor_rad` is positive. Direction provides the sign. Servo delta uses `(raw−2047) × 2π/4095`. Only jaw geometry multiplies the signed delta by this ratio and adds the explicit reference. A missing or out-of-range jaw angle throws. The offline diagnostic derives its reference from the legacy 50% angular midpoint and its ratio from the legacy normalized slope. Neither is a measurement.
- `createBenchGeometry(model, routeSettings)` returns a frozen interface `{bench_z_m, pose, sweep}`. Each instance decodes each named packed mesh once and privately retains transformed, deduplicated vertices and ancestor radii. It uses the supplied route settings for angular limits. It exempts the fixed base from moving clearance.
- `pose(anglesRad, profile)` requires a finite absolute radian angle for each model joint. `profile.mount_error_m` covers vertical plane/mount registration error over the workspace. `profile.extra_mesh_error_m[link]` supplies any additional shape error per moving link. `profile.tracking_rad[joint]` supplies additional absolute angular error per joint beyond monitored feedback, including physical/reference error as applicable. All are required, finite and nonnegative. The illustrative profile uses 1 mm, 0 mm and 0.25 degrees respectively. Missing bounds throw.
- `sweep(startAnglesRad, joint, endAngleRad, profile, envelope)` additionally requires the active joint name, finite absolute target in radians and `envelope = {calibration, registration}`. It uses the gripper's calibrated span and angular ratio to translate percent to physical angle. For checked execution the caller must use the same calibration/registration as raw conversion. Persistence, fingerprinting and readback validation belong to the controller integration.
- Both methods return `{minimum_m, nominal_minimum_m, closest_link, per_link, valid, reasons}`. Each `per_link[name]` has `nominal_minimum_m`, `corridor_minimum_m`, `minimum_m`, `mesh_error_m`, `plane_error_m` and `tracking_error_m`. All heights are signed clearances relative to the bench. The closest link refers to the conservative minimum. The nominal sweep includes the commanded interval. The corridor sweep also includes start uncertainty and allowed active overshoot. `sweep` additionally returns `active_interval_rad = [lo, hi]`. Ordinary validity requires all joint-envelope model limits and at least 10 mm conservative clearance. Recovery needs separate whole-region no-deepening/new-contact and improvement checks. The kernel's ordinary validity flag does not authorize recovery.
- The analytic sweep obtains each vertex's height coefficients from exact forward kinematics at 0, π/2 and π. A sinusoid's minimum on a closed interval is its interior trough if present, otherwise its lowest endpoint. These computations cover every intervening angle. Other joints' simultaneous errors use the sum of the chords `2R sin(min(π, d)/2)`, with each radius bounded by the chain origin lengths plus the link-local maximum vertex radius. The quantizer snaps each coordinate to a 0.8 mm grid. The checker subtracts half a grid diagonal for both the moving mesh and the base mounting reference. A separate comparison with the original 13 STL files found every source vertex's snapped coordinate among the retained triangle vertices. The largest measured displacement was 0.6928 mm.
- For ordinary checked bounds the active tube uses the continuous five-unit allowance (at least one tick), plus 0.5 units at the reviewed start for the fresh read. Inactive uncertainty uses the continuous 0.5-unit holding tolerance. These outer bounds include all admitted integer states. The proof of infeasibility uses only actual admitted integer states.

## Reproduction

Run `node --test tests/bench-geometry.test.cjs` and `node scripts/check-bench-feasibility.cjs` from the repository root. The second command emits both poses, 24 direction summaries, all 704 target sweeps and the integer witnesses in JSON. An inconclusive audit exits with status 2. The gate concerns this controller contract and these two modeled starts. It establishes neither a physical impossibility nor a safe physical path.
