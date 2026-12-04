# Bench detection investigation — 2026-12-04

## Observed preview

On the local `dev` Studio, a read-only preview of Follower A returned **No checked route · Starting penetration exceeds the shallow contact depth band.** The measured-start diagnostic showed nominal clearance −12.9 mm and conservative clearance −29.3 mm, with the gripper as the closest link. Before that, a read-only check reported all six torque registers off. No motor goal, torque enable, gain, calibration or rest command was sent for this investigation. The user subsequently said the real gripper was clear. The physical gap, mounting geometry and model registration were not independently measured.

Studio reported the assigned recalibrated file `follower-A-usb-1796182609222.json` with the following motor values (each drive mode is zero):

| Motor | ID | Homing offset | Minimum raw | Maximum raw | Start raw | Goal raw |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| shoulder pan | 1 | −1879 | 774 | 3137 | 2062 | 2047 |
| shoulder lift | 2 | −1258 | 828 | 3234 | 2032 | 2047 |
| elbow flex | 3 | 867 | 924 | 3127 | 2501 | 2047 |
| wrist flex | 4 | 1747 | 949 | 3251 | 2508 | 2047 |
| wrist roll | 5 | 1963 | 0 | 4095 | 2046 | 2046 |
| gripper | 6 | 1262 | 1523 | 2993 | 1972 | 2047 |

The wrist-roll goal stayed at its measured value because that joint was considered already aligned. These are recorded planner inputs, not recommended motion targets.

## Offline reproduction

From the project root, run:

```sh
node scripts/reproduce-bench-preview-2026-12-04.cjs
node --test tests/bench-geometry.test.cjs tests/bench-planner.test.cjs
```

The script uses the real `dev` geometry and planner in a Node process. It has no USB connection or motion code. It rebuilds the saved snapshot above with +1 directions and the default registration shown by Studio. It returned:

- `registration_status`: `unverified`; model reasons: `below 10 mm ordinary clearance`.
- Nominal closest clearance: **−12.935 mm**, from the fixed gripper body (`gripper_link`). The moving jaw's own nominal minimum was **+10.579 mm**.
- Conservative closest clearance: **−29.266 mm**. For the gripper body, the subtracted uncertainty terms were 0.693 mm mesh, 2.693 mm plane and 12.945 mm joint-tracking envelope, about 16.330 mm total.
- All six start encoder values were inside the recorded calibrated raw limits. The static geometry returned no model-joint-limit reason for this sample.
- Planner outcome: `no_checked_route`; reason: `Starting penetration exceeds the shallow contact depth band.` It stopped at the initial-pose gate with zero search checks and zero steps. This result does **not** test whether any complete route would meet joint or clearance limits.

The planner checks each link's nominal start depth against a band of at most 3 mm before exploring a recovery. The gripper body's −12.935 mm nominal minimum exceeds that band. Its prediction arises from the model and the entered pose; the code does not sense a bench or physical contact. The two reported negative values are estimates, not physical measurements. The geometry and planner test command completed with **27 passed, 0 failed**.

## Assumptions and limits

The calculation assumes the current recorded calibration, +1 motor directions, a standard base flat on the tabletop, the base mesh's lowest point defining the bench plane, a 2 mm mount uncertainty, each joint's 0.5° tracking uncertainty, and default jaw alignment. These are inputs to the model, not verified facts about this arm. Studio’s Advanced settings showed all six motor directions as **Unverified**. In particular, calibration records motor range; they do not establish that the physical joint zero, direction, printed geometry or mounting plane matches the model. The model's moving-jaw assumption is a separate uncertainty, but it is **not** the closest penetrated link in this sample.

A separate synthetic sensitivity check changed one model input at a time from this snapshot. Setting shoulder lift or elbow flex 20° lower in the model increased the closest nominal minimum to +18.400 mm; setting either 20° higher lowered it to −59.856 mm or −44.294 mm respectively. These are mathematical perturbations only, not planned paths or instructions to move the arm. They demonstrate how registration, direction and pose assumptions can affect the result; they do not identify which assumption, if any, is wrong.

## Next diagnostic

With the arm supported and stationary, compare the on-screen joint posture, fixed gripper body, base mounting surface and table plane with the physical arm. Confirm calibration identity and direction/zero mapping with independently measured alignment or another suitable reference. If the modeled body intersects the plane while the real body is demonstrably above the tabletop, record the discrepancy and investigate registration or geometry before accepting an automatic route. If contact is present, resolve the contact while the arm is supported and torque is verified off. Do not bypass the start-depth guard, widen servo limits, alter tuning, or declare a physical route safe based on this offline calculation. Shoulder tracking remains a separate, unresolved live diagnostic.
