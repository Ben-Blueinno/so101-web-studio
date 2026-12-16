# Motor strength trial · 2026-12-16

Classroom SO-101 follower, STS3215 7.4 V servos, bench supply at 7.5 V over jumper wires. Measured with the `so101-lab` scripts (`doctor.py`, `lift_test.py`) over USB; each motion was confirmed by the operator at the arm.

## Settings found

| Joint | Start/active cap | P/I/D |
|---|---|---|
| shoulder_lift | 30% / 30% | 24/1/32 |
| elbow_flex | 25% / 25% | 32/1/32 |
| other arm joints | 100% / 100% | 16–24/0/32 |
| gripper | 50% / 50% | 16/0/32 |

These caps were written by earlier conservative tuning, not by the factory or LeRobot.

## Single-joint step results

| Move | Cap | P | Settled error | Peak drive | Notes |
|---|---|---|---|---|---|
| shoulder_lift +25° | 30% | 24 | 11.6° | 30% (pinned) | P made no difference |
| shoulder_lift +25° | 30% | 32 | 11.1° | 30% (pinned) | |
| shoulder_lift +25° | 100% (RAM) | 24 | 6.0° | 73% | |
| shoulder_lift +25° | 100% (RAM) | 32 | 2.6° | 87% | |
| elbow_flex −20° | 25% | 32 | 1.1° in 0.50 s | 25% (pinned) | toward rest |
| elbow_flex −20° | 100% (RAM) | 32 | 0.5° in 0.21 s | 97% briefly | |
| shoulder_lift +25° after EEPROM fix | 100% | 32 | 2.3° (3.0° at 0.25 s, then integral creep) | 92% start, ~35% holding | |

Supply: total current near 1 A dropped bus voltage from 7.4 V to about 6.2 V (5th percentile), so the jumper wiring adds roughly 1 Ω.

## Outcome

shoulder_lift and elbow_flex were set to 100% caps and P 32 in EEPROM (persisted across a power cycle). Remaining gravity droop of 2–3° exceeds the controller's 0.5° arrival tolerance, so ordinary routes can still report "did not reach the target"; see the [gravity-droop design note](../design/2026-12-16-gravity-droop-arrival.md).
