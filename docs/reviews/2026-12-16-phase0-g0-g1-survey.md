# Phase 0 Hardware Survey · Gates G0 & G1 · 2026-12-16

Classroom SO-101 follower arm (Feetech `STS3215` 7.4 V servos, IDs 1–6) connected over USB (`/dev/cu.usbmodem5B790152221`, 1,000,000 baud) and powered by a 7.4–7.5 V bench supply through the existing jumper wiring (`keep jumper` baseline, unloaded gripper). Measured with `so101-lab/survey_phase0.py` after the EEPROM strength fix ([motor strength trial](./2026-12-16-motor-strength-trial.md)); companion geometry gate G2 lives in `scripts/check-droop-band-refusals.cjs`.

## Gate G0 · Read-only 9-register protection & idle audit

Source log: `so101-lab/logs/g0-audit-20261216-133154.json` (`2026-12-16T13:31:54+0800`, 7 idle snapshots with `Torque_Enable = 0`).

- **Result**: **PASS** (`min_idle_voltage_v = 7.4 V`, `any_fault = false`, `missing_registers = []`).
- **Shared protection config across IDs 1–6**: `Min_Voltage_Limit = 4.0 V`, `Max_Voltage_Limit = 8.0 V`, `Max_Temperature_Limit = 70 °C`, `Protective_Torque = 20%`, `Protection_Time = 2000 ms`, `Over_Current_Protection_Time = 2000 ms`, `Unloading_Condition = 0x2C` (`44`), `Lock = 1`.

| Joint | ID | P/I/D | Max/Active Torque | Prot Current | Overload Torque | Idle Pos (raw) | Idle Voltage | Idle Temp |
|---|---|---|---|---|---|---|---|---|
| `shoulder_pan` | 1 | 24/0/32 | 100% / 100% | 3250 mA (`500`) | 80% | 1990 | 7.4 V | 26 °C |
| `shoulder_lift` | 2 | 32/1/32 | 100% / 100% | 3250 mA (`500`) | 80% | 844 | 7.4 V | 28 °C |
| `elbow_flex` | 3 | 32/1/32 | 100% / 100% | 3250 mA (`500`) | 80% | 3119 | 7.4 V | 28 °C |
| `wrist_flex` | 4 | 24/0/32 | 100% / 100% | 3250 mA (`500`) | 80% | 2915 | 7.5 V | 26 °C |
| `wrist_roll` | 5 | 16/0/32 | 100% / 100% | 3250 mA (`500`) | 80% | 2086 | 7.4 V | 26 °C |
| `gripper` | 6 | 16/0/32 | 50% / 50% | 1625 mA (`250`) | 25% | 1653 | 7.5 V | 27 °C |

Hardware thermal, voltage, and over-current protections remain armed (`0x2C`, 2000 ms timers) on all 6 servos under 100% arm torque.

## Gate G1 · Full-pose droop, creep, holding drive & release sink

Source log: `so101-lab/logs/g1-survey-20261216-133636.json` (`2026-12-16T13:36:36+0800`). Protocol: 26 pose holds (`15°` smooth `35 °/s` approaches from both `+1` and `-1`, `8.0 s` 50 Hz capture: 10 trials on `shoulder_lift`, 10 on `elbow_flex`, 6 on `wrist_flex`), followed by 3 release-to-measured (`goal = p_before`, `4.0 s` capture) trials.

### Per-joint summary

| Joint | Trials | `p95_lag_3s` (`max`) | `p95_lag_8s` (`max`) | `max_creep` | `p95_drive` | `min_v_p05` (`min_hold_med`) | `max_temp_med` / `p95` | `side_gap` / `side_match` | `d_release` | Derived `B` (`uncapped`) | `d_release_cap` |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `shoulder_lift` | 10 | 0.62° (0.62°) | 0.44° (0.44°) | 1.34 ticks/s | 14.1% | 7.2 V (7.3 V) | 28.0 °C / 29 °C | 20.0% / 66.7% | 0.00° | **1.0°** (1.0°) | **1.0°** |
| `elbow_flex` | 10 | 0.35° (0.35°) | 0.35° (0.35°) | 0.13 ticks/s | 12.8% | 7.2 V (7.2 V) | 29.0 °C / 29 °C | 40.0% / 75.0% | 0.00° | **0.0°** (0.0°) | **0.0°** |
| `wrist_flex` | 6 | 0.53° (0.53°) | 0.53° (0.53°) | 0.00 ticks/s | 4.6% | 7.1 V (7.2 V) | 29.0 °C / 29 °C | 83.3% / 0.0% | 0.00° | **1.0°** (1.0°) | **1.0°** |

### Release-to-measured (`d_release`: `goal = p_before`) trials

| Joint | Pose goal | `p_before` (`lag_before`) | `p_after` | `d_release` | Holding drive (`before -> after`) | Hold voltage |
|---|---|---|---|---|---|---|
| `shoulder_lift` | 2200 | 2192 (−0.70°) | 2192 | **0.00°** (`0t`) | 5.2% -> 10.3% | 7.3 V |
| `elbow_flex` | 2350 | 2344 (−0.53°) | 2344 | **0.00°** (`0t`) | 3.9% -> 7.6% | 7.25 V |
| `wrist_flex` | 2350 | 2350 (0.00°) | 2350 | **0.00°** (`0t`) | 0.0% -> 0.0% | 7.1 V |

## Empirical findings feeding Design v4

1. **Tight final droop bands, exit ramp not triggered**: Under smooth `35 °/s` ramps and `P=32 / I=1`, `elbow_flex` (`p95 = 0.35° <= 0.50°`) needs no droop widening (`B = 0.0°`), while `shoulder_lift` reaches `0.62°` (7 ticks) at 3 s before creeping to `0.44°` (5 ticks) at 8 s (`1.34 ticks/s` at `tgt=1600`) and `wrist_flex` (`P=24 / I=0`) holds at `0.53°` (6 ticks) at both 3 s and 8 s. Because `0.62°` at 3 s and `0.53°` on `wrist_flex` touch or exceed Web Studio's `0.53°` (6-tick) arrival tolerance — and faster step motions still droop further (`2.3–3.0°` in the earlier +25° step trial) — the exit ramp (`p95_lag_8s <= 0.5°` across all 3 joints) is not triggered, and the Phase 1 band tightens from the provisional `{shoulder_lift: 3.0°, elbow_flex: 1.5°}` to **`{shoulder_lift: 1.0°, elbow_flex: 0.0°, wrist_flex: 1.0°}`**.
2. **Release sink is zero unloaded (`d_release = 0.00°`)**: Re-targeting held joints to `p_before` produced zero additional slip across all three joints under no payload, yielding `d_release_cap = max(B, ceil_half(1.25 * d_release)) = {1.0°, 0.0°, 1.0°}`.
3. **Direction / side evidence is too noisy to stand alone**: `side_gap_pct` was `20.0% / 40.0% / 83.3%` and `side_match_pct` was `66.7% / 75.0% / 0.0%` — `elbow_flex` lag followed approach stiction across `+1/−1` approaches, and `shoulder_lift` flipped lag sign between approach and hold on `tgt=1600` (`+0.62° -> 0.00°`) and `tgt=2200` (`+9t pre -> −6t hold`). Controller logic cannot rely solely on pre-move `Goal − Present` sign and must treat lagging/released joints symmetrically or infer sign from the active delta.
4. **STS3215 single-packet ADC glitches require median filtering**:
   - **Temperature**: An initial live G1 attempt aborted cleanly before trial 6 on a single-sample `83 °C` packet on `shoulder_lift`, while 5 consecutive follow-up reads confirmed steady `28 °C` on `shoulder_lift` and a simultaneous single-packet `31 °C` spike on `wrist_flex` (`26, 26, 26, 31, 26 °C`). After debouncing `survey_phase0.py` to require `>= 3` consecutive scans `>= 55 °C`, the full 26-trial run stayed at `temp_med = 28.0–29.0 °C` and `temp_p95 <= 29 °C`, yet still observed isolated single-sample `max_temp` spikes up to `44 °C` during holds and `[glitch?] elbow_flex 75 °C -> 28 °C` during return-to-rest.
   - **Voltage**: Holding `v_p05` stayed `7.1–7.3 V` and `v_hold_med` stayed `7.2–7.4 V`, while single-sample `v_min_surge` dipped briefly to `5.5 V` (`shoulder_lift tgt=2047`). Thermal/load/voltage guardbands in Web Studio (`motor-health.js`) must use rolling `N = 5` medians with `>= 5` samples, never raw single packets.

## Gate G2 cross-reference (Geometry refusal impact)

Measured in `scripts/check-droop-band-refusals.cjs`:

- **Conservative provisional `{3.0°, 1.5°}` bound** (`30.0 mm` `gripper_link` clearance cost at `budget = 192`): `0/10` (`0%`) extra refusals on `codebook_examples` (max clearance loss `0.79 mm`), `8/125` (`6.40%`: 5 clearance, 3 `subdivision_budget`, max `3.67 mm` loss) on `student_300`, and `2/4` (`50%`, 2 `subdivision_budget`) on `near_table_20`.
- **Final G1-tightened `{1.0°, 0.0°, 1.0°}` (`shoulder_lift: 1.0°, elbow_flex: 0.0°, wrist_flex: 1.0°`, `10.3 mm` `gripper_link` clearance cost at `budget = 192`)**:
  - `cand_1_0_1_preview` (`1x`): **`0/10` (`0%`)** on `codebook_examples` (max loss `0 mm`), **`1/125` (`0.8%`: 1 clearance, 0 `subdivision_budget`, max `3.55 mm` loss)** on `student_300`, and **`0/4` (`0%`: median `0.5 mm`, max `1.66 mm`)** on `near_table_20`.
  - `cand_1_0_1_runtime2x` (`2x`): **`0/10` (`0%`)** on `codebook_examples` (max `2.13 mm`), **`5/125` (`4.0%`: 4 clearance, 1 `subdivision_budget`, max `2.86 mm`)** on `student_300`, and **`0/4` (`0%`: median `0.61 mm`, max `1.72 mm`)** on `near_table_20`.

