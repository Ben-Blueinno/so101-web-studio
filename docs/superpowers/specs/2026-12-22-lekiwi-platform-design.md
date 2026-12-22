# LeKiwi Platform Design (Hardware Designer, 3D Omni Simulator & Dual/Single-USB Base Control)

**Date:** 2026-12-22
**Branch:** `feat/lekiwi-platform` (from `dev`, NOT released to `main`)
**Schema:** `lekiwi-build-v1`

## 1. Goals & Scope

Prepare SO-101 Web Studio on `dev` so the teacher/student can design, validate, simulate offline, and later drive a physical **LeKiwi** mobile manipulator directly from desktop Chrome/Edge without a Raspberry Pi:

- **M1 — Designer, Parameterized Motor Health & Offline 3D Simulator:**
  - Interactive LeKiwi hardware configurator inside Setup (`Robot mode: LeKiwi mobile robot`).
  - SO-101 arm motor specification with presets (`7.4V 1:345`, `12V 1:345`, `7.4V 1:191`, `12V 1:147`, `Custom`), custom voltage thresholds (`nominal_v`, `idle_min_v`, `load_min_v`, `max_v`), gear ratio, output caps, recommended P, and optional per-joint overrides (e.g. `1:345` shoulder/elbow + `1:191` wrist/gripper).
  - Standard LeKiwi 3-wheel omni chassis (`3× STS3215` velocity mode, default `12V 1:345`, `wheel_radius_mm = 50`, `base_radius_mm = 125`, `wheel_ids = {left: 7, back: 8, right: 9}` or standalone `1,2,3`).
  - Connection topology selector: **`dual_usb`** (default, USB #1 for isolated `7.4V` arm + USB #2 for isolated `12V` chassis, no Pi) and **`single_usb`** (shared bus, same voltage rail only, ID collision check).
  - Build JSON export / import / reset.
  - Procedural 3D LeKiwi omni chassis in `so101-viewer.js` carrying Arm A on the deck, driven offline with **Web Gamepad API (PS2-to-USB adapter / USB / Bluetooth)**, keyboard (`WASD`/`QE`), or on-screen hold-to-drive buttons.
- **M2 — Real Hardware Base Controller (`BrowserBase`):**
  - Dual/single-USB Feetech STS3215 velocity-mode controller over existing `ServoSerial`.
  - Read-only `inspect()` on connect checking EEPROM lock (`reg 55 === 1`), `Operating_Mode` (`reg 33 === 1`), and measured supply voltage against the configured chassis rail.
  - Confirmed-only EEPROM transition (`configureVelocityMode`) with torque-off check and guaranteed relock (`reg 55 = 1`) in `finally`.
  - `500 ms` deadman watchdog, global `Stop` (base + arm), `visibilitychange` auto-stop, and non-overlapping arm/base motion interlock.
- **Out of Scope / Unchanged:**
  - Tabletop SO-101 arm planning/safety (`bench-geometry.js`, `bench-planner.js`, `bench-runtime.js`, `open-pose.js`, `arm-verification.js`), `program_editor.py`, `lerobot_export.py`, and `main`'s single-arm release remain untouched.
  - Python arm routes continue to control Arm A (`A.*`); base velocity is driven via Web Gamepad / keyboard / on-screen pad.

## 2. Verified Protocol & Kinematics

Matches `lerobot/src/lerobot/robots/lekiwi/lekiwi.py` and `lerobot/src/lerobot/motors/feetech/tables.py`:

- Wheel mounting angles: `[240°, 0°, 120°] - 90°` = `[150°, -90°, 30°]` for `[left, back, right]`.
- Forward/inverse kinematics:
  - `v_wheel = cos(a) * x_mps + sin(a) * y_mps + base_radius_m * (theta_degps * pi / 180)`
  - `wheel_raw = round((v_wheel / wheel_radius_m) * (180 / pi) * (4096 / 360)) * direction`
  - Proportional scaling if `max(|wheel_raw|) > max_wheel_raw`.
- Feetech STS3215 registers:
  - `model`: `3` (2 bytes, `777`)
  - `Operating_Mode`: `33` (1 byte, `0` = position, `1` = velocity)
  - `Torque_Enable`: `40` (1 byte)
  - `Goal_Velocity`: `46` (2 bytes, sign-magnitude bit 15)
  - `Lock`: `55` (1 byte, `1` = locked)
  - Feedback block: `56..70` (15 bytes; `Present_Velocity` at offset 2 / reg 58, sign-magnitude bit 15; voltage byte `6` in tenths of V; temp byte `7` in °C; status byte `9`).

## 3. Safety Invariants

1. **No mixed-voltage shared bus:** `single_usb` hard-rejects `|arm.nominal_v - chassis.nominal_v| > 0.5`.
2. **No ID collision on shared bus:** `single_usb` hard-rejects any wheel ID in `1..6` and any duplicate wheel IDs.
3. **No wrong-adapter reuse:** `dual_usb` base connect rejects Arm A's `port` and Arm A connect rejects the base's `port`.
4. **Rail voltage verification:** Base connect latches `voltageUnsafe = true` and refuses driving on overvoltage (`> max_v + 0.3`) or undervoltage (`< idle_min_v`). Arm A in `lekiwi` mode uses `leKiwiArmHealthProfile(build)` and latches `tuningUnsafe = true` on overvoltage (`> max_v + 0.3`).
5. **No silent EEPROM writes:** Non-velocity wheels set `needsVelocityMode = true` and block driving until the user confirms `lekiwi-base-configure-mode` with all three wheel torques verified `0`.
6. **Deadman & global Stop:** Every non-zero velocity write refreshes a `watchdog_ms` (`500 ms` default) timer that sends `Goal_Velocity = 0`. Global `stop`, `visibilitychange`, gamepad disconnect, bus fault, overheat, overvoltage, or undervoltage immediately stop the base.
7. **Arm/base interlock:** Hardware base driving is blocked while Arm A moves, replays, runs open-pose/verification, or holds an active serial `scan` on `single_usb`. Arm hardware moves are blocked while `lekiwiBase.driving` is true.
