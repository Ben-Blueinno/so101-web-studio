# Arm tuning profiles implementation plan

**Goal:** Save, compare, explicitly apply and export per-motor tuning for each calibrated arm.
**Architecture:** A focused `arm-config.js` module owns schema validation, identity checks and guarded USB tuning. `pages-arm.js` persists profiles and supplies export metadata. Settings cards present saved/measured values; the Python exporter embeds metadata and an explicit LeRobot setup function.
**Constraints:** No writes on connection/import, no movement during apply, torque-off guard on every write, power-on and active caps before integral gains, readback and EEPROM relock. No publishing or main-stage changes.

## 1. Schema and serial configuration
- [x] Write Node tests for schema bounds, calibration mismatch, torque-on refusal, cap-before-I ordering, relock and failed-readback rollback.
- [x] Run failing tests, implement `validateArmConfig`, `readArmConfig` and `applyArmConfig` in `arm-config.js`.
- [x] Store settings by arm and calibration identity; migrate legacy browser profiles without inventing tuning.
- [x] Verify with `node --test tests/*.test.cjs`.

## 2. Export and import
- [x] Extend Python worker/compiler requests with configuration metadata.
- [x] Include versioned `ARM_CONFIG` in source downloads and generated functions. Reject invalid metadata; imports only populate browser drafts.
- [x] Generate explicit `configure_arm(robot)` using original LeRobot bus APIs, torque-off and identity checks, cap-first ordering and readback. Importing calls nothing.
- [x] Add Python tests executing exported setup against a fake LeRobot bus, checking no side effects on import, mismatch refusal and cap ordering.
- [x] Verify JSON/Python round trips and legacy programs.

## 3. UI and integration
- [x] Add compact per-arm tuning table with Saved and Hardware values and named icon actions; group profile import/export in its menu.
- [x] Allow read/compare while connected and apply only when all torques are off, confirmed and no route is active. Display readback after application.
- [x] Update Settings and export help for single/dual modes and unknown/unverified states.
- [x] Verify all automated tests, render dev UI in both modes, inspect generated source, review diff, commit and merge into dev only.
- [ ] Resume supervised rest/range tests separately; this feature does not establish physical range completion.

## Validation notes

40 Node tests and 6 Python tests cover guarded writes, UI draft state, migration, metadata import/export and setup functions. Single/dual Settings cards were rendered in Chrome. The extension denied automated file uploads because file-URL access is disabled; no browser permission was changed. Real USB readback on the updated dev page remains a separate supervised verification; no new hardware tuning is applied by this feature update. Full six-joint range tests remain open.
