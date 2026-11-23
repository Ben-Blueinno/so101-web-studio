# Arm tuning in profiles and exports

Each arm's Settings card will include a compact six-motor table: motor name,
P, I, D, saved power-on output cap and active output cap. Caps use percent in
the UI and explicit raw 0–1000 values in machine-readable exports. These are
output duty limits, not measured mechanical torque. Show whether values were
read from hardware, saved in the browser, edited, or have not been verified.
Keep A/B settings separate and hide B in one-arm mode.

Read settings over direct USB without enabling torque. Saving a profile saves
data in the browser, not on the servos. An explicit Apply action compares the
connected arm's calibration and model against the saved identity, requires
torque off, shows the proposed changes, writes and reads back the reviewed
settings, and relocks EEPROM. Persist the power-on output ceiling before a
nonzero integral gain. Imports and USB connection never silently write tuning.
Do not copy this arm's tested elbow tuning to other arms by default.

Export profiles as versioned JSON containing calibration identity, rest pose,
directions and per-motor tuning. Include the same ARM_CONFIG metadata in both
Python download and generated LeRobot function exports. Preserve an ordinary
importable route(robot) function. Generated setup uses supported LeRobot motor
bus calls, verifies identity and torque-off state, applies output caps before
gains and verifies readback; no motor movement or EEPROM persistence on import.
Hardware setup is a separate explicit function. Reject incomplete, invalid or
mismatched configurations before writing. Older programs remain importable;
absence of tuning is reported rather than replaced by this arm's settings.

Add tests for profile migration, invalid gains/caps, identity mismatches,
torque-on refusal, write ordering, readback failures and export/import round
trips. Preview the Settings card and generated export in one-arm and two-arm
dev modes. No publication or main release is included in this change.

## Alternatives

Read-only metadata would be simpler but would not restore a reproducible setup.
Automatically applying settings on connection would be more convenient but
could change another arm unexpectedly. Explicit read/save/compare/apply is the
recommended approach.

## Current hardware evidence

November 23 physical power-cycle readback verified this arm's elbow P24/D32/I1,
maximum250 and active250, EEPROM locked, calibration/protection unchanged.
A logged small inward move reached98.857 against98.593 degrees, error0.264,
after5.762 seconds including500 ms of settling. Full ranges remain unverified.
The three-second Studio no-progress cutoff needs a separate evidence-based
review; this config feature must not silently weaken arrival checks.
