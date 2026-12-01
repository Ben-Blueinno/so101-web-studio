# Live arm verification — 1 December 2026

Status: awaiting completion of Chrome's USB selection; hardware acceptance
remains incomplete. No hardware motion was sent by the agents.

## Fresh session inspection

The November support and connection state was treated as stale. Today's
Chrome inventory contained no local Web Studio tab. The existing published
GitHub Pages tab was disconnected and retained the user's edited wrist-roll
and gripper program; the agent did not navigate or alter that tab.

The local static Web Studio server was restarted on `127.0.0.1:8769`.
It serves static files only and is not a robot bridge. Server logs confirmed
successful browser requests for the current index and alignment-r2 assets.
One local tab was opened because none existed, avoiding duplicate local
sessions. Its ID was `1016289031`.

The local Robot tab showed zero connected arms, Connect USB available, and
the browser's assigned calibration file
`follower-A-usb-1795427919564.json`. DOM script URLs confirmed
`2026.11.23-first-use-alignment-r2`.

The assigned browser filename is not fresh evidence of the physical arm's
calibration. Once the user selects the controller, all six motor readings,
actual calibration, holding state and saved-rest validity must be checked
before physical tests. No automatic serial chooser click, native serial
access, Hold, rest save, gain change or movement command was attempted.

## Pending

1. User clicks Robot → Connect USB in the local tab and selects the SO-101
   controller in Chrome's chooser.
2. Read current six-joint pose and motor calibration; compare to the November
   record without assuming the same hardware or calibration.
3. Inspect Calibration's live midpoint comparison and rendered motor
   highlights. Report actual raw errors and freshness, without claiming that
   the arm matches the reference unless all six measurements support it.
4. Review today's actual support/rest/device state before any movement.
   Warn before progressive one-joint tests, monitor actual position, and
   verify saved-rest return between tests. Full usable ranges remain unverified
   until recorded hardware evidence establishes them.

## User connection attempt

After the user reported connecting, the agent inspected the exact local tab.
It first showed a pending connection transaction, then completed with zero
connected arms and **Elbow flex is outside its calibrated limits**. Read arm
A pose remained disabled. The agent did not initiate a new chooser or retry.
No live alignment rows or fresh six-joint pose were available to validate.

Source review established that normal connection compares the motor
calibration to the selected browser copy before reading the arm configuration
and positions. It then validates both current positions and any saved rest
for that calibration. Either validation uses the same generic error, so the
message alone does not distinguish the current elbow position from a stored
rest value. The connection error handler closes the serial bus. No goal or
torque command is part of this connection path.

The error is a real prerequisite failure. It was not bypassed, calibration
limits were not expanded, and a successful hardware midpoint comparison has
not been claimed. The next diagnostic should expose the measured raw position
and permitted interval without enabling torque or commanding movement.

## Diagnostic prompt update loaded

After review of the typed range-fault update, the agent confirmed that the
local tab remained disconnected, then reloaded it in place. DOM script URLs
confirmed `2026.12.01-first-use-range-review-r1`, including
`studio-range-fault.js`. The Python editor source was compared before/after
reload and was unchanged. Robot → Connect USB was left visible for the
user's own connection gesture. No automatic chooser, calibration write,
Hold, rest save or motor movement was performed during this update.

## Native chooser inspection and final handoff

The root agent took exclusive ownership of browser interaction to inspect
Chrome's native USB selection UI. The sub-agent stopped its earlier browser
controls before that handoff and performed no further UI operations.

Initial native-browser access was interrupted by concurrent Chrome activity
and a conflicting browser-session binding. The root stopped those actions
rather than interfering with other project windows. Later, an explicit CUA
binding to the exact local tab `1016289031` with browser ID `3` succeeded.
It confirmed Robot showed zero of one connected and Disconnected.

The root clicked Connect USB once with read-only intent. The button became
disabled while the connection request was pending. Through Chrome's native
Window menu, the root selected the correct SO-101 Studio window; native
accessibility inspection and a screenshot confirmed that same pending
connection state. No selectable USB-controller chooser/list was exposed to
automation. This does not establish that the USB device is absent.

Proof screenshot: `/tmp/so101-2026-12-01-usb-handoff.png`.

The root marked the page for handoff and attempted the documented user
takeover request. That request timed out after 30 seconds and the CUA kernel
reset, so takeover delivery/completion is **not confirmed**. The root did not
blindly restart or click Connect again. A fresh inspection of the native app
and the exact tab confirmed zero connected arms and Connect USB still
disabled/pending. The root marked handoff again and stopped UI operations.
The static server had been confirmed live and was left running.

The new typed range-review prompt has not been reproduced on hardware. No
fresh raw elbow position, current-versus-rest source diagnosis, live
midpoint row/highlight acceptance, new saved rest, or physical range test was
verified after loading the update. No calibration, torque, gain or movement
commands were sent during the chooser attempts. Hardware work requires the
user to complete the pending native USB selection or otherwise restore a
usable connected session before it can safely continue.
