# Simulated browser acceptance — 1 December 2026

Reviewed source: d6854ce, including fixture f367f97. Root used Chrome and the isolated FAKE USB server at http://127.0.0.1:8784/. No native serial device was accessible from that origin.

## Normal setup and Python

Connect read the selected adapter. Calibrate required a session acknowledgement before Prepare. The short open-pose plan rendered one checked move and required one model/route confirmation. Its stationary preload plus displacement produced two goal writes and one torque write. Save reached pose as rest remained explicit and added no motor writes. The Test name button, activated with Enter, focused its enabled input.

All six selected joints completed 48/48 test commands with a Current/completed report and rest verified. Each excursion returned to the saved rest. Continue to Program exposed the original Python editor, simulation and route review together. Root replaced the editor source through its keyboard/paste UI, simulated two wrist-roll moves, prepared deployment and ran both: measured 3.03° and 0.04°, matching the converted targets. Help and Save were disabled during movement; the measured canvas and Stop stayed visible. The program was saved in the fixture's document-local browser store.

## Reconnect and two arms

Supported disconnect released simulated holding torque. Reconnect retained the arm name, saved program and report, required fresh calibration review, and marked the report historical. In two-arm mode, B used its own adapter with independent counters and preparation state. A and B could not be switched during an active operation. A mobile countdown Stop on B ended after the stationary preload (one goal and one torque write), before displacement. A new explicit preview and confirmation then completed B's preparation, with two total goal writes and one torque write. No rest was saved implicitly.

## Calibration and errors

Missing calibration blocked connection with zero goal, torque or calibration writes. The inline path guided midpoint capture, low/mid/high/mid range sampling and Save range. The serial decoder verified seven calibration writes, two torque-off writes, and no goals. Reconnect validated the assigned file. Restore assigned calibration required a separate supported confirmation and verified readback.

The deep-contact case refused the start with zero goals or torque writes. The stalled recovery case stopped on the first displacement attempt with no measured separating progress: elbow measured 41.89°, target 41.45°, error 0.44°. It retained the failed diagnosis; the three goal writes were stationary preload, attempted displacement and measured abort hold. It did not offer Save rest as completed preparation. The already-open case completed model review with zero goal or torque writes and then offered explicit Hold.

A first 48-command run was intentionally observed while responsive resizing was underway and stopped after 12 commands on the continuous-feedback deadline. It retained a failed report with rest verified. The limit was not changed. A fresh, explicitly previewed run on a stable viewport completed 48/48. These are separate results; resizing is not evidence of motor tracking quality.

## Keyboard, responsive layout and limitations

Keyboard activation of Name focused A-verification-name with disabled=false. Native arm selection and stage buttons remained usable while idle and locked during motion. The mobile 375×812 screenshot showed the current 3D canvas, countdown and Stop together. At widths 375, 768 and 1440 the document had no horizontal viewport overflow. Temporary viewport overrides were reset.

Browser-extension asynchronous message-channel noise appeared in console capture; no critical Studio exception was observed during the accepted flows. This was a focused workflow and layout review, not a full screen-reader audit, axe audit, quantitative Core Web Vitals measurement or comparison against a visual-regression baseline. Synthetic registers cannot establish physical clearance, contact force, real tracking or real stopping behavior.
