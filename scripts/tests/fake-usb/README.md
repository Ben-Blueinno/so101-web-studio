# FAKE USB browser acceptance

From the feature worktree, run `python3 scripts/tests/fake-usb/serve.py` and open [FAKE USB Studio](http://127.0.0.1:8784/). Stop the launcher with Ctrl-C. This dedicated loopback origin serves the real Studio with a **FAKE USB** panel above its header. The server denies access to native serial, USB and the local bridge. Its page injects an in-memory Web Serial port before Studio loads. The production entry has no fake-port flag or script reference. Studio still performs registration, planning, packet reads, writes, countdowns, feedback checks and reporting.

Choose a case at the top. Changing the case or clicking **Reset case** reloads the fixture with each adapter's six torque bits off and zero writes. Rest, settings, Python saves and reports exist only for this QA document. Expand **Measured ticks and goal registers** for the selected adapter's six actual positions, current goals and most recent goal write. Each counter counts synchronized writes across one or more motors. Preloading a hold adds one goal write. Calibration settings and EEPROM lock writes have their own counter. Keep the page in the foreground throughout motion.

In **Setup**, select **Connect USB**, then **Use current calibration** and **Preview open-pose route**. The fake panel's **USB adapter for next connection** supplies the port without a system chooser. Choose Adapter A for follower A. For two-arm mode, select follower B in Studio and Adapter B in the FAKE USB panel before connecting B. Selecting an adapter changes the panel readout and the next port request. Both adapters start from the chosen case and then keep separate registers and counts.

| Case or action | Expected result |
|---|---|
| Short ordinary route | One elbow move from 2075 to 2047. First confirmation shows the starting posture again and asks for its physical-model match. Ends at six 2047s, two goal writes and one torque write. |
| Already open | One read-only model confirmation. After accepting, zero goal writes, zero torque writes. The next button is **Hold current pose**. Explicit Hold produces one goal write and one torque write. **Save reached pose as rest** then records the measured midpoint with no new motor writes. |
| Recorded bench contact | 44 supervised lift-away and 46 ordinary moves. The nominal start is about −1.6 mm, the negative full-buffer diagnostic about −40.4 mm, and ordinary minimum about +10.4 mm. After one confirmation and the 5-second holding countdown, expect 91 goal writes and one torque write, with final raw 2047, 2047, 2047, 2047, 2050, 2044 in motor order. Allow roughly three minutes. |
| Latest supported read | 41 supervised and 54 ordinary steps. Nominal start about −2.6 mm, ordinary minimum about +10.3 mm. Ends with 96 goal writes and one torque write, final raw 2047, 2047, 2047, 2047, 2049, 2042. |
| Deep contact refusal | The measured start appears with the planner's refusal. Zero goal or torque writes. |
| Recovery tracking failure | After the first displacement goal the encoder stays at the starting elbow value. Recovery fails with measured feedback, attempts a measured abort hold and stops. No Save rest progression. |
| Cancel or Stop | Cancel the model confirmation or stop the animated preview. Both counters stay at zero. Stop during the initial 5-second hold gives a stopped report after the stationary preload and torque-on, with no displacement goal. |
| Explicit rest and small test | Following a successful reach, choose **Save reached pose as rest**, proceed to **Test**, enter an arm name and preview joint checks. At the midpoint, the default six-joint small route has 48 steps. Preview sends no goals. The run separately confirms and exercises the route. Inspect **Results** and the export for the requested checked limits and the completed excursion readbacks. |
| Reconnect | After accepting the first match, disconnect from **Torque, pose and rest** in Setup and reconnect to the same adapter. Registration must be confirmed again. The saved rest remains available in the same QA document. |
| Missing calibration | **Connect USB** refuses the full-span calibration and directs the student to calibration, with zero writes. Complete manual capture below or restore an assigned saved fixture calibration. |

### Manual capture

1. Choose **Missing calibration** and the corresponding fake adapter. In Setup, attempt **Connect USB**, then select **Calibrate new arm** and confirm **Start calibration**.
2. In the FAKE USB panel, select **Midpoint**, then select **Capture midpoint** in Setup.
3. Select **Low** in the FAKE USB panel and wait for the calibration readout to show the lower ranges. Then select **Midpoint**, wait for another sample (about one second), select **High** and wait for the higher ranges to appear. Select **Midpoint** again and wait for a sample before choosing **Save range**. The intermediate midpoint keeps the simulated sweep from jumping across the encoder boundary check.
4. After saving, expect seven calibration writes, two torque-off writes and zero goal writes. Select **Reconnect and read arm** with the same fake adapter. The six calibrated feedback positions should read 2047, and the normal calibration review should be available.

These exercises use synthetic encoder positions and registers. Physical contact force, power delivery, mounting error and motor tracking need separate hardware verification.
