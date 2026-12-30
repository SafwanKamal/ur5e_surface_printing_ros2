# Mega 2560 V7 • Travel calibration, force and experiment records

V7 is a separate sketch. The older V6 sketch remains available for rollback. Use the node, GUI and executor from this same branch together. This is bench-test code. Verify the actual hardware before coupling the syringe or enabling print motion.

## Install

From the existing repository checkout, fetch and switch to `feature/syringe-v7`. Open [syringe_v7.ino](../firmware/syringe_v7/syringe_v7.ino) with both headers in its folder. Select Mega 2560 in the Arduino IDE. Stop the serial node before uploading and close Serial Monitor before restarting ROS. Rebuild the interfaces too.

```bash
cd ~/ur5e_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to surface_printing_gui
source install/setup.bash
ros2 run surface_printing_gui printing_gui
```

Choose Physical, domain 77, then **Launch syringe controller** on Session. Use one controller per domain. Do not start another node if one already owns the port.

## First commissioning

1. Keep the drive power isolated while checking the sensor signals. Confirm DIR D27, STEP D28 and active-low enable D25. Top is D12, positive retract. Bottom is D11, negative push. Both assume common to GND and normally open to the pulled-up pin. A broken wire can look like a released switch. Check each indicator separately by hand and verify actual direction independently. Provide an independent power stop.
2. Verify the stroke, switch overtravel, usable force, driver settings and sensor model. [sensors.h](../firmware/syringe_v7/sensors.h) sets a **provisional** 12,830-pulse maximum per seek and maximum span based on a previous displacement test, not a measured switch separation. The provisional 40 N pushing cutoff comes from the supplied sketch. Neither is a verified hardware rating. Set these appropriately before use. D12 and D11 must be reachable without mechanical impact. A missing switch can allow motion up to the seek cap.
3. Start CSV logging. With the mechanism unloaded, check A0 on the analog 50 lbf FX29 and click **Zero force**. This averages 100 windows of about 5 ms each. The unloaded ADC must be within 6–14% of full scale. A rail fault invalidates tare. A plausible reading cannot prove a connected sensor. Zeroing under load would hide that load. Force is nominal until calibrated against a known axial reference. The calibration button expects an applied load in N with a positive change of at least 20 ADC counts.
4. With a clear, uncoupled stage and independent stop available, use **Go to top & mark**, then **Go to bottom & mark**. Either order works. Each runs at 100 Hz with a 135 s timeout and 1.5 s heartbeat watchdog. Motion toward a switch is blocked on the first detected contact. A mark needs 25 ms of contact. The departure switch must release within 200 pulses. **Pump STOP** sends ESTOP through ROS. If a fault occurs, inspect and correct the cause before restarting the controller.
5. Depth is zero at top and increases to the measured span at bottom. Signed motor steps count pulses since boot. Cycle progress counts both legs while position tracks net displacement. The count is open loop. Missed steps, manual movement and drift while disabled invalidate it. EEPROM holds span and force gain, never a trusted live position. After reset, zero force again and touch either endpoint to restore the saved span. **Clear span** erases the travel reference for a new two-end measurement. Use only after inspecting the mechanics. A saved boundary blocks further steps even if a switch no longer closes there.
6. Move away from the endpoint into free travel before printing. Confirm the position and force on a small unloaded test first. Ordinary motion requires a valid tare and reference. Firmware checks physical and software limits on every rising edge. A blocked start is rejected. A limit or overforce trip during motion latches a ROS fault. Use a fresh reference if any steps could have been missed. V6 pulse calibration remains 203.006329 pulses/mm and direction −1. Existing ROS volume estimates are unchanged. V7 adds no volume command or automatic relief.

## Recording and graphs

**Start CSV log** opens a unique file under `~/syringe_logs/`. **Stop & save CSV** closes it and shows its path. Changing away from a connected physical domain closes the log. Mock sessions log GUI events only. Check for live values before starting an experiment. **Live graph** previews the last 12–300 seconds of force, depth and both switch bits. Freeze pauses drawing only. Gold markers correspond to events listed below the plot.

The CSV includes UTC, host nanoseconds, elapsed seconds, row kind, source, event, Mega milliseconds, raw and referenced steps, span, ADC counts, force in N, both switches, mark validity, tare, sensor health and mode. Initial state is a snapshot. Blank force or depth means unavailable. Sample rate is nominally 20 Hz plus status changes. Force processing runs at about 200 Hz. Short transients can be missed. Serial timestamps are host receipt times, not exact pulse-edge times. Sort by unix_ns when combining asynchronous sources. Mega milliseconds wrap and restart on reset.

Events include GUI commands and console output, serial commands and responses, marks, switch transitions, faults, stops and print lifecycle messages. Periodic heartbeat exchanges are omitted. Records cover the connected console and instrumented nodes, not unrelated ROS traffic. Watch for telemetry gaps. Stopping the log does not stop motion.

## Interfaces

- Trigger services under `/syringe/` are `seek_top`, `seek_bottom`, `clear_travel`, `tare` and `stop`. Seek responses wait for completion. The exclusive backend keeps sending heartbeats while another callback can stop the pump.
- `/syringe/force` uses `syringe_interfaces/srv/ForceControl`. Set calibrate for a known load or specify millinewtons, max_hz and duration_ms for experimental push-only PI. Gains are provisional, 20 Hz/N and 10 Hz/(N·s). Verify them on a fixture first. Zero requested rate suppresses pulses. The feedback variable is force. No barrel diameter or pressure estimate is assumed.
- `/syringe/record` carries JSON pairs of host nanoseconds and line text in std_msgs/String. The GUI has no direct serial access. `/syringe/status` retains the legacy state and fault contract.
- Offline tests run with `python3 -m unittest discover -s tests` in the repository. The firmware test uses simulated pins and a clock. Verify real pulse timing, both interlocks, loss of USB, overload response, ADC readings, the physical stop and CSV continuity before any loaded run.
