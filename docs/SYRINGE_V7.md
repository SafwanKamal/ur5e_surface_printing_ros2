# Mega 2560 V7.1 • Travel calibration, force and experiment records

V7.1 uses the existing syringe_v7 folder. Reflash the Mega and rebuild the workspace together. The startup banner ends in V7_1. The new host also accepts V7, with fewer telemetry fields. The older V6 sketch remains available for rollback. Use the node, GUI and executor from this same branch together. This is bench-test code. Verify the actual hardware before coupling the syringe or enabling print motion.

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
2. Verify the stroke, switch overtravel, usable force, driver settings and sensor model. The provisional 40 N pushing cutoff in [sensors.h](../firmware/syringe_v7/sensors.h) is not a verified fixture rating. **Calibration has no step or distance cap.** Check that D11 and D12 each operate independently before powering the drive. A missing switch can allow a collision. Keep the stage uncoupled, supervise the entire seek and keep the independent power stop accessible.
3. Start CSV logging. With the mechanism unloaded, check A0 on the analog 50 lbf FX29 and click **Zero force**. This averages 100 windows of about 5 ms each. The unloaded ADC must be within 6–14% of full scale. A rail fault invalidates tare. A plausible reading cannot prove a connected sensor. Zeroing under load would hide that load. Force is nominal until calibrated against a known axial reference. The calibration button expects an applied load in N with a positive change of at least 20 ADC counts.
4. With a clear, uncoupled stage and independent stop available, use **Go to top & mark**, then **Go to bottom & mark**. Either order works. Each direction has a separate target frequency field (15–5000 whole Hz, default 100). Changes apply to the next seek only. The confirmation shows the requested rate. The driver ramps up above 100 Hz. Verify safe stopping travel before raising the rate. The upper bound is a software limit, not a verified mechanical speed. A 1,000 s runtime backstop remains independent of the switch position. The heartbeat watchdog remains 1.5 s. Motion toward a switch is blocked on the first detected contact. A mark needs 25 ms of contact. Plunging (negative steps) seeks bottom D11. Retracting (positive steps) seeks top D12. The opposite switch alone cannot stop a seek. Both asserted together cause a fault. **Pump STOP** sends ESTOP through ROS. If a fault occurs, inspect and correct the cause before restarting the controller.
5. Depth is zero at top and increases to the measured span at bottom. Signed motor steps count pulses since boot. Cycle progress counts both legs while position tracks net displacement. The count is open loop. Missed steps, manual movement and drift while disabled invalidate it. EEPROM holds span and force gain, never a trusted live position. After reset, zero force again and touch either endpoint to restore the saved span. **Clear span** erases the travel reference for a new two-end measurement. Use only after inspecting the mechanics. An explicit calibration seek can cross a saved boundary to find the physical switch. Ordinary moves and cycles still enforce the calibrated boundaries.
6. Check the available stroke in the commanded direction. Plunging may start at the top, and retraction may start at the bottom. Confirm the position and force on a small unloaded test first. Ordinary motion requires a valid tare and reference. For ordinary moves, firmware checks physical and software limits before every rising edge. A blocked start is rejected. A limit or overforce trip during motion latches a ROS fault. Use a fresh reference if any steps could have been missed. V6 pulse calibration remains 203.006329 pulses/mm and direction −1. Existing ROS volume estimates are unchanged. V7 adds no volume command or automatic relief.

## Extrusion readiness

The Syringe and Plan & Print tabs show the same live list of reasons why forward extrusion cannot start. A missing tare, missing span, saved span without a reference, invalid force input, measured overload, active destination switch, endpoint position, stale data and latched controller errors have distinct messages. A saved span only needs one endpoint reference after reboot. The GUI reports the first direction of a cycle. Each subsequent direction remains subject to the firmware limits. Readiness covers the start only and does not guarantee enough stroke for the full print.

If a current reading already indicates a blocked start, Execute shows the reasons without consuming the checked plan. Correct the condition and retry while the plan remains valid. The executor still checks live state at dispatch. With extrusion disabled, pump readiness does not gate a motion-only plan. The pump must still acknowledge STOP and have no latched fault.

## Syringe-only recording

No UR5e, MoveIt, RViz, TF publisher or bag installation is required to log the syringe. Use the same computer for the GUI, serial node and print executor so they share one monotonic clock. Select Physical and your syringe domain. Launch only the syringe controller. Once live values appear, click **Start CSV log**. The toolbar shows **Syringe only** when no recent tool transform is available. Press **Live graph** for force, depth, measured STEP frequency and both switches. Click **Stop & save CSV** to close the recording.

## Recording and graphs

**Start CSV log** opens a unique file under `~/syringe_logs/`. **Stop & save CSV** closes the file first and opens a naming window. The default name uses the UTC start time, for example `syringe_20261230T204416_123456Z.csv`. Edit the name and click Save, or press Enter. Closing the window keeps the UTC name. Existing files are protected. The optional bag and bag log retain the original UTC basename. Changing away from a connected physical domain closes the log. Mock sessions log GUI events only. Check for live values before starting an experiment. **Live graph** previews the last 12–300 seconds of force, depth and both switch bits. Auto adds TCP speed and X, Y, Z whenever there are transforms in the visible time window. Pump restricts the view to the syringe. TCP keeps the force, depth and frequency charts alongside the tool traces. Choose Orientation for tilt, roll, pitch and yaw alongside force and depth. All plots use the same time axis. Freeze pauses drawing only. Gold markers correspond to events listed below the plot.

The CSV includes UTC, host nanoseconds, elapsed seconds, row kind, source, event, Mega milliseconds, raw and referenced steps, span, ADC counts, force in N, both switches, mark validity, tare, sensor health and mode. Initial state is a snapshot. Blank force or depth means unavailable. Sample rate is nominally 20 Hz plus status changes. Force processing runs at about 200 Hz. Short transients can be missed. V7.1 unwraps the microsecond counter and derives mega_ms from it. A reset or ambiguous gap restarts the estimate. Sort by monotonic_ns across asynchronous sources on one computer.

### V7.1 time and measurement columns

| Columns | Interpretation |
|---|---|
| unix_ns, utc, ros_time_ns, monotonic_ns | System, UTC, ROS and steady timestamps at serial receipt or event creation. GUI events use the monitor clock while connected and system time otherwise. elapsed_s uses the steady clock. |
| mega_raw_us, mega_us | Raw 32-bit micros() at packet construction and rollover-extended value. This timestamps the telemetry snapshot. The last force average may precede it by one force update. |
| mega_offset_ns, sample_monotonic_ns, sample_ros_ns, estimated_delay_ms | The host removes the nominal UART transmission duration (58 bytes, or 62 with extended step counts) and takes the minimum offset over 30 s. The sample time is an estimate with residual USB, oscillator and scheduling error. Use sample_ros_ns for matching other ROS messages. With simulated time the estimate in ROS units is blank and matching uses ros_time_ns. |
| pulse_count, last_rise_us | Total emitted STEP rising edges in both directions and raw timestamp of the last edge. These measure the driver input. The motor has no encoder. |
| pulse_hz, pulse_window_hz | STEP rate between last edges of adjacent active frames when possible, otherwise the count divided by packet spacing. The second field always uses packet spacing. Both start blank. Very slow rates can alternate between zero and a single-pulse interval. |
| tcp_ros_ns, tcp_skew_ms | Transform timestamp and signed difference from the requested sample time. The GUI requests world → probe_tcp at that time with zero wait. If interpolation is unavailable it accepts a latest transform within 100 ms. Missing or stale TF leaves robot fields blank. |
| tcp_x_mm, tcp_y_mm, tcp_z_mm | Tool position in world coordinates from live TF. Verify the frame and calibration before interpreting results. |
| tcp_qx, tcp_qy, tcp_qz, tcp_qw | Normalized orientation of probe_tcp relative to world at the same timestamp as the TCP position. Use the quaternion when comparing rotations across angle wrap or gimbal lock. |
| tcp_roll_deg, tcp_pitch_deg, tcp_yaw_deg | Fixed-axis X, Y, Z angles in degrees. At pitch ±90° the reported roll is zero. |
| needle_tilt_deg | Angle between probe_tcp +Z and world −Z, assuming the configured TCP axis follows the needle. Zero points vertically down, 90° is horizontal. Missing, invalid or stale orientation leaves these columns blank. |
| tcp_vx_mm_s, tcp_vy_mm_s, tcp_vz_mm_s, tcp_speed_mm_s, tcp_window_ms | Velocity components and magnitude from measured TF position differences over a trailing window targeting 200 ms. Initial and disconnected samples have no speed until enough data accumulates. |

### Optional bag

Select **ROS bag** before starting the CSV. The GUI launches the Jazzy ros2 bag recorder on the selected physical domain. It requests /syringe/record, /syringe/status, /joint_states, /tf, /tf_static and /clock. Only available topics contribute messages. GUI-only events stay in the CSV. The adjacent .bag directory and .bag.log share the CSV basename. Allow discovery time before motion. Stopping CSV requests a graceful bag shutdown in the background. Check the toolbar and verify topic counts with `ros2 bag info <bag-directory>`. An absent or failed bag process does not stop the CSV. Data published before the bag subscribers connect may be missing.

Events include GUI commands and console output, serial commands and responses, marks, switch transitions, faults, stops and print lifecycle messages. Periodic heartbeat exchanges are omitted. Records cover the connected console and instrumented nodes, not unrelated ROS traffic. Watch for telemetry gaps. Stopping the log does not stop motion.

## Interfaces

- Reflash the Mega and rebuild syringe_interfaces, syringe_controller and surface_printing_gui for adjustable seeks. The GUI calls /syringe/seek_limit with syringe_interfaces/srv/SeekLimit (toward_top and step_rate_hz). The controller enforces the configured maximum rate. The serial commands TOP and BOTTOM take an optional integer Hz argument. Earlier V7.1 firmware rejects nondefault rates. CSV command events include the selected rate for nondefault moves.
- Trigger services under `/syringe/` are `seek_top`, `seek_bottom`, `clear_travel`, `tare` and `stop`. Seek responses wait for completion. The exclusive backend keeps sending heartbeats while another callback can stop the pump.
- `/syringe/force` uses `syringe_interfaces/srv/ForceControl`. Set calibrate for a known load or specify millinewtons, max_hz and duration_ms for experimental push-only PI. Gains are provisional, 20 Hz/N and 10 Hz/(N·s). Verify them on a fixture first. Zero requested rate suppresses pulses. The feedback variable is force. No barrel diameter or pressure estimate is assumed.
- `/syringe/record` carries JSON arrays of host nanoseconds, line text and timing metadata (legacy two-item arrays are accepted by the GUI) in std_msgs/String. The GUI has no direct serial access. `/syringe/status` retains the legacy state and fault contract.
- Offline tests run with `python3 -m unittest discover -s tests` in the repository. The firmware test uses simulated pins and a clock. Verify real pulse timing, both interlocks, loss of USB, overload response, ADC readings, the physical stop and CSV continuity before any loaded run.

## Bead overlap in the Path designer

In **3 Path → Bead spacing**, keep **Manual** for existing paths. Choose **Measured D + α** to enter a bead diameter in mm, or **Q and Δt + α** to estimate a spherical bead diameter D = ∛(6 Q Δt / π) from measured flow in mm³/s and deposition time per bead in seconds. Enter α as a fraction from 0 to 0.99. For example, D = 0.50 mm and α = 0.20 give a target center spacing S = D(1 − α) = 0.40 mm.

The designer uses S for tube and lead helix axial pitch, spiral radial pitch, or zigzag row spacing. Column tubes use an automatic even column count. The preview reports the actual chord spacing and corresponding geometric overlap after rounding. Lead helices and column tubes also use D as the bead width when converting inner diameter to centerline diameter.

Point spacing still controls waypoint resolution. The model leaves TCP speed, syringe rate and timing unchanged. Generate the path again and replan after changing α. The path request and spec JSON files record the bead model alongside the resolved geometry.
