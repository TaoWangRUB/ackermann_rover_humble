# Simulator in PX4's speed and rate mode: task tracker

## 1. Facts
- [x] 1.1 Rover Speed Rate node, PX4's Ackermann speed / rate / actuator control, the collision monitor's scaling, the steering adapter, what assumed RoverManual in the simulator path (design, Facts).
- [x] 1.2 The installed gz-sim JointPositionController's options (design D7).

## 2. The switch
- [x] 2.1 `start_sim_session.sh --drive-mode speed_rate|manual` (default speed_rate): mode_type, stage-5/7 waits, readiness check, summary, `DRIVE_MODE` in session.env, drive calibration in manual mode only, install-space check.
- [x] 2.2 `drive_mode` launch argument: robot_bringup -> ackermann_nav2_bringup (FollowLane angular_output, monitor without the adapter; `monitor_speed_only` auto) and rover_monitor (verdict's mode name, ego view).
- [x] 2.3 Scenario runner and report: `drive_mode` / `drive_mode_name` in every result, the mode's parameters, the drive watch's dead band only for RoverManual; run_scenario.sh prints the mode.
- [x] 2.4 Simulated steering: 5 rad/s, force PID P 30 / I 200 (0.25 N m) / D 0.02 (design D7).
- [x] 2.5 Simulated drive: a motor line per wheel (JointController force mode, `p_gain` 0.0028, cap 0.28 N m), full throttle 100 rad/s = 3.85 m/s (`start_px4_sitl.sh --fast-wheels`, `RO_MAX_THR_SPEED`, `sim_drive_calibration.yaml` and its tests, session label) (design D8).

## 3. Tests
- [x] 3.1 ackermann_nav2_bringup `test_drive_mode_launch` (24), `test_monitor_steering_launch` default auto; robot_bringup `test_nav2_speed_params` (+3, 6); rover_monitor `test_ego_command_params` (+5, 13); driving_scenarios `test_drive_mode.py` (11).
- [x] 3.2 colcon test of the four packages: ackermann_nav2_bringup 167, robot_bringup 7, rover_monitor 273, driving_scenarios 369; 0 failures. description_robot has no tests.
- [x] 3.3 The rover's launch without `drive_mode`: parameters identical to HEAD 94b690c (design D6; `param_compare.py`).
- [x] 3.4 px4_bringup tests with the new simulator calibration: `test_sim_drive_calibration` 6, `test_launch_drive_calibration` 4, `test_rover_manual_mapping` 8 pass (the package's flake8 and pep257 findings are in files not touched here).

## 4. Proof in the simulator (2026-12-11)
- [x] 4.1 Session with the new default: processes, logs, Control Center, readiness "Rover Speed Rate (active)", z 0.0385 m; PX4 velocity + rates enabled; parameters in force saved.
- [x] 4.2 Tiny forward 0.3 m/s and reverse (with a turn) through the collision monitor.
- [x] 4.3 Steering servo check (four sessions, design D7).
- [x] 4.4 Baseline of PX4's speed and yaw-rate loops, three repeats (design, Baseline): under-steer 77-88 % at 1 m/s, a ~20 Hz limit cycle of the rate loop at 2 m/s, speed loop t90 0.16-0.17 s.
- [x] 4.5 Two laps of `lane_keep_lap` at the 2 m/s profile (design, Baseline): PASS twice, lane deviation max 0.047 / 0.041 m.
- [x] 4.6 Drive before / after (design D8): throttle steps 0 -> 0.3 -> 1 -> 0 and 0 -> 1 -> 2 -> 0 (heading change per step 0.0-0.05 deg, was 0.3-11.5), steady turns at 1 and 2 m/s (93-99 % of the curvature, was 60-86 %), throttle scale (settled speed 0.999-1.001 x throttle x 3.85 m/s), standing and a held stop; feedback off, three repeats after, two before.
- [x] 4.7 With PX4's values as they are: limit-cycle runs at 2 m/s (quiet unless kicked; kicked, 13.5 Hz, larger than before), two laps (FAIL on the stop position 0.12-0.15 m and once on lane deviation 0.103 m), RoverManual sanity (drives; stops 0.26-0.28 m long).

## 5. Left for the next phases
- [x] 5.1 Tuning (PX4 side first) on the corrected drive (D8), PX4 parameters only (design D9): `RO_SPEED_P` 0.5, `RO_SPEED_I` 0.05, `RO_YAW_RATE_P` 0.05, `RO_YAW_RATE_I` 1.0, `RO_YAW_RATE_TH` 0.5 deg/s, `RO_YAW_RATE_CORR` 1, accel / decel / jerk limits off, in `start_px4_sitl.sh --fast-wheels`; sweeps (speed P halved and doubled, the rate loop's cycle onset at 2 and 2.5 m/s, I, the two loops together at three speed gains) and a confirmation in a fresh session, three repeats.
- [x] 5.1a PX4 source, not parameters (design D9, D11): PX4's rate controller took its speed from the throttle (v + 0.485 x acceleration on this drive: the feed-forward over- or under-steers on every speed change and steers the wrong way, PID off, while braking with a negative throttle). Patched on the user's decision of 2026-12-12 (PX4 tree, local `main`): `RA_RATE_SPD_SRC` 1 steers with the measured speed (default 0 unchanged), `RA_RATE_SPD_MIN` its floor; the simulator's start script sets 1 / 0.3. Measured: 100 % of the yaw rate while braking 2 -> 1 m/s (110 %), no wrong-way steering, laps 0.024-0.025 m (0.034 m), servo reversals in the junction 4 per second (17). Not patched: a speed setpoint of 0 still switches the speed PID off (the planning side's `stop_run_on_s` covers it).
- [x] 5.2 Planning side after PX4 (design D10): diagnosis from the laps' command chain (PX4's feed-forward with the throttle's speed while braking carries the junction, bays and curve-end errors; the yaw rate for the commanded speed is 4-6 times smaller and was not changed); the simulator brakes for curves and path ends at 1.5 m/s^2 and for obstacles at 3.0 (`max_obstacle_decel_mps2`), sends the stop's zero early by the motor's run-on (`stop_run_on_s` 0.45) and predicts the pose 0.05 s ahead (`latency_s`, was 0.10); confirmed in a fresh session: three laps PASS (lane deviation max 0.033-0.035 m, p95 0.025-0.029 m, stops within 0.021 m), three lane goals from standstill before the west half circle within 0.032 m, three returns to the top place within 0.011 m / 4.4 deg; the tracking values settable at run time; the tests' model of the simulator's drive is PX4's speed and rate mode on the motor drive (the lane-borrow tests keep theirs). Left: the servo's sawtooth on the command stairs (PX4's I term), and PX4's limit 1 itself (5.1a).
- [x] 5.2a After the PX4 patch (design D12): the simulator's profile brakes at 3.0 m/s^2 again (five pure pursuit laps PASS, lane deviation max 0.022-0.026 m, stops within 0.015 m); the steering law settable at run time, and a run-time set keeps the measured control period (fix); pure pursuit against the feed-forward plus feedback law in the simulator (laps, starts, returns, laps at the rover's timing, two lane-borrow passes, a box stop): pure pursuit stays, the other law remains an option.
- [x] 5.3 Scenario validation in the speed and rate mode (add-driving-scenarios design, round 6, 2026-12-12): 33 runs, 21 PASS, 12 FAIL; lane keeping at 2 m/s and the eight lane-borrow scenarios pass; four FAIL are the known gaps; `stop_for_box` at 2 m/s failed on a stale limit of its 2 m/s copy (corrected).
- [ ] 5.3a From round 6, PX4 side: a speed setpoint of 0 switches PX4's speed PID off and the motor brakes alone (D9 limit 2): `stop_on_cancel` at 0.30 m/s stops after 0.166-0.194 m (limit 0.123), an emergency stop from 2 m/s brakes at 1.4 m/s^2 once the setpoint is 0 (5.8 while it still falls).
- [ ] 5.3b From round 6, planning side: the two crossing scenarios touch the walker (noticed 0.17-0.28 m before the body at 2.0 m/s).
- [x] 5.3c The steering servo at the rover's control period (100 ms): 5.7-7.2 direction changes a second in the junction for a command of 2 (2.0-3.2 at the simulator's own timing). Done (D13): `RO_YAW_RATE_P` 0.02, servo 1.9-2.0 a second at both timings, equal to the command.
- [ ] 5.3d From D13: at a real-time factor capped at 0.20, one lap of two fails on `position_state` alone (samples "unconfirmed" while standing after the final stop).
- [ ] 5.4 Rover: measure the steering servo (wheel angle against time) before its rate loop is tuned; switching the rover to Rover Speed Rate is the user's decision and needs hardware.
