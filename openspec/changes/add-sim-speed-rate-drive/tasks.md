# Simulator in PX4's speed and rate mode: task tracker

## 1. Facts
- [x] 1.1 Rover Speed Rate node, PX4's Ackermann speed / rate / actuator control, the collision monitor's scaling, the steering adapter, what assumed RoverManual in the simulator path (design, Facts).
- [x] 1.2 The installed gz-sim JointPositionController's options (design D7).

## 2. The switch
- [x] 2.1 `start_sim_session.sh --drive-mode speed_rate|manual` (default speed_rate): mode_type, stage-5/7 waits, readiness check, summary, `DRIVE_MODE` in session.env, drive calibration in manual mode only, install-space check.
- [x] 2.2 `drive_mode` launch argument: robot_bringup -> ackermann_nav2_bringup (FollowLane angular_output, monitor without the adapter; `monitor_speed_only` auto) and rover_monitor (verdict's mode name, ego view).
- [x] 2.3 Scenario runner and report: `drive_mode` / `drive_mode_name` in every result, the mode's parameters, the drive watch's dead band only for RoverManual; run_scenario.sh prints the mode.
- [x] 2.4 Simulated steering: 5 rad/s, force PID P 30 / I 200 (0.25 N m) / D 0.02 (design D7).

## 3. Tests
- [x] 3.1 ackermann_nav2_bringup `test_drive_mode_launch` (24), `test_monitor_steering_launch` default auto; robot_bringup `test_nav2_speed_params` (+3, 6); rover_monitor `test_ego_command_params` (+5, 13); driving_scenarios `test_drive_mode.py` (11).
- [x] 3.2 colcon test of the four packages: ackermann_nav2_bringup 167, robot_bringup 7, rover_monitor 273, driving_scenarios 369; 0 failures. description_robot has no tests.
- [x] 3.3 The rover's launch without `drive_mode`: parameters identical to HEAD 94b690c (design D6; `param_compare.py`).

## 4. Proof in the simulator (2026-12-11)
- [x] 4.1 Session with the new default: processes, logs, Control Center, readiness "Rover Speed Rate (active)", z 0.0385 m; PX4 velocity + rates enabled; parameters in force saved.
- [x] 4.2 Tiny forward 0.3 m/s and reverse (with a turn) through the collision monitor.
- [x] 4.3 Steering servo check (four sessions, design D7).
- [x] 4.4 Baseline of PX4's speed and yaw-rate loops, three repeats (design, Baseline): under-steer 77-88 % at 1 m/s, a ~20 Hz limit cycle of the rate loop at 2 m/s, speed loop t90 0.16-0.17 s.
- [x] 4.5 Two laps of `lane_keep_lap` at the 2 m/s profile (design, Baseline): PASS twice, lane deviation max 0.047 / 0.041 m.

## 5. Left for the next phases
- [ ] 5.1 Tuning (PX4 side first): `RO_YAW_RATE_CORR` or the feed-forward against the measured under-steer, the rate PID and its 2 m/s limit cycle, `RO_YAW_RATE_TH` (slow drift is invisible below 3 deg/s), the speed loop, PX4's speed estimate against the truth.
- [ ] 5.2 Planning side after PX4 (FollowLane latencies and look-ahead were set for RoverManual's plant).
- [ ] 5.3 Scenario validation in the speed and rate mode (the suite's verdicts so far are RoverManual's).
- [ ] 5.4 Rover: measure the steering servo (wheel angle against time) before its rate loop is tuned; switching the rover to Rover Speed Rate is the user's decision and needs hardware.
