# Simulator speed profile: task tracker

Worktree `.worktrees/step7`, branch `wip/step7-sim-speed` (uncommitted, for review). See
`design.md` for the decisions S1 to S15 and the numbers.

## Implementation, without the simulator

- [x] 1.1 Check the facts (smoother override of `reversible_drive`, wall-time loops in the Nav2
  binaries, wheel bridge mapping, spawned URDF, camera near clip).
- [x] 1.2 `nav2_params_sim_speed.yaml`, `sim_drive_calibration.yaml` (S2, S3, S5).
- [x] 1.3 Launch arguments `speed_params`, `nav2_speed_params`, `drive_calibration`, empty by
  default (S1).
- [x] 1.4 `start_px4_sitl.sh --fast-wheels`; `start_sim_session.sh` profile and `--rover-speed`
  (written, not run).
- [x] 1.5 `ControlPeriodEstimator` in the lane controller, unit tests for wall-time loops at RTF
  0.25 to 1, a sim-time loop, coarse clocks, pauses, resets, overruns (S6).
- [x] 1.6 Closed-loop model at the simulator's limits with today's plant, sweep of the tracking
  values, plant variants, obstacle stop with the camera's reach and near clip (S4, S5;
  provisional).
- [x] 1.7 Calibration tests of the drive mapping with the parameter files.
- [x] 1.8 Launch tests: the rover unchanged, the simulator's files only when given (S8).
- [x] 1.9 Measurement tools (S7).
- [x] 1.10 This change; `openspec validate add-sim-speed-profile --strict`.
- [x] 1.11 Cause of the deviation at speed found in the model: the plan's lateral moves grew with
  the speed (S9, `lateral_length_speed_mps`, simulator 0.30); the remaining sensitivity is the
  pursuit loop at the 0.6 m look-ahead cap (S4); robustness map and plant variants.
- [x] 1.12 Cause of the obstacle touch at short periods found (S10): obstacle stop held
  (`obstacle_restart_distance_m`); stops commanded from 0.30 m/s (`stop_approach_m`, simulator
  0.5 m, margin 0.15 m); every existing model test unchanged.
- [x] 1.13 Check length 2.2 m for the lane change; camera 0.198 m ahead of base_link, near-clip
  beams -inf (S5).
- [x] 1.14 Arc entry speeds checked: the drive lags the profile into the curve (measurements).
- [x] 1.15 Speed command leads by the drive's delay plus the measured control period
  (`speed_hold_periods`, simulator 1.0; `speed_latency_s` 0.10 s measured) (S11).
- [x] 1.16 Feed-forward steering law and steering latency hold tried in the model, not used by
  the simulator file, removed again (S12).
- [x] 1.17 On top of the scenario runner (change add-driving-scenarios): session.env records the
  profile started (`SPEED_PROFILE=sim|rover`); `run_scenario.sh` starts `--rover-speed` for a
  scenario with speed profile `rover`, the default for `sim` and `any`, and a running session
  with the other profile does not fit (nothing run, or `--fresh` restarts it).

## Measurement in the simulator

- [x] 2.1 Throttle steps 0.30 to 2.31 m/s on a straight, true speed from Gazebo: one scale factor
  or a table; speed dead time and lag, up and down (braking response for `speed_latency_s`).
- [x] 2.2 Control period on both clocks during a lane drive; the plugin's estimate against it
  (S14: 100 ms wall = 48-50 ms sim at a real-time factor of 0.5; the plugin's estimate 48/51/100 ms).
- [x] 2.3 Plant latency (speed and steering) at 1 and 2 m/s; the model's plant updated.
- [ ] 2.4 Lane camera frame rate and acceptance at 2 m/s; course position confirmed throughout.
- [ ] 2.5 Collision monitor state on the lanes and before an obstacle at 2 m/s.
- [x] 2.6 Tracking values from the model with the measured plant; robustness checked. If the
  measured steering response lies outside the window of S4, a change of the pursuit law first.
- [ ] 2.7 Laps and junction goals at 2 m/s: deviation, stops, top speeds, tilt, RTAB-Map, both
  cameras, Nav2 active.
- [ ] 2.8 Obstacle stop from 2 m/s: clearance 0.05 to 0.15 m, the blind part of the stop.
- [x] 2.9 `--rover-speed` session unchanged against the earlier runs.
- [x] 2.10 Velocity smoother limit with the speed file fixed (S13): the launch file's dictionary
  carries the profile's `max_velocity`; launch test.
- [ ] 2.11 Collision monitor and the steering command (S13): the user decides the way out before
  laps at 2.0 m/s (2.5 measured on the lanes, not before an obstacle; 2.4, 2.7, 2.8 open).
- [x] 2.12 Control loop timing at 2 m/s (S14): planner time, intervals per stage, laps quiet and
  under load, the rover's and the proposed rates in sim time, reaction to a box that appears 1.4
  and 2.0 m ahead (18 runs, no hit). Rates unchanged (lead).
- [ ] 2.13 Why more controller cycles per metre track worse in the simulator (S14: cause open).
  Tried in the model (S15, 2026-12-11): the effect does not reproduce with the chain options
  taken from the measurements; a pose prediction from the steering commands in flight does not
  widen the delay window and is not kept; the lane controller computing every 0.1 s of model time
  is not better either. The model lacks what causes it; open.
