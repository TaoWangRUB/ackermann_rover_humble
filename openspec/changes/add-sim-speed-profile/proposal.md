## Why

The lane controller (FollowLane) drives 0.30 m/s: its speed profile has max = min = 0.30 m/s and
0.5 m/s^2, and the drive mapping of RoverManual reaches its throttle cap at 0.8 m/s commanded,
0.46 m/s in the simulator. The user found that too slow and asked for 2 m/s in the simulator:

- "what's the current max speed of max acc and jerk? it's now running too slow speed. if 2m/s or
  10m/s with 3m/s^2 a reasonable limitation for the current rover rc?"
- "put 2m/s for sim / since anyway there's calib steps on the real rover, apply higher speed in
  sim is fine"

The real rover keeps its values (0.30 m/s and its ESC mapping) until the user calibrates it.

## What Changes

- **Speed profile for the simulator**, `ackermann_nav2_bringup/config/nav2_params_sim_speed.yaml`:
  FollowLane up to 2.0 m/s, at least 0.30 m/s while moving, 3.0 m/s^2 speeding up and braking,
  1.0 m/s^2 across; tracking values for that speed (provisional, from the closed-loop model);
  a collision check long enough to stop from 2.0 m/s; the velocity smoother lets 2.0 m/s and the
  profile's steps through.
- **Drive calibration of the simulated rover**, `px4_bringup/config/sim_drive_calibration.yaml`:
  RoverManual's full-throttle speed and its throttle limits, so the commanded speed is the one
  the drive settles at (2.31 m/s at full throttle when this change was made; 3.85 m/s since the
  simulated drive became a motor with limited torque, `add-sim-speed-rate-drive` D8).
- **Launch arguments, empty by default** (nothing changes without them): `speed_params`
  (ackermann_nav2_bringup, loaded last for the controller server and the velocity smoother),
  `nav2_speed_params` (robot_bringup, passed on), `drive_calibration` (px4_bringup, loaded after
  px4_bridge.yaml for rover_manual_mode).
- **Scripts**: `start_px4_sitl.sh --fast-wheels` (custom model: wheel range 60 rad/s instead of
  30, 2.31 m/s at full throttle; 100 rad/s and 3.85 m/s since `add-sim-speed-rate-drive` D8);
  `start_sim_session.sh` drives the simulator profile by default
  and `--rover-speed` keeps the rover's values (session.env records which);
  `run_scenario.sh` starts the profile a scenario names.
- **Control period of the lane controller** measured from the calls on the node clock (sim time
  in a simulation), because the controller server paces its loop on wall time: in a simulation
  slower than real time a cycle is shorter in sim time than 1 / frequency.
- **Lane controller fixes found at speed**, each off by default and set only in the simulator's
  file, except the hold: the planner's lateral moves keep the length they have at 0.30 m/s
  (`lateral_length_speed_mps`), the obstacle stop is held until the way is free or the stop
  point has moved on (`obstacle_restart_distance_m`, active everywhere; the rover's numbers are
  unchanged), and stops are commanded from 0.30 m/s over a set approach (`stop_approach_m`).
- **Tests** that the rover's launch configuration is unchanged and that the simulator's files
  reach the nodes only when given; tests of the calibration and of the period estimate; the
  closed-loop model at the simulator's limits.

## Impact

- Affected specs: navigation (ADDED requirements).
- Affected code: `ackermann_nav2_bringup` (launch, config, tests), `px4_bringup` (launch, config,
  tests), `robot_bringup` (launch, first tests), `frenet_pursuit_controller` (control period,
  lateral move length, obstacle hold, stop approach, vehicle model, tests), `scripts/start_px4_sitl.sh`, `scripts/start_sim_session.sh`.
- The real rover: no change. Its boot units pass none of the new arguments; its calibration is
  the user's own step (how: `sim_drive_calibration.yaml` header).
