## Why

The user's rule of 2026-12-11: "You shall use the speed&rate mode to tune and do scenarios
validation!" Until now every simulator session ran in RoverManual (`start_sim_session.sh` started
`px4_bringup mode_type:=manual`): throttle = speed / full-throttle speed and a wheel angle per unit
of angular command, with no feedback in PX4. The user said on 2026-11-14 already that RoverManual
"is not really calibrated, it's just used for roughly drive"; precise speed belongs to PX4's
closed-loop modes. In PX4's Rover Speed Rate mode the stack sends a body speed and a yaw rate, and
PX4 closes both loops (speed: feed-forward through `RO_MAX_THR_SPEED` + PID on its own speed
estimate; yaw rate: feed-forward `atan(yaw rate x wheel base / speed) x RO_YAW_RATE_CORR` + PID,
normalised by `RA_MAX_STR_ANG`).

The same day (17:15) the user asked that the simulated steering move like a hobby servo of a
rover this size before PX4's side is tuned: the simulated steering joints moved at most 1.0 rad/s
and settled 0.010-0.015 rad off the commanded angle (open-loop test plant3).

## What Changes

- **Drive mode of the simulator session**: `scripts/start_sim_session.sh --drive-mode
  speed_rate|manual`, default `speed_rate`. It sets px4_bringup's `mode_type`, the node and mode
  name the start waits for, the readiness line, the summary, and `DRIVE_MODE=` in `session.env`.
  RoverManual's simulator drive calibration is given in manual mode only.
- **One launch argument for the mode, `drive_mode` (manual | speed_rate, default manual)**:
  robot_bringup passes it to ackermann_nav2_bringup and rover_monitor. In Nav2 with `speed_rate`
  FollowLane sends a yaw rate (`angular_output: yaw_rate`) and the collision monitor runs without
  the steering adapter (`monitor_speed_only` is now `auto`: true for manual, false for speed_rate;
  true with speed_rate is refused). In rover_monitor the readiness verdict follows the mode's
  status ("Rover Speed Rate") and the ego view reads angular.z as a yaw rate.
- **Scenario results name the drive mode**: `result.json` `drive_mode` / `drive_mode_name`, the
  console table, run_scenario.sh's run line; the runner records the parameters of the mode that
  runs and applies RoverManual's speed dead band to its drive watch only in manual mode.
- **Simulated steering = a servo**: both steering joints 5 rad/s (velocity limit), held by a
  force PID (P 30, I 200 capped at 0.25 N m, D 0.02, torque cap 3 N m) instead of P 10. The
  5 rad/s is the lead's estimate, not measured on the rover (design).
- **Tests** for the switch in every package touched.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: Nav2 launches for a drive mode; with the speed and rate mode the lane controller
  sends yaw rates and the collision monitor keeps the commanded curvature.
- `robot-description`: the simulated steering joints move and hold like a hobby servo.

## Impact

- Code: `scripts/start_sim_session.sh`, `scripts/run_scenario.sh`; `ackermann_nav2_bringup`
  (launch file, FollowLane overlay comment, tests); `robot_bringup` (launch argument, test);
  `rover_monitor` (launch argument, yaml comments, test); `driving_scenarios` (runner, report,
  cli, test); `description_robot` (steering joints and controllers of the simulated rover).
- The rover is unchanged: it boots RoverManual (`rover-px4-bringup.service.in mode_type:=manual`),
  and without `drive_mode` every launch gives exactly the parameters it gave before (design,
  "Rover unchanged"). Switching the rover is the user's decision and needs hardware.
- Not done here: no PX4 parameter tuning, no PX4 source change. The baseline of PX4's loops and
  two laps are measured as they are (design, Baseline) for the tuning phase.
