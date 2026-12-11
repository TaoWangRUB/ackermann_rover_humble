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
- **Simulated drive = a motor with limited torque, wheels free to differ** (lead's brief of
  2026-12-11, 20:16): each wheel on its own motor line (JointController force mode, 0.28 N m stall
  torque, time constant about 0.5 s) instead of four wheels forced to one speed within one
  sample, which slid all four tyres at every throttle step and scrubbed in every turn (60-86 % of
  the commanded curvature). Full throttle 3.85 m/s (`--fast-wheels` 100 rad/s; `RO_MAX_THR_SPEED`
  and RoverManual's simulator calibration follow). Estimates with sources (design D8).
- **Tests** for the switch in every package touched.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: Nav2 launches for a drive mode; with the speed and rate mode the lane controller
  sends yaw rates and the collision monitor keeps the commanded curvature.
- `robot-description`: the simulated steering joints move and hold like a hobby servo.
- `robot-description`: the simulated drive is a motor with limited torque, its wheels free to differ.

## Impact

- Code: `scripts/start_sim_session.sh`, `scripts/run_scenario.sh`; `ackermann_nav2_bringup`
  (launch file, FollowLane overlay comment, tests); `robot_bringup` (launch argument, test);
  `rover_monitor` (launch argument, yaml comments, test); `driving_scenarios` (runner, report,
  cli, test); `description_robot` (steering joints, steering and wheel controllers of the
  simulated rover); `scripts/start_px4_sitl.sh` (`--fast-wheels` range, `RO_MAX_THR_SPEED`);
  `px4_bringup` (`sim_drive_calibration.yaml` and its tests). The change `add-sim-speed-profile`
  names the new full-throttle speed in its "Simulated drive calibration" requirement (3.85 m/s, D8).
- The rover is unchanged: it boots RoverManual (`rover-px4-bringup.service.in mode_type:=manual`),
  and without `drive_mode` every launch gives exactly the parameters it gave before (design,
  "Rover unchanged"). Switching the rover is the user's decision and needs hardware.
- **PX4's speed and yaw-rate loops tuned on that drive**, parameters only, in
  `start_px4_sitl.sh --fast-wheels` (design D9): `RO_SPEED_P` / `I` 0.5 / 0.05, `RO_YAW_RATE_P` /
  `I` 0.05 / 1.0, `RO_YAW_RATE_TH` 0.5 deg/s.
- Not done here: no PX4 source change (two limits of PX4's code that parameters cannot remove are
  measured in design D9), and the planning side is not tuned for this drive yet (tasks 5.2).
