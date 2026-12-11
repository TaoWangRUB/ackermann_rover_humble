## ADDED Requirements

### Requirement: Nav2 launches for the PX4 drive mode
`nav2_bringup.launch.py` SHALL take a `drive_mode` argument, `manual` (default) or `speed_rate`,
and robot_bringup SHALL pass its own `drive_mode` (default `manual`) to it and to rover_monitor.
With `manual` every node SHALL get the parameters it had before the argument existed. With
`speed_rate` the lane controller FollowLane SHALL send a yaw rate (`angular_output: yaw_rate`) and
the collision monitor SHALL read `cmd_vel_smoothed` and write `cmd_vel` itself, without the
steering adapter; nothing else SHALL change. `monitor_speed_only` SHALL default to `auto` (the
adapter with `manual` only) and SHALL refuse `true` with `speed_rate`.

#### Scenario: The rover's launch
- **WHEN** Nav2 is launched without `drive_mode`
- **THEN** FollowLane SHALL send steering commands and the steering adapter SHALL run, with the
  parameters of every node as before

#### Scenario: The simulator session
- **WHEN** Nav2 is launched with `drive_mode:=speed_rate`
- **THEN** FollowLane SHALL send `v x curvature` as angular.z and the collision monitor, scaling
  speed and yaw rate by the same ratio, SHALL keep the commanded curvature when it slows the rover

### Requirement: The simulator session drives in PX4's speed and rate mode
`scripts/start_sim_session.sh` SHALL start px4_bringup with `mode_type:=speed_rate` unless
`--drive-mode manual` is given, SHALL give Nav2 and rover_monitor the same drive mode, SHALL wait
for that mode's node and announcement, SHALL warn when the readiness verdict names another mode,
and SHALL write `DRIVE_MODE` to `session.env`. RoverManual's drive calibration SHALL be given in
manual mode only. Every scenario result SHALL name the session's drive mode; a `session.env`
without `DRIVE_MODE` SHALL count as `manual`.

#### Scenario: Default session
- **WHEN** a simulator session starts without `--drive-mode`
- **THEN** PX4 SHALL run Rover Speed Rate, the readiness verdict SHALL name "Rover Speed Rate",
  and a scenario result SHALL carry `drive_mode: speed_rate`
