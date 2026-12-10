## ADDED Requirements

### Requirement: The collision monitor limits the speed only
With `monitor_speed_only:=true` (the default of `nav2_bringup.launch.py`, composed and not) the
velocity smoother's output SHALL reach the collision monitor through the steering adapter
(`monitor_steering_adapter`) and the monitor's output SHALL reach `/cmd_vel` through it. Towards
the monitor the adapter SHALL keep `linear.x` and SHALL put into `angular.z` the yaw rate the
rover turns at for the steering command: `v * tan(delta) / wheel_base`, with
`delta = steering_per_command * clamp(u, -max_steering_command, max_steering_command)`, negated
while reversing when the drive mirrors its steering (`reversible_drive`), and 0 at v = 0. Towards
the drive it SHALL keep the monitor's header and `linear.x` and SHALL put into `angular.z` the
newest steering command unchanged, or 0 if that command is older than `steering_timeout_s` (wall
time) or none has arrived. It SHALL publish one message per message received, in both
directions. `wheel_base` and `steering_per_command` SHALL be FollowLane's `wheel_base_m` and
`steering_per_angular_command`. With `monitor_speed_only:=false` the monitor SHALL read
`cmd_vel_smoothed` and write `cmd_vel` itself.

#### Scenario: The monitor slows the rover in a curve
- **WHEN** the monitor scales the speed of a command (v, u) by a ratio r while the rover drives an arc
- **THEN** `/cmd_vel` SHALL carry `r * v` and the steering command `u`, unchanged

#### Scenario: The monitor projects the real curve
- **WHEN** the smoother sends 1.48 m/s with steering command 0.40
- **THEN** the monitor SHALL get 1.48 m/s and a yaw rate of `1.48 * tan(0.36 * 0.40) / 0.174` rad/s, the curvature the drive steers whatever the speed

#### Scenario: Reversing
- **WHEN** the smoother sends a negative speed with a positive steering command and the drive is reversible
- **THEN** the monitor SHALL get a positive (counter-clockwise) yaw rate, as the drive's mirrored steering turns the rover

#### Scenario: Steering command too old
- **WHEN** the monitor publishes while the newest steering command is older than `steering_timeout_s`
- **THEN** `/cmd_vel` SHALL carry the monitor's speed with `angular.z` 0

#### Scenario: Switched off
- **WHEN** Nav2 is launched with `monitor_speed_only:=false`
- **THEN** no adapter SHALL run and the chain SHALL be `cmd_vel_smoothed` -> collision_monitor -> `cmd_vel`
