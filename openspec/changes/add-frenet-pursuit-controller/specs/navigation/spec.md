## ADDED Requirements

### Requirement: Lane controller plugin
The system SHALL provide a Nav2 controller plugin `frenet_pursuit_controller::FrenetPursuitController` (package `frenet_pursuit_controller`) whose local planner is a Frenet planner and whose tracking control is pure pursuit on the planner's trajectory. Its planning and tracking logic SHALL live in a library without ROS dependencies that the plugin and the tests both use. The plugin SHALL accept a path in any frame, look up the rover's pose in the path's frame each cycle, and use the costmap's frame only for collision checks. Every parameter SHALL have a documented default (`config/follow_lane.yaml`).

#### Scenario: Plugin loads
- **WHEN** the controller server loads the plugin by its class name and configures it with no parameters set
- **THEN** it SHALL configure and activate with the documented defaults

#### Scenario: Path in another frame than the costmap
- **WHEN** a path arrives in `course` and the local costmap is in `odom`
- **THEN** the rover's pose SHALL be taken in `course` through TF and the collision checks SHALL be made in `odom`

### Requirement: Reference line from a route of chords
The plugin SHALL turn the path into a smooth arc-length reference line with heading and curvature that passes through the route's nodes, so that curves sent as straight chords between graph nodes do not show their kinks in the curvature. A path that reverses direction (a cusp) SHALL be refused.

#### Scenario: Junction turn as chords
- **WHEN** the right junction turn (radius 0.70 m) arrives as 0.22 m chords with poses every 5 cm
- **THEN** the reference line SHALL lie within 2.5 mm of the true lane centre and its curvature SHALL stay below 1.2 times the true curvature

#### Scenario: Path that reverses
- **WHEN** a path turns back on itself
- **THEN** `setPlan` SHALL fail with an invalid-path error

### Requirement: Frenet planner with a 2 s to 8 s horizon
Every plan SHALL evaluate lateral-offset candidates d(s) (quintic polynomials from the start state to the lane centre, end offsets as a parameter list) for horizons from `horizon_min_s` (2.0 s) to `horizon_max_s` (8.0 s) in steps of `horizon_step_s`, with cost = jerk + time + end offset. Candidates beyond the curvature limit (1 / `min_turning_radius_m`) or the lateral acceleration limit, or whose footprint collides in the local costmap, SHALL be rejected, and the cheapest remaining candidate SHALL be taken. The speed profile SHALL respect the speed target and speed limit, the acceleration limits and the curve speed limit, and SHALL stop at the end of the path.

#### Scenario: Offset start
- **WHEN** a plan starts 0.10 m beside the lane centre
- **THEN** the chosen trajectory SHALL reach the lane centre with zero slope at its end and its curvature SHALL stay within the limit

#### Scenario: Obstacle on the lane
- **WHEN** every candidate collides with an obstacle on the lane
- **THEN** the trajectory SHALL stop `obstacle_stop_margin_m` before the first collision and the rover SHALL not touch the obstacle

### Requirement: Trajectory held and re-planned every 5 cycles
The chosen trajectory SHALL be held and re-planned every `replan_every_n_cycles` (5) control cycles, not every cycle. It SHALL be re-planned at once on a new path, a changed speed limit, a tracking error beyond `replan_max_lateral_error_m` or `replan_max_heading_error_rad`, or a collision on the held trajectory. A re-plan SHALL start from the held trajectory's state while the tracking error is within `start_from_held_max_lateral_error_m` and `start_from_held_max_heading_error_rad`, else from the measured state.

#### Scenario: Normal driving
- **WHEN** the rover follows the held trajectory within the thresholds
- **THEN** the trajectory SHALL be re-planned every fifth cycle only, starting from the held state

#### Scenario: Localisation correction
- **WHEN** the rover's pose jumps 3 cm sideways in the middle of a straight
- **THEN** the jump SHALL be treated as a tracking error and driven out, and the rover SHALL be back within 1 cm of the lane centre within 0.6 m in the closed-loop model

### Requirement: Pure pursuit with speed-dependent look-ahead and latency compensation
Tracking SHALL use pure pursuit with the rear axle as reference point: the pose is predicted `latency_s` ahead with the measured speed and yaw rate, the look-ahead distance is clamp(v * `lookahead_time_s`, `lookahead_min_m`, `lookahead_max_m`), the curvature is 2 y / L^2 limited to 1 / `min_turning_radius_m`, and the speed comes from the trajectory's profile at the position where the command takes effect (`speed_latency_s`, negative = `latency_s`). The control period used for the prediction and the stop SHALL be measured from the times of the controller's calls on the node's clock. The output SHALL be a speed and an angular command in the rover's base frame: by `angular_output` either the yaw rate v * curvature (`yaw_rate`, default) or atan(`wheel_base_m` * curvature) / `steering_per_angular_command` (`steering`) for a drive that turns the angular command into a fixed steering angle whatever the speed.

#### Scenario: Latency compensation at the stop
- **WHEN** the plant has 0.10 s dead time and 0.15 s lag on speed and `latency_s` is 0.25 s
- **THEN** the rover SHALL stop within 3 cm of the path end in the closed-loop model, where without compensation it overshoots by about 12 cm

#### Scenario: Look-ahead grows with speed
- **WHEN** the measured speed rises
- **THEN** the look-ahead distance SHALL grow in proportion, within its minimum and maximum

#### Scenario: Drive with a fixed steering angle per unit of command
- **WHEN** `angular_output` is `steering` and the drive steers by a fixed angle per unit of angular command (PX4 RoverManual)
- **THEN** the angular command SHALL be the steering angle for the wanted curvature divided by `steering_per_angular_command`, independent of the speed

### Requirement: Speeds the drive can follow
A commanded speed SHALL be either 0 or at least `min_speed_mps`, and never negative. A rover heading more than `max_heading_error_rad` away from the path, or farther than `max_distance_from_path_m` from it, SHALL get a no-valid-control error instead of a command; reversing SHALL be left to other controllers.

#### Scenario: Stopping at the end
- **WHEN** the rover approaches the end of the path
- **THEN** the commanded speed SHALL step from at least `min_speed_mps` to 0, with no value in between

#### Scenario: Rover facing backwards
- **WHEN** the rover faces against the path direction
- **THEN** the plugin SHALL report that no valid control exists and command no motion

### Requirement: Lane tracking accuracy in the closed-loop model
In the package's closed-loop test (kinematic bicycle at the rear axle; speed and steering each with 0.10 s dead time and 0.15 s lag; pose noise of a few millimetres; paths as the route server sends them) with the default parameters, the sideways error from the true lane centre SHALL be at most 2 cm (95 %) on straights and 4 cm (95 %) in turns, at most 6 cm anywhere, and the stop SHALL be within 3 cm of the path end; the commanded curvature SHALL never exceed the limit.

#### Scenario: Hall lap and junction turns
- **WHEN** the closed-loop test drives the forward loop lap and both junction turn sequences (radius 0.70 m and 1.10 m) with three noise seeds
- **THEN** every run SHALL meet the targets above

#### Scenario: Offset start on a straight
- **WHEN** the rover starts 0.10 m beside the lane and 10 degrees off its heading
- **THEN** after the first capture (error below 2 cm) the straight SHALL meet the targets above

### Requirement: Trajectory and look-ahead for people
The plugin SHALL publish the held trajectory as `nav_msgs/Path` on `optimal_trajectory` in the path's frame (the topic the Control Center's ego view reads) and the look-ahead point as a `visualization_msgs/Marker`, every control cycle.

#### Scenario: Ego view
- **WHEN** the plugin drives a lane route
- **THEN** `/optimal_trajectory` SHALL carry the trajectory ahead of the rover, at least 1 m long and at most 100 poses

### Requirement: Lane controller beside MPPI
The lane controller SHALL be loadable in the controller server beside MPPI under the id `FollowLane`, selected by the launch argument `lane_controller` (`mppi` or `frenet`, default `mppi`) of `ackermann_nav2_bringup`'s `nav2_bringup.launch.py`, passed through `robot_bringup.launch.py` and `scripts/start_sim_session.sh --lane-controller`. With `mppi` the launch SHALL start the same nodes with the same parameter files and behaviour trees as before the argument existed. With `frenet` and a course with lanes, the lane behaviour tree SHALL drive with `FollowLane` and a goal checker `lane_goal_checker` (0.10 m, 0.35 rad), and every other tree SHALL keep MPPI with the general goal checker; the package's tree files SHALL stay unchanged, and a tree without the expected nodes SHALL stop the launch.

#### Scenario: Default launch
- **WHEN** the stack starts without the new launch argument
- **THEN** every behaviour tree SHALL use MPPI as before and the controller server SHALL get the same parameters as before

#### Scenario: Lane controller selected
- **WHEN** the launch argument selects the lane controller and a lane goal is sent
- **THEN** the lane tree SHALL follow the route with `FollowLane` and stop within 10 cm of the route end in the simulator

#### Scenario: Lane goals in the simulator
- **WHEN** the simulator session drives start, goal_cross, goal_east and goal_bays with `--lane-controller frenet` and lane markings on
- **THEN** every goal SHALL be reached forward only, the lane deviation (95 %) SHALL be at most 3 cm on straights, 5 cm in curves and 6 cm at junctions, at most 10 cm anywhere, and each drive SHALL take at most 20 % longer than with MPPI
