# Frenet pursuit controller: task tracker

Branch: `task/motion-control-tuning` (uncommitted, for review). See
`design.md` for the decisions D1 to D8 and the measurements.

## Phase A: package and tests, without the simulator

### 1. Interface

- [x] 1.1 Read `nav2_core::Controller` (Nav2 1.3.11) and a reference controller; note what Humble lacks (`controller_exceptions.hpp`, `cancel()`, `reset()`).
- [x] 1.2 Check facts: `base_link` at the rear axle (URDF), route path format (chords; orientations: phase A said identity, phase B found them set along the path, see design Context), what the ego view reads (`/optimal_trajectory`, `nav_msgs/Path`), local costmap size.

### 2. Library (`frenet_pursuit_controller_core`, no ROS)

- [x] 2.1 Reference line: cusp check, collinear filter, Douglas-Peucker, knots, natural cubic spline, 2 cm table, end extensions, windowed projection (D2).
- [x] 2.2 Frenet conversions (Cartesian to Frenet and back, heading offset, curvature) and the quintic with its jerk integral.
- [x] 2.3 Speed profile: target, curve limit, acceleration limits, minimum speed, stop (D3).
- [x] 2.4 Frenet planner: horizons 2 s to 8 s, cost, curvature and lateral acceleration checks, lazy collision checks, stop before an obstacle (D3).
- [x] 2.5 Pure pursuit with pose prediction and speed-dependent look-ahead (D5).
- [x] 2.6 `FrenetPursuit`: hold, re-plan every n cycles and on events, start from held or measured state, stop logic, refusal of reversing (D4, D5, D6).
- [x] 2.7 Vehicle model for tests: kinematic bicycle at the rear axle, dead time and first-order lag on speed and steering, optional fixed steering per yaw rate (the RoverManual mapping).

### 3. Plugin

- [x] 3.1 `FrenetPursuitController` (pluginlib export): parameters with defaults, TF to the path frame, costmap collision function, `setSpeedLimit`, errors (D1, D5).
- [x] 3.2 Outputs: `optimal_trajectory` (`nav_msgs/Path`) and the look-ahead marker (D7).
- [x] 3.3 `config/follow_lane.yaml`: every parameter with its default and a comment; a test keeps it equal to the code.

### 4. Tests and measurements

- [x] 4.1 Unit tests: reference line (including the hall's junction turns as chords), Frenet planner and speed profile, pure pursuit.
- [x] 4.2 Closed loop against the targets: straight from 0.10 m and plus or minus 10 degrees, the hall lap with a 3 cm step, both junction sequences; three seeds.
- [x] 4.3 Comparisons: re-plan every cycle against every 5 (from the held and from the measured state); latency off, half, on, double; 10 Hz against 20 Hz; plant mismatch; look-ahead.
- [x] 4.4 Time per planning and tracking cycle (library and plugin).
- [x] 4.5 Plugin test through pluginlib with a real `Costmap2DROS` and a TF buffer: defaults, steering sign, reversing refused, obstacle stop, time per cycle.
- [x] 4.6 OpenSpec change validated with `--strict`.

## Phase B: integration and simulator

### 5. Integration (D6 to D8)

- [x] 5.1 Load `FollowLane` beside MPPI: overlay `src/ackermann_nav2_bringup/config/nav2_params_follow_lane.yaml`, loaded after `nav2_params.yaml` only when selected (so `mppi` keeps exactly the old parameter files).
- [x] 5.2 Launch argument `lane_controller:=mppi|frenet` (default `mppi`) in `nav2_bringup.launch.py`, passed through `robot_bringup.launch.py` and `scripts/start_sim_session.sh --lane-controller`; free-space trees keep MPPI.
- [x] 5.3 Lane trees: with `frenet` the launch writes checked copies of the package's trees (lane tree: `ControllerSelector` default `FollowLane`, `goal_checker_id` `lane_goal_checker`; navigate-through-poses tree: `general_goal_checker`); the tree files themselves are unchanged.
- [x] 5.4 Second goal checker `lane_goal_checker` (0.10 m, 0.35 rad) for lane goals.
- [x] 5.5 Velocity smoother and the minimum speed: measured; the smoother passes lane commands unclipped and its stop ramp adds one to two cycles at minimum throttle, compensated by `speed_latency_s`; no change.
- [x] 5.6 Output that inverts RoverManual's fixed steering per unit of angular command: `angular_output: steering` with `wheel_base_m` and `steering_per_angular_command`; `yaw_rate` stays the default of the plugin.
- [x] 5.7 Control period measured by the plugin (the controller server's loop runs on wall time).
- [x] 5.8 Check that `lane_controller:=mppi` launches exactly what the launch file launched before (both versions evaluated, every node's parameters, remappings and arguments compared).

### 6. Measurements in the simulator

- [x] 6.1 Drive mapping: steady curvature and yaw rate against the angular command at two speeds, speed against the speed command (Gazebo true pose, sim time).
- [x] 6.2 Speed steps and steering steps against Gazebo's true pose: dead time and lag, from `/cmd_vel` and from the controller's output; `latency_s` and `speed_latency_s` set from them with the closed-loop model of the measured plant.
- [x] 6.3 The three lane goals (start, goal_cross, goal_east, goal_bays) with `FollowLane`, lane markings on, fresh session: lane deviation per straight, curve and junction, stop error, drive time, controller_server CPU; against the lead's MPPI baseline.
- [x] 6.4 Targets: straight 95 % <= 3 cm, curve <= 5 cm, junction <= 6 cm, max <= 10 cm, stop within 10 cm of the route end, drive time at most 20 % above MPPI's.
- [x] 6.5 The same set with the odometry drift test setting (`--sim-odom-drift 1.02,0.3`).
- [x] 6.6 MPPI on the same three goals with the changed launch files (`lane_controller` default): behaviour and controller_server CPU.

### 7. Not done

- [ ] 7.1 The real rover: its steering per unit of angular command, dead times and lags must be measured there before `FollowLane` drives it; the simulator's values do not carry over.
- [ ] 7.2 A rectangle footprint for the collision checks (Risks); not needed in the simulator drives.
