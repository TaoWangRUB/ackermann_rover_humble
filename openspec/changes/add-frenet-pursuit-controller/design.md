## Context

The rover (1/10 Ackermann, 0.303 x 0.174 m, wheel base 0.174 m) drives in a
hall with painted lanes 0.40 m wide. A Nav2 goal on the lanes gives a route
from the route server along the lane centres: frame `course`, computed once
per goal, graph nodes at equal steps of at most 0.25 m per lane piece, edges
densified to poses every 5 cm. Curves therefore arrive as chords: the right
junction turn (radius 0.70 m, 1.10 m long) as 5 chords of 0.22 m with an
18 degree kink per node, the left turn (radius 1.10 m, 1.73 m long) as 7
chords of 0.247 m with 12.9 degrees per node. nav2_route's `PathConverter`
points each pose toward the next one and the last pose along the last edge
(phase A wrongly said identity; corrected in phase B from the source and
the recorded routes, whose last poses had headings of 90.0, -86.1 and 180.0
degrees). The orientations therefore carry the chord kinks; the reference
line uses only the positions. Nav2's goal checker compares the rover's
heading with the last pose's.

Facts this design rests on (checked 2026-12-09):

- Nav2 1.3.11 (Jazzy) `nav2_core::Controller`: `configure`, `cleanup`,
  `activate`, `deactivate`, `setPlan`, `computeVelocityCommands`,
  `setSpeedLimit`, plus virtual `cancel()` and `reset()`; exceptions in
  `nav2_core/controller_exceptions.hpp`. Humble has neither `cancel()`,
  `reset()` nor that header. The rover image is Jazzy too.
- `controller_server` passes the last odometry twist as the velocity (no
  smoothing), runs at 10 Hz, and the `velocity_smoother` follows it (20 Hz,
  2.5 m/s^2). Phase B: both loops run on wall time (`rclcpp::WallRate` in
  the controller server's loop), so in the simulator at a real-time factor
  of about 0.37 one control period is about 0.27 s of sim time; the plugin
  therefore measures its period (D5).
- In the URDF the rear wheel joints are at x = 0 of `ackermann/base_link`
  and the front steering joints at x = 0.174 m: `base_link` is the rear axle
  centre, the reference point pure pursuit needs.
- The Control Center's ego view reads `/optimal_trajectory`
  (`nav_msgs/Path`, best effort, at most 1 s old by receive time, 80 points,
  transformed into the base frame through TF from the path's frame).
- The real ESC does not move below about 0.27 m/s.
- The local costmap is an 8 x 8 m rolling window in `odom`, `robot_radius`
  0.22 m, inflation 0.10 m, unknown space not tracked.

## Goals / Non-Goals

Goals: hold the lane centre within a few centimetres on straights, curves
and junction turns; stop at the route end; never command a speed the ESC
cannot drive; cost far less CPU than MPPI; the four points the user asked
for, each visible in code and tested.

Non-goals: passing an obstacle inside the lane (no room: about 9 cm each
side), reversing, parking, free-space driving (MPPI stays for those).

## The user's four requirements

| # | Requirement | Where it is met | Checked by |
|---|---|---|---|
| 1 | Local planner = Frenet planner + pure pursuit | `FrenetPlanner` plans, `purePursuit` tracks the held plan; `FrenetPursuit::step` is one control cycle of both (D3, D5) | all closed-loop tests |
| 2 | Pure pursuit with a speed-dependent look-ahead that compensates the system latency | L = clamp(v * `lookahead_time_s`, min, max) from the pose predicted `latency_s` ahead (D5) | `PurePursuit.*` tests; comparison latency off / half / on / double |
| 3 | The Frenet planner always plans a 2 s to 8 s horizon | candidates T = 2.0, 2.5, ... 8.0 s (13), every plan (D3) | `FrenetPlanner.*` tests |
| 4 | The trajectory is updated every 5 cycles, not every cycle | `replan_every_n_cycles` = 5, the plan is held in between; early re-plan only on events (D4) | comparison every cycle against every 5 |

## Decisions

### D1. A package of its own with a ROS-free core

`src/frenet_pursuit_controller`: a static library
`frenet_pursuit_controller_core` (reference line, Frenet conversions, speed
profile, planner, pure pursuit, the cycle `FrenetPursuit`, and a vehicle
model used only by tests) and the plugin library
`frenet_pursuit_controller` with the class
`frenet_pursuit_controller::FrenetPursuitController`. The plugin only
converts messages, looks up TF, wraps the costmap as a collision function
and publishes; the hold and re-plan logic is in `FrenetPursuit`, so the
closed-loop tests run exactly what the plugin runs.

Distro guards: `controller_exceptions.hpp` behind `__has_include` (falls
back to `PlannerException` on Humble); `reset()` declared without
`override`; `cancel()` not overridden (Nav2's default cancels at once).

### D2. Reference line in the path's frame

From the path positions:

1. drop duplicates; refuse a path with a reversal (direction change above
   2.0 rad between segments, a cusp) or fewer than two distinct points;
2. drop points where the path does not turn (below 1e-3 rad): on a chord the
   5 cm poses are collinear in float, and Douglas-Peucker would otherwise
   pick one of them by a float tie as a knot (measured: the loop's 1.8 m arc
   then got a curvature peak of 1.27 1/m instead of 0.556);
3. Douglas-Peucker at 3 mm: keeps the route nodes, which lie on the true
   arc, drops the chord interiors;
4. add knots on long straights so no two are more than 0.25 m apart;
5. natural cubic spline x(u), y(u) through the knots (u = chord length);
6. arc length by Simpson's rule, then a table every 2 cm with x, y, heading,
   curvature and its derivative;
7. 3 m straight extensions before the start and after the end along the end
   headings, so projection and the look-ahead never run off the line.

Projection: windowed search around the last position (the whole first
2 m on the first cycle), segment refinement, then Newton steps; round trip
exact to float precision.

Each cycle the rover's pose is looked up in the path's frame
(`lookupTransform(path_frame, pose frame, latest)`). A correction of the
localisation therefore shows up as a tracking error and is driven out like
one; it never moves the plan. Only the collision check goes to the costmap
frame (one 2D transform per cycle).

Measured against the true lane centre (route chords as the route server
sends them): within 2.08 mm at radius 0.70 m (chord sagitta 8.6 mm),
1.40 mm at 1.10 m, 0.38 mm at 1.8 m; curvature peak 1.648 1/m at 0.70 m
(true 1.429, +15 %), 1.027 at 1.10 m (true 0.909), 0.621 at 1.8 m (true
0.556); mid-arc curvature within 10 %; on the straights next to a turn
below 0.15 1/m.

### D3. Frenet planner, low-speed form

Werling et al. 2010, low-speed mode: lateral offset as a function of arc
length, d(s).

- Longitudinal: one speed profile v(s) along the reference line, built per
  plan: target speed (the lower of `max_speed_mps` and the speed limit, at
  least `min_speed_mps`), curve limit v <= sqrt(a_lat / |kappa|) from the
  reference curvature, acceleration and deceleration limits (forward and
  backward pass), stop at the path end; never between 0 and the minimum
  speed (the profile approaches a stop at the minimum speed and is 0 from
  the stop on).
- Lateral: for each horizon T from `horizon_min_s` to `horizon_max_s` in
  `horizon_step_s` (2.0 to 8.0 s in 0.5 s: 13 candidates) and each lateral
  end offset (v1: only 0, the lane centre), a quintic d(s) from the start
  state (d, d', d'') to (d_end, 0, 0) over S = s(T) - s0, where s(T) comes
  from the speed profile (at least `min_lateral_length_m`). After S the
  trajectory stays at d_end.
- Cost = `weight_jerk` * integral of d'''(s)^2 ds (closed form) +
  `weight_time` * T + `weight_end_offset` * d_end^2.
- Rejected: curvature of the trajectory (Frenet to Cartesian, every 5 cm)
  beyond 1 / `min_turning_radius_m`, or lateral acceleration v^2 * |kappa|
  beyond `max_lateral_accel_mps2`. Longitudinal acceleration is within its
  limits by construction of the profile. If no candidate is feasible, the
  least violating one is taken (pure pursuit clamps the curvature anyway).
- Collision: candidates are checked lazily in cost order over the first
  `collision_check_length_m` (footprint every 5 cm); the first free one is
  taken. If all collide, the one that reaches furthest is taken and its
  speed profile is rebuilt to stop `obstacle_stop_margin_m` before the first
  collision.

The lateral end offset stays a candidate dimension
(`lateral_end_offsets_m`), so offsets can be added later without a new
structure.

Change from the brief: the longitudinal motion is one speed profile shared
by all candidates rather than a family of longitudinal polynomials. At
0.3 to 0.5 m/s with a fixed target speed there is nothing to choose
longitudinally, and one profile keeps the hard rule "0 or at least the
minimum speed" in one place. T still defines each candidate through s(T).

### D4. Hold and re-plan

The chosen trajectory is held in Frenet coordinates (d(s) along the
reference line, the speed profile v(s)). Every cycle the rover is projected
onto the reference line; the tracking error is its lateral and heading
offset from the held trajectory at its own s.

Re-plan when `replan_every_n_cycles` (5) cycles have passed since the last
plan, and at once on: no trajectory yet, a new path, a changed speed limit,
a tracking error beyond `replan_max_lateral_error_m` (0.10 m) or
`replan_max_heading_error_rad` (0.35 rad), or a collision on the held
trajectory (checked on the cycles in between).

A re-plan starts from the held trajectory's state at the rover's s
(d, d', d'' and v of the plan) while the tracking error is within
`start_from_held_max_lateral_error_m` (0.04 m) and
`start_from_held_max_heading_error_rad` (0.15 rad), else from the measured
state (pose, speed, curvature from yaw rate / speed). On a new path there is
no held trajectory, so the first plan starts from the measured state.

An identical path sent again (a behaviour tree that re-plans periodically
does this) is accepted without a re-plan.

### D5. Pure pursuit with latency compensation

Reference point: the rear axle (`base_link`). Each cycle:

1. predict the pose `latency_s` ahead on a circular arc with the measured
   speed and yaw rate;
2. look-ahead L = clamp(v * `lookahead_time_s`, `lookahead_min_m`,
   `lookahead_max_m`) with the measured speed (0.25 to 0.30 m at 0.3 to
   0.5 m/s with the defaults);
3. target: the point of the held trajectory at distance L from the
   predicted pose (exact circle crossing on the 2 cm samples), the
   trajectory extended along the reference line's end extension;
4. curvature 2 y / L^2 in the predicted pose's frame, clamped to
   1 / `min_turning_radius_m`;
5. speed from the profile at the position where a speed command takes
   effect (the pose predicted `speed_latency_s` ahead; negative = same as
   `latency_s`); 0 when that position is within half a cycle's travel of
   the stop, latched at the path end; otherwise at least `min_speed_mps`;
6. output: v and an angular command chosen by `angular_output`:
   `yaw_rate` (default) = v * curvature; `steering` (phase B) =
   atan(`wheel_base_m` * curvature) / `steering_per_angular_command`, for a
   drive that turns the angular command into a fixed steering angle
   whatever the speed, as PX4 RoverManual does (measured in phase B).

The control period that the stop rule (half a cycle's travel) and the
prediction use is measured from the times of the calls (node clock, so sim
time in the simulator; first-order filter; intervals below half the
current period or above 1 s ignored), because the controller server's loop
runs on wall time.

Changes from the brief, both from measurements (see Measurements):

- A separate `speed_latency_s`: the stop needs the full delay plus lag of
  the speed channel, while steering does best with less in the nominal
  model. The default keeps one value for both.
- Speed is taken at the predicted position (where the command takes
  effect) instead of "at the predicted time".
- Tried and removed: a predictor that also replays the commands still in
  flight (pure dead-time model). Against a plant with dead time and lag it
  over-predicted and went unstable at latency 0.25 s and above.

Never backwards: a path with a cusp is refused in `setPlan`
(`InvalidPath`); a rover facing more than `max_heading_error_rad` (1.2 rad)
away from the path, or more than `max_distance_from_path_m` (1.0 m) from
it, gets `NoValidControl`. No negative speed is ever commanded.

### D6. Stops

The speed profile stops at the end of the path (the route end, or the goal
pose); the stop is latched until a new path arrives. Nav2's goal checker
still decides when the goal is reached: with the current 0.35 m tolerance
it ends lane goals early. Phase B adds a second goal checker,
`lane_goal_checker` (`SimpleGoalChecker`, stateful, 0.10 m, 0.35 rad), for
lane goals driven by `FollowLane` and leaves `general_goal_checker` for
MPPI. Measured stops in the simulator: 1.0 to 5.8 cm short of the route
end over six stops, at most 0.2 cm sideways (Measurements, phase B).

### D7. Outputs for people

- The held trajectory as `nav_msgs/Path` on `optimal_trajectory` (relative
  to the controller_server node: `/optimal_trajectory`), in the path's
  frame, from the rover's s to the end of the horizon (at least 1 m), every
  5 cm with headings, at most 100 points; the ego view keeps its first 80.
- The look-ahead point as a `visualization_msgs/Marker` (sphere, 0.5 s
  lifetime) on `<plugin id>/lookahead_point`.

Both are published every cycle while the plugin is active.

### D8. Integration (phase B)

As built:

- `src/ackermann_nav2_bringup/config/nav2_params_follow_lane.yaml`: an
  overlay for the controller server only: `controller_plugins` FollowPath
  and FollowLane, `goal_checker_plugins` general_goal_checker and
  lane_goal_checker, the lane goal checker (D6) and the FollowLane values
  that differ from the plugin's defaults, each from a phase B measurement.
  It is loaded after `nav2_params.yaml` and only when FollowLane is
  selected.
- Launch argument `lane_controller` (`mppi` default, or `frenet`) in
  `nav2_bringup.launch.py`, passed through `robot_bringup.launch.py` and
  `scripts/start_sim_session.sh --lane-controller`. It acts only with a
  route graph (lanes); `frenet` without lanes is logged and ignored. With
  `mppi` the launch is unchanged: same tree files, same parameter files
  (checked by evaluating both versions of the launch file, Measurements,
  phase B).
- With `frenet` the launch writes copies of the package's two trees for
  the drive mode into a new temporary directory and uses those: in the lane
  tree (`navigate_to_pose_on_lanes_*`) the `ControllerSelector`'s
  `default_controller` becomes `FollowLane` and `FollowPath` gets
  `goal_checker_id="lane_goal_checker"`; in `navigate_through_poses_*`
  every `FollowPath` gets `general_goal_checker`. A tree that does not have
  exactly the expected nodes, or that already names a goal checker, stops
  the launch, as does a user-set `bt_xml`.

Why a launch-time rewrite: the package's tree files stay the only source
(two hand-kept copies per drive mode would drift apart); a mistake fails at
launch, not in a drive. The trees have no `GoalCheckerSelector`, so a goal
checker can only be named by changing the tree; with two goal checkers
loaded the controller server fails every `FollowPath` that names none
(Nav2 1.3.11 `findGoalCheckerId`), hence the copy of the
navigate-through-poses tree as well. One tighter goal checker for all
trees would change MPPI's goals, which `mppi` must leave as they are. Caveat: a message on the lane tree's
`ControllerSelector` topic that selects `FollowPath` would drive MPPI with
the tight lane goal checker; nothing in the stack publishes there.

## Measurements, phase A (closed-loop model)

All numbers in this section come from the package's tests (no simulator),
built in Release inside the dev container and run at `nice 19` beside a
running simulator session.

### Closed-loop model

`test/closed_loop.hpp`: kinematic bicycle at the rear axle (wheel base
0.174 m, steering limit 0.40 rad); speed and steering each with a dead time
of 0.10 s and a first-order lag of 0.15 s (assumed; phase B measures them);
pose noise 2 mm and 0.003 rad, speed noise 0.01 m/s, yaw-rate noise
0.02 rad/s; controller at 10 Hz; 1 ms integration step. A localisation
correction is modelled as a 3 cm sideways jump of the vehicle in the middle
of a straight (the controller sees the same input as from a 3 cm pose
correction). Paths as the route server sends them (`test/hall_routes.hpp`,
geometry from the session's lane map): chords between nodes, poses every
5 cm in float.

Scenarios: straight from 0.10 m and +10 degrees (heading away from the
lane) and -10 degrees (toward it); the forward loop lap (26.4 m, arcs of
2.2 m, 3 cm step on the long straight); junctions A (left turn r 1.10 m,
then right turn r 0.70 m, then the 1.8 m arc); junctions B (right, then
left). Errors are the distance to the true lane centre, counted while
v > 0.05 m/s; for the offset starts after the first capture (|e| < 2 cm),
which is reported separately. Three noise seeds each.

### Targets (defaults, seeds 1 to 3; cm)

| Scenario | straight p95 | curve p95 | junction p95 | max | stop error | max abs curvature (limit 2.22) |
|---|---|---|---|---|---|---|
| straight +10 deg | 1.7 to 1.9 | - | - | 3.0 to 3.2 (the step) | -0.8 to -0.6 | 0.85 |
| straight -10 deg | 1.3 to 1.5 | - | - | 3.0 to 3.1 (the step) | -0.4 to -0.1 | 0.85 |
| lap | 0.5 to 0.7 | 0.4 to 0.5 | - | 2.9 to 3.0 (the step) | -1.4 to -1.0 | 0.75 |
| junctions A | 1.1 to 1.2 | 0.4 to 0.5 | 1.4 to 1.5 | 1.6 to 1.7 | -1.0 to -0.7 | 1.69 |
| junctions B | 1.1 to 1.2 | 0.5 | 1.4 to 1.6 | 1.7 | -1.8 to -1.5 | 1.76 |

Targets: straight 95 % <= 2 cm, turns <= 4 cm, max <= 6 cm, stop within
3 cm: all met. In every run: no negative speed, no speed between 0 and the
minimum speed, no curvature beyond the limit. Capture from the offset
start: |e| < 2 cm after 1.82 to 1.84 m (+10 deg, overshoot 0.2 to 0.5 cm)
and 0.55 to 0.57 m (-10 deg). The 3 cm step is back within 1 cm after 0.47
to 0.56 m.

### Re-plan every cycle against every 5 (seed 1, p95 / max, cm)

| Variant | junctions A junction | junctions B junction | lap straight | plans on the lap |
|---|---|---|---|---|
| every 5, from the held state (default) | 1.5 / 1.6 | 1.6 / 1.7 | 0.5 / 3.0 | 110 |
| every cycle, from the held state | 1.5 / 1.6 | 1.6 / 1.7 | 0.5 / 3.0 | 549 |
| every 5, from the measured state | 2.3 / 2.4 | 2.3 / 2.4 | 1.0 / 3.0 | 110 |
| every cycle, from the measured state | 4.1 / 4.2 | 4.0 / 4.0 | 1.7 / 2.9 | 550 |

What holding buys is the start state. Re-planning every cycle from the
measured state (what MPPI does) takes every offset as a new start: the
error at the junctions is 2.7 times the default's, and straights in
junctions B rise to p95 3.5 cm. Re-planning every cycle from the held state
gives the default's numbers at five times the planning work.

### Latency compensation (seed 1; plant 0.10 s dead time + 0.15 s lag)

| `latency_s` (both channels) | junctions A junction p95 / max | junctions B junction p95 / max | stop error A / B |
|---|---|---|---|
| 0 (off) | 1.2 / 1.3 | 1.3 / 1.4 | +12.2 / +11.6 |
| 0.125 (half) | 0.6 / 0.7 | 0.7 / 0.8 | +6.0 / +5.3 |
| 0.25 (= dead time + lag, default) | 1.5 / 1.6 | 1.6 / 1.7 | -0.9 / -1.6 |
| 0.5 (double) | 2.3 / 2.4 | 11.0 / 14.5, straight max 20.5 | -13.0 / -12.4 |
| steering 0.125, speed 0.25 | 0.6 / 0.7 | 0.7 / 0.8 | -1.7 / -2.5 |

Without compensation the rover overshoots the stop by 12 cm; with double
the latency it stops 13 cm early and in junctions B falls into a limit
cycle with the curvature saturating. Steering does best with about half the
latency in this model (sweep at speed latency 0.25: 0.10 s 0.4/0.5,
0.125 s 0.6/0.7, 0.15 s 0.8/0.9, 0.20 s 1.1/1.2, 0.25 s 1.5/1.6 cm junction
p95, A/B); in the turns the remaining error is inside at the entry and
outside at the exit (constant yaw rate under-predicts at the entry and
over-predicts at the exit).

### Robustness to a wrong latency (junction p95 A / B, cm; speed latency matched)

| plant dead time + lag (s) | `latency_s` 0.10 | `latency_s` 0.25 |
|---|---|---|
| 0.05 + 0.10 | 0.9 / 1.0 | 1.9 / 1.9 |
| 0.05 + 0.15 | 0.7 / 0.8 | 1.7 / 1.8 |
| 0.10 + 0.15 | 0.4 / 0.5 | 1.5 / 1.6 |
| 0.20 + 0.15 | 1.0 / 1.0 | 1.0 / 1.1 |
| 0.10 + 0.30 | 1.8 / 1.7 | 0.9 / 1.1 |
| 0.20 + 0.30 | 2.6 / 9.5 (straight max 20.0) | 0.4 / 0.4 |

Decision: default `latency_s` = 0.25 s (dead time + lag of the assumed
plant) for both channels: worst 2.0 cm max over all six plants, while 0.10
fails on the slow plant. Phase B sets both from the measured steps; in this
model the best steering value lies near the dead time plus about a third of
the lag (an observation from these runs, not a rule).

### Look-ahead (latency 0.25, junctions A junction p95 / max, cm)

0.6 s, min 0.25 m (default): 1.5 / 1.6; 0.4 s, min 0.20: 0.8 / 1.0;
0.5 s, min 0.15: 1.1 / 1.2; 0.8 s, min 0.30: 2.6 / 2.6. The default is kept
because a shorter look-ahead trades margin against a latency that is not
measured yet; phase B may shorten it with the measured latency.

### Control rate

20 Hz with re-plan every 5 cycles (0.25 s) or every 10 (0.5 s): junctions A
junction 1.7 / 1.8, B 1.6 / 1.6, lap straight 0.6; about the same as 10 Hz.

### Obstacle

A box across the lane in the closed loop: stopped at x 3.707 m, footprint
contact at 3.780 m, never touched. In the plugin with a real
`Costmap2DROS` (lethal cells from x 2.00 m, footprint contact at 1.78 m):
the stop is commanded at x 1.58 m.

### Time per cycle

| | planning cycle | tracking cycle |
|---|---|---|
| library (closed-loop test, 371 planning / 1467 tracking cycles; three runs) | mean 48 to 169 us, p95 79 to 255, max 102 to 297 | mean 1.5 to 5.2 us, p95 1.7 to 6.5, max 6.3 to 18.3 (two runs) |
| plugin (TF lookups, footprint checks in the costmap, publishing; 100 / 400 cycles; two runs) | mean 60 to 99 us, median 51 to 75, p95 142 to 250, max 215 to 492 | mean 12 to 20 us, median 10 to 14, p95 21 to 57, max 67 (one run) |

Laptop CPU (16 threads) at `nice 19` beside a running simulator session,
load average 7 to 10; the spread between runs is that load. Even the
slowest planning cycle (0.5 ms) is 0.5 % of a 100 ms control period. MPPI
was not timed in phase A; phase B compares controller_server CPU.

## Measurements, phase B (simulator)

Default session (`scripts/start_sim_session.sh`: headless Gazebo, lane
markings on, RTAB-Map and the course localiser in the loop, reversible ESC
as on the rover), on a loaded laptop: real-time factor about 0.37. All
times are sim time, all positions Gazebo's true pose.

### Drive mapping (PX4 RoverManual through px4_bringup)

Speed and angular plateaus and steps published at 20 Hz (sim time) on
`cmd_vel_nav` (through velocity smoother and collision monitor, speed
0.5 m/s) and directly on `/cmd_vel` (speed 0.8 m/s).

- Speed is open loop: every command from 0.05 to 0.5 m/s drove at 0.305 to
  0.308 m/s, 0.8 m/s at 0.462 m/s. px4_bringup (`px4_bridge.yaml`): throttle
  = speed / 2.0 but at least `min_throttle` 0.25 from `speed_deadband`
  0.05 m/s on, at most 0.4 forward; below 0.05 m/s a stop.
- Steering is a fixed angle per unit of angular command, whatever the
  speed: steady curvature for +0.3 rad/s 0.550 1/m at 0.31 m/s and 0.557 at
  0.46 m/s; for -0.6 rad/s -1.273 and -1.275. The yaw rate grows with the
  speed (ratio 1.52 for a speed ratio of 1.50). Steering per unit,
  atan(0.174 kappa) / |command|: left 0.315 to 0.324 rad (4 plateaus),
  right 0.363 to 0.449 (5 plateaus, mean 0.39); about 0.36 overall.

Decision: `angular_output: steering`, `steering_per_angular_command` 0.36,
`wheel_base_m` 0.174; `max_speed_mps` = `min_speed_mps` = 0.30 (the speed
the drive really makes).

### Between the controller and the drive

`controller_server` (`cmd_vel_nav`) -> `velocity_smoother`
(`cmd_vel_smoothed`) -> `collision_monitor` (`/cmd_vel`) -> px4_bringup.

- velocity_smoother (OPEN_LOOP, 20 Hz on wall time; reversible limits
  0.5 / -0.3 m/s and 2.0 rad/s; 2.5 m/s^2 and 3.2 rad/s^2, that is steps of
  0.125 m/s and 0.16 rad/s per cycle): lane commands stay inside its limits
  (0.30 m/s; the steering output reaches 1.02 at the 2.22 1/m curvature
  limit), so it clips nothing and only delays: the angular channel by its
  ramp, the stop by its 0.125 m/s steps. In sim time its cycles are shorter
  by the real-time factor.
- collision_monitor passed every value unchanged, 40 to 80 ms (sim) later;
  it never slowed or stopped a lane drive.
- Minimum throttle: the smoother's stop ramp from 0.30 m/s passes 0.175 and
  about 0.05 m/s, both still driven at the minimum throttle, before 0: one
  to two smoother cycles more at 0.305 m/s, inside the measured stop dead
  time below and covered by `speed_latency_s`. On a start the first step
  (0.125 m/s) already drives at the minimum throttle. No change.

### Dead time and lag (per step, normalised)

| channel | from `/cmd_vel` (drive alone) | from `cmd_vel_nav` (controller output) |
|---|---|---|
| speed, start | dead 0 to 0.05 s, lag 0.04 s | dead 0.05 to 0.125 s, lag 0.04 s |
| speed, stop | - | dead 0.075 to 0.175 s, lag 0.04 s |
| steering | dead 0 to 0.08 s; lag left 0.03 to 0.10 s, right 0.21 to 0.24 s | dead 0.04 to 0.155 s (median 0.125), lag 0.04 to 0.29 s (median 0.105), 63 % reached after about 0.23 s (median) |

Plus the control period: 10 Hz of wall time, about 0.27 s of sim time.

### Latency and look-ahead from the closed-loop model of the measured plant

`dbg_simplant` (scratch, the package's closed-loop model): controller at
3.7 Hz (0.27 s); steering dead time 0.125 s + lag 0.105 s with 0.32 rad per
unit to the left and 0.39 to the right; speed dead time 0.10 s + lag 0.04 s;
0.30 m/s; controller `steering_per_angular_command` 0.36. Worst value over
the five scenarios of phase A (two straights with offset start, lap,
junctions A and B), seeds 1 and 2; cm.

| `latency_s` (speed 0.15) | straight p95 | turn p95 | max abs curvature |
|---|---|---|---|
| 0 | 1.3 | 0.7 | 1.97 |
| 0.10 | 1.0 | 0.5 | 1.64 |
| 0.15 | 1.1 | 0.5 | 1.70 |
| 0.20 | 1.1 | 0.5 | 1.76 |
| 0.25 | 1.2 | 0.6 | 1.81 |
| 0.30 | 1.3 | 0.7 | 1.85 |
| 0.40 | 1.4 | 1.1 | 1.91 |

| `speed_latency_s` (steering 0.25) | 0 | 0.05 | 0.10 | 0.15 | 0.20 | 0.25 |
|---|---|---|---|---|---|---|
| worst stop error, cm (+ = past the end) | +8.1 | +4.6 | +4.6 | -4.2 | -5.9 | -7.3 |

| look-ahead (latency 0.15) | straight p95 | turn p95 | max abs curvature |
|---|---|---|---|
| 0.6 s, 0.25 m (default) | 1.1 | 0.5 | 1.70 |
| 0.6 s, 0.20 m | 0.8 | 0.4 | 2.02 |
| 0.8 s, 0.30 m | 1.3 | 0.7 | 1.57 |
| 1.0 s, 0.35 m | 1.5 | 1.0 | 1.50 |
| 1.2 s, 0.40 m | 1.7 | 1.5 | 1.43 |

The plain yaw-rate output against this drive: turn p95 2.5 to 3.0 cm,
straight 1.8 to 2.6 cm, and the commanded curvature at the 2.22 1/m limit
(latency 0.15 to 0.35). Max over all rows 3.0 to 3.4 cm: the 3 cm
localisation step of the lap and straight scenarios.

Decision: `latency_s` 0.15 and `speed_latency_s` 0.15; look-ahead kept at
0.6 s / 0.25 m / 0.6 m. Steering is flat between 0.10 and 0.20 s, so
the measured median (0.125 s dead time + 0.105 s lag) points into a broad
optimum; 0.15 sits inside it. For the speed channel the stop is quantised
by the 8 cm a cycle covers at 0.30 m/s: 0.10 s gives an overshoot of about
4.6 cm, 0.15 s a stop about 4 cm short; short is the safer side. The
look-ahead stays at the default: 0.20 m gains 0.1 to 0.3 cm but leaves
little curvature margin (2.02 of 2.22 1/m).

### Lane goals: FollowLane against MPPI

Fresh session, lane markings on, start -> goal_cross -> goal_east ->
goal_bays, the lead's tools (`lane_deviation`, position-error probe)
copied. MPPI: the lead's baseline of 2026-12-09 (same session settings)
and a set with this change's launch files at their default. Lane deviation
= distance of the rover's true position (Gazebo model pose) from the lane
centre while moving (95 %).

| | MPPI, lead's baseline | MPPI, this change (default launch) | FollowLane | target |
|---|---|---|---|---|
| reached, forward only | 3 / 3, yes | 3 / 3, yes | 3 / 3, yes | |
| lane deviation 95 % per drive (cross / east / bays) | 10.7 / 13.9 / 16.5 cm | 11.0 / 12.1 / 13.9 cm | 1.5 / 1.9 / 2.0 cm | |
| straight 95 % | 10.5 cm | 8.5 cm | 0.5 cm | <= 3 cm |
| curve 95 % | 10.3 cm | 10.5 cm | 1.1 cm | <= 5 cm |
| junction 95 % | 18.1 cm | 15.1 cm | 2.2 cm | <= 6 cm |
| max | 18.7 cm | 16.4 cm | 2.3 cm | <= 10 cm |
| stop: true pose against the route end (along, cross / east / bays) | - | 30.5 / 25.7 / 29.2 cm short (0.35 m goal checker) | 4.5 / 2.4 / 4.1 cm short, at most 0.2 cm sideways | within 10 cm |
| drive time (sim) | 16.0 / 17.4 / 30.5 s | 14.6 / 18.5 / 30.21 s | 15.84 / 18.93 / 32.2 s | <= +20 % |
| position error across (95 %), localisation | 0.40 cm | 0.40 cm | 0.40 cm | |

FollowLane's drive times against the lead's baseline: -1 / +9 / +6 %;
against the MPPI set of this change: +8 / +2 / +7 % (MPPI ends its goals
about 0.3 m earlier).

All targets met. The stops are short by about half a control cycle's travel
(8 cm per cycle), as the model predicted for `speed_latency_s` 0.15
(-4.2 cm); see below for how the goal checker takes part.

### With the odometry drift test setting

Fresh session with `--sim-odom-drift 1.02,0.3` (odometry 2 % too long and
0.3 degrees per metre of extra turn; relay log: off by 0.162 m / 2.39
degrees after 7.97 m, 0.109 m / 4.63 degrees after 15.45 m), otherwise the
same set. MPPI with the same drift: the lead's set of step 2.

| | MPPI (drift) | FollowLane (drift) | FollowLane (no drift) |
|---|---|---|---|
| reached, forward only | 3 / 3 | 3 / 3 | 3 / 3 |
| lane deviation 95 % per drive | 9.9 / 12.1 / 14.1 cm | 1.7 / 2.3 / 2.0 cm | 1.5 / 1.9 / 2.0 cm |
| straight / curve / junction 95 % | - | 0.4 / 0.9 / 2.3 cm | 0.5 / 1.1 / 2.2 cm |
| max | 15.4 cm | 2.4 cm | 2.3 cm |
| position error across 95 % / max | 0.40 / 0.82 cm | 0.37 / 0.57 cm | 0.40 / 0.92 cm |
| stop against the route end | - | 5.8 / 2.9 / 1.0 cm short | 4.5 / 2.4 / 4.1 cm short |
| drive time | - | 16.43 / 18.27 / 32.25 s | 15.84 / 18.93 / 32.2 s |

The corrections that arrive all the time with drift (through RTAB-Map's
map to odom and the course localiser) do not show in the lane deviation:
the plugin takes the pose in the path's frame every cycle and treats a
correction as a tracking error. In this set the goal_cross route ended at
the node 0.244 m further on (the goal lies midway between two nodes), so
that drive is 0.22 m longer. The localisation error along the lane at the
three stops was below 1 cm, so the short stops are the controller's, not
the localisation's.

How the stops come about (derived from the source and the cycle travel,
not logged per cycle): each cycle the controller server computes the
command and then asks the goal checker (Nav2 1.3.11); the 0.10 m lane goal
checker ends the goal in the first cycle within 10 cm of the route end,
which with 8 cm per cycle is at or before FollowLane's own stop (when the
pose predicted `speed_latency_s` ahead is within half a cycle's travel of
the end, about 8.5 cm). Then the rover runs on for the stop delay (2 to
5 cm). Measured: 1.0 to 5.8 cm short over six stops. A tighter goal
checker would leave the end to FollowLane's stop, but a stop more than the
tolerance short would then never succeed (the stop is latched); with 8 cm
cycles 0.10 m is kept.

### CPU of controller_server

Percent of one core over 25 s of wall time during each drive (from
`/proc`, includes the local costmap and everything else in the process; the
loop runs at 10 Hz of wall time in both cases):

| | cross | east | bays | idle (disarmed, no goal) |
|---|---|---|---|---|
| MPPI (this change's MPPI set) | 18.3 % | 15.4 % | 13.1 % | 12.6 % |
| FollowLane (first set) | 14.8 % | 15.4 % | 12.9 % | 14.6 % |

MPPI adds 0.5 to 5.7 points (mean 3.0) over its idle level; FollowLane's
driving values lie at its idle level, within the 2 points by which idle
differs between sessions. Phase A timed FollowLane's cycles directly
(about 0.05 to 0.5 ms, at most 0.5 % of a core at 10 Hz).

### Launch with the default (`mppi`)

`nav2_bringup.launch.py` of HEAD and the changed one, both evaluated
(their `launch_setup` with the same launch configurations, every node's
resolved parameter files compared by content, remappings and arguments):
identical with the default for lanes and reversible drive (9 nodes), lanes
and forward-only drive (9), no lanes (7); `lane_controller:=frenet`
differs in `bt_navigator` and `controller_server` only. MPPI set with the
changed files: the same three goals, all reached forward only, with
MPPI's behaviour and numbers in the range of the lead's baseline (table above); the log shows only `FollowPath` (MPPI) and
`general_goal_checker` created.

## Risks / Trade-offs

- The latency values are the simulator's. They were measured at a
  real-time factor of about 0.37, and part of the delay comes from loops on
  wall time (controller server, velocity smoother), so in sim time it
  changes with the real-time factor; the closed-loop model is flat between
  0.10 and 0.20 s for steering, which covers some of that. The real rover
  (ESC dead band, servo, real time) needs its own measurement of steering
  per unit of command, dead times and lags before `FollowLane` drives it.
- The simulated drive steers 0.32 rad per unit of command to the left and
  0.36 to 0.45 to the right; one `steering_per_angular_command` (0.36)
  under-steers left turns by about 11 % and over-steers right turns by about
  8 %. Pure pursuit's feedback takes that out (measured deviations below);
  a per-side value was not needed.
- The control period quantises the stop: at 0.30 m/s and 0.27 s of sim time
  per cycle the rover moves 8 cm per cycle, so the stop lands within about
  4 cm of the planned point (measured 2.4 to 4.5 cm short). At 10 Hz in
  real time a cycle is 3 cm.
- Footprint checks use the costmap's footprint (today a 0.22 m circle). With
  0.10 m of inflation beside a 0.40 m lane, lane-side obstacles may stop the
  rover where it would pass; a rectangle footprint would fit the rover
  better. No false stop occurred in the phase B drives (no obstacles on the
  lanes), so it was left as it is.
- The footprint must stay inside the local costmap for
  `collision_check_length_m` plus the footprint radius ahead: Nav2's
  footprint check returns lethal (254) for a footprint partly outside the
  map (checked with Jazzy's `FootprintCollisionChecker` on a 4 x 4 m map).
  A footprint whose centre is outside the map counts as free. The 8 x 8 m
  window holds 4 m ahead; 2.22 m are needed.
- A footprint whose highest cost is "no information" counts as free; the
  local costmap does not track unknown space today, so this does not arise
  there.
- The velocity smoother's stop ramp passes speeds between 0 and the minimum
  speed; px4_bringup drives them all at the minimum throttle, so the ramp
  only extends the stop by one to two smoother cycles, which is inside the
  measured stop delay. Lane driving keeps the smoother.
- With `frenet` a message on the lane tree's `ControllerSelector` topic
  selecting `FollowPath` would drive MPPI with the 0.10 m lane goal checker
  (MPPI stops are not that tight). Nothing publishes there today.
- Each `frenet` launch leaves its two tree copies in a new directory
  `/tmp/ackermann_nav2_bringup-follow_lane-*` (a few kB, not cleaned up).

## Open Questions

- Whether `FollowLane` becomes the default for lane goals (the lead's and
  the user's call after this review).
- The real rover's drive mapping and delays (see Risks).
- Lateral end offsets other than the lane centre (passing inside the lane)
  stay a parameter list with one entry.
