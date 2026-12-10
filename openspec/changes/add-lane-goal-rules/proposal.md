## Why

Lane goals (`add-lane-route-following`) are driven on the course position
that `course_localizer` gives, and since `add-marker-free-course-start` that
position can be `unconfirmed` (a place, a pose or an initial pose that the
painted lines have not backed yet) or `unknown`. A goal sent then is driven
anyway on a position that may be decimetres off; a position that stops being
backed during a drive does not stop it. The route also ends at the graph
node nearest the goal, not at the goal: nodes are up to 0.25 m apart, so
the stop point depends on which node wins (at `goal_cross` the goal lies
halfway between two nodes and the stop point varied by 24 cm between runs).
Distance errors were taken in different places (course origin, base,
anything) and the Frenet lane controller, measured as better on the lanes
(1.9 cm lane deviation against 14.2 cm with MPPI), is still opt-in.

## What Changes

- **No lane goal without a confirmed course position.** A new behaviour
  tree condition `CoursePositionConfirmed` (package
  `ackermann_nav2_bringup`, BT plugin library
  `ackermann_lane_goal_bt_nodes`) reads `/course_localizer/status` and
  guards both lane trees reactively: a goal is refused at once (no route,
  no motion, no recovery) and a drive is halted (controller and any running
  recovery, BackUp included) as soon as the position is no longer
  confirmed; no retry. The goal fails with an error code of its own (91
  unconfirmed, 92 unknown, 93 no fresh status; below every Nav2 code, so it
  is the one reported) and the reason as `error_msg`, filled by a
  NavigateToPose navigator plugin that adds the message Nav2 1.3.11 leaves
  empty.
- **The route ends at the goal.** A new action `EndPathAtGoal` between
  `ComputeRoute` and `FollowPath` cuts the route's path where the goal
  projects onto its last 0.6 m, or extends it straight along its last
  heading by at most 0.3 m; the last pose is that projection with the
  path's heading. A goal more than 0.5 m from the path, a goal TF cannot
  transform, or a path of fewer than two poses leaves the path unchanged
  with a warning. The path the controller follows is published on
  `lane_plan`, and the route relay republishes that one on `/plan`.
- **Distance errors at base_link** (the rear axle centre): the localizer's
  status reports fused minus marker fit as the base's offset along and
  across its heading (`fused_minus_fit_along_m`, `_across_m`, replacing
  `_x_m`, `_y_m`), and `lane_deviation.py` says it measures base_link,
  applies the link's offset from Gazebo if it has one, and with `--goal`
  reports the stop error along and across the goal's heading.
- **Frenet lane controller by default**: `lane_controller` defaults to
  `frenet` in `robot_bringup`, `nav2_bringup.launch.py` and
  `start_sim_session.sh`; `mppi` keeps MPPI on the lanes; free space and
  launches without a route graph are unchanged.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: lane goals need a confirmed course position; the followed
  path ends at the goal; the error reason in the result.
- `course-localization`: fused minus fit at the base in the status; stop
  error in the deviation script.
- `robot-bringup`: Frenet lane controller by default.

## Impact

- Code: `src/ackermann_nav2_bringup` (new C++: two BT nodes, a navigator
  plugin, ROS-free decision and geometry; trees, launch file, relay,
  CMake and package manifest; it now builds C++), `src/course_map`
  (`course_localizer.cpp` status keys, `scripts/lane_deviation.py`,
  `course_map/lane_deviation.py`), `src/frenet_pursuit_controller` (test
  only), `src/robot_bringup/launch/robot_bringup.launch.py`,
  `scripts/start_sim_session.sh`.
- Readers of the old status keys `fused_minus_fit_x_m` / `_y_m`: none in
  the repository besides the localizer's own test (the design of
  `add-lane-marking-localization` still names them as written then).
- Behaviour on the real rover: none unless it is launched with a course.
  With a course, lane goals now need a confirmed position and drive with
  the Frenet controller, whose parameters come from the simulator only.
- The Control Center does not show `error_msg` yet: `rover_monitor` reports
  its own text for an aborted goal (not part of this change).
