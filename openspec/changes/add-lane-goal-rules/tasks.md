# Lane goal rules: task tracker

## 1. Distance errors at base_link
- [x] 1.1 `course_localizer`: `fused_minus_fit_along_m` / `_across_m` at base_frame (replacing `_x_m` / `_y_m`), header comment; node test updated, new `FusedMinusFitIsTakenAtTheBase`.
- [x] 1.2 `lane_deviation.py`: base_link stated in docstring and RESULT, link offset from pose/info applied if non-zero, `--goal X Y YAW_DEG` with `stop_error_along_m`, `stop_error_across_m`, `stop_error_yaw_deg`; module `compose`, `to_frame`, `stop_error` with tests.

## 2. No lane goal without a confirmed course position
- [x] 2.1 ROS-free status parsing and decision (`course_position_status.{hpp,cpp}`), codes 91 / 92 / 93; gtests.
- [x] 2.2 BT condition `CoursePositionConfirmed` (plugin library `ackermann_lane_goal_bt_nodes`), source-time age, reason logged once per goal.
- [x] 2.3 Navigator plugin `NavigateToPoseWithErrorMsg` (error_msg in the result).
- [x] 2.4 Both lane trees: reactive guard over the whole tree.
- [x] 2.5 Launch: `plugin_lib_names`, `error_code_names` + `course_position_error_code`, `navigate_to_pose.plugin` for lane sessions; pytest of the helper.
- [x] 2.6 Node and tree tests with fake statuses (`test_lane_goal_bt_nodes`).

## 3. The route ends at the goal
- [x] 3.1 ROS-free geometry (`end_path_at_goal.{hpp,cpp}`): cut, capped extension, fallbacks; gtests incl. the `goal_cross` tie.
- [x] 3.2 BT action `EndPathAtGoal` (TF, publication on `lane_plan`); both lane trees; relay republishes `lane_plan` on `/plan`.
- [x] 3.3 Frenet controller and goal checkers with the new end: checked (curvature at a cut inside a curve, closed loop); closed-loop test added; no controller change.

## 4. Frenet by default
- [x] 4.1 `lane_controller` default `frenet` in `robot_bringup.launch.py` and `nav2_bringup.launch.py`, message without a route graph.
- [x] 4.2 `start_sim_session.sh`: default `frenet`, always passed, help text and status line.

## 5. Tests and simulator
- [x] 5.1 colcon test of `course_map`, `frenet_pursuit_controller`, `ackermann_nav2_bringup`, `robot_bringup`: all green (counts in design.md).
- [x] 5.2 G1 refuse, G2 loss while driving, G3 stop error (frenet), G4 the same with MPPI, G5 markers start (design.md).
