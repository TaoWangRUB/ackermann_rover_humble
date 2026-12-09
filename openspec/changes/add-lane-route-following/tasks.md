# Lane route following: task tracker

Branch: `task/motion-control-tuning`. Simulation only (hall course, PX4 SITL).

## 1. Route graph
- [x] 1.1 `course_map/route_graph.py`, registered in `generate()`; 12 pytest cases (format, spacing, edges within 1 cm of the centre lines, direction, shared nodes, reachability, `start` -> `goal_cross` route, no graph without roads, broken join refused).

## 2. Nav2
- [x] 2.1 `route_graph` argument, `route_server` (lifecycle, `route_frame: course`), params in both Nav2 params files.
- [x] 2.2 Trees `navigate_to_pose_on_lanes_{reversible,forward_only}.xml`: route once per goal, no Spin, no inner FollowPath retry.
- [x] 2.3 `route_plan_relay.py`: route on `/plan` while a goal is active.
- [x] 2.4 `robot_bringup` passes the generated graph; launch check: empty `route_graph` gives the old node list and trees.

## 3. Measurement (sim, true pose against the lane map, `lane_deviation.py`)
- [x] 3.1 `goal_cross` twice, `goal_east`, `goal_bays`: SUCCEEDED, never backwards. Deviation: straights up to 0.15 m (0.09 on `goal_cross`), curves up to 0.08 m (0.19 on the large west arc), junction turns up to 0.16 m.
- [x] 3.2 Goals off the lanes: end on the node nearest the goal. A goal whose nearest node lies on a lane against the rover's direction gives a long route; a route that comes back near itself can mislead the controller (aborted once, drive 4 in the notes).
- [ ] 3.3 Real rover: not tried.
