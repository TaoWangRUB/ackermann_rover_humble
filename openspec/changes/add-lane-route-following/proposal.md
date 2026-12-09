## Why

With a course loaded, a Nav2 goal still made the rover cut straight across
the infield: the free-space planner (SmacPlannerHybrid) plans on the costmap,
painted lines are not obstacles, and nothing in navigation used the lane map.
The wanted flow is the usual one, "give a goal, get a route, the rover follows
it", here along the lanes.

## What Changes

- **Route graph** (`course_map.route_graph`): from the lane map, a directed
  graph in Nav2's route server format (`route_graph.geojson` beside
  `lane_map.json`, in the course frame). Nodes along every lane and junction
  connector in driving direction, at most 0.25 m apart; pieces share one node
  where a successor starts. Courses without roads (format 1) write none.
- **Nav2 with the route server, only with a lane course.** New launch argument
  `route_graph` of `nav2_bringup.launch.py` (empty = off, the default): starts
  `nav2_route`'s `route_server` (lifecycle-managed, `route_frame: course`) and
  selects the new trees `navigate_to_pose_on_lanes_{reversible,forward_only}.xml`
  (copies of the free-space trees, `ComputeRoute` instead of the planner, no
  Spin). `robot_bringup` passes the generated graph when the course has one
  and the user gave no `nav2_bt_xml`.
- **Route once per goal**, not once a second (`GoalUpdatedController`).
- **Route in the Control Center**: the route server's path goes to
  `route_plan`; a small relay (`route_plan_relay.py`) republishes it on `/plan`
  once a second while NavigateToPose has an active goal, which is what the
  ego view reads as the global plan. The Control Center and `rover_monitor`
  are unchanged.
- **Deviation tool** (`course_map/scripts/lane_deviation.py`): Gazebo's true
  pose against the lane map; mean, 95 % and maximum sideways deviation per
  section type (straight, curve, junction), optionally with the estimated
  course position beside it.

## Capabilities

### Modified Capabilities
- `navigation`: goals along the lanes with the route server.
- `robot-bringup`: the route server follows the course.
- `course-localization`: the generator writes the route graph; the deviation tool.

## Impact

- Code: `src/course_map` (`route_graph.py`, `lane_deviation.py`, `generate.py`,
  `scripts/lane_deviation.py`, tests); `src/ackermann_nav2_bringup` (launch,
  both params files, two trees, relay script, package.xml, CMake);
  `src/robot_bringup` (launch).
- Real rover: unchanged without a course (route server not started, same
  trees, same Nav2 node list). Not tried on the rover.
- Not part of this change: parking in bays, replanning during a drive, lane
  keeping from the camera.
