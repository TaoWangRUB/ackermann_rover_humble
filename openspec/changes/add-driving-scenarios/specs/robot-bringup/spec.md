## ADDED Requirements

### Requirement: Simulator session start waits with one ROS node per stage
`scripts/start_sim_session.sh` SHALL do the waits of each stage from stage 3 on through one call of `scripts/lib/session_wait.py`, which does the stage's steps as one ROS node, in order, under one deadline: a topic matching a pattern carries a message (type and QoS taken from its publishers), a lifecycle node is in a state, a `std_msgs/String` topic matches a pattern, a transform exists, nodes are in the graph. No wait path SHALL call the `ros2` command line. The stages, their log lines and their failure texts SHALL stay as before. On a failed step the start SHALL log what the helper saw instead, the missing nodes and every node in the graph, and fail with the stage's failure text.

#### Scenario: Normal start
- **WHEN** a session starts with a course and markers off
- **THEN** the start script SHALL create one ROS participant per stage from stage 3 to stage 7 and one for the course report, and reach READY with the same stage lines as before

#### Scenario: A wait that cannot succeed
- **WHEN** a stage waits for a topic that no node publishes
- **THEN** the start SHALL fail after the stage's timeout with a line naming the step and what was seen instead, the list of nodes in the graph, and the stage's failure text

### Requirement: Simulator session start checks the nodes a drive needs
Before READY a stage 7 SHALL wait, at most 60 s, until every node a drive needs is in the ROS graph: `robot_state_publisher`, `ros_gz_bridge`, `sim_t265_odom_relay`, `rgbd_sync`, `rtabmap`, `rgbd_to_scan`, `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `collision_monitor`, `lifecycle_manager_navigation`, both costmaps, `rover_manual_mode`, `px4_vision_odom`, `px4_vehicle_odometry` and `telemetry_publisher`; with a course also `course_localizer`, with roads `route_server` and `route_plan_relay`, and with painted lines and lane markings on `lane_marking_localizer`. For each missing node the start SHALL say whether the session's process that runs it is alive or not running, and fail; nothing SHALL be restarted by itself.

#### Scenario: Node alive but not discovered
- **WHEN** the process of `rtabmap` runs but the node is not in the ROS graph
- **THEN** the start SHALL fail with `/rtabmap (pid N): alive but not in the ROS graph: restart the session`

### Requirement: Simulator session options on file
Once READY, `start_sim_session.sh` SHALL write `session.env` (shell-quoted `KEY=value` lines) to `${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/` on the host and to `/tmp/sim_session_<domain>/` in the container, with the session name, start and ready times, the simulation's launch pid, ROS domain, Gazebo partition and address, world, course argument, course name and file, start place, the lane map file, lane controller, speed profile (`sim`: the simulator's profile, the default; `rover`: the real rover's speeds, with `--rover-speed`), lane borrowing (`LANE_BORROW=true` with `--lane-borrow`, else `false`), lane markings, markers, course start mode, the pose file, the test settings and the window setting. `stop_sim_session.sh` SHALL remove the host's file. Clearing its state directory at a start SHALL keep the `scenarios/` folder of earlier scenario results.

#### Scenario: Reading an ended session
- **WHEN** a `session.env` is read whose launch pid has ended or no longer carries the session's marker
- **THEN** the reader SHALL treat the session as ended, not as running
