## Why

The lane work (`add-lane-route-following`, `add-frenet-pursuit-controller`,
`add-marker-free-course-start`, `add-lane-goal-rules`) was checked in the
simulator with checks run by hand and scripts written for one change each.
Nothing repeats them in the same way after the next change, and their pass
limits were set run by run. The stack is about to drive faster in the
simulator (2 m/s instead of 0.30 m/s), so limits tied to one speed would
stop meaning anything.

Starting the simulator session is the first step of every such check, and it
was not dependable: `start_sim_session.sh` waited with a `ros2` command line
call per check (`ros2 topic list` and `ros2 topic echo` once a second, `ros2
lifecycle get`, `tf2_echo`), each a DDS participant that joins and leaves
while the stack starts. Fast DDS 2.14.6 in the image has a discovery fault
(eProsima/Fast-DDS#6502, open): a node stays alive at 0 % CPU but is gone
from the ROS graph; seen twice on 2026-12-09, and the start then timed out
without naming the node. The options a session was started with were not
on file, so no tool could tell whether a running session fits a check.

## What Changes

- **New package `driving_scenarios`** (ament_python): one YAML file per
  scenario (format 1) with OpenSCENARIO XML 1.4.0's names where a concept
  matches (it is not OpenSCENARIO XML); a runner that drives the real stack
  in the running session (Nav2 goals, PX4 arm and disarm, the course
  localizer; RTAB-Map and the rest stay in the loop) and judges on Gazebo's
  true pose of base_link; verdicts with stated limits; results as JSON and
  CSV. The runner stops a run by itself on a tilt, leaving the lanes, an
  act's timeout, a silent pose feed, a lost action server or PX4 status, or
  a signal, and always ends with the goal cancelled, the rover disarmed and
  every box it added removed. It refuses to run without Gazebo's pose feed,
  so it runs in the simulator only.
- **Six scenarios on the hall course**: `lane_keep_lap`, `drive_and_stop`,
  `stop_on_cancel`, `goal_refused_unconfirmed`, `stop_for_box`,
  `stop_for_box_abort`. Limits that depend on speed are computed from the
  speed the run measured and the stack's parameters read at run time;
  every limit says where it comes from.
- **`scripts/run_scenario.sh`** on the host: runs one scenario or all of
  them in a session that fits, starts one when none runs, says what differs
  when the running one does not fit (`--fresh` restarts it), passes Ctrl-C
  on to the runner, copies the results to the host and exits with the worst
  verdict.
- **Session start**: a helper `scripts/lib/session_wait.py` does all ROS
  waits of a stage as one node (one DDS participant); `start_sim_session.sh`
  uses it for every wait that used a `ros2` command line call, checks at
  the end that every node a drive needs is in the ROS graph (naming a node
  whose process runs but which is missing, with its pid), and writes the
  options it was started with to `session.env`. `stop_sim_session.sh`
  removes that file. A new start keeps the results of earlier scenario
  runs.

## Capabilities

### New Capabilities
- `driving-scenarios`: scenario files, the runner, its verdicts and
  results, the host script.

### Modified Capabilities
- `robot-bringup`: the simulator session start waits through one ROS node
  per stage, checks the nodes a drive needs, and writes its options to
  `session.env`.

## Impact

- Code: new `src/driving_scenarios`, `scripts/run_scenario.sh`,
  `scripts/lib/session_wait.py`; changed `scripts/start_sim_session.sh`,
  `scripts/stop_sim_session.sh`. No change to `course_map`,
  `frenet_pursuit_controller`, `ackermann_nav2_bringup` or `robot_bringup`
  (the runner uses `course_map`'s geometry and lane map as they are).
- Dependencies: none new; everything the runner uses is in the image
  (rclpy, Gazebo's transport Python bindings, `px4_msgs`, `nav2_msgs`).
- The real rover: not affected. The runner needs Gazebo's pose feed, and
  the session scripts are for the simulator.
- Results are kept on the host in
  `${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/scenarios/` (small: a JSON
  file and a 20 Hz CSV per run, no bags).
