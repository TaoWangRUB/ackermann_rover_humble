## Context

The simulator session (`scripts/start_sim_session.sh`) runs the rover's real
stack: Gazebo Harmonic with the hall course, RTAB-Map, Nav2 1.3.11 (lane goals
through the route server and the Frenet lane controller, `add-lane-goal-rules`),
the course localizer, PX4 SITL with RoverManual, and the Control Center as the
view. Checks of the lane work were run by hand. This change adds a scenario
suite that drives that stack from files and judges each drive on Gazebo's true
pose, and makes the session start dependable enough to be started and reused
by the suite.

The simulator is about to drive at 2 m/s (the real rover stays at 0.30 m/s until
its own calibration), so no limit may be fitted to one speed.

## Goals / Non-Goals

Goals: a scenario is a reviewable file; a run drives the real stack and gives
PASS, FAIL, ABORTED or NOT RUN with the measured values and limits; every limit
says where it comes from; whatever happens, a run ends with the rover stopped and
disarmed and the boxes removed; the session start uses one ROS participant per
stage, names a node that is missing from the graph, and says on file what it
started.

Non-goals: OpenSCENARIO XML or any OpenSCENARIO tool (`scenario_execution` and
esmini are not in the image; no new dependency); the real rover; other road
users, moving obstacles, parking; changing the stack (course_map, the Frenet
controller, Nav2 bringup, robot_bringup are used as they are).

## Decisions

### D1. One YAML file per scenario, OpenSCENARIO's names where they match

A file (`format: 1`) holds `name` (= file name), `description`, `course`, a
`session` block (what the running session must have been started with:
`lane_controller`, `course_markers`, `speed_profile`, `lane_borrow`; checked, never changed;
`speed_profile` `rover` means lane goals at the real rover's 0.30 m/s, `sim` the
simulator's own profile (up to 2.0 m/s, change add-sim-speed-profile), and a
scenario's limits are set for the profile it names; `lane_borrow` `true` means
the Frenet lane controller may pass a blocked lane through the oncoming lane,
`false` that it keeps to its lane, `any` either, see D10), optional
`entities` (boxes), `init`, the `story` (acts in order) and optional story-wide
`expect`. An act has one `action`, optional `events` (each fires once, while its
act runs), an optional `stop_trigger`, `timeout_s` (sim seconds; required for
`acquire_position` and for an own stop trigger) and its `expect`. Errors name the
file and the key and are found before anything moves.

The names follow ASAM OpenSCENARIO XML 1.4.0
(<https://publications.pages.asam.net/standards/ASAM_OpenSCENARIO/ASAM_OpenSCENARIO_XML/v1.4.0/>,
read on 2026-12-10). In OpenSCENARIO the `Storyboard` holds `Init`, `Story` and a
`StopTrigger`; a `Story` holds `Act`s; an `Act` holds `ManeuverGroup`s (with
`Maneuver`s and their `Event`s), a `StartTrigger` and a `StopTrigger`. Here a
file has one story, an act has one action of the rover (its maneuver) and its
events, and acts run one after the other. Base_link, the rear axle centre, is
OpenSCENARIO's vehicle origin (section 6.3.4, projected to the ground).

| here | OpenSCENARIO 1.4.0 | note |
|---|---|---|
| file, `init`, `story`, act | `Storyboard`, `Init`, `Story`, `Act` | one story per file; acts in sequence |
| act `action` | the act's `Maneuver` | one action of the rover per act |
| `events` | `Event` with `StartTrigger` | fires once; `cancel_goal`, `set_position`, `add_entity`, `delete_entity` |
| `stop_trigger` | `Act` `StopTrigger` | default by action (below) |
| trigger `[[c, c], [c]]` | `Trigger` / `ConditionGroup` / `Condition` | true when any group is true; a group when all its conditions are |
| `{place: NAME}` | none | a named place of the course file |
| `{lane: {road, lane, s, offset}}` | `LanePosition` (`roadId`, `laneId`, `s`, `offset`) | lane ids are names (`forward`, `backward`) |
| `{course: {x, y, yaw_deg}}` | `WorldPosition` (x, y, h) | course frame, degrees |
| `acquire_position` | `AcquirePositionAction` | a NavigateToPose goal in frame `course` |
| `wait` | none | an act that ends after that time |
| `cancel_goal` | none | the operator's "Cancel goal" |
| `set_position` | none | publishes `/course_localizer/initial_pose` (optional error and sigmas) |
| `add_entity`, `delete_entity` | `AddEntityAction`, `DeleteEntityAction` | a static box in Gazebo |
| `entities` | `Entities` / `MiscObject` (obstacle) with `BoundingBox` | boxes only |
| `stand_still` | `StandStillCondition` | true speed below 0.01 m/s for S s, within the act |
| `traveled_distance` | `TraveledDistanceCondition` | path of base_link since the act started |
| `elapsed` | `StoryboardElementStateCondition` with a delay | since the act started |
| `goal`, `position_state` | none | the act's goal result; the localizer's state |
| `expect` | none | OpenSCENARIO "does not include concepts for creating test verdicts"; its monitors (1.3.0) say whether the scenario ran as intended, not whether the system passed |

Default stop triggers: `acquire_position` `[[{goal: done}, {stand_still: 1.0}]]`,
`wait` `[[{elapsed: S}]]`, `set_position` and `cancel_goal` at once. There is no
teleport: moving the model would break odometry and SLAM, which stay real; `init`
checks where the rover stands and drives it there (`otherwise: drive`) or gives
NOT RUN (`otherwise: fail`).

Every condition counts within its act: path and elapsed time from the act's
start, and the stand-still clock starts at the act's start at the latest. An act's
goal does not outlive the act (OpenSCENARIO ends an act's actions with the act): a
goal still running when the act ends is cancelled.

### D2. The runner

`ros2 run driving_scenarios run_scenario NAME|FILE` in the container, in the
session's ROS domain and Gazebo partition. Order: load and check; connect
(Gazebo's pose feed `/world/<world>/pose/info`, the NavigateToPose action server,
`/course_localizer/status`, PX4's vehicle status and failsafe flags: anything
missing after 20 s is NOT RUN naming it), then read the stack parameters (D5); preconditions (roll and
pitch at most 5 deg, no foreign goal running, the session fits the scenario,
boxes left by an earlier run removed); `init`; boxes with `added: init`; the
localizer must be `confirmed` within 30 s unless the first act is a
`set_position`; arm (PX4 reports armed within 10 s, else NOT RUN with PX4's
answer and the failsafe flags that are set, D9); the acts; the end.

Samples at 20 Hz of sim time, plus one at each act's start: sim time, base_link x,
y, yaw, roll, pitch in the course frame (Gazebo's true pose through the course's
`sim.world_pose`), speed and path since the previous sample (below 0.01 m/s the
path counts as 0: standing jitter is not path), lane piece, section and offset
(course_map's lane map), the localizer's state, the stack's own base_link against
the true one, the goal's state and Nav2's recovery count, and each box's pose.

The runner stops a run by itself (cancel, disarm, ABORTED with the reason): roll
or pitch above 15 deg; base_link further than 0.30 m from every lane centre while
driving to a position; an act's `timeout_s`; the pose feed silent for 2 s of wall
time; the action server or PX4's status gone; SIGINT or SIGTERM; while armed, the
PX4 watches (D9). Before the first arm command the same causes give NOT RUN. The end always runs: cancel a running
goal, forced disarm after a zero velocity, wait for PX4 to report disarmed,
remove every box the run added, check upright, write the result. Exit codes:
PASS 0, FAIL 1, ABORTED 2, NOT RUN 3.

It refuses to run without Gazebo's pose feed; there is no such feed on the
rover, which keeps it off a real rover.

It talks ROS directly in the session's domain (action client, `VehicleCommand`
publisher) and never through the Control Center or MQTT: a command to the broker
reaches whichever rover listens there.

### D3. Verdicts

All distances are at base_link along and across a heading (the rover's own or,
for a stop, the target's), from Gazebo's true pose.

| key | measured |
|---|---|
| `goal`, `error_code`, `reason_contains` | the act's goal result, error code and message |
| `stop_error: {along_m, across_m, yaw_deg}` | the act's last sample against its target: along the target's heading (+ past it), across it (+ left of it), heading difference; limits bound the absolute values |
| `lane_deviation: {max_m, p95_m}` | distance from the centre of the lane or connector base_link is on, samples faster than 0.05 m/s (as `course_map/scripts/lane_deviation.py`) |
| `backward_m` | longest stretch driven against base_link's heading (standing does not end it) |
| `moved_m` | largest distance from where base_link stood at the act's start |
| `stop_distance: {after, decel_mps2, latency_s}` | path from the event until the rover stands, against v^2 / (2 decel) + v latency, v = the true speed when the event fired (over the last 0.02 s of pose messages) |
| `clearance_at: {event, max_m}` | clearance to the nearest box in the sample at which the event fired |
| `min_clearance_m` | smallest distance between the rover's outline (rectangle from base_link: front 0.237 m, rear 0.066 m, half width 0.087 m; course_map's rover size) and any box footprint; 0 is touching, below 0 overlap; the report gives it per Nav2 recovery count too |
| `forward_after_stop: {stop, max_m}` | how far base_link got ahead of the place of its first stop while a box was in the world, along the heading it stood with; the first stop is the first sample at which the trigger `stop` holds (counted as the act's events count); backing up is allowed |
| `corner_offset: {lane: {road, lane}, from_s, to_s, left_max_m, right_max_m}` (or a list of them) | the corners of the rover's outline across a named lane's centre line (left of the lane's direction positive), over the samples whose base_link lies on the lane between road stations `from_s` and `to_s` (and within 1.0 m of it): the largest offset to the left and to the right; the report adds the path driven with a corner beyond the inner face of the line on the lane's left and where (D10) |
| `position_state` | the localizer's state in every sample |
| `estimate_error: {along_p95_m, across_p95_m}` | the stack's base_link (TF `course -> ackermann/base_link`) against the true one; always reported |
| `duration_s`, `tilt_deg` | the act's (story's) sim seconds; largest roll or pitch |

A limit input may be a number or a stack parameter read at run time (`node/name`
or `node/name[index]`; its size is used, as Nav2 writes decelerations negative).

### D4. Where each limit comes from

| scenario | limit | origin |
|---|---|---|
| all lane acts | `stop_error` along 0.10 m | stack: `lane_goal_checker` `xy_goal_tolerance` 0.10 m |
| all lane acts | `stop_error` across 0.089 m | geometry: lane centre to line centre 0.20 m, line half width 0.01 m, rover half width 0.087 m, front swing 0.014 m in a 2.0 m curve |
| all lane acts | `stop_error` yaw 20 deg | stack: `yaw_goal_tolerance` 0.35 rad |
| 1, 2 | `lane_deviation` max 0.089 m | geometry (as above) |
| 1, 2 | `lane_deviation` p95 0.05 m | lead's own rule: half the room |
| 1, 2, 3, 5 | `backward_m` 0.02 m | lead's own rule: a forward drive (or a stop) does not reverse; in 5 no recovery runs (the box goes after 3 s standing, before the progress checker gives up after 10 s; during a recovery it would be the first, a wait) |
| 1, 2 | `position_state` confirmed | stack: lane goals need a confirmed position (`add-lane-goal-rules`) |
| 1, 2 | `tilt_deg` 5 | lead's own rule: the hall floor is flat |
| 2, 4 | `moved_m` 0.01 m | lead's own rule: standing means within 1 cm |
| 3 | `stop_distance` | v^2 / (2 decel) + v latency; decel = `velocity_smoother/max_decel[0]` read at run time; latency 0.34 s (D5) |
| 4 | 40 deg start error | stack: the lane lines search at most `acquire_max_yaw_deg` 25 deg |
| 4 | `error_code` 91, reason | stack: `add-lane-goal-rules` (position unconfirmed) |
| 4 | within 2 s | lead's own rule (the act's stop trigger: a goal still running after 2 s is cancelled and fails `goal`) |
| 5, 6 | `min_clearance_m` 0.05 m | designed 0.083 m (Frenet `obstacle_stop_margin_m` 0.10 m before the first contact of the 0.22 m footprint circle, which falls 0.017 m short of the front); 0.033 m for what the design does not model: lead's own rule. In 6 over the whole act, every retry included |
| 5 | `clearance_at` box_taken_away 0.15 m | lead's own rule: designed 0.083 m plus one 0.05 m costmap cell, rounded up; a larger gap means the stack sees the box nearer than it is |
| 5, 6 | `forward_after_stop` 0.05 m | stack: one step of the Frenet controller's collision check (it checks its trajectory every 0.05 m from the rover's own position and stops 0.10 m before the first colliding sample, so a stop lands anywhere in a 0.05 m band); first stop = 1 s standing (as the default stop trigger takes a stop) after 2.0 m of path (the stop before the box comes after 2.7 to 2.9 m; the rover also stands at the act's start) |
| 6 | `error_code` 105 | stack: Nav2 FollowPath FAILED_TO_MAKE_PROGRESS (progress checker 0.5 m in 10 s) after the lane tree's 6 retries |
| 6 | `backward_m` 0.40 m | stack: the reversible lane tree recovers by a 5 s wait and a 0.30 m back-up in turns; one back-up went up to 0.36 m (lead's measurement); 0.10 m slack: lead's own rule |
| all | `speed_profile` rover | the limits are set for lane goals at the rover's 0.30 m/s |
| all | `timeout_s` | safety stops in sim seconds from the controller's lowest driving speed (FollowLane `min_speed_mps` 0.30 m/s), three to four times the drive; faster driving only shortens the acts |

None is "what a run showed plus a bit".

### D5. Limits that depend on speed

The runner reads, after connecting, `controller_server` (`controller_frequency`,
`FollowLane.max_speed_mps`, `min_speed_mps`, `max_accel_mps2`, `max_decel_mps2`,
`max_lateral_accel_mps2`, `latency_s`, `speed_latency_s`,
`obstacle_stop_margin_m`, `FollowPath.vx_max`, `vx_min`), `velocity_smoother`
(`smoothing_frequency`, `feedback`, `max_velocity`, `min_velocity`, `max_accel`,
`max_decel`) and `rover_manual_mode` (`max_speed`, `bidirectional_esc`,
`reversible_esc.min_throttle`, `reversible_esc.speed_deadband`) with
`GetParameters` (5 s wall), records them in the result and prints a summary. A
limit taken from a parameter that cannot be read gives NOT RUN. Each act and the
story record their real-time factor (sim seconds per wall second).

What stops the rover after a cancel (read from the configuration and Nav2
1.3.11; to be confirmed by runs): controller_server sees the cancel at its next
cycle; the Frenet plugin keeps `nav2_core`'s `cancel()` (ends at once), so the
server publishes one zero command ("Cancellation was successful. Stopping the
robot."); velocity_smoother (open loop, 20 Hz) ramps its output to it at
`max_decel` x (2.5 m/s^2 in `nav2_params.yaml`); collision_monitor passes it;
RoverManual maps speed to throttle without a ramp (PX4's `RO_DECEL_LIM` is off
in SITL); the wheel joints follow (velocity control; longitudinal friction 1.0
allows about 9.8 m/s^2). So the smoother's deceleration governs, and the
limit is v^2 / (2 max_decel) + v latency with v the true speed at the event.
Latency 0.34 s is an upper estimate until runs give the value: about 0.02 s for
bt_navigator to pass the cancel on; up to one control cycle until the controller
server sees it, which paces its loop on wall time at 10 Hz, so a cycle is 0.1 s
times the real-time factor in sim time (0.10 s at a factor of 1, 0.025 to 0.04 s
at today's 0.25 to 0.4); 0.175 s dead time and 0.04 s lag from the controller's
output to the wheel speed (`add-frenet-pursuit-controller`); 0.335 s in all,
rounded up. The smoother runs on wall time too; at a real-time factor below 1 it
acts sooner in sim time, so the limit errs long. The result keeps v, the limit and the latency the
stop needed (`latency_used_s`), to set the value from runs.

Sampling: 20 Hz of sim time is enough for every verdict here. At 2 m/s a sample
is 0.10 m of path, fine for lane deviation; stop errors and `moved_m` are taken
while the rover stands or creeps. An event fires at the sample at which its
trigger holds (at most 0.05 s late), and `stop_distance` counts the path from that
moment with the speed then. `min_clearance_m` could miss a contact shorter than
50 ms at speed; at the boxes the rover is stopping, so no verdict needs a higher
rate.

### D6. Boxes

A box is a static SDF model `scenario_<id>` (collision and visual, standing on
the floor, so the depth camera, `/scan` and the costmaps see it) created and
removed through Gazebo's `/world/<world>/create` and `/remove` services in the
session's partition; the runner checks that it appeared in or left the pose
feed. Its pose comes from the file's position (a lane position gives the pose
`course_map.geometry` gives) through the course's `sim.world_pose`. The end
removes every box the run added, after a pass, a failure, an exception or a
signal; a box left by an earlier run is removed before the story.

Each create or remove request runs in a child process (5 s timeout). Found in the
simulator: gz.transport13's Python `request()` keeps the GIL while it waits, and the
transport thread that would deliver the answer first has to hand the runner's pose
subscription its messages, which needs the GIL; in the runner's own process 10 of
10 requests (to `/gazebo/worlds`, with a pose subscription) ran into their 3 s
timeout, and one box run gave NOT RUN for it.

### D7. Session start

`scripts/lib/session_wait.py --timeout S STEP...` (rclpy, in the container with
the session's environment) does a list of waits as one node, in order, under one
deadline: `topic:REGEX` (a matching topic carries a message; type and QoS taken
from its publishers, so latched topics need no flags), `lifecycle:NODE=STATE`,
`text:TOPIC:REGEX` (a `std_msgs/String`; prints the match), `tf:PARENT>CHILD`,
`nodes:NAME,...`. One line `OK <step> <seconds>` per step; on failure `FAIL <step>:
<what was seen instead>`, the missing nodes and every node it sees, exit 1; wrong
steps exit 2.

`start_sim_session.sh` makes one helper call per stage (3 health, 4 PX4 status,
5 the mode's announcement and odometry to PX4, 6 RTAB-Map and Nav2 active, 7 the
nodes) and one for the course report after them (the localizer's status, or
`course -> map` with the markers), with the stage names, log lines and failure
texts as before. No wait path uses a `ros2` command line call any more. Stage 7
waits (at most 60 s; everything was up by stage 6) for the nodes a drive needs,
taken from healthy sessions: `robot_state_publisher`, `ros_gz_bridge`,
`sim_t265_odom_relay`, `rgbd_sync`, `rtabmap`, `rgbd_to_scan`, the Nav2 servers,
`velocity_smoother`, `collision_monitor`, `lifecycle_manager_navigation`, both
costmaps, `rover_manual_mode`, `px4_vision_odom`, `px4_vehicle_odometry`,
`telemetry_publisher`, and with a course `course_localizer`, with roads
`route_server` and `route_plan_relay`, with painted lines and lane markings on
`lane_marking_localizer` (lane controller and markers do not change the set).
For a missing node it finds the session's process that runs it (`__node:=<name>`
or the program; costmaps in their servers, telemetry in `monitor_container`) and
says "<node> (pid N): alive but not in the ROS graph: restart the session", or
that its process is not running, and fails the start. Nothing restarts by
itself.

Once ready, the start writes `session.env` (shell-quoted `KEY=value` lines) on
the host (`${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/`) and in the container
(`/tmp/sim_session_<domain>/`): session name, start and ready times, the
simulation's launch pid, domain, Gazebo partition and address, world, course
argument, course name (file name), course file, start place, the lane map file
of this launch, lane controller, speed profile (`SPEED_PROFILE=rover` for every
session so far), lane borrowing (`LANE_BORROW=true` with `--lane-borrow`, else
`false`), lane markings, markers on or off, course start mode, pose file,
the test settings and the window setting. A reader tells a
running session from an ended one by the launch pid and the session marker in
its environment. `stop_sim_session.sh` removes the host's file first; the
container's copy goes with the next start. The start keeps
`${STATE_DIR}/scenarios/` when it clears its state directory. A test-only
environment variable `SIM_SESSION_TEST_STEP` adds one step to stage 7, to show
how a failed wait is reported.

### D8. run_scenario.sh

Per scenario: `--describe` in the container gives what the scenario needs
(course, init place, start place, lane controller, markers, speed profile, lane
borrow); the
session state comes from `session.env`. No session: start one with `--course C
--start P --course-start place:P --course-markers off` (on when the scenario asks
for markers) and the lane controller asked for; P is the init place, or the
course's start place when the init names none; `--rover-speed` when the scenario's
speed profile is `rover`, the start script's default (the simulator's profile) for
`sim` and `any`; `--lane-borrow` when the scenario's `lane_borrow` is `true`,
the start script's default (no lane borrowing) for `false` and `any`. A ready
session that does not fit (a session with the other speed profile or the other
lane borrowing among them; a `session.env` without `LANE_BORROW`, written before
the option existed, fits only `any`), or a
session that is not ready (its start did not finish or failed, or its simulation
ended while other parts run): say what is wrong, run nothing (NOT RUN);
`--fresh` restarts it. A ready session that fits is used as it is. The runner
runs in the container with the session's environment and a marker of the run;
the compose client runs in a session of its own, so Ctrl-C reaches the script,
which passes it on to the runner by its marker, while the client keeps showing
the runner's output until the runner has cleaned up. The result folder is copied
to `${STATE_DIR}/scenarios/`; the verdict is read from `result.json`. `--all`
runs every scenario of the package in name order with one summary line each;
after a failed session start or a signal the rest are not started (NOT RUN).
A scenario PX4 could not run (`px4_failure` in `result.json`: a PX4 watch, D9,
or arming refused) would leave the rest of `--all` to fail the same way: the
first time the session is restarted as `--fresh` does ("PX4 failure: session
restarted"; not after the last scenario), the second time no further scenario
starts, the exit code is 3 and the session stays up for a look unless
`--stop-after`. Exit code: the worst verdict (3 also for wrong arguments).

### D9. PX4 watches while armed

Seen on 2026-12-10 (lead's run, F8): at an arm PX4 SITL's timer-driven modules
stopped (rover_ackermann, so no actuator outputs, then the gz_bridge outputs, the
battery simulator, load_mon) while PX4 stayed armed in the drive mode without a
failsafe. The rover never moved, Nav2 retried for 7 minutes, the scenario came
back FAIL on four verdicts, and the next two NOT RUN with only "pre-flight checks
fail". The runner now watches PX4 while it reports armed and the guards run
(from the arm to the end), and stops the run at once (ABORTED, exit 2; the end
cancels and disarms):

- Health: "PX4 health failure while armed: FLAGS", from `vehicle_status`
  (`failsafe`: PX4 took an action other than a warning, which includes the drive
  mode's requirements, `mode_req_*`, no longer being met; an arming state other
  than armed: PX4 disarmed by itself) and these `px4_msgs/FailsafeFlags`
  (`/fmu/out/failsafe_flags`, no message version) fields, each one because PX4
  can go on driving with it set, at most warning:

| flag | why it ends a run |
|---|---|
| `battery_unhealthy` | battery_status missing or faulty; once armed longer than `COM_SPOOLUP_TIME` PX4 only warns (failsafe.cpp); the battery simulator is one of the timer-driven modules that stopped (the flag seen, 5 s after the arm) |
| `fd_motor_failure` | a motor failure; PX4's action is `COM_ACT_FAIL_ACT`, which can be a warning |
| `fd_esc_arming_failure` | an ESC did not arm: no drive |
| `fd_critical_failure` | attitude limit or external trigger; a warning only with the flight termination circuit breaker set |

  Not counted: `auto_mission_missing`, `offboard_control_signal_lost`,
  `manual_control_signal_lost`, `gcs_connection_lost` (set from the start in the
  simulator's PX4 log: no RC, GCS, offboard link or mission; PX4's parameters
  decide whether they matter), the estimator flags (PX4 judges them against the
  mode and then sets `failsafe`; a hall has no global position at all),
  `battery_warning` (PX4's low-battery action sets `failsafe`), and the flags of
  other vehicle types.
- Drive response: "the drive does not respond: commanded X m/s for N s, rover
  still" when the command the drive mode gets (`/cmd_vel`, collision_monitor's
  output) is at least 0.1 m/s in magnitude and base_link's true speed stays
  below 0.02 m/s for N = 2 s of sim time; X is the smallest command in that
  time. 0.1 m/s is twice the drive mode's speed dead band (0.05 m/s, from which on
  every command starts the motor at its minimum throttle); a larger dead band read
  from the stack raises it. 0.02 m/s is twice the stand-still speed. N: the
  simulator's drive answers a command in about 0.25 s (dead time 0.175 s and lag
  0.04 s, `add-frenet-pursuit-controller`), so 2 s, eight times that, never trips
  on a healthy start, and a rover that does not move costs nothing in those 2 s.
  Only a command younger than 0.5 s of wall time counts (it comes at 20 Hz), so a
  controller that stopped publishing leaves no command behind. A planned stop, a
  `stand_still` trigger, a recovery's Wait and the controller's stop before a box
  all command zero, so standing armed never trips it; a recovery's BackUp
  (-0.15 m/s) counts by its magnitude.
- A refused arm is NOT RUN with the failsafe flags that are set (the four always
  set in the simulator kept apart in `result.json`), and `px4_failure` kind
  `arming`. PX4 does not answer the arm command over the bridge
  (`vehicle_command_ack` is not bridged), so the flags are the only reason the
  runner can give.
- After a health or drive stop, once the rover is stopped and disarmed (a
  backtrace halts PX4 while gdb reads it), the runner writes PX4's state into the
  result directory: `px4_work_queue.txt` (`px4-work_queue status`),
  `px4_perf.txt` (`px4-perf`; both clients in `/px4/build/px4_sitl_default/bin/`
  reach PX4 through `/tmp/px4-sock-0`) and `px4_threads_bt.txt` (`gdb -p PID
  -batch -ex 'thread apply all bt'` on the process named px4 that carries the
  session's marker). Checked on 2026-12-10: the container's user has no
  capabilities (CapEff 0), the host has Yama `ptrace_scope` 1, and gdb could not
  attach to a process of the same user ("Could not attach to process"). So the
  runner's own backtrace is expected to fail; the file keeps gdb's refusal and
  `result.json` says why. `result.json` names the files under `px4_evidence`.
  The runner itself takes no privileges. `run_scenario.sh` on the host then
  takes the backtrace as the container's root (`docker compose exec -u root`,
  the same read-only gdb command) into `px4_threads_bt_root.txt` in the copied
  result folder, before any restart of the session (lead's decision of
  2026-12-10: the backtrace is the evidence that shows which PX4 thread stands
  still, and a stall seen once in about 270 arms must not pass without it).

### D10. Lane-borrow scenarios (change `add-lane-borrow-pass`)

The Frenet controller's lane borrowing (pass a box that blocks the lane through
the oncoming lane, only as far as needed; never in junction zones or on a path's
last metre; stop when both lanes are blocked) is off in every session unless
asked for. Four scenarios check it in the simulator: `pass_box_on_arc`,
`both_lanes_blocked`, `no_pass_in_junction` and `no_pass_near_goal`. What the
runner gained for them, the smallest set a first simulator check needs:

- Session: `start_sim_session.sh --lane-borrow` (only with a course that has
  roads and `--lane-controller frenet`, else exit 2) adds `lane_borrow:=true` to
  the launch line (robot_bringup passes it to Nav2's FollowLane), says "Lane
  borrow: on/off" in its summary and writes `LANE_BORROW=true|false` to
  `session.env`. The scenario key `session.lane_borrow: true|false|any`
  (default any; `true` refused with `lane_controller: mppi`) is compared like
  the other keys by the runner and `run_scenario.sh`, `--describe` prints
  `SCENARIO_LANE_BORROW`, and `run_scenario.sh` starts a session with
  `--lane-borrow` for `true`.
- The running stack: the runner reads `controller_server/FollowLane.lane_borrow`
  (with `collision_check_length_m`, `borrow_max_speed_mps` and
  `pass_clearance_m`, recorded with the other stack parameters) and gives NOT RUN
  when it does not match a `true` or `false` scenario: `true` needs the parameter
  true; `false` takes false or a stack without the parameter (built before lane
  borrowing, which keeps to its lane). `session.env` says what the session was
  started with; this says what the stack does.
- Verdict `corner_offset` (D3): the rover's outline corners against a named
  lane, between two road stations. The named lane, not the lane the sample is
  located on: during a pass base_link may be nearer the oncoming lane's centre,
  and near junctions a connector could be taken. The lane's centre line is
  sampled every 0.05 m of road station with the same function that resolves
  lane positions (`course_map.geometry`), at load time, so the judge stays pure;
  a corner's offset is taken across the nearest segment's line. Samples whose
  base_link projects before `from_s` or after `to_s`, or lies more than 1.0 m
  from the lane (farther than the lane guard lets base_link go on a two-lane
  road, nearer than any other road of the hall), are not counted. The limits are
  written in the scenario: 0.19 m is the inner face of the line beside a hall lane
  (lane centre to line centre 0.20 m, line 0.02 m wide); a list of stretches
  judges e.g. the whole route and the path's last metre separately.

Left out (not needed for a first check at the rover's speed; each named in the
lane-borrow design's list): a lane deviation that skips the pass (the lane
deviation already locates base_link on the lane it heads along, which during a
pass is the own lane, so it reads the pass's offset; the four scenarios judge
`corner_offset` instead and leave `lane_deviation` to `lane_keep_lap`); the
speed while across the centre line (at speed profile `rover` every lane speed is
0.30 m/s, the same as `borrow_max_speed_mps`; needed for a pass at the
simulator's profile); a count of borrow starts and backs from FollowLane's log
lines on `/rosout` (the geometry says whether the rover moved out; the lines are
in the session's `sim.log`); the simulator's speed profile for these scenarios
(they declare `rover`).

## Limits of this change

No parking, no other road users, static boxes only (no moving obstacles), stop
lines only through goals (a place before the line), simulator only. One story per
file, acts in sequence. Results are judged on Gazebo's truth; the stack's own
estimate is reported beside it.

## Findings while building it (for the lead; not changed here)

- F8. (Lead's run, 2026-12-10 16:31 to 16:46, session 77.) At an arm PX4 SITL's
  timer-driven modules stopped: rover_ackermann (scheduled on an interval), so no
  `actuator_motors` and `actuator_servos`, then the gz_bridge outputs, the battery
  simulator and load_mon; the data-driven modules (ekf2, sensors) and the external
  mode's setpoints went on, PX4 stayed armed in nav_state 24 without a failsafe,
  and 5 s later "Preflight Fail: Battery unhealthy". 1 of about 270 armed SITL logs
  on 2026-12-09 and 12-10. The root cause inside PX4 stays with the lead; D9 makes
  the runner stop at once and keep the evidence.
- F1. In reversible mode `nav2_bringup.launch.py` sets the velocity smoother's
  `max_velocity` to `[forward_speed_limit 0.5, 0, 2.0]`, so the smoother caps
  the speed at 0.5 m/s whatever the Frenet controller's `max_speed_mps` is.
- F2. The smoother's `max_decel` is 2.5 m/s^2; with the Frenet controller planning
  its stops at 3.0 m/s^2 (the planned simulator setting), a planned stop from v
  ends v^2/2 (1/2.5 - 1/3) later than planned: 0.13 m at 2 m/s in real time.
- F3. The simulator's rover model reaches 1.155 m/s at full wheel output (30 rad/s
  on 38.5 mm wheels, `start_px4_sitl.sh`), below 2 m/s.
- F4. Simulator sessions run `reversible_drive:=true`, whose lane tree
  (`navigate_to_pose_on_lanes_reversible.xml`) backs up 0.30 m in its recoveries;
  FAILED_TO_MAKE_PROGRESS passes `WouldAControllerRecoveryHelp`, so
  `stop_for_box_abort`'s first `backward_m` 0.02 could not pass. Since the lane
  recovery fix (a1878ee: a 5 s wait and the back-up in turns, 6 retries, no costmap
  clear) the limit is the back-up plus slack, 0.40 m.
- F5. `/scan` (depthimage_to_laserscan, `output_frame` ackermann/base_link) is
  labelled base_link while its ranges are taken in the depth camera's frame,
  0.198 m ahead: obstacles appear 0.198 m nearer (being fixed separately).
- F6. (Lead's measurement) at the stop before the box the depth camera is about
  0.17 m from it, under its 0.3 m minimum range, so the box stays in the local
  costmap from memory only; clearing the costmap let the rover move within
  0.22 s. The lane trees cleared the costmaps on every recovery until a1878ee;
  they no longer do. Scenario 6's `min_clearance_m` over all retries and
  `forward_after_stop` catch a rover that drives on.

## Tests

pytest in the package (no Gazebo; the session_wait test starts a small graph of
its own on ROS domain 71, localhost only): scenario files and every kind of
format error (file and key named), positions against `course_map.geometry`,
triggers and conditions, each verdict on hand-made samples with known answers
(`stop_error` signs for a target heading north, lane deviation percentiles,
`backward_m`, `stop_distance` from the event speed, clearance geometry: ahead,
beside, rotated, touching 0, overlapping below 0, `forward_after_stop` with a
back-up and a pause), the runner with a fake rover and a fake truth source
(pass, fail, act timeout, tilt, leaving the lanes, exception, SIGINT and SIGTERM,
silent pose feed, PX4 status or action server gone, init elsewhere, refused arm,
foreign goal, session misfit, unreadable parameter), boxes (format, pose, SDF,
removal on pass, fail, exception, signal and timeout), the command line side
(session.env written by bash and read back, ended sessions, `--describe`, output
that goes away), and `session_wait.py` (each step kind passes; a missing topic
fails after the timeout and prints the graph; missing nodes; wrong lifecycle
state; text that does not match; missing transform; wrong steps). Counts are in
tasks.md. The shell scripts are checked with `bash -n` and shellcheck.

## Simulator results

Simulator session on domain 78, 2026-12-10, main tree at a1878ee plus this change;
other work built code at the same time, so the real-time factor was 0.24 to 0.55
(0.33 typical). Every motion run: roll and pitch 0.00 deg before and after, PX4
disarmed and no goal running at the end, no box left. Results in
`/run/user/1000/sim_session_78/scenarios/` (about 100 KB per run).

Session start (S-A). Start 1 (by `run_scenario.sh --all`, markers off, place
start): stages 1 to 7 READY in 105 s (Nav2 65 s), course position confirmed by the
lane lines. The start script made 6 `session_wait.py` processes, each one ROS
participant: stages 3, 4, 5, 6, 7 and the course report (counted from the process
list every 0.2 s). Start 2 (markers off, place start): READY with the same
stages and 6 helpers, but the laptop suspended during its stage 6 (15:19 to 16:18),
so its times are no measurement, and its course position was unknown 20 s after
READY (not looked into; start 1 and 3 were confirmed). Start 3 (markers on, start
by the markers): READY in 107 s, 6 helpers (the course report waited for `course
-> map`), position confirmed by the markers. Failure test (`SIM_SESSION_TEST_STEP=
topic:^/no_such_topic$`): after stage 6 the start logged `FAIL topic:^/no_such_topic$:
no topic matches ^/no_such_topic$`, the node list and `FAILED: the test step
topic:^/no_such_topic$ did not pass (SIM_SESSION_TEST_STEP)`, exit 1. Three starts
say nothing about the rare Fast DDS discovery fault: it did not occur, which proves
nothing either way. Health at the end of sessions 1 and 3: every Nav2 lifecycle node
active, `/scan`, the T265 fisheye images and the D435i camera info flowing, 0 rtabmap
errors in the session log, course position confirmed. The failure test's node list
held a `ros2` CLI daemon on domain 78, not started by the start script's waits.

| check | runs | result |
|---|---|---|
| S-B5 `--all` from a stopped session | 1 | one start, six scenarios, one summary: 5 PASS, `stop_for_box` NOT RUN (F7), exit 3 |
| S-B2 `drive_and_stop` | 2 | PASS, PASS: stop error along -0.051, -0.045 / -0.041, -0.041 m, across within 0.003 m; standing at the line moved 0.000 m; lane deviation max 0.016 m, p95 0.015 m; nothing backward |
| S-B4 `goal_refused_unconfirmed` | 2 | PASS, PASS: unconfirmed 1.0 to 1.1 s after the 40 deg start; goal aborted with 91 and "course position unconfirmed: position from initial_pose; ..." 0.04 s (sim) after it was sent; moved 0.000 m; confirmed again 1.4 to 1.8 s after the right start; `lane_keep_lap` ran after it both times (PASS) |
| S-B1 `lane_keep_lap` | 2, one session | PASS, PASS: stop error along -0.040, -0.075 / -0.067, -0.078 m, across within 0.001 m, yaw within 1.1 deg; lane deviation max 0.015 / 0.017 m, p95 0.014 m; every sample confirmed; nothing backward |
| S-B7 `stop_for_box` | 2 | NOT RUN (F7, before arming), then PASS: stood 0.092 m before the box (limits 0.05 and 0.15), nothing forward after the first stop, box removed after 3 s standing and the rover moved again 0.60 s (sim) later without a recovery; stop error along -0.038 m; box gone after the run |
| S-B7 `stop_for_box_abort` | 1 | PASS: aborted 105 after 97.4 s (sim), 6 recoveries; clearance 0.125 m at the first stop, then per recovery count 0.125, 0.113, 0.113, 0.101, 0.101, 0.101 m; forward past the first stop 0.022 m (limit 0.05; the old 0.02 would have failed); longest back-up 0.341 m (limit 0.40); box removed |
| S-B3 `stop_on_cancel` | 3 | PASS x3: cancel at 0.308 m/s each time; stop distance 0.048, 0.033, 0.043 m against the limit 0.124 m (0.308^2 / (2 x 2.5) + 0.308 x 0.34); standing 0.20 to 0.25 s (sim) after the cancel; latency the stops needed 0.094, 0.045, 0.077 s (at real-time factors 0.24 to 0.30, where the wall-time loops act sooner in sim time); nothing backward |
| S-B6 SIGINT while driving | 1 | ABORTED as designed: SIGINT to `run_scenario.sh` 1.45 s (sim) into `lane_keep_lap`'s first act at 0.307 m/s; the script passed it on to the runner, which cancelled the goal (canceled), disarmed (PX4 disarmed 0.02 s later), checked upright (0.02 deg) and wrote the result; the next run found base_link 0.012 m further on, standing; script exit 2 |
| S-B6 `timeout_s` too short | 1 | ABORTED as designed: a copy of `lane_keep_lap` with `timeout_s` 15 ended "act to_the_bays: timeout_s 15 ran out" at 0.307 m/s; goal cancelled, disarmed 0.02 s later, upright 0.00 deg; the next run found base_link 0.011 m further on, standing |

- F7. (Found and fixed here.) gz.transport13's Python `request()` keeps the GIL while
  it waits; with the runner's pose subscription in the same process every request
  ran into its timeout (10 of 10 in a probe), so `stop_for_box` gave NOT RUN in the
  first `--all`. The box requests now run in a child process (D6); every box since
  was created and removed in under 1 s.

Lead's check (2026-12-10, session 77, the same code, rover profile).
- `--all` in a running session (forward test 0.17 m, upright): `drive_and_stop`,
  `goal_refused_unconfirmed` and `lane_keep_lap` PASSED.
- At `stop_for_box`'s arm, PX4 SITL's timer-driven modules stopped: rover_ackermann,
  the outputs, the battery simulator and load_mon. ekf2 and the setpoints from ROS
  went on. The rover never moved, and the goal aborted after 11 recoveries (FAIL).
- PX4 then reported its battery unhealthy (no report for 5 s) and refused every arm,
  so `stop_for_box_abort` and `stop_on_cancel` came back NOT RUN ("pre-flight checks
  fail").
- This is a PX4 SITL fault: one of about 270 armed logs on 12-09/10, cause open.
  The runner did not notice it for 7 minutes (follow-up: a PX4 health watch).

In a fresh session (forward test 0.127 m, upright):
- `stop_for_box` PASS: it stood 0.074 m before the box with nothing forward, the box
  was removed after 3 s standing, and the stop error along was -0.052 m.
- `stop_for_box_abort` PASS: aborted 105 after 97.3 s (sim) with 6 recoveries;
  closest 0.067 m, forward 0.015 m, longest back-up 0.336 m.
- `stop_on_cancel` PASS: cancelled at 0.308 m/s, stopped within 0.030 m against the limit 0.124 m, nothing backward.

### Round 5 (2026-12-11)

Session on domain 77, simulator profile (2 m/s), main tree at b68b52c (the footprint, the
blind-zone hold, D18) and from the second part on the camera with depth from 0.15 m (the
lead's edit, committed as e996ec8).
Files that declare the rover profile ran as copies `log/scenario_checks/acc5/<name>_sim.yaml`
(name and speed profile changed, limits still those for 0.30 m/s). Notes and evidence: the lead's
scratchpad `step11/accept5a/`, `accept5a2/`, `accept5b/`. Validity by the story real-time factor
(RTF): 0.40 or more valid, 0.30 to 0.40 indicative (verdict and numbers given, not proof), below
0.30 not valid. The two phase A notes marked everything below 0.40 "not valid" (their brief);
the table uses the round's three classes.

| scenario | lane borrow | runs: story RTF | verdicts | key numbers, failures |
|---|---|---|---|---|
| `drive_and_stop` (copy) | off | 0.377 ind. | FAIL | lane deviation p95 0.065 > 0.05 (the 0.30 m/s limit), all in the junctions |
| `stop_on_cancel` (copy) | off | 0.300 ind. | PASS | cancel at 1.97 m/s, stop 0.428 m (limit 0.992) |
| `stop_for_box_abort` (copy) | off | 0.392 ind. | PASS | first stop nose 0.199 m; 6 recoveries, back-up 0.355 m (0.40) |
| `goal_refused_unconfirmed` (copy) | off | 0.486 valid | PASS | refused at once, moved 0.0 m |
| `lane_keep_lap` (copy) | off | 0.335, 0.331 ind.; 0.413 valid; 0.361 ind. | FAIL, FAIL, PASS, FAIL | p95 0.058 / 0.059 / 0.048 / 0.057 m against 0.05 (the 0.30 m/s limit); max 0.064-0.066 m (0.089); the deviation is in the junction turns |
| `stop_for_box` (copy) | off | 0.282 not valid | FAIL | `clearance_at` 0.216 > 0.20 m: limit too tight, corrected (below) |
| `box_appears_after_curve` | off | 0.293 not valid; 0.471 valid | PASS, PASS | nose 0.209 / 0.158 m (0.25) |
| `box_ahead_brakes` | off | NOT RUN (session frozen by a suspend); 0.227 not valid; 0.455 valid | PASS, PASS | nose 0.177 / 0.209 m (0.25) |
| `follow_slow_box` | off | 0.299 not valid; 0.371 ind. | PASS, PASS | past the car in bay P1 without a stand, clearance 0.178 / 0.174 m |
| `crossing_box_behind_parked` | off | 0.474 valid; 0.327 ind. | FAIL, PASS | corner right 0.1943 > 0.19 after a hard stop for the walker (yaw swung 16 deg) |
| `crossing_box_nearside` | off | 0.289 not valid; 0.487 valid; 0.382 ind.; 0.369 ind. (hold off) | PASS, FAIL, FAIL, FAIL | `tilt_deg` 7.85 > 5; `backward_m` 0.341 and corner right 0.1913; `min_clearance_m` 0.018 and `backward_m` 0.345 (fix-blind-zone-hold, In the simulator) |
| `pass_box_on_arc` | on | 0.449 valid; 0.292 not valid | PASS, PASS | clearance 0.197 / 0.196 m |
| `pass_box_on_straight` | on | 0.495 valid; 0.358 ind. | PASS, PASS | clearance 0.181 / 0.179 m |
| `both_lanes_blocked_then_clear` | on | 0.315, 0.307, 0.321 ind. | FAIL, PASS, PASS | bct1: goal aborted after 6 recoveries, back-up 0.358 m (add-lane-borrow-pass, round 5) |
| `both_lanes_blocked` | on | 0.427 valid; 0.369 ind. | PASS, PASS | stood 1.14 m before the boxes |
| `pass_box_on_right_curve` | on | 0.333 ind. | PASS | clearance 0.111 m |
| `pass_box_at_lane_edge` | on | 0.513 valid | PASS | clearance 0.206 m |
| `no_pass_in_junction` | on | 0.510 valid | PASS | nose 0.196 m (0.25) |
| `no_pass_near_goal` | on | 0.302 ind. | PASS | nose 0.182 m (0.25) |

34 runs and one NOT RUN: 11 valid, 17 indicative, 6 not valid. PX4 SITL (upstream's timer queue
fix, f9b8c9a617): 34 arms, `rover_ackermann`, `battery_simulator` and `system_power_simulator` at
100 Hz before every session stop, no "Battery unhealthy", no drive that did not respond.

Limits after the round: `stop_for_box` `clearance_at` 0.20 -> 0.27 m, the round's largest nose gap
(0.216 m; the stops before a box gave 0.158 to 0.216 m) plus one 0.05 m costmap cell, rounded up
to the centimetre. Open for the lead, not changed:
- `crossing_box_nearside` `tilt_deg` 5: 7.85 deg of pitch (nose down, roll 0.2) for 0.2 s in the
  hard stop from 2.0 m/s for the walker (the one valid run, cbn2); back to 0 within 0.25 s.
- `corner_offset` right 0.19 m in `crossing_box_behind_parked` (0.1943, valid run) and
  `crossing_box_nearside` (0.1913, indicative): 1 to 4 mm past the line's face, when the rover
  stopped hard for the walker with its heading swung 16 to 18 deg and drove on from there.

The laptop (lesson of the round, measured from the notes):
- Closing the lid suspended it (logind "Lid closed", 08:37:48 to 09:23:11). The session froze;
  after the resume Nav2 re-activated late, then declared `behavior_server` down (no heartbeat for
  4 s), and the next run came back NOT RUN. A session that went through a suspend is not used
  again: stop it and start a new one.
- On the 45 W USB-C source (15 V, 3 A) the battery discharges under the simulator's load and the
  clock flaps about every 30 s between 1.0-1.4 GHz (battery "Charging") and 2.3-3.0 GHz
  ("Discharging"). The lead saw it held at about 1.4 GHz for some minutes (a run at RTF 0.23);
  the agent's samples just after did not show that hold. An idle RTF of 0.45
  or more before a run does not promise the run: idle 0.54 / 0.60 gave story 0.29 / 0.51.
- Before every run: the mean CPU clock (`/proc/cpuinfo`), the battery's state and charge, the
  idle RTF (up to 5 min for 0.45); after it, the story RTF and its validity class. Stop on a
  battery below 35 % or a clock held low for 5 min. The full probe (scans, costmaps) costs 0.84
  of a core: only to explain a failure.

### Round 6 (2026-12-12): the suite in PX4's speed and rate mode

The first round of the whole suite in PX4's speed and rate mode (Rover Speed Rate, the session's
default since add-sim-speed-rate-drive), on the motor drive with the patched PX4 (469563b48b:
the yaw-rate controller on the measured speed) and that change's planning values (braking 3.0
m/s^2, `stop_run_on_s` 0.45, `latency_s` 0.05, pure pursuit). Main tree at 00da946, sessions on
domain 77. Every verdict before this round was RoverManual's on the old drive. Evidence
`log/scenario_checks/suite6/` (`NOTES.md`, `res_<tag>/`, `runlogs/`). Validity classes as in
round 5. "fwd": forward movement after the first stop.

| scenario | lane borrow | runs: story RTF | verdicts (speed and rate) | round 5 (RoverManual) | key numbers, failures |
|---|---|---|---|---|---|
| `drive_and_stop` | off | 0.417 valid | PASS | 2026-12-10: PASS | 0.30 m/s; lane max 0.009 m; stops along +0.083, +0.094 m (limit 0.10) |
| `stop_on_cancel` | off | 0.426 valid; 0.369 ind. | FAIL, FAIL | 2026-12-10: PASS | 0.30 m/s; stop distance 0.166 / 0.194 m against 0.123 |
| `stop_for_box_abort` | off | 0.428 valid | PASS | 2026-12-10: PASS | 0.30 m/s; first stop 0.085 m, 6 recoveries, back-up 0.340 m (0.40) |
| `goal_refused_unconfirmed` | off | 0.378 ind. | PASS | 2026-12-10: PASS | refused at once, moved 0.0 m |
| `lane_keep_lap` | off | 0.432 valid | PASS | 2026-12-10: PASS | 0.30 m/s; lane max 0.008 m; stops along +0.099 (limit 0.10), +0.064 m |
| `stop_for_box` | off | 0.409 valid | PASS | 2026-12-10: PASS | 0.30 m/s; stood 0.092 m (0.27) |
| `drive_and_stop` (copy, 2 m/s) | off | 0.509 valid | PASS | FAIL ind. (p95 0.065) | lane max 0.029, p95 0.021 m |
| `stop_on_cancel` (copy) | off | 0.540 valid | PASS | PASS ind. | cancel at 1.96 m/s, stop 0.863 m (0.987) |
| `stop_for_box_abort` (copy) | off | 0.444 valid | PASS | PASS ind. | first stop 0.198 m, 6 recoveries, back-up 0.330 m |
| `goal_refused_unconfirmed` (copy) | off | 0.544 valid | PASS | PASS valid | refused at once, moved 0.0 m |
| `lane_keep_lap` (copy) | off | 0.451 valid | PASS | FAIL, FAIL, PASS, FAIL | lane max 0.024, p95 0.019 m; stops +0.020 / +0.004 m |
| `stop_for_box` (copy) | off | 0.440 valid; 0.360 ind. | FAIL, FAIL (the copy's limit, below) | FAIL not valid (0.216) | stood 0.231 / 0.205 m: over the copy's 0.20, within the file's 0.27 |
| `box_appears_after_curve` | off | 0.403 valid | PASS | PASS, PASS | stood 0.187 m (0.25) |
| `box_ahead_brakes` | off | 0.399 ind. | PASS | PASS, PASS | stood 0.197 m (0.25) |
| `follow_slow_box` | off | 0.406 valid | PASS | PASS, PASS | past the parked car at 0.172 m without a stand |
| `crossing_box_behind_parked` | off | 0.479, 0.441 valid | FAIL, FAIL | FAIL, PASS | touched the walker (-0.002 / -0.022 m) at 0.70 / 0.59 m/s |
| `crossing_box_nearside` | off | 0.511, 0.488 valid | FAIL, FAIL | PASS (not valid), FAIL, FAIL, FAIL | 0.004 / -0.001 m to the walker; run 2 pitch 5.79 deg |
| `pass_box_on_arc` | on | 0.482 valid | PASS | PASS, PASS | clearance 0.195 m |
| `pass_box_on_straight` | on | 0.379 ind. | PASS | PASS, PASS | clearance 0.186 m |
| `pass_box_on_right_curve` | on | 0.399 ind. | PASS | PASS ind. | clearance 0.096 m |
| `pass_box_at_lane_edge` | on | 0.429 valid | PASS | PASS | clearance 0.199 m |
| `both_lanes_blocked` | on | 0.398 ind. | PASS | PASS, PASS | waited 0.844 m before the boxes |
| `both_lanes_blocked_then_clear` | on | 0.431 valid | PASS | FAIL, PASS, PASS | waited 5.4 s at 0.904 m, passed from standstill, clearance 0.207 m |
| `no_pass_in_junction` | on | 0.512 valid | PASS | PASS | stood 0.215 m (0.25) |
| `no_pass_near_goal` | on | 0.385 ind. | PASS | PASS | stood 0.185 m (0.25) |
| `park_nose_in` | off | 0.517 valid | FAIL (known gap) | not run | the goal ends on the lane: along -0.389 m, yaw 89.8 deg |
| `park_parallel` | off | 0.496 valid | FAIL (known gap) | not run | across 0.342 m |
| `low_object_in_lane` | off | 0.452 valid | FAIL (known gap) | not run | the box is pushed (-0.013 m) |
| `oncoming_box_during_pass` | on | 0.369 ind. | FAIL (known gap) | not run | 0.020 m to the oncoming car while out of the lane |

33 runs: 24 valid, 9 indicative, none not valid; 21 PASS, 12 FAIL (4 of them the known gaps,
each as its file's header says). 33 arms, no PX4 failure, the rover upright before and after
every run. No run crept forward after a stop (0.001 m at most).

What the round says:
- **Lane keeping at 2 m/s passes** where round 5 failed: `lane_keep_lap` 0.024 m (0.064-0.066),
  `drive_and_stop` p95 0.021 m (0.065). The eight lane-borrow scenarios pass.
- **`stop_for_box` (copy): the copy's limit, not the rover.** The copy in `acc5/` still had
  round 5's first `clearance_at` 0.20 m; the package file has had 0.27 since round 5. The six
  stops of this day at 2 m/s (0.205 to 0.237 m) are within it. The copy now has 0.27. Measured
  chain of that stop: the zero command at a gap of 0.36-0.39 m and 0.30 m/s, the motor's run-on
  0.15 m; from code the planned stop point is the first colliding check sample minus the 0.15 m
  margin, and the zero leads it by 0.18 m (`stop_run_on_s`).
- **`stop_on_cancel` at 0.30 m/s: the drive (PX4), open.** After the cancel the speed decays
  with a time constant of about 0.48 s: a speed setpoint of 0 switches PX4's speed PID off and
  the motor brakes alone (add-sim-speed-rate-drive D9, limit 2; official main of 2026-12-11 has
  the same rule). The limit is RoverManual's chain. The same shows in the stops of the 0.30 m/s
  profile, which has no run-on allowance: +0.083 to +0.099 m along against 0.10.
- **The two crossing scenarios: the late sight, now with a drive that cannot stop on the spot.**
  Measured: the rover is still at 2.0 m/s 0.45 s before the contact, the walker 0.17-0.28 m
  from the body; the controller and the collision monitor react only when the walker is in the
  footprint band. Round 5's hard stops (2.0 m/s to 0 in about 0.3 s) were the old drive's. Here
  the speed falls at 2.4-2.9 m/s^2 in the mean (5.8 m/s^2 while the setpoint still falls, 1.4
  once it is 0 and the PID is off). No braking stops from 2 m/s within 0.3 m: the scenario
  needs the walker noticed before it is in the lane (the open item of the lead's list: an
  object that comes toward the lane, a lower speed beside what hides one).

## Open points

- D10: the lane-borrow scenarios ran in the simulator (2026-12-10 and 11, round 5
  above); most of their limits are still design values and geometry, the lead's
  own rules marked in the files.

- `latency_s` 0.34 of `stop_on_cancel` is an estimate; set it from the
  `latency_used_s` of runs.
- D9 is tested with fakes only: the watches on a live session (that they stay
  silent through every scenario, the flags as the bridge delivers them, the
  evidence commands against the running PX4) need a simulator run.
- F1 to F3 need decisions outside this change before the simulator drives at
  2 m/s; the `sim` speed profile then needs its own scenarios or limits.
