## Context

Lane goals run through `navigate_to_pose_on_lanes_{drive}.xml`
(`add-lane-route-following`, `add-lane-goal-rules`): `ComputeRoute`
(nav2_route, graph in the `course` frame) once per goal, `EndPathAtGoal`,
`FollowPath` (Frenet lane controller by default), inside a `RecoveryNode`
with 6 retries whose recovery cleared both costmaps, waited and, in the
reversible tree, backed up, taking turns. Nav2 is 1.3.11 (Jazzy).

Since the scan fix (855aa90, `/scan` in the depth camera's frame) the lane
controller stops where its design puts it: about 0.12 m between the rover's
outline and an obstacle, with the camera about 0.16 m from it. Measured in
the simulator on 2026-12-10:

1. **What the camera reports for an obstacle inside its minimum range.** With a
   box 0.125 m from the camera, all 195 scan beams within 0.25 rad of straight
   ahead read `-inf` (closer than the minimum range, 0.3 m for the simulated
   camera); without the box they read 2.1 to 7.0 m. The costmap neither marks
   nor clears with such beams, so the box lives in the local costmap from
   memory alone.
2. **A clear of the local costmap loses it.** The rover stood 0.129 m before the
   box; one call of `/local_costmap/clear_entirely_local_costmap`, and it moved
   0.032 m forward within 0.22 s of sim time (the test tool then disarmed it).
3. **No retry ever drove again.** With the committed tree: stop, "Failed to make
   progress" after 10 s, clear, route request fails, wait 5 s, route fails,
   back up, route fails, and so on until the goal aborted with 105, 0.68 m
   behind the first stop. Every failed request logged "Extrapolation Error
   looking up target frame: Lookup would require extrapolation into the past.
   Requested time 362.987 but the earliest data is at time 364.816, when
   looking up transform from frame [map] to frame [course]", then "Failed to
   transform starting pose to: course". The requested time is the moment the
   goal was accepted.

What Nav2 1.3.11 does with the goal (checked in the container's binaries and
headers; the container has no Nav2 source): the NavigateToPose navigator
converts the goal into its global frame when it accepts it ("Failed to
transform a goal pose provided with frame_id '%s' to the global frame '%s'"
in `libnav2_navigate_to_pose_navigator.so`) and puts that pose on the
blackboard; with a goal sent in `course` with a zero stamp, the stored pose is
in `map` with the stamp of the transform used then. The route server has a TF
buffer of its own (`route_server.hpp`) and converts a request pose that is not
in its `route_frame` ("Request pose in %s frame. Converting to route server
frame: %s.", `libroute_server_core.so`); its error text names the starting
pose even for the goal (the start comes from the rover's pose in
`route_frame` directly, `use_start` is false). The lookup at the stored stamp
fails once that time has left the buffer, which the error above shows 1.8 s
after a 10 s history, as a default `tf2_ros::Buffer` keeps.

So point 3 hid point 2: a retry that routes again would drive into the
obstacle the clear had erased.

## Goals / Non-Goals

Goals: every retry of a lane goal routes again, to the same point on the
course; no lane recovery erases an obstacle the camera cannot see again.

Non-goals: the free-space trees (they run on the real rover; not changed
here, see Open points); obstacles beside the lane during a pass; a recovery
that goes around an obstacle on the lane (lane changes are a later step).

## Decisions

### D1. Hold the goal in the route's frame, once per goal (`HoldGoalInFrame`)

A synchronous BT action in `ackermann_lane_goal_bt_nodes`, ports
`input_goal`, `frame`, `output_goal`, TF buffer from the blackboard
(`tf_buffer`). A goal different from the one it converted last (frame, stamp
and pose compared exactly) is converted into `frame` at the goal's own stamp;
if that time is not in the buffer (gone, or not yet there), with the latest
transform and a warning. The result goes out in `frame` with a zero stamp and
is held: every tick with the same goal gets that pose without a lookup. A
goal already in `frame` goes out as it is, with a zero stamp. Without any
transform the goal goes out unchanged (the route server then reports its own
transform error, as before) and is converted at a later tick; the action
returns SUCCESS. Only a tree that gives it no goal at all makes it fail (a
wiring error; nothing downstream could route).

It sits in the sequence under `GoalUpdatedController`, before `ComputeRoute`,
so it runs with every route: on a new or updated goal and on every retry.

Why the course frame and not only a zero stamp: with a zero stamp alone the
route server would take the latest `map` to `course` transform, which moves
whenever the course position is corrected, so a retried goal would move by
the correction since the goal was accepted. A lane goal is a point on the
course. Why at the goal's stamp: that is the placement the goal was given
in; on the first tick the stamp is fresh, so the lookup works.

### D2. The frame comes from the route server's parameters

The route's frame is written once, as the route server's `route_frame`
(`course`, in `nav2_params.yaml` and `nav2_params_rpp.yaml`). In lane
sessions `nav2_bringup.launch.py` (`lane_bt_navigator_params`, which already
reads the parameter file for bt_navigator) passes it to bt_navigator as
`route_frame`; the lane navigator `NavigateToPoseWithErrorMsg` declares that
parameter and puts it on the blackboard as `route_frame` after Nav2 has
created the blackboard (`configure`, which Nav2 calls after setting
`tf_buffer`); every tree of the navigator is created on that blackboard. The
trees read `frame="{route_frame}"`. A parameter file without
`route_frame` gives no entry, and the action then passes the goal on
unchanged (old behaviour, with a warning).

### D3. No costmap clear in the lane trees

The recovery waits 5 s (forward-only) or waits 5 s and backs up 0.30 m,
taking turns (reversible). The forward-only tree keeps the `RoundRobin`
around its one `Wait`, so the two trees still differ by the `BackUp` alone
(a test compares them).

What the camera sees again, its rays clear without a service call (the voxel
layer clears along every valid beam). What it cannot see again stays: an
obstacle closer than the minimum range, or beside the rover outside the
camera's view. The goal then fails after the 6 retries (105), which is the
right end for a lane blocked by something that stays.

Cost of the decision: a false obstacle in the local costmap (noise, a person
who walked away out of view) is no longer wiped by the recovery either. It
goes when the camera sees through it or when the rolling window moves past
it; until then the goal fails as for a real one.

## Tests

`colcon test --packages-select ackermann_nav2_bringup`: 54 results, 0
failures (45 before this change). New:

- `HoldGoal.*` (the action alone, a TF buffer filled by hand): converts at
  the goal's stamp while the transform moves (not with the latest); the same
  output for the same goal after the buffer lost that time and the
  transform moved; a new goal converted again, a goal whose time is gone
  with the latest transform, a goal already in the frame as it is; no
  transform: the goal passed on, converted at the next tick; always the
  frame and a zero stamp once converted.
- `LaneTree.RetryRoutesTheSameCoursePose` (both lane trees, Nav2's control
  nodes, stand-ins for its actions): FollowPath fails once (105), the wait
  succeeds, the retry routes again with the identical course pose although
  `course` to `map` moved by 0.3 m in between, no clear, driving again.
- `LaneTree.DriveIsHaltedWhenThePositionIsNoLongerConfirmed` now also checks
  the route's goal: `course`, zero stamp, the goal's course point.
- `LaneTree.RunningRecoveryIsHaltedToo`: no clear started.
- Launch tests: `route_frame` from both parameter files, none without one in
  the file, namespaced file; the trees' wiring (`HoldGoalInFrame` before
  `ComputeRoute` and `EndPathAtGoal` in one sequence under
  `GoalUpdatedController`, both read `{route_goal}`); no costmap-clearing
  node in a lane tree.

## Simulator results

One session (`start_sim_session.sh --domain 78 --course-markers off
--course-start place:start`) started after the build, 2026-12-10. Box
0.20 x 0.20 x 0.30 m centred at course (-0.85, -2.2) on the bottom straight,
rover from (-2.3, -2.2, 0), lane goal (0.0, -2.2, 0). Positions at
base_link; clearance is from the rover's outline to the box. Times are sim
seconds.

- Box stays: first stop at clearance 0.131 m. The six retries all got a
  route (7 route requests, 0 failures, 0 transform errors); recoveries took
  turns (wait, back up, three times each); no clear. Each back-up went
  0.30 to 0.33 m back, and the approach after it stopped again at +0.024,
  +0.001 and +0.028 m from the first stop (clearance 0.106, 0.128 and
  0.100 m). The goal ended ABORTED 105. A later approach can stop closer
  than the first by up to one step of the collision check: the lane
  controller checks the trajectory every 0.05 m from the rover's own arc
  position and stops 0.10 m before the first sample that collides
  (`frenet_planner.cpp`), so each approach stops somewhere between 0.10 and
  0.15 m from the box. That step, 0.05 m, is the bound in the spec (a first
  bound of 0.02 m did not allow for it). Placing the stop more finely is a
  matter of the lane controller, not of this change.
- Box removed 12.0 s after the first stop, during the first wait: the retry
  after the wait asked for its route 2.0 s after the removal, the rover moved
  0.14 s later and was 0.5 m past its stop 3.7 s after the removal; the goal
  succeeded (along -0.066 m, across -0.002 m). One recovery (a wait).
- Box removed 3.0 s after the first stop: the rover moved 0.48 s after the
  removal without any recovery (1 route request, 0 progress failures) and
  the goal succeeded (along -0.046 m, across -0.002 m). So the camera's
  rays cleared the cells of a box that had stood inside its minimum range,
  once the box was gone. My reading, not tested: this needs something behind
  the box's place within the scan's range (20 m in the simulator); a ray
  with no return is dropped by the costmap (`inf_is_valid` is not set) and
  clears nothing.
- No box: start to (2.4, 2.2, 180) and back to the start: both succeeded,
  0 obstacle warnings, along -0.064 and -0.044 m, across 0.000 m. Two more
  drives back to the start between the box runs: along -0.054 and -0.075 m,
  across 0.000 and +0.001 m.
- Every goal was converted once, at its own stamp (7 goals, no fallback to
  the latest transform). Health over the session: Nav2 active, course
  position confirmed in all 286 status messages, both cameras and `/scan`
  with messages in every 10 s window, 0 rtabmap errors, roll and pitch 0.00
  before and after every drive.

A second fresh session (the lead's own check, domain 77, same options and
box):

- Box stays: first stop at clearance 0.098 m; three back-ups of 0.31 to
  0.36 m; no approach went beyond the first stop (lowest clearance 0.098 m
  over 100 s after it); ABORTED 105; 7 route requests, 0 transform errors,
  no clear.
- Back to the start through the cross road and the west half circle:
  succeeded, lane deviation at most 0.016 m, 0 obstacle warnings, along
  -0.070 m, across 0.000 m.
- Box removed about 13 s after the stop, in the first wait: the retry drove
  on and the goal succeeded (along -0.059 m, across -0.002 m; 2 route
  requests, 1 failure for want of progress).
- All 3 goals converted at their own stamp; Nav2's nodes active, cameras,
  `/scan` and RTAB-Map publishing, 0 rtabmap errors, course position
  confirmed, roll and pitch 0.00.

## Open points

- Free-space trees (`navigate_to_pose_*.xml`, `navigate_through_poses_*.xml`,
  the real rover's): they clear both costmaps in their recoveries (the
  `-Context` clears after a planner or controller failure and the
  `ClearingActions` turn), so the first defect can occur there when the
  controller stops closer to an obstacle than the camera's minimum range. The
  second cannot: `ComputePathToPose` gets the goal in `map`, the planner's own
  frame, so no lookup at an old stamp is needed. Not changed here.
- The real camera's minimum range at the rover's resolution was not checked.
