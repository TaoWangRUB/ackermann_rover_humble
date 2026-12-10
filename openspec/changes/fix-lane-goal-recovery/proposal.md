## Why

Since the scan fix (855aa90) the rover stops before an obstacle on the lane
where the design puts it: about 0.12 m between its outline and the obstacle.
The depth camera is then closer to the obstacle than its minimum range (0.3 m
in the simulator) and reports nothing but "too close" there, so the obstacle
is held in the local costmap from memory alone. Two defects of the lane trees'
recovery showed up behind that (simulator, 2026-12-10):

- The recovery clears the costmaps. One clear of the local costmap while the
  rover stood 0.13 m before a box, and the rover drove on (0.03 m within
  0.22 s, then disarmed by the test tool).
- No retry ever drives again. Every route request of a retry failed with a
  transform error ("Lookup would require extrapolation into the past",
  then "Failed to transform starting pose to: course"): bt_navigator keeps
  the goal in `map` with the stamp of its acceptance, the route server
  converts it into `course` at that stamp, and its TF history (10 s) is
  gone by the time the progress checker (10 s) has failed. Today this hides
  the first defect; a working retry would drive into the obstacle.

## What Changes

- **The goal held in the route's frame, once per goal.** A new behaviour
  tree action `HoldGoalInFrame` (library `ackermann_lane_goal_bt_nodes`)
  converts the goal into the route server's frame at the goal's own stamp
  (the latest transform if that time is not in the buffer), puts it out
  with a zero stamp, and gives every tick with the same goal that same
  pose. Without any transform the goal goes on unchanged and is converted at
  a later tick; the action never fails the tree for want of a transform.
  `ComputeRoute` and `EndPathAtGoal` in both lane trees read its output.
- **The frame from the route server's parameters.** `nav2_bringup.launch.py`
  passes the route server's `route_frame` (from the parameter file) to
  bt_navigator as `route_frame` in lane sessions; the lane navigator
  (`NavigateToPoseWithErrorMsg`) puts it on the blackboard, where the trees
  read `{route_frame}`. The frame's name stays written in one place.
- **No costmap clear in the lane trees.** Forward-only: the recovery waits
  5 s. Reversible: it waits 5 s and backs up 0.30 m, taking turns. What the
  camera sees again its rays clear; what it cannot see stays, and the goal
  fails after the retries.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: lane goal retries keep the goal on the course and route
  again; the lane recovery never clears a costmap.

## Impact

- Code: `src/ackermann_nav2_bringup` (new BT action, both lane trees, the
  navigator plugin, the launch helper, tests).
- The free-space trees (used on the real rover) are not changed. They clear
  the costmaps in their recoveries, so the first defect can occur there; the
  second cannot (their planner gets the goal in `map`, its own frame).
- Real rover: none unless it is launched with a course. With a course, a lane
  goal that stops for an obstacle now waits (and backs up, if reversible)
  and fails after the retries while the obstacle stays; a false obstacle in
  the local costmap is no longer wiped by the recovery.
