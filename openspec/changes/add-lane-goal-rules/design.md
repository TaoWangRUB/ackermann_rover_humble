## Context

Lane goals run through `navigate_to_pose_on_lanes_{drive}.xml`
(`add-lane-route-following`): `ComputeRoute` (nav2_route, graph nodes at
most 0.25 m apart, frame `course`) and `FollowPath`, with the Frenet lane
controller as an option (`add-frenet-pursuit-controller`). The course
position comes from `course_localizer`, which since
`add-marker-free-course-start` has three states (`unknown`, `unconfirmed`,
`confirmed`) in its status string on `/course_localizer/status`
(reliable, transient local, depth 1; sent on change and every 2 s). That
change left "refuse lane goals while unconfirmed" as a non-goal; this
change makes it the rule, ends the followed path at the goal, takes
distance errors at base_link and makes the Frenet controller the default
for lane goals.

Nav2 is 1.3.11 (Jazzy), BehaviorTree.CPP 4.

## Goals / Non-Goals

Goals: no lane goal is driven on a position the lines have not confirmed,
and a drive stops when the position stops being confirmed; the reason
reaches the goal's result; the rover stops at the goal, not at the node
nearest to it; one definition of a distance error (base_link, along and
across a heading); Frenet as the lane default.

Non-goals: the Control Center showing the reason (`rover_monitor` reports
its own text for an aborted goal); waiting for a confirmation and then
driving (a refused goal is final); free-space goals (no course position
involved); the real rover's Frenet parameters.

## Decisions

### D1. A behaviour tree condition reads the localizer's status

`CoursePositionConfirmed` (BT.CPP condition, library
`ackermann_lane_goal_bt_nodes`, loaded through bt_navigator's
`plugin_lib_names`) subscribes to `status_topic` (default
`/course_localizer/status`) with the localizer's QoS, from a callback group
of its own that it spins in `tick()` (as Nav2's `IsBatteryLow`), and decides
on the newest status (ROS-free `decideCoursePosition`,
`course_position_status.{hpp,cpp}`):

- SUCCESS if the status is at most `max_age_s` (3.0 s) old and says
  `position=confirmed`, or has no `position` key and says
  `state=initialised` (the marker-only localizer: courses without lanes and
  the old mode keep working);
- FAILURE otherwise, with `error_code_id` 91 (unconfirmed), 92 (unknown or
  marker-only not initialised) or 93 (no status, or none fresh), and
  `error_msg` = the reason with the localizer's own `detail`.

The age is taken from the message's DDS source timestamp (the localizer's
wall clock), not from the tick that takes it from the queue: between goals
nothing spins the subscription, so the newest status can be old when a goal
arrives. The localizer republishes every 2 s, hence 3 s. The age compares
the localizer's clock with bt_navigator's: both run on one computer (as on
the rover), otherwise their clocks must be synchronised. A clock jump makes
every status stale, so goals are refused and drives halted with 93: the
safe side (seen when the laptop suspended during the first G4 run).

The tick spins with `spin_all` (10 ms at most), not `spin_some`: the tests
showed that the first spin after the subscription joined the executor
returns after taking in the new entities, before the status waiting for it,
so the first goal after a start would have been refused as "no status".

Rejected:
- the localizer withholding `course -> map` while unconfirmed: the
  Control Center, RViz and the lane node need the estimate, and a goal in
  `course` would then be refused by the navigator with no reason;
- a check in the route server or the controller plugin: neither stops a
  running recovery, and MPPI would need the same again;
- a separate node that cancels goals: a second source of truth, races with
  the tree, and a cancel is not a failure with a reason;
- TF age of `course -> map` as the signal: it says nothing about
  confirmation.

### D2. Reactive guard over the whole lane tree, no retry

```
ReactiveSequence
  CoursePositionConfirmed
  RecoveryNode (6)            as before
    PipelineSequence          ControllerSelector, route ending at the goal, FollowPath
    recovery branch           clearing, Wait, BackUp (reversible only)
```

The condition is ticked first on every tick (`bt_loop_duration` 10 ms); its
FAILURE halts whatever runs below (FollowPath, a recovery action, BackUp
included) and ends the root, so the RecoveryNode never retries. Putting it
inside the PipelineSequence was rejected: the recovery branch would still
run and retry.

### D3. Error codes 91, 92, 93 and the message in the result

bt_navigator reports the lowest non-zero value among `error_code_names`
(`populateErrorCode`) and cleans them after each goal. Nav2 1.3.11 uses
100-107 (FollowPath), 2xx, 3xx, 400-407 (ComputeRoute), 5xx, 600-601, 7xx
(behaviours) and 9xx (docking); 1-99 are free (DockRobot's 1-5 are
feedback states, not result codes). Codes below 100 therefore win over
FollowPath's 105 left by an earlier failure in the same goal, and the
reported reason is the guard's. `course_position_error_code` is added to
`error_code_names` by the launch file for lane sessions only.

Nav2 1.3.11 never fills the result's `error_msg`. The navigator plugin
`ackermann_nav2_bringup::NavigateToPoseWithErrorMsg` (subclass of
`NavigateToPoseNavigator`, set by the launch file as
`navigate_to_pose.plugin` for lane sessions) fills it in `goalCompleted()`,
which bt_navigator calls after `populateErrorCode` and before the result is
sent: the blackboard entry `<prefix>_msg` of the code name `<prefix>_code`
whose value is the result's code. The messages are cleared after each goal.
Rejected: patching Nav2 (no image change); the reason in the log only.

Limit: with the position `unknown` the localizer sends no `course -> map`,
and what happens to a goal given in `course` depends on its time stamp. A
goal stamped with the current time, as the Control Center sends it, is
refused by Nav2's navigator when it transforms the goal at reception,
before the tree; Nav2 then aborts the goal without a result, so
`error_code` is 0 and `error_msg` empty, and the reason is in
bt_navigator's log only (G1a). A goal with a zero stamp is transformed
with the newest TF, and tf2 still holds the last `course -> map` from
before the position was lost: the goal reaches the guard and fails with 92
and the reason, 12 ms after it started and without motion (the lead's
check of this change, record `leadV4b`, goal `unknown_course`). A goal in
`map` reaches the guard (code 92) either way. For tools: a goal sent from a
node that is not on the simulator's clock must carry a zero stamp; with a
wall-clock stamp the navigator refuses every goal in `course` at reception
("extrapolation into the future"), whatever the position.

The reason is logged once per goal (again only when the code changes).

### D4. The followed path ends at the goal (EndPathAtGoal)

Between `ComputeRoute` and `FollowPath`, inside the `GoalUpdatedController`
(once per goal, again on a goal update), ROS-free geometry in
`end_path_at_goal.{hpp,cpp}`:

- the goal, transformed into the path's frame with the newest TF, is
  projected onto the path's last `tail_m` (0.6 m, more than two node
  spacings: the route's end is within about 0.12 m of the goal along the
  lane, with any graph node spacing up to 0.25 m);
- projection on the tail: the path is cut there; within 1 mm of a pose it
  ends at that pose with the arriving heading;
- goal beyond the path's end (and closer to the straight continuation than
  to the tail): the path is extended along its last heading by at most
  `max_extension_m` (0.3 m), poses at the path's mean spacing;
- the last pose is the projection with the path's heading there;
- left unchanged with a warning: goal more than `max_goal_offset_m` (0.5 m)
  from the path or before its tail, TF failure, fewer than two distinct
  poses. FAILURE only without an input path.

The followed path is published on `lane_plan` (reliable, transient local);
`route_plan_relay.py` now republishes `lane_plan` on `/plan` (the route
server's own path stays on `route_plan`).

Rejected:
- nav2_route's own end handling: it ends at graph nodes (with the pruning
  options within half a node spacing of the goal, still quantised);
- a denser graph: still quantised, larger, and the Frenet reference line
  relies on nodes that lie on the true arc;
- stopping at the goal inside the controller: controller-specific (MPPI
  would not get it), and the goal checkers test the path's last pose.

This supersedes the scenario "Goal off the lanes" of
`add-lane-route-following` for goals within 0.5 m of the route's tail: the
rover now stops at the goal's projection onto the lane, not at the nearest
node.

### D5. What the Frenet controller and the goal checkers do with the new end

The controller server checks the robot pose (base_link) against the path's
last pose: position and heading. The lane goal checker (0.10 m, 0.35 rad)
and the general one (0.35 m) need no change.

The Frenet reference line is a natural cubic spline through the path's
corners. A cut on a chord inside a curve leaves a short last segment: the
line bends from the arc at the last node onto the chord within the last
centimetres. Measured on the 0.70 m junction turn (cut every centimetre):
curvature up to 3.9 1/m in the last 10 cm (the uncut line: 1.65 1/m). In
the closed-loop model (ideal plant with delays, noise) the rover still
stops within 3.5 cm along and 1.7 cm across of the cut, commanded curvature
at most 1.87 1/m (limit 2.22), and its heading at the stop is up to 12.5
deg from the chord's heading of the last pose (inside 0.35 rad). The
spike only touches the last few centimetres, where the speed profile is
already stopping. No controller change; a closed-loop test keeps it
(`ClosedLoop.StopsWhereAPathCutInsideACurveEnds`, the harness takes an
explicit path). An extension adds collinear poses, which the reference line
already merges into the last straight segment.

### D6. Distance errors at base_link

base_link is the rear axle centre, the point the controllers steer, the
goal checkers test and the rover model's frame in Gazebo.

- Localizer status: `fused_minus_fit_along_m` / `_across_m` = base_frame
  through the fused `course -> map` minus base_frame through the marker
  fit, both with the newest `map -> odom -> base_frame`, along and across
  the fused base heading. The old `_x_m` / `_y_m` were differences of the
  two `course -> map` translations: a yaw difference about a far origin
  showed up there as centimetres the rover never had (test: 2 deg about the
  rover, more than 3 cm between the transforms, 0 at the base).
- `lane_deviation.py` measures base_link: Gazebo's model pose, with the
  offset of the link `<model>/base_link` from pose/info applied if it is
  not zero (in the hall session it is (0, 0, 0)). `--goal X Y YAW_DEG`
  adds the stop error along (past the goal positive) and across (left
  positive) the goal's heading and the heading difference, from the last
  pose when the script ends.

### D7. Frenet by default for lane goals

`lane_controller` defaults to `frenet` in both launch files and in the
session script, which now always passes it on and shows the lane
controller in its status line. Without a route graph nothing changes; the
launch says in one line that the lane controller drives lane goals only.
On the real rover this applies only when it is launched with a course; its
Frenet parameters come from the simulator.

## Tests

- `ackermann_nav2_bringup` (new, 41 cases): `test_course_position_status`
  (9: parsing, every decision, staleness limit, marker-only status, codes
  below 100); `test_end_path_at_goal` (10: cut, extension, the tie at
  `goal_cross` with nodes 63/64 ending within 1 mm, goal beside the lane,
  far beyond (capped), before the tail, curved tail, goal at the end, cut
  on a pose, one pose); `test_lane_goal_bt_nodes` (13: the condition loaded
  from the plugin library with fake statuses (never received, confirmed /
  unconfirmed / unknown, stale, a status that waited in the queue,
  marker-only), EndPathAtGoal with a goal in `map` through TF and its
  publication, the navigator's message lookup, and the package's two lane
  trees with Nav2's control nodes and stand-ins for its actions: a goal
  without a confirmed position is refused at once, a drive is halted, a
  running recovery is halted and the guard's code wins);
  `test_nav2_bringup_launch` (9: lane_controller default, the lane-session
  bt_navigator parameters, both trees guarded and wired through
  EndPathAtGoal, the frenet tree copies keep both).
- `course_map`: `test_course_localizer_lane` (the converging test checks
  along / across against the base; new `FusedMinusFitIsTakenAtTheBase`);
  `test_lane_deviation` (+3: stop error, compose / to_frame, link offset).
- `frenet_pursuit_controller`: `ClosedLoop.StopsWhereAPathCutInsideACurveEnds`.

Counts before / after (all green): course_map 231 / 235,
frenet_pursuit_controller 34 / 35, ackermann_nav2_bringup 0 / 41,
robot_bringup 0 / 0.

## Simulator results

Laptop simulator, hall course, sessions on domain 78 started fresh by
`scripts/start_sim_session.sh` (headless Gazebo, PX4 SITL RoverManual,
reversible drive, so the reversible lane tree with BackUp). Distances are
base_link from Gazebo's truth (`lane_deviation.py --goal`); times from a
probe that records the localizer status, every action's status, the
NavigateToPose results (get_result), `/cmd_vel_nav` and the paths, with
wall-clock arrival times (the simulator ran at about 0.43 of real time).
Records: `/tmp/claude-1000/s/592490186476/scratchpad/step4/runs/`.

**G1 refuse** (markers off, `place:start`, `--start-pose-error 0,0,30`;
the lines refuse the 30 deg prior and the position is `unknown` 20 s after
the start):

| case | goal | ends | result | motion |
|---|---|---|---|---|
| G1a unknown | (1.2, 0, 90) in `course` | ABORTED 0.22 s after it started | code 0, no message (navigator: no `course -> map`) | none |
| G1b unknown | (1, 0, 0) in `map` | ABORTED 0.011 s | 92 "course position unknown: the given position does not agree with the lines in view: ..." | none |
| G1c unconfirmed (initial pose 30 deg off) | (1.2, 0, 90) in `course` | ABORTED 0.011 s | 91 "course position unconfirmed: position from initial_pose; not yet backed by lane lines: 0 of 5 lane poses, ..." | none |

No route request, no controller goal, no recovery action, no velocity
command in any case; the true pose before and after is the same to the
millimetre. Pass for the guard (G1b, G1c); G1a is the limit of D3: refused
at once and without motion, but the reason is in the log only.

**G2 loss while driving** (markers off, `place:start`, confirmed, goal
`bays`, about 15 m): 3 s after the first velocity command the lane node was
stopped (SIGSTOP of `lane_marking_localizer`: no lane frames, as a stalled
camera or lane node; chosen as the least artificial trigger). The
localizer set `unconfirmed` 23.5 s (wall) later by its "sigma across above
0.08 m" rule. FollowPath was cancelled 5 ms after that status reached the
probe, the goal ABORTED 59 ms after it with 91 "course position
unconfirmed: no longer backed: sigma across 0.080 m above 0.080 m; ...",
`/cmd_vel_nav` zero at the same time; no BackUp, Wait or Spin goal. After
SIGCONT the position was confirmed again within 10 s. Pass.

**G3 frenet** (markers off, `place:start`, `--start-pose-error
0.10,0.08,8 --sim-odom-drift 1.02,0.3`). Set: cross, east, bays, cross
(from bays), bays, tieS (1.2, -0.02, 90), bays, tieN (1.2, +0.02, 90). The
tie goals are driven from `bays`, so the rover comes up the cross road from
J1 as for `cross`; from where it stands after `cross` they would be 2 cm
drives.

| goal | route's end | followed path's end | sim s | stop along / across cm | yaw deg |
|---|---|---|---|---|---|
| cross (1.2, 0, 90) | node 64, y +0.122 | cut 12.2 cm to y 0 | 16.5 | -3.5 / -0.1 | -0.5 |
| east (4.3, 0, -90) | node at the goal | unchanged | 18.6 | -1.6 / -0.3 | +3.6 |
| bays (-1.217, 2.2, 180) | node x -1.119 | extended 9.7 cm | 32.5 | -3.2 / +0.1 | -0.4 |
| cross (from bays) | node 64 | cut 12.2 cm | 44.3 | -4.2 / 0.0 | -0.4 |
| bays | node x -1.119 | extended 9.7 cm | 13.9 | -5.4 / +0.1 | -0.5 |
| tieS (1.2, -0.02, 90) | node 63, y -0.122 | extended 10.2 cm | 44.8 | -4.5 / 0.0 | -0.5 |
| bays | node x -1.119 | extended 9.7 cm | 14.0 | -3.7 / -0.1 | -0.5 |
| tieN (1.2, +0.02, 90) | node 64, y +0.122 | cut 10.2 cm | 44.4 | -2.6 / -0.1 | -0.6 |

8 of 8 SUCCEEDED, no backward motion, tilt at most 0.06 deg. Every stop
within 5.4 cm along (limit 8) and 0.3 cm across (limit 3); the tie goals,
one ending the route at node 63 and one at node 64, differ by 1.9 cm along
(limit 4; before this change the tie moved the stop by 24 cm). Position
confirmed from the first goal to the end, support share at least 0.90, 814
lane poses accepted and 2 refused by the gate. Lane deviation while moving
p95 1.6 cm, max 2.4 cm (limit 4). Position error (TF against truth, base_link,
moving): along p95 3.7 cm, max 10.5 cm; across p95 0.55 cm. Pass.

The rover stops 1.6 to 5.4 cm short of the goal, never past it: the Frenet
controller's stop profile ends 2 to 4 cm before the path's end (ce0659d)
and the position error along adds its share (p95 3.7 cm).

**G4 MPPI** (`--lane-controller mppi`, otherwise as G3, the same set; run
as G4b: the first G4 session was invalidated by a host suspend in its
second goal, see below):

| goal | route's end | sim s | stop along / across cm | yaw deg | stop y (cross goals) |
|---|---|---|---|---|---|
| cross | node 63, y -0.122 | 15.4 | -29.0 / +4.1 | -4.0 | -0.290 |
| east | node at the goal | 17.5 | -26.2 / -7.8 | +16.6 | |
| bays | node x -1.119 (extended) | 30.8 | -29.3 / +4.1 | -3.2 | |
| cross (from bays) | node 63 | 43.6 | -29.0 / +4.0 | -3.1 | -0.290 |
| bays | extended | 13.5 | -27.5 / +3.1 | -2.0 | |
| tieS (1.2, -0.02) | node 63 | 43.8 | -25.8 / +3.4 | -2.0 | -0.278 |
| bays | extended | 13.6 | -30.5 / +3.6 | -3.0 | |
| tieN (1.2, +0.02) | node 64, y +0.122 | 43.9 | -29.4 / +3.5 | -2.7 | -0.274 |

8 of 8 SUCCEEDED (3 of 3 of the last MPPI run's goals). MPPI stops 26 to
31 cm short of every goal: its goal checker (0.35 m) ends the drive that
far before the path's end, the rover rolls a few centimetres more. The
tie: the four stops at the cross road lie within 1.5 cm in y whether the
route ended at node 63 or 64 (tieS and tieN 0.35 cm apart; before this
change -0.40 or -0.16, 24 cm). Read as the difference of the along errors,
tieS and tieN differ by 3.6 cm: the two goals are 4 cm apart and MPPI stops
at the same point for both. The condition "the tie no longer changes the
stop point by more than 3 cm" holds for the stop point; the along-error
difference is above 3 cm by what the 4 cm between the goals explains.

Against the last MPPI run (fableV3: cross, east, bays):

| | fableV3 | G4b |
|---|---|---|
| stop along / across cm | -17.5 / +4.0, -26.5 / -7.7, -37.9 / +4.2 | -29.0 / +4.1, -26.2 / -7.8, -29.3 / +4.1 |
| sim s | 16.1, 17.2, 30.4 | 15.4, 17.5, 30.8 |
| lane deviation p95 per drive cm | 11.2, 11.6, 16.1 | 12.2, 14.6, 14.7 |
| lane deviation pooled p95 / max cm | 11.7 / 17.5 | 12.0 / 16.6 (8 drives) |

fableV3's cross stop was 11.5 cm better only because its route ended at
node 64, 12 cm past the goal; its bays stop 8.6 cm worse because the route
ended 9.7 cm before the goal. East's lane deviation (14.6 against 11.6) is
within the spread of earlier MPPI runs (J4: 15.7 on east), and east's path
is the same as before (its route ends on a node at the goal). Position
confirmed throughout, support share at least 0.95, 2 lane poses refused by
the gate; position error along p95 3.3 cm, across p95 0.47 cm. No
regression found.

**G4 first attempt (invalid)**: the host laptop suspended from 08:39:57 to
09:28:12 during the second goal (east). After the resume the guard ended
that goal at once with 93 ("no course position status for 2896.1 s"),
FollowPath cancelled at the same instant; then the Nav2 lifecycle manager
reset the stack (bonds broken by the clock jump) and the position fell to
`unknown`. No result of that session is used beyond the first goal (cross,
-27.4 / +3.9 cm, an extra MPPI sample); the incident shows the staleness
rule acting on a real gap.

**G5 markers start** (the session's defaults: markers on, default course
start, Frenet; the same set as G3). Confirmed by markers from the start
(2 markers) to the end (2 to 9 markers in use), 1031 lane poses accepted,
2 refused by the gate. 8 of 8 SUCCEEDED, no backward motion, tilt at most
0.05 deg.

| goal | route's end | stop along / across cm | yaw deg |
|---|---|---|---|
| cross | node 63 | -3.4 / -0.1 | -0.6 |
| east | node at the goal | -0.9 / -0.1 | +3.7 |
| bays | extended | -5.0 / 0.0 | -0.5 |
| cross (from bays) | node 64 | -4.2 / -0.2 | -0.6 |
| bays | extended | -3.1 / +0.1 | -0.4 |
| tieS | node 63 | -2.9 / -0.1 | -0.6 |
| bays | extended | -2.6 / +0.1 | -0.5 |
| tieN | node 64 | -4.1 / -0.1 | -0.6 |

The same goal `cross` ended its route once at node 63 and once at node 64:
the stops differ by 0.8 cm; tieS and tieN by 1.2 cm. Lane deviation while
moving p95 1.5 cm, max 2.3 cm; position error along p95 1.8 cm, max 2.3 cm,
across p95 0.49 cm. Pass (limits as G3).

The new status keys at the base showed, in this run, the marker fit
disagreeing with the fused position by up to 0.40 m at the base for about
a minute (5 markers, rms 2.8 cm, 1.4 deg off) while the filter gave those
fits weight 0 and the fused position stayed within 2.3 cm of the truth:
the fit was off, not the position.

Summary against the pass conditions: G1 pass (G1a: refused at once without
motion, reason in the log only, D3's limit); G2 pass; G3 pass; G4 8 of 8
reached, stop point independent of the tie (along-error difference 3.6 cm,
explained above), no regression; G5 pass.

## Open points

- The guard acts within milliseconds of the localizer's state change, but
  the localizer keeps a position `confirmed` without lane poses until its
  sigma across passes 0.08 m (or 4 m are driven): in G2 the rover drove
  about 2.9 m (10 s simulated) on odometry alone after the lane node
  stopped before the state changed. That rule belongs to
  `add-marker-free-course-start` and was not changed here.
  `add-lane-silence-rule` now ends the confirmation 2 s after the last
  lane frame (and, with markers in use, the last marker fit): with the lane
  node stopped as in G2 the rover came to a standstill 0.6 to 0.7 m after
  the stop.
- The first status after the localizer initialises (one message, 60 ms in
  G5) carries x = y = 0 and a fused-minus-fit of metres: the published
  transform is still the identity then. Seen with the old keys as well;
  not changed.
- A goal in `course` stamped with the current time (as the Control Center
  sends it) while the position is `unknown` is refused by Nav2's navigator
  (no `course -> map`) without a result: code 0, empty message, the reason
  only in bt_navigator's log (D3, G1a). With a zero stamp the same goal
  reaches the guard through the last `course -> map` that tf2 still holds
  and fails with 92 and the reason (D3, the lead's check). Closing the gap
  for stamped goals needs either a goal check before the transform (a
  navigator override of `goalReceived`, which in 1.3.11 cannot set a
  result) or the localizer keeping `course -> map` while unknown (rejected
  in D1). Not done.
- `rover_monitor` and the Control Center do not show `error_msg`; the
  operator sees the monitor's own text for an aborted goal. Showing the
  reason is a Control Center change (non-goal here).
- NavigateThroughPoses runs the free-space tree, unguarded, also in lane
  sessions. The Control Center does not send it; the untracked developer
  script `scripts/pub_through_poses.py` does.
- With the Frenet controller the rover stops 2 to 5 cm short of the goal,
  never past it (G3, G5): the controller's stop profile plus the position
  error along. Inside the G3 limit; a lane goal checker tighter than
  0.10 m would need the profile changed first.
- A cut inside a curve ends the followed path on a chord: the rover's
  heading at the stop can differ from the lane's by up to about 12 deg
  (closed-loop model, D5). None of the hall's goals lies inside a curve;
  not driven in the simulator.
- The real rover: with a course, lane goals now need a confirmed position
  and drive with the Frenet controller, whose parameters come from the
  simulator only. Without a course nothing changes.
- The design of `add-lane-marking-localization` still names the old status
  keys `fused_minus_fit_x_m` / `_y_m` as written then (not edited: another
  change's record).
- The Frenet controller logged "obstacle on the trajectory, stopping
  before it" (throttled, G3 15 times, G5 18 times; MPPI has no such
  message): in G3 on the west arc (x -2.4 to -4.7) in the three drives
  from `bays` to the cross road, with the measured speed staying at
  0.3 m/s. No earlier Frenet run drove that arc (R6 had none of these
  warnings); it is mid-route, away from the path's end. Not investigated.
