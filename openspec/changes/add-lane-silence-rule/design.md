## Context

`course_localizer` (package `course_map`) keeps the course position in
three states (`unknown`, `unconfirmed`, `confirmed`) through the ROS-free
`CoursePositionTracker` (`add-marker-free-course-start`). Since
`add-lane-goal-rules` the Nav2 guard `CoursePositionConfirmed` refuses a
lane goal and halts a lane drive as soon as the status is no longer
`confirmed` (code 91 for unconfirmed, the status `detail` as the goal's
`error_msg`).

The tracker's rules that end a confirmation all need lane frames or
driving: the support share over the last 20 counted frames, the streak of
5 refused frames, sigma across above 0.08 m, and 4 m of driving without an
accepted lane pose or marker fit. A lane camera or lane node that sends
nothing at all is invisible to the frame rules; the position then stays
confirmed until the covariance or the driven distance trips a rule. In
`add-lane-goal-rules` G2 (lane node stopped by SIGSTOP 3 s into a drive to
`bays`) that took 10 s simulated and about 2.9 m of driving on odometry
alone, and only because a turn rotated the along sigma (0.1 m on parallel
lines) into across. Standing, nothing ends it at all: the next goal would
be accepted.

Lane frames reach the localizer in two ways: lane poses
(`/lane_marking/pose`, stamped with the image time) and, in marker-free
sessions only, the lane node's status (`/lane_marking/status`, cumulative
`frames` and `published` counters, sent after every processed frame and
every 2 s). `robot_bringup` sets `lane_status_topic` only when the start is
marker-free (`start_mode` other than `markers`, or `use_markers` false);
with markers on and the default start, the localizer sees lane poses only.

Measured in the simulator (probe records of G3, G4b and G5 of
`add-lane-goal-rules`, the lane node's `frames=` counter, simulated time, first 30 s of each session
left out): one lane frame every 0.26 to 0.29 s (median), p99 0.79 to
0.85 s, largest gaps 0.96, 1.09 and 1.49 s, with the simulator at about
0.45 of real time.

## Goals / Non-Goals

Goals: a silent lane camera or lane node ends the confirmation within
seconds, while driving and while standing, with a plain reason that
reaches the goal's result; nothing else in the tracker's behaviour
changes.

Non-goals: telling a silent camera from a silent lane node (the reason
names both); a watchdog on the camera driver or the lane node's process;
changing the Nav2 guard or the status format.

## Decisions

### D1. The rule in the tracker, fed with times

`CoursePositionTracker` keeps the time of the newest lane frame
(`lane_pose`, `lane_frame`) and of the newest marker fit (`marker_fit`),
each as a maximum so that it never goes back. In `evaluate(t)`, for a
confirmed position, after the support share and the refused streak and
before sigma across and the 4 m rule:

```
silent = t - max(last lane frame, last marker fit)
silent > lane_silent_s (and lane_silent_s > 0)  ->  unconfirmed
```

with the detail `no longer backed: no lane frame for <x> s (lane camera or
lane node silent)` (markers in use: `no lane frame and no marker fit for
<x> s ...`), to which the unconfirmed branch appends its usual `not yet
backed by lane lines: 0 of 5 lane poses, sigma ...`. When frames came and
disagreed, the support rules win (their reason says more).

`evaluate` runs on every tracker call, and `course_localizer` calls
`odometry()` from its 10 Hz timer with the node's clock whether or not a
lane message arrives and whether or not the rover moves. So the rule acts
within one tick after the limit, while standing and with no lane message
at all, without a timer of its own. The node only passes times in: the
parameter `lane_silent_s` (2.0, 0 = off), forced to 0 without
`lane_pose_topic` (marker-only sessions and filter sessions without lane
poses are unchanged), and `markers_in_use` from `use_markers` (wording of
the reason only). The replay study `study_lane_start` uses the same code.

Rejected: a timer in the node (the rule would sit apart from the other
confirmation rules and outside the tests and replays that run the
tracker alone); a timeout on the lane node's status messages only (in
markers sessions there is no status).

### D2. What counts as a lane frame, and when

Every `lane_pose` call (accepted or refused by the gate, at the image
stamp) and every `lane_frame` call (a new frame in the lane node's status,
at reception on the node's clock) is a sign of life. A frame without a
pose is the camera seeing no line, not silence: the support rules and the
4 m rule handle that case. The times are recorded also while the position
is unknown (the camera is alive whatever the position); a confirmed
position always has a lane frame or a fit behind it, so a start without
any frame is never touched.

A lane pose's image stamp is older than its arrival by the lane node's
processing time, so for poses the silence counts from the image, slightly
on the safe side. In marker-free sessions the status of the same frame
arrives at reception time and dominates.

### D3. 2.0 s on the node's clock

The node's clock is the simulator's in the simulator, as for all of the
localizer's times; the lane frame times are on the same clock. 2.0 s is
1.3 times the largest gap measured (1.49 s) and 7 times the median; at
0.3 m/s it lets the rover drive 0.6 m on odometry alone before the guard
acts. A host suspend stops the simulator's clock with everything else; on
the real rover (wall clock) the first tick after a resume would end the
confirmation, which is right: the camera was off.

### D4. No widening; the way back

The support rules widen the covariance because the lines disagreed with
the estimate and the lane node's search window has to open again. Silence
says nothing against the estimate, so the covariance stays and the search
window stays as narrow as before. As after a prior, the confirmation has to
be earned again: `accepted_since_prior` is set to 0, and 5 accepted lane
poses (or a valid marker fit) confirm the position; frames without a pose
do not. An unconfirmed position after silence becomes unknown only by the
existing rules (a sigma beyond half the lane search window while driving
on odometry, or 20 s of arriving frames without an accepted pose). The
rule never touches an unconfirmed position.

### D5. Markers in use

A valid marker fit is backing that does not depend on the lane camera
(RTAB-Map's landmarks, about once a second while two or more are in its
map), so a fit inside the window keeps the position confirmed, and the
reason names both. After the rule has fired, the next valid fit replaces
the unconfirmed state and confirms it (the existing rule of
`add-marker-free-course-start`). With `use_markers` false, fits are
ignored as before and the reason names lane frames only.

### D6. Existing tests that the rule touches

Four existing tests stood or drove for more than 2 s with no lane frame
while confirmed; each now either does what a running lane camera does or
switches the rule off where it tests something else:

- `CoursePositionTracker.ConfirmedFallsBackAfterDrivingWithoutSupport`
  (the 4 m rule; 4.1 s of driving without any frame): sends a frame
  without a pose (too few points) at each step, the case the 4 m rule is
  for.
- `CoursePositionTracker.PoseFileDueOncePerStopWhileConfirmed` (ticks up
  to 2.1 s apart) and `PoseFileOnlyOnSolidGround` (a 2.5 s jump): rule off.
- `LocalizerLane.TestSettingIgnoresFitsAfterTheFirst` (2.6 s confirmed
  while the test setting ignores the later fits and no lane frame comes):
  rule off.

Checked both ways: with the rule disabled in `evaluate()`, the four new
tracker tests that expect it to fire and both new node tests fail (the
three tests that expect it not to fire pass either way); with the rule on
and the old test files, exactly these four tests fail.

## Tests

- `test_course_position_tracker` (+7): driving (confirmed at 1.9 s,
  unconfirmed at 2.1 s with the detail, no "widened", covariance equal to
  that of a twin with the rule off), standing (sigmas unchanged, still
  unconfirmed with the reason after 60 s, never unknown), frames without a
  pose are not silence (1.5 m driven), a marker fit at 1 Hz keeps it
  (markers in use; unconfirmed 2.1 s after the last fit, the reason naming
  both), lane poses confirm again (frames alone do not; the 5th accepted
  pose does), `lane_silent_s` 0 never fires in 60 s, an unconfirmed prior
  is left alone.
- `test_course_localizer_start` (+2): `ASilentLaneNodeTakesTheConfirmationBack`
  (place start, `use_markers` false; frames without a pose for 3 s keep
  it; after the last status the position is unconfirmed after more than
  2.0 s and at most 2.5 s (one status period 0.5 s), `state=not_initialised`,
  sigma across unchanged; 6 lane poses confirm again; restarted with
  `lane_silent_s:=0.0` it stays confirmed); `MarkerFitsBackThePositionWhileTheLaneNodeIsSilent`
  (labels every 0.5 s for 3 s keep it with 3 markers used; unconfirmed
  more than 2.0 s and at most 2.65 s after the last labels, reason naming
  both).

Counts before / after (all green; `colcon build --symlink-install
--packages-select course_map ackermann_nav2_bringup` and `colcon test
--packages-select course_map ackermann_nav2_bringup` in the container,
`ROS_DOMAIN_ID=76 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ROS_STATIC_PEERS=`): course_map 235 / 244 test cases (249 / 258 colcon
results), ackermann_nav2_bringup 41 / 41 (45 / 45).

## Simulator results

Laptop simulator, hall course, every check in a fresh session on domain 78
started by `scripts/start_sim_session.sh --course-markers off
--course-start place:start` (S4: `--course-markers on`, default start):
headless Gazebo, PX4 SITL RoverManual, reversible drive (the lane tree with
BackUp), Frenet lane controller. The lane node was stopped and resumed by
SIGSTOP / SIGCONT of `lane_marking_localizer` (by PID), as a stalled camera
or lane node. A probe recorded the localizer and lane node statuses, every
action's status, the NavigateToPose results, `/cmd_vel_nav` and Gazebo's
true pose (base_link). Times are simulated seconds unless marked wall; the
simulator ran at about 0.5 of real time standing and 0.16 to 0.35 while a
goal was driven (host busy). No host suspend in any session (journal
checked). Before each drive a 0.3 m/s, 1 s forward test; upright before
and after every motion. Records:
`/tmp/claude-1000/s/592490186476/scratchpad/step4b/runs/`.

**S1 lane node stopped while driving** (goal `bays` (-1.2168, 2.2, 180)
from the start; SIGSTOP 3 s (wall) after the first velocity command, as in
G2 of `add-lane-goal-rules`; twice, each in its own session):

| run | last frame before SIGSTOP | unconfirmed after SIGSTOP (after the last frame) | goal ended after the state change | result | path SIGSTOP to standstill (before / after the state change) | recoveries | confirmed again after SIGCONT |
|---|---|---|---|---|---|---|---|
| S1a | 0.06 s | 1.95 s (2.01 s) | 6 ms (48 ms wall) | ABORTED 91 | 0.66 m (0.60 / 0.06) | none | 1.24 s (4.8 s wall) |
| S1b | 0.17 s | 1.86 s (2.02 s) | 11 ms (49 ms wall) | ABORTED 91 | 0.62 m (0.56 / 0.05) | none | 1.03 s (3.8 s wall) |
| G2 (before this change) | 0.25 s | 10.01 s (10.26 s), sigma across rule | 30 ms (59 ms wall) | ABORTED 91 | 3.14 m (3.06 / 0.08) | none | 1.75 s (3.2 s wall) |

G2 is the record of `add-lane-goal-rules` analysed with the same script
(its design gives about 2.9 m to the state change). In both runs the
goal's `error_msg` was "course position unconfirmed: no
longer backed: no lane frame for 2.0 s (lane camera or lane node silent);
not yet backed by lane lines: 0 of 5 lane poses, sigma along 0.09 m,
across 0.009 m, yaw 0.26 deg" (rounded), `/cmd_vel_nav` went to zero with
the result, no BackUp, Wait or Spin goal ran, and bt_navigator logged the
guard's reason 7 to 10 ms (wall) after the localizer's log line. Pass
(limits: 2.5 s, 91 with the reason, 0.9 m, no BackUp, confirmed again).

**S2 lane node stopped while standing** (session of S1a, after it; rover
standing confirmed at course (-1.283, -2.202, -0.4 deg)): SIGSTOP 0.47 s
after the last lane frame; `unconfirmed` with the new reason 1.57 s after
the SIGSTOP (2.04 s after the last frame), sigmas unchanged (along 0.007 m,
across 0.002 m). After 3 s of simulated time the motion run (arm, then the
goal; sent 6.5 s after the SIGSTOP) sent `bays`: ABORTED 10 ms (wall) after
it started, 91 with the new reason; no velocity command, no recovery, the
true pose before and after identical. SIGCONT: confirmed again 1.16 s
later (4.5 s wall, 5 lane poses), and the same goal then drove 8.09 m and
SUCCEEDED (stop -4.5 cm along, +0.03 cm across, -0.5 deg). Pass.

**S3 no false alarms** (a session of its own; the goals of G3 in
`add-lane-goal-rules` without a fault: cross, east, bays, cross, bays, no
start error, no odometry drift): 5 of 5 SUCCEEDED. The position was
confirmed from 2.0 s after the start to the end of the record (203 s, 3384
statuses, none other than confirmed); the new reason appeared in no status
and in no log line. Lane frame gaps (first 30 s left out): 584, median
0.26 s, p99 0.76 s, largest 1.08 s. Stops along / across: cross -3.8 /
-0.1 cm, east -2.1 / -0.2, bays -5.3 / +0.1, cross (from bays) -4.1 / -0.1,
bays -5.9 / +0.2; lane deviation p95 per drive 1.4 to 2.1 cm, max 2.3 cm;
support share at least 0.90, 686 lane poses accepted and 2 refused by the
gate; no backward motion, tilt at most 0.05 deg. Pass; the stops are in
the range of G3 (1.6 to 5.4 cm short there, 2.1 to 5.9 cm here).

**S4 markers on** (`--course-markers on`, default start: the markers; the
localizer then gets lane poses but no lane status; S1 once). Confirmed by
a marker fit before the drive. SIGSTOP 0.20 s after the last lane frame,
SIGCONT 31.5 s later, after the goal had ended. The rule never fired:
RTAB-Map's labels kept coming while the lane node was stopped (25
messages, 2 to 8 landmarks each, median 1.20 s and at most 1.70 s apart),
each giving a valid fit inside the 2.0 s window, so the position stayed
`confirmed by a marker fit` throughout; the new reason appeared in no
status and in no log line. The goal `bays` SUCCEEDED with the lane node
stopped for all but the first 3 s of the drive: 8.95 m driven after the
SIGSTOP, stop -2.1 cm along / +0.5 cm across, -1.1 deg; lane deviation p95
1.7 cm, max 1.9 cm; position error against the truth while stopped at
most 2.0 cm along and 1.7 cm across; sigma across up to 0.070 m (the
0.08 m rule did not fire); no recovery. This is the designed behaviour
(D5): with markers in use a valid fit backs the position, and the drive
goes on with RTAB-Map's landmarks instead of the lines. The margin is
RTAB-Map's update interval, at most 1.70 s here against 2.0 s.

Summary against the pass conditions: S1 pass twice (1.86 and 1.95 s, 0.62
and 0.66 m, 91 with the new reason, no BackUp, confirmed again); S2 pass;
S3 pass (5 of 5, never left confirmed, the rule never fired); S4 as
designed (marker fits kept the confirmation, the goal succeeded).

## Open points

- In markers sessions the localizer has no lane status, so a frame
  without a pose (no line in view) is invisible there: more than 2 s with
  no line in view and no valid marker fit would also end the
  confirmation. Not seen: in G5 of `add-lane-goal-rules` (markers on, 8
  goals) lane poses never came more than 1.09 s apart, and in S4 the fits
  came at most 1.70 s apart; the second margin is small.
- With markers in use any valid fit counts as a sign of life, also one
  that the filter gives weight 0 because it disagrees with the fused
  position (G5 of `add-lane-goal-rules`: fits up to 0.40 m off for about a
  minute). In S4 the fits stayed within 8 cm of the fused position.
  Decided (2026-12-10, kept as built): this rule detects a silent sensor,
  not a wrong estimate. A refused fit does not back the estimate, which
  then runs on odometry alone; its sigmas grow while the rover drives
  until the sigma-across rule ends the confirmation. Standing, they do not
  grow, so a goal can still be accepted in that state; the drive then ends
  on the sigma rule.
- The scenario "Labels timeout with a position from a place" of
  `add-marker-free-course-start` (the position stays confirmed when the
  labels stop) holds while lane frames arrive; with the lane camera silent
  as well, the position now becomes unconfirmed 2 s after the last fit.
  Its node test (`LabelsTimeoutDropsOnlyAMarkerPosition`, part 1) sends no
  lane frame after the confirmation and checks the state at the labels
  timeout (1.0 to 1.5 s after the labels, status period 0.5 s), at
  least about 0.5 s before this rule would fire; not changed.
- A lane node that runs but cannot transform its frames (no TF at the
  image stamp) counts no frames, so the rule fires and the reason says
  "lane camera or lane node silent" in that case too.
- The real rover: the lane frame rate there is not known; the rule needs a
  frame at least every 2 s. Not run on hardware.
