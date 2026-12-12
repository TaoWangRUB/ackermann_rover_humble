## Why

Since `add-lane-goal-rules` Nav2 refuses a lane goal and halts a lane
drive as soon as the course position is no longer `confirmed`, within
milliseconds of the state change. The state itself changed late when the
lane camera or the lane node fell silent: in that change's check G2 (the
lane node stopped by SIGSTOP 3 s into a drive) `course_localizer` kept the
position `confirmed` while the rover drove about 2.9 m (10 s simulated) on
odometry alone, and dropped it only because a turn rotated the along sigma
into across past 0.08 m. On a straight, the 4 m rule would have let it drive
4 m. The other rules of `course_position_tracker` all count lane frames
(support share, refused streak, frames since the prior); a lane node that
sends nothing is invisible to them. A silent camera or lane node is a
sensor fault, not a stretch without lines, and has to end the confirmation
within seconds, also while the rover stands, so that the next lane goal is
refused with the reason.

## What Changes

- **Lane camera silence ends the confirmation.** `course_localizer` (filter
  mode with lane poses on) gets the parameter `lane_silent_s` (2.0 s on the
  node's clock, simulated time in the simulator; 0 switches the rule off).
  A confirmed position with no lane frame (a lane pose handed to the
  tracker, or a new frame in the lane node's status) and, with markers in
  use, no valid marker fit for more than `lane_silent_s` becomes
  `unconfirmed` with the detail `no longer backed: no lane frame for <x> s
  (lane camera or lane node silent)` (with markers in use: `no lane frame
  and no marker fit for <x> s ...`). The covariance is not widened: the
  estimate is not contradicted, only no longer backed.
- The rule sits in `course_position_tracker` next to the other
  confirmation rules and is checked on every tracker call, the 10 Hz
  odometry tick included, so it acts while no lane message arrives and
  while the rover stands. The node only passes the times in.
- Nothing else changes: an unconfirmed position is confirmed again only by
  the existing rules (5 accepted lane poses, or a valid marker fit); the
  status format is the same, and the Nav2 guard of `add-lane-goal-rules`
  passes the new detail on as the goal's `error_msg` with code 91.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `course-localization`: a silent lane camera or lane node ends the
  confirmation.

## Impact

- Code: `src/course_map` only (`course_position_tracker.{hpp,cpp}`,
  `course_localizer.cpp`, tests). No launch file sets the parameter; the
  node's default applies. `ackermann_nav2_bringup` is unchanged.
- Four existing tests stood or drove for more than 2 s with no lane frame
  while confirmed; they now send frames without a pose, or switch the rule
  off where the test is about something else (design.md, D6).
- Lane frames must reach the localizer at least every 2 s. In the
  simulator they come 0.26 to 0.29 s apart (median), the largest gap
  measured 1.5 s. A slower lane node, for example on an overloaded
  computer, ends the confirmation; on the real rover nothing changes unless
  it is launched with a course and lane poses.
- The marker-free start study (`study_lane_start`, built with the tests,
  not run by them) uses the tracker's default options and so the rule;
  its replays send one lane frame per recorded frame.
