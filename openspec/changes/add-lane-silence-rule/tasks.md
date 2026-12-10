# Lane silence rule: task tracker

## 1. Rule
- [x] 1.1 `course_position_tracker`: times of the newest lane frame (`lane_pose`, `lane_frame`) and marker fit (`marker_fit`), kept also while the position is unknown; in `evaluate()` a confirmed position without either for more than `lane_silent_s` becomes unconfirmed with the reason, no widening; `TrackerOptions::lane_silent_s` (2.0) and `markers_in_use` (wording); header comment.
- [x] 1.2 `course_localizer`: parameter `lane_silent_s` (2.0, node clock, 0 = off), applied only with `lane_pose_topic` set; `markers_in_use` from `use_markers`; one log line at start; header comment.

## 2. Tests
- [x] 2.1 Tracker: driving (1.9 s confirmed, 2.1 s unconfirmed with the detail, covariance unchanged), standing, frames without a pose are not silence, a marker fit inside the window, lane poses confirm again, rule off, an unconfirmed position untouched.
- [x] 2.2 Node: a silent lane node takes the confirmation back within `lane_silent_s` plus one status period and lane poses confirm again, `lane_silent_s:=0.0`; marker fits back the position while the lane node is silent.
- [x] 2.3 Four existing tests adapted (D6); colcon test of `course_map` and `ackermann_nav2_bringup` green (counts in design.md).

## 3. Simulator
- [x] 3.1 S1 lane node stopped while driving (twice), S2 while standing, S3 the G3 goals of `add-lane-goal-rules` without a fault, S4 markers on: results in design.md.
