## Why

The rover knows where it is on the course only after RTAB-Map has seen
two markers (`course -> map` from the marker fit). Without markers in view,
or on a course without markers, the position stays unknown, although the
painted lines the camera sees fix it to millimetres across the lane once a
rough position is known (`add-lane-marking-localization`). An operator
with no system knowledge should switch the rover on where it was switched
off, or put it on a named place, and have it find its position from the
lines.

## What Changes

- **Three position states** in `course_localizer`: `unknown` (nothing
  sent), `unconfirmed` (a position from a prior; `course -> map` is sent),
  `confirmed` (backed by lane lines or a marker fit). `state=initialised`
  only while confirmed; new status keys `position`, `source`,
  `sigma_along_m`, `sigma_across_m`, `sigma_yaw_deg`.
- **Start modes** (`start_mode`): `markers` (default, as before), `place`,
  `pose`, `remembered` (pose file), `auto`; an operator or a scenario
  runner can hand over a position at any time on
  `/course_localizer/initial_pose`; `use_markers` false runs without
  markers. Test setting `test_start_error`.
- **Prior into the filter** through the lever arm (state = prior * q^-1,
  covariance H^-1 Sigma H^-T); a ROS-free `CoursePositionTracker` owns the
  filter and the rules; `course_localizer` publishes the rover's pose with
  its covariance on `/course_localizer/pose` (10 Hz while known).
- **Search as wide as the uncertainty** in `lane_marking_localizer`
  (`lane_acquire.{hpp,cpp}`): tracking (today's single fit) for a small
  covariance, otherwise acquisition: coarse grid score over +-2.5 sigma on a
  distance field, refinement of the maxima, clustering, uniqueness (ridge
  test), cost profile along the weakest direction; new status keys.
- **Remembered pose file** (`pose_file`): written atomically when confirmed
  and standing still, and at shutdown; read with course name and lane map
  hash checks; sigmas at least 5 cm / 3 deg.
- **Launch and script**: `course_start`, `course_markers`,
  `course_pose_file`, `course_start_sigma`, `course_start_error`;
  `start_sim_session.sh --course-start --course-markers --course-pose-file
  --start-pose-error`. Defaults keep today's behaviour.

## Impact

- Affected specs: `course-localization` (added requirements),
  `robot-bringup` (added requirement).
- Affected code: `src/course_map` (`course_localizer.cpp`,
  `lane_marking_localizer.cpp`, `course_map_filter.*`, `lane_marking.*`,
  new `course_position_tracker.*`, `course_pose_file.*`,
  `lane_acquire.*`, tests and the study tool), `robot_bringup.launch.py`,
  `scripts/start_sim_session.sh`.
- With lane poses on, the marker start now runs through the tracker too
  (same rules; `course -> map` starts at the fused fit, at most
  `marker_tf_delay_s` after the labels, and the status has the new keys).
