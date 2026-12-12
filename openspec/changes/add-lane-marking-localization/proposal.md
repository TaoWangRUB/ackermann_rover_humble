## Why

With a lane course the rover follows a route along the lane centres
(`add-lane-route-following`), but how well it stays in its lane depends on how
well it knows where it is on the course. That came from the markers alone
(`course -> map` from RTAB-Map's landmarks) plus RTAB-Map's `map -> odom`. In
the simulation the position across the lane was off by up to 12 to 16 cm
while driving (95 %: 11 to 14 cm), in steps at RTAB-Map's updates, and the
rover deviated from the lane centre by up to 25 cm. The painted lines the
camera already sees fix the position across the lane to millimetres.

## What Changes

- **`lane_marking_localizer`** (new, C++ in `course_map`, component and
  executable): painted lines in the colour image (HSV classes, top-hat on
  brightness, pixel runs across each line), on the floor up to 2.2 m ahead,
  hidden floor left out, fitted to the semantic map's lines of the same
  paint; publishes the rover's pose in the course frame with its covariance,
  the floor points and a status with the time per frame. At most 5 frames/s.
- **`course_localizer` with lane poses** (`lane_pose_topic`, empty = off as
  before): a filter on course -> odom from the first marker fit, later marker
  fits (covariance intersection), odometry (process noise per metre driven,
  at the rover) and the lane poses (gated Kalman update); course -> map is
  sent with each RTAB-Map map -> odom. More status keys while on.
- **Launch**: `lane_markings` (default true) starts the node with a course
  that has lines; `start_sim_session.sh --lane-markings`.
- **Test settings** (all off by default): marker survey error
  (`course_marker_survey_error`), only the first marker fit
  (`course_markers_first_only`), simulated odometry drift (`sim_odom_drift`,
  in `odom_tf_relay`); script options for each.

## Capabilities

### Modified Capabilities
- `course-localization`: lane marking detection and fit; the filter; test settings.
- `robot-bringup`: lane markings follow the course; test settings.
- `realsense-camera`: simulated odometry drift in `odom_tf_relay` (test setting).

## Impact

- Code: `src/course_map` (`lane_marking.{hpp,cpp}`, `course_map_filter.{hpp,cpp}`,
  `lane_marking_localizer.cpp`, `course_localizer.cpp`, `generate.py`, CMake,
  package.xml, tests); `src/realsense_camera_bringup` (`odom_drift.hpp`,
  `odom_tf_relay.cpp`, test); `src/robot_bringup` (launch);
  `scripts/start_sim_session.sh`.
- New dependency of `course_map`: OpenCV (core, imgproc), sensor_msgs, tf2_msgs.
- Real rover: not tried. The camera topics and `pixel_offset_px` 0 are set for
  it; the lines on a real floor, its light and the T265's drift are not
  measured. Without a course nothing changes.
