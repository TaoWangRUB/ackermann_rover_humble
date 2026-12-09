## ADDED Requirements

### Requirement: Lane marking detection and line fit
A node `lane_marking_localizer` (C++, component `course_map::LaneMarkingLocalizer` and executable) SHALL detect the painted lines in the colour image (at most `max_rate_hz`, default 5 frames/s by image stamp), place them on the floor (`base_height_m` below the base frame, at most `range_m`, default 2.2 m ahead), leave out floor points hidden by marker plates, objects or walls of the semantic map, and fit the rover's pose in the course frame to the lines of the semantic map of the same paint (start: TF course -> base frame at the image stamp; point-to-line residuals, gate 0.12 m, Huber weights, at most 5 Gauss-Newton rounds, weak prior). It SHALL publish the pose with its covariance only for a valid fit (enough points on lines, inlier RMS, correction within 0.15 m and 6 deg), the floor points (base frame, paint, matched and used flags) only while someone subscribes, and a latched `key=value` status with the reason of an invalid fit and the time per frame.

#### Scenario: Lines straight ahead
- **WHEN** the camera sees the two edge lines and the centre line of a straight lane and the start pose is 7 cm and 1 deg off
- **THEN** the fit SHALL put the rover within 1 cm across the lane and 0.5 deg in yaw and SHALL report a large uncertainty along the lane

#### Scenario: Only lines across the lane in view
- **WHEN** the only lines in view cross the lane (a junction mouth)
- **THEN** the published covariance SHALL show the position across the lane as unknown (standard deviation of decimetres), so that a filter does not take it

#### Scenario: Invalid fit
- **WHEN** fewer than `min_points` points lie on a line, or the correction is larger than its limit
- **THEN** no pose SHALL be published and the status SHALL say why

### Requirement: Course position from markers, odometry and lines
With `lane_pose_topic` set, `course_localizer` SHALL estimate course -> odom with a filter: it SHALL start at the first valid marker fit, take later marker fits (composed with map -> odom) by covariance intersection so that a repeated fit does not count as new information, grow its uncertainty with the distance driven at the rover's position and a little with time, and take every lane pose (Kalman update, composed with odom -> base frame at the pose's stamp) whose Mahalanobis distance is within the chi-square gate (3 dof, 99 %). It SHALL send course -> map as that estimate composed with each map -> odom RTAB-Map sends, with that map -> odom's stamp. With `lane_pose_topic` empty (the default) the node, its TF and its status SHALL be exactly as without lane poses.

#### Scenario: Lines off, as before
- **WHEN** `lane_pose_topic` is empty
- **THEN** course -> map SHALL be the marker fit and the status SHALL have no lane keys

#### Scenario: RTAB-Map corrects map -> odom
- **WHEN** map -> odom jumps by 10 cm and 1 deg while the rover stands and the lines still see it where it is
- **THEN** the rover's pose in the course frame (course -> map -> odom -> base) SHALL not move by more than 2 mm

#### Scenario: Repeated marker fits do not outvote the lines
- **WHEN** RTAB-Map repeats a marker fit 3 cm and 1.7 deg off once a second and the lines see the true pose four times a second
- **THEN** no lane pose SHALL be rejected and the estimate SHALL converge to the lines within 1 cm and 0.2 deg

#### Scenario: Lane pose far off
- **WHEN** a lane pose is 0.5 m across the lane from the estimate with a standard deviation of 5 mm
- **THEN** it SHALL be rejected and counted in the status (`lane_rejected`), and course -> map SHALL not change

### Requirement: Test settings for the course position
`course_localizer` SHALL offer the test setting `test_ignore_marker_fits_after_first` (default false): with lane poses, only the first valid marker fit counts and later fits, valid or not, do not change the estimate or the initialised state. The generator SHALL offer shifted marker positions (`<sigma_m>[,<seed>]`, normal error per axis, fixed by the seed) for the localizer while the world keeps the true markers.

#### Scenario: Later fits ignored
- **WHEN** the setting is on and a fit 10 cm off or an empty landmark list arrives after the first fit
- **THEN** course -> map SHALL not change and the state SHALL stay initialised; the status SHALL carry `test_markers_after_first=ignored`
