## ADDED Requirements

### Requirement: Course position states
With its filter running (lane poses on, `start_mode` other than `markers`, or `use_markers` false), `course_localizer` SHALL keep the position in one of three states and report it in the status as `position=unknown|unconfirmed|confirmed`, with `source=markers|place|pose|remembered|initial_pose` and the rover's `sigma_along_m`, `sigma_across_m`, `sigma_yaw_deg`. `state=initialised` SHALL be sent if and only if the position is confirmed. `course -> map` SHALL be sent while the position is not unknown. A prior SHALL make the position unconfirmed; at least `confirm_min_lane_poses` (5) accepted lane poses since the prior, none of the last 5 lane outcomes ambiguous, sigma across <= 0.03 m, sigma yaw <= 1.5 deg and at least `support_min_share` (0.5) of the last `support_window` (20) counted lane frames giving an accepted lane pose, or a valid marker fit, SHALL confirm it. A lane frame SHALL count once: a lane pose when the tracker handles it (accepted when the gate accepts it, refused otherwise, whatever its points), a frame without a pose (from the lane node's cumulative `frames` and `published` counters) as refused when it had at least `support_min_points` (40) points, a frame the node cannot tell apart in a status covering several frames as a frame only; the order in which a frame's pose and its status arrive SHALL NOT change the count. Without `lane_status_topic` lane poses SHALL make no support entries. A valid marker fit SHALL replace the state unless the position is confirmed. A confirmed position SHALL become unconfirmed when sigma across exceeds 0.08 m, after 4.0 m of driving without an accepted lane pose or marker fit (driven distance counted only when the odometry moved more than 1 cm), or when a full window of such frames has an accepted share below `support_min_share` or the last `support_streak` (5) such frames all gave no accepted lane pose; on the two support rules the state covariance SHALL be widened once by the start sigmas (`start_sigma_xy_m` along and across, `start_sigma_yaw_deg`, rover frame) and the next lane pose SHALL count as a new view. An unconfirmed position SHALL become unknown when a sigma exceeds half the largest lane search window, 20 s after the prior with lane frames arriving and no lane pose accepted, or after 20 s of such frames with the accepted share below `support_min_share`. The covariance SHALL grow with time (`process_sigma_xy_m_per_sqrt_s`, `process_sigma_yaw_deg_per_sqrt_s`) only while the odometry moves: once the odometry has stood within 5 mm and 0.3 deg of its anchor for 2 s, the time term SHALL add nothing until the odometry leaves that anchor, and the first tick after that SHALL add the time of one tick, not that of the stop; the per-metre terms SHALL be unchanged.

#### Scenario: Place start backed by the lines
- **WHEN** the node starts with `start_mode` place and no markers and five lane poses where the rover is arrive
- **THEN** the status SHALL go from `position=unconfirmed;...;state=not_initialised` to `position=confirmed` with `state=initialised`, and course -> map SHALL put the rover at the place meanwhile

#### Scenario: A wrong remembered pose and a marker fit
- **WHEN** the position is unconfirmed from a remembered pose 4 m off and a valid marker fit arrives
- **THEN** the position SHALL be confirmed at the marker fit with `source=markers`

#### Scenario: Lines that stop agreeing
- **WHEN** the position is confirmed and 20 lane frames with enough points arrive of which fewer than half give an accepted lane pose
- **THEN** the position SHALL become unconfirmed and the detail SHALL say how many of the last frames agreed

#### Scenario: Status before pose
- **WHEN** the lane node's status of each frame arrives before that frame's lane pose for 30 frames, every pose accepted, the rover standing
- **THEN** the support share SHALL be `1.00/20` and the pose file SHALL be written at that stop

#### Scenario: A wrong state that refuses the good fits
- **WHEN** the position is confirmed and the last 5 lane frames with enough points gave no accepted lane pose while the share of the last 20 is still above half
- **THEN** the position SHALL become unconfirmed, the detail SHALL say so and that the covariance was widened, and 5 accepted lane poses SHALL confirm it again

#### Scenario: The same view again
- **WHEN** the rover stands still and the lane node sends lane poses of the same view (odometry within `same_view_xy_m` 0.02 m and `same_view_yaw_deg` 1 deg of the last lane pose fused as a new view)
- **THEN** they SHALL count as accepted lane poses, the rover's covariance SHALL NOT go below that of one such pose, and the estimate SHALL NOT move in a direction where it is already more precise than the pose

#### Scenario: Standing for hours
- **WHEN** the position is confirmed and the rover and its odometry stand for 3 h, with lines in view that carry nothing along or with no line in view
- **THEN** the rover's sigmas SHALL stay those of 2 s after the stop, the position SHALL stay confirmed, and a streak of refused lane frames after that SHALL make it unconfirmed, not unknown

#### Scenario: Lines that do not agree
- **WHEN** lane frames arrive for longer than `confirm_timeout_s` after the prior and none gives an accepted lane pose
- **THEN** the position SHALL become unknown, course -> map and the pose SHALL no longer be sent, and the detail SHALL say that the given position does not agree with the lines in view

### Requirement: Start modes and the initial pose
`course_localizer` SHALL take its first position from `start_mode`: `markers` (default; with lane poses off and markers in use the node SHALL behave exactly as before), `place` and `pose` (`start_pose` [x, y, yaw_deg]), `remembered` (the pose file), `auto` (remembered if the file is valid, else markers if in use, else unknown). A prior SHALL have the sigmas `start_sigma_xy_m` (0.10) and `start_sigma_yaw_deg` (10) and SHALL enter the filter through the lever arm from the rover to the odometry origin (state = prior * q^-1, covariance H^-1 Sigma H^-T) once odom -> base is in TF. A PoseWithCovarianceStamped in the course frame on `initial_pose_topic` SHALL set a new prior at any time while the filter runs (all-zero covariance: the default sigmas). `use_markers` false SHALL ignore the landmarks completely; with markers in use only a position from the markers SHALL be dropped by an invalid fit or the labels timeout. The test setting `test_start_error` [along_m, across_m, yaw_deg] SHALL be added to the start prior and shown in the status.

#### Scenario: Labels timeout with a position from a place
- **WHEN** the position came from a place, the lines confirmed it, a marker fit was mixed in and the labels stop
- **THEN** the position SHALL stay confirmed; with a position from the markers (including a place start that a marker fit replaced before it was confirmed) it SHALL become unknown as before

#### Scenario: Initial pose
- **WHEN** an initial pose with an all-zero covariance arrives while the position is unknown
- **THEN** the position SHALL be unconfirmed with `source=initial_pose`, sigma along 0.100 m and sigma yaw 10.00 deg

### Requirement: Remembered course position
With `pose_file` set, `course_localizer` SHALL write the confirmed position (course name, hash of its semantic map, x, y, yaw_deg, the three sigmas, wall time, format) atomically once per stop of 2 s and at shutdown; with `lane_status_topic` set, only when since the stop at least `pose_file_min_lane_frames` (5) counted lane frames gave an accepted lane pose and none counted as refused. The file SHALL be removed once the odometry is more than `remembered_min_sigma_xy_m` or `remembered_min_sigma_yaw_deg` from the odometry at the write; a file present at start SHALL be tied to the first odometry in the same way. `remembered` and `auto` SHALL use the file only when it parses and course name and hash match, with sigmas of at least `remembered_min_sigma_xy_m` (0.05) and `remembered_min_sigma_yaw_deg` (3).

#### Scenario: Restart where it stood
- **WHEN** the node stood confirmed for 2 s with a pose file and is started again with `start_mode` remembered
- **THEN** the position SHALL be unconfirmed at the written pose with `source=remembered` and sigmas of at least 5 cm and 3 deg

#### Scenario: Remembered start after a long stop
- **WHEN** the rover stood confirmed with a pose file for longer than the time noise would need to take sigma along beyond 0.25 m, and the node is then stopped and started again with `start_mode` remembered
- **THEN** the file SHALL hold the sigmas of the stop and the lines in view SHALL confirm the position

#### Scenario: A refused lane frame at the stop
- **WHEN** the rover stands confirmed and one lane frame with enough points since the stop gave no accepted lane pose
- **THEN** no pose file SHALL be written for that stop

#### Scenario: The rover leaves the place of the file
- **WHEN** the pose file was written at a stop (or was present at start) and the odometry then moves 0.2 m
- **THEN** the file SHALL be removed, and a node started next with `start_mode` remembered SHALL be unknown with "no remembered pose" in the detail

#### Scenario: File of another course
- **WHEN** the file's course name or lane map hash differs
- **THEN** the file SHALL not be used and the detail SHALL say why

### Requirement: Lane search as wide as the uncertainty
`lane_marking_localizer` SHALL read the stack's covariance from `course_pose_topic`. With no such message within `course_pose_timeout_s`, or sigma xy <= `acquire_sigma_xy_m` (0.02) and sigma yaw <= `acquire_sigma_yaw_deg` (1), it SHALL run the single fit as before. Otherwise it SHALL search a window of +-2.5 sigma (at most `acquire_max_xy_m` 0.5 and `acquire_max_yaw_deg` 25) with a coarse grid score, refine the best maxima, and publish a pose only for a unique solution with at least 60 % of the points and 40 points on lines: another solution about as good (matched fraction within 0.10) more than 0.10 m across or 3 deg away that is not on the same ridge SHALL give no pose and `acquire=ambiguous`; a second solution on the same ridge SHALL widen the covariance. In both cases the covariance SHALL be widened along its weakest direction to the second moment of the cost profile there (weights exp(-delta cost / (2 s)), s the factor the fit put on its own covariance) when that exceeds the fit's variance by 20 %. Both branches SHALL use only points up to `fit_max_x_m` (2.3 m) ahead of base_link. The reported covariance SHALL come from the fit's information without the m points that contribute most to its weakest direction (m = max(`fit_support_min_points` 3, `fit_support_share` 0.03 x matched points), chosen twice: again after the weakest direction without them is recomputed); the pose SHALL be unchanged by this. The status SHALL carry `mode`, `candidates`, `refined`, `best_fraction`, `second_fraction` and `acquire`.

#### Scenario: Small uncertainty
- **WHEN** the covariance is within the tracking thresholds or no pose message arrives
- **THEN** the pose SHALL be identical to the single fit on the points within `fit_max_x_m`, and so SHALL the covariance where the cost profile is the quadratic the fit describes and the weakest direction rests on more than m points

#### Scenario: One far point carries along
- **WHEN** the lines in view fix across and yaw and a single far point on an oblique segment is all that fixes along
- **THEN** the reported sigma along SHALL be at the weak prior's level (0.5 m) and the pose SHALL be the fit's

#### Scenario: A second minimum close by
- **WHEN** the map has a second line of the same paint 1 cm beyond the one the rover sees and gives the along position
- **THEN** the covariance along SHALL be widened to cover both

#### Scenario: Two places that look the same
- **WHEN** the window holds two equally good places 0.3 m apart across
- **THEN** no pose SHALL be published and the status SHALL say `acquire=ambiguous`

#### Scenario: Wide prior
- **WHEN** the prior is 0.17 m, 0.11 m and 7 deg off and the lines in view fix the pose
- **THEN** the published pose SHALL be within 1 cm and 0.3 deg of the truth
