## ADDED Requirements

### Requirement: Course start without markers in the bringup
With a course, the top-level bringup SHALL offer `course_start` (`markers` default, `place:<name>`, `pose:<x>,<y>,<yaw_deg>`, `remembered`, `auto`), `course_markers` (`true` default; `false`: RTAB-Map gets no marker parameters, so no tag landmarks, and `course_localizer` ignores landmarks), `course_pose_file` (empty = off; with `remembered` or `auto` `~/.ros/course_map/<course>.pose.yaml`), `course_start_sigma` (`<xy_m>,<yaw_deg>`) and the test setting `course_start_error` (`<along_m>,<across_m>,<yaw_deg>`). Only a marker-free start SHALL give the lane node the covariance topic and `course_localizer` the lane status topic. `scripts/start_sim_session.sh` SHALL pass `--course-start`, `--course-markers on|off`, `--course-pose-file`, `--start-pose-error` and the diagnosis setting `--lane-frame-dump` (`lane_frame_dump`), and with a start other than the markers SHALL report the position and source from `/course_localizer/status` instead of saying that two markers were seen. With none of them given the bringup SHALL be as before. A marker-free start with lane markings off SHALL be logged as a position that can never be confirmed.

#### Scenario: Defaults
- **WHEN** none of the arguments is given
- **THEN** RTAB-Map SHALL get the generated marker parameters, `course_localizer` SHALL start from the markers and the lane node SHALL only track

#### Scenario: Markers off from a place
- **WHEN** `course_start:=place:goal_cross course_markers:=false`
- **THEN** RTAB-Map SHALL get the empty marker parameters and `course_localizer` SHALL get `use_markers` false, `start_mode` place and the place's pose in the course frame

#### Scenario: Start script with markers off
- **WHEN** `start_sim_session.sh --course-markers off --course-start place:start` brings the session up
- **THEN** its log SHALL say whether the course position is confirmed by the lane lines, from the start and not yet confirmed, or unknown, with the source, and SHALL NOT say that two markers were seen

#### Scenario: Marker-free without lane markings
- **WHEN** `course_markers:=false lane_markings:=false`
- **THEN** the launch log SHALL say that the position can never be confirmed
