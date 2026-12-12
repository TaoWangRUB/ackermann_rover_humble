## ADDED Requirements

### Requirement: Lane markings follow the course
With a course that has painted lines and `lane_markings:=true` (the default), the top-level bringup SHALL start `lane_marking_localizer` on the colour camera RTAB-Map uses (simulation `/<camera>/image`, hardware `<camera>/color/image_raw`) and give `course_localizer` its pose topic. With `lane_markings:=false`, or a course without lines, it SHALL start no lane node and give `course_localizer` the same parameters as before. `scripts/start_sim_session.sh` SHALL pass `--lane-markings true|false`.

#### Scenario: Lane markings off
- **WHEN** `course:=hall lane_markings:=false`
- **THEN** no `lane_marking_localizer` SHALL run and the course_localizer status SHALL have no lane keys

### Requirement: Test settings for lane localisation in the simulation
The top-level bringup SHALL offer, all off by default and named as test settings: `course_marker_survey_error` (`<sigma_m>[,<seed>]`, the localizer's marker positions shifted), `course_markers_first_only` (only the first marker fit counts) and `sim_odom_drift` (`<scale>,<yaw_deg_per_m>`, the simulated odometry drifts). `scripts/start_sim_session.sh` SHALL pass them as `--marker-survey-error`, `--markers-first-only` and `--sim-odom-drift`.

#### Scenario: Defaults
- **WHEN** none of the settings is given
- **THEN** the markers, the marker fits and the simulated odometry SHALL be as without the settings
