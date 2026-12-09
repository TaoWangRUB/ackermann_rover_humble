# Lane marking localisation: task tracker

Branch: `task/motion-control-tuning`. Simulation only (hall course, PX4 SITL,
RTAB-Map live). Drive set: start -> `goal_cross` -> `goal_east` -> `goal_bays`
(three Nav2 goals, about 19 m driven). Position error = TF course -> base_link
against Gazebo's true pose while moving (speed >= 0.05 m/s), split across /
along the lane; lane deviation = true pose against the lane centre.

## 1. Node and fit
- [x] 1.1 `lane_marking.{hpp,cpp}`: camera model, floor table, detection (HSV, top-hat, pixel runs, floor cells), occlusion by the semantic map, line map, Gauss-Newton fit with covariance and validity.
- [x] 1.2 `lane_marking_localizer` component and executable (pose, points, status, timing).
- [x] 1.3 gtests `test_lane_marking` (14): ray and floor, points on the rendered hall within 1 cm of the paint up to 2 m, bright floor patches, straight / crossing lines / curve / only-crossing-lines fits, outliers, invalid fits, occlusion.

## 2. Fusion
- [x] 2.1 `course_map_filter.{hpp,cpp}`: course -> odom, covariance intersection for marker fits, gated lane update, process noise per metre at the rover; gtests `test_course_map_filter` (7).
- [x] 2.2 `course_localizer`: `lane_pose_topic`, course -> map with every map -> odom, status keys, test setting `test_ignore_marker_fits_after_first`; gtests `test_course_localizer_lane` (4, the real node): off as before (exact status), lines pull across, gate, map -> odom jump, later fits ignored.

## 3. Launch and test settings
- [x] 3.1 `lane_markings` (default true), `course_marker_survey_error`, `course_markers_first_only`, `sim_odom_drift`; `start_sim_session.sh` options.
- [x] 3.2 `odom_tf_relay` `sim_odom_drift` (`odom_drift.hpp`), gtest `test_odom_drift` (3); survey error pytest (1).

## 4. Measurements
- [x] 4.1 V0 gtests, V1 points, V2 lane poses, V3 (a) normal, (b) survey error, (c) odometry drift, V4 CPU, V5 off as before.
- [x] 4.2 Normal set with the filter on and the lane node stopped (filter without lines).
- [x] 4.3 Sets with only the first marker fit (`course_markers_first_only`), without and with drift.

## 5. Results

Simulation, 2026-12-09. Each set is a fresh session (RTAB-Map starts empty),
so sets differ by what RTAB-Map builds in that session; compare with care.
Position error p95 / max over moving samples, the three drives pooled.

V0: course_map 164 gtests and pytests pass (138 before + 26 new:
lane_marking 14, course_map_filter 7, course_localizer_lane 4, survey error
1); realsense_camera_bringup 21 (18 + 3 odom_drift). Met.

V1 (normal set, lane on): 38560 used points, median 1.8 mm, 95 % 1.99 cm
from the line centre; 0.7 % more than 5 cm off. Median met; 95 % met (3.5 cm).

V2 (normal set): 238 lane poses, across 95 % 0.82 cm, max 2.97 cm, none over
5 cm; yaw 95 % 0.80 deg, max 1.73 deg. Across met (2 cm), none over 5 cm
met; yaw 95 % met (1 deg). The poses over 1 deg are on the east arc (see
design, Risks).

V3 (a) normal set, three columns (filter without lines = lane node stopped
by PID, filter on):

| | today (lane markings off) | filter without lines | filter with lines |
|---|---|---|---|
| across p95 / max | 14.24 / 18.48 cm | 15.52 / 21.9 cm | 0.41 / 1.25 cm |
| along p95 / max | 17.17 / 19.12 cm | 25.24 / 26.4 cm | 1.94 / 4.23 cm |
| yaw p95 / max | 3.52 / 4.23 deg | 4.37 / 4.41 deg | 0.49 / 0.69 deg |
| lane deviation p95, pooled | 0.286 m | 0.304 m | 0.151 m |
| lane deviation p95 per drive (cross / east / bays) | 0.088 / 0.133 / 0.314 | 0.095 / 0.144 / 0.333 | 0.110 / 0.151 / 0.159 |

Without lines the filter is the marker fit (marker_fit_weight 1.0: P never
falls below R, a new fit is taken whole); its worse numbers are that
session's poorer fit (markers 19, 20 rejected, yaw -2.49 deg). Across not
larger with lines: met. Lane deviation not worse by more than 1 cm: met
pooled and for bays; NOT met per drive for cross (+2.2 cm) and east (+1.8
cm), where the position error is millimetres and the deviation is the
controller's (not tuned, as the brief says).

V3 (b) marker survey error sigma 0.03 m (seed 8): lane on across p95 0.38,
max 1.28 cm, along p95 2.73, max 5.86 cm, lane deviation pooled 0.149 m
(normal on 0.151); lane off across p95 10.16, max 12.73 cm, lane deviation
0.225 m. Met (across <= 3 cm, lane deviation within 2 cm). A first try with
the same seed never started: the start fit had RMS 0.030 m, just over the
0.030 m limit, so no course position and the drives aborted without moving
(the filter needs one valid marker fit to start).

V3 (c) simulated odometry drift 1.02 and 0.3 deg/m (D7; odometry 0.20 m and
2.7 deg off after 8.9 m, 4.9 deg after 16.5 m): lane off across p95 11.13,
max 11.74 cm, along p95 9.97, max 10.20 cm, yaw p95 1.68 deg, lane deviation
pooled 0.189 m; lane on across p95 0.40, max 0.82 cm, along p95 2.24, max
5.36 cm, yaw p95 0.72 deg, lane deviation 0.120 m. With lanes off RTAB-Map
takes the drift into map -> odom, so off is not worse than without drift.
Process noise chosen: per metre at the rover along 0.02 m/sqrt(m), across
0.01 m/sqrt(m), yaw 0.3 deg/sqrt(m); per time 0.003 m/sqrt(s), 0.05
deg/sqrt(s).

Only the first marker fit (`course_markers_first_only`, lane on; the first
fit starts the filter, later fits are ignored):

| | no drift | drift 1.02, 0.3 deg/m |
|---|---|---|
| drives | 3 of 3 succeeded | 3 of 3 succeeded |
| across p95 / max | 0.32 / 0.77 cm | 0.53 / 1.49 cm |
| along p95 / max | 2.00 / 6.36 cm | 2.13 / 5.40 cm |
| yaw p95 / max | 0.54 / 0.68 deg | 0.65 / 0.94 deg |
| lane deviation p95, pooled | 0.119 m | 0.152 m |
| odometry error (relay log) | none | 0.17 m, 4.2 deg after 13.9 m |

Along over the 18.8 m: in both runs the error is over 3 cm only in the first
0.4 to 0.5 m (the start fit's error, +6.4 / +5.4 cm), until J1's corner arc
comes within the 2.2 m view; from there the J1 corners, stop line and the
cross road's lines (bottom straight), the J2 corners and stop line (cross
road) and the bay lines P and A (top straight) hold it within -1.8 to +2.2
cm (all moving samples after 0.6 m, outside the arcs). Not corrected: the
east arc, where along goes to -2.5 cm (no drift) and -3.0 cm (drift) with
yaw +0.4 to +0.8 deg (concentric arcs), until J1 corner_b after the arc
brings it back to 0. The position was not lost. This
course has paint across the lane in view almost everywhere; a long straight
with only lane lines would let along grow with the odometry.


V4 (normal set, lane on, Gazebo and the whole stack on the laptop): lane
node 8.2 % of one core over 90 s while driving; per frame median 1.4 to 3.8
ms per 30 s window, max 9.23 ms (detection 1.3 to 3.1 ms, matching 0.12 to
0.40 ms), 136 to 188 points per frame. Not measured on the Jetson.

V5 (`lane_markings:=false`): no lane node or topic; course_localizer
subscribes only /clock, /labels, /parameter_events (no TF listener); status
keys as before (no lane keys); course -> map is the marker fit. Met; gtest
OffIsTheMarkerFitAsBefore checks the exact status.

Spike check (course -> map with every map -> odom): across max 1.25 cm in
the normal set, was 8.66 cm when course -> map followed on a 10 Hz timer.

Arc bias: on the east arc the lane poses have yaw +0.6 deg and along -2.6
cm (own yaw sigma 0.6 deg); the fused pose reaches yaw +0.5 to +0.7 deg and
along -2 cm there, and the straight after the arc takes it out.
