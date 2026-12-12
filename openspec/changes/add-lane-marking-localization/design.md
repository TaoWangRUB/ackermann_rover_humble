## Context

The rover's course position is `course -> map` (course_localizer, from
RTAB-Map's marker landmarks), `map -> odom` (RTAB-Map) and `odom ->
ackermann/base_link` (T265 odometry; in the simulation the exact pose, offset
to start at zero). Nav2 follows a route in the course frame. With the markers
alone the position across the lane was off by 11 to 14 cm (95 %) while
driving in the simulation, in steps at RTAB-Map's updates.

Industry basis (checked for the brief): Autoware's YabLoc
(autoware_universe `localization/yabloc`) matches road markings seen by a
camera against the lane map and gives a pose with covariance to the EKF; it
is good sideways, poor along the lane, unstable at tight curves and
intersections. This design is that idea with a deterministic line fit
instead of a particle filter, because markers and RTAB-Map already give a
close first position. The filter's handling of repeated marker fits
(covariance intersection, Julier and Uhlmann 1997) and the estimate of the
global frame relative to odom (as robot_localization's map EKF publishes
map -> odom) are standard methods; that they fit this rover is my judgement,
not an industry claim.

Facts (simulation, hall course, 2026-12-09):

- Colour image 640x480 rgb8 about 8 Hz, fx = fy = 381.36; the floor is
  0.0385 m below base_link, the camera 0.2215 m above it. Paint: white and
  yellow 2 cm (yellow dashed 0.2/0.2 m), red stop lines 4 cm.
- Gazebo's camera_info has the principal point half a pixel off the ROS
  convention: with `pixel_offset_px` -0.5 the lane pose yaw error at rest
  went from 0.13 to 0.007 deg and the floor points' 95 % from 2.4 to 1.0 cm.
- RTAB-Map moves map -> odom by up to 0.7 deg and 10 cm per update while
  driving, although the simulated odometry is exact (they are RTAB-Map's own
  corrections); the landmarks move with it.
- RTAB-Map sends the same landmarks once per update (1 Hz).

## Goals / Non-Goals

Goals: the position across the lane from the lines whenever they are in
view, along the lane from markers and crossing lines; no worse than markers
alone where the lines say nothing; with lane markings off, exactly as before;
little work per frame (Jetson).

Non-goals: lane detection without a lane map, dash ends as along-lane
features, the real floor and light, Nav2 or controller changes.

## Decisions

### D1. A C++ node in course_map

`lane_marking_localizer` (component `course_map::LaneMarkingLocalizer` and
executable). In: image and camera_info (parameters), TF, the semantic map
(transient local). Out: `/lane_marking/pose` (PoseWithCovarianceStamped,
frame course), `/lane_marking/points` (PointCloud2 in base_link, fields x, y,
z, paint, matched, used; only with subscribers), `/lane_marking/status`
(latched, `key=value`). At most 5 frames/s by image stamp; time per frame
measured after the TF lookup and logged every 30 s (median, max; detection
and matching apart).

### D2. Detection

HSV classes (OpenCV 8-bit): white S <= 30 and V >= 120, yellow H 15..35, S
>= 90, V >= 90, red H <= 8 or >= 172, S >= 90, V >= 70; top-hat (31 px) on V
>= 20. Image rows from the floor's first row (range limit 2.2 m). Changes
from the brief, with the numbers that led to them:

- Thinning by floor cells of single pixels put points 1.1 to 1.8 cm off the
  line centre (cell borders cut lines). Now pixel runs along rows and down
  columns that cross their line (at most 6 cm on the floor), centres
  weighted by the top-hat value, then 3 cm floor-cell centroids: rendered
  frames median 0.2 to 0.3 mm.
- 17 % of the floor points were marker plates seen below the horizon (0.4 to
  1.0 m off any line): points whose top-view sight line crosses a marker
  plate, object or wall of the semantic map, or that lie within 5 cm of one
  (wall foot), are left out.
- White S <= 50 (brief) let the trailing edges of far yellow dashes through
  (RGB 120, 112, 97: S 49, V 120): 5.8 % of the points more than 5 cm off a
  white line, 832 of 1002 beside yellow lines. White paint blended with the
  floor keeps S <= 12: S <= 30 brought it to 0.7 %.
- Each ray meets the floor at z = -base_height_m in base_link (plumb_bob
  undistortion; a floor table per pixel built once, 7 ms). Point covariance
  from a 1 px error.

### D3. Line fit

Start: TF course -> base_link at the image stamp. Each point is matched to
the nearest map segment of its paint within 0.12 m; the residual is the
distance to that segment's infinite line. Gauss-Newton over (x, y, yaw) with
Huber weights (k = 2 sigma), at most 5 rounds, weak prior (0.5 m, 10 deg).
Covariance = H^-1 times max(1, chi2/dof). Valid: at least 20 inlier points
(within 3 sigma), 30 % of the points on a line, inlier RMS <= 2.5 cm,
correction <= 0.15 m and 6 deg. Change from the brief: the RMS and the point
count are over inliers (an outlier test failed with RMS 3.7 cm over all).

Where only lines across the lane are in view (junction mouths) the position
across is unobservable and the covariance says so (0.2 to 0.5 m in the sim);
on arcs, rotation about the arc centre is nearly unobservable and the fit's
yaw and along error are coupled (see Risks).

### D4. Fusion in course_localizer (changed from the brief)

The brief's filter on course -> map (marker fit as H = I update each
RTAB-Map update, lane pose h(T) = T * map -> base_link) failed in the sim:

- Every /labels message (1 Hz, the same landmarks) was an independent update
  with R = (5 cm, 1 deg): P fell to the fits' level (yaw sigma about 0.5 deg)
  and the gate rejected 362 of 648 lane poses at rest (m2 25 to 35); the
  fused pose was the fit to the millimetre, 1.72 deg and 1.4 cm off, while
  the lane pose was 0.07 deg and 1.4 mm off.
- Every map -> odom correction (up to 9.6 cm and 0.7 deg per update) moved
  the rover on the course and the lines' innovation lay outside the gate; a
  jump of 11 cm in J1 took 6 s to decay.

As built:

- State T = course -> odom (x, y, yaw), P. Start at the first valid marker
  fit (z = fit * map -> odom, P = R).
- Marker fit: z = fit * map -> odom (the map -> odom RTAB-Map sends after
  the labels, at least `marker_tf_delay_s` 0.1 s later), covariance
  intersection with R = (5 cm, 5 cm, 1 deg): w in [0, 1] for the smallest
  det P', P' = (w P^-1 + (1 - w) R^-1)^-1. A repeated fit never brings P
  below R; with nothing but fits P stays at R and a new fit is taken whole.
- Lane pose: z = base_link in course at the image stamp, h(T) = T * odom ->
  base_link at that stamp (TF), H with the lever arm of T's yaw; Kalman
  update (Joseph form) if the Mahalanobis distance is within chi2(3, 99 %) =
  11.345.
- Process noise: per metre driven (odometry distance) at the rover: along
  its heading 0.02 m/sqrt(m), across 0.01 m/sqrt(m), heading 0.3
  deg/sqrt(m), the heading term turning T about the rover (a heading error
  of the odometry turns the path where the rover is, not at the odom
  origin); per time 0.003 m/sqrt(s) and 0.05 deg/sqrt(s). The per-metre
  values are sized for a poor VIO (2 % scale, 0.3 deg/m, D7); the T265's
  real drift is not measured.
- course -> map = T * (map -> odom)^-1, sent with every map -> odom RTAB-Map
  sends, with its stamp (the 10 Hz timer with stamps 0.2 s ahead left 0.1 s
  of 6 to 9 cm error after each map -> odom jump); with lane poses off, the
  timer as before.
- Status while on, before `detail`: `lane=on;lane_accepted;lane_rejected;
  lane_m2;lane_innov_along_m;lane_innov_across_m;lane_innov_yaw_deg;
  marker_fit_weight;fused_minus_fit_x_m;fused_minus_fit_y_m;
  fused_minus_fit_yaw_deg`. Off: no lane keys, no TF listener, no extra
  subscription.

### D5. Launch

`lane_markings` (default true) in robot_bringup's `_course_setup`: with a
course that has lines, the node runs on RTAB-Map's colour camera topics and
course_localizer gets `lane_pose_topic`. `pixel_offset_px` -0.5 in the
simulation, 0 on the rover. `start_sim_session.sh --lane-markings`.

### D6. Marker survey error (test setting)

`course_marker_survey_error:=<sigma_m>[,<seed>]`: course_localizer gets every
known marker shifted by its own normal error (fixed by the seed) while the
world keeps the true markers.

### D7. Simulated odometry drift (test setting)

`sim_odom_drift:=<scale>,<yaw_deg_per_m>` in `odom_tf_relay` (the simulated
T265 relay): each step of the exact pose is driven again with its length
times the scale and its heading change plus yaw_deg_per_m times its length
(`odom_drift.hpp`). TF odom -> base_link, `/t265/odom_base` and so PX4's
vision odometry get the same drift, as on the rover. Also
`course_markers_first_only` (course_localizer
`test_ignore_marker_fits_after_first`): only the first marker fit counts.

## Measurements

See tasks.md (V0 to V5, V3 (c), the run without later marker fits) and the
session notes.

## Risks / Trade-offs

- Arcs: the lines of concentric arcs do not fix rotation about the arc
  centre. On the east arc the lane poses had yaw +0.6 deg and along -2.6 cm
  (own yaw sigma 0.6 deg); the rendered test frame there gives +0.35 deg and
  +1.3 cm independent of the start pose. The filter takes this bias in
  (fused yaw +0.5 deg, along -2.2 cm at the end of the arc); straights take
  it out again.
- Junction mouths: only lines across the lane, across unobservable (handled
  by the covariance).
- Along the lane the lines only help where paint crosses the lane or curves
  within the 2.2 m view (junction corners, stop lines, bay lines). On the
  hall course that is almost everywhere: with only the first marker fit and
  drift (D7) along stayed within -3.0 to +2.2 cm after the first 0.6 m. A
  long straight with only lane lines and dashes (dash ends are not used)
  would let along grow with the odometry, and later marker fits are then
  what holds it.
- The filter starts only at a valid marker fit; a start fit just over its
  RMS limit leaves the course position unknown (seen once with survey
  error).
- The simulated odometry is exact: without D7 the filter's results are better
  than they will be on the rover.
- Not tried on the rover: real paint, light, motion blur, the T265's drift,
  CPU on the Jetson.
