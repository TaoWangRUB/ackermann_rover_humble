## Context

RTAB-Map runs as live SLAM: TF `map -> odom -> ackermann/base_link`, and
`map` starts where the rover stood at start. A course map (lanes later) is
fixed to the hall in its own frame `course`. This change produces
`course -> map` from fiducial markers at known course positions, first in
simulation.

Facts this design rests on (simulation unless marked):

- The dev image has RTAB-Map 0.22.1 with OpenCV 4.6 aruco. No AprilTag or
  aruco ROS detector package.
- RTAB-Map's `RGBD/MarkerDetection` registers a landmark (id `-marker id`,
  so marker ids must be > 0) at its first sighting, also when the rover
  stands still. Detection costs 5 to 8 ms per update inside RTAB-Map
  (`TimingMem/Markers_detection/ms`, one update per second).
- RTAB-Map's `Marker/Priors` take effect only after a second graph node sees
  a marker, reject everything when marker orientations disagree, and shift
  RTAB-Map's own `map` frame. Marker orientation from a small image is
  unreliable (23 to 81 degrees of disagreement beyond about 1.5 m).
- CPU on the Jetson Xavier is tight: no second image subscription.

## Goals / Non-Goals

Goals: the rover knows its pose on the course without being placed on a mark;
"position unknown" is explicit and nothing publishes `course -> map` before a
valid fit; with no course the stack is exactly as before.

Non-goals: lanes and routes, using the course pose in Nav2, the real hall
(printed markers, their measured positions), changing RTAB-Map's map frame.

## Decisions

### D1. A package of its own: `course_map`

The course is a capability that will grow (lanes, routes), used by
navigation and by the simulation alike; it is neither SLAM configuration
(`rtabmap_bringup`) nor orchestration (`robot_bringup`). The package follows
the repo layout: `config/courses/`, `include/`, `src/` (C++ component),
`scripts/`, `test/`, plus a Python module `course_map` (course file and
generator) installed with `ament_python_install_package`, so the bring-up
launch file can import it.

### D2. Course file, format 1

```yaml
format: 1
name: demo
frame_id: course
sim:
  world_pose: {x: -1.0, y: 0.5, yaw_deg: 30.0}   # course frame in the Gazebo world
markers:
  dictionary: DICT_APRILTAG_36h11   # OpenCV aruco name
  size_m: 0.20                      # side of the black square
  max_range_m: 2.0                  # optional; default 10 x size_m (D4)
  list:
    - {id: 1, x: 1.424, y: -0.533, z: 0.25, facing_deg: 150.0}
```

x, y, z: centre of the printed face in the course frame (z above the floor);
`facing_deg`: yaw of the face's outward normal; faces are vertical. One
dictionary and one size per course, because RTAB-Map has one
`Marker/Dictionary` and one `Marker/Length`. Ids are checked against the
dictionary (1 .. n-1). Unknown keys are refused; `lanes` is reserved and
refused in format 1, so a file written for a later format is not half read.
Format 2 (change `add-course-lane-world`) keeps all of this and adds the
road layout (`roads`, `junctions`, `parking`, `places`, `style`,
`sim.hall`, `sim.start`); format 1 files load as before.

### D3. Generator

`course_map.generate` writes, from the course file, into a temporary
directory at launch:

| File | Contents | Needs |
|---|---|---|
| `rtabmap_markers.yaml` | `RGBD/MarkerDetection`, `Marker/Dictionary`, `Marker/Length`, `Marker/MaxRange`, `Marker/CornerRefinementMethod`, `Marker/VarianceOrientationIgnored` | YAML only |
| `course_localizer.yaml` | course name and frame, `marker_ids`, `marker_x`, `marker_y` | YAML only |
| `course_world.sdf` (sim) | the base world (world name kept) plus one static model per marker | OpenCV, to draw the pattern |

OpenCV is imported inside the world function only; a test generates the
settings with `cv2` blocked. A marker model is a white plate with one 1 mm
black box per black cell (no texture), the black face at the course position.
The localiser gets the marker positions as parameters generated from the same
file, so there is one parser of the format.

### D4. Detection settings, chosen by measurement

Range trial (`sim_odom_origin:=world`, so `map` = world): rover standing at
(-3.0, 0.3), seven markers facing the camera at 1.0 to 4.0 m (two rows, no
occlusion except 4.0 m, which the warehouse cone hides), landmark position
at first sighting against the true position, 2D error. Then eight headings
on the spot and a full turn at two other places (28 graph nodes) for false
landmarks. One run per combination.

See "Measurements" below for the table. Findings:

- Both dictionaries detect the same markers at the same distances (the
  outer black square is the same). Detection reached 3.5 m (15 px for
  0.15 m) in every case; the limit is the position error, not detection.
- `Marker/CornerRefinementMethod` 1 (subpixel, used in the first trial) pulls
  the corners of small markers outward: from 2 m on the markers came out 11
  to 69 cm too close. OpenCV on the same frame shows the same (subpixel:
  -17 to -55 cm from 2 m on for 0.20 m; none: +1 to +2 cm up to 2 m), so it
  is the corner estimate in the image, not RTAB-Map. With no refinement (0)
  the error stays at 1 to 2 cm up to 2.0 m for 0.20 m markers and up to
  1.5 m for 0.15 m, then rises to 5 to 19 cm. Without refinement the corners
  come from the outer black square only, so 4x4 and 36h11 give the same
  numbers.
- AprilTag refinement (3) on 36h11 0.20 m: 0.2 to 1.7 cm up to 3.0 m (3.7 cm
  at 2.0 m), no detection at 3.5 m, but about 50 ms per update for marker
  detection against about 5 ms: too much for the Jetson at 1 Hz for now.
- No false landmark in nine runs (15 to 28 graph nodes each, three places,
  all headings). The first trial saw one with DICT_4X4_50 (id 17). With
  range and error equal, 36h11's much larger Hamming distance decides.

Chosen: `DICT_APRILTAG_36h11`, 0.20 m, `Marker/MaxRange` 2.0 m (default
10 x size: the measured good range of both sizes), and
`Marker/CornerRefinementMethod` 0.

Landmarks in RTAB-Map's graph: `Optimizer/LandmarksIgnored` stays at
RTAB-Map's default (false), `Marker/VarianceOrientationIgnored` true keeps
the landmark constraints to position only (marker orientation from a small
image is unreliable, see above). A marker seen again then acts as a loop
closure for RTAB-Map's own map ("Landmark observed again"), which is wanted
on the rover; RTAB-Map's map is still never moved onto the course frame (no
`Marker/Priors`).

A first version set `Optimizer/LandmarksIgnored` true, to keep `map -> odom`
identical with and without a course. That breaks the localiser after a loop
closure. Source (0.22.1): with landmarks ignored, `Rtabmap::optimizeGraph`
asks `Memory::getMetricConstraints` for the graph without landmarks, and
`Rtabmap::process` replaces its optimised poses with that result on every
re-optimisation (loop closure or proximity link, "Update map correction",
`_optimizedPoses = poses`). A landmark comes back only when a new node sees
it, from that one observation. Measured (`loop_closure` case: markers 1 and
2 in view, turn in place in 30 degree steps, back to the markers, hold 15 s):

| | setting true (first version) | default (landmarks in the graph) |
|---|---|---|
| first re-optimisation | proximity link at node 33, after one full turn | proximity link at node 29 (also seeing landmark 2), after one full turn |
| landmarks on `/labels` after it | none in the same update; marker 2 for 2 s from a single new node, then none | 1 and 2 in every message |
| localiser | not initialised in the same update ("known markers seen: 0, need 2") and for the rest of the run (RTAB-Map adds no node while the rover stands) | initialised throughout (11 landmark closures besides the visual ones) |
| pose at the end against Gazebo | none | 13.7 mm, 0.48 deg |
| `map -> odom` before / after | (0, 0, 0) / (0.00 mm, -0.02 mm, 0.00 deg) | (0, 0, 0) / (0.01 mm, 0.08 mm, 0.00 deg) |

So the landmarks in the graph moved `map -> odom` by less than 0.1 mm over
the loop closure. The simulated odometry is perfect, so there is little for
any loop closure to correct; on the rover the correction will be larger and
is wanted. The course pose after the closure (13.7 mm, 0.48 deg) is less
accurate than standing (6.5 mm, 0.05 deg; 13.7 mm, 0.49 deg again in the
final matrix run), most likely because RTAB-Map now
optimises the landmark positions from all the nodes that saw them, at
several headings and distances (an inference, not measured separately); it
is inside the 5 cm and 3 degree budget.

### D5. Input: RTAB-Map's `/labels`

While someone subscribes to `/labels` (`visualization_msgs/MarkerArray`),
RTAB-Map adds one TEXT marker per landmark (`ns` "landmarks", `id` = landmark
id = -marker id, position in `map`) to it every update
(`CoreWrapper::publishStats`). `/landmarks` (`PoseArray`) carries the same
poses without ids. Cost: the same message also carries one "ids" marker per
graph node, so its size grows with the map (see Measurements); `/mapGraph`
grows faster (poses plus links with 6x6 information matrices). If the size
on a large map matters on the Jetson, the node can subscribe to `/labels`
only when the number of poses on `/landmarks` changes (open question).

### D6. The fit

2D rigid fit (x, y, yaw) of the known course positions to the landmark
positions, positions only:

1. Every pair of known markers whose course distance is at least
   `min_baseline_m` proposes a transform; the markers within
   `inlier_threshold_m` of it are refitted by least squares (2D Kabsch).
2. While such a set fails the RMS check, its worst marker is dropped and the
   rest refitted, so a marker a few centimetres off does not sink accurate
   ones.
3. Ranking: a set that passes the checks before one that does not, then more
   markers, then lower RMS. A wrong id or a false detection is left out.
   Markers with a common bias that agree with each other can still win by
   number; `Marker/MaxRange` keeps such markers out in the first place (seen
   in the range trial without a range limit: the far pair 5, 6 won, 10 cm and
   6.7 degrees off, before step 2 existed).
4. Valid only with at least `min_markers` agreeing markers, their baseline at
   least `min_baseline_m` and RMS at most `max_rms_m`.

| Parameter | Default | Reason |
|---|---|---|
| `min_markers` | 2 | one position leaves the yaw open; two fix x, y, yaw with one distance as a check |
| `min_baseline_m` | 0.5 | yaw error is about (e1 + e2) / baseline: 2 cm / 0.5 m = 2.3 deg, inside 3 deg |
| `max_rms_m` | 0.03 | markers inside the range were within about 2 cm; above 3 cm the pose would leave the 5 cm budget |
| `inlier_threshold_m` | 0.10 | several times the expected error, well below the marker spacing |
| `labels_timeout_s` | 10 | ten missed RTAB-Map updates: the position is unknown rather than old |

Every update is evaluated on its own, so the state follows the landmarks
RTAB-Map has now: after a reset the landmarks are gone and the state is not
initialised again.

### D7. Outputs

- TF `course -> map` on `/tf` (not `/tf_static`, which cannot be withdrawn)
  at 10 Hz while initialised, stamped 0.2 s ahead so lookups at the newest
  sensor stamps do not fail (as AMCL's `transform_tolerance`). Not published
  at all before the first valid fit.
- `/course_localizer/status`, `std_msgs/String`, RELIABLE + TRANSIENT_LOCAL,
  depth 1, on change and every 2 s, in the `key=value;...` form of
  `/px4_modes/drive_mode_status` (rover_monitor already parses that form):

      state=initialised;markers_used=2;ids=1,2;seen=1,2;unknown=;rejected=;
      rms_m=0.002;max_error_m=0.002;baseline_m=0.90;x=0.248;y=-0.377;
      yaw_deg=-29.95;detail=fit valid

  `state` is `initialised` or `not_initialised`; `markers_used`/`ids` are
  empty while not initialised; `seen` = known ids RTAB-Map has; `unknown` =
  landmark ids not in the course; `detail` says why not (e.g. "known markers
  seen: 1, need 2").

### D8. Launch

`robot_bringup.launch.py course:=<name|file>`. An `OpaqueFunction` runs
first: without a course it only sets the "off" values (the empty RTAB-Map
stub, sim odometry as before) and imports nothing. With a course it
generates the files, replaces the one world file in `gazebo_args` by the
generated world (base world = that file, or the warehouse), passes the
marker settings to `rtabmap_slam.launch.py` in the new `marker_params_file`
slot (after the Jetson profile, before `extra_rtabmap_params_file`, so
per-run overrides still win) and starts `course_localizer`.

### D9. Simulation odometry from zero

Found: in simulation `/t265/odom` comes from Gazebo's OdometryPublisher with
`child_frame_id` = `ackermann/base_link` (`robot_base_frame` = parent of the
T265). For an input whose child frame already is the base frame,
`odom_tf_relay` takes its pass-through branch (`if (sensor_frame ==
base_frame_)`: copy, set `frame_id`, publish, return) before the origin latch,
which only the sensor-frame path reaches. So the installed build (current:
built 2026-11-20 after the last source change, with the "Origin latched"
string) logs nothing and the sim odometry starts at the world pose. The real
T265 has `child_frame_id` = its pose frame, takes the sensor-frame path and
is latched.

Change: `odom_tf_relay` gets `latch_origin_for_base_frame_input` (default
false: unchanged). `robot_bringup` sets it for the sim relay from
`sim_odom_origin`: `start`, `world`, or `auto` (default) = start with a
course, world without.

When set, the pass-through branch takes away the plane only, as the real
T265 starts: its frame is gravity-aligned, only its origin in the plane and
its heading are arbitrary. The origin is translation (x0, y0, 0) and
rotation Rz(yaw0) of the first sample, applied as the inverse:
p' = Rz(-yaw0) (p - (x0, y0, 0)), q' = qz(-yaw0) q (`planar_origin.hpp`,
unit tests). z, roll and pitch pass through (a rotation about the vertical
keeps the frame gravity-aligned), the twist (child frame) is unchanged, the
pose covariance turns with the frame. The sensor-frame path (the real T265:
mount offset plus full 6-DoF origin) is byte-for-byte as before.

Measured (`odom_origin` case, spawn at (-0.6, 0.3), z 0.1):

| | first sample | `odom -> base_link` at rest |
|---|---|---|
| latch off (as before the change) | (pass-through) | z 0.0385 m, roll 0.00, pitch 0.00 deg (= Gazebo) |
| first version: full 6-DoF latch of the first sample | z 0.092 m (rover still dropping), roll 0.00, pitch 0.00 deg | z -0.053 m for the whole run, roll 0.00, pitch 0.00 deg |
| plane-only latch | z 0.092 m, roll 0.00, pitch 0.00 deg | z 0.0385 m, roll 0.00, pitch 0.00 deg (= Gazebo), x, y, yaw 0 |

The drop in Gazebo is vertical, so the full latch baked in a height offset
but no measurable tilt; a tilted first sample would have tilted `odom` as
well (unit test). The spawn takes no yaw yet, so the start yaw was checked
with a second relay started on the live Gazebo odometry after a `set_pose` to
40 deg: first output (0, 0, z 0.0385 m, yaw 0); after 0.3 m straight ahead
and a turn by 30 deg (0.300 m, 0.000 m, 30.00 deg), z, roll and pitch as
Gazebo's, all within 0.01 mm and 0.0001 deg. A start yaw at the spawn itself
is covered by this and the unit tests only.

Known limit: PX4 SITL. Measured 2026-12-09 16:40 by the driving session
(PX4 SITL + Nav2 in the hall, `course:=hall`, so `auto` = `start`): PX4's
own gz_bridge feeds Gazebo's model odometry
(`/model/ackermann/odometry_with_covariance`, world pose) into
`vehicle_visual_odometry`, and the repo's VO bridge feeds `/t265/odom_base`
into the same topic. With `start` the two differ by the spawn pose (there
(0.091, -3.854) and 20 deg): EKF `pos_test_ratio` 1.63, 73 position resets,
preflight "horizontal position unstable", arming blocked. With `world` both
agree, which is why arming in simulation worked before the course feature.
The real rover has only the VO bridge.

Resolved 2026-12-09 (the user's decision): PX4 in simulation now gets its
odometry from the VO bridge alone, as on the rover. Both OdometryPublisher
plugins of the rover model (`ackermann_rover.urdf`,
`realsense/_t265_sensors.urdf.xacro`) publish their odometry with covariance
under a name of their own (`odom_covariance_topic`), so nothing publishes on
the topic PX4's gz_bridge reads; PX4 itself is unchanged. The `auto` rule is
unchanged and `start` now works with PX4 SITL. Measured in the hall session
(`course:=hall`, `auto` = `start`, odometry starting at (0, 0, 0)): no
publisher on `/model/ackermann/odometry_with_covariance`, one instance of
`vehicle_visual_odometry`, `pos_test_ratio` 0.0002, no preflight failure,
READY; armed, 0.336 m straight ahead at 0.2 m/s for 2 s, and a Nav2 goal in
`course` reached (11.9 s, 0 recoveries, never backwards), as before.

PX4's position reset counter still climbs while disarmed, one reset per
EKF origin message: rover_monitor re-sends the origin every 2.5 s while
disarmed because SITL sends no command acknowledgement (the PX4 tree's
`dds_topics.yaml` has `/fmu/out/vehicle_command_ack` disabled). Counted
12/12, 20/20 and 10/10 resets against origin messages in three windows, and
no reset during the 60 s the rover was armed (no origin messages then). Not
changed here.

### D10. Check

`scripts/check_course_sim.sh` (host) runs `course_sim_check.py` in the
container on ROS domain 77, localhost discovery, no static peers, its own
gz partition, a throwaway database: two markers, no marker, one then two
(and an RTAB-Map reset), feature off against a reference taken before the
change, `map -> odom` with and without the course on the same world and
timeline, a loop closure (turn in place until RTAB-Map closes a loop or adds
a proximity link, back to the markers and hold), and the sim odometry origin
(launched relay, and a second relay at a start yaw of 40 deg). Moves are
`set_pose` calls (no PX4 SITL, so the rover cannot drive); truth is `gz model
-p`. `--rtabmap-param NAME=VALUE` runs the cases with an RTAB-Map setting
changed (A/B trials), `--labels-growth N` continues the loop closure case
until the map has N nodes (size of `/labels`, CPU).

## Measurements

Simulation, laptop, 2026-12-09. Gazebo's camera 640x480, hfov 1.396 rad.

### Range trial (D4)

2D landmark position error at first sighting (cm), by distance from the
camera. 4.0 m: hidden behind the warehouse cone in all runs, not measured.

| Dictionary | Size | Refinement | 1.0 m | 1.5 m | 2.0 m | 2.5 m | 3.0 m | 3.5 m |
|---|---|---|---|---|---|---|---|---|
| APRILTAG_36h11 | 0.20 | 1 subpixel | 0.9 | 0.6 | 18.9 | 37.3 | 35.2 | 53.7 |
| APRILTAG_36h11 | 0.15 | 1 subpixel | 0.2 | 1.5 | 15.1 | 25.2 | 26.1 | 28.2 |
| ARUCO_4X4_50 | 0.20 | 1 subpixel | 0.3 | 0.6 | 11.0 | 2.0 | 66.8 | 68.9 |
| ARUCO_4X4_50 | 0.15 | 1 subpixel | 0.2 | 1.9 | 16.2 | 44.7 | 38.9 | 41.7 |
| APRILTAG_36h11 | 0.20 | 0 none | 1.3 | 2.1 | 1.5 | 11.8 | 14.3 | 13.1 |
| APRILTAG_36h11 | 0.15 | 0 none | 1.5 | 0.6 | 4.8 | 6.1 | 19.0 | 10.3 |
| ARUCO_4X4_50 | 0.20 | 0 none | 2.0 | 2.2 | 1.5 | 10.3 | 14.8 | 13.6 |
| ARUCO_4X4_50 | 0.15 | 0 none | 1.5 | 0.6 | 4.8 | 6.1 | 19.0 | 10.3 |
| APRILTAG_36h11 | 0.20 | 3 AprilTag | 0.5 | 0.4 | 3.7 | 1.6 | 0.2 | not detected |

- Width of the black square: 0.20 m: 87, 56, 38, 30, 24, 21 px; 0.15 m: 66,
  43, 28, 23, 18, 15 px at 1.0 .. 3.5 m.
- Detected: ids 1 to 6 (up to 3.5 m) in every run except refinement 3 (up to
  3.0 m). False landmarks: none in nine runs (15 to 28 graph nodes each).
- Error is mostly along the line of sight: refinement 1 too close, 0 too far.
- Marker detection time inside RTAB-Map (`TimingMem/Markers_detection/ms`):
  about 5 ms (refinement 0), 7.5 ms (1), 50 ms (3) per update.
- One run per row; the subpixel rows varied between two runs of the same
  setting (36h11 0.20 m at 1.5 m: 5.0 and 0.6 cm), the no-refinement rows
  match OpenCV's PnP on the same frame within 1 cm.

### Acceptance (`scripts/check_course_sim.sh`, demo course)

Measured with the demo course in the warehouse world and markers with a
1-cell white margin (0.25 m plates). The check now runs on the hall course
with 2-cell margins (0.30 m plates); its numbers are in
`add-course-lane-world/design.md`.

| Point | Measured |
|---|---|
Final settings (landmarks in RTAB-Map's graph, plane-only sim odometry
origin), all seven cases PASS in one run:

| Point | Measured |
|---|---|
| Two markers at about 1.1 m, standing | initialised at RTAB-Map's first update (0.0 s later); base_link in course 6.5 mm and 0.05 deg from Gazebo's pose; after a 25 deg turn 7.8 mm, 0.10 deg; RMS 3 mm; no `course` TF before |
| No marker in view | not initialised for 20 s after the first update; no `course` transform on `/tf` |
| One marker, then the second | not initialised with marker 3 only; initialised 1.5 s after the turn to marker 4; 6.5 mm, 0.16 deg |
| RTAB-Map reset | not initialised again (only marker 4 seen again); no `course` TF afterwards |
| Loop closure | first re-optimisation (proximity link) after one full turn; in all 2 proximity links, 7 loop closures and 13 updates with a landmark closure: initialised throughout, landmarks 1 and 2 in every `/labels`; at the end 13.7 mm, 0.49 deg; `map -> odom` moved by 0.02 mm |
| Feature off | node list and all RTAB-Map parameters equal to a run taken before the change (`database_path` excepted, a throwaway path in both); `odom -> base_link` z 0.0385 m as Gazebo (world origin as before) |
| `map -> odom` with and without the course | standing (0, 0, 0) in both; after the turn 0.64 mm and 0.0008 deg apart (budget 2 cm and 0.5 deg) |
| Sim odometry origin | at rest z 0.0385 m, roll and pitch 0.00 deg as Gazebo, x, y, yaw 0; start yaw 40 deg: exact (D9) |
| CPU, node on wall time (as on the rover) | 0.17 % of one core (0.24 % in an earlier run; 0.35 % at 200 graph nodes) |
| CPU, launched node on sim time | 5.3 %; an idle twin on sim time with no input took 4.5 %: Gazebo's `/clock` at 760 to 830 Hz, not the node's work |
| Input | `/labels` only (plus `/clock`, `/parameter_events`); 0.8 to 0.9 Hz; 1384 B with 3 graph nodes and 2 landmarks; 224 B more per graph node (below) |

The first version (`Optimizer/LandmarksIgnored` true, full 6-DoF sim origin)
passed the first five cases the same way (standing 6.5 mm, 0.05 deg, `map ->
odom` identical with and without the course) and failed the loop closure
(D4).

### `/labels` against the map size (`loop_closure --labels-growth 200`)

Turning in place in 30 degree steps at the two-marker spot, landmarks in the
graph, two landmarks throughout, localiser initialised throughout.

| Graph nodes | 15 | 50 | 100 | 200 |
|---|---|---|---|---|
| One `/labels` message | 4,072 B | 11,912 B | 23,112 B | 45,512 B |

224 B per graph node (one TEXT marker in `ns` "ids" each). CPU over 20 s at
201 to 210 nodes, still turning: rtabmap 73.6 % of one core (RTAB-Map's
update took about 0.9 s, so `/labels` came at 0.49 Hz); the localiser on
wall time 0.35 %, the launched one on sim time 4.7 % (an idle twin with no
input 4.1 %, the `/clock` cost). The same run with
`Optimizer/LandmarksIgnored` true (`--rtabmap-param`): rtabmap 68.2 %, the
localiser on wall time 0.23 %, `/labels` the same 224 B per node (45,048 B
at 200 nodes, without the two landmark markers). One run each, so the 5
points between 73.6 % and 68.2 % may be noise. Turning on one spot puts
every node in RTAB-Map's proximity search, a worst case for rtabmap.

That run also repeated the failure of the first version: not initialised
in the update of the first proximity link, and no landmark on `/labels` at
50, 100 and 200 nodes (each node that saw a marker again was followed by
another re-optimisation).

## Risks / Trade-offs

- Sim only. The rendered markers are ideal; printed markers, light and
  motion blur on the D435i will shorten the usable range. `max_range_m`
  is per course for that reason.
- `/labels` grows with the map: 224 B per graph node (D5, Measurements); at
  200 nodes 45.5 KB per message.
- The fit trusts RTAB-Map's landmark positions; after loop closures they
  move with the map, and so does `course -> map` (it is re-fitted every
  update).
- With the landmarks in RTAB-Map's graph, a biased marker estimate also
  pulls RTAB-Map's own map. `Marker/MaxRange` (inside the measured good
  range) and position-only constraints keep that small; the 0.5 m minimum
  baseline and the residual check still guard the course fit.

## Open Questions

- Should `sim_odom_origin` default to `start` for every simulation run? It
  is the realistic setting, but scripts that send goals in world
  coordinates with a spawn away from the origin would change, and with PX4
  SITL `start` blocks arming today (D9, known limit): sessions with PX4 SITL
  use `world` until PX4 in simulation takes its odometry from the VO bridge
  alone. Open decision.
- `/labels` only on demand (D5) once maps get large on the Jetson? It grows
  by 224 B per graph node (45.5 KB at 200 nodes, about 1 Hz).
- The course pose after loop closures (13.7 mm, 0.49 deg in the sim) is less
  accurate than standing; on the rover, with real odometry drift and printed
  markers, this needs measuring.
- Status as `std_msgs/String` (repo precedent) or
  `diagnostic_msgs/DiagnosticStatus`?
