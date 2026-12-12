# Design: course lane world

## Context

`add-course-localization` gave the course a file (format 1, markers), a
generator and a localiser (`course -> map` from RTAB-Map's marker landmarks).
This change adds the road layout to the same file and builds a simulated hall
from it whose floor carries the painted lanes. Lane detection, routes and
following them come later and read the lane map written here.

## Decisions

### D1. One file, one geometry
The course file is the only source. `course_map.geometry` (pure Python, also
runs on the rover) builds the lanes, junctions, bays and places once; the
lane map, the floor texture, the preview and the checks all read that one
layout, so the painted floor cannot drift from the map.

### D2. Road model
OpenDRIVE-like: a road is a centre line of straight and arc pieces from a
start pose; one lane per direction, right-hand traffic (forward lane at
lateral offset d = -w/2, backward at +w/2, d positive to the left); stations
s along the centre line for both lanes. Edge lines are centred at d = +-w.
Closed roads are split at s = 0 and at junction split stations; dash patterns
are stretched so that they close on a closed road.

### D3. T-junction construction
In a local frame where the centre lines meet: mouth line at w + r from the
through road's centre line, split stations at +-(w + r), corner fillets of
radius r on the edge lines, right-turn connectors of radius r + w/2, left
turns r + 3w/2. The split stations lie at least 0.1 m inside a straight
piece. The stop line lies across the side road's approach lane, between the
inner edges of the edge line and the centre line, on the side-road side of
the mouth line. Lane pieces are linked by matching end poses (2 mm,
0.15 degrees).

### D4. Rover limits from the URDF
Outer size 0.303 m x 0.174 m (0.237 m ahead of and 0.066 m behind
base_link), minimum turning radius 0.45 m: lanes need at least 1.3 times
that (0.585 m), bays leave at least 0.03 m each side, road surface and bays
keep 0.3 m from walls and objects. Camera: 0.198 m ahead, 0.0175 m left,
0.221 m above the floor, 640 x 480, horizontal field of view 1.396 rad.

### D5. Marker visibility rule (design aid and tests)
A marker counts as in view when it is within its range (2.0 m), all four
corners of its black square are inside the 640 x 480 image with 5 px to
spare (pinhole, level camera), it is seen at most 60 degrees off its normal
and no hall object blocks the line of sight. The places of the simulation
check are chosen with it and checked 5 cm and 4 degrees either way.

### D6. Paint and floor texture
250 px per metre. Paint is drawn 4x supersampled as binary polygons per
colour and averaged down, which gives exact anti-aliasing without seams
between pieces. Concrete is a seeded noise texture (mean grey about 112).
Stop lines are red (the coordinator kept them red; see D10 for their grey
level).

### D7. Hall world
The shell of the base world (world name, physics, plugins, light,
coordinates) is kept and its models, includes and actors are dropped, so the
world name stays `warehouse` and set_pose and the bridge work as before.
Floor, walls and objects are OBJ meshes with PBR albedo maps, referenced by
relative paths beside the SDF; the floor collides as a plane. Light shadows
follow `sim.hall.shadows` (default off).

### D8. Launch
The generated files go to `<tmp>/course_map-<uid>/<launch pid>-*`, removed
by an OnShutdown handler; the next launch removes directories of launches
that no longer run (killed). `start` resolves a place through the lane map
and `sim.world_pose` and sets `x`, `y`, `yaw` before the Gazebo include reads
them, as the world replacement does for `gazebo_args`.

### D9. Marker plate: white margin of at least 2 cells
Every marker has a white margin of at least 2 cells of its pattern all round
the black square (0.25 x the side of the black square for AprilTag 36h11:
5 cm for a 0.20 m marker, plate 0.30 m). This holds for printed markers on
the real rover too, whose OpenCV is older still.

Measured cause (2026-12-09, hall course, rover at start): RTAB-Map never made
a landmark of marker 1 (1.26 m, facing the camera), only of marker 2, so the
localiser stayed not initialised. On RTAB-Map's own node images (throwaway
database), OpenCV 4.6 (the container's, which RTAB-Map uses) finds only
id 2, OpenCV 4.13 finds 1 and 2. The rejected candidates of 4.6 show the
outline of marker 1's white plate as a quad: the plate stands in front of a
darker wall, so its outline is a dark-to-light contour too. With a 1-cell
margin the corners of the two quads are 0.177 x side apart, below
`minMarkerDistanceRate` (0.05 x perimeter = 0.2 x side); 4.6's
`_filterTooCloseCandidates` keeps the bigger one, the outline, which decodes
to nothing. With 2 cells they are 0.354 x side apart at any range and both
stay. In the warehouse world of the first increment the markers stood in
front of lighter backgrounds, which is why the 1-cell plates passed there.

The whole plate (not only the marker's centre, which keeps 0.10 m) stays
0.02 m off the road surface, the bays, the walls and the objects
(`geometry._check_markers`). Closest in the hall course: marker 10, plate
0.025 m from the road surface.

### D10. Open points for lane detection
- The red stop line has 0.86 times the floor's luma (linear luminance 1.04
  times): in a grey image it is nearly invisible. A detector has to use
  colour, or the stop line colour changes later.
- White lines have 2.1 times the floor's luma (linear 5.2 times).

## Measurements

2026-12-09, laptop, container `jazzy_slam_x86_64`, hall course, sim check
`scripts/check_course_sim.sh` (ROS domain 77, own Gazebo partition on the
loopback address, throwaway database). Real-time factor 0.58-0.65 alone
(wall time between RTAB-Map's 1 Hz updates); the Gazebo window changes it
from 0.65 to 0.62 and no result. Sessions: start 103 s, blind 74 s, lap
370 s (alone), off 42 s (beside another simulator); all four in one call
about 10 min (sum of the separate runs, not one run).

| Case | Result |
|------|--------|
| rest (start) | tilt 0.0 deg, 0.1 mm from the place, heading 0.0 deg |
| two_markers (start, markers 1 + 2) | initialised 0.35 s after RTAB-Map's first update; standing 15.4 mm / 0.013 deg, after a 0.3 m / 30 deg move 13.7 mm / 0.015 deg; fit RMS 8 mm; localiser 0.28 % of one core; no image subscription |
| odom_origin (spawn yaw 20 deg) | relay origin = spawn pose; odom at rest 0.0 mm / 0.0 deg; after the move 0.04 mm from the commanded pose |
| lane_projection (3 places, within 3 px) | straight 132/132, curve 148/148, before the J2 stop line 129/129 |
| visibility (90 % of points on the line) | edge line to 2.55 m, centre dashes 2.8 m, stop line 2.6 m (camera distance); beyond about 2.8 m the lines fade into the floor (texture filtering of the renderer) |
| no_marker (check_blind) | not initialised for 20 s, no course TF |
| one_then_two (check_one_a, check_one_b) | one marker (18): not initialised; second marker (4) seen: initialised 1.0 s after the move, 7.0 mm / 0.15 deg; after reset not initialised, no course TF |
| lap (outer lane of the loop, 23.8 m, 96 `set_pose` steps of 0.248 m and at most 6.5 deg) | initialised at every step; course pose error max 16.4 cm (top straight near J2), p95 13.9 cm, mean 4.8 cm; yaw max 1.80 deg, p95 1.30 deg, mean 0.59 deg. Target 5 cm / 3 deg: position missed, heading met |
| loop_closure | of 188 RTAB-Map updates during the lap, 68 reported a closure (22 loop closure, 55 proximity, 94 landmark); never left `initialised`; back at the start 9.1 cm / 1.23 deg; localiser at the end: 9 markers used, 10 rejected, fit RMS 2.9 cm |
| off_default (no course) | node list and all RTAB-Map parameters equal the reference taken before the course map; no `course_localizer`, marker detection off, odometry from the world pose as before |

Where the lap error comes from (lap database, no further run). Odometry in
this simulation is Gazebo's pose, and 96 of the 98 graph nodes sit on a
commanded step pose (within 1 mm; node 161 6.2 cm and node 23 1.9 cm off,
see below). Yet after one lap RTAB-Map's optimised graph puts the nodes a
median 7.8 cm and at most 18 cm away from their odometry (node 1 fixed),
and the landmarks 2 to 19 cm away from the course. Only the links other
than odometry can move nodes off it: the landmark observations, placed with
the exact odometry, are a median 1.9 cm from the course (p95 5.1 cm; median
1.2 cm at 1.0-1.5 m, 3.8 cm at 2.0-2.5 m; one observation of marker 18
23 cm), and the visual loop closures, of which 51 were accepted (37 more
rejected for too few inliers), 23 are more than 5 cm off the exact odometry
in translation (median 3.4 cm, p90 15.6 cm, max 20.1 cm) with at most
0.06 deg in angle. The worst join the start (node 2) with the left arc
2.4 m away (nodes 166-170, 16-20 cm) and the right arc with the top
straight (84-103, 16.8 cm); their error does not lie along the direction of
travel, so it is not an image paired with the previous step. The neighbour
links match the odometry exactly (0.0 cm), which checks the comparison.
The localiser then rejects the markers that no longer fit: its fit redone
offline on the final landmark positions gives the same result as its last
status (used 3, 4, 5, 13, 14, 17, 18, 19, 20; RMS 0.029 m; map at
(-2.322, -2.121), -1.13 deg in the course, true (-2.300, -2.200), 0 deg).
The rejected markers 7, 8, 9, 10, 12 (top straight, west of J2) and 15, 16
(left arc) are 11-19 cm off, 6 (north-east) 10 cm, 1 and 2 (start) only
2-3 cm off but 6-7 cm from the bent fit. Marker 11 was never seen (behind
the bays, as designed). Not known: why the optimisation follows these closures
rather than the odometry (link weights, `RGBD/OptimizeMaxError`); no
setting was changed. The marker, the step error and the fitted yaw per
step were not recorded in this run; the check records `map -> odom`,
`course -> map` and the localiser status per step from now on
(`lap.json`, not yet run).

Teleport artefact (start session run beside the driving session's
simulator, real-time factor 0.36): two_markers failed after the move
(fit RMS 6.6 cm, not initialised; pose 8.0 cm / 1.40 deg). RTAB-Map made
node 15 with an odometry pose 27 % of the way from the old to the new pose
in both position and heading ((-2.218, -2.2), 8.2 deg, between (-2.3, -2.2),
0 deg and (-2.0, -2.2), 30 deg), a pose the rover never had; its
observation of marker 2 lies 44 cm off. In runs 2 and 3 (alone) the first
node after the move sat on the new pose. Measured under load and not
pursued; `set_pose` jumps are a property of the check, not of the rover.

The first increment's numbers (6.5 mm / 0.05 deg standing, 7.8 mm / 0.10 deg
after the turn) were measured with 1-cell plates in the warehouse world; the
hall numbers above are with 2-cell plates (D9) and other markers and ranges.
