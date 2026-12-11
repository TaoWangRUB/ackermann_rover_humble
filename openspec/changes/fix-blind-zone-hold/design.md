## Context

`/scan` is made by `depthimage_to_laserscan` from the D435i's depth image (640 rays over the
camera's horizontal field of view, 10 image rows). It feeds both costmaps' obstacle layers, the
collision monitor and RTAB-Map. Labels below: **measured** (recordings, runs), **code** (read in
the source named), **reading** (mine, not proven).

### Measured case (simulator, 2026-12-11, `crossing_box_nearside`, run of 03:20)

Evidence: the lead's scratchpad `step9/accept4/probe4_P3_near.json` (every scan, costmap and pose
of the run), analyses in `step10/blind/` (`fact_clearing.txt`, `fact_axial.txt`, `g2_near.txt`).
Sim seconds; the camera is 0.198 m ahead of base_link, the scan has 640 rays over -39.9..+40.0 deg.

| sim s | walker (true, camera frame) | scan rays through the walker | stack |
|---|---|---|---|
| 205.393 | near face 0.317-0.321 m along the axis | 120 valid on its face, 22 NaN | |
| 205.459 | 0.297-0.301 m | 108 -inf, 19 valid, 25 NaN | |
| 205.492 | 0.287-0.291 m | 132 -inf, 0 valid | |
| 205.723 | 0.217-0.220 m | 172 -inf | FollowLane stops (205.732) |
| 205.817 | 0.19-0.27 m (moving across) | 199 -inf | local costmap: no lethal cell at the walker |
| 205.950 | | | FollowLane plans a free path; drives off 206.05 |
| 206.218 | wholly nearer than 0.23 m | 175 finite through it (far wall) | |
| | | | passes it at 2.7 cm, up to 1.5 m/s |

### Facts

1. **Why -inf from 0.30 m (code + measured).** The simulated rover is `ackermann_rover.urdf` with
   `realsense/_d435i_sensors.urdf.xacro` (rgbd_camera 640x480, HFOV 80 deg,
   `<clip><near>0.3</near>`, no `<depth_camera><clip>`), not `donkey/model.sdf` (its `rs_front`
   with depth clip 0.1 is not spawned). gz-rendering 8.2.3's depth shader
   (`depth_camera_fs.glsl`) writes -inf where the point's axial distance is below the near clip.
   Measured: -inf starts when the walker's axial distance reaches 0.297-0.301 m.
2. **Why the rays read through the walker at about 0.15 m (measured; mechanism partly open).**
   175 rays read the far wall at 206.218, when the walker's far side came nearer than 0.226 m
   along the axis (at 206.185 it was 0.240 m and all rays read -inf). gz-rendering places the
   rendering near plane at 0.9 x near = 0.27 m (`Ogre2DepthCamera.cc`), geometry nearer than
   that is not drawn; the measured threshold 0.23-0.24 m does not match it exactly (open).
3. **`depthimage_to_laserscan` (code, ros2 2.5.1).** Ranges start NaN; per column over the 10
   rows a finite in-range value wins over +-inf, +-inf over NaN; a finite value outside
   `range_min..range_max` is never used. The real camera's 16UC1 depth of 0 (no depth) is finite
   0 < 0.1 and leaves the ray NaN. Some bins near the image centre get no pixel: 45 rays are NaN
   in at least 90 % of the recorded scans (natural NaN columns, measured).
4. **The real D435i.** The rover runs its own `realsense_camera_node`: depth 640x480 at 30 Hz,
   Z16, aligned to colour 640x480, no post-processing filters (code). The D435's minimum depth is
   about 16.8-19.5 cm at 848x480 and scales linearly with the x-resolution (RealSense tuning white
   paper), so about 0.13-0.15 m at 640x480; about 28 cm at 1280x720 (D435 certificate). Nearer
   than that it gives no depth (0), i.e. NaN rays. The data sheet itself could not be fetched.
5. **What cleared the walker's cells (measured).** The obstacle layer's last map with the walker
   (205.285) held 5 lethal cells whose centres lie on the walker's outline (0.000-0.035 m from
   it). From the scan of 205.459 on, no ray ended in them (-inf), while valid rays passing beside
   the walker crossed 4 of the 5 in every scan (the fifth from 205.657). They were therefore
   cleared by the first local costmap update after 205.459 (5 Hz), while the walker still covered
   about half of each cell (centres 0.000-0.013 m from its outline until 205.72): with 5 cm cells a
   ray that passes beside an object clears the cell the object partly fills, and before, a ray
   ending on the object re-marked it in the same update. The new place was never marked. The
   lead's reading ("cleared as it moved on") is right in effect; the cells were not yet free.
6. **Nav2 Jazzy and blind rays (code).** ObstacleLayer turns a LaserScan into points with
   laser_geometry, which keeps only `range_min <= r < range_max`: NaN, -inf and +inf neither mark
   nor clear (`inf_is_valid` false; true would turn +inf into range_max). In each update it clears
   with the clearing sources first, then marks with the marking sources; with
   `observation_keep_time` 0 only the newest message of each source is used. The collision
   monitor's scan source keeps `range_min <= r <= range_max` only, subscribes with the sensor
   data profile, and a source with no message, one older than `source_timeout` or without a
   transform makes the monitor stop the rover ("invalid source"; in the installed library).
7. **Readers of `/scan` (code).** Simulator and rover alike: local and global costmap
   (obstacle layer), collision monitor, RTAB-Map (`subscribe_scan`), FollowLane's view rule only
   when `borrow_view_scan_topic` is set (default empty). Not readers: the course localizer, the
   Control Center (rover_monitor), `scan_clipper.py` (not launched), the `scan` bridge in
   `robot_bringup/config/gz_ros_bridge.yaml` (no launch file uses that file).
8. **When the rover stands and makes no progress (code + measured).** The controller's progress
   checker fails after 10 s without 0.5 m of movement. The lane trees then recover in a
   RoundRobin: first Wait 5 s, then (reversible tree only) BackUp 0.30 m at 0.15 m/s; 6 retries.
   Measured in `pass_box_on_straight` (2026-12-11, step 9 P2_straight3): stood at 165.61, first
   failure 173.96, second 189.01, then BackUp: 23.4 s from the stop to the BackUp, not "progress
   checker plus one BackUp". The forward-only tree never backs up.

## Goals / Non-Goals

- Goal: an object seen close in front of the camera that goes blind keeps blocking its bearings,
  at the range it was last seen at, until the camera shows those bearings again; the same on the
  rover and in the simulator.
- Non-goals: "blind ray = obstacle" in general; a model of the object's motion; changing the
  simulated camera (proposed, D7); a near-field sensor.

## Decisions

### D1. An extra obstacle source, not a rewritten `/scan` (as the lead designed)

A rewritten `/scan` would put invented ranges into RTAB-Map's and the view rule's input and
would mark and clear with them. The extra source carries only the held rays; it is marking-only
in the costmaps (a held ray is no evidence of free space). The obstacle layer marks after it
clears, so `/scan`'s clearing rays beside the object do not erase a held mark while it is held.

### D2. The rule (`BlindZoneHold`, `include/ackermann_nav2_bringup/blind_zone_hold.hpp`)

Per scan, a ray is valid (finite, within the scan's range limits), free (+inf, or beyond
range_max) or blind (NaN, -inf, below range_min).
- Start: a ray that turns blind in this scan, whose last valid reading was nearer than
  `near_distance_m` **along the camera's axis** (`range * cos(bearing)`) and at most
  `start_window_s` before. Differs from the brief (range): the camera's least distance is a depth,
  so at 40 deg a ray goes blind at 0.39 m of range in the simulator.
- Follow: a blind ray within `join_gap_deg` of a held ray joins it if it turned blind no earlier
  than `start_window_s` before that run started; swept both ways until nothing changes. The joining
  ray takes **its neighbour's held range**, not its own last reading (that was the background
  behind the object: the object moved into the bearing inside the blind zone). Not in the brief.
- Never joins: a ray blind since before (natural NaN regions), a ray released by the timeout until
  it reads valid or free again.
- Release: a held ray reading valid or free is released at once; a run older than
  `hold_timeout_s` is released whole with a WARN naming its bearings, ranges, start and the time.
- Output: one range per ray, the held range or NaN; published for every input scan.

### D3. Parameters (`nav2_params.yaml`, `nav2_params_rpp.yaml`, section `blind_zone_hold`)

| parameter | value | reason |
|---|---|---|
| `enabled` | true | the switch; false publishes nothing held (the monitor's source stays valid) |
| `near_distance_m` | 0.40 | set from the old simulated camera's least distance 0.30 m + 0.10 m (the walker's last valid rays read 0.30-0.35 m); kept since the simulated camera gives depth from 0.15 m (e996ec8), as the rover's (~0.15 m): one rule |
| `start_window_s` | 0.20 | scans at 15-30 Hz; one or two missed scans (the probe's recording has 15 per sim s) |
| `join_gap_deg` | 0.5 | 4 rays of 0.125 deg: the natural NaN columns are single bins and must not split a run |
| `hold_timeout_s` | 30.0 | longer than the way to the first BackUp (23.4 s measured + 2 s of BackUp); in the replay the holds that a BackUp ended lasted 24.5-24.9 s |

### D4. No shift of the held bearings by the odometry's yaw (from the numbers)

Measured in the walker run: while approaching at 0.31 m/s the rover turned at most 0.04 rad/s
(0.08 deg per 1/30 s scan, 0.6 ray); standing, 0; driving off, at most 0.10 rad/s. Geometric worst
case at 0.30 m/s and full lock: 0.65 rad/s, 1.2 deg (10 rays) per scan, but an object is within
0.40 m only in the last centimetres before a stop. The follow rule moves a run's edges with the
object's image (valid on one side, newly blind on the other), whatever moves it. Not built: no TF
or odometry in the node.

Translation is not compensated either: the held range is in the camera's frame. While the rover
stands (the case the hold is for) that is exact. The held point lies where the object was last
seen, i.e. beyond its true face by what the object and the rover moved inside the blind zone
(walker: held 0.302-0.322 m, true 0.177-0.275 m, measured). While the rover backs up the held
point moves back with it until the object is seen again.

### D5. What the hold adds, and what the timeout does (code + reading)

The costmaps keep a mark until a ray crosses its cell. A static box that the rover stops before
(nearer than the least distance) therefore stays in the costmap by its own memory; the hold adds
the same bearings for the collision monitor, which keeps no memory, and marks behind the box's face
as the rover rolls on. For an object that moves inside the blind zone the hold adds its new
bearings, which the costmap never had. A held mark stays in the costmaps after its release until a
valid `/scan` ray crosses its cell, so the timeout releases the collision monitor's source only:
FollowLane still stops on the costmap's memory until the camera sees the bearings.

### D6. Failure of the node (code)

The monitor lists the held scan with `source_timeout` 5 s: no message for 5 s stops the rover
("invalid source"). The costmaps keep the last held message's marks (observation_keep_time 0
keeps the newest message; no `expected_update_rate`, as for `/scan`). `use_respawn` applies.

### D7. The simulated camera's near range (proposed here; built in e996ec8, checked 2026-12-11: In the simulator)

The simulated camera is blind to 0.30 m and sees through objects wholly nearer than about
0.23 m; the D435i at 640x480 is blind to about 0.13-0.15 m and never sees through. Proposal for
`_d435i_sensors.urdf.xacro`'s rgbd camera: `<clip><near>0.05</near>` (rendering near plane
0.045 m: no see-through at any realistic distance) and `<depth_camera><clip><near>0.15</near>`
(gz-sensors sets depth below it to -inf, `RgbdCameraSensor.cc`), the real camera's least depth.
The rule then needs nothing for see-through. Values to check against the real camera (task 4.4).

### D8. CPU

The rule: 60-70 us per scan on the laptop (replay, mean over 209-2930 scans; at most 140 us),
0.2 % of one core at 30 Hz. One more node (separately launched) with one 640-float scan in and
out per scan. Not measured on the Xavier.

## Acceptance without the simulator

- **G1** unit tests (`test_blind_zone_hold`, 16): held, followed sideways, natural NaN columns and
  a wide NaN region not swallowed, released at once, timeout with its report and no restart while
  blind, +inf, leaving the view at the edge (no run), static box held at the last range for 20 s,
  far object going NaN (no run), axial near test, stale start, late-blind edge joins, switch,
  reset; and one documenting a limit (flickering rays beside a run join it).
- **G2** replay of the recorded scans (`step10/blind/g2_near.txt`): held from 205.459 (108 rays,
  0.319-0.322 m) to 206.185 (195 rays), the held rays follow the walker's true ray span (e.g. 218
  of its 238 rays at 205.855, at most 10 held rays off it), held range 0.302-0.322 m. Released
  at 206.218 by the simulator's see-through. Against the planned trajectories 205.950-206.185 the
  held points lie inside the 0.22 m circle of the 7th pose (0.295 m along the path), 0.042 m from
  a pose: FollowLane's check would have found the path blocked (reading: it stops on lethal cells
  there). What the replay cannot show: the loop is open, so the rover in the recording drove off;
  with the hold it would not have. Model (rover standing at its 205.95 pose, the walker going on
  along its recorded path, synthetic scans of the camera as measured): the run follows the walker
  out of the view and ends at 207.355, when the walker is 0.26 m beside base_link's axis (outside
  the 0.22 m band) and 0.22 m from the body.
- **G3** `probe4_P3_follow.json` (1277 scans): no run (least valid axial reading 0.311 m, no -inf).
  The `probe_R3_P2_*.json` passes recorded no scans; in a model of their scans from the recorded
  poses the 7 completed passes start no run (least axial distance of the box in view 0.350-0.503
  m); `pass_box_on_straight` run 3 (pass given up, rover stood before the box) held 4 times: three
  of 24.5-24.9 s, each ended by the BackUp, the fourth still held (9.3 s) when the goal failed; `both_lanes_blocked` held 4.3 and 4.4 s, ended when the
  box was taken away.
- **G4** launch tests (`test_blind_zone_hold_launch`, 14): the node in 7 variants, sources in both
  files, the monitor's source_timeout, the switch. Launched without the simulator: both costmaps
  report "Subscribed to Topics: scan blind_zone_hold", the monitor creates the source.
- **G5** `ackermann_nav2_bringup`: 142 tests, 0 failures (104 before).

## In the simulator (2026-12-11)

Round 5, main tree at b68b52c and then e996ec8, simulator profile (2 m/s), lane borrowing off;
notes and evidence in the lead's scratchpad `step11/accept5a/` (old camera, morning runs) and
`step11/accept5a2/` (new camera, crossing runs, laps, CPU). A run's validity is its story
real-time factor (RTF): 0.40 or more valid, 0.30 to 0.40 indicative, below 0.30 not valid
(add-driving-scenarios, Simulator results, round 5). Measured unless marked.

**The camera's near range, a static box (measured).** A 0.20 x 0.20 x 0.30 m box on the scan
frame's axis (the runner's Gazebo spawn / set_pose / remove), near face at D from
`d435i_depth_frame`, 10 scans per step, the rays whose line meets the box:

| D (m) | old camera (image clip 0.30 m) | new camera (image 0.05, depth 0.15 m; e996ec8) |
|---|---|---|
| 0.50, 0.40, 0.30 | valid, error <= 0.2 mm | valid, error <= 0.2 mm |
| 0.25, 0.20, 0.16 | -inf | valid, error <= 0.3 mm |
| 0.14, 0.10, 0.06 | -inf | -inf |
| hold starts | stepping 0.30 -> 0.25 m (305 rays, held at 0.30-0.32 m) | stepping 0.16 -> 0.14 m (523 rays, held at 0.16-0.19 m) |

Both cameras with nothing near: 45 NaN rays per scan, no -inf or +inf, least finite 1.263 m,
nothing of the rover; "hold over" when the box was removed. At some steps 1 or 2 edge rays per
scan read far beyond the box, the same rays and ranges with both cameras (the agent's reading:
grazing rays, not see-through). The box's far face was never nearer than 0.26 m, so Fact 2's
see-through (an object wholly inside about 0.23 m) was not tested. The hold therefore starts
only inside about 0.15 m now. The camera's first edit broke the session start: ": " in an XML
comment of the xacro made launch_ros fail to parse `robot_description` as YAML.

**Stops before a static box (measured).** Old camera: a hold started at every stop (nose 0.158
to 0.216 m from the face) and ended when the box was taken away, or at each BackUp in
`stop_for_box_abort` (holds of 24 to 26 s, no timeout). New camera: no hold line in 13
lane-borrow runs, the stops with the nose 0.182 and 0.196 m before a box included.

**`crossing_box_nearside`, new camera (measured; time lines `tl_cbn1..4.txt`).**

| run | hold | RTF | verdict | FollowLane's stop line: walker from the camera, rover speed | hold started | least clearance | stand |
|---|---|---|---|---|---|---|---|
| cbn1 | on | 0.289, not valid | PASS | 0.64 m, 1.5 m/s | no (walker never nearer than 0.28 m) | 0.159 m (driving past it) | 2.05 s |
| cbn2 | on | 0.487, valid | FAIL `tilt_deg` 7.85 > 5 (pitch in the hard stop from 2.0 m/s) | 0.63-0.70 m, 1.3-1.5 m/s | no | 0.142 m | 0.9 s + 0.8 s |
| cbn3 | on | 0.382, indicative | FAIL `backward_m` 0.341 (BackUp), corner right 0.1913 > 0.19 (standing yawed 162 deg) | 0.51 m, 2.0 m/s | yes: 516.378, 120 -> 196 rays at 0.15-0.28 m, over at 517.66 | 0.085 m | 1.4 s, then 23.1 s |
| cbn4 | off | 0.369, indicative | FAIL `min_clearance_m` 0.018 < 0.05, `backward_m` 0.345 | about 0.4 m, 2.0 m/s | (off) | 0.018 m | 25.0 s |

Findings:
- FollowLane stops for a crossing box only once it is inside the footprint's path: 0.4 to 0.5 m
  ahead of the camera at 2.0 m/s in cbn3 and cbn4. Hard stops follow: pitch up to 7.85 deg, yaw
  swings of 9 to 18 deg that push a corner 1 to 4 mm past 0.19 m (also `crossing_box_behind_parked`
  run 1, 0.1943 m). Reading, from the geometry only: the rectangle (0.137 m beside base_link)
  makes this later than the 0.22 m circle did; no crossing run with the circle on this camera.
- On or off, the hold made no visible difference (agent's reading): every stop came from
  FollowLane's costmap check; the one hold (cbn3) started while the rover already stood and ended
  1.3 s later, when the walker left the view.
- One lethal cell beside the nose stayed 23 s (cbn3, from the recorded local costmap): at 0.317 m
  ahead of base_link and 0.167 m to its left (0.12 m ahead of the camera, 0.15 m off its axis),
  outside the camera's view at that range; lethal in every update from 517.13 to 540.90, gone at
  541.43 after Nav2's BackUp began. It was marked at the view's edge during the first stand (the
  walker between it and the camera; -inf clears nothing), and a creep of 0.06 m took it out of
  view. Not the hold (over at 517.66). Hypothesis, not measured: the same caused a 25 s stall at
  the start of `follow_slow_box` run 1, after the box check had removed a box 0.06 m from the camera.
- The runner's walker halt can deadlock (cbn4): the runner halts a moving entity whose next pose
  comes within 0.02 m of the rover's outline; with the rover stopped on the walker's line (walker
  0.057 m from the camera) the walker waited for the rover and the rover for the walker from
  616.17 to 641.29, until the BackUp. A fault of the scenario, not of the stack.
- CPU: `blind_zone_hold` took 0.041 of a core in two laps (RTF 0.41 and 0.36; `/proc` per process
  over the story), against 0.2 % for the rule in the replay (D8); `collision_monitor` 0.075,
  `velocity_smoother` 0.074. Lead's reading, not measured: most of a sim-time node's share is its
  `/clock` subscription, which the rover's nodes do not carry. Not measured on the Xavier.

Still open for the crossing case: the late stop at 2 m/s for objects that enter the path from
the side (no rule looks beyond the footprint's path); a cell marked beside the nose that no ray
can clear from the stand (ended only by the BackUp); the walker halt in the runner; whether the
hold helps here at all (one hold in four runs, none of them valid with the hold off); the
`tilt_deg` and `corner_offset` limits these runs failed (add-driving-scenarios, open for the lead).

## Risks / Limits

- An object that stays in the blind zone longer than `hold_timeout_s`: the monitor no longer sees
  it; the costmaps keep its marks until the camera sees the bearings.
- An object that enters the blind zone from the side, outside the camera's view, or that is first
  seen nearer than the least distance: never held (it was never seen close).
- Flickering rays beside a run (an object's edge, a glossy surface) join it on each turn to NaN.
- The held range lies beyond the true face by the motion inside the blind zone (up to 0.13 m
  measured).
- The real camera is untested; its NaN regions, holes and false near depths are not modelled.
- Only a near-field sensor sees what stays in the blind zone.
- Crossing objects at 2 m/s: what the simulator left open (In the simulator).
