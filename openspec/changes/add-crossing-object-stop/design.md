## Context

### Facts

Measured 2026-12-12 from the stored runs of suite round 6 (`log/scenario_checks/suite6/`,
`res_b3_cbn`, `res_b3_cbn2`, `res_b3_cbp`, `res_b3_cbp2`; PX4's speed and rate mode), times from
the walker's start t0, lateral positions from the lane centre (y 2.20 on the top straight):

| | `crossing_box_nearside` (2 runs) |
|---|---|
| walker's near face at t0 | 0.37 m |
| its near face reaches the footprint's band (0.137 m) | t0 + 1.55 s |
| the speed first falls | t0 + 1.80 / 1.90 s, base_link 0.48 / 0.32 m before the walker, near face 0.10 / 0.09 m from the centre |
| closest point | t0 + 1.95 s, 0.004 / -0.001 m, at 1.1 / 1.7 m/s |

So the stack's delay from "inside the band" to "the speed falls" is 0.25-0.35 s (costmap update at
5 Hz of wall time, controller at 10 Hz, the drive), and at band entry base_link is 0.9 m before
the walker: 0.6 m of travel is left for the footprint's front.

From code:
- FollowLane's collision test is the costmap footprint (the body's outline grown by 0.05 m: front
  0.287 m, half width 0.137 m) since 2026-12-11; before that a circle of 0.22 m. The scenarios'
  headers still give the circle's band (their "2.0 m before the crossing point" is at the
  circle's band entry, t0 + 1.0 s).
- The local costmap marks scan hits up to 2.5 m (`obstacle_max_range`); the camera is 0.198 m
  ahead of base_link. At 2.0 m/s an object is known for at most 1.35 s before base_link reaches
  it.
- The collision monitor's approach polygon is the same footprint, projected along the commanded
  motion: it also sees the walker only once it is in the band.
- The plugin already queues every `/scan` message for the view rule of lane borrowing
  (`markQueuedScans`, the sensor's pose at the scan's stamp in the costmap's frame).

Budget (the lead's arithmetic, to be checked in the model): a stop from 2.0 m/s needs about
0.34 m of run-on (0.17 s of drive lag) plus 0.67 m at 3.0 m/s^2, 1.0 m. The walker is in the
scan's view from base_link 2.7 m before it. A watch that reads the scans itself (not the
costmap) and needs 0.25 s of track plus at most one control cycle (0.1 s) knows the motion with
base_link 2.0 m before the walker: the footprint's front is 1.7 m before it, 1.5 m before the
stop point (`obstacle_stop_margin_m` 0.15). About 0.5 m to spare. Through the costmap (0.3 s
later, coarser) the spare would be gone.

### What other stacks do (checked 2026-12-12; the pages' text reached me as a model's summary, not verbatim)

- Autoware, run-out module (motion velocity planner; documentation page
  `planning/motion_velocity_planner/autoware_motion_velocity_run_out_module`; a road-vehicle
  stack, the page does not name a vehicle class): the ego footprint's corner lines are
  intersected with the predicted paths of objects, a collision is flagged when both are in the
  overlap at the same time, "pass first" when the ego leaves before the object enters; it
  inserts a stop or a slowdown; default targets pedestrians and bicycles.
- Autoware, obstacle slow-down module: a target speed interpolated by the lateral distance of an
  object beside the path. Autoware, occlusion-spot module: a safe speed past a place a hidden
  pedestrian could come out of, with an assumed pedestrian speed and a lowest allowed speed.
- Nav2's collision monitor (the layer in this stack): polygons and the footprint's approach
  against the sensors' points now; its documentation page could not be fetched today, so no
  claim about it here beyond this stack's own configuration.

This change is the first of the three ideas, sized for this rover: the motion of scan hits
instead of tracked and classified objects. The comparison is the lead's, not a claim of
equivalence.

## Decisions

### D1. A watch on the scan, not on the costmap

The costmap has 0.05 m cells and updates at 5 Hz of wall time: a walker at 0.15 m/s moves one
cell in 0.33 s. The scan gives 640 rays at 30 Hz. The watch takes each queued scan's hits
(range within `run_out_range_m`, default the costmap's 2.5 m) in the costmap's frame (odom: no
jumps when the localisation corrects the map-to-odom transform).

### D2. What is watched: hits beside the band, ahead

A hit counts when, on the reference line of the current path, its station is between the
footprint's front and `collision_check_length_m` ahead of base_link, and its lateral distance
from the lane centre is between the band (the footprint's half width) and the band plus
`run_out_width_m` (default 0.40 m). Hits in consecutive rays closer than 0.08 m to each other
form a group (at least 3 hits). A group's place is its hit nearest to the lane centre.

### D3. Motion: the gap's slope over a short window, evaluated with the current transform

Groups are matched from scan to scan by nearest place (within 0.15 m). A track keeps its places
(in the costmap's frame) of the last `run_out_window_s` (default 0.35 s). At each control cycle
every kept place is projected on the reference line with the cycle's transform, so a
localisation correction moves all of them together and gives no motion. The approach speed is
minus the least-squares slope of the gap (lateral distance less the band). An object is "coming
in" when the track spans at least `run_out_min_time_s` (0.25 s) with at least 6 scans, the
approach speed is at least `run_out_min_speed_mps` (0.06 m/s), and the gap fell by at least
0.02 m over the window.

Why the nearest hit and not the centroid: for a face parallel to the lane the nearest hit's gap
does not change as more of the face comes into view; the centroid moves along it. A group's
first appearance is not motion (a track starts with one place).

### D4. When it stops the rover: entry before the rover has passed

Entry time = gap / approach speed. Passing time = (station of the object - station of
base_link + the footprint's rear + 0.10 m) / max(measured speed, `min_speed_mps`). A stop line is
set when the entry time is at most the passing time plus `run_out_time_margin_s` (0.5 s) and at
most `run_out_horizon_s` (3.0 s). The line crosses the road at the group's nearest station,
perpendicular to the lane, as wide as the road (both lanes), so no lateral candidate gets round
it.

### D5. How it stops: the existing obstacle stop

The plugin's collision test returns "blocked" for a pose whose footprint touches a stop line,
besides the costmap test. FollowLane then does what it does for an obstacle in the lane: the
stop `obstacle_stop_margin_m` before the first contact at `max_obstacle_decel_mps2`, the hold,
the restart once the line is gone. With lane borrowing on, the line blocks both lanes, so the
rover waits at the wait point and does not pass.

A line stays for `run_out_hold_s` (0.6 s) after its track last qualified: by then the object is
in the band and the costmap's own obstacle keeps the stop, or it has stopped or turned back and
the rover drives on.

### D6. Off by default; on in the simulator's profile

`run_out_watch` false in the package and the rover's files: the watch has not seen the rover's
depth camera (noise, missing returns). On in `nav2_params_sim_speed.yaml`. The scan topic is
`run_out_scan_topic` (default `/scan`); with lane borrowing on, the one subscription serves
both.

## Risks / Trade-offs

- **False stops.** A standing object whose nearest hit changes as the view changes (a round or
  slanted object) looks like motion. The tests cover a box seen from a moving camera on the
  straight and in a curve; the simulator runs must show laps and the lane-borrow scenarios
  without a run-out stop. A false stop costs time, not safety.
- **The estimate's window against the 2.5 m range.** 0.25 s of track leave about 0.5 m at
  2.0 m/s (the lead's arithmetic). If the model or the simulator shows much less, the options
  are harder braking for a run-out stop or a longer range for the watch; both are outside this
  change's first step.
- **An object that comes in faster than its track forms** (from behind a wall, running): not
  covered; the costmap's stop and the collision monitor remain.
- **The rover's camera**: untested; the watch is off there.

## Open points

- The walker's speed in the scenarios (0.15 m/s) is the lead's scale of 5 km/h. The watch's
  lowest speed (0.06 m/s) is set below it with a margin; no rover measurement stands behind it.
- A caution speed past parked objects (what hides a walker) is not part of this change.
