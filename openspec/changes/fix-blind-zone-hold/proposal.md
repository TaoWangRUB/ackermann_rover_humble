## Why

In the simulator on 2026-12-11 (`crossing_box_nearside`, FAIL 3 of 3) the rover passed a walker
at 2.7 cm. The walker crossed the lane in front of the braking rover and came nearer to the depth
camera than the camera sees (0.30 m along its axis in the simulator). From then on every ray
through it read -inf, which Nav2's obstacle layer and collision monitor drop. The walker moved on
inside that blind zone; the costmap cells it had been marked in were cleared by rays that passed
beside it, its new place was never marked, and 0.2 s after the costmap was empty FollowLane drove
off and accelerated to 1.5 m/s past it (design, "Measured case").

The real D435i has the same kind of blind zone, smaller (about 0.13-0.15 m at the rover's
640x480 depth), where the scan reads NaN. NaN on the rover also has many other causes (black or
glossy surfaces, glare, the scan's empty bins), so a blind ray cannot simply be an obstacle.

## What Changes

- **A blind-zone hold** (`blind_zone_hold`, C++ node and component in `ackermann_nav2_bringup`,
  rule in a class without ROS): when rays that last read a range nearer than `near_distance_m`
  (0.40 m along the camera's axis) turn blind within `start_window_s` (0.20 s), those bearings are
  held at their last range; blind neighbours that turned blind with or after them join (the run
  follows an object that moves inside the blind zone); a held ray is released as soon as the
  camera reads it valid or free again; a run older than `hold_timeout_s` (30 s) is released with a
  WARN. Rays that were blind before never join.
- **An extra obstacle source, not a rewritten scan**: the node publishes
  `/scan_blind_zone_hold` (LaserScan with `/scan`'s header and geometry, only the held rays, NaN
  elsewhere) for every `/scan` message, also when nothing is held. Both costmaps' obstacle layers
  take it marking-only beside `/scan`; the collision monitor takes it as a second scan source.
  `/scan` is unchanged for its other readers (RTAB-Map, FollowLane's view rule).
- **Started in every profile** by `nav2_bringup.launch.py` (rover and simulator, composed and
  not); parameters in `nav2_params.yaml` and `nav2_params_rpp.yaml` (`blind_zone_hold` section);
  switch `enabled` (also at run time): off, the node publishes nothing held.
- **Tests**: the rule with synthetic scans, the node on its own ROS domain, the launch wiring in
  every variant; a replay tool for recorded scans (`blind_zone_replay`, not installed).

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: an object that went blind close in front of the camera keeps blocking its
  bearings in the costmaps and the collision monitor until the camera sees them again.

## Impact

- Code: `src/ackermann_nav2_bringup` (rule, node, launch file, both parameter files, tests).
- Topics: new `/scan_blind_zone_hold`. Readers of `/scan` unchanged.
- Failure mode: if the node stops publishing, the collision monitor stops the rover after its
  `source_timeout` (5 s, "invalid source"); the costmaps keep the last held marks.
- CPU: the rule takes 60-70 us per 640-ray scan on the laptop (replay, mean; at most 140 us); on
  the Xavier not measured.
- Not yet run in the simulator or on the rover (tasks 4.x). The simulated camera's near range is
  twice the real one; a change of the simulated camera is proposed (design D7), not made.
