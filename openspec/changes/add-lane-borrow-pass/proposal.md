## Why

The lane controller `FollowLane` (`add-frenet-pursuit-controller`) samples
one end offset, the lane centre, so a box in its lane makes it stop and wait;
after the progress checker and the recoveries the goal fails. Every road of
the hall course has one lane per direction, so the only way past a parked
box is the oncoming lane.

The user asked for it in these words: "no i actually want to have a lane
change scenario as well, so basically samping laterally as well". Asked
which lane change, the user chose "Oncoming-lane pass first": "No course
change. The Frenet planner samples end offsets across its own lane and the
oncoming lane. When a box blocks the lane it moves out, passes and returns.
It refuses near junctions and the goal, and stops if both lanes are blocked.
A two-lane road can come later." Asked how far to move out, the user chose
"Only as far as needed": "End offsets sampled every 5 cm across both lanes.
The cost prefers the smallest offset that clears the box with a margin, so
the rover may straddle the centre line. This is how a driver passes a parked
car, and it spends the least time in the oncoming lane."

## What Changes

- **Lane corridor** (new, ROS-free): where the rover's body outline may be,
  from the lane geometry: inside the own lane's lines, and where borrowing
  is allowed up to the oncoming lane's edge line, 2 cm inside the lines'
  inner faces. No borrowing in junction zones (polygons from the course,
  widened along the lane by 0.30 m) and on the last 1.0 m of a path.
- **Lateral sampling**: end offsets every 0.05 m across the corridor at the
  rover times the 13 horizons (143 candidates on the hall), chosen "only as
  far as needed": the smallest end offset that is within the limits, free
  of contact, inside the corridor and keeps a planning clearance
  (`pass_clearance_m`, 0.02 m beyond the costmap's footprint), at equal
  offset the side away from the oncoming lane, then the lowest cost. If no
  valid candidate keeps the clearance, the one with the fewest poses inside
  it, except for the way back into the own lane during a borrow, which must
  keep the clearance (else the held trajectory stays, or the rover stops on
  it). Nothing valid: the plan of the controller without borrowing, obstacle
  stop included. A move-out is taken only where the lane map leaves room to
  come back before a junction zone or the path end.
- **Confirmation before a borrow**: the oncoming lane is used only after the
  own lane has been blocked in every plan for 1.0 s, with the first contact
  at the same station within 0.15 m. Until then the rover brakes for the
  stop point as before.
- **Speed outside the own lane**: every trajectory that leaves the own lane
  is driven at `borrow_max_speed_mps` (0.50 m/s, the user's pass speed since
  2026-12-10) at most and brakes down to it from the start speed. From the
  first plan that finds the own lane blocked, the rover also slows to it
  while it waits for the confirmation (the rover cruises at 0.30 m/s, below
  the cap).
- **Never off the road**: a move-out is taken only if its curvature stays
  within 80 % of the limit (`borrow_move_out_curvature_share`), so steering
  authority is left to correct the tracking error; a box that leaves less
  room is stopped for in the lane. During a borrow the held trajectory stays
  the plan until a valid one replaces it (or the rover stops on it before
  its first pose in contact or out of the corridor). The plan without
  borrowing, when it is the fallback with a corridor, stops before a pose
  that would take the body further out of the corridor than it is.
- **A pass leaves the lane only once the oncoming lane beside the obstacle
  has been seen** (D17, replaces D15; on with lane borrowing since
  2026-12-11, `borrow_view_scan_topic` `/scan`, the empty string switches it
  off; checked on the cells under the footprint's area): the controller
  keeps a memory of the space the scan has seen, and a move out whose space
  beside the obstacle has not been seen stops at the commit point, the last station with the body still in
  its own lane, until it is seen. **A pass blocked before the body left the
  lane is given up** (D16, always on): the rover stops in its lane instead
  of going on out of it; this also ends a wait at the commit point when the
  oncoming lane turns out blocked. Only a blocked pass is given up: while
  the held pass trajectory is free it stays the plan, even when a re-plan
  finds nothing valid; and a move out, like the way back, must keep the
  planning clearance (simulator 2026-12-11, design Findings 17).
- **Parameters** of `FollowLane` (23 new, `config/follow_lane.yaml`);
  package default `lane_borrow: false`, so the controller behaves exactly as
  before unless it is switched on.
- **Launch**: a launch argument `lane_borrow` (default false) switches it
  on; `robot_bringup.launch.py` passes the same argument through. With it
  true and a course that has lanes, `nav2_bringup.launch.py` reads the lane
  map beside the route graph and passes the lane width, the line width, the
  oncoming side and the junction zones to `FollowLane`; with it false the
  controller gets the same parameter sources as before. The lane overlay
  `nav2_params_follow_lane.yaml` keeps `lane_borrow: false` until the pass is
  verified in the simulator.
- **Log**: the plan debug line gains the chosen end offset and the corridor
  at the rover; one INFO line when a borrow starts and one when the rover is
  back in its lane.
- **Tests**: lane corridor unit tests, closed-loop passes and refusals on
  the hall and a synthetic straight (timed, jumping and late obstacles, a
  second box in the oncoming lane during a borrow) at
  control periods 0.025, 0.037, 0.05 and 0.1 s, at the rover's settings and
  at the simulator's speed profile as the plugin reads it from
  `nav2_params_sim_speed.yaml`, the clearance and the early slow-down,
  planning time with 143 candidates and both footprints, plugin tests with a
  real costmap, launch tests.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: the lane controller passes a blocked lane through the
  oncoming lane.

## Impact

- Code: `src/frenet_pursuit_controller` (new `lane_corridor.{hpp,cpp}`;
  planner, hold and re-plan cycle, speed profile, plugin, parameter file,
  tests), `src/ackermann_nav2_bringup` (`launch/nav2_bringup.launch.py`,
  `config/nav2_params_follow_lane.yaml`: `lane_borrow: false` with its
  comment, `test/test_nav2_bringup_launch.py`), `src/robot_bringup`
  (`launch/robot_bringup.launch.py`: the `lane_borrow` argument). One new
  dependency of `frenet_pursuit_controller`: `sensor_msgs` (the scan, D17).
- Without a course with lanes, or with `lane_borrow: false`, nothing changes:
  every earlier test passes with the same numbers.
- Builds on `add-sim-speed-profile` (obstacle hold, stop approach, lateral
  length speed, measured control period); the interactions are in design.md.
  Its test helpers that read the parameter files through the plugin moved
  to a shared test header (`test/sim_speed_params.hpp`), unchanged.
- **With the own lane blocked and no pass possible, the rover waits where a
  pass can still start** (D18, 2026-12-11): it stops `borrow_wait_gap_m`
  (0.85 m) before the blockage instead of driving up to it, if it can still
  stop there; once the oncoming lane clears the pass starts from there, from
  standstill. No long BackUp. 0 switches it off; where borrowing is not
  allowed the stop is as before.
- **The wait holds** (D19, 2026-12-11, after the simulator's run bct1): the
  rover never drives past a wait point without a confirmed pass or a free
  lane (the approach stops at the wait point while the block is not
  confirmed; what is known about the block outlives the path, for
  `borrow_block_memory_s` 30 s), and a wait counts as progress for Nav2 (the
  lane trees' progress checker `lane_progress_checker`,
  `frenet_pursuit_controller::LaneWaitProgressChecker`) up to
  `borrow_wait_limit_s` (120 s); then FollowLane ends the goal with error 107
  and says why, the rover standing. Free space keeps Nav2's progress checker.
  New dependencies of `frenet_pursuit_controller`: `nav2_controller`,
  `nav_2d_utils`.
- **One collision shape (2026-12-11, design D6)**: both costmaps of
  `nav2_params.yaml` and `nav2_params_rpp.yaml` use the body's outline as
  `footprint` grown by `footprint_padding` 0.05 m instead of `robot_radius`
  0.22 m; FollowLane, the collision monitor and the behaviours take it from
  the local costmap. `pass_clearance_m` 0.02 -> 0.10 m and
  `borrow_view_beyond_contact_m` 0.22 -> 0.29 m by the rules of D12 and D17.
  The real rover runs the same files (untested there, Limits).
- Not part of this change: oncoming or moving traffic, reversing, two-lane
  roads, the simulator runs (the four scenario files and the runner's
  additions for them are written, in `add-driving-scenarios` D10; they run
  after the merge).
