# Lane borrow pass: task tracker

Worktree branch `wip/step6-lane-borrow`, one commit on `add-sim-speed-profile`
(for review); D15 and D16 on `wip/borrow-view`. See `design.md` for the decisions D1 to D16, the approach
budget, the test results and the findings.

## Code and tests, without the simulator

### 1. Library (`frenet_pursuit_controller_core`, no ROS)

- [x] 1.1 Lane corridor: parameters, polygon parsing, lane geometry check, corner model, bounds for the outline and for base_link, end offset grid, no-borrow station intervals (D1, D2, D3).
- [x] 1.2 Planner corridor mode: grid offsets times horizons, walk order (smallest |d_end|, away from the oncoming lane, cost), lazy checks in that order, coarse-to-fine collision checks, own-lane rules, version 1's plan when nothing is valid (D4).
- [x] 1.3 Speed cap outside the own lane: `SpeedProfile::capFromStart`, body outside the own lane only where the cap is reached; `SpeedProfile::build` back to its old signature (D10).
- [x] 1.4 Confirmation before a borrow on the caller's clock, station tolerance, re-plan with the oncoming lane in the confirming cycle; borrow start and back-in-lane events (D5, D9).
- [x] 1.5 Move-out candidates checked against the corridor to the end of the checked length plus their own S (D5).
- [x] 1.6 Slow down to the borrow speed from the first blocked plan (D11).
- [x] 1.7 Planning clearance: band check, first band-free candidate in walk order, else the fewest band poses; plain footprint for the held re-check and the obstacle stop (D12).
- [x] 1.8 Never off the road (D13): move-outs within `move_out_curvature_share` of the curvature limit; during a borrow the held trajectory kept while free and inside the corridor, else a stop on it; the fallback plan with a corridor stops before a pose further out of the corridor than the start (a road stop, not a blocked lane).
- [x] 1.9 On `add-sim-speed-profile`: rebased; the corridor candidates use `lateral_length_speed_mps` like version 1's; interactions with the obstacle hold, the stop approach and the back-up recovery checked (design).
- [x] 1.10 The way back keeps the clearance (D14): during a borrow a way back into the own lane with a pose in the band is refused and not counted; `PlanStats::way_back_band_refusals`, named in the plugin's debug line.
- [x] 1.11 A pass starts only into space the camera sees (D15): `scan_view.{hpp,cpp}` (a circle against a scan), a view check handed through `FrenetPursuit::step` to `FrenetPlanner::plan` (empty: no rule), only for the confirming plan, up to the first contact plus `view_beyond_contact_m`; `PlanStats::move_out_view_refusals`; `StepResult::waiting_for_view`.
- [x] 1.12 A pass blocked before the body left the lane is given up (D16): the borrow ends, the own lane's plan, a new confirmation; `StepResult::pass_given_up`; `LaneBorrowParams::give_up_blocked_move_out` (library only, for the tests that show the case without it).

### 2. Plugin and parameters

- [x] 2.1 Eighteen parameters with defaults in `config/follow_lane.yaml` (package default `lane_borrow: false`, `pass_clearance_m: 0.02`, `borrow_move_out_curvature_share: 0.8`); the defaults test covers them.
- [x] 2.2 Zones frame check on every path (one warning per frame); configure warnings for missing lane geometry or zones.
- [x] 2.3 Debug line with d_end, the corridor at the rover and the band count; INFO lines for a borrow start and for back in the lane (D8).
- [x] 2.4 Band footprint from the costmap's footprint (circle radius plus the clearance, or `padFootprint` for a polygon); a negative clearance is refused.
- [ ] 2.5 Optional candidates `MarkerArray` (D8): not done.
- [x] 2.6 D15 in the plugin: `borrow_view_scan_topic` (default empty: off, see 2.7; `/scan` switches it on), `borrow_view_max_range_m` 2.5, `borrow_view_max_age_s` 0.5, `borrow_view_beyond_contact_m` 0.22 in `config/follow_lane.yaml`; the newest scan under a mutex (subscription only with lane borrowing), the pose into the scan frame at the scan's stamp, the footprint's circumscribed circle; INFO lines while a confirmed pass waits for the view and when a pass is given up; the configure line names the rule. New dependency `sensor_msgs`.
- [x] 2.7 D15 off by default (lead's decision, 2026-12-10): the plugin default of `borrow_view_scan_topic` is the empty string, `config/follow_lane.yaml` documents it with the reason; the plugin tests of the view rule set the topic themselves. D16 stays on (not a parameter). Reason: in the closed loop with the camera no pass starts on the forward lane's half circles (0 of 12) and passes on the backward lane's half circles drop to 8 and 10 of 12; D16 alone keeps the body in the lane with both lanes blocked (12 of 12 given up, corners at most 0.141 m against the 0.19 m line face).

### 3. Launch

- [x] 3.1 `nav2_bringup.launch.py`: lane width, line width, oncoming side and junction zones from `lane_map.json` beside the route graph, only with `lane_borrow:=true`; nothing without a lane map; with it false the controller's parameter sources as before.
- [x] 3.2 `nav2_params_follow_lane.yaml`: `lane_borrow: false` until verified in the simulator.
- [x] 3.3 Launch argument `lane_borrow` (default false) in `nav2_bringup.launch.py`, passed through by `robot_bringup.launch.py`.

### 4. Tests

- [x] 4.1 Unit tests: corridor bounds and end offsets, corner model against the exact projection, zones as station intervals, the cost estimate, choice order, version 1's obstacle stop as fallback, checks with a free lane, the band's ranking, the early slow-down.
- [x] 4.2 Closed loop at 0.025, 0.037, 0.05 and 0.1 s: free lanes against version 1 (T2), passes on a half circle and a straight (T3, T4), in-lane offset with the clearance (T5), borrow when no in-lane offset is free (T5b), lane free only inside the band (T5c), refusals and stops with no contact and at version 1's stop point (T6 to T9), long boxes and boxes before a zone (T10), footprint already in contact, short-lived and jumping cells (D9), the room a move-out needs from standstill (hold and back-up).
- [x] 4.3 Planning time with 143 candidates and both footprints, both lanes blocked and the full band count, library and plugin (T11).
- [x] 4.4 Plugin with a real costmap: off by default, pass completes, zones in another frame, confirmation time on the node clock.
- [x] 4.5 Launch tests for the hall's zones and lane geometry, no lane map, the overlay off, the launch argument (T12).
- [x] 4.6 Clearance default against the largest tracking error during a pass, per control period.
- [x] 4.7 Late boxes from 0.5 m (rover settings to 2.0 m, simulator file to 2.5 m), four periods, two seeds: never off the road, never touching where the plain stop in the lane does not (D13, Findings 6). D13 (b) directly: a second box in the oncoming lane during a borrow; D13 (c) directly: the fallback's road stop in the planner.
- [x] 4.8 T13 at the simulator's speed profile as the plugin reads it from the files: free lanes as version 1, passes, both lanes blocked, late boxes; no contact, never off the road. Check length sweep by hand (disabled test).
- [x] 4.9 OpenSpec change validated with `--strict`.
- [x] 4.11 Camera model for the closed loop (`test/camera_model.hpp`): the costmap holds only what the camera has seen (+-40 degrees from 0.198 m ahead of base_link, 640 rays, 30 Hz, marks up to 2.5 m, near clip 0.3 m, occlusion, marks stay, costmap update every second cycle), the same scans answer the view check; a variant whose scan sees the oncoming box where the simulator did (+-36.5 degrees) and a variant with a view memory (run by hand).
- [x] 4.12 Both lanes blocked on the east half circle with the camera, rover settings and the simulator's: before D15/D16 (switch) and with them, each rule alone, version 1.
- [x] 4.13 One box with the camera and the rules: straight, forward and backward half circles, both settings, four periods, three seeds; the gap at the confirmation and at the borrow start; the room a move out needs with and without the view (bench); where the camera sees the oncoming lane (disabled diagnostic).
- [x] 4.14 D16 alone (a box appears in the oncoming lane as the move out starts), planner unit tests of D15, a borrow in progress not checked, the scan view geometry, plugin tests with a published scan (none, covering, not covering, the INFO line).
- [x] 4.10 D14: planner test (ways back inside the band refused, a band-free one taken, nothing refused in the own lane without a borrow); the second box 0.8 m beyond goes back only with the band free, no contact; late-box sweeps and T13 again, run by run against the build before D14.

## Simulator (later, in the main tree, after the scenario runner)

- [x] 5.1 Runner additions (add-driving-scenarios D10, design.md "Simulator checks: what the runner needs"): the `lane_borrow` session key (`start_sim_session.sh --lane-borrow`, `session.env` `LANE_BORROW`, scenario `session.lane_borrow`, `run_scenario.sh` starts with `--lane-borrow`), the stack's `FollowLane.lane_borrow` checked and recorded, `corner_offset`. Left out for a first check: `lane_deviation` with `except_road_s`, `max_speed_across`, `borrows`.
- [x] 5.2 Scenario files `pass_box_on_arc`, `both_lanes_blocked`, `no_pass_in_junction`, `no_pass_near_goal` (speed profile `sim`, lane goals up to 2.0 m/s; `lane_borrow: true`).
- [x] 5.4 The four in the simulator at the 2 m/s profile, one run each (2026-12-10). Before D16: `pass_box_on_arc` PASS, `no_pass_in_junction` PASS, `no_pass_near_goal` PASS with the flat local costmap layer (fix-local-costmap-stale-obstacles); `both_lanes_blocked` FAIL: the pass started while the oncoming box was outside the camera's view (45 degrees left, the scan covers 40), and the rover stopped across both lanes 0.12 m before it.
- [ ] 5.3 What the recoveries' costmap clear does with a rover beside a box (design Limits).
- [x] 5.5 With D16 on and D15 off (the default), one run each (2026-12-10): `both_lanes_blocked` PASS (stop in the own lane, base_link at most 0.031 m off the lane centre, largest corner offset left 0.119 m against 0.19 m, drives on in its lane after the boxes are taken away); `pass_box_on_arc` PASS (least clearance 0.212 m, largest corner offset left 0.493 m against 0.54 m, back in the own lane at 9.84 m of path).
- [ ] 5.6 D16 itself has not been seen in the simulator: in the `both_lanes_blocked` run of 5.5 no pass started at all (no "passing through the oncoming lane" and no "pass given up" line), so the oncoming box was known before the pass would have been decided, unlike in the run of 5.4. Whether the box is seen in time differs from run to run; D16 is shown in the closed-loop model and the unit tests only.
