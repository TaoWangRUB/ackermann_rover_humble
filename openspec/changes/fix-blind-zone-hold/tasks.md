# Blind-zone hold: task tracker

## 1. Facts
- [x] 1.1 Simulated camera (-inf below 0.30 m axial, see-through below about 0.23 m), real D435i (NaN below about 0.13-0.15 m at 640x480), depthimage_to_laserscan, Nav2's handling of NaN / -inf / +inf, readers of `/scan`, the lane trees' recoveries (design, Facts).
- [x] 1.2 What cleared the walker's cells, from the recording (design, Facts 5).

## 2. Rule and node
- [x] 2.1 `BlindZoneHold` without ROS (`blind_zone_hold.hpp`): start, follow, release, timeout.
- [x] 2.2 `BlindZoneHoldNode` component and executable `blind_zone_hold`: one held scan per scan, `enabled` at run time, INFO on start and end, WARN on timeout.
- [x] 2.3 Parameters in `nav2_params.yaml` and `nav2_params_rpp.yaml`; both costmaps marking-only source, collision monitor second source.
- [x] 2.4 `nav2_bringup.launch.py`: started in every variant, composed and not.

## 3. Tests
- [x] 3.1 `test_blind_zone_hold` (16), `test_blind_zone_hold_node` (5, ROS domain 73), `test_blind_zone_hold_launch` (14).
- [x] 3.2 Replay of `probe4_P3_near.json` and `probe4_P3_follow.json` (`blind_zone_replay`); model replays of the lane-borrow passes (no scans recorded).
- [x] 3.3 colcon test `ackermann_nav2_bringup`: 142, 0 failures.

## 4. Simulator and rover
- [x] 4.1 Simulator: `crossing_box_nearside` 3 runs; watch `blind_zone_hold` "holding ... rays" at about the walker's 0.30 m, `/scan_blind_zone_hold`, the local costmap at the walker, FollowLane staying stopped until "hold over", min clearance. Run 2026-12-11 with the new camera (design, In the simulator): PASS (not valid), FAIL tilt 7.85 deg (valid), FAIL BackUp and corner 0.1913 m (indicative); one hold (0.15-0.28 m, 1.3 s, while standing); every stop from FollowLane's costmap check, 0.4 to 0.7 m before the walker; a lethal cell beside the nose kept the rover 23 s until the BackUp.
- [x] 4.2 Simulator: the lane-borrow passes and `stop_for_box` / `both_lanes_blocked` unchanged (no hold during a completed pass; holds end by a BackUp or the box taken away). 2026-12-11: old camera, a hold at each of 6 stops before a box, each ended by the box taken away or a BackUp; new camera, no hold in 13 lane-borrow runs (8 completed passes, 5 waits, two close stops; `stop_for_box` ran only with the old camera).
- [x] 4.3 Simulator: `enabled` false reproduces the old behaviour. 2026-12-11, one run (indicative): no hold line; FAIL min clearance 0.018 m and a 25 s deadlock with the runner's walker halt; the stop came from FollowLane as with the hold on, so the run shows no difference the hold makes.
- [x] 4.4 Simulated camera's near range as the D435i (design D7), then 4.1 again. e996ec8: least depth 0.15 m (image clip 0.05 m); box table of both cameras in the design: valid down to 0.16 m (error <= 0.3 mm), -inf from 0.14 m, nothing of the rover; the hold starts only inside about 0.15 m. 4.1 ran with it.
- [ ] 4.5 Rover: stop before a box nearer than 0.15 m, take it away; NaN regions (black surface, glare) start no run; CPU on the Xavier.
