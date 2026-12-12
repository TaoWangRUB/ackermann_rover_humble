# FollowLane stops for an object coming into its path: task tracker

## 1. Facts
- [x] 1.1 The crossing runs of suite round 6 rebuilt from their samples: band entry, first braking, closest point (design, Facts).
- [x] 1.2 What other stacks do, checked against their documentation (design).
- [ ] 1.3 In the simulator: from which distance the scan first shows the walker, and how steady a standing box's nearest hit is while the rover approaches (probe, before the watch is trusted).

## 2. The watch
- [ ] 2.1 `run_out_watch.{hpp,cpp}`: hits beside the band, groups, tracks in the costmap's frame, the gap's slope with the cycle's transform, entry against passing time, stop lines with their hold (design D1-D5). No ROS types.
- [ ] 2.2 gtests of the watch alone: a walker at 0.15 m/s (line within 0.35 s of its first scan), a standing box from a moving camera on a straight and in a curve (no line), an object going away (no line), a 0.03 m jump of the transform (no line), a walker that stops beside the band (line gone after the hold).

## 3. The plugin
- [ ] 3.1 Parameters (`run_out_watch`, `run_out_scan_topic`, `run_out_range_m`, `run_out_width_m`, `run_out_window_s`, `run_out_min_time_s`, `run_out_min_speed_mps`, `run_out_time_margin_s`, `run_out_horizon_s`, `run_out_hold_s`), the scan subscription shared with the view rule, the stop lines in the collision test and the band test, a log line when a line is set and when it goes.
- [ ] 3.2 Plugin tests: defaults (off, no subscription), on with lane borrowing off and on.
- [ ] 3.3 Closed loop with the camera model: a moving box in `test/obstacles.hpp` and the camera model (marks follow the box); the two crossing scenarios' geometry at 2.0 m/s with the delay chain: no contact, clearance at the stop, drive-on time; laps and the lane-borrow gates unchanged with the watch on.

## 4. The simulator (PX4's speed and rate mode)
- [ ] 4.1 `nav2_params_sim_speed.yaml`: the watch on; the launch test that pins the file.
- [ ] 4.2 The two crossing scenarios, three runs each; their headers' numbers corrected for the footprint's band.
- [ ] 4.3 No false stop: three laps, `pass_box_on_straight`, `pass_box_on_arc`, `both_lanes_blocked_then_clear`, `follow_slow_box`, `box_appears_after_curve`.
- [ ] 4.4 Record the round in add-driving-scenarios design.
