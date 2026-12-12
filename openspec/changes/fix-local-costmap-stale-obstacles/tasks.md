# Local costmap: a cleared obstacle is cleared (task tracker)

## 1. Change
- [x] 1.1 `nav2_params.yaml` and `nav2_params_rpp.yaml`: local costmap `obstacle_layer` (`nav2_costmap_2d::ObstacleLayer`) in place of `voxel_layer`, same `/scan` source settings.
- [x] 1.2 Unit test `test_local_costmap_takes_the_scan_with_a_flat_layer` (both files).

## 2. Checks
- [x] 2.1 Simulator, 2 m/s profile, `no_pass_near_goal`, one run each (2026-12-10): with the VoxelLayer the rover stood for 97 s of simulated time after the box was deleted and the goal aborted; with the ObstacleLayer in a new session the goal succeeded, the act ended 3.7 s after the box was deleted (16.1 s in all), every verdict PASS. Largest tilt in that run 3.4 degrees.
- [x] 2.2 colcon test green: ackermann_nav2_bringup (104 tests). Simulator with the flat layer, 2 m/s profile, one run each (2026-12-10): `pass_box_on_arc` PASS (the pass still relies on the costmap's memory of the box: least clearance 0.185 m), `no_pass_in_junction` PASS (moved again 0.40 s after the box was deleted), one lap PASS (no obstacle line of the controller, lane deviation at most 4.8 cm).
- [ ] 2.3 Rover: one stop before an obstacle that is then taken away (the rover drives on); not yet done.
