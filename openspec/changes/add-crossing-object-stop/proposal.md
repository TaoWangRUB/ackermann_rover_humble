## Why

Both crossing scenarios of the suite fail in PX4's speed and rate mode (round 6, 2026-12-12,
four runs): the rover touches the walker at 0.6-0.7 m/s. Measured from the stored runs: the
lane controller and the collision monitor react only 0.25-0.35 s after the walker's near face is
inside the band the footprint sweeps (0.137 m either side of the lane centre), with base_link
0.3-0.5 m before the walker and the rover still at 2.0 m/s. The walker has then been walking
toward the lane in the depth scan's view for about a second. Nothing in the stack uses that:
FollowLane and the collision monitor look at where obstacles are, not where they are going. No
drive stops from 2 m/s in 0.3 m; round 5 passed some of these runs only because the earlier
simulated drive stopped almost on the spot.

## What Changes

- **FollowLane stops for an object that is coming into its path.** A new watch (`run_out_watch`
  in frenet_pursuit_controller) follows the scan's hits beside the lane ahead, from scan to
  scan, in the costmap's frame. An object whose gap to the swept band shrinks steadily, and that
  would enter the band before the rover has passed it, puts a stop line across the road at its
  station: FollowLane plans its obstacle stop before that line, holds there, and drives on when
  the object has crossed, stands or goes away. Lane borrowing does not go round a stop line.
- **Off by default** (`run_out_watch: false` in the package; the rover's files unchanged). On in
  the simulator's 2 m/s profile (`nav2_params_sim_speed.yaml`).
- **Tests**: the watch alone (a walker, a standing box seen from a moving camera, an object going
  away, a jump of the map-to-odom transform), the closed loop with the camera model (a moving
  box added to the test's obstacles), and the two crossing scenarios in the simulator.

Not in this change: a lower speed beside what hides a walker (a caution speed past parked
objects), objects coming along the lane (oncoming traffic), the collision monitor.

## Impact

- `src/frenet_pursuit_controller`: new `run_out_watch.{hpp,cpp}`, the plugin feeds it the scans
  it already queues for the view rule and adds the stop line to its collision test; new
  parameters; tests.
- `src/ackermann_nav2_bringup/config/nav2_params_sim_speed.yaml`: the watch on.
- `src/driving_scenarios/scenarios/crossing_box_*.yaml`: the headers' numbers (the band is the
  footprint's since 2026-12-11, not the 0.22 m circle's).
- Spec: `navigation`.
