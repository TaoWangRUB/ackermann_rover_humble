## Why

In the simulator at 1.5 m/s (2026-12-10, `add-sim-speed-profile` design S13) the rover ran
wide on the lap's 2.2 m arc: 15.5 cm lane deviation in one of two laps, over the 15 cm gate, so
the 2.0 m/s laps were not run. The cause is Nav2's collision monitor:

- On this command chain `angular.z` is a steering command, not a yaw rate. px4_bringup's
  RoverManual turns it into a steering angle per unit whatever the speed, and FollowLane
  therefore sends a steering command (`angular_output: "steering"`).
- The monitor reads `angular.z` as a yaw rate. Its approach model projects the footprint along
  (v, w) and, when it slows the rover, it scales `linear.x` and `angular.z` by the same ratio.
  Measured on the arc: 1.48 m/s scaled to 0.62-0.74 m/s and the steering command from 0.36-0.44
  to 0.15-0.22, so the rover steered about half as much as asked and ran wide. The projection
  was wrong as well (a radius of about 4 m for the 2.2 m arc at 1.48 m/s, too tight at 0.30 m/s).

## What Changes

- **A steering adapter around the collision monitor** (`monitor_steering_adapter`, C++ node and
  component in `ackermann_nav2_bringup`), the same on the rover and in the simulator:
  - to the monitor: `linear.x` unchanged, `angular.z` = the yaw rate the rover really turns at,
    `v * tan(steering angle) / wheel_base`, with the steering angle the drive makes of the
    command (per unit, limited to full lock, mirrored while reversing as RoverManual does it);
  - from the monitor: the monitor's `linear.x`, the newest steering command unchanged in
    `angular.z` (0 if it is older than 0.5 s, wall time), the monitor's header.
  The monitor decides the speed and never changes the steering.
- **Wiring** in `nav2_bringup.launch.py`, composed and not: `cmd_vel_smoothed` -> adapter ->
  `cmd_vel_monitor_in` -> collision_monitor -> `cmd_vel_monitor_out` -> adapter -> `cmd_vel`.
  On by default; `monitor_speed_only:=false` restores today's chain. The geometry is FollowLane's
  (`nav2_params_follow_lane.yaml`), read by the launch file; full lock and the timeout are in
  `nav2_params.yaml` (`monitor_steering_adapter`).
- **Tests**: the two mappings (forward, mirrored reverse, zero speed, saturation, stale command,
  a scaled speed keeps the steering, agreement with RoverManual's own mapping), the node between
  a stand-in monitor that halves both components, and the launch wiring in every variant.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: the collision monitor limits the speed only; the steering command reaches the
  drive unchanged.

## Impact

- Code: `src/ackermann_nav2_bringup` (new node, launch argument, `nav2_params.yaml` section,
  tests).
- Topics: `/cmd_vel_smoothed` and `/cmd_vel` keep their meaning and their writers' types;
  `/cmd_vel` stays the drive's input. New: `/cmd_vel_monitor_in` (a true twist) and
  `/cmd_vel_monitor_out`. One more hop between the smoother and the drive (same process when
  composed; one callback per message, no timer; CPU not measured).
- Real rover: the monitor still slows and stops the rover; while it does, the wheels keep the
  controller's steering instead of a scaled one. Not yet checked in the simulator or on the
  rover (tasks 3.x).
