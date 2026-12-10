# Collision monitor limits the speed only: task tracker

## 1. Adapter
- [x] 1.1 Pure mappings `monitor_steering.hpp` (`wheelAngle`, `yawRateOf`, `steeringToDrive`), derived from RoverManual's `map_cmd_vel`.
- [x] 1.2 Node and component `MonitorSteeringAdapter` (`monitor_steering_adapter`): one message out per message in, steady-clock timeout, TwistStamped on all four topics.

## 2. Wiring
- [x] 2.1 `nav2_bringup.launch.py`: argument `monitor_speed_only` (default true), adapter in both variants, monitor moved onto `cmd_vel_monitor_in` / `cmd_vel_monitor_out`, geometry from FollowLane's file (and the speed profile), mirror from `reversible_drive`.
- [x] 2.2 `nav2_params.yaml`: section `monitor_steering_adapter` (full lock 1.0, timeout 0.5 s).
- [x] 2.3 Readers of `/cmd_vel_smoothed` and `/cmd_vel` checked (design, "Readers of the topics").

## 3. Tests
- [x] 3.1 Unit tests `test_monitor_steering` (forward, mirrored reverse, zero speed, saturation, stale command, scaled speed keeps the steering, agreement with RoverManual's mapping).
- [x] 3.2 Node test `test_monitor_steering_adapter` on ROS domain 72 (localhost only) with a stand-in monitor that halves both components: half the speed, the full steering, the monitor's header; stale and missing steering; parameter checks.
- [x] 3.3 Launch test `test_monitor_steering_launch`: chain closed from `cmd_vel_nav` through the adapter and the monitor to `cmd_vel` (separate, composed, forward-only, lanes); switched off = the old chain and the monitor's old parameters; FollowLane's geometry.
- [x] 3.4 colcon test green: ackermann_nav2_bringup, frenet_pursuit_controller, robot_bringup, driving_scenarios.

## 4. Simulator and rover (open)
- [ ] 4.1 Simulator: laps at 1.5 and 2.0 m/s with approach events; `/cmd_vel.angular.z` equals `/cmd_vel_smoothed.angular.z` while `/cmd_vel.linear.x` is scaled; lane deviation within the gate.
- [ ] 4.2 Simulator: `monitor_speed_only:=false` reproduces the old behaviour (steering scaled).
- [ ] 4.3 Rover: one short drive towards an obstacle (stop still works); CPU of the adapter on the Xavier.
