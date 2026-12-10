## Context

Command chain (all `geometry_msgs/TwistStamped`): controller_server (`FollowLane`, or MPPI
`FollowPath` in free space) -> `cmd_vel_nav` -> velocity_smoother -> `cmd_vel_smoothed` ->
collision_monitor -> `cmd_vel` -> px4_bringup `rover_manual_mode`. The monitor runs one polygon,
`FootprintApproach` (action `approach`, `time_before_collision` 1.2 s, step 0.1 s).

### Measured facts (simulator, 2026-12-10, `add-sim-speed-profile` design S13)

1. RoverManual (`px4_bringup/include/px4_bringup/rover_manual_mapping.hpp`, `map_cmd_vel`) sets
   PX4's normalised steering `s = clamp(-angular.z / max_steering_rate, -1, 1)` whatever the
   speed (curvature for +0.3 at 0.31 m/s 0.550 1/m, at 0.46 m/s 0.557 1/m), mirrored (`s = -s`)
   while reversing with a bidirectional ESC. FollowLane therefore runs with
   `angular_output: "steering"`, `wheel_base_m` 0.174, `steering_per_angular_command` 0.36.
2. Laps at 1.5 m/s (lap cap 1.5): run 1 15.5 cm lane deviation (max), run 2 5.7 cm. Collision
   monitor approach events in both runs (18:30:20-18:30:42 and 18:31:38-18:31:56 wall), on the
   arc and on the leg back to the start; at 1.0 m/s five short ones (< 1 s).
3. During approach the monitor scaled `linear.x` and `angular.z` by the same ratio: 1.48 m/s to
   0.62-0.74 m/s and the steering command 0.36-0.44 to 0.15-0.22 on the arc (ratio about 0.5).
   The controller wound its own command up to compensate.
4. The monitor's projection treats `angular.z` as a yaw rate: 0.37 at 1.48 m/s is a radius of
   about 4 m against the arc's 2.2 m, so the projected footprint leaves the curve towards the
   outer markers and walls; at 0.30 m/s the same command is a radius of 0.8 m, too tight.

Logs: the lead's scratchpad `step7/phaseb/` (b2_cap1.5.log, b2_cap1.5b.log).

## Goals / Non-Goals

- Goal: the monitor projects the path the rover really drives and limits the speed only; the
  steering command reaches the drive unchanged. Same node on the rover and in the simulator.
- Non-goals: no change to PX4, to RoverManual's mapping, to the monitor's polygons or to the
  monitor itself (stock binary package); no new timers or state beyond the newest command.

## Decisions

### D1. An adapter on both sides of the monitor (decided by the lead)

`monitor_steering_adapter` (`ackermann_nav2_bringup::MonitorSteeringAdapter`, rclcpp component
and executable):

- `command_in_topic` (`cmd_vel_smoothed`) -> `monitor_in_topic` (`cmd_vel_monitor_in`): the
  message with `angular.z` = `yawRateOf(v, u)`; the newest `u` and its arrival time (steady
  clock) are kept.
- `monitor_out_topic` (`cmd_vel_monitor_out`) -> `command_out_topic` (`cmd_vel`): the monitor's
  message (header, `linear.x`) with `angular.z` = the newest `u` if it is at most
  `steering_timeout_s` (0.5 s) old, else 0.

One message out per message in, in both directions; no timer. The monitor's own behaviour when
its input stops (zero commands for `stop_pub_timeout` 2 s) reaches the drive with straight wheels
once the newest command is older than the timeout.

Alternatives not taken: patching or replacing the monitor (it is a binary package and its
approach model is otherwise right for a true twist); converting in the controller (MPPI and the
behaviours also pass through, and the monitor would still scale the steering).

### D2. The yaw rate the rover really turns at (derived from RoverManual)

PX4's steering `s` (+1 = full right) is a wheel angle of `-s * delta_max` (CCW positive), and
`delta_max = steering_per_command * max_steering_command`, because RoverManual reaches full lock
at `|u| = max_steering_rate`. So, with `u_c = clamp(u, -max_steering_command, max_steering_command)`:

- forward: `delta = steering_per_command * u_c`;
- reversing with the mirror (bidirectional ESC = `reversible_drive`): `delta = -steering_per_command * u_c`;
- yaw rate (bicycle model, rear axle reference, valid for v < 0):
  `w = v * tan(delta) / wheel_base`, 0 at v = 0.

Reversing with the mirror gives `w = |v| * tan(k u) / L`: a positive command turns the rover to
the left in both directions, which is what the mirror is for. Without the mirror (forward-only
ESC) RoverManual does not move for v < 0; Nav2's `min_velocity` is then 0 and v < 0 does not
occur; the adapter gives the unmirrored geometric value. A non-finite command is straight wheels
and a non-finite speed a yaw rate of 0, as in RoverManual. The test `MatchesTheDrivesMapping`
composes RoverManual's own `map_cmd_vel` (header from the source tree) with this wheel-angle
rule and checks the adapter against it over speeds and commands, both ESC types.

The speed in the twist is the command's, not the speed RoverManual really drives below its
minimum throttle or inside its dead band: the monitor needs the path's curvature
(`tan(delta) / L`), which the twist carries exactly; its time to collision then uses the
commanded speed, as today.

This applies to MPPI (free space) as well: the drive turns every `angular.z` into a steering
angle per unit, whichever controller sent it, so the adapter describes what the rover does in
both cases.

### D3. Where the numbers come from

- `wheel_base_m`, `steering_per_command`: FollowLane's `wheel_base_m` and
  `steering_per_angular_command` from `config/nav2_params_follow_lane.yaml` (and from
  `speed_params` if a profile sets them), read by `nav2_bringup.launch.py`
  (`monitor_steering_params`). One place; the launch test checks the adapter gets them.
- `mirror_when_reversing`: the launch argument `reversible_drive` (the same argument gives
  RoverManual its `bidirectional_esc`).
- `max_steering_command` (1.0, RoverManual's `max_steering_rate` on the rover and in the
  simulator) and `steering_timeout_s` (0.5): `nav2_params.yaml`, section
  `monitor_steering_adapter`.
- Topics: the adapter's outer topics are the monitor's `cmd_vel_in_topic` / `cmd_vel_out_topic`
  from the parameter file; the launch file gives the monitor `cmd_vel_monitor_in` /
  `cmd_vel_monitor_out` as a dictionary (dictionaries win over the YAML files, see
  `add-sim-speed-profile` S13).

### D4. Package

`ackermann_nav2_bringup`: it is the Nav2 bringup's C++ package, owns the launch file, the
monitor's configuration and FollowLane's drive numbers, and already builds nodes and plugins.
`px4_bringup` holds the drive mapping but must not change and pulls in PX4's messages;
`frenet_pursuit_controller` is one controller of several that pass through the monitor.

### D5. Switch

`monitor_speed_only` (default `true`). `false`: no adapter, the monitor keeps the parameter
file's topics (`cmd_vel_smoothed` -> `cmd_vel`), the chain as before this change.

### Readers of the topics

- `/cmd_vel`: rover_monitor's ego view (`ego.cmd_vel_topic`) and telemetry publisher, the
  driving scenarios' `rover.py` (publishes a zero twist on disarm), `rover_manual_mode`: the
  adapter publishes TwistStamped there as the monitor did; unchanged.
- `/cmd_vel_smoothed`: read only by the adapter now (and `scripts/verify_cmd_vel_chain.sh`,
  which checks it is published); no docking server is launched.
- `/cmd_vel_nav`: rover_monitor's aggregator; unchanged.

## Risks / Open

- Not run in the simulator or on the rover yet (the lead runs laps at 1.5 and 2.0 m/s, task 3.1).
- The monitor now projects the real, tighter curve at speed; whether that triggers approach
  events more or less often on the lap is not known.
- CPU on the Jetson not measured (one more node when not composed).
