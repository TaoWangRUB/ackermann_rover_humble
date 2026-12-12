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

- Not run on the rover yet.
- CPU on the Jetson not measured (one more node when not composed).

## Simulator findings (2026-12-10, simulator speed profile, laps at up to 2 m/s)

Measured by an agent with a probe on all five command topics and the odometry transform (two
laps, A: as committed, B: the monitor's `base_shift_correction` set to False for that session
only); evidence in the work notes (`step7/delay/`). Reviewed by the lead against the analysis
files.

**The adapter does what it should.** It forwards every message in both directions (801 of 801
in, 511 of 511 out in lap A) and adds about 0.1 ms each way.

**The monitor holds every command until the transform for "now" exists.** With
`base_shift_correction: True` it moves the scan's points to the rover's pose at the current
time, which needs the odom -> base_link transform at that time. That transform arrives with the
next odometry sample: every 40 ms of simulated time in the simulator (25 Hz, measured), every 33 ms on
the rover by the relay's setting (30 Hz; not measured on the rover). The command waits for it, and commands that arrive meanwhile replace each
other.

| | A: correction on | B: correction off |
|---|---|---|
| monitor in / out (messages while driving) | 801 / 511 | 1114 / 1114 |
| `/cmd_vel` rate, wall | 12.7 Hz | 19.9 Hz |
| controller command -> `/cmd_vel`, simulated time, median / 95 % / largest | 53 / 80 / 105 ms | 6 / 17 / 24 ms |
| controller commands that never reached `/cmd_vel` | 11 of 374 | 0 of 533 |

509 of the 511 outputs of lap A were written within 20 ms after a transform arrived. The parts
of the monitor's code that do the lookup were not available to read (headers only); the
mechanism is inferred from the headers and proven by the A/B.

Decision (lead): the correction stays on for now. In simulated time the wait is one transform
period (about 40 ms), the same order as on the rover (33 ms), and FollowLane's latency
compensation (0.10 s) was tuned with it. Switching it off removes about 45 ms of delay but the
monitor then places an obstacle farther away by speed x scan age (0.1 to 0.2 m at 2 m/s in the
simulator, 2 to 3 cm at the rover's 0.30 m/s). Open, not tested: a faster odometry transform
in the simulator (the relay sends 25 Hz of Gazebo's 50 Hz), which would halve the wait and
keep the correction.

Note on reading simulator timing: controller and smoother run on wall-clock timers (10 and
20 Hz measured in wall time).
At a real-time factor of 0.3 to 0.5 the controller's 10 Hz are 20 to 33 Hz of simulated time,
so the simulator runs the control loop two to three times as often per metre driven as the
rover will. The 0.1 s control period of the closed-loop model tests is the rover's case.

**Approach slow-downs on a lap without obstacles are real objects.** The monitor projects the
current speed and yaw rate as a fixed arc for `time_before_collision` 1.2 s: at 2 m/s that is
2.4 m, nearly straight, while the lane turns. On the hall it reaches course markers that stand
just outside the lanes (markers 19 and 20 across junction J2, marker 13 outside the west half
circle): 4 events in lap A, 2 in lap B, each 0.1 to 0.2 s of simulated time, speed reduced by
8 to 16 %, never a stop. It grows with speed. Open: a shorter `time_before_collision` at the
simulator's speed, or leave it. (Measured with the costmaps' footprint of that day, the 0.22 m
circle, padded to a 16-gon of 0.23 m. Since 2026-12-11 the published footprint is the body's
outline grown by 0.05 m (add-lane-borrow-pass D6): 0.287 m ahead, 0.137 m to the sides instead of
0.23 m, so the projected shape reaches 0.057 m further ahead and 0.093 m less far to the sides;
the marker events are to be measured again.)
