## Context

Labels below: **measured** (simulator runs of 2026-12-11, evidence in
`log/scenario_checks/mode1/`, notes `log/scenario_checks/mode1/NOTES.md`), **code** (read in the
source named), **reading** (mine, not proven).

### Facts

1. **px4_bringup's Rover Speed Rate node (code, `rover_speed_rate_mode.hpp`).** linear.x goes to
   `RoverSpeedSetpoint.speed_body_x`, -angular.z to `RoverRateSetpoint.yaw_rate_setpoint` (ENU to
   NED), clamped to `max_yaw_rate` 1.5 rad/s; `cmd_vel_timeout` 2 s; the setpoint type enables
   velocity, rates and allocation control. It takes no `reversible_drive` and no drive calibration.
2. **PX4's Ackermann speed and rate controllers (code, PX4-Autopilot `rover_ackermann`).** Speed:
   setpoint clamped to `RO_SPEED_LIM` (2.5), feed-forward `v / RO_MAX_THR_SPEED` + PID on PX4's own
   body speed (0 below `RO_SPEED_TH`); no slew with `RO_ACCEL/DECEL_LIM` -1 (the session's).
   Rate: the speed in the feed-forward is the throttle times `RO_MAX_THR_SPEED`, not the estimate;
   the yaw rate is limited to what the steering can do at that speed and to `RO_YAW_RATE_LIM`,
   slewed by `RO_YAW_ACCEL_LIM`; the PID acts only when driving forward; at speed 0 the steering is
   0. In reverse the feed-forward's sign flips with the speed: the wheels are mirrored by
   construction. Measured yaw rate below `RO_YAW_RATE_TH` (3 deg/s) reads 0.
3. **Nav2's collision monitor (code, Jazzy 1.3.11 `types.hpp`).** `Velocity::operator*` scales
   x, y and the angular rate by the same ratio; the approach action uses it to slow the rover and
   projects the motion with angular.z as a yaw rate.
4. **The steering adapter (code, `monitor_steering.hpp`).** It reads angular.z as a RoverManual
   steering command, gives the monitor the yaw rate `v tan(0.36 u) / 0.174`, and after the monitor
   puts the newest angular.z back unchanged with the monitor's speed.
5. **What else assumed RoverManual in the simulator path (code).** rover_monitor's verdict follows
   only `readiness.drive_mode_name` ("RoverManual") and drops every other mode's status; its ego
   view converts angular.z as a steering command; the scenario runner read RoverManual's parameters
   and took its speed dead band for the drive watch; the session waited for `/rover_manual_mode`.
6. **The simulated steering before this change (measured, plant3).** Joints limited to 1 rad/s by
   the URDF, P-only force controller (gain 10): settled 0.010-0.015 rad off the command.

## Decisions

### D1. The session's drive mode is an option with a default, recorded everywhere

`start_sim_session.sh --drive-mode speed_rate|manual`, default `speed_rate` (the user's rule). The
option sets px4_bringup's `mode_type`, the node stage 7 waits for (`/rover_speed_rate_mode` or
`/rover_manual_mode`), the mode name in the stage-5 failure text and the summary, a warning when the
readiness verdict names another mode, and `DRIVE_MODE` in `session.env`. `drive_calibration`
(RoverManual's full-throttle speed) goes to px4_bringup only in manual mode; `--fast-wheels` stays
for both, because PX4's `RO_MAX_THR_SPEED` follows the wheel range. The start refuses to run on an
install space whose launch files have no `drive_mode` argument.

### D2. One launch argument, `drive_mode`, from robot_bringup to Nav2 and rover_monitor

A second, hand-edited parameter file would duplicate the FollowLane overlay and drift. The argument
(manual | speed_rate, default manual) changes exactly what depends on the meaning of angular.z:

- FollowLane `angular_output`: `yaw_rate` with speed_rate. It is rewritten in the overlay file
  itself (RewrittenYaml), not given as a dictionary: the controller server's dictionary arrives as
  a `/**` file, which the overlay's own entry would beat (the same reason as lane_borrow).
- The collision monitor path (D3).
- rover_monitor: `readiness.drive_mode_name` and `ego.cmd_angular_is_steering`.

px4_bringup is started separately (its `mode_type` is the session's choice); robot_bringup's old
`px4_mode_type` argument is unused and was left alone.

### D3. The collision monitor without the adapter in speed and rate mode

The adapter exists because RoverManual turned angular.z into a wheel angle whatever the speed, and
the monitor scaled that steering command down with the speed (Fact 4). With yaw-rate commands the
adapter would be wrong twice: it would give the monitor `v tan(0.36 w) / 0.174` instead of w, and
it would put the unscaled yaw rate back while the monitor lowers the speed, a tighter curve than
commanded. The monitor alone scales speed and yaw rate by one ratio (Fact 3), so the curvature
`w / v` stays, and its approach projection reads the yaw rate correctly. `monitor_speed_only` is
therefore `auto` by default (true with manual, false with speed_rate) and `true` with speed_rate is
refused at launch.

### D4. The other controllers already send yaw rates

MPPI (free space, `FollowPath`), Nav2's behaviours (BackUp sends a speed and no turn) and
`DriveOnHeading` send angular.z as a yaw rate (Nav2's convention). Under RoverManual that yaw rate
became a wheel angle of 0.36 rad per rad/s (`max_steering_rate` 1.0, measured 0.32-0.45) whatever
the speed: right only near 0.48 m/s (`v tan(0.36 w)/0.174 = w` there), under-steered below and
over-steered above, which is why `yaw_goal_tolerance` was loosened to 0.6 rad. With Rover Speed
Rate the yaw rate they ask for is the one PX4 closes; nothing in their parameters changes here.

### D5. Scenario results name the drive mode

`driving_scenarios` reads `DRIVE_MODE` from `session.env` (missing = manual: such a file was
written when every session ran RoverManual). `result.json` gets `drive_mode` and
`drive_mode_name` (also for a NOT RUN with a session), the console table a "drive mode:" line,
the stack summary the mode's own parameter (RoverManual `max_speed` or Rover Speed Rate
`max_yaw_rate`), and the runner reads the parameters of the node that runs. RoverManual's speed
dead band raises the drive watch's least command only in manual mode (PX4's speed loop drives any
speed). run_scenario.sh prints the mode; it is not a fit criterion (no scenario names one).

### D6. The rover unchanged

The rover boots RoverManual (`rover-px4-bringup.service.in mode_type:=manual`) and its units give
no `drive_mode`. Checked: without `drive_mode`, every Nav2 node's merged parameters in six rover
variants (free space, lanes, lanes with lane borrowing, composed, forward only, rpp) are identical
to HEAD 94b690c's launch file; rover_monitor's nodes get the same values (two keys now also come as
a dictionary, with the values `rover_monitor.yaml` sets); the FollowLane overlay parses identical
(only a comment changed) (measured, `log/scenario_checks/mode1/param_compare.py`). Left for the
rover, not changed: the boot units, `start_jetson_session.sh`, the Control Center's fallback name
`DEFAULT_MODE = 'RoverManual'` and its note "The rover session starts RoverManual"
(`control_center/ui`), `activate_rover_manual.sh`, the rover_units health feed and supervisor
policy, `px4_bringup`'s RoverManual calibration.

### D7. The simulated steering: a hobby servo

The user's instruction (2026-12-11 17:15): the simulated steering gets the speed of a hobby servo
for a rover this size; PX4's side is tuned first, the planning side after.

**Speed: 5 rad/s at the wheel, the lead's estimate, not measured on the rover.** Sources the lead
collected: Power HD-1810MG mini servo, manufacturer datasheet, 0.16 s per 60 deg at 4.8 V and
0.13 s at 6.0 V without load; Traxxas 2080 (stock steering servo of Traxxas' 1/16 trucks) 0.11 s
per 60 deg at 6 V (retailer and database figures); EMAX ES08MA II 0.12 / 0.10 s (retailers); the
rover's own PX4 parameter file carries a commented `RA_STR_RATE_LIM 400` deg/s (0.15 s per 60 deg).
Taken: 0.13 s per 60 deg = 8.1 rad/s at the horn, x 0.76 for the linkage (horn about +-45 deg to
wheels +-0.6 rad, the rover's `RA_MAX_STR_ANG`), x 0.8 under load = 5 rad/s. Set as the velocity
limit of both steering joints (was 1 rad/s).

**Hold: a force PID chosen from the joint's dynamics, checked with data (measured, four
sessions).** The installed gz-sim 8.11.0 JointPositionController reads `p_gain i_gain d_gain i_max
i_min cmd_max cmd_min cmd_offset use_velocity_commands` (strings of the plugin; source gz-sim8
`JointPositionController.cc`). Tried in order:

| controller | result (servo check at 1 m/s, +-0.12 and +-0.9 rad/s steps) |
|---|---|
| velocity commands (`use_velocity_commands`, `cmd_max` 5) | exact while the command is steady, but when PX4's command reverses within 10-20 ms the joints left it by up to 0.25 rad while Gazebo's true yaw rate showed no such wheel angle: rejected |
| P 30, I 10 (cap 0.1 N m), D 0.02 | no ringing; joints 0.005-0.007 rad off after each move, sign of the last move |
| P 30, D 0.02, no I | the same offset: a hysteresis torque of about 0.18 N m while rolling, not windup |
| **P 30, I 200 (cap 0.25 N m), D 0.02, torque cap 3 N m** | taken: segment means 0.0000-0.0025 rad, 0.0005 in a 0.9 1/m turn at 1 m/s, 0.0008 standing; joints 6-9 ms behind the command at 90 % of a step, 5 rad/s while slewing, no ringing |

Gains from the axis' inertia (steering link 1.8e-6 + wheel 2.04e-5 kg m2, about 2.2e-5) and the
1 ms step: P dt^2 / I = 1.35 and D dt / I = 0.9, inside the stable range of an explicit step
(P dt^2 / I below 4 - 2 D dt / I = 2.2), damping ratio about 0.4. A higher P for the 0.005 rad
target would have stood near that limit; the I term takes the steady torque instead (windup at
most 0.25 / 30 = 0.008 rad, gone in about 0.2 s; 0.005 rad measured 0.3 s after a full reversal).
The joints exceed 5 rad/s briefly a few times (7-13 rad/s for one or two samples; the velocity
limit is a soft constraint).

## Baseline of PX4's loops and the laps (measured 2026-12-11, before any tuning)

Session with the new default, the servo steering of D7, PX4 parameters as the session sets them
(`RO_SPEED_P` 0.1, `RO_SPEED_I` 0.01, `RO_YAW_RATE_P` 0.25, `RO_YAW_RATE_I` 0.01,
`RO_YAW_RATE_CORR` 1, `RO_YAW_RATE_TH` 3 deg/s, `RA_MAX_STR_ANG` 0.5236, `RA_STR_RATE_LIM` 360,
`RO_MAX_THR_SPEED` 2.31). Commands on `/cmd_vel` (the mode node's input; no Nav2 goal, no collision
monitor in the path, which cut 45-93 % of the 2 m/s runs of the open-loop test); free running,
real-time factor 0.29-0.65. Three repeats of each run; mean (min..max); times in sim seconds from
the command's publication; truth from Gazebo's pose.

The chain (measured): `vehicle_control_mode` velocity and rates enabled; PX4 publishes
`rover_speed_status`, `rover_rate_status`, `rover_throttle_setpoint` (0.3 m/s -> 0.130 =
0.3 / 2.31) and `rover_steering_setpoint`; the mode node publishes only
`/fmu/in/rover_speed_setpoint` and `/fmu/in/rover_rate_setpoint`. Reverse at -0.3 m/s drives, and a
left yaw-rate command turns the wheels right while reversing (heading +16.9 deg for +0.3 rad/s).

| speed step (m/s) | dead s | rise 10-90 s | t90 s | overshoot % | steady error (truth) | PX4 measured at the end |
|---|---|---|---|---|---|---|
| 0 -> 1.0 | 0.040 (0.029..0.051) | 0.120 | 0.172 | 1.9 | +0.004 | 1.012 (0.939..1.067) |
| 1.0 -> 2.0 | 0.042 | 0.132 | 0.174 | 2.4 | -0.011 (-0.034..0.002) | 2.059 (1.975..2.108) |
| 2.0 -> 1.0 | 0.066 (0.043..0.094) | 0.099 | 0.159 | 1.8 | +0.013 (0.001..0.036) | 0.946 (0.917..0.970) |
| 1.0 -> 0 | 0.038 | 0.110 | 0.159 | 0.0 | 0.000 | -0.045 (-0.120..0.019) |

| speed | yaw-rate step (rad/s) | dead s | t90 s | yaw rate at the end (truth) | reached % | PX4 integral |
|---|---|---|---|---|---|---|
| 1.0 | 0 -> +0.3 | 0.031 | 0.055 | 0.250 | 83 | -0.0007 |
| 1.0 | +0.3 -> -0.3 | 0.023 | 0.059 | -0.263 | 88 | -0.0005 |
| 1.0 | 0 -> +0.6 | 0.034 | 0.125 | 0.475 | 79 | -0.0010 |
| 1.0 | +0.6 -> -0.6 | 0.048 | 0.106 | -0.518 | 86 | -0.0007 |
| 1.0 | 0 -> +0.9 | 0.121 (0.030..0.273) | not reached | 0.695 | 77 | -0.0011 |
| 1.0 | +0.9 -> -0.9 | 0.039 | 0.214 | -0.773 | 86 | -0.0008 |
| 2.0 | 0 -> +0.3 | 0.041 | 0.049 | 0.248 (0.155..0.330) | 83 (52..110) | -0.0013 |
| 2.0 | +0.3 -> -0.3 | 0.045 | 0.074 | -0.243 (-0.300..-0.184) | 81 (61..100) | -0.0012 |
| 2.0 | 0 -> +0.6 | 0.046 | 0.086 | 0.554 (0.512..0.596) | 92 (85..99) | -0.0013 |
| 2.0 | +0.6 -> -0.6 | 0.044 | 0.110 | -0.545 | 91 (88..93) | -0.0012 |

Full tables (rise, overshoot, PX4 setpoint, measured, integral, steering setpoint, the steps back to
0): `log/scenario_checks/mode1/baseline_tables.md`.

What looks wrong or untuned (measured; for the tuning phase):
- **Under-steer at 1 m/s**: 77-88 % of the commanded yaw rate in steady state. PX4's feed-forward
  is kinematic and the simulated tyres slip; `RO_YAW_RATE_CORR` 1 and the integral (I 0.01, about
  -0.001 after 0.5 s) do not close the gap.
- **A limit cycle of the yaw-rate loop at 2 m/s**: with a zero yaw-rate command PX4's steering
  command chatters about +-0.09 rad, 29-34 sign changes in 0.75 s (~20 Hz), the true yaw rate swings
  +-0.4-0.6 rad/s. At 1 m/s the same command is quiet. Hence the scatter of the 2 m/s rows above.
- **PX4's speed estimate** is off the truth by up to 0.12 m/s after speed changes (PX4's loop
  closes on that estimate).
- **Heading steps at throttle changes**: about 2 deg per throttle step and 2.4 deg at a stop from
  1 m/s, invisible to the rate loop (`RO_YAW_RATE_TH` 3 deg/s); a 40 ms steering blip at the drive's
  start (PX4 reacts to a 0.34 rad/s gyro jolt at the wheels' spin-up).
- Reverse: no PID (PX4's rule), 65 % of the commanded yaw rate at -0.3 m/s.

Laps (`lane_keep_lap` at the 2 m/s profile, lane borrowing off, as the stack stands):

| lap | verdict | RTF | lane deviation max / p95 (m) | speed error p95, truth - command (m/s) | yaw-rate error mean / p95 (rad/s) |
|---|---|---|---|---|---|
| 1 | PASS | 0.40 | 0.047 / 0.039 | 0.162 (0.101 with the command 0.04 s later) | -0.084 / 0.405 |
| 2 | PASS | 0.38 | 0.041 / 0.036 | 0.202 (0.119) | -0.065 / 0.394 |

## Risks / Trade-offs

- The simulated servo is an estimate (D7). Measure the rover's servo (wheel angle against time for
  a step command) before tuning PX4's rate loop for the rover.
- With `drive_mode:=speed_rate` and an old install space (no argument), robot_bringup would refuse
  the argument; the session start checks for it first.
- `monitor_speed_only` changed its default from `true` to `auto`: identical for manual (D6).
