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

### D8. The simulated drive: a motor with limited torque, the wheels free to differ

The lead's brief of 2026-12-11 (20:16), after the PX4 tuning runs: correct the drive model before
PX4 is tuned on it. Evidence `log/scenario_checks/drive/` (notes `NOTES.md`), and
`log/scenario_checks/px4tune/NOTES.md` ("FINDING right pull", "Lead's addition").

**What was wrong (code + measured).** The four wheel `JointController`s ran in velocity mode (no
`use_force_commands`; `p_gain` 10 was unused): Gazebo imposed the commanded speed on all four
wheels within one 10 ms sample, one command for all four (actuator 0). (1) A throttle step took
all four wheels from 26 to 52 rad/s or from 52 rad/s to 0 at once; all four tyres slid and the
body yawed clockwise every time: 0.3-3 deg per speed step, 8-26 deg at a stop from 2 m/s (21 of
21 stops right), 7.4-13.4 m/s^2 peaks. (2) No differential: in a turn the inner wheels ran 1-10 %
too fast and the outer ones too slow for the path; with the rolling friction (`mu2` 1.0) twice
the lateral one (`mu` 0.5) that scrub turned the body against the turn: 60-86 % of the commanded
curvature with PX4's feed-forward only, less the tighter the turn, the right turns 8-14 points
more than the left. PX4's yaw feed-forward correction, rate and speed gains would have been
values for these defects.

**The installed systems (code).** gz-sim 8.11 `JointController` (gz-sim8
`src/systems/joint_controller/JointController.cc`): with `use_force_commands` it reads `p_gain`,
`i_gain`, `d_gain`, `i_max`, `i_min`, `cmd_max`, `cmd_min`, `cmd_offset`, forms the error joint
speed minus target and writes the PID's output, clamped to `cmd_min`..`cmd_max`, as the joint's
force command. With the target = throttle x the wheel range and `p_gain` = stall torque / no-load
speed this is the motor line torque = stall torque x (throttle - wheel speed / no-load speed),
and `cmd_max` caps it at the stall torque (reached only when reversing at speed). One plugin per
wheel gives each wheel its own line, so no new plugin is needed. PX4's gz_bridge
(`GZMixingInterfaceWheel.cpp`) sends output - 100 as the wheel speed (integer outputs, 1 rad/s
steps), `SIM_GZ_WH_MIN/MAX` range 0..200, and a reversible motor's throttle 0 is the middle of
MIN..MAX: a symmetric reversible range is at most +-100 rad/s.

**The drive now (model).** Each wheel: `use_force_commands`, `p_gain` 0.0028 N m s/rad, `i_gain`
and `d_gain` 0, `cmd_max` / `cmd_min` +-0.28 N m. The full-throttle range is 100 rad/s
(`start_px4_sitl.sh --fast-wheels`: `SIM_GZ_WH_MIN1/MAX1` 0/200 reversible, 100/200 forward only;
`RO_MAX_THR_SPEED` 3.85), so the stall torque at full throttle is 0.28 N m per wheel (1.12 N m in
all) and the no-load speed 3.85 m/s. On this 3.7 kg model the speed follows the throttle with a
time constant tau = (m + 4 I / r^2) r^2 / (4 p_gain) = 0.50 s (estimate; measured 0.485 s), so the
time constant does not depend on the wheel range (with `--rover-speed`, 30 rad/s, the same 0.5 s
with 0.084 N m at full throttle).

**The numbers are estimates (nothing of the rover's drive is measured: motor, gearing,
differentials, top speed, axle loads).** The scale, from a table of the acceleration available
against speed (`log/scenario_checks/drive/table_motor.md`, `dr_motor_table.py`; mass 3.696 kg,
CG 0.092 m ahead of the rear axle and about 0.125 m high from the model's links, `mu2` 1.0):

| drive | tau s | a at 0 / 1 / 2 m/s, full throttle (m/s^2) | motor braking at throttle 0 from 2 m/s | throttle for 2.0 m/s while accelerating 3 m/s^2 | yaw moment per rad/s of yaw rate (share of front grip x L) |
|---|---|---|---|---|---|
| 2.31 m/s kept, 3 m/s^2 at 2 m/s | 0.10 | 22 / 13 / 3.0 | 19 m/s^2 | 1.00 | 0.28 N m (17 %) |
| 2.31 m/s kept, tau 0.5 s | 0.50 | 4.6 / 2.6 / 0.6 | 4.0 m/s^2 | 1.52 | 0.06 N m (3 %) |
| **3.85 m/s, 0.28 N m per wheel (taken)** | 0.50 | 7.8 / 5.7 / 3.7 | 4.0 m/s^2 | 0.91 | 0.06 N m (3 %) |

Keeping 2.31 m/s either brakes every stop at 19 m/s^2 with 0.8 N m per wheel, 2.3 times what a
wheel's grip carries (every stop slides as before), or leaves 0.6 m/s^2 at 2 m/s. The scale
therefore rises to the most the SITL wheel output gives, and the 2 m/s profile runs at about half
throttle ("a motor that cruises at 2 m/s on part throttle"). Grip estimate: the rear wheels would
slide under motor braking above about 3.8 m/s^2 (the CG is high for a 0.174 m wheel base); the
2 -> 0 throttle cut brakes at 4.0 m/s^2 and the runs show no slide (wheel rim speed within 0.02 m/s
of the body's).

Sources for judging the size (the rover's own drive is not known): Mabuchi motor catalogue rows
(manufacturer data): RS-380PH-4045 at 10.5 V 21900 rpm, stall 94.1 mN m; RS-540SH-5045 at 12 V
17500 rpm, stall 230 mN m; RS-550VC-7527 at 14.4 V 19800 rpm, stall 588 mN m. Traxxas 1/16 Slash
4X4 (traxxas.com product page 70054-8, retailer page TRA70054, owner's manual 70054-1): Titan 12T
550 brushed motor on 7.2 V NiMH, internal ratio 5.04:1, overall 7.32:1, 1 kg, wheelbase 206 mm,
"30+ mph", "shaft-driven 4WD, full-time, adjustable slipper clutch", front and rear differentials
(the manual's maintenance list), no centre differential. Scaled to 7.2 V with an assumed
efficiency of 0.8, on this 3.7 kg rover: an RS-540SH geared 11:1 gives 3.85 m/s and 1.21 N m at
the wheels (tau 0.46 s), the taken drive's size; an RS-380 at the Slash's 7.32:1 would give
8.3 m/s but only 2.6 m/s^2 from standstill (tau 3.2 s), an RS-550 at 7.32:1 5.5 m/s with tau
0.46 s. A real truck of this class tops 10+ m/s at full throttle; the simulator's 3.85 m/s is
PX4's SITL limit, not a claim about the rover.

**Wheels free to differ (estimate + measured).** Four independent motor lines behave nearly like
open differentials across each axle and between the axles: a wheel speed difference dw changes
the two torques by `p_gain` x dw, 0.0028 N m per rad/s. In a turn at yaw rate w the inner and
outer wheels of an axle differ by w t / r = 4.5 w rad/s, which yaws the body against the turn
with (`p_gain` t^2 / r^2) w = 0.057 N m per rad/s of yaw rate (both axles), about 3 % of the yaw
moment the front tyres hold (0.5 x 19.2 N x 0.174 m = 1.67 N m). The real truck's solid centre
shaft would force the front axle to the rear's mean speed (in a 1.1 m radius turn the front
wheels need 1.2 % more); the model lets the axles differ, which is the smaller error here.

**Steering scrub left (estimate).** Both front wheels still get one angle (parallel steering). In
a 1.1 m radius turn (0.9 1/m) the kinematic angle is 0.157 rad, Ackermann would set the inner
wheel 0.170 and the outer 0.146 rad: the inner wheel runs 0.013 rad (0.8 deg) short, the outer
0.011 rad (0.7 deg) beyond, a toe fight of 1.4 deg whose lateral forces mostly cancel.

**Tyres.** `mu` 0.5 lateral and `mu2` 1.0 rolling stay: with the drive corrected the curvature
reached is 93-99 % of the command, left and right within 3 points on average (below), so the
difference no longer shows; no equal-friction variant was run.

**Measured before / after (2026-12-11, open loop).** Same runs on both drives, commands on
`/cmd_vel`, PX4's speed and yaw-rate PIDs at 0 during each run (feed-forward only), restored after;
before two repeats, after three; mean (min..max); truth from Gazebo's pose; tables and tools in
`log/scenario_checks/drive/` (`table_summary.md`, `dr_steps.py`, `dr_turns.py`, `dr_stand.py`).

| throttle step (m/s), zero yaw-rate command | heading change in 0.5 s, before / after (deg) | true yaw-rate peak (rad/s) | t90 (s) | peak acceleration (m/s^2) | wheel rim minus body speed, max (m/s) |
|---|---|---|---|---|---|
| 0 -> 0.3 | -0.29 / 0.00 | -0.23 / 0.000 | 0.06 / 1.05 | 6.4 / 0.9 | 0.26 / 0.01 |
| 0.3 -> 1.0 | -1.38 (-1.53..-1.23) / 0.00 | -0.51 / 0.000 | 0.10 / 1.13 | 8.1 / 1.9 | 0.67 / 0.02 |
| 1.0 -> 0 | -2.32 (-2.51..-2.13) / 0.00 | -0.87 / 0.000 | 0.14 / 1.12 | -10.7 / -2.7 | 0.99 / 0.03 |
| 0 -> 1.0 | -2.53 (-3.02..-2.04) / 0.00 | -0.91 / 0.000 | 0.14 / 1.14 | 7.8 / 2.2 | 0.97 / 0.03 |
| 1.0 -> 2.0 | -1.50 (-1.94..-1.07) / +0.02 (0.00..0.05) | -0.75 / 0.002 | 0.15 / 1.17 | 8.2 / 2.6 | 0.97 / 0.05 |
| 2.0 -> 0 | -9.91 (-11.49..-8.33) / +0.01 | -1.83 / 0.002 | 0.27 / 1.11 | -8.3 / -4.3 (-4.8..-4.0) | 1.97 / 0.11 |

| turn (v m/s, yaw rate rad/s) | curvature reached, before / after (%) | lateral acceleration after (m/s^2) | wheel speeds FL FR RL RR after (rad/s; before all four equal) |
|---|---|---|---|
| 1.0, +0.3 / -0.3 | 67.6 / 97.5 (97.3..97.7); 76.4 / 98.3 (98.2..98.4) | 0.27-0.28 | 24.5 25.4 24.5 25.3 |
| 1.0, +0.6 / -0.6 | 62.1 / 96.3 (96.2..96.4); 75.5 / 98.0 (97.6..98.4) | 0.53 | 24.1 26.0 24.0 25.7 |
| 1.0, +0.9 / -0.9 | 60.1 / 98.8 (98.6..99.1); 74.0 / 96.7 (96.2..97.1) | 0.73 | 22.6 25.5 22.5 24.9 |
| 2.0, +0.3 / -0.3 | 75.0 / 96.0 (93.9..97.3); 83.0 / 94.1 (93.4..94.9) | 0.54-0.55 | 50.0 50.8 50.0 50.8 |
| 2.0, +0.6 / -0.6 | 69.6 / 95.7 (95.3..96.2); 79.1 / 95.2 (94.9..95.4) | 1.07-1.09 | 49.3 51.1 49.3 50.9 |

The tyres' share (truth curvature over the kinematic curvature of the mean steering joint) is
0.95-0.99 after (0.60-0.79 before). Left against right: means within 2.3 points, single pairs up
to 3.2 points (one 2 m/s, 0.3 pair: 97.3 / 94.1, holds of 0.45 s). The speeds in the turns are
3-9 % below the command because the holds are shorter than the drive needs to settle (the
curvature does not depend on it).

Throttle scale (R3): exponential fits over each hold give a time constant of 0.485 s in every
hold and a settled speed of 0.9991-1.0005 x throttle x 3.85 m/s at 0.30, 1.00 and 2.00 m/s
(throttle 0.08, 0.26, 0.52: whole wheel steps of 8, 26, 52 rad/s). Standing armed at throttle 0
the body moved at most 0.0004 m/s and the wheels 0.001 rad/s; after every run the rover stood
still disarmed (speed 0.0000 m/s); the wheels' rim speed stayed within 0.006 m/s (sd) of the
body's on the straights (no oscillation); upright in every run (roll and pitch below 0.01 deg).
A stop held armed for 4 s decays with the time constant (0.0007 m/s left after 3.5 s): the
motor's braking is proportional to speed, so there is no static brake (on a slope the rover
would roll, as a motor without an ESC brake does).

**With PX4's values as they are (untuned, measured).** Speed loop (`RO_SPEED_P` 0.1, I 0.01):
1 -> 2 m/s t90 0.79-0.81 s (feed-forward alone 1.16-1.19 s; 0.15 s on the old drive). Yaw-rate
loop at 2 m/s: on a quiet straight it stays quiet (no jolt kicks it; with `RO_YAW_RATE_TH` 3 deg/s
the measured yaw rate even reads 0 there, and with 0 it stays quiet too); after a 0.3 s pulse of
+0.3 rad/s it cycles at 13.5 Hz until the stop (true yaw-rate sd 0.41-0.43 rad/s, servo sd
0.068 rad); on the old drive the wheel jolts kicked it into an 18-21 Hz cycle (sd 0.11-0.27 rad/s,
servo 0.030-0.044 rad). Two laps of `lane_keep_lap` at the 2 m/s profile: FAIL both on the stop
position (0.12-0.15 m long, at both goals), the second also on lane deviation (max 0.103 m on a
straight, limit 0.089); p95 0.030 / 0.049 m; yaw-rate error mean -0.015 / -0.021 rad/s (-0.084 /
-0.065 before: the under-steer is gone), speed error p95 0.58-0.60 m/s with the speed 0.28 s
behind the command (0.16-0.20 and 0.04 s before); the rate loop's cycle shows on the 2 m/s
straights (true yaw-rate sd 0.38-0.41 rad/s at 14-17 Hz; 0.21-0.34 before). RoverManual
(`--drive-mode manual`) still drives (two lane goals, up to 1.99 m/s, the half loop, upright) but
its open loop now lags 0.44 s and both goals ended 0.26-0.28 m past the place (tolerance 0.2 m).
All of this is the tuning's work (PX4 first, then the planning side), not the model's.

**For PX4's tuning (measured unless said).** The speed plant is first order: settled speed =
throttle x 3.85 m/s, time constant 0.485 s, dead time about 0.05 s from the command; the
closed-loop time constant with a proportional speed gain P is about 0.485 / (1 + 3.85 P)
(estimate; 0.35 s with 0.1). `RO_MAX_THR_SPEED` 3.85. The motor brakes at about v / 0.485 s
(4 m/s^2 from 2 m/s) at throttle 0 and more with a negative throttle; braking or accelerating
beyond about 4 m/s^2 may make one axle's wheels slip (estimate; measured: braking peaks of
4.8-5.8 m/s^2 with the wheel rims 0.06-0.11 m/s off the body and heading changes of 0.01-0.14 deg). PX4's rate controller takes its speed from the throttle (throttle x
`RO_MAX_THR_SPEED`), which now leads the true speed by up to 0.5 s after a speed change: the
feed-forward wheel angle is too small while the rover is still slower than commanded. The yaw
plant gain is about 0.97 x v / L (0.95-0.99 of the kinematic one) instead of 0.60-0.79 x v / L:
the rate loop's gain at a given `RO_YAW_RATE_P` is 1.2-1.6 times what the earlier sweeps saw, so
their candidate values (`RO_YAW_RATE_CORR` 1.35 in particular) no longer apply.

### D9. PX4's speed and yaw-rate loops on the D8 drive (tuned, simulator only)

The user's rule: PX4's side first, then the planning side; PX4 parameters only (no PX4 source, no
Nav2 or lane controller parameter). Tuned 2026-12-11 in PX4's speed and rate mode (Rover Speed
Rate) on the D8 drive. Evidence `log/scenario_checks/px4tune2/` (notes `NOTES.md`, tables
`table_speed.md`, `table_yaw.md`, `table_comb.md`, `table_confirm.md`; tools `p2_*.py`, `pt_*`).
Commands on `/cmd_vel` (the mode node's input) at 20 Hz, speed ramps at Nav2's 3 m/s^2; truth from
Gazebo's pose at base_link; free running, real-time factor 0.28-0.53.

**Values (`scripts/start_px4_sitl.sh`, exported with `--fast-wheels`; without it the earlier
values are set explicitly, since SITL keeps parameters):**

| parameter | was | now | why (measured) |
|---|---|---|---|
| `RO_SPEED_P` | 0.1 | 0.5 | steps 0->1->2->1 reach 90 % in 0.36-0.40 s (0.79-0.81 s before) with 0-1 % overshoot; 3 m/s^2 ramps followed 0.15-0.18 s late (0.25-0.34 s before). Halved (0.25): ramps 0.21-0.25 s late. Doubled (1.0): ramps 0.10-0.11 s late, but on steps the throttle saturates (1.00 / -0.74) and the wheels slip (rim 1.7-3.8 m/s off the body), and 0.12 m/s on the 2 -> 0 ramp |
| `RO_SPEED_I` | 0.01 | 0.05 | steady errors within 2 % on 1.0-1.2 s holds (feed-forward exact: settled speed = throttle x 3.85); PX4's speed figure reads 0.01-0.03 m/s high in holds |
| `RO_ACCEL_LIM` / `RO_DECEL_LIM` / `RO_JERK_LIM` | -1 | -1 | with `RO_DECEL_LIM` 3 the step stops get shorter (1 -> 0: 0.35 m past the command instead of 0.50) but up-steps overshoot 28-34 % with throttle chatter (sd 0.03-0.05), and the 2 -> 0 ramp brakes at 4.7 m/s^2 with 0.13 m/s wheel slip |
| `RO_YAW_RATE_P` | 0.25 | 0.05 (0.02 since D13) | a 0.3 s kick of +0.3 rad/s starts a sustained 13-23 Hz cycle at P 0.25 (2 m/s, before), 0.18 (2 m/s) and 0.12 (2.5 m/s = `RO_SPEED_LIM`, the fastest PX4 drives); 0.12 at 2 m/s and 0.15 at 2.5 m/s rang 60-140 % and died out. 0.05 keeps a factor 2 at 2.5 m/s: the set doubled (P 0.10, I 2.0) kicked at 2.5 m/s rings 55 % and dies out |
| `RO_YAW_RATE_I` | 0.01 | 1.0 | closes the feed-forward's 3-8 % under-steer (doublets reach 100-105 %) and takes the largest share of the turn error while the speed ramps (rate loop's share on the 2 -> 1 ramp +0.084 m with I 1.0, +0.117 with I 0.3, +0.104 with P 0.025). Price: the first yaw-rate STEP from 0 overshoots ~22 % (6 % with I 0.3); Nav2's smoother ramps the yaw rate at 3.2 rad/s^2 |
| `RO_YAW_RATE_TH` | 3 deg/s | 0.5 deg/s | gyro noise standing sd 0.00013 rad/s, on the 1 and 2 m/s straights pp <= 0.002 rad/s (0.5 deg/s = 0.0087); small commands followed: heading change 94-101 % of +-0.02, +-0.05, +-0.10 rad/s at 1 m/s, 80-98 % at 2 m/s |
| `RO_YAW_RATE_CORR` | 1 | 1 | turns reach 98-104 % with the I; the plant is 0.97 of kinematic |

**PX4's speed figure (step 1).** `vehicle_local_position` against Gazebo on this drive: no lag
(best fit 0-5 ms), rms 0.013-0.028 m/s over a run, at most 0.03-0.10 m/s within 0.5 s of a speed
change, 0.00-0.03 m/s high in holds (VO interval 30-50 ms sim). It does not bound the speed gain;
the plant's dead time and the wheels' grip do.

**What the parameters cannot fix (PX4 code, measured).**
Two things in PX4's code that no parameter changes; measured with the chosen values unless said.

1. *The rate controller's speed is the throttle.* `AckermannRateControl` estimates the speed as
   throttle x `RO_MAX_THR_SPEED` (0 below `RO_SPEED_TH`) and uses it for the feed-forward wheel
   angle atan(yaw rate x L / speed), the yaw-rate limit, and two switches: speed 0 -> steering 0
   and the integral reset; speed > 0 -> PID on. On a motor with a time constant the throttle
   needed is (v + 0.485 a) / 3.85 whatever the controller, so this speed reads v + 0.485 a:
   +1.1..+1.5 m/s on Nav2's 3 m/s^2 up-ramps, -1.1..-1.7 m/s on the down-ramps, +-2.8 m/s on steps
   (measured); its integral over a speed change is 0.485 x the change for any speed gain, so the
   gain only moves the error in time. With the yaw rate held at 0.5 rad/s while the speed ramps at
   3 m/s^2 (speed P 0.5; lateral = base_link's distance from the commanded path at the phase end,
   in brackets the rate loop's share; table_comb.md):
   - 1 -> 2 m/s: 98-101 % of the yaw rate, +0.013..+0.030 m (-0.014..-0.029): the I catches it.
   - 2 -> 1 m/s: the speed reads low, the feed-forward over-steers: 117-133 % of the yaw rate,
     rate loop's share +0.084 m (I 1.0) to +0.117 m (I 0.3).
   - 1 -> 0 m/s: the throttle is negative for 53-64 % of the ramp while the rover still rolls
     forward: the feed-forward turns the wheels the wrong way and the PID is off: 63-66 % of a
     left yaw rate with the rover yawing the wrong way at up to 0.55 rad/s; -0.09 m.
   - 2 -> 0.3 m/s: feed-forward wrong or zero 22-26 % of the ramp, the rover yaws the wrong way
     at up to 1.0-1.5 rad/s for moments; -0.27 m (+0.27 m for the right turn).
   A lower speed gain does not help: the throttle then drops long before the rover slows and the
   feed-forward over-steers (speed P 0.1: 2 -> 0.3 at 165 % of the yaw rate, +0.41 m; P 0.25:
   -0.36 m; P 0.5: -0.27 m). At 1.5 m/s^2 the rate loop's share halves (2 -> 1: +0.045 m), the
   1 -> 0 ramp still over-turns (158 %, +0.12 m). What would remove it (PX4 source, the lead's and
   the user's decision): take the rate controller's speed from `vehicle_local_position` as the
   speed controller does (no lag measured, rms 0.02 m/s), and keep the PID when braking.
2. *A speed setpoint of 0 switches the speed PID off.* `RoverControl::speedControl` resets the PID
   and the feed-forward is 0, so the throttle is exactly 0 and every stop is the motor's own
   braking: the rover runs on v x 0.485 s past the command: 0.13 m from Nav2's 0.30 m/s minimum
   speed (the laps' 0.12-0.15 m long stops), 0.50 m from 1 m/s, 0.97 m from a 2 m/s
   collision-monitor stop (4 m/s^2 at first, no slip); at the end of a 3 m/s^2 ramp to 0 the
   remaining lag coasts out: 0.28 m (from 1 m/s) to 0.49 m (from 2 m/s) past the command.
   `RO_DECEL_LIM` keeps the PID braking while the setpoint slews, but costs overshoot and chatter
   (above).
3. *Not PX4's: a yaw-rate command at a lagging speed.* The rover follows the yaw rate at its own
   speed, so a speed lag bends the path (curvature = yaw rate / speed): the larger part of the
   lateral errors above (lateral minus the rate loop's share: -0.04..-0.37 m on the down-ramps).
   The planning side can send the yaw rate for the measured speed or lead the speed (task 5.2).

**Confirmation (measured, 2026-12-12 00:00-00:45).** A fresh session started with
`scripts/start_sim_session.sh`; the parameters read back from PX4 were the script's. Each kind ran
three times, plus one kick at 2 and one at 2.5 m/s; mean (min..max); real-time factor 0.28-0.54.
After the first run, a Nav2 lane goal driven with these values (the return to the top place) ended
11.3 deg off the lane heading (tolerance 10 deg), so the returns then drove with the old values. Each
run set the script's values first. "Before" means PX4's values as they were on the same D8 drive:
the drive agent's runs (`log/scenario_checks/drive/`), and this sweep's speed-P-0.1 runs for the
ramps. Table `log/scenario_checks/px4tune2/table_confirm.md`.

| what | before | after |
|---|---|---|
| speed step 1 -> 2 m/s: t90 / overshoot | 0.79-0.81 s / 0 % | 0.365 (0.359..0.377) s / 0.1 (0..0.3) % |
| speed steps 0 -> 0.3, 0 -> 1, 2 -> 1: t90 | - | 0.37, 0.37, 0.40 s; overshoot 0-1.2 % |
| speed error at the end of 1.0-1.2 s holds | -0.5..-0.6 % | -0.6..+0.5 %; +1.8..+2.5 % after 2 -> 1 |
| lag behind Nav2-shaped 3 m/s^2 ramps | 0.25-0.34 s (laps 0.28 s) | 0.145-0.182 s |
| past the commanded stop, steps (motor braking only) | 2 -> 0: 0.95-0.97 m | 1 -> 0: 0.49 m, 0.3 -> 0: 0.13 m (unchanged: PID off at 0) |
| past the commanded stop, 3 m/s^2 ramps to 0 | 1 -> 0: 0.45 m | 1 -> 0: 0.26 (0.25..0.28) m, 2 -> 0: 0.46 (0.44..0.48) m, 0.3 -> 0: 0.13 m |
| throttle below 0 while braking on the ramps | 0-0.05 s | 0.19-0.29 s, down to -0.24 |
| wheel rims, spread of the four | <= 0.03 m/s | <= 0.05 m/s from 0.5 m/s up; 0.15-0.30 m/s below 0.3 m/s while the heading feed-forward steers (the front wheels counter-rotate; the model, not PX4) |
| yaw-rate steps at 1 m/s: t90 / overshoot / reached | feedback off: 0.03-0.13 s / 0 % / 92-94 % | 0.036-0.097 s / 25 % first step from 0, 2-6 % the rest / 100-102 % |
| yaw-rate steps at 2 m/s | feedback off: 0.06-0.19 s / 0 % / 92-94 % | 0.032-0.091 s / 19 % (10-26) first step, 11 % 0 -> 0.6, 2-5 % reversals / 101-105 % |
| 0.3 s kick of +0.3 rad/s at 2 m/s, then 0 | sustained 13.5 Hz cycle, true yaw-rate sd 0.41-0.43 rad/s | 29 % overshoot, then quiet: sd 0.004 rad/s |
| the same at 2.5 m/s | - | 30 % overshoot, then quiet: sd 0.006 rad/s |
| yaw 0.5 rad/s held, 1 -> 2 m/s at 3 m/s^2: yaw rate / lateral at the end | - | 101 (100..101) % / +0.032 (0.031..0.033) m |
| the same, 2 -> 1 m/s | - | 110 (109..112) % / +0.020 (0.017..0.023) m |
| the same, 1 -> 0 m/s | - | 108 (79..145) % / -0.034 (-0.101..+0.097) m; throttle < 0 for 46 % of the ramp, feed-forward wrong or 0 for 51 % |
| the same, 2 -> 0.3 m/s | - | 84 (66..115) % / -0.083 (-0.266..+0.267) m; feed-forward wrong or 0 for 27 % |

For the combined rows, speed P 0.1 with the new yaw-rate values (sweep E, single runs) gave
+0.061 / -0.084 / -0.140 m and +0.405 m for 2 -> 0.3.

Two laps of `lane_keep_lap` at the 2 m/s profile (lane borrowing off), started at the start
place after a return with the old values; an indication only, since the planning side is not
tuned for this plant yet (measured):

| lap | verdict | lane deviation max / p95 (m) | straight / junction / curve max (m) | stop along (m): bays, start | speed lag (best shift) | yaw-rate error mean / p95 (rad/s) |
|---|---|---|---|---|---|---|
| before 1 / 2 | FAIL / FAIL | 0.038 / 0.030; 0.103 / 0.049 | - | 0.13-0.15 long | 0.28 s | -0.015 / 0.53; -0.021 / 0.55 |
| after 1 | FAIL | 0.165 / 0.095 | 0.165 / 0.159 / 0.022 | 0.102 (limit 0.1), 0.071 | 0.14 s | +0.000 / 0.45 |
| after 2 | FAIL | 0.149 / 0.104 | 0.050 / 0.149 / 0.041 | 0.107, 0.069 | 0.16 s | +0.005 / 0.56 |

The speed lag halves, the stops are shorter, and the yaw-rate error averages to zero. In the
junction zone, though, the lane controller now commands 0.9 rad/s (median) and the steering swings
19-21 times a second (sd 0.08-0.10 rad), and the lane deviation reaches 0.15-0.16 m there. Two
earlier attempts did not start: their lane goal from standstill, just before the west half
circle, left the lanes by 0.30-0.31 m (limit 0.3). This is planning-side work (task 5.2).

### D10. The planning side for PX4's speed and rate mode on the D8 drive (simulator only)

Task 5.2, 2026-12-12, in PX4's speed and rate mode (Rover Speed Rate) with D9's values, the 2 m/s
profile, lane borrowing off. Evidence `log/scenario_checks/plan1/` (notes `NOTES.md`; tools
`p1_chain.py` (the command chain per section), `p1_share.py` (curvature errors per speed state),
`p1_zone.py` (a zone's time series), `p1_scn.sh`, `pt_probe.py` with `/cmd_vel_nav` and the
controller's odometry). Labels: measured, code, model (the closed-loop model of the package's
tests), reading.

**Baseline after the merge of `wip/wait-hold` (measured, session S1, two laps).** FAIL / FAIL:
lane deviation max 0.077 / 0.058 m, p95 0.052 / 0.053 (limit 0.05), junction 0.054 / 0.053, a
stop 0.117 m long. D9's laps (LAP3 / LAP4) gave 0.165 / 0.149 m. The difference is scatter of one
mechanism, not the merge (its changes act only with lane borrowing, code): braking from 2.0 to
1.0 m/s into the J1 left turn, the lane controller asks 0.4-0.6 rad/s, PX4's wheel angle goes to
0.15-0.48 rad where atan(L k) is 0.06-0.10, the true yaw rate peaks at 1.95 (S1) / 2.5 (LAP3) /
3.4 (LAP4) rad/s; the heading jump then cuts the corner (+0.054, +0.149 m) or swings out after it
(-0.165 m). A lane goal from standstill 0.3 m before the west half circle (s 16.0) stayed within
0.031 m, one from 0.6 m inside it (s 16.9) 0.075 m; the return to the top place ended 2.6 deg off
the lane heading.

**Diagnosis (measured, two baseline laps and the start in the curve; `share_baseline.md`).** Per
sample: k_nav = the lane controller's yaw rate / speed (0.10 s earlier), k_true = Gazebo's yaw
rate / speed, k_servo = tan(PX4's wheel angle) / L. Mean |k_true - k_nav| in 1/m:

| zone | largest lateral error (m) | braking: total / PX4's wheel angle (H6) / H1 part | steady | accelerating | carried by |
|---|---|---|---|---|---|
| J1 entry (junction) | 0.054 / 0.053 (0.15-0.16 in D9's laps) | 0.24-0.26 / 0.25-0.35 / 0.05-0.08 | 0.08-0.10 | 0.03-0.07 | H6 (PX4 limit 1 while braking 2 -> 1 m/s); the stairs (H3) add the servo's sawtooth; H2 clips the turn-in for ~0.1 s |
| top straight after J2, bays stop | 0.077 / 0.058 | 0.27-0.28 / 0.32-0.33 / 0.04 | 0.04 | 0.02-0.03 | H6: braking 1.75 -> 0.3 m/s, PX4 steers the wrong way (wheel +0.18 rad for -0.06 asked, throttle < 0 for 21-43 % of the braking samples); the wide J2 exit while accelerating |
| curves (west half circle into the start place) | 0.021 / 0.058; 0.075 from inside the curve | 0.44-1.14 / 0.45-1.12 / 0.07-0.21 | 0.02-0.04 | 0.09 | H6: the braking toward the stop 0.2 m after the curve |
| stops | 0.073-0.117 long | | | | H4: the goal checker ends the goal 0.10 m before the place, then the motor's run-on (PX4 limit 2) |

H1 (the yaw rate for the commanded speed) is 4-6 times smaller than PX4's wheel-angle error in
every zone, and while braking a yaw rate for the true (higher) speed would grow PX4's over-steer;
in the model (a drive that closes the yaw rate at its true speed) it did not help (junction A max
5.9 cm against 4.5 cm). Not implemented. H2: the smoother's 3.2 rad/s^2 is at its limit in 4-11 %
of its steps in the junction, at the turn-ins only. H3: the servo's 16-18 reversals a second in the
junction are a sawtooth on the command's stairs (every ~0.04 s sim): each stair steps PX4's
feed-forward, its I term (1.0) then ramps the wheel back ~1 mrad per 10 ms; 5-10 mrad each, not an
overshoot per stair. H5 (latencies, look-ahead): swept last (below). The controller's speed input
(`/t265/odom_base`) is 0.02 s behind Gazebo with an rms of 0.01-0.04 m/s; the speed follows the
command 0.16 s late on the laps (unchanged by everything below).

**Remedies, one at a time (measured, two laps each, values set at run time in one session).**

| step | change | lane max (m) | p95 (m) | junction max (m) | stops along (m) | verdicts |
|---|---|---|---|---|---|---|
| baseline | - | 0.077 / 0.058 | 0.052 / 0.053 | 0.054 / 0.053 | 0.073, 0.078 / 0.117, - | FAIL / FAIL |
| E1 | `max_decel_mps2` 3.0 -> 1.5 | 0.038 / 0.040 | 0.033 / 0.034 | 0.038 / 0.040 | 0.089, 0.060 / 0.080, 0.061 | PASS / PASS |
| E2 | the same at 2.0 | 0.057 / 0.115 | 0.048 / 0.058 | 0.057 / 0.100 | 0.120, 0.074 / 0.102, 0.075 | FAIL / FAIL |
| E3 | 1.5 + `stop_run_on_s` 0.25 | 0.064 / 0.059 | 0.052 / 0.048 | 0.045 / 0.044 | 0.053, 0.057 / 0.064, 0.047 | FAIL / PASS |
| E4 | 1.5 + `stop_run_on_s` 0.45 | 0.058 / 0.057 | 0.043 / 0.042 | 0.044 / 0.045 | 0.028, 0.006 / 0.019, -0.005 | PASS / PASS |
| E5 | E4 + `max_accel_mps2` 1.5 | 0.059 / 0.042 | 0.045 / 0.038 | 0.046 / 0.042 | 0.009, 0.001 / 0.020, 0.016 | PASS / PASS (lap +0.7 s) |
| E6 | E4 + PX4 `RO_YAW_ACCEL_LIM` 300 deg/s^2 (800) | 0.050 / 0.050 | 0.041 / 0.043 | 0.046 / 0.050 | 0.013, 0.002 / 0.020, 0.019 | PASS / PASS |
| F0 | E4 from the files (new session) | 0.053 / 0.041 | 0.044 / 0.032 | 0.050 / 0.041 | 0.002, -0.017 / 0.019, -0.011 | PASS / PASS |
| F1 | F0 + `latency_s` 0.15 | 0.059 / 0.058 | 0.055 / 0.048 | 0.058 / 0.058 | 0.023, 0.005 / -0.002, -0.012 | FAIL / PASS |
| F3 | F0 + `lookahead_max_m` 0.8 | 0.069 / 0.074 | 0.061 / 0.065 | 0.069 / 0.074 | 0.013, -0.020 / 0.028, 0.012 | FAIL / FAIL |
| F2 | F0 + `latency_s` 0.05 (four laps) | 0.032 / 0.052 / 0.027 / 0.062 | 0.024 / 0.042 / 0.025 / 0.051 | 0.032 / 0.028 / 0.027 / 0.031 | -0.011..+0.023 | PASS / PASS / PASS / FAIL |

Taken: E4 with `latency_s` 0.05 (F2). E5 is within the lap-to-lap scatter and costs lap time; E6
cut the servo's reversals in the junction by about 12 % (14.0 / 13.4 a second against 15.2 /
16.0), not enough to change a PX4 parameter; restored to 800. With 0.05 the junction maximum was
below 0.033 m in all four laps (0.041-0.050 m in the four laps at 0.10); the laps' largest errors
then sit in the last metre of the west half circle before the start place, 0.05-0.06 m outward
at 0.23-0.25 m/s: the stop's zero comes at the curve's end, PX4's throttle is 0, so its steering
is 0 (limit 1) and the rover coasts straight (0.043 m there at 0.10). The look-ahead and
`speed_latency_s` stay. The lap-to-lap scatter is large (the same setting gave 0.041-0.058 m):
two laps per setting are an indication, four for the value taken.

**Why 1.5 m/s^2 (measured + code).** PX4's feed-forward wheel angle is atan(yaw rate x L / v_thr)
with v_thr = throttle x 3.85 = v_cmd + 3.85 x `RO_SPEED_P` x (v_cmd - v) (+ the I): while braking
the true speed v trails the command by the speed loop's lag x the deceleration, so v_thr reads
about 1.9 x 0.16 s x a below the command: 0.9 m/s at 3.0 m/s^2 (the wheels turn 2-5 times the
angle asked, or the wrong way once v_thr is negative), 0.46 m/s at 1.5. Lower is not
proven better (E5). A lower deceleration for obstacles would break the check length's budget
(2.75 m + the footprint > the camera's 2.70 m), so obstacle stops keep 3.0
(`max_obstacle_decel_mps2`; in the model a box seen 2.2 m ahead at 2 m/s is touched with 1.5 and
cleared with 3.0).

**Why the run-on (measured + code).** After a zero command PX4's speed loop is off and the motor
brakes alone (0.485 s, D9): from the approach's 0.30 m/s about 0.15 m; and the lane goal checker
ends the goal 0.10 m before the place, after which the server's zero runs on the same way. The
controller's own zero therefore has to come more than 0.10 m early to matter: 0.25 s moved the
stops by 0.01-0.03 m, 0.45 s (0.135 m at 0.30 m/s) by 0.06-0.09 m. The run-on is taken at the
measured speed but at most `min_speed_mps`: in the model a rover still braking from speed near the
stop got its zero 0.79 m early and stopped 0.11 m short.

**Code (lane controller, defaults keep the earlier behaviour; the rover's files set neither).**
`max_obstacle_decel_mps2` (0: `max_decel_mps2`), `stop_run_on_s` (0), the tracking and profile
values settable at run time (tuning). The tests' model of the simulator's drive (`simPlant`) is now
this drive: the yaw rate closed at the true speed, speed 0.05 s + 0.16 s, 0.485 s after a zero
command, steering 0.05 s + 0.03 s; PX4's throttle feed-forward is not modelled.

**Confirmation (measured, 2026-12-12 02:32-02:43, session S4 started with the repo's script,
everything from the files, nothing set at run time; PX4's parameters read back as D9's).** Three
rounds of a lap, a lane goal from standstill 0.3 m before the west half circle (s 16.0) to the
start place, and the return to the top place (`log/scenario_checks/plan1/table_confirm_laps.md`,
`table_confirm_starts.md`). Baseline = session S1 after the merge, the stack as committed.

| lap | verdict | lane max / p95 (m) | straight / junction / curve max (m) | stops along (m): bays, start | speed lag (s) | yaw-rate error mean / p95 (rad/s) | servo reversals / s, junction | story (s) | RTF |
|---|---|---|---|---|---|---|---|---|---|
| baseline 1 | FAIL | 0.077 / 0.052 | 0.077 / 0.054 / 0.021 | 0.073, 0.078 | 0.16 | -0.003 / 0.33 | 17.0 | 20.3 | 0.41 |
| baseline 2 | FAIL | 0.058 / 0.053 | 0.058 / 0.053 / 0.058 | 0.117, 0.057 | 0.16 | -0.008 / 0.44 | 16.0 | 20.8 | 0.44 |
| 1 | PASS | 0.035 / 0.027 | 0.028 / 0.035 / 0.018 | 0.006, -0.006 | 0.16 | 0.004 / 0.23 | 17.0 | 20.6 | 0.42 |
| 2 | PASS | 0.035 / 0.029 | 0.030 / 0.031 / 0.035 | 0.009, 0.002 | 0.16 | -0.022 / 0.29 | 19.0 | 20.9 | 0.41 |
| 3 | PASS | 0.033 / 0.025 | 0.028 / 0.033 / 0.011 | 0.021, -0.020 | 0.16 | -0.002 / 0.24 | 15.8 | 20.7 | 0.46 |

Lane goals from standstill before the west half circle: lane deviation max 0.032 / 0.013 / 0.023 m
(baseline 0.031), stops 0.008 / 0.004 / -0.021 m along. Returns to the top place: along 0.011 /
0.007 / 0.005 m, across -0.010 / -0.007 / -0.009 m, yaw 0.5 / -4.4 / -3.7 deg (tolerance 0.2 m,
0.06 m, 10 deg; baseline 0.097 m, -0.014 m, 2.6 deg). Every lap passes with the aims (max 0.06 m,
p95 0.04 m) met; the lap takes 0.3-0.6 s longer than before (20.6-20.9 s against 20.3-20.8 s).

**What the planning side does not fix (measured; the servo's part resolved in D11: with PX4 on
the measured speed 2.0-4.6 a second, the cause was the throttle's speed figure).** The servo
still reverses 15.8-19.0 times a
second in the junction (16-17 before): the sawtooth of PX4's I term between the command stairs;
`RO_YAW_ACCEL_LIM` 300 deg/s^2 took about 12 % off (E6), a smoother command would need PX4 to
interpolate the setpoint. PX4's limit 1 is still there: braking at 1.5 m/s^2 leaves the throttle's
speed about 0.46 m/s below the command, and at a zero speed the steering is 0: in two of the four
F2 laps 0.052-0.062 m outward in the last metre of the west half circle before the start place,
where the stop's zero comes at the curve's end (curve maxima 0.011-0.035 m in the confirmation).
Taking the rate controller's speed from `vehicle_local_position` and keeping the PID while braking
(5.1a) is expected to let the profile brake at 3.0 m/s^2 again (not measured yet).

### D11. PX4 patch: the yaw-rate controller steers with the measured speed (simulator only)

The user's decision of 2026-12-12 on task 5.1a. PX4 tree, the user's local `main` (commits
d36afee52e and 469563b48b, the latter D12's follow-up; not upstream: official main of 2026-12-11
still has the throttle figure and no open change for it). Evidence `log/scenario_checks/px4patch/`
(`NOTES.md`, `table_phases.md`, `table_safety.md`, `table_laps.md`). Every run in PX4's speed and
rate mode.

**What it changes (code).** `AckermannRateControl` took one speed figure from the throttle output
(`actuator_motors` x `RO_MAX_THR_SPEED`) for the steering feed-forward, the yaw-rate limit and the
PID's switch (D9, limit 1). New parameters: `RA_RATE_SPD_SRC` (0 = the throttle figure, PX4's
default and unchanged behaviour: Acro mode needs no speed estimate, PX4's docs; 1 = the measured
forward speed from `vehicle_local_position`, rotated into the body frame, while it is valid and
younger than 0.5 s, else the throttle figure) and `RA_RATE_SPD_MIN` (the lowest speed magnitude
steered with, default 0.2 m/s). The rule is one function, `RoverControl::steeringSpeed`, with unit
tests: the direction is the measured one once the rover moves faster than `RO_SPEED_TH` (also
against a reversed throttle), the throttle's at a start, and standstill with zero throttle stays
standstill (steering 0, integral reset, as before). `scripts/start_px4_sitl.sh` exports 1 / 0.3
with `--fast-wheels` (0.3 m/s is the lane controller's lowest driven speed) and the defaults
explicitly otherwise; a PX4 without the patch ignores both.

**Default unchanged (measured, patched binary, source 0).** The 0.5 rad/s turn with speed ramps
at 3 m/s^2: 1 -> 2 m/s 100 % of the yaw rate (101 % before the patch), 2 -> 1 m/s 109 % (110 %),
1 -> 0 m/s 110 % with the feed-forward wrong or zero for 0.49 of the ramp (108 %, 0.51).

**Source 0 against source 1 (measured; 0.5 rad/s held while the speed ramps at 3 m/s^2; floor
0.30 m/s; mean (range)).**

| phase | source | yaw rate, % of the command | wheel angle, % of kinematic | feed-forward wrong or zero, share | lowest yaw rate (rad/s) | the rate loop's share of the path error (m) |
|---|---|---|---|---|---|---|
| 2 -> 1 m/s | throttle | 110 (109..112) | 115 | 0 | +0.10 | +0.070 |
| 2 -> 1 m/s | measured | 100 | 102 | 0 | +0.48 | +0.005 |
| 1 -> 0 m/s | throttle | 108 (79..145) | 121 | 0.51 | -0.43 | +0.007 |
| 1 -> 0 m/s | measured | 98 (97..98) | 105 | 0 | +0.47 | +0.001 |
| 2 -> 0.3 m/s | throttle | 84 (66..115) | 98 | 0.27 | -0.98 | +0.087 |
| 2 -> 0.3 m/s | measured | 96 (95..96) | 104 | 0 | +0.42 | +0.007 |
| start in a turn, 0 -> 1 m/s | throttle | 95 | 102 | 0 | | -0.055 |
| start in a turn, 0 -> 1 m/s | measured | 97 (95..98) | 109 | 0 | | -0.023 |

The rover no longer yaws the wrong way while braking, and the repeats agree (2 -> 0.3 m/s: the end
positions differed by 0.53 m over three runs before, by 0.006 m over two now). A floor of 0.20
m/s gave the same on 2 -> 0.3 m/s (99 %). What is left of the path error in these runs is the
command's: the yaw rate is sent for the commanded speed while the true speed lags.

**Safety of the change (measured, source 1).** Standing armed with speed 0 and 0.3 rad/s commanded
for 3 s: steering setpoint 0 in all 30 samples, servo 0.0000 rad, heading change 0.00 deg. A kick
at 2 m/s: no sustained cycle (true yaw rate sd 0.0010 rad/s after it; 0.0039 on the throttle
figure). At a steady 1 m/s with 0.3 rad/s held the steering setpoint's sd is 0.0002 rad (0.0003
with source 0): the measured speed's noise does not reach the steering.

**Laps of `lane_keep_lap` at 2 m/s, pure pursuit, D10's values (measured).**

| lap | PX4 speed source | `max_decel_mps2` | verdict | lane max / p95 (m) | junction / curve max (m) | stops along (m) | yaw-rate error p95 (rad/s) | servo reversals / s, junction | lap (s) |
|---|---|---|---|---|---|---|---|---|---|
| L0_1 | throttle | 1.5 | PASS | 0.034 / 0.027 | 0.034 / 0.013 | +0.013, -0.006 | 0.320 | 16.7 | 20.6 |
| L1_1 | measured | 1.5 | PASS | 0.025 / 0.020 | 0.024 / 0.020 | +0.020, +0.005 | 0.056 | 4.2 | 20.7 |
| L1_2 | measured | 1.5 | PASS | 0.024 / 0.020 | 0.019 / 0.020 | +0.014, +0.006 | 0.060 | 3.6 | 20.6 |
| L3_1 | measured | 3.0 | PASS | 0.023 / 0.019 | 0.011 / 0.021 | +0.007, +0.002 | 0.059 | 4.2 | 19.9 |
| L3_2 | measured | 3.0 | PASS | 0.024 / 0.020 | 0.018 / 0.021 | +0.016, -0.014 | 0.063 | 4.6 | 20.1 |
| P2L (fresh session, the script's values) | measured | 1.5 | PASS | 0.024 / 0.020 | 0.017 / 0.021 | +0.014, -0.003 | 0.068 | 3.6 | 20.5 |

The servo's 16-19 reversals a second in the junction (D10's open finding) were the throttle
figure's: with the measured speed 3.6-4.6. With the throttle figure the same profile at 3.0 m/s^2
had failed (D10: 0.058-0.077 m).

**Not changed, still there.** A speed setpoint of 0 switches PX4's speed PID off (D9, limit 2):
every stop is the motor braking alone, covered on the planning side by `stop_run_on_s` (D10).
(Since D14 an option of PX4 brakes to standstill; the simulator uses it.)
The rate status message does not log the speed the controller steered with (the figures above
rebuild it from the speed status). `AckermannAttControl` keeps its own throttle figure for a
yaw-rate limit. The rover's firmware is not touched: whether the rover gets the patch needs a
measurement of its speed estimate (T265) first and is the user's decision.

### D12. Braking at 3.0 m/s^2 again, and pure pursuit stays the simulator's steering law

Measured 2026-12-12, evidence `log/scenario_checks/fffb_sim/` (`summary.md`, the per-run tables,
`NOTES.md`). Every run in PX4's speed and rate mode, PX4 with D11's patch and the follow-up below.

**PX4 follow-up (469563b48b).** D11's measured speed is the local velocity rotated into the body
frame; before the first attitude sample the quaternion was the identity. The measured speed is
now valid only once an attitude sample has arrived. Standing armed with 0.3 rad/s commanded for
3 s, repeated on this build: steering setpoint 0 in all 30 samples, no motion.

**Braking.** `max_decel_mps2` of the simulator's 2 m/s profile is 3.0 again (D10 had 1.5 because
of the throttle figure; a PX4 without the patch still needs 1.5). Five laps of `lane_keep_lap`
at 2 m/s with pure pursuit: all PASS, lane deviation max 0.022-0.026 m, p95 0.019-0.020 m, stops
within 0.015 m, 2.0-3.2 servo reversals a second in the junction, lap 20.0-20.2 s.

**The steering law at run time.** `steering_law` is accepted by the plugin's parameter callback
(another value is refused with the reason), so one session alternates the two laws. Found with
it and fixed: a run-time set copied the nominal control period (1 / `controller_frequency`) into
the tracking, and the measured one came back only when the estimate changed. At a capped
real-time factor the estimate stays constant: the feed-forward law led by 0.5 s instead of 0.1 s,
turned into J1 0.75 m early and failed the lap at 0.219 m. The measured period is now put back
after every run-time set (test `RunTimeSetKeepsTheMeasuredControlPeriod`). The laps before the
fix ran at the simulator's own timing, where the estimate changes every cycle; two laps per law
repeated after it gave the same figures.

**Pure pursuit (PP) against feed-forward plus feedback (FF), the model phase's values
(`ff_lead_s` 0.05, `ff_lead_periods` 1.0, `ff_window_s` 0.30, `fb_length_time_s` 0.5, 0.25-0.6 m,
`fb_damping` 0.8, `fb_max_approach_rad` 0.35), laws alternating; means, ranges in brackets.**

| runs | measure | PP | FF |
|---|---|---|---|
| laps at 2 m/s, the simulator's timing (5 each) | verdict | 5 PASS | 5 PASS |
| | lane max / p95 (m) | 0.025 (0.022-0.026) / 0.020 | 0.017 (0.017-0.018) / 0.016 |
| | junction / curve max (m) | 0.018 / 0.020 | 0.014 / 0.017 |
| | stops along, mean abs / max (m) | 0.008 / 0.015 | 0.012 / 0.026 |
| | heading at the start-place stop (deg) | 2.5 | 0.7 |
| | servo reversals / s, junction | 2.9 (2.0-3.2) | 3.8 (3.1-4.5) |
| | yaw-rate error p95 (rad/s) | 0.069 | 0.072 |
| lane goals from standstill before the west half circle (2 each) | lane max (m) / stop yaw (deg) | 0.020 / 3.0, 3.2 | 0.017 / 1.0, 1.1 |
| returns to the top place (2 each) | along, across (m) | within 0.018, 0.013 | within 0.012, 0.015 |
| laps at the rover's timing (real-time factor 0.20; 100 / 50 / 200 ms; 2 each, after the fix) | verdict | 2 PASS | 2 PASS |
| | lane max (m) | 0.024, 0.023 | 0.025, 0.036 |
| | junction max (m) | 0.014, 0.013 | 0.025, 0.036 |
| | servo reversals / s, junction | 7.2, 5.7 | 5.0, 5.0 |
| `pass_box_on_straight`, lane borrowing (2 each) | verdict / min clearance (m) | 2 PASS / 0.201 | 2 PASS / 0.188 |
| | last metre, left corner (m) | 0.082 | 0.094 |
| `pass_box_on_arc`, lane borrowing (2 each) | verdict / min clearance (m) | 2 PASS / 0.200 | 2 PASS / 0.196 |
| | last metre, left corner (m) | 0.084 | 0.094 |
| `stop_for_box` at 2 m/s (2 each) | verdict | 2 FAIL (the copy's limit, below) | 2 FAIL (the same) |
| | clearance at the stop (m), the copy's limit 0.20, the file's 0.27 | 0.215, 0.237 | 0.231, 0.229 |

**Decision: pure pursuit stays** (`steering_law` unset in the simulator's files; the rule was set
before the runs: FF only with every run passing, a lap gain of at least 0.005 m, no more than a
quarter more servo reversals, passes within 0.01 m of clearance, and the rover-timing laps not
worse). FF gains 0.008 m of lane maximum at the simulator's timing and stops straighter. Against
it: 31 % more servo reversals in the junction, 0.013 m less clearance in the straight pass, and
at the rover's 0.1 s control period its junction deviation is about twice pure pursuit's (it
turns in earlier and drifts to the inside of J2; no weave). The rover is what the law would be
for, so the gain does not carry. FF stays an option of the plugin; a retune at the rover's
period was not tried.

**The box stop (corrected after the suite's round 6).** `stop_for_box` at 2 m/s came back FAIL
with both laws: the rover stands 0.215-0.237 m before the box. That was the limit of the copy
used for the 2 m/s runs (`log/scenario_checks/acc5/stop_for_box_sim.yaml`, still round 5's first
0.20 m); the package file has had 0.27 m since round 5 and every one of these stops is within
it. No creep after the stop. The copy now has 0.27.

### D13. `RO_YAW_RATE_P` 0.02: the servo follows the command at the rover's control period too

Measured 2026-12-12, evidence `log/scenario_checks/servo/` (`NOTES.md`, the tables, `stages.py`).
Every run in PX4's speed and rate mode, pure pursuit, `lane_keep_lap` at 2 m/s. "Rover's timing":
controller 100 ms, velocity smoother 50 ms, real-time factor capped at 0.20. Counted: direction
changes of the signal per second in the junction (a change counts once the signal has come back
by 5 mrad; "large" is a swing over 2 degrees). The junction lasts about 3.1 s, so one change is
0.3 per second.

**Before (D9's 0.05, D11's patch).** At the simulator's own timing the servo changed direction
3.3-3.9 times a second for a command of 2.0; at the rover's timing 5.7-6.4 times (1.9-2.2 large)
for a command of 1.3.

**Stage by stage at the rover's timing** (PX4's log at full rate for these runs; PX4's servo
output equals Gazebo's `servo_0` within 0.3 mrad and 0 ms):

| stage | direction changes / s (large) |
|---|---|
| controller, smoother, `/cmd_vel`, the setpoint PX4 receives | 1.3 (0.6) |
| feed-forward `atan(wheel base x yaw rate / speed)` | 0.6 (0.6) |
| PID share of the steering setpoint | 4.4-5.1 (0) |
| of it P / I | 4.1-5.1 / 1.9 |
| steering setpoint = servo | 5.7-6.4 (1.9-2.2) |

PX4 gets a setpoint every 10 ms, never late; its value changes about 10 times a second in stairs
of median 0.05 rad/s (p90 0.10-0.14). At each stair P x step pushes the wheels past the
feed-forward for the 20-30 ms the yaw rate takes to follow; the yaw rate overshoots and P comes
back: two direction changes per stair.

**One lap each with a share switched off, rover's timing:**

| setting | servo / s (large) | lane max (m) | verdict |
|---|---|---|---|
| P 0 (I 1.0) | 1.9 (0.6) | 0.024 | PASS |
| P 0 and I 0 (feed-forward alone) | 1.3 (0.7) | 0.026 | PASS |
| I 0 (P 0.05 alone) | 7.4 (1.6) | 0.027 | PASS |
| `RA_RATE_SPD_SRC` 0 (the throttle figure) | 13.3 (6.0) | 0.082 | FAIL (p95 0.071) |

**Decision: `RO_YAW_RATE_P` 0.02** in the `--fast-wheels` values of `scripts/start_px4_sitl.sh`
(simulator only; P 0 gave the same counts, 0.02 is the smaller change and keeps a P share).
A PX4 parameter is enough; no code change.

| timing | measure | P 0.05 | P 0.02 |
|---|---|---|---|
| rover's (2 + 4 laps) | servo / s (large) | 5.7, 6.4 (1.9, 2.2) | 1.9-2.0 (0.6-0.7) |
| | command / s (large) | 1.3 (0.6) | 1.3-2.0 (0.6-0.7) |
| | lane max (m) | 0.024, 0.021 | 0.020-0.023 |
| simulator's own (2 + 5 laps) | servo / s (large) | 3.9, 3.3 (1.3, 1.0) | 1.9-2.0 (0.6-0.7) |
| | lane max (m) | 0.027, 0.025 | 0.023-0.026 |

With 0.02 the servo's count equals the controller's in six of the nine laps and is one change
(0.6-0.7 a second) above it in three; the six changes left in the junction are the turn itself
(largest swing 11 degrees, in and out) and the controller's own.

**Confirmation, a fresh session from the script (value read back, nothing set at run time):**
standing armed with 0.3 rad/s commanded for 3 s the steering setpoint is 0 in all 300 samples;
a 0.3 rad/s kick at 2 m/s overshoots 7 % (29 % with 0.05 in D9), no sustained cycle, the tail is
less damped (yaw-rate deviation 0.005 rad/s against 0.001); three laps PASS (lane max
0.023-0.026 m, stops within 0.014 m); two lane goals from standstill before the west half
circle PASS (lane max 0.020 / 0.019 m, stop yaw 1.8 / 2.0 degrees).

**Not measured with 0.02:** the kick at 2.5 m/s, the feed-forward plus feedback law, the box
stop and the lane-borrow scenarios (they run with the next phase), `RO_YAW_ACCEL_LIM` (800
deg/s^2, the airframe's value) as an alternative. **Seen and not pursued:** at the capped
real-time factor one lap of two fails on `position_state` alone, with 0.05 and with 0.02 (13
and 23 samples "unconfirmed" while standing after the final stop); the steering is not involved.
The rover's parameters are not touched.

### D14. PX4 brakes to standstill at a zero speed setpoint (`RA_STOP_BRAKE`, simulator only)

Measured 2026-12-12, evidence `log/scenario_checks/px4brake/` (`NOTES.md`, `table_stops.md`,
`table_laps.md`). Every run in PX4's speed and rate mode with pure pursuit and D13's
`RO_YAW_RATE_P` 0.02.

**PX4 patch 2 (fork, 6a81d7c484).** `RoverControl::speedControl` takes `brake_at_zero`
(default false). While the rate-limited speed setpoint is 0 and the measured speed is not, the
throttle is the speed PID's proportional term against the measured speed; the integral stays
reset (a kept integral would push the rover on after the stop: the lead's model, not measured).
The Ackermann module passes the new boolean parameter `RA_STOP_BRAKE` (default 0, PX4's
behaviour: throttle 0, the motor brakes alone, D9 limit 2); its measured speed is 0 below
`RO_SPEED_TH`, so the brake ends there. The differential and mecanum modules call the function
with the default. After an independent review: the brake runs only while the speed estimate is
valid (`v_xy_valid`, after the first attitude sample) and less than 500 ms old, the rule of D11's
measured speed (a frozen estimate would otherwise hold a throttle at a stop command); the
parameter text and the docs say to use it with `RA_RATE_SPD_SRC` 1 (with the throttle's speed the
yaw-rate controller takes the braking throttle for reversing and steers the wrong way) and with
`RO_SPEED_TH` above the estimate's error at standstill. One unit test
(`speedControl.zeroSetpointWhileMoving`: throttle and integral with and without the option, the
brake's sign both ways, saturation, standstill), one docs item with a warning to check the ESC's
brake and reverse behaviour first. `scripts/start_px4_sitl.sh` sets 1 with `--fast-wheels` and
the reversible mapping only (without it a negative throttle is a slower forward wheel).

**Straight stops by a zero on `/cmd_vel` (measured; my recount from Gazebo's pose agrees
within 0.01 m):**

| from | `RA_STOP_BRAKE` 0 | `RA_STOP_BRAKE` 1 |
|---|---|---|
| 0.30 m/s | 0.153 m, time constant 0.48 s | 0.062, 0.062 m, 0.16 s |
| 1.0 m/s | (0.49 m, D9) | 0.178, 0.195 m, 0.16-0.17 s |
| 2.0 m/s | 0.988 m, 0.48 s | 0.590, 0.646 m, 0.21-0.23 s; 0.533, 0.547 m in the confirmation below |
| 1.0 m/s with 0.5 rad/s held | not run | 0.159 m |

No reverse motion after a stop (at most 0.0001 m), no hunting (the last 5 s of every stop at
most 0.0004 m/s, throttle 0), pitch 0.00 deg. From 2 m/s the throttle is at -1 for 0.01-0.02 s
and two diagonal wheels spin backward for 0.6-0.8 s while the body still rolls forward; heading
within 0.1 deg. Standing armed for 10 s: throttle 0 in all 999 samples. A push to 0.23 m/s is
braked out within 0.3 s (0.33 m/s and 1.2 s with 0). A start right after a stop: dead time
0.046 s, t90 0.40 s (0.027 / 0.37 s with 0, from a rover still rolling at 0.016 m/s).

**The planning side.** `stop_run_on_s` of the simulator's profile 0.45 -> 0.21 (the run-on
0.062 m from 0.30 m/s, divided by 0.30). Three laps of `lane_keep_lap` at 2 m/s: PASS, lane
deviation max 0.023-0.025 m, stops along -0.021..+0.016 m (mean -0.001), servo 1.9-2.0
direction changes a second in the junction, lap 19.3 s (20.0-20.2 s in D12). Scenarios once
each (real-time factor 0.33-0.52, most runs indicative):

| scenario | now | round 6 |
|---|---|---|
| `stop_on_cancel` (2 m/s copy) | PASS, 0.622 m from 1.96 m/s | PASS, 0.863 m |
| `stop_for_box` (2 m/s copy) | PASS, 0.227 m before the box | 0.231 / 0.205 m |
| `drive_and_stop` (2 m/s copy) | PASS, lane max 0.025 m | PASS, 0.029 m |
| `box_appears_after_curve` | PASS, 0.214 m | PASS, 0.187 m |
| `box_ahead_brakes` | PASS, 0.196 m | PASS, 0.197 m |
| `crossing_box_nearside` | FAIL, 0.0024 m at 1.10 m/s, pitch 0.00 deg | FAIL, 0.004 / -0.001 m, pitch up to 5.79 deg |
| `crossing_box_behind_parked` | FAIL, 0.0067 m at 0.94 m/s, pitch 0.00 deg | FAIL, -0.002 / -0.022 m |
| `pass_box_on_straight` (borrowing) | PASS, 0.183 m | PASS, 0.186 m |
| `both_lanes_blocked_then_clear` (borrowing) | PASS | PASS |

A session started from the files (nothing set at run time): `RA_STOP_BRAKE` read back 1,
`stop_run_on_s` 0.21; a lap PASS (lane max 0.022 m), `stop_for_box` PASS (0.241 m).

**Confirmation on the merged code** (`main` 4a1131c with the review's changes, PX4 6a81d7c484;
evidence `log/scenario_checks/confirm24/`): builds and tests pass (`ackermann_nav2_bringup`
170, `frenet_pursuit_controller` 198, `driving_scenarios` 369; `unit-RoverControl` 6 of 6);
the session comes up, Gazebo's odometry TF topics are gone and one node publishes
`odom -> ackermann/base_link`; stops from 0.30 m/s 0.061 / 0.063 m, from 2 m/s 0.533 / 0.547 m
(no reverse, pitch 0); PX4's speed estimate while standing at most 0.009 m/s, the brake's speed
0 in all samples; two laps PASS (lane max 0.025 m, stops -0.020..+0.007 m, servo 1.9-2.0 a
second), `box_appears_after_curve` PASS (0.218 m), `stop_for_box` PASS (0.212 m),
`pass_box_on_straight` PASS (0.182 m). The laptop was loaded (real-time factor 0.26-0.38,
`sim_doctor` FAIL on it; only `pass_box_on_straight` at 0.46 is valid): these runs are
indicative. The 2 m/s stops end 0.05-0.10 m shorter than above, with less wheel slip (0.43-0.45
s against 0.59-0.77 s); the review's change can only brake less (from code), so the difference
comes from the run's conditions (hypothesis: the speed estimate's delay in simulated time
changes with the real-time factor, and with it the slip; not tested).

**The closed-loop model** (test code): the plant's lag after a zero speed command 0.485 ->
0.16 s (measured above). The obstacle-stop test's upper bound 0.17 -> 0.18 m:
the model's largest stop distance with the faster brake (0.177 m) rounded up, as 0.17 was before
(the user: a reasonable value, no more); the lower bound (0.05 m, never touched) is unchanged.
`ClosedLoop.SpeedRateDriveStopRunOn` keeps the drive without the option (0.485 s, 0.45), now
labelled as that.

**Open findings.**
1. When the measured speed reaches 0 while a yaw rate is still commanded, PX4's steering
   setpoint points against the turn for one 10 ms sample (+0.54 against -0.18 rad/s before):
   the rate controller still sees the brake's negative throttle of the previous cycle, and D11's
   `steeringSpeed` takes it for a start in reverse. The true yaw rate never went against the
   turn (0 of 93 samples). In this stack the yaw-rate command is v x curvature, 0 with the zero
   speed command (from code); a residue from the velocity smoother's ramp is possible
   (inference).
2. Once in seven stops (from 2 m/s) PX4's speed estimate read -0.030 m/s, at `RO_SPEED_TH`, for
   0.66 s after the stop; the brake pushed along the motion (+0.015 throttle) and the rover
   moved 0.017 m on. `RO_SPEED_TH` has to be above the estimate's error at standstill; not
   tuned.

**Not changed:** the rover's firmware and parameter files; `--rover-speed` (the rover's
firmware) and `--official` keep 0. **Not measured:** the 1.0 m/s and the turn stop with 0,
stops while reversing, a turn stop from 2 m/s, the option with `RA_RATE_SPD_SRC` 0, laps at the
rover's control period, the kick at 2.5 m/s, the rest of the suite, the real rover.

## Baseline of PX4's loops and the laps (measured 2026-12-11, before any tuning)

Measured with the velocity-mode drive of before D8 (2.31 m/s at full throttle): its under-steer,
heading jolts and speed loop numbers describe that drive, not the present one (D8's tables).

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
