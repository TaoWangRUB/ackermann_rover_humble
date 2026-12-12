## Context

The user's words (2026-12-10):

- "what's the current max speed of max acc and jerk? it's now running too slow speed. if 2m/s or
  10m/s with 3m/s^2 a reasonable limitation for the current rover rc?"
- The lead's answer: today 0.30 m/s (max = min), 0.5 m/s^2, no jerk limit; the drive mapping caps
  at 0.8 m/s commanded (0.46 m/s in the simulator); 2 m/s is reasonable for the simulator and for
  the rover after its calibration; 10 m/s is not (about 140 km/h scaled to a car, the lead's own
  Froude-scaling estimate).
- "put 2m/s for sim / since anyway there's calib steps on the real rover, apply higher speed in
  sim is fine"

Standing decisions: the real stack stays in the loop (RTAB-Map, the course localizer, Nav2, PX4
SITL, RoverManual); the real rover's values stay until the user calibrates it; distance errors
are taken at `ackermann/base_link` (rear axle centre).

Facts checked for this change:

- `nav2_bringup.launch.py` with `reversible_drive:=true` (the rover's boot units and the simulator
  session) gives the velocity smoother `max_velocity [0.5, 0, 2.0]` and `min_velocity
  [-0.3, 0, -2.0]` after the parameter file. A speed profile for the smoother must come after
  that override.
- Nav2 1.3.11 (Jazzy binaries): `ControllerServer::computeControl` paces its loop with
  `rclcpp::WallRate(controller_frequency)`; the velocity smoother's timer is a 20 Hz
  `WallTimer`. In a simulation at real-time factor r < 1 a control cycle is 0.1 s x r of sim
  time (unless the loop overruns). The earlier "0.27 s at RTF 0.37" in the Frenet design was
  0.1 / 0.37, derived, not measured.
- PX4's Gazebo wheel bridge sets the wheel speed to output - 100 rad/s; airframe 51000 maps the
  reversible motor onto `SIM_GZ_WH_MIN1..MAX1` = 70..130 (+-30 rad/s); wheel radius 0.0385 m, so
  full throttle is 1.155 m/s today. SITL keeps parameters across restarts.
- The simulator session spawns `ackermann_rover.urdf` (not `_custom`); same wheel and camera
  values.
- The simulated D435i's depth image has a near clip of 0.30 m
  (`_d435i_sensors.urdf.xacro`); the depth scan reaches 2.5 m (`obstacle_max_range`). The camera
  is 0.187 m ahead of base_link, the footprint a 0.22 m circle around base_link, the chassis
  front 0.237 m ahead of it. (Measured with the circle. Since 2026-12-11 the footprint is the
  body's outline grown by 0.05 m, its front 0.287 m ahead of base_link: add-lane-borrow-pass
  D6; the circle carried Nav2's default padding of 0.01 m, so it reached 0.23 m.)

## Goals / Non-Goals

Goals (simulator session, lane goals and laps): up to 2.0 m/s on straights; 3.0 m/s^2 speeding up
and braking; 1.0 m/s^2 across (1.48 m/s on r 2.2 m, 1.34 m/s on r 1.8 m); at least 0.30 m/s
while moving; quality as at 0.30 m/s (base_link deviation max 0.089 m, 95 % 0.05 m; stops inside
the goal checker, 0.10 m along, 0.35 rad); a stop 0.05 to 0.15 m before an obstacle; course
position confirmed; RTAB-Map, both cameras and Nav2 healthy; tilt at most 5 degrees.

Non-goals: any change to the real rover's values or its launch; the rover's calibration (the
user's step); free-space goals (MPPI keeps 0.5 m/s); a jerk limit (none is asked; reported).

## Decisions

### S1. Simulator-only files behind empty launch arguments

`speed_params` (ackermann_nav2_bringup), `nav2_speed_params` (robot_bringup) and
`drive_calibration` (px4_bringup) default to empty. With them empty every node gets the parameter
lists it always had; the tests prove it. `start_sim_session.sh` passes the simulator's files and
`start_px4_sitl.sh --fast-wheels` unless `--rover-speed`, and prints the profile in its banner.
Reason: one switch per launch file, visible in the session's command lines, nothing the rover's
boot units could pick up by accident. `speed_params` reaches only the controller server and the
velocity smoother, last in their lists, so it wins over the parameter file, the FollowLane file
and the launch's drive limits; the reverse limit (-0.3 m/s) stays. A missing file is an error at
launch. In px4_bringup a parameter list cannot leave an entry out, so without a calibration file
rover_manual_mode gets px4_bridge.yaml a second time (no change).

### S2. Drive calibration

`--fast-wheels` sets `SIM_GZ_WH_MIN1/MAX1` to 40/160 (reversible) or 100/160: +-60 rad/s, 2.31 m/s
at full throttle, headroom above 2.0 m/s. `MAX1` is now set on every start (130, the airframe's
value, without the option), because SITL keeps parameters. `RO_MAX_THR_SPEED` follows (2.31) for
PX4's own closed-loop modes. `--official` is unchanged and refuses `--fast-wheels`.
`sim_drive_calibration.yaml`: `max_speed` 2.31 (the full-throttle speed, so throttle = speed /
2.31 is open-loop right), `min_throttle` 0.13 (0.30 m/s), forward cap 1.0 (the speed limits are
Nav2's; a throttle step test needs full throttle), reverse cap 0.13 (0.30 m/s, the stack's
reverse limit), dead band 0.05 m/s as on the rover. A table instead of one scale factor only if
the throttle steps show the drive is not linear. The file's header says how the user fills the
same values on the rover later.

Since `add-sim-speed-rate-drive` D8 (2026-12-11) the simulated wheels are motors with limited
torque and the numbers above changed: `--fast-wheels` sets `SIM_GZ_WH_MIN1/MAX1` to 0/200
(reversible) or 100/200, +-100 rad/s, 3.85 m/s at full throttle (`RO_MAX_THR_SPEED` 3.85), and
`sim_drive_calibration.yaml` holds `max_speed` 3.85 with `min_throttle` and the reverse cap
0.0779 (0.30 m/s). The commanded speed is then the speed the drive settles at (time constant
about 0.5 s), no longer the speed it has within one sample. The measurements of this change were
taken on the drive of before.

### S3. Speed profile

FollowLane 2.0 / 0.30 m/s, 3.0 / 3.0 m/s^2, 1.0 m/s^2 across. The velocity smoother gets
`max_velocity [2.0, 0, 2.0]` and `max_accel/max_decel` +-6.0 m/s^2: the controller (10 Hz wall)
changes its command by at most 3.0 x 0.1 x RTF m/s per cycle, at most 0.30 m/s; the smoother
(20 Hz wall) steps 6.0 x 0.05 = 0.30 m/s per cycle, so it passes every change, including the stop
from 0.30 m/s, in one cycle and never reshapes the profile. Jerk: the profile changes its
acceleration in steps, the controller sends a staircase, PX4's `RO_*_LIM` are off and Gazebo's
joint controller sets the wheel speed at once (slip limited, mu 0.5, about 4.9 m/s^2). No jerk
limit is proposed until the measurement shows a reason (tilt, slip, lane loss).

### S4. Tracking at speed (provisional)

From the closed-loop model with today's plant (steering dead time 0.125 s + lag 0.105 s, 0.32 rad
per unit left and 0.39 right; speed dead time 0.10 s + lag 0.04 s; measured at 0.30 m/s) at
control periods 0.025 to 0.1 s of sim time (RTF 0.25 to 1), two seeds, a lap, both junction
routes and a 12 m straight: `lookahead_time_s` 0.8, `lookahead_max_m` 0.6 (the rover's cap),
`latency_s` 0.10, `speed_latency_s` 0.10, with the planner change of S9.

Cause of the remaining sensitivity (model traces, `SimSpeed.DISABLED_Trace`): above 0.75 m/s the
0.6 m cap holds, so at 2.0 m/s pure pursuit looks 0.3 s ahead, little more than the steering's
dead time plus lag (0.23 s) plus up to one control period. The loop then lives on the latency
prediction (measured speed and yaw rate, constant over `latency_s`): with 0.05 s the rover weaves
on a straight with a swing growing from 0.2 to 17 cm in 8 m (period about 1.1 s), the plan
staying at the lane centre; with 0.20 s the yaw-rate term of the prediction is too strong and the
steering command chatters, changing sign every one or two cycles. The look-ahead time has no
effect at speed (the cap holds). A longer cap widens the latency window but cuts the junction
curves at the curve entries (cap 0.8 m: 8.9 cm, 1.0 m: 12.3 cm, 1.2 m: 16.9 cm, 1.6 m: 31.4 cm
with the measured plant). No look-ahead and latency pair keeps the goal's limits over the plant
variants (map below). A wider margin needs a change of the pursuit law, not of its values, for
example the trajectory's curvature fed forward at the predicted pose with pure pursuit acting on
the error only (a longer look-ahead without cutting), or the prediction from the commands in
flight instead of the measured yaw rate. Not done here: the simulator measurement of the steering
response at speed decides first.

### S5. Collision check length and the camera's reach

`collision_check_length_m` >= (v^2 - v_min^2) / (2 decel) + approach + v (speed latency + one
control period + one costmap update) + stop margin = (4.0 - 0.09) / 6.0 + 0.5 + 2.0 (0.10 + 0.10
+ 0.20) + 0.15 = 2.10 m (speed latency 0.10 s, S11, S13); a lane change past an obstacle (brake to 0.30 m/s on the first blocked
plan, confirm while braking, move out over about 1.05 m) needs 2.1 to 2.2 m at 2.0 m/s: set
2.2 m. With the 0.22 m footprint the check reaches 2.42 m ahead of base_link (with the outline
footprint of 2026-12-11, front 0.287 m: 2.49 m, 0.21 m to spare); the depth scan
reaches 2.5 m from the camera, which is 0.198 m ahead of base_link by TF (`d435i_depth_frame` at
0.198, 0.018, 0.183), so 2.70 m: 0.28 m to spare. Close up the camera sees nothing nearer than
0.30 m (the simulated sensor's near clip); every beam to an obstacle that close reads -inf
(measured with a box 0.125 m from the camera), so the costmap neither marks nor clears it. An
obstacle straight ahead leaves the camera's sight when base_link is 0.498 m from it, the
footprint 0.278 m and the chassis front 0.261 m. The stopping distance from 2.0 m/s (2.18 m) is
about eight times that range: the decision to stop is made in sight, and the stop (0.10 to 0.15 m
before the obstacle in the model) drives its last 0.10 to 0.18 m on the local costmap's memory of
it, at 0.30 m/s (the approach of S10).

### S6. Control period on the node clock

`ControlPeriodEstimator` (frenet_pursuit_controller, ROS-free): the mean of the last 10 intervals
between calls on the node clock, starting at the nominal period; only calls where the clock moved
count; an interval over 1 s (no goal between two goals) or a clock running backwards (a
simulation reset) starts over; more than 2 calls in a row on a standing clock (a paused
simulation) start the window over from that time without changing the estimate. Reason: the
period sets the speed profile's steps and the stop's half-cycle rule; with the server on wall
time the sim-time period is 0.1 s x RTF, which no fixed value matches.

### S7. Measurements in the simulator

Tools in the lead's scratchpad (`step7/tools`): throttle steps with Gazebo's true pose
(calibration, speed dead time), control period on both clocks, plant latency at 1 and 2 m/s,
lane frame rate and acceptance, collision monitor state. See tasks.md.

### S8. The rover unchanged, proven by tests

- `ackermann_nav2_bringup/test/test_speed_params_launch.py`: without `speed_params` the
  controller server and the velocity smoother get the same number of parameter sources and the
  rover's values (FollowLane 0.30 / 0.30 m/s, 0.5 / 0.5 m/s^2, check 2.0 m; smoother
  [0.5, 0, 2.0], [-0.3, 0, -2.0], +-2.5 m/s^2), free space and on lanes, composed too; with the
  simulator's file it comes last, wins, and no other node changes.
- `px4_bringup/test/test_launch_drive_calibration.py` and `test_sim_drive_calibration.cpp`:
  rover_manual_mode keeps 2.0 / 0.25 / 0.4 / 0.3 / 0.05 without the file; with it 2.31 / 0.13 /
  1.0 / 0.13 / 0.05, and the commanded speed is the driven one from 0.30 to 2.31 m/s (3.85 /
  0.0779 / 1.0 / 0.0779 / 0.05 and 0.30 to 3.85 m/s since `add-sim-speed-rate-drive` D8).
- `robot_bringup/test/test_nav2_speed_params.py`: Nav2 gets an empty `speed_params` by default,
  the given file otherwise, and no boot unit under `scripts/systemd` passes a simulator-only
  argument.

### S9. Lateral moves as long as at the rover's speed

The planner's candidates have horizons in time (2 to 8 s); a candidate removes its offset over
the distance the speed profile covers in that time. At 0.30 m/s that is 0.6 to 2.4 m, at 2.0 m/s
4 to 16 m. Trace of junction route B (period 0.1 s, seed 2, before the change): a re-plan from the
measured state at a curve entry (5 cm off, with the inherited slope) made the quintic overshoot to
+12 cm, and the re-plans from the held state every 5 cycles restarted a full-length move from the
inherited slope and curvature each time, so the plan itself swung to -27 cm and came back over
about 5 m; the true offset followed the plan within 1 to 2 cm (the offset was in the plan, not in
the tracking). New parameter `lateral_length_speed_mps` (default 0, the old behaviour): when
greater than 0, a candidate of horizon T removes its offset over at most T times this speed; the
curvature and lateral acceleration limits reject the moves too short for the speed. The simulator
file sets 0.30 (the rover's lengths). Same trace: 28.5 / 26.7 cm max / 95 % before, 5.4 / 3.9 cm
after.

### S10. Obstacle stop: held, and commanded from 0.30 m/s

Cause of the touch at periods 0.025 and 0.037 s (trace at 0.025 s): the zero command came at a
true speed of 0.99 m/s and the rover ran 0.7 to 2 cm past the stop point. Every re-plan after that
clamps the stop to the rover's own position (`max(start.s, ...)`), and 2 to 4 mm of measurement
noise then exceed the stop rule's half cycle (0.375 cm at 0.025 s, 1.5 cm at 0.1 s): the
controller commanded 0.30 m/s again for a cycle (t 5.85 s and 6.85 s), each time moving the stop
point on (8.705 to 8.736 m), a ratchet into the obstacle. The shorter the period, the smaller the
half cycle, the more often it happened.

Rule (plugin, `obstacle_restart_distance_m`, 0.10 m): once the controller has commanded the stop
for an obstacle, it keeps the command at zero while the held plan still stops for an obstacle and
its stop point lies less than 0.10 m beyond the stop point of the moment it stopped. It drives
again when a plan finds the way free, or when the stop point has moved on by at least that
distance (the obstacle moved away). The rover's behaviour at 0.30 m/s is unchanged (every
existing model test gives the same numbers).

The hold alone does not cover a slower drive: the stop is commanded from about 1 m/s, so its
point moves with the drive's speed response. With a speed lag of 0.25 s (0.04 s measured) the
model ran 24 to 29 cm into the obstacle, and dead times x1.6 touched once. New profile parameter
`stop_approach_m` (default 0, the old profile): the last metres before a stop (path end or
obstacle) are driven at `min_speed_mps`, so the stop is commanded from 0.30 m/s whatever the
speed before. The simulator file sets 0.5 m with `obstacle_stop_margin_m` 0.15: every plant
variant stops short of the obstacle (2.0 to 14.9 cm, below); with 0.3 m and 0.10 m the lagging
drive still touched (6.5 to 8.2 cm). Cost: about 1.7 s per stop, the lap takes 1.4 s longer. At
0.30 m/s the profile is at `min_speed_mps` anyway, so the approach changes nothing there.

### S11. Speed command leads by the drive's delay and holds over the measured period

`speed_latency_s` is the drive's own speed response (dead time 0.05 + lag 0.05 s, measured in
the simulator, S13), and with `speed_hold_periods` 1.0 the plugin adds the hold from the
measured control period: the speed command is the profile's lowest speed over the stretch the
rover drives until the next command. A whole period, not half: a speed limit must hold at the
end of the hold interval (braking into a curve), and taking the lowest speed over the interval
keeps it at its start as well (speeding up out of a curve). The stop is not counted twice: it
keeps its half-cycle rule on the station predicted with `speed_latency_s` alone, and the hold
interval ends short of the stop. Default 0 (the speed at the predicted station); the simulator
file sets 1.0 and `speed_latency_s` 0.10 s (measured; the table below was made with 0.14 s,
the model's earlier plant).

Model, all four periods, measured plant (worst over the lap and junction routes A and B; goal stop
along; obstacle clearance from 2.0 m/s, costmap update 0.2 s):

| Setting | Entry speed over the limit | Goal stop | Obstacle clearance |
|---|---|---|---|
| before: 0.10 s, no hold | +0.42 to +0.58 m/s | 1.2-1.7 cm | 9.9-14.7 cm |
| 0.14 s, no hold | +0.21 to +0.35 m/s | 0.7-1.5 cm | 10.5-13.8 cm |
| 0.14 s, half a period | +0.15 to +0.21 m/s | 0.6-1.0 cm | 10.0-13.2 cm |
| 0.14 s, whole period (file) | +0.08 to +0.14 m/s | 0.5-1.1 cm | 11.6-12.9 cm |

Per arc with the file's setting (period 0.025 s): the lap's r 2.2 m arcs +0.02 / +0.06 m/s, the
r 1.8 m arcs +0.03 / +0.06, the junctions' r 1.1 m arcs +0.11 / +0.13 and r 0.7 m arcs +0.06 /
+0.10 at the first centimetres of the arc. The target of +0.05 m/s holds on the lane's arcs and
not on the tight junction arcs; a remainder of about 0.37 x decel x lag (0.04 m/s) is expected
from the drive's lag at the end of a braking ramp, the rest is not explained yet. Stops are not
later than before (the stop rule is unchanged; braking starts up to one period earlier). With a
speed lag of 0.25 s the entry excess is +0.56 to +0.62 m/s: the lead must be the drive's real
delay.

### S12. Steering law: pure pursuit (a feed-forward law was tried and removed)

A law with the trajectory's curvature fed forward at the predicted station plus pure pursuit on
the error only, and a steering latency that adds part of the measured control period, were built
and compared in the model over a grid of drives. The feed-forward law removed the weave on a 12 m
straight but did not flatten the arc entries (the lanes change curvature in a step, and the
feed-forward must turn in exactly the drive's steering delay before it); with the measured drive
it was not better than pure pursuit. The simulator file does not use either, so both options
were removed again (code, tests, parameters). Pure pursuit with the values of S4 stays.

### S13. Measured in the simulator (2026-12-10)

Sessions of the simulator profile on the laptop, real-time factor 0.48 to 0.54 unless stated.

| Measured | Result |
|---|---|
| Throttle 0.13 to 1.0 from standstill (true speed from Gazebo) | 0.308 to 2.310 m/s, true over expected 0.996 to 1.027: linear, 2.31 m/s at full throttle; `sim_drive_calibration.yaml` holds, no table |
| Speed steps from standstill, drive alone (`/cmd_vel`) | dead time 0.03-0.09 s, lag 0.03-0.11 s, both growing with the step (the wheels' acceleration limit) |
| Speed steps while moving (1 -> 2 -> 1 -> 0.3 -> 0 m/s) | dead time 0.03-0.04 s, lag 0.02-0.06 s, gain 1.00-1.01 |
| Steering from the controller's output (`/cmd_vel_nav`), laps at 1.0 and 1.5 m/s | dead time 0.07-0.09 s, lag 0.14 s, 0.35-0.40 rad per unit left, 0.27-0.39 right |
| Steering from the drive's input (`/cmd_vel`) | dead time 0.00-0.02 s, lag 0.11-0.14 s (the smoother and the monitor add about 0.07 s) |
| Speed from `/cmd_vel_nav` | dead time 0.03-0.09 s, lag 0.02-0.07 s |
| True steering rate | 99 % 1.3-1.8 rad/s, largest 2.2-4.9 rad/s: the URDF's 1 rad/s limit is not enforced |
| Real-time factor 0.12 (busy loops of my own) | steering dead time 0.00 s, lag 0.19 s (short drive): the wall-time hops shrink in sim time; RTAB-Map then gets no data for 5 s, the course position becomes unknown and the lane guard stops the goal |
| Zero steering, open loop, 1 m out at 1.0 m/s and back at 0.3 m/s | heading -4 deg: the open-loop drive does not hold its heading |

The model's plant (`test_sim_speed` `simPlant`) is the measured one: steering 0.08 s + 0.14 s,
0.38 / 0.33 rad per unit; speed 0.05 s + 0.05 s; its variants are the measured spread (no dead
time with a lag of 0.19 s, steering lag 0.19 s, speed lag 0.11 s) and dead times x 1.6. With the
file's `lookahead_max_m` 0.6, `latency_s` 0.10 and `speed_latency_s` 0.10 (the measured speed
response): laps and junctions 5.8 / 2.8 cm (max / 95 %), stop at the path end 1.2 cm, obstacle
clearance 11.6-12.7 cm; over the variants at most 8.9 / 5.8 cm (only the variant of a real-time
factor of 0.12 exceeds 5.0 cm at 95 %). No cell of the map (latency 0.05-0.25 s, cap 0.5-1.0 m)
keeps every variant inside 8.9 / 5.0 cm.

Found while measuring:

- The velocity smoother kept `max_velocity [0.5, 0, 2.0]` with the speed file given (its
  acceleration from the file did arrive). launch_ros writes the launch file's dictionary of drive
  limits as a parameter file keyed `/velocity_smoother`, the YAML files key the node
  `velocity_smoother`, and rclcpp applies the keys that match a node in the order they first
  appear, so the dictionary wins whatever the list order (checked with a parameter node and three
  files). `nav2_bringup.launch.py` now puts the speed file's values for those parameters into the
  dictionary itself; a launch test checks the dictionary.
- The collision monitor's approach scales the whole twist, `angular.z` included. With
  `angular_output: steering` that value is the steering command, so every approach also cuts the
  steering (raw data at 1.5 m/s on an arc: speed 1.48 -> 0.62-0.74 m/s and steering 0.36-0.44 ->
  0.15-0.22 per unit, a ratio of about 0.5), and the rover runs wide. The monitor projects the
  steering command as a yaw rate (0.37 rad/s at 1.48 m/s is a radius of 4 m against the arc's
  2.2 m), so on the arcs its path leaves the curve towards the outer markers and walls and it
  intervenes: 3 times in a lap at 1.5 m/s, up to 6 s long; 5 short ones at 1.0 m/s. One lap at
  1.5 m/s reached 15.5 cm deviation (10.0 cm at 95 %), the next 5.7 / 4.9 cm. This blocks laps at
  2.0 m/s; it is not a tuning value. Ways out (not done): a twist with a true yaw rate to the
  monitor (the lane controller's `yaw_rate` output with RoverManual turning yaw rate and speed
  into a steering angle, which changes the rover's drive mapping), or a steering-aware
  projection in front of the monitor.

### S14. Control loop timing at 2 m/s (simulator, 2026-12-10, evening)

Question (user): does the loop (Frenet planner and pure pursuit in one 10 Hz cycle) react fast
enough at 2 m/s, and why did a lap deviate more while other work loaded the laptop? Measured by
an agent with read-only probes; evidence in the session notes (`step8/timing`). Sim = simulated
time.

Rates as configured (V0): controller 10 Hz, smoother 20 Hz, local costmap 5 Hz, all paced on
wall time; odometry transform 25 Hz sim (relay capped at 30 Hz on Gazebo's 50 Hz). At a
real-time factor (RTF) of about 0.5 the controller therefore runs at 20 Hz sim (period 48-50 ms
sim), at an RTF of 0.2 at 50 Hz sim.

| Measured | Result |
|---|---|
| Planner time (`plan_time_us`, 65 re-plans in one lap) | median 121 us, 95 % 184 us, max 337 us; no "missed its desired rate"; controller_server 13 % of one core |
| `/scan` interval while driving | median 66 ms sim, 95 % 198-264 ms, max 363-627 ms (the simulated camera drops 1 to 19 frames at a time) |
| Chain controller -> `/cmd_vel` | 58-61 / 89-94 / 103-111 ms sim (median / 95 % / max), 1-2 % of the commands lost in the collision monitor (it waits for the transform at "now") |
| Three quiet laps (V0) | 5.9 / 5.0, 5.7 / 4.7, 6.7 / 5.1 cm (max / 95 %), the maximum always in the junction turns at about 1 m/s |
| Laps with 4 busy loops at nice 19 | RTF 0.22-0.26, 7.7-7.9 / 6.7-7.1 cm (fails the 5 cm limit at 95 %); the stack's own pose error unchanged (0.3-0.5 cm across), so localisation is not the cause; 16 busy loops: PX4 SITL no longer ran |
| V1: the rover's rates in sim time (controller 10 Hz, smoother 20 Hz, costmap 5 Hz sim) | laps 3.6 / 2.8 and 4.5 / 3.5 cm |
| V2: controller 20 Hz, smoother 20 Hz, costmap 10 Hz sim | laps 4.2 / 3.8 and 5.3 / 4.8 cm |
| Reaction: a box appears 1.4 or 2.0 m ahead at 2.0 m/s, lane pass off, 3 runs per variant and distance (18 runs) | no hit; the collision monitor acted first in 15 of 18 (first lower `/cmd_vel` 0.07-0.22 s median after the box exists, speed drops 0.15-0.27 s); clearance 0.14-0.19 m, once 0.003 m (V0, 1.44 m: no camera frame for 0.31 s after the box appeared). The camera's frame gaps are the longest stage |
| Odometry transform at 100 Hz (relay uncapped, Gazebo odometry 100 Hz) | the monitor passes every command, chain 11 / 26-32 / 31-45 ms sim; but at V2's rates and the same RTF the lap got worse: 7.9 / 6.8 against 5.3 / 4.8 cm (one pair) |

What the laps show, and what they do not (reviewed 2026-12-11): over 16 laps the 95 % deviation
follows the controller's period in sim time (r = -0.81) and the steering reversals per metre of
the controller's own output (r = +0.86 over 13 laps). The steering travel per metre is the same
in every lap (0.32-0.44 per metre), with 0.22-0.33 reversals per cycle in every variant, evenly
over the five cycles after a re-plan (so not the re-plan). That is a correlation, not a cause:
reversals per metre rise with the cycles per metre by counting alone; at the same period (about
50 ms sim) laps differ by more than 1 cm (3.5 and 3.8 cm at 95 % for V1's and V2's laps against
4.7-5.1 cm for V0); every condition has one to three laps; and the real-time factor moved with
everything else. The closed-loop model does not show the effect (worst over the periods 0.025 to
0.1 s: 4.4 / 3.2 cm, Measurements below). Measured for the lap under load: the load lowers the
RTF, the wall-paced controller then runs more cycles per metre, localisation stays as good, the
deviation rises. Why more cycles per metre track worse is open. Two readings, neither proven:
the measured delay of the chain moves with the RTF and with the transform's rate while
`latency_s` (0.10 s) stays, and the loop holds only in a narrow window of that delay (S4, the
robustness map); several cycles see the same 25 Hz odometry pose without its age. The velocity
smoother limits per configured period (Jazzy headers: no time step in `applyConstraints`), so in
sim time its limits are the configured ones divided by the RTF.

Further points of the same pattern (2026-12-11, round 5, footprint and blind-zone hold in the
stack, rates V0, laptop on a 45 W source; add-driving-scenarios, Simulator results): four laps at
2 m/s, max / 95 %: 6.6 / 4.8 cm at an RTF of 0.41; 6.4 / 5.9, 6.4 / 5.8 and 6.6 / 5.7 cm at 0.33,
0.34 and 0.36; the largest deviations again in the junction turns. The cause stays open (being
measured).

Decisions (lead):

- The rates stay as they are: controller 10 Hz, smoother 20 Hz, local costmap 5 Hz, relay 30 Hz.
  Raising the controller to 20 Hz would make the simulator's loop about 40 Hz sim and the lap
  worse by the pattern above, and reaction gains nothing from it: the monitor reacts on `/scan`
  before the planner (0.12 ms per plan) and the costmap. Splitting the tracker from the planner
  buys nothing for the same reason.
- The faster odometry transform is not kept (laps worse with the present `latency_s`); the
  monitor's wait stays.
- On the rover the loops run on real time, so load there does not raise the cycles per metre
  (it lengthens cycles and drops camera frames instead); the rover's rates are the best case
  measured here (V1). The effect is the simulator's, from running slower than real time.
- A pose prediction from the steering commands in flight (S4 names it) was tried in the model and
  dropped (S15): it does not widen the delay window. The lane controller computing at its period
  on the node clock was not better in the model either, and the model does not show the rate
  effect at all, so the cause stays open.

### S15. Pure pursuit predicting from the steering commands in flight (model only; not kept)

Tried on branch `wip/steer-predict` (lead's gates of 2026-12-11). Built: a ROS-free predictor
(`frenet_pursuit_controller/steer_prediction.hpp`) that keeps the steering commands sent and a
model of the drive's steering (dead time, then a first-order lag) and integrates the kinematic
bicycle from the pose's stamp to `latency_s` after the cycle with the steering angle the model
gives at each instant; the model's state is either the commands alone (a Smith predictor) or
pulled toward the angle measured from the yaw rate (`steer_correction_time_s`). Plugin parameter
`pose_prediction` (`measured_yaw_rate`, the default and today's, or `steering_commands`) with
`drive_steer_dead_time_s`, `drive_steer_lag_s`, `steer_correction_time_s`,
`steer_correction_min_speed_mps`. The speed prediction is unchanged. The closed-loop model got
plant options for the simulator's chain: odometry at 25 Hz of sim time (40 ms transform interval,
S14) and 20 ms late, noise 0.06 rad/s on the measured yaw rate, commands reaching the drive only at
the collision monitor's 25 Hz ticks (half a tick taken from the measured dead times), and a gate
that lets the controller compute only every 0.1 s of model time; and the steering reversals per
metre counted as the simulator's analysis counts them. Measured plant 0.08 + 0.14 s, the
controller's model of the drive at the measured values throughout (wrong for the variants).

G1, the rate effect (`SimSpeed.DISABLED_PeriodSweep`, lap and junction routes A and B, seeds 1
and 2): not reproduced. Today's prediction stays at 5.6-6.0 / 2.3-3.2 cm (max / 95 %) over the
periods 0.0125-0.1 s in every chain option and their combination (spread of the 95 % value
0.1-0.6 cm), while the reversals per metre follow the cycles per metre as in the simulator
(ideal chain 36.6 / 16.8 / 10.7 / 7.2 / 2.8 per m at 0.0125 / 0.025 / 0.037 / 0.05 / 0.1 s; with
odometry at 25 Hz they saturate at about 10 per m). In the model, more reversals per metre do not
cost tracking; what turns them into deviation in the simulator is not known. The change does not
address the rate effect.

| Today, chain | 0.0125 s | 0.025 s | 0.037 s | 0.05 s | 0.1 s |
|---|---|---|---|---|---|
| ideal | 5.9 / 3.0 / 36.6 | 5.8 / 2.8 / 16.8 | 5.8 / 2.5 / 10.7 | 5.8 / 2.7 / 7.2 | 5.6 / 2.5 / 2.8 |
| odometry 25 Hz | 5.8 / 2.5 / 10.0 | 5.8 / 2.5 / 9.7 | 5.8 / 2.6 / 9.5 | 5.7 / 2.5 / 7.3 | 5.6 / 2.5 / 2.7 |
| all options | 5.9 / 2.6 / 10.3 | 5.8 / 2.5 / 10.2 | 5.7 / 2.8 / 9.5 | 5.8 / 2.6 / 7.4 | 5.6 / 3.1 / 2.8 |
| commands 0.11 s, ideal | 6.8 / 3.2 / 36.8 | 6.8 / 3.3 / 16.2 | 6.7 / 3.1 / 10.4 | 6.5 / 3.1 / 7.4 | 6.8 / 3.4 / 3.0 |

(max cm / 95 % cm / reversals per m.) Horizons 0.15-0.22 s weave (8-10 cm max, 4-9 cm at 95 %);
0.08 s leaves 4.0 cm at 95 % at 0.1 s.

G2, the delay window (`SimSpeed.DISABLED_DelayWindow`; lap, junctions A and B, 12 m straight,
periods 0.025-0.1 s, seeds 1 and 2; worst max / 95 % in cm; look-ahead cap 0.6 m, ideal chain):

| Prediction | as measured | dead x0.6 | dead x1.6 | steering lag 0.25 | speed lag 0.25 | steering dead 0.20 |
|---|---|---|---|---|---|---|
| today (yaw rate, 0.10 s) | 5.8 / 2.8 | 7.3 / 5.5 | 6.4 / 4.5 | 11.8 / 7.6 | 6.2 / 3.6 | 28.9 / 16.8 |
| today + pose age (G3) | 5.8 / 2.8 | 7.3 / 5.5 | 6.4 / 4.5 | 11.8 / 7.6 | 6.2 / 3.6 | 28.9 / 16.8 |
| today, gate 0.1 s (G4) | 6.3 / 3.2 | 5.8 / 3.0 | 14.5 / 9.7 | 12.0 / 10.2 | 6.6 / 5.1 | 33.7 / 24.2 |
| commands 0.08 s | 6.5 / 4.0 | 6.6 / 3.9 | 13.1 / 8.2 | 18.3 / 11.4 | 8.2 / 5.7 | 27.7 / 18.0 |
| commands 0.11 s | 6.8 / 3.4 | 8.8 / 7.9 | 6.9 / 4.9 | 13.6 / 7.9 | 9.0 / 5.6 | 17.6 / 11.1 |
| commands 0.11 s, correction 0.1 s | 6.4 / 3.2 | 8.2 / 7.5 | 6.6 / 5.2 | 13.9 / 7.8 | 7.8 / 4.8 | 19.1 / 11.1 |
| commands 0.15 s, correction 0.1 s | 9.0 / 6.5 | 11.4 / 5.5 | 6.7 / 4.0 | 11.7 / 7.1 | 9.1 / 7.4 | 12.7 / 8.9 |
| commands 0.22 s, correction 0.1 s | 8.7 / 6.4 | 9.4 / 7.9 | 8.7 / 5.0 | 10.5 / 6.8 | 11.8 / 10.0 | 9.0 / 5.6 |

With the drive as measured now (0.08 + 0.14 s) today's prediction fails the goal (8.9 / 5.0 cm)
only for a steering lag of 0.25 s, and for a steering dead time of 0.20 s (x1.6 of the 0.30 m/s
plant the map of S4 was made with; x1.6 of today's plant, 0.128 s, holds at 6.4 / 4.5). No horizon
of the new prediction is better there and at most 0.5 cm worse elsewhere: the horizons that halve
the excess at 0.20 s dead time (0.11 s with correction: 19.1 / 11.1 against 28.9 / 16.8) do not
help a lag of 0.25 s and cost 0.9 / 2.0 cm at dead times x0.6; the horizons that bring 0.20 s
inside the goal (0.22 s) cost 2.9 / 3.6 cm with the measured drive. Like `latency_s` today, the
horizon must match the drive's delay; predicting from the commands does not widen the window. The
same holds with all chain options on (dead x1.6 today 15.4 / 9.8, commands 0.11 s with correction
6.8 / 5.0; but dead x0.6 6.1 / 2.9 against 8.3 / 5.7) and with look-ahead caps of 0.7, 0.8 and
1.0 m (no cap gives a row that passes). **G2 fails.**

G3, the parts: the pose age alone (today's prediction from the pose's stamp) changes nothing
without stale odometry; with all chain options it helps a lag of 0.25 s (9.9 / 6.6 against
13.6 / 10.5) and costs 1.6 / 1.1 cm at dead times x0.6 and 1.6 / 1.1 cm at x1.6: it does not pass
on its own. The yaw-rate correction moves the new prediction by a few millimetres either way.

G4, the gate (compute every 0.1 s of model time, hold between): reversals per metre flat
(2.1-3.2 per m at every period and chain option) but not the best tracking: 3.6 / 3.2 / 3.1 / 3.0
/ 2.5 cm at 95 % over the periods against today's 3.0 / 2.8 / 2.5 / 2.7 / 2.5, and outside the
window worse (dead x1.6
14.5 / 9.7; all chain options as measured 16.4 / 11.3).

Robustness of the new prediction (`SimSpeed.DISABLED_PredictionRobustness`, horizon 0.11 s,
model of the drive +-30 % in dead time and lag, the plant variants of S13): worse than today in
every variant, by up to 5.4 cm at 95 % (no dead time with a lag of 0.19 s, model lag -30 %); with
the correction up to 3.0 cm (steering lag 0.19 s, both -30 %).

Decision (lead, 2026-12-11): the predictor is dropped, as S12 was; nothing of it is merged, the
plugin and the simulator file keep today's prediction. The branch `wip/steer-predict` is the record. Worth keeping on
their own, test-only: the closed-loop model's chain options (odometry rate and delay, monitor
ticks, compute gate) and the reversal count, for the next attempt at the rate effect. Commands
(test binary `test_sim_speed`, `--gtest_also_run_disabled_tests`):
`--gtest_filter=SimSpeed.DISABLED_PeriodSweep` with `STEER_SWEEP_CORRECTION=0.1`;
`SimSpeed.DISABLED_DelayWindow` with `STEER_SWEEP_HORIZONS=0.08,0.11,0.15,0.19,0.22
STEER_SWEEP_CORRECTION=0.1 STEER_G2_CHAIN=ideal|all STEER_G2_LA_MAX=0.6,0.7,0.8,1.0`;
`SimSpeed.DISABLED_PredictionRobustness` with `STEER_ROBUST_HORIZON=0.11`.

## Risks / Trade-offs

- Tracking at 2.0 m/s depends on `latency_s` matching the drive's steering response within about
  0.05 s, and fails for dead times x1.6 or a steering lag of 0.25 s whatever the values (S4).
  Mitigation: measure the steering response at speed first (tasks 2.3, 2.6); a change of the
  pursuit law if the measured drive lies outside the window.
- The stop's precision depends on `speed_latency_s` matching the drive's speed response; the
  approach at 0.30 m/s keeps every variant short of the obstacle, at 1.7 s per stop (S10).
- The arc speeds exceed the lateral limit for the first 0.1 to 0.3 m of an arc (below).
- The last part of every obstacle stop is blind (S5).

## Measurements, closed-loop model (provisional)

`frenet_pursuit_controller/test/test_sim_speed.cpp` reads the controller parameters from the
files a simulator session loads, through the plugin's own parameter code. Worst over the lap,
junction routes A and B and a 12 m straight, control periods 0.025 / 0.037 / 0.05 / 0.1 s, seeds 1
and 2.

| Value | Model | Target |
|---|---|---|
| deviation max (base_link) | 4.4 cm | 8.9 cm |
| deviation 95 % | 3.2 cm | 5.0 cm |
| stop at path end, along | 2.5 cm | 10 cm |
| stop at path end, across | 0.2 cm | - |
| top speed on straights | 2.00 m/s | 2.0 m/s |
| obstacle stop from 2.0 m/s, clearance, all four periods | 9.9-14.7 cm | 5-15 cm |
| out of the camera's sight before the stop | 10.2-17.7 cm driven blind, at 0.30 m/s | - |

Arc speeds (reading checked, `arc_entry` traces): the true speed enters each arc 0.2 to 0.45 m/s
above the arc's limit (r 2.2 m: 1.72 to 1.92 m/s against 1.48) and is down to the limit after
0.1 to 0.3 m (once 0.6 m); on the rest of the arc it is at the limit. The profile reaches the
arc's speed at the arc start in the command, evaluated 0.10 s ahead (`speed_latency_s`), but the
drive follows 0.14 s later (dead time 0.10 + lag 0.04 s) and the command is held for one control
period. To keep the true speed inside the limit, the profile must finish braking for a curve
earlier by the drive's response time plus one control period less the speed latency, about
0.1 to 0.15 s, 0.2 to 0.3 m before the arc at 2.0 m/s. In the model, evaluating the profile 0.20
to 0.25 s ahead brings the entry speeds to the limit (1.42 to 1.53 m/s on r 2.2 m), but that
value also moves every stop; a separate curve lead in the profile would not. The true lateral
acceleration still peaks at 1.1 to 1.5 m/s^2 at the arc entries: pure pursuit overshoots the
lane's curvature step (no transition curve), whatever the speed. Not changed here.

Robustness map (`SimSpeed.DISABLED_TrackingSweep`; worst deviation max / 95 % in cm; latency
`latency_s` down, look-ahead cap across, `lookahead_time_s` 0.8; the look-ahead time itself has
no effect at speed):

| Plant | latency | cap 0.5 | cap 0.6 | cap 0.7 | cap 0.8 | cap 1.0 |
|---|---|---|---|---|---|---|
| as measured | 0.05 | 33.9 / 28.6 | 18.6 / 14.7 | 11.1 / 9.4 | 8.4 / 6.6 | 9.5 / 7.8 |
| | 0.10 | 25.6 / 22.2 | **4.4 / 3.2** | 5.5 / 4.2 | 8.9 / 6.7 | 12.3 / 9.4 |
| | 0.15 | 22.9 / 20.1 | 6.1 / 5.4 | 8.5 / 7.3 | 10.9 / 9.8 | 16.5 / 14.5 |
| | 0.20 | 36.6 / 30.3 | 20.1 / 13.2 | 13.3 / 11.5 | 17.1 / 14.8 | 23.6 / 21.3 |
| dead times x0.6 | 0.10 | 3.3 / 2.7 | 4.8 / 4.3 | 7.0 / 6.2 | 9.9 / 9.1 | 15.6 / 13.6 |
| dead times x1.6 | 0.10 | 64.2 / 53.6 | 36.3 / 30.7 | 16.5 / 13.2 | 11.7 / 11.0 | 9.9 / 8.3 |
| | 0.15 | leaves the lane | 62.6 / 46.4 | 17.0 / 13.5 | 7.6 / 6.5 | 9.3 / 8.0 |
| steering lag 0.25 s | 0.10 | 27.2 / 20.2 | 25.8 / 14.5 | 20.6 / 14.4 | 19.4 / 15.3 | 18.4 / 13.9 |
| | 0.20 | 10.0 / 6.9 | 5.0 / 4.5 | 7.1 / 6.3 | 8.5 / 8.1 | 13.0 / 11.4 |
| speed lag 0.25 s | 0.10 | 17.5 / 11.4 | 5.0 / 3.3 | 5.5 / 4.5 | 9.0 / 6.9 | 10.5 / 9.3 |

The maps were run before the stop approach of S10 was set; with the final file
(`SimSpeed.DISABLED_PlantVariants`) the deviations are the same within 1 mm (95 % within 1 cm).
The edge: with the file's values the goal's limits hold for the measured plant (4.4 / 3.2 cm), a
steering rate limit of 1 rad/s (4.5 / 3.2), dead times x0.6 (4.8 / 4.2) and a speed lag of 0.25 s
(5.0 / 3.3); they do not hold for dead times x1.6 (36 / 30 cm) or a steering lag of 0.25 s
(26 / 14 cm; 5.0 / 4.5 cm with `latency_s` 0.20), nor for `latency_s` 0.05 or 0.20 with the
measured plant. Why: S4.

Obstacle stop from 2.0 m/s with the file's values, clearance in cm over the four periods and
costmap updates 0.05 / 0.2 s: measured plant 9.9-14.7; dead times x0.6 10.1-14.9; dead times x1.6
7.9-11.9; steering lag 0.25 s 9.2-12.6; speed lag 0.25 s 2.0-6.4. Not touched in any run. Without
the approach (hold only, margin 0.10 m): 6.1-7.6; 8.9-12.1; touches once (-0.7); 6.1-7.7; touches
(-24 to -29). Stop at the path end, along: 2.5 cm (speed lag 0.25 s: 10.7 cm, 39.9 cm without the
approach).
