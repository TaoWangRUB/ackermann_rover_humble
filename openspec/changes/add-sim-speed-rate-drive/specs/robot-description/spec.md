## ADDED Requirements

### Requirement: The simulated steering moves like a hobby servo
Both steering joints of the simulated rover (`ackermann_rover.urdf`, PX4 SITL branch) SHALL move at
up to 5 rad/s and SHALL hold the wheel angle PX4 commands (`/model/ackermann/servo_0`) within
0.005 rad standing and in a steady turn, follow steps of 0.02 rad, and not oscillate.

#### Scenario: A turn at 1 m/s
- **WHEN** PX4 steers a 0.9 1/m turn at 1 m/s
- **THEN** both joints SHALL be within 0.005 rad of the command on average once it is held, and
  SHALL reach a new command within about 10 ms of the command itself

### Requirement: The simulated drive is a motor with limited torque, its wheels free to differ
Each of the four wheels of the simulated rover (`ackermann_rover.urdf`, PX4 SITL branch) SHALL be
driven by a torque that falls linearly with the wheel's speed, from the stall torque at standstill
to zero at the commanded speed (throttle x the wheel range), capped at the stall torque, each wheel
on its own line. A throttle step SHALL ramp the speed at what that torque allows, the settled speed
SHALL be the throttle times the full-throttle speed (3.85 m/s with `start_px4_sitl.sh
--fast-wheels`, which `RO_MAX_THR_SPEED` and RoverManual's simulator calibration follow), and in a
turn each wheel SHALL take the speed its path needs. The numbers are estimates (design D8).

#### Scenario: Throttle steps on a straight
- **WHEN** PX4's throttle steps between the speeds 0, 0.3, 1.0 and 2.0 m/s and back to 0 with its
  feedback off and a zero yaw-rate command
- **THEN** the heading SHALL change by less than 0.3 deg per step, the wheels SHALL roll at the
  body's speed, and the rover SHALL stay upright

#### Scenario: Steady turns
- **WHEN** PX4 steers with its feed-forward only at 1 and 2 m/s, lateral acceleration up to 1 m/s^2
- **THEN** the curvature SHALL be at least 90 % of the commanded one, left and right turns within
  3 points of each other

#### Scenario: Throttle scale and standing
- **WHEN** a throttle is held
- **THEN** the speed SHALL settle at throttle x 3.85 m/s within 1 %, and at throttle 0 (armed or
  disarmed) the rover SHALL stand still
