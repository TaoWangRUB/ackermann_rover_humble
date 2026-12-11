## ADDED Requirements

### Requirement: The simulated steering moves like a hobby servo
Both steering joints of the simulated rover (`ackermann_rover.urdf`, PX4 SITL branch) SHALL move at
up to 5 rad/s and SHALL hold the wheel angle PX4 commands (`/model/ackermann/servo_0`) within
0.005 rad standing and in a steady turn, follow steps of 0.02 rad, and not oscillate.

#### Scenario: A turn at 1 m/s
- **WHEN** PX4 steers a 0.9 1/m turn at 1 m/s
- **THEN** both joints SHALL be within 0.005 rad of the command on average once it is held, and
  SHALL reach a new command within about 10 ms of the command itself
