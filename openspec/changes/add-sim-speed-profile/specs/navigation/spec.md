## ADDED Requirements

### Requirement: Simulator speed profile
The simulator session SHALL drive lane goals and laps with a speed profile of its own: up to
2.0 m/s, at least 0.30 m/s while moving, at most 3.0 m/s^2 speeding up and braking and 1.0 m/s^2
across. The profile SHALL come from one parameter file loaded last for the controller server and
the velocity smoother, so that it wins over the other files and the launch's drive limits; the
reverse limit SHALL stay. The velocity smoother SHALL pass the profile's speed changes without
reshaping them. `scripts/start_sim_session.sh` SHALL use the profile by default and print it, and
SHALL keep the rover's values with `--rover-speed`.

#### Scenario: Session with the profile
- **WHEN** a simulator session starts without `--rover-speed`
- **THEN** the controller server SHALL get FollowLane 2.0 / 0.30 m/s, 3.0 / 3.0 m/s^2 and
  1.0 m/s^2 across, and the velocity smoother a forward limit of 2.0 m/s with the reverse limit
  of 0.3 m/s

#### Scenario: Session with the rover's values
- **WHEN** a simulator session starts with `--rover-speed`
- **THEN** no simulator-only file or option SHALL be given to Nav2, PX4 SITL or px4_bringup

### Requirement: Simulated drive calibration
With the simulator's speed profile, the simulated drive SHALL settle at 3.85 m/s at full throttle
(`start_px4_sitl.sh --fast-wheels`, custom model only), and RoverManual SHALL be given that
full-throttle speed and matching throttle limits from a calibration file, so that the commanded
speed is the one the drive settles at from 0.30 to 3.85 m/s, slower commands above the dead band drive
0.30 m/s, and reversing stays at 0.30 m/s. SITL wheel parameters SHALL be set on every start.

#### Scenario: Commanded speed is driven
- **WHEN** RoverManual gets 2.0 m/s with the simulator's calibration
- **THEN** the throttle SHALL be 2.0 / 3.85 and the simulated wheels SHALL settle at 2.0 m/s

#### Scenario: Start without the option
- **WHEN** PX4 SITL starts without `--fast-wheels` after a start with it
- **THEN** the wheel range SHALL be the airframe's again (full throttle 1.155 m/s)

### Requirement: Rover values unchanged without a speed profile
The launch files SHALL load the simulator's speed profile and drive calibration only when their
arguments name them (`speed_params`, `nav2_speed_params`, `drive_calibration`, all empty by
default). With the arguments empty every node SHALL get the parameters it had before, and the
rover's boot units SHALL give none of them. Tests SHALL prove both.

#### Scenario: Rover launch
- **WHEN** Nav2 and px4_bringup start as the rover's boot units start them
- **THEN** FollowLane SHALL keep 0.30 / 0.30 m/s and 0.5 / 0.5 m/s^2, the velocity smoother
  [0.5, 0, 2.0] and +-2.5 m/s^2, and RoverManual 2.0 m/s full throttle, 0.25 / 0.4 / 0.3
  throttle limits and a 0.05 m/s dead band

#### Scenario: Missing profile file
- **WHEN** `speed_params` names a file that does not exist
- **THEN** the launch SHALL fail with an error naming the argument

### Requirement: Control period on the node clock
The lane controller SHALL take its control period from the time between its calls on the node
clock (sim time in a simulation), starting at 1 / controller frequency, because the controller
server paces its loop on wall time. A gap longer than 1 s or a clock running backwards SHALL
start the estimate over, and a standing clock SHALL not change it.

#### Scenario: Simulation slower than real time
- **WHEN** the controller server calls the plugin at 10 Hz wall time in a simulation at a
  real-time factor of 0.25
- **THEN** the controller SHALL use a control period of 0.025 s

#### Scenario: Pause between goals
- **WHEN** no goal runs for 5 s and the next goal starts
- **THEN** the estimate SHALL stay at its value from before the pause

### Requirement: Obstacle stop held
The lane controller SHALL keep its speed command at zero once it has commanded the stop for an
obstacle, while the held plan still stops for an obstacle and its stop point lies less than
`obstacle_restart_distance_m` beyond the stop point of the moment it stopped. It SHALL drive
again when a plan finds the way free or when the stop point has moved on by at least that
distance.

#### Scenario: Stop from 2.0 m/s at a short control period
- **WHEN** the rover brakes from 2.0 m/s for an obstacle at a control period of 0.025 s and comes
  to rest a few millimetres past the stop point
- **THEN** the controller SHALL keep commanding zero and SHALL NOT creep on at the minimum speed

#### Scenario: Obstacle removed
- **WHEN** the rover stands before an obstacle and a later plan finds the lane free
- **THEN** the controller SHALL drive on

### Requirement: Lateral moves and stops at the simulator's speed
The lane planner SHALL be able to limit a candidate's lateral move to the length it has at a set
speed (`lateral_length_speed_mps`), the speed profile SHALL be able to drive a set distance
before every stop at the minimum speed (`stop_approach_m`), and the speed command SHALL be able
to hold over the measured control period (`speed_hold_periods`). All three SHALL default to the
behaviour before this change; the simulator's speed file SHALL set them (0.30 m/s, 0.5 m, 1.0)
and the rover's files SHALL NOT.

#### Scenario: Rover files
- **WHEN** the controller server is started with the rover's parameter files only
- **THEN** every lane drive SHALL give the same commands as before this change

#### Scenario: Simulator speed file
- **WHEN** a lane drive runs at 2.0 m/s with the simulator's speed file
- **THEN** a lateral move SHALL take 0.6 to 2.4 m as at 0.30 m/s, and every stop SHALL be
  commanded from 0.30 m/s

