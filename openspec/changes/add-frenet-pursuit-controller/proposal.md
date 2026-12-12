## Why

On the hall course the rover's position across the lane is known to 0.4 cm
(95 %), yet with Nav2's MPPI controller it drives 11 to 16 cm off the lane
centre (95 %, per drive, simulation, three lane goals) and cuts the junction
turns on the inside. The lane is 0.40 m wide, about 0.10 m free on each
side, so the controller is now the limit. MPPI re-solves from the measured
state every cycle and takes every offset as a new start, not as an error to
remove; it also has no latency compensation, and it is the heaviest node on
a Jetson that is short of CPU.

The user asked for the structure they built and drove in a car project:

1. local planner = Frenet planner + pure pursuit control;
2. pure pursuit with a speed-dependent look-ahead that compensates the
   system latency;
3. the Frenet planner always plans a trajectory with a 2 s to 8 s horizon;
4. the trajectory is updated every 5 cycles, not every cycle, so the vehicle
   has more chance to align itself to it.

These four points are requirements of this change.

## What Changes

- **New package `frenet_pursuit_controller`** (C++): a ROS-free library
  (reference line, Frenet conversions, speed profile, Frenet planner, pure
  pursuit, the hold and re-plan cycle, and a vehicle model for tests) and a
  thin `nav2_core::Controller` plugin
  `frenet_pursuit_controller::FrenetPursuitController` around it.
- **Reference line** from the Nav2 path in the path's own frame (the lane
  route comes in `course`): the route's 0.25 m chords are smoothed into an
  arc-length curve with heading and curvature that interpolates the route
  nodes, so a 13 to 18 degree kink per node does not reach the curvature.
- **Frenet planner** (Werling et al. 2010, low-speed form): lateral offset
  d(s) as a quintic to the lane centre, candidates for horizons 2 s to 8 s,
  cost jerk + time + end offset, curvature, lateral acceleration and
  collision checks; one speed profile along the lane (speed target, curve
  and speed limits, stop at the path end or before an obstacle).
- **Hold and re-plan**: the trajectory is held and re-planned every 5 control
  cycles, at once on a new path, a speed limit change, a tracking error
  beyond limits or a collision on it; the re-plan starts from the held
  trajectory's state while the tracking error is small.
- **Pure pursuit** (Coulter 1992) on the held trajectory from the pose
  predicted one latency ahead, look-ahead distance proportional to speed.
- **Speeds for the real ESC**: a commanded speed is 0 or at least a minimum
  speed, never negative. A path that needs reversing is refused with a
  controller error (MPPI stays for free space and parking).
- **Outputs**: the held trajectory as `nav_msgs/Path` on
  `/optimal_trajectory` (the Control Center's ego view reads it) and the
  look-ahead point as a marker.
- **Tests**: unit tests and a closed-loop test with a kinematic bicycle whose
  speed and steering each have a dead time and a first-order lag, pose noise,
  a 3 cm localisation step, and the hall's lap and junction turns as the
  route server sends them.
- **Integration (phase B)**: `FollowLane` beside MPPI through an overlay
  parameter file, launch argument `lane_controller:=mppi|frenet` (default
  `mppi`, unchanged launch) passed through `robot_bringup` and
  `scripts/start_sim_session.sh --lane-controller`, a tight goal checker for
  lane goals, and launch-time copies of the trees that name the lane
  controller and the goal checkers.
- **Drive mapping (phase B)**: the simulator's drive (PX4 RoverManual) turns
  the angular command into a fixed steering angle whatever the speed, and
  drives every speed command from 0.05 to 0.5 m/s at about 0.305 m/s. The
  plugin gets an output that inverts the steering mapping, and its latency
  parameters come from steps measured against Gazebo's true pose.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: a lane controller beside MPPI.

## Impact

- Code: new package `src/frenet_pursuit_controller`. Its dependencies are
  all in the ROS install (nav2_core, nav2_costmap_2d, nav2_util, pluginlib,
  tf2 and messages); no workspace package.
- Phase B: `src/ackermann_nav2_bringup` (new
  `config/nav2_params_follow_lane.yaml`, launch argument and tree copies in
  `launch/nav2_bringup.launch.py`, `exec_depend` on the new package),
  `src/robot_bringup/launch/robot_bringup.launch.py` (the argument passed
  through) and `scripts/start_sim_session.sh` (`--lane-controller`). With
  the default `mppi` the stack launches exactly as before.
- Distros: built and tested on Jazzy (Nav2 1.3.11). The parts Humble lacks
  are guarded: `controller_exceptions.hpp` behind `__has_include` (Humble's
  `PlannerException` instead), `reset()` declared without `override`;
  `cancel()` is not overridden (Nav2's default: cancel at once). The plugin
  should therefore also build on Humble; not tried.
- Not part of this change: lateral end offsets other than the lane centre
  (passing inside the lane), reversing, the real rover.
