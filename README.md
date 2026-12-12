# Ackermann Rover (ROS 2 Jazzy)

An Ackermann-steered rover that maps, localizes and drives itself. One workspace holds the
whole stack: the same code runs in the Gazebo simulator with PX4 SITL and on the rover's Jetson
with a PX4 flight controller.

| Layer | What is used |
|---|---|
| Middleware and simulator | ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04; one Docker image for x86_64 and Jetson (aarch64) |
| Vehicle control | PX4 (a Cube Black on the rover, SITL in the simulator) through `px4_bringup`: rover drive modes and odometry bridges over Micro XRCE-DDS |
| Odometry | cuVSLAM, VINS-Fusion or the T265's own tracking, chosen at launch |
| Mapping and localization | RTAB-Map with the D435i depth camera; a course localizer on the lane course |
| Navigation | Nav2 with a Frenet lane controller (`frenet_pursuit_controller`): lane keeping, stops for obstacles, passing through the oncoming lane |
| Verification | `driving_scenarios`: scripted drives in the simulator, each judged against stated limits |
| Operation | `rover_monitor` and the Control Center: health, telemetry, a web dashboard, commands |

Where to start:

- [Docker image](#docker-image-usage): build and enter the development container.
- [Driving scenarios](#driving-scenarios-simulator-verification): run the simulator and its scenario suite.
- [System monitor and Control Center](#system-monitor--control-center): bring up the rover's hardware session and the base station.
- [PX4 bridge](#px4-bridge-px4_bringup): the drive modes and the odometry bridges.
- [Architecture](#architecture-blueprints): node graph, interfaces and design documents.

## Docker Image Usage

This repo includes a Dockerfile and compose stack under `docker/` for a ROS 2 + Gazebo (gz) dev image. Defaults target ROS 2 Jazzy with Gazebo Harmonic on Ubuntu 24.04. The same `docker/docker-compose.yml` works on both x86_64 and Jetson (aarch64) — architecture is detected automatically.

### Prerequisites (one-time host setup)

Add these exports to `~/.bashrc` so docker-compose always picks up the correct values:

```bash
export ARCH=$(uname -m)
export USERNAME=$(id -un)
export USER_UID=$(id -u)
export USER_GID=$(id -g)
```

Then reload: `source ~/.bashrc`

> In each new terminal, run `source ~/.bashrc` (or open a fresh terminal) before running docker-compose commands.

### Configuration

Edit `.env` at the project root to change ROS / Gazebo / Ubuntu versions. For example, for ROS Iron on Ubuntu 22.04: set `UBUNTU_VERSION=22.04`, `ROS_UBUNTU_CODENAME=jammy`, `ROS_DISTRO=iron`, `GZ_DISTRO=fortress`.

### Build

```bash
docker-compose -f docker/docker-compose.yml build ackermann_slam
```

> The Dockerfile is tuned for ROS 2 Jazzy on Ubuntu 24.04 (Noble). Other distros may require additional tweaks and are not guaranteed to work out of the box.

### Run

Allow X11 forwarding (once per host session):

```bash
xhost +local:
```

Keep the container running in the background and exec in:

```bash
docker-compose -f docker/docker-compose.yml up -d ackermann_slam
docker-compose -f docker/docker-compose.yml exec ackermann_slam bash
```

Or run interactively (removed on exit):

```bash
docker-compose -f docker/docker-compose.yml run --rm ackermann_slam
```

Stop and clean up:

```bash
docker-compose -f docker/docker-compose.yml down
```

Inside the container the workspace is mounted at `/workspace`. The container runs as your host user (not root), so all files created inside are owned by you on the host.

## Troubleshooting: RViz Crash / TF Time Jump

If RViz repeatedly resets with `Detected jump back in time` or crashes during bringup, the most common cause is multiple simulation stacks running at once (multiple `/clock` publishers).

### Symptoms

- RViz logs: `Detected jump back in time. Resetting RViz.`
- TF logs: `Detected jump back in time. Clearing TF buffer.`
- RViz may exit with `exit code -11`

### Root Cause

When more than one `ros2 launch robot_bringup ...` (or `gz sim`) process is active, simulation time can jump backward between publishers. RViz/TF consumers then continuously reset.

### Fix

1. Stop all running launch and simulator processes (on the host, from the repository root):

```bash
./scripts/stop_all.sh
```

2. Verify no stale processes remain:

```bash
pgrep -af "ros2 launch robot_bringup|rviz2|gz sim"
```

3. Start one clean bringup instance only:

```bash
ros2 launch robot_bringup robot_bringup.launch.py \
	enable_d435i:=false \
	enable_t265:=false \
	enable_cubepilot:=true \
	rtabmap:=false nav2:=false
```

### Prevention

- Always stop previous bringup runs (`Ctrl+C`) before starting a new one.
- Avoid launching the same stack from multiple terminals at the same time.
- If debugging, run `rviz:=false` first, confirm stability, then launch RViz in a separate step.

## Stopping All ROS 2 Nodes

To stop every ROS 2 node, Gazebo and PX4 process inside the Docker container, run on the host:

```bash
./scripts/stop_all.sh                    # the container's processes
./scripts/stop_all.sh --session jetson   # and the tmux session of that name
```

The script stops the ROS 2 daemon and then every process started from the ROS installation,
the Micro XRCE-DDS agent and the workspace. It does not use `pkill -f`: the container shares the
host's process list, so a pattern match would also hit the command that runs it.

Run it before starting a new session to avoid stale processes or `/clock` conflicts. A simulator
session started with `start_sim_session.sh` has its own `stop_sim_session.sh`.

## PX4 Bridge (`px4_bringup`)

The `px4_bringup` package connects the ROS 2 navigation stack to the PX4 autopilot over Micro XRCE-DDS, in C++. Five drive mode nodes use the [`px4_ros2_interface_lib`](https://github.com/Auterion/px4-ros2-interface-lib) (a git submodule), and two nodes bridge odometry:

- **`px4_vision_odom_node`** — converts `nav_msgs/Odometry` (ENU/FLU) to `VehicleOdometry` (NED/FRD) and publishes to `/fmu/in/vehicle_visual_odometry`. The `odom_topic` argument selects the input odometry source.
- **`px4_vehicle_odometry_node`** — subscribes to `/fmu/out/vehicle_odometry` (PX4 EKF2 output, NED/FRD) and converts to ENU/FLU for ROS 2, publishing on `/px4_vehicle_odom` and `/px4_vehicle_odom_base` for comparison with the stack's own odometry.

Both nodes are launched together by `--vo-bridge`.

### Modes

| Executable                  | PX4 mode (as registered)   | `/cmd_vel` mapping                                       | What PX4 controls                                   |
| --------------------------- | -------------------------- | -------------------------------------------------------- | --------------------------------------------------- |
| `rover_manual_mode`         | RoverManual                | `linear.x` → throttle, `angular.z` → steering            | Nothing (open loop); the mode the rover boots into  |
| `rover_speed_steering_mode` | Rover Speed Steering       | `linear.x` → speed, `angular.z` → normalized steering    | Speed                                               |
| `rover_speed_rate_mode`     | Rover Speed Rate           | `linear.x` → speed, `angular.z` → yaw rate               | Speed and yaw rate; the simulator session's default |
| `rover_speed_attitude_mode` | Rover Speed Attitude       | `linear.x` → speed, `angular.z` integrated → yaw heading | Speed and heading                                   |
| `offboard_trajectory_mode`  | Offboard Trajectory        | TF2 body→odom (ENU→NED) velocity                         | Generic offboard velocity control                   |

### Launch

```bash
# The four rover mode nodes (default: mode_type:=all)
ros2 launch px4_bringup px4_bringup.launch.py

# One mode, or a comma-separated subset (speed_steering, speed_attitude, speed_rate, manual)
ros2 launch px4_bringup px4_bringup.launch.py mode_type:=speed_rate
ros2 launch px4_bringup px4_bringup.launch.py mode_type:=manual,speed_rate

# VO bridge only (no mode node)
ros2 launch px4_bringup px4_bringup.launch.py enable_mode_node:=false enable_vo_bridge:=true

# Mode + VO bridge
ros2 launch px4_bringup px4_bringup.launch.py mode_type:=speed_steering enable_vo_bridge:=true

# From host via helper script:
./scripts/start_px4_bringup_vo.sh --bridge --mode-type speed_steering
./scripts/start_px4_bringup_vo.sh --vo-bridge
./scripts/start_px4_bringup_vo.sh --bridge --vo-bridge
```

### Odometry Bridge

`px4_vision_odom_node` converts `nav_msgs/Odometry` (ENU/FLU) to PX4 `VehicleOdometry` (NED/FRD). `px4_vehicle_odometry_node` does the inverse — PX4 EKF2 output back to ROS 2 frames for diagnostics. See [Architecture Overview](docs/architecture/overview.md) for the full coordinate conversion reference.

### PX4 Shell And Parameter Workflow

The default hardware workflow for `px4_cmd.sh` and `upload_params.sh` now uses a host-side MAVProxy bridge on USB and talks to PX4 over `udpin:127.0.0.1:14550`. This avoids reopening the flaky USB CDC endpoint from Python on every command.

Run the bridge once, from the repository root, and reuse it for later commands:

```bash
./scripts/start_px4_mavproxy_bridge.sh
```

If PX4 is in the dead USB state, reconnect the Cube Black USB cable once while MAVProxy is already running. After that, reuse the same bridge for repeated commands and uploads:

```bash
./scripts/px4_cmd.sh 'ver all' 20
./scripts/upload_params.sh --reversible-drive
./scripts/upload_params.sh --verify-only --reversible-drive
./scripts/start_px4_mavproxy_bridge.sh --status
./scripts/start_px4_mavproxy_bridge.sh --stop
```

To bypass the bridge for a single run and go back to direct USB:

```bash
PX4_USE_MAVPROXY=0 ./scripts/px4_cmd.sh 'ver all' 20
./scripts/upload_params.sh --direct-usb --reversible-drive
```

See [PX4 Overview](docs/architecture/px4_overview.md) for the rationale and operator notes.

## System Monitor & Control Center

Real-time health monitoring and remote command interface for the rover. The `rover_monitor` ROS 2 package runs on the Jetson, aggregating camera/PX4/platform metrics. The Control Center runs on a host machine providing a web dashboard, InfluxDB storage, and bidirectional MQTT command gateway.

See [System Monitor Architecture](docs/architecture/system_monitor.md) and [Control Center Architecture](docs/architecture/control_center.md) for full details.

### Quick Start — Jetson (rover)

```bash
# Build rover_monitor (first time or after changes)
./scripts/start_ros2_nodes.sh --build-only=rover_monitor

# Launch everything: XRCE agent + cameras + SLAM + PX4 + monitor
# (Docker container is auto-started if not already running)
./scripts/start_jetson_session.sh --depth-camera=d435i --cuvslam-odom --with-telemetry

# With VINS-Fusion odometry instead of cuVSLAM:
./scripts/start_jetson_session.sh --depth-camera=d435i --vins-odom --with-telemetry

# With T265 tracking camera (no VIO):
./scripts/start_jetson_session.sh --depth-camera=d435i --t265 --with-telemetry

# With T265 as odometry source (T265 internal VIO):
./scripts/start_jetson_session.sh --depth-camera=d435i --t265-odom --with-telemetry

# With Nav2:
./scripts/start_jetson_session.sh --depth-camera=d435i --cuvslam-odom --nav2 --with-telemetry
```

### Hardware Bringup Shortcuts

```bash
# D435i + cuVSLAM odometry + RTAB-Map
./scripts/start_ros2_nodes.sh --hw --depth-camera=d435i --cuvslam-odom --rtabmap

# D435i + VINS-Fusion odometry + RTAB-Map
./scripts/start_ros2_nodes.sh --hw --depth-camera=d435i --vins-odom --rtabmap

# D435i + T265 tracking + RTAB-Map (T265 internal VIO)
./scripts/start_ros2_nodes.sh --hw --depth-camera=d435i --t265 --rtabmap

# T265 as the odometry source (no external VIO)
./scripts/start_ros2_nodes.sh --hw --depth-camera=d435i --t265-odom --rtabmap

# cuVSLAM odometry only (T265 fisheye, no depth camera)
./scripts/start_ros2_nodes.sh --hw --cuvslam-odom

# VINS-Fusion odometry only (T265 fisheye, no depth camera)
./scripts/start_ros2_nodes.sh --hw --vins-odom

# Probe the live VIO / RTAB-Map pipeline from the host
HZ_WINDOW=5 ECHO_TIMEOUT=3 ./scripts/debug_vio.sh
```

**Odometry source priority:** cuVSLAM > VINS-Fusion > T265 > RGB-D VO > ICP.
Both `--cuvslam-odom` and `--vins-odom` automatically enable the T265 fisheye
streams (required for stereo VIO). When no VIO flag is given, RTAB-Map uses its
built-in RGB-D visual odometry.

With `--t265-odom`, RTAB-Map and Nav2 use `/t265/odom_base`, while
`rgbd_odometry` stays independent on `/vo_odom` for debugging and comparison.
The relayed T265 base odometry publishes in the standard `odom ->
ackermann/base_link` frame chain.

### Quick Start — Host (base station)

```bash
# Launch Control Center stack (Mosquitto + InfluxDB + dashboard)
./scripts/start_host_session.sh

# Run e2e verification tests
./scripts/test_control_center.sh
```

- Dashboard: `http://localhost:8080`
- InfluxDB: `http://localhost:8086` (rover / rover-password)

### x86 Development (no hardware)

```bash
# Auto-detect mode (uses real cameras if connected, mocks otherwise):
./scripts/start_system_monitor_session.sh --with-telemetry

# Force mock mode with localhost broker:
./scripts/start_system_monitor_session.sh --mock --with-telemetry
```

### Stop

```bash
# Jetson:
./scripts/stop_all.sh --session=jetson

# Host:
docker compose -f control_center/docker-compose.yaml down
tmux kill-session -t host
```

> **Note:** Edit `src/rover_monitor/config/publisher.yaml` to set `broker_host` to the host machine IP before deploying to Jetson.

## Driving Scenarios (Simulator Verification)

The `driving_scenarios` package drives the simulated rover through scripted situations on the
hall course and checks each drive against stated limits, measured on Gazebo's true pose of the
rover. The real stack stays in the loop: Gazebo, PX4 SITL, Nav2 with the lane controller,
RTAB-Map and the course localizer. The runner only sends and cancels goals, gives the localizer
a start position, arms and disarms PX4, and adds, moves or removes boxes. It refuses to run
without Gazebo's pose feed, so it never drives a real rover.

The hall course is a small model road, about 1:9 of a real one: a loop with one 0.40 m lane in
each direction and two half circles, a cross road with junctions J1 and J2, and parking bays.
Other road users (cars, walkers) are boxes, and their speeds are divided by 9 as well (the
rover's 2.0 m/s stands for about 65 km/h).

### Running

On the host, with the dev container running and the workspace built in it (see Docker Image
Usage above):

```bash
# One scenario. With no session running, it starts a simulator session that fits the
# scenario (speed profile, lane borrowing, start place) and leaves it running afterwards.
./scripts/run_scenario.sh lane_keep_lap

# A running session that does not fit the scenario is left alone (nothing runs);
# --fresh restarts it with the options the scenario needs.
./scripts/run_scenario.sh pass_box_on_arc --fresh

# Every scenario, in name order, restarting the session where needed; one summary line
# per scenario, and the session is stopped at the end.
./scripts/run_scenario.sh --all --fresh --stop-after

# A session by hand (hall course, headless, ROS domain 78), and stopping it.
./scripts/start_sim_session.sh
./scripts/stop_sim_session.sh
```

Each run writes `result.json` (every verdict with its measured value and limit, the stack's
parameters, the git commit) and `samples.csv` (the true pose at 20 Hz of sim time) to
`${XDG_RUNTIME_DIR:-/tmp}/sim_session_78/scenarios/<name>_<date>_<time>/`. A run ends as PASS
(exit code 0), FAIL (1), ABORTED (2: the runner stopped the rover, for example on a tilt above
15 deg or an act's time-out) or NOT RUN (3: it could not start); the script exits with the
worst. Whatever happens, the runner cancels the goal, disarms PX4 and removes its boxes.

- **Drive mode.** The simulator session drives in PX4's speed and rate mode (Rover Speed Rate:
  the stack sends a speed and a yaw rate, PX4 closes both loops) unless it is started with
  `--drive-mode manual` (RoverManual, the open-loop mode the real rover boots into). The drive
  mode is not part of a scenario's fit: a run uses the session's mode, and every result names it
  (`drive_mode` in `result.json`). For a RoverManual run, start the session yourself with
  `--drive-mode manual` and the options the scenario needs; sessions that `run_scenario.sh`
  starts or restarts use the default.
- **Speed profile.** Each scenario says which speeds its limits are for: `rover` (the real
  rover's 0.30 m/s; the six first scenarios, kept as a regression set) or `sim` (the simulator's
  profile, lanes at up to 2.0 m/s). `run_scenario.sh` starts the session with the profile the
  scenario names (`--rover-speed` for `rover`).
- **Lane borrowing** (passing a blocked lane through the oncoming lane) is off in a session
  unless started with `--lane-borrow`; the scenarios that need it say so, and `run_scenario.sh`
  starts their session with it.

### The scenarios

Most scenarios also check, from start to end: the goal is reached within 0.10 m along and
0.089 m across its target and 20 deg in heading; the rover never drives more than 0.02 m
backwards; its course position stays confirmed; roll and pitch stay within 5 deg. The table
gives the limits particular to each. Distances to the lane centre are taken at the rear axle
centre (`base_link`); "clearance" is the gap between the rover's body outline and a box;
"corners" are the corners of that outline, measured across the lane centre (0.19 m is the inner
face of the lane's line). The header of each file in
[`src/driving_scenarios/scenarios/`](src/driving_scenarios/scenarios/) says where every limit
comes from. Several are modelled on public test catalogues (CARLA leaderboard scenarios, Euro
NCAP, ISO 23374-1); the files are not those tests.

| scenario | situation | what must happen |
|---|---|---|
| **Lane keeping and goals** (`rover` profile) | | |
| `lane_keep_lap` | One lap of the loop on its outer lane: start, bays, back to the start. | Within 0.089 m of the lane centre all the time and within 0.05 m for 95 % of the lap; both goals reached. |
| `drive_and_stop` | Drive to the stop line of junction J2 (left turn at J1), wait 3 s, go on to the bays. | Stops before the line; moves less than 0.01 m while waiting; lane centre as in `lane_keep_lap`. |
| **Refusals and cancel** (`rover` profile) | | |
| `goal_refused_unconfirmed` | The localizer gets a start position 40 deg off, so the course position stays unconfirmed; then a lane goal is sent. | The goal is refused within 2 s (error code 91, "course position unconfirmed") and the rover moves less than 0.01 m; the right start position confirms it again. |
| `stop_on_cancel` | Drive towards the bays; after 2 m the operator cancels the goal. | Goal cancelled; stands within v²/(2·d) + v·0.34 s (v: speed at the cancel; d: the velocity smoother's deceleration, read at run time). |
| **Stopping for obstacles** | | |
| `stop_for_box` (`rover`) | A 0.20 x 0.20 x 0.30 m box on the outer lane inside junction J1; taken away after the rover has stood 3 s. | Stops with at least 0.05 m clearance and at most 0.27 m; creeps no more than 0.05 m towards the box; then reaches its goal. |
| `stop_for_box_abort` (`rover`) | The same box stays. | At least 0.05 m clearance through all of Nav2's retries, no more than 0.05 m past its first stop; Nav2 gives the goal up (error code 105, no progress); back-ups of up to 0.40 m allowed. |
| `box_appears_after_curve` | The rover comes round the east half circle at curve speed (1.48 m/s); a box appears 1.8 m ahead, inside junction J2. | Stops in its lane (corners within 0.19 m) with 0.05 to 0.25 m clearance; drives on once the box is taken away. |
| `low_object_in_lane` | A light box only 0.08 m high on the bottom straight, where the rover drives at 2.0 m/s. | At least 0.05 m clearance; stays upright (5 deg) and reaches its goal. |
| **Passing with lane borrowing** (lane borrowing on) | | |
| `pass_box_on_arc` | A box on the outer lane at the top of the east half circle. | Passes through the oncoming lane only as far as needed (corners at most 0.54 m left of the lane centre), at least 0.05 m clearance, back in its lane (0.19 m) for the path's last metre. |
| `pass_box_on_straight` | Through the cross road and left at J2; a box on the top straight. | Passes and stays on the road (corners at most 0.59 m), at least 0.05 m clearance, back in its lane for the last metre. |
| `pass_box_on_right_curve` | Right at J2 onto the inner lane; a box on it in the east half circle (a right curve). | As `pass_box_on_straight`, passing through the outer lane. |
| `pass_box_at_lane_edge` | A box half over the edge line (its centre 0.15 m right of the lane centre). | Moves out only as far as this box needs (corners at most 0.39 m), at least 0.05 m clearance, back in its lane for the last metre. |
| `both_lanes_blocked_then_clear` | Boxes side by side on both lanes of the top straight; the oncoming one is taken away after the rover has stood 5 s. | Waits in its own lane where a pass can still start (clearance at most 0.95 m), then passes from standstill without reversing (corners at most 0.59 m) and is back in its lane for the last metre. |
| `oncoming_box_during_pass` | As `pass_box_on_arc`, plus a car (a box) coming in the oncoming lane at 0.5 m/s, timed to meet the rover during the pass. | At least 0.05 m clearance to both boxes; pass limits as `pass_box_on_arc`. |
| **No-pass rules** (lane borrowing on) | | |
| `no_pass_in_junction` | The `stop_for_box` box inside junction J1's zone, the goal beyond the junction. | No pass (corners within 0.19 m); stops with 0.05 to 0.25 m clearance; drives on once the box is taken away after 3 s. |
| `no_pass_near_goal` | A box at the top of the east half circle, the goal 0.60 m beyond it (a pass would end in the path's last metre). | As `no_pass_in_junction`. |
| `both_lanes_blocked` | Boxes side by side on both lanes at the top of the east half circle; taken away after the rover has stood 3 s. | Never leaves its lane (corners within 0.19 m); waits about 0.9 m before the boxes (clearance at most 0.95 m, at least 0.05 m); then reaches its goal. |
| **Moving road users** (lane borrowing off) | | |
| `follow_slow_box` | A car 2 m ahead at 0.5 m/s, round the east half circle and through J2; it parks in bay P1. | Stays behind it in its lane (corners within 0.19 m), at least 0.05 m clearance, stop and go allowed; then drives past it to the bays. |
| `box_ahead_brakes` | A car ahead at 1.5 m/s brakes at 3.0 m/s² and stands after J2, while the rover closes at 2.0 m/s. | Stops behind it in its lane with 0.05 to 0.25 m clearance; drives on once the car is taken away. |
| `crossing_box_nearside` | A walker (0.10 x 0.10 x 0.30 m) crosses from the bays' side at 0.15 m/s, entering the rover's path when the rover is 2 m away at 2.0 m/s. | Stops for it in its lane (corners within 0.19 m) with at least 0.05 m clearance; then reaches its goal. |
| `crossing_box_behind_parked` | As `crossing_box_nearside`, but the walker steps out from behind a van parked in bay P1. | As `crossing_box_nearside`. |
| **Parking** | | |
| `park_nose_in` | A goal in perpendicular bay A2, nose in. | Stands in the bay: within 0.123 m along, 0.103 m across, 28 deg; no reversing. |
| `park_parallel` | A goal in parallel bay P1. | Stands in the bay: within 0.17 m along, 0.073 m across, 19 deg (reversing allowed). |

Measured results are kept with the design documents, not here:
[`openspec/changes/add-driving-scenarios/`](openspec/changes/add-driving-scenarios/design.md)
(section "Simulator results") and, for lane borrowing,
[`openspec/changes/add-lane-borrow-pass/`](openspec/changes/add-lane-borrow-pass/design.md).

To write a scenario (file format, actions, triggers, verdicts), see
[`src/driving_scenarios/README.md`](src/driving_scenarios/README.md).

## Architecture Blueprints

The full system architecture (Gazebo ↔ RTAB-Map interfaces, topic contracts, and node graph) lives in the `docs/architecture` directory:

- [Architecture Overview](docs/architecture/overview.md)
- [Node Graph](docs/architecture/node_graph.md)
- [Interfaces Reference](docs/architecture/interfaces.md)

These documents stay current with the `robot_bringup` launch composition, ros_gz bridge topics, and RTAB-Map + Nav2 integrations—start there when wiring new hardware or extending the stack.
