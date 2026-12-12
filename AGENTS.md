# AGENTS.md

This repository supports autonomous feature implementation and validation
for a navigation stack consisting of:

RTAB-Map + Gazebo + Nav2 + PX4 (PX4 SITL in the simulator) + ros2_control (only in a simulation without PX4 SITL)

The agent MUST execute the following workflow before declaring a task complete.
The working rules (when to ask, what counts as proof) are in [CLAUDE.md](CLAUDE.md).
The short procedure for proving one change (which proof fits, session, health check,
scenarios, evidence, clean-up) is in
[.claude/skills/verify-rover/SKILL.md](.claude/skills/verify-rover/SKILL.md).

---

# 0. Prepare Docker env

Manage the container through `scripts/lib/dc.sh`. It loads `.env` and `.env.local`,
sets `ARCH`, `USERNAME`, `USER_UID` and `USER_GID`, and picks `docker compose` or
`docker-compose`. Its `dcomp` runs compose on `docker/docker-compose.yml`:

    source scripts/lib/dc.sh

Run compose from the main checkout only. From a git worktree's copy of the scripts,
`dcomp up` asks for the same container with another `/workspace` mount and recreates
it, which ends every session running in it.

1. Check whether the development container (service `ackermann_slam`) is already running:
   - `dcomp ps`
   - Open a shell in it with `./scripts/start_docker.sh` (it starts the container first if it is not running).

2. If the container is not running, verify whether the image exists:
   - `docker images | grep ackermann_rover`
   - Inspect configuration in `.env` (at project root — adjust ROS/Gazebo/Ubuntu versions if needed) and the per-machine `.env.local`.

3. Build or rebuild the image (captures Dockerfile failures early):
   - `dcomp build ackermann_slam`
   - If this fails, fix `docker/Dockerfile`, supporting scripts, or dependencies, then rebuild until it succeeds.

4. Start the environment:
   - `dcomp up -d ackermann_slam` (for simulator work `ROS_DDS_MODE=local dcomp up -d ackermann_slam` is enough and does not need Tailscale)
   - Follow with `dcomp logs -f ackermann_slam` to ensure entrypoint completes without errors.

5. Debugging tips if compose fails:
   - `dcomp config` (verify resolved configuration).
   - `dcomp ps -a` (check exit codes).
   - `dcomp logs ackermann_slam` (inspect stack traces).
   - If necessary, tear down stale resources: `dcomp down --remove-orphans`. This removes the container and every session running in it.

6. Build and tests (sections 1 and 2) run in the container shell. Simulator sessions and scenario runs (sections 3 to 9) start from the host.

7. Check that the NVIDIA driver is loaded correctly: the simulation log of a simulator session (`sim.log`, section 3) shows no NVIDIA driver error or warning.

Stop what you started before starting it again. `./scripts/stop_sim_session.sh --domain N`
stops one simulator session and nothing else. `./scripts/stop_all.sh` kills every ROS,
Gazebo and PX4 process in the container, other sessions included.

No build or startup errors are allowed. Fix issues immediately before moving on.

## 0.1 Jetson Hardware Session (from host)

The rover's Jetson runs the real-robot stack (cameras, SLAM, Nav2, PX4 bridge,
telemetry) inside its Docker container. These commands are run **on the host
laptop**, not inside any container. Ask the user before anything that arms or
moves the rover (CLAUDE.md).

The stack starts at boot from systemd (`./scripts/install_rover_service.sh --help`):
by default one unit per component, grouped by `rover-stack.target`; in tmux mode one
unit `rover-stack` that runs `scripts/start_jetson_session.sh`. Neither arms the rover.

**State and restart of the boot service** (units mode; tmux mode: `rover-stack` instead of `rover-stack.target`):
```bash
ssh -t jetson 'cd ~/workspace/ackermann_rover_humble && ./scripts/rover_units/status.sh'
ssh -t jetson 'sudo systemctl restart rover-stack.target'
```

**Start a session by hand** (T265 odom + Nav2 + telemetry, detached; options: `--help`).
Without `--no-activate` the session arms the rover, which is an ask-the-user-first action (CLAUDE.md):
```bash
ssh -t jetson 'cd ~/workspace/ackermann_rover_humble && ./scripts/start_jetson_session.sh --no-activate --no-attach --t265-odom --nav2 --with-telemetry'
```

**Stop / terminate a session started by hand**:
```bash
ssh -t jetson 'cd ~/workspace/ackermann_rover_humble && ./scripts/stop_all.sh --session=jetson'
```

After starting, allow 30–60 s for cameras, Nav2 lifecycle nodes, and XRCE-DDS
to become ready before sending goals or inspecting topics.

---

# 1. Build

> **Unless explicitly told otherwise, always build inside the Docker environment defined in `docker/`.** Do not run `colcon build` directly on the host.

In the container shell (`/workspace`):

    colcon build --symlink-install --packages-ignore-regex '^example_.*' --packages-ignore px4_ros2_py

On a workspace without `install/`, build up to `px4_ros2_cpp` first (it needs
`px4_msgs` at configure time), source it, then run the command above:

    colcon build --symlink-install --packages-ignore-regex '^example_.*' --packages-ignore px4_ros2_py --packages-up-to px4_ros2_cpp
    source install/setup.bash

Do not build into the main checkout's `install/` while a simulator session uses it (CLAUDE.md).

If build fails:
- Fix compilation errors
- Rebuild until success

No build errors allowed.

---

# 2. Unit Tests

Test every package you changed (not the whole workspace: that runs the submodules' tests too):

    ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= \
        colcon test --event-handlers console_direct+ --packages-select <packages>
    colcon test-result --verbose

The prefix keeps tests that start ROS nodes off ROS domain 0, which is the real rover's,
and off the network. The container's own environment would put them there. Tests that
set a domain of their own in CMake keep it.

Packages with tests: `ackermann_nav2_bringup`, `course_map`, `driving_scenarios`,
`frenet_pursuit_controller`, `px4_bringup`, `realsense_camera_bringup`, `robot_bringup`,
`rover_monitor`. `ackermann_control` and `safety` have none. The tests of scripts are in
`scripts/rover_units/tests/` and `scripts/tests/`; each file's header says how to run it.

All tests must pass.

If any fail:
- Diagnose
- Patch
- Re-run tests
- Repeat until green

---

# 3. Launch Full Simulation Stack

Start the simulator from the host, with the dev container running. One session runs at a time:

    ./scripts/sim_doctor.sh --preflight     # is the laptop free? (simulator_free must be PASS)
    ./scripts/start_sim_session.sh          # options: --help
    ./scripts/sim_doctor.sh                 # is the session healthy? exit code 0 only without a FAIL
    ./scripts/stop_sim_session.sh           # stops it; --domain N for another domain

`sim_doctor.sh` reads only. It checks the session's processes, who started it, the PX4
drive mode, Gazebo's real-time factor (at least 0.40: below it verdicts are not usable),
fresh data on the Control Center, the logs, and whether the build and the session are
older than the source.

It runs seven stages, each only when the one before carries data. Five start a part of the stack:
- MicroXRCE-DDS agent
- `robot_bringup.launch.py` with `enable_px4_sitl:=true`: Gazebo world, the course, RTAB-Map SLAM, Nav2 stack
- rover_monitor, with telemetry to the Control Center on this machine (the stack of `control_center/docker-compose.yaml` must already run: the stage waits for its page to show fresh data)
- PX4 SITL (`scripts/start_px4_sitl.sh`; not part of `robot_bringup.launch.py`)
- px4_bringup: the PX4 drive mode and the VO bridge

The last two wait for Nav2 to be active and for every node a drive needs.

The session runs on its own ROS domain (default 78) with localhost discovery and
no static peers, and Gazebo in its own partition. Run your own ROS checks in that
environment (`SESSION_ENV` in `scripts/start_sim_session.sh`);
`scripts/lib/session_wait.py` does such checks as one ROS node.

Do not launch `robot_bringup.launch.py`, publish, or send goals in a plain container
shell: the container is on ROS domain 0, the real rover's, and peers with it.

Ready when the script ends without `FAILED`. Its logs, the stage times
(`stages.txt`) and each passed check (`checks.log`, `OK ...` lines) are in
`${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/`. The script waits until:
- RTAB-Map publishes (`/info`)
- Nav2 is active (`bt_navigator` active; planner, controller, behavior server and the other Nav2 nodes in the ROS graph)
- PX4's vehicle status reaches ROS, the drive mode is announced (`/px4_modes/announce`) and odometry reaches PX4 (`/fmu/in/vehicle_visual_odometry`)
- every node a drive needs is in the ROS graph

Check also:
- /map is publishing from RTAB-Map
- TF tree is stable with `map → odom → ackermann/base_link` available (`odom → ackermann/base_link` from the simulated T265 odometry, `/t265/odom_base`; no EKF runs, there is no `/odometry/filtered`)
- /ackermann/odom and /joint_states are publishing

Fail if:
- Any node crashes
- Lifecycle node stuck inactive
- Missing TF transforms
- ERROR logs appear

When all above checks in this section pass:
- Stop the session with `./scripts/stop_sim_session.sh`.
- Confirm with `./scripts/sim_doctor.sh --preflight` (`simulator_free` PASS) that none of its processes is left.

---

# 4. SLAM Validation

## 4.1 Map Availability
Verify:
- /map topic publishes OccupancyGrid
- Map resolution matches config
- Map updates at RTAB-Map's detection rate (`rtabmap_detection_rate`, default 1.0 Hz)
- The robot moves: run a scenario (section 5). The session never arms PX4; the scenario runner arms it, drives through Nav2 and disarms. The drive mode takes `/cmd_vel` (TwistStamped); nothing listens on `/ackermann/cmd_vel`.

## 4.2 Localization Stability
Robot stationary for 10 seconds:
- Pose drift < 0.1 m
- Yaw drift < 3 degrees

If drift exceeds threshold:
- Treat as failure

---

# 5. Navigation Validation

Validate driving with the scenario suite (package `driving_scenarios`; see
`src/driving_scenarios/README.md`), from the host:

    ./scripts/run_scenario.sh NAME|FILE     # --all for every scenario; options: --help

It uses a running session that fits the scenario or starts one, drives the real
stack and judges the drive on Gazebo's true pose. Verdict per scenario: PASS (exit 0),
FAIL (1), ABORTED (2), NOT RUN (3). Results (`result.json`, `samples.csv`) are in
`${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/scenarios/`.

- Validate driving changes in PX4's speed and rate mode (`start_sim_session.sh --drive-mode speed_rate`, the default).
- Name the drive mode (`result.json` `drive_mode`) and the speed profile (`SPEED_PROFILE` in the session's `session.env`) with every result.

## 5.1 Global Planning Test

Send goal 5 meters away, in the session's environment (section 3):

    ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose ...

Read the goal's final status: `error_code: 0` is printed for an aborted goal too.

Validation criteria:
- Global plan generated
- No planner timeout
- Planning time < 2 seconds

Fail if:
- Planner retries > 3
- Planner aborts

---

## 5.2 Path Execution Test

The limits are in each scenario's `expect` block (`src/driving_scenarios/scenarios/*.yaml`;
the keys in the README's "Verdicts (`expect`)" table):

- Final pose error: `stop_error` (along, across, yaw)
- No oscillation recovery triggered more than once
- No collision in Gazebo: `min_clearance_m` (at most 0 is contact)

If collision detected → immediate failure.

---

# 6. Controller Tracking Quality

Measure:

- Lane keeping: `lane_deviation` and `corner_offset` in the scenario's `expect` block
- Max steering saturation < 95%
- No velocity spikes > configured limit

If using Ackermann:
- Steering angle must stay within hardware limits
- Command frequency ≥ 10 Hz

---

# 7. PX4 Command Validation

The stack drives PX4 through an external mode that `px4_bringup` registers with
px4-ros2-interface-lib, not OFFBOARD. The simulator session runs Rover Speed Rate
(`--drive-mode speed_rate`, default) or RoverManual (`--drive-mode manual`). The mode
takes `/cmd_vel` after Nav2's collision monitor.

Verify:

- /cmd_vel is published
- The drive mode is announced (`/px4_modes/announce`) and odometry reaches PX4 (`/fmu/in/vehicle_visual_odometry`)
- PX4 receives commands: while armed, the rover follows them (the scenario runner's drive response watch)
- No `cmd_vel timeout` warning from the drive mode
- The drive mode stays selected while armed

Fail if:
- PX4 leaves the drive mode or disarms by itself
- Failsafe triggered (`vehicle_status.failsafe`; the scenario runner then gives ABORTED)
- Command rate < required threshold

---

# 8. ros2_control Validation

ros2_control drives the wheels only when `robot_bringup.launch.py` runs without PX4 SITL
(`enable_px4_sitl:=false`, its default). In the simulator session PX4 SITL drives
Gazebo's joint plugins, no controller manager runs, and `/joint_states` comes from Gazebo.
Check this section when a change touches ros2_control
(`src/description_robot/config/ackermann_controller.yaml`,
`src/description_robot/launch/controller_bringup.launch.py`), with no simulator session
running, in the container shell on a domain of its own:

    ROS_DOMAIN_ID=79 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= ros2 launch robot_bringup robot_bringup.launch.py rtabmap:=false nav2:=false

Verify:

- Controller manager active (`/controller_manager/list_controllers` available)
- `joint_state_broadcaster` and `ackermann_steering_controller` in `active` state
- /joint_states publishing at the expected rate and wheel TFs present
- No hardware interface errors
- No controller switch failures

Command latency must remain < 50 ms.

---

# 9. Regression Check (Optional but Recommended)

Run the scenario suite before and after the change:

    ./scripts/run_scenario.sh --all --fresh

The six scenarios with `speed_profile: rover` are the regression set at the rover's
0.30 m/s; the others run at the simulator's speed profile. `--fresh` restarts the session
when the next scenario needs another one.

If a scenario that passed before the change does not pass after it:
- Treat as regression

---

# 10. Definition of Done

Task is complete only if:

✔ Build succeeds  
✔ Tests of the changed packages pass  
✔ Simulator session comes up: all seven stages  
✔ SLAM stable  
✔ Planner generates path  
✔ Scenarios PASS, in PX4's speed and rate mode, each named with drive mode and speed profile  
✔ No Gazebo collisions  
✔ PX4 stays in its drive mode, no failsafe  
✔ No lifecycle failures  
✔ No new ERROR logs  
✔ Every session and node you started is stopped  

Agent must not stop until all conditions satisfied. A check that could not run
makes the result inconclusive, not done.
