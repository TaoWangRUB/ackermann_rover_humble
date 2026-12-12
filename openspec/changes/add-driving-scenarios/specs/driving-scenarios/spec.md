## ADDED Requirements

### Requirement: One file per scenario
A driving scenario SHALL be one YAML file (`format: 1`) in `src/driving_scenarios/scenarios/` or given by path, whose `name` is its file name. It SHALL hold the course, what the running session must have been started with (`session`: lane controller, markers, speed profile `rover`, `sim` or `any`, lane borrowing `true`, `false` or `any`), optional boxes (`entities`), `init`, a `story` of acts that run one after the other and optional story-wide `expect`. An act SHALL have one action (`acquire_position`, `wait`, `set_position`, `cancel_goal`, `add_entity`, `delete_entity`), optional events that fire once while it runs, an optional stop trigger and its `expect`. Triggers SHALL be any of groups of all of conditions (`stand_still`, `traveled_distance`, `elapsed`, `goal`, `position_state`), counted within the act. The names SHALL follow ASAM OpenSCENARIO XML 1.4.0 where a concept exists there. A limit SHALL be a number or a stack parameter (`node/name` or `node/name[index]`) read at run time. A file with an error SHALL be refused before anything moves, with the file and the key named.

#### Scenario: Error in a file
- **WHEN** a scenario names an unknown place, misses a required `timeout_s` or has an unknown key
- **THEN** the runner SHALL refuse it with NOT RUN naming the file and the key, before it connects to the rover

#### Scenario: Limit from a stack parameter
- **WHEN** a scenario's limit names a parameter that cannot be read from the running stack
- **THEN** the run SHALL end NOT RUN naming the parameter, before the rover is armed

### Requirement: A run drives the real stack and starts only from a fitting state
The runner SHALL run only in the simulator: it SHALL need Gazebo's pose feed of the rover and give NOT RUN without it. It SHALL connect to the pose feed, the NavigateToPose action server, the localizer's status and PX4's vehicle status within 20 s, read and record the stack parameters, and check before the story that the rover stands upright (roll and pitch at most 5 deg), that no other NavigateToPose goal runs and that the session fits the scenario; boxes left in Gazebo by an earlier run SHALL be removed. The rover SHALL never be moved by a teleport: `init` SHALL check where base_link stands and either drive the rover there with a lane goal or give NOT RUN. Before the story the course position SHALL be confirmed within 30 s, unless the first act sets the position, and PX4 SHALL report armed within 10 s. Goals SHALL be sent on ROS in the session's domain, never through the Control Center or MQTT.

#### Scenario: Session that does not fit
- **WHEN** a scenario asks for the Frenet lane controller and the session runs MPPI, or for speed profile `rover` and the session runs another
- **THEN** the run SHALL end NOT RUN naming the difference, and the rover SHALL not be armed

#### Scenario: Rover elsewhere
- **WHEN** base_link stands outside the init tolerance and the scenario says `otherwise: fail`
- **THEN** the run SHALL end NOT RUN with the pose and the offset, and the rover SHALL not be armed

### Requirement: Every run ends stopped and disarmed
The runner SHALL stop a run by itself and give ABORTED with the reason when roll or pitch exceeds 15 deg, base_link is more than 0.30 m from every lane centre while the rover drives to a position, an act exceeds its `timeout_s` (sim seconds), Gazebo's pose feed is silent for 2 s of wall time, the action server or PX4's status is gone, or it receives SIGINT or SIGTERM. Whatever the outcome, the end SHALL cancel a running goal, send a zero velocity and a forced disarm, wait for PX4 to report disarmed, remove every box the run added, check that the rover stands upright and write the result. A goal still running when its act ends SHALL be cancelled. The exit code SHALL be 0 PASS, 1 FAIL, 2 ABORTED, 3 NOT RUN.

#### Scenario: Ctrl-C while driving
- **WHEN** the runner receives SIGINT while the rover drives to a position
- **THEN** the goal SHALL be cancelled, the rover SHALL stand disarmed, the scenario's boxes SHALL be gone from Gazebo and the result SHALL say ABORTED

#### Scenario: Error inside an act
- **WHEN** an exception is raised while an act runs
- **THEN** the end SHALL still cancel, disarm and remove the boxes, and the result SHALL say ABORTED with the error

### Requirement: PX4 watches while armed
While PX4 reports armed during a run, the runner SHALL stop the run at once with ABORTED (exit 2), then cancel the goal and disarm, when PX4 cannot drive: `vehicle_status.failsafe` is set, PX4 disarmed by itself, or one of the failsafe flags `battery_unhealthy`, `fd_motor_failure`, `fd_esc_arming_failure`, `fd_critical_failure` is set (reason "PX4 health failure while armed: FLAGS"); or the command the drive mode gets (`/cmd_vel`) is at least 0.1 m/s in magnitude, or the drive mode's speed dead band if larger, while base_link's true speed stays below 0.02 m/s for 2 s of sim time (reason "the drive does not respond: commanded X m/s for 2 s, rover still"). A command older than 0.5 s of wall time SHALL not count. After such a stop, once the rover is disarmed, the runner SHALL write PX4's work queue status, its perf counters and a backtrace of its threads (or gdb's refusal when ptrace is not allowed) into the result directory and name them in `result.json`. A refused arm SHALL be NOT RUN naming the failsafe flags that are set.

#### Scenario: Battery unhealthy while driving
- **WHEN** PX4's failsafe flags report `battery_unhealthy` while the rover drives to a position
- **THEN** the run SHALL end ABORTED with "PX4 health failure while armed: battery_unhealthy", the goal SHALL be cancelled, the rover disarmed, and the evidence files named in `result.json`

#### Scenario: Drive without response
- **WHEN** the drive mode gets 0.3 m/s for 2 s of sim time and the rover does not move
- **THEN** the run SHALL end ABORTED with "the drive does not respond: commanded 0.30 m/s for 2 s, rover still"

#### Scenario: Standing armed
- **WHEN** the rover stands armed with a zero command (a planned stop, a stand_still trigger, a recovery's Wait, the stop before a box)
- **THEN** the drive response watch SHALL not stop the run

#### Scenario: Flags of a session without RC and GCS
- **WHEN** `manual_control_signal_lost`, `gcs_connection_lost`, `offboard_control_signal_lost` and `auto_mission_missing` are set, as in a simulator session without RC, GCS, offboard link and mission
- **THEN** they SHALL neither stop a run nor be named as the reason an arm was refused

### Requirement: Verdicts on the true pose at base_link
The runner SHALL sample Gazebo's true pose at 20 Hz of sim time and at each act's start, and judge distances at base_link along and across a heading. The verdicts SHALL be: the goal's result, error code and reason; the stop error along and across the target's heading and in yaw; the lane deviation (largest and 95th percentile, while faster than 0.05 m/s); the longest backward stretch; the largest distance from the act's start position; the stop distance after an event against v^2 / (2 decel) + v latency with v the true speed when the event fired; the clearance between the rover's outline and a box when an event fired; the smallest clearance (0 touching, below 0 overlapping), also per Nav2 recovery count; the largest forward movement past the place of the first stop while a box is in the world; the largest offset of the rover's outline corners to the left and to the right of a named lane's centre between two road stations; the position state; the stack's estimate against the truth; duration; tilt. Each verdict SHALL record the measured value and the limit, and every limit in the package's scenarios SHALL say in a comment whether it comes from geometry, a stack parameter or the lead's own rule.

#### Scenario: Stop error of a target heading north
- **WHEN** base_link stops 0.05 m north and 0.03 m west of a target whose heading is north
- **THEN** the stop error SHALL be +0.05 m along and +0.03 m across

#### Scenario: Stop after a cancel at another speed
- **WHEN** the simulator drives faster than before and the operator's cancel fires at 1.0 m/s with `max_decel` 2.5 m/s^2 and a latency of 0.50 s
- **THEN** the stop distance limit SHALL be 0.70 m without a change to the scenario file, and the result SHALL record the speed, the limit and the latency the stop needed

#### Scenario: Corners against a named lane during a pass
- **WHEN** base_link drives 0.35 m left of the forward lane's centre on a straight while it passes a box, and `corner_offset` names that lane with `left_max_m` 0.19
- **THEN** the verdict SHALL measure 0.437 m on the left and fail, report the road stations and the path driven with a corner beyond the centre line's inner face, and the same drive SHALL pass with `left_max_m` 0.54

#### Scenario: Retry that drives on towards the box
- **WHEN** the rover first stops before a box, backs up in a recovery and then drives 0.06 m past the place of that first stop while the box stands there
- **THEN** `forward_after_stop` with 0.05 m SHALL fail, and the back-up alone SHALL not fail it

### Requirement: Boxes as static obstacles
A box of a scenario SHALL be a static Gazebo model `scenario_<id>` with collision and visual, standing on the floor, created and removed through Gazebo's services in the session's partition; its pose SHALL come from the scenario's position through the course's `sim.world_pose`. The runner SHALL check that a box appeared in or left the pose feed and SHALL remove every box the run added at the end, after a pass, a failure, an exception, a timeout or a signal.

#### Scenario: Box left behind
- **WHEN** a scenario starts while a `scenario_` box of an earlier run is still in Gazebo
- **THEN** the runner SHALL remove it before the story and give NOT RUN if it does not go

### Requirement: Lane borrowing in a session
`start_sim_session.sh --lane-borrow` SHALL start the session with the Frenet lane controller's lane borrowing on (`lane_borrow:=true` to robot_bringup), only with a course that has roads and `--lane-controller frenet`, and SHALL write `LANE_BORROW=true` (else `false`) to `session.env` and say it in its summary. A scenario SHALL name `session.lane_borrow` `true`, `false` or `any` (default `any`). The runner SHALL give NOT RUN when the session's `LANE_BORROW` differs from a `true` or `false` scenario, or when the running controller's `FollowLane.lane_borrow` parameter does not match it (a stack without the parameter counts as `false`), and SHALL record that parameter with the stack parameters.

#### Scenario: Session says lane borrowing, the stack does not
- **WHEN** a scenario needs `lane_borrow: true`, `session.env` says `LANE_BORROW=true` and `controller_server/FollowLane.lane_borrow` cannot be read
- **THEN** the run SHALL end NOT RUN naming the parameter, and the rover SHALL not be armed

#### Scenario: Lane borrowing without lanes
- **WHEN** `start_sim_session.sh --lane-borrow --course none` or `--lane-borrow --lane-controller mppi` is called
- **THEN** it SHALL exit 2 with the reason and start nothing

### Requirement: The first scenarios
The package SHALL hold `lane_keep_lap` (a lap of the loop on its outer lane), `drive_and_stop` (to the stop line of junction J2, three seconds standing, on to the bays), `stop_on_cancel` (the operator cancels after 2 m), `goal_refused_unconfirmed` (a lane goal refused while the position is unconfirmed, then the right start position), `stop_for_box` (stop before a box on the lane, drive on when it is taken away) and `stop_for_box_abort` (the box stays: Nav2 gives up with FAILED_TO_MAKE_PROGRESS while the rover keeps at least 0.05 m from it through every retry). With lane borrowing, the package SHALL hold `pass_box_on_arc` (a box on the outer lane of the east half circle passed through the oncoming lane, the corners at most 0.54 m left of the lane centre and back within the centre line's face before the path's last metre), `both_lanes_blocked`, `no_pass_in_junction` and `no_pass_near_goal` (stop before the box, no corner beyond the centre line's inner face, drive on once it is taken away), each needing `lane_borrow: true` and speed profile `rover`.

#### Scenario: Box taken away
- **WHEN** `stop_for_box` runs and the rover has stood before the box for 3 s
- **THEN** the box SHALL be removed, the result SHALL say how long after that the rover moved again, and the rover SHALL reach its goal

### Requirement: Running a scenario against a simulator session
`scripts/run_scenario.sh NAME` SHALL read what the scenario needs and the running session's options from `session.env`. Without a session it SHALL start one that fits (course, start place, lane controller, markers, speed profile: `--rover-speed` for `rover`, the start script's default for `sim` and `any`; lane borrowing: `--lane-borrow` for `true`, the start script's default, off, for `false` and `any`). A ready session that fits SHALL be used as it is. A session that does not fit or is not ready SHALL be left as it is and the scenario SHALL be NOT RUN with the reason, unless `--fresh` is given, which restarts it. The runner SHALL run in the container with the session's environment; Ctrl-C SHALL reach the runner, which ends the run itself. The result folder SHALL be copied to the session's state directory, `--all` SHALL run every scenario with one summary line each, and the exit code SHALL be the worst verdict.

#### Scenario: No session running
- **WHEN** `run_scenario.sh lane_keep_lap` is called while no simulator session runs
- **THEN** it SHALL start a session with the hall course at the start place, run the scenario in it and leave it running

#### Scenario: PX4 failure in --all
- **WHEN** a scenario in `--all` ends with a PX4 failure (a PX4 watch or a refused arm) and more scenarios follow
- **THEN** the script SHALL log "PX4 failure: session restarted" after restarting the session as `--fresh` does and go on; after a second PX4 failure in the same run it SHALL start no further scenario, exit 3 and leave the session running unless `--stop-after`

#### Scenario: Lane-borrow scenario and a session without lane borrowing
- **WHEN** `run_scenario.sh pass_box_on_arc` (lane_borrow true) finds a ready session with `LANE_BORROW=false`, or one whose `session.env` has no `LANE_BORROW`
- **THEN** it SHALL say "lane borrow: the scenario needs true, the session runs false" (or "?"), run nothing and exit 3, and with `--fresh` or without a session it SHALL start one with `--lane-borrow`

#### Scenario: Session started with other options
- **WHEN** the running session has markers on and the scenario needs them off
- **THEN** the script SHALL name the difference, run nothing and exit 3, and with `--fresh` it SHALL restart the session with markers off
