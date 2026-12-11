# driving_scenarios

Driving scenarios for the rover in the simulator: one YAML file per scenario, a runner that
drives the real stack through it (Nav2, the course localizer, PX4 SITL, RTAB-Map and the rest stay
in the loop) and judges the drive on Gazebo's true pose, and the scenarios of the hall course.

The runner works in the simulator only. It refuses to start without Gazebo's pose feed of the
rover (`/world/<world>/pose/info`), and that is also what keeps it off a real rover: there is no
such feed on the rover.

## Running

On the host, with or without a running simulator session:

```
scripts/run_scenario.sh NAME|FILE [--fresh] [--stop-after] [--all] [--domain N]
```

It reads the running session's options (`session.env`, written by `start_sim_session.sh` once
the session is ready). With no session it starts one that fits the scenario (`--course-markers off`
unless the scenario asks for markers, the rover placed and the course start at the scenario's init
place, the lane controller the scenario's `session:` block asks for, `--rover-speed` when its
speed profile is `rover` (`sim` and `any` get the start script's default, the simulator's
profile), and `--lane-borrow` when its `lane_borrow` is `true` (`false` and `any` get the
default: the lane controller keeps to its lane)). A session that does not
fit, or one that is not ready (its start has not finished or failed, or its simulation has ended),
is not changed: the script says what is wrong and stops; `--fresh` restarts it. A ready session
that fits is used as it is. The session's PX4 drive mode (`start_sim_session.sh --drive-mode`,
default `speed_rate`, PX4's Rover Speed Rate; `manual` is RoverManual) is not part of the fit:
the run takes the session's, and its result names it. A session the script starts or restarts
gets the default. `--all` runs every scenario of the package in name order and prints
one line per scenario. Ctrl-C or SIGTERM goes on to the runner, which stops the rover and writes
its result; no further scenario starts. In `--all`, a scenario PX4 could not run (a PX4 health
failure or a drive that did not respond while armed, or arming refused: `px4_failure` in
`result.json`) would leave the rest to fail the same way: the first time the script restarts the
session as `--fresh` does ("PX4 failure: session restarted") and goes on; the second time it starts
no further scenario, exits 3 and leaves the session up for a look (stopped with `--stop-after`).
The exit code is the worst verdict (3 also for wrong arguments, no usable session, or a second PX4
failure). Results are copied to
`${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/scenarios/` on the host, which a new session start
keeps.

In the container, inside a session's ROS domain and Gazebo partition:

```
ros2 run driving_scenarios run_scenario NAME|FILE [--result-dir DIR] [--session-env FILE]
ros2 run driving_scenarios run_scenario --list
ros2 run driving_scenarios run_scenario --describe NAME|FILE   # what it needs from a session
```

The session file defaults to `/tmp/sim_session_<ROS_DOMAIN_ID>/session.env` (the container's copy);
a session.env whose simulation (`LAUNCH_PID`) has ended gives NOT RUN.

Results go to `--result-dir` (default `/tmp/driving_scenarios/<name>_<date>_<time>/`):
`result.json` (scenario, git commit, session options, the PX4 drive mode (`drive_mode`), the
stack parameters the run used, per act
the times, events, verdicts with values and limits, the report values) and `samples.csv` (20 Hz
of sim time). After a PX4 watch stopped the run, also `px4_work_queue.txt`
(`px4-work_queue status`), `px4_perf.txt` (`px4-perf`) and `px4_threads_bt.txt` (gdb, `thread apply
all bt` on the session's PX4; as the container's user only where the kernel allows ptrace, else
the file holds gdb's refusal), named in `result.json` under `px4_evidence`. When the runner's
backtrace was refused, `scripts/run_scenario.sh` takes it as the container's root into
`px4_threads_bt_root.txt` in the result folder on the host.

## Verdicts and exit codes

| verdict | exit | meaning |
|---|---|---|
| PASS | 0 | every `expect` holds |
| FAIL | 1 | the story ran to its end and at least one `expect` does not hold |
| ABORTED | 2 | the runner stopped the run (reason given); the rover was stopped and disarmed |
| NOT RUN | 3 | the scenario could not start (reason given); nothing was judged |

The runner stops a run by itself (cancel the goal, forced disarm, ABORTED) when roll or pitch
exceeds 15 deg, base_link is more than 0.30 m from every lane centre while driving to a position,
an act's `timeout_s` runs out, the pose feed is silent for 2 s of wall time, PX4's status or the
Nav2 action server disappears, or on SIGINT / SIGTERM. The same stops before the first arm command
give NOT RUN. Whatever happens, the end cancels a running goal, disarms (forced, after a zero
velocity) and waits until PX4 reports it, removes every box the run added, and checks that the
rover is upright.

While PX4 reports armed, two PX4 watches stop a run too (ABORTED, exit 2):

- PX4 health: "PX4 health failure while armed: FLAGS" when `vehicle_status.failsafe` is set (PX4
  took a failsafe action, which includes the drive mode's own requirements no longer being met),
  PX4 disarmed by itself, or one of these failsafe flags is set: `battery_unhealthy` (PX4 only
  warns once armed longer than `COM_SPOOLUP_TIME`; in the simulator its battery simulator is one
  of the timer-driven modules that stopped together with the rover controller on 2026-12-10),
  `fd_motor_failure`, `fd_esc_arming_failure`, `fd_critical_failure` (each can be a warning only,
  by PX4's parameters). Not counted: `auto_mission_missing`, `offboard_control_signal_lost`,
  `manual_control_signal_lost`, `gcs_connection_lost` (set all the time without RC, GCS, offboard
  link and mission) and the estimator flags (PX4 judges them by the mode and then sets
  `vehicle_status.failsafe`).
- Drive response: "the drive does not respond: commanded X m/s for 2 s, rover still" when the
  command the drive mode gets (`/cmd_vel`, after collision_monitor) is at least 0.1 m/s in
  magnitude (or the drive mode's speed dead band if larger) and base_link's true speed stays below
  0.02 m/s for 2 s of sim time. The simulator's drive answers a command in about 0.25 s. Only a
  fresh command counts (younger than 0.5 s of wall time), so a planned stop, a `stand_still`
  trigger, a recovery's Wait or the controller's stop before a box (all a zero command) never trip
  it.

A refused arm is NOT RUN with the failsafe flags that are set (those always set in the simulator
are kept apart in `result.json`).

## Order of a run

1. Load and check the file (errors name the file and the key, before anything moves).
2. Connect: Gazebo's pose feed, the Nav2 action server, the localizer status, PX4's status and
   failsafe flags (and the subscribers of what the runner publishes). Anything missing after 20 s: NOT RUN. Then the
   stack's speed and acceleration parameters are read and recorded; a limit taken from one that
   cannot be read: NOT RUN.
3. Preconditions: roll and pitch at most 5 deg; no NavigateToPose goal of someone else running;
   the session fits the scenario; boxes left by an earlier run are removed.
4. `init`: base_link within the tolerance of the init position, or driven there first
   (`otherwise: drive`, not judged), or NOT RUN (`otherwise: fail`; nothing is armed).
5. Boxes with `added: init` are added.
6. The localizer's position must be `confirmed` (up to 30 s), unless the first act is a
   `set_position`.
7. Arm: PX4 must report armed within 10 s, else NOT RUN with PX4's answer and the failsafe flags
   that are set.
8. The acts, in order. An act's goal does not outlive the act: a goal still running when the act
   ends is cancelled.
9. The end (above).

Times are sim seconds (Gazebo's clock) unless a line says wall time.

## File format (format 1)

```yaml
format: 1
name: drive_and_stop            # = file name without .yaml
description: >                  # plain words, one or two sentences
  Drive from the start to the stop line of junction J2, wait there, then go on to the bays.
course: hall
session:                        # what the running session must have been started with; checked,
  lane_controller: frenet       # never changed (any | frenet | mppi, default any)
  course_markers: any           # any | on | off, default any
  speed_profile: rover          # any | rover | sim, default any: the lane goals' speed the
                                # limits are set for (rover: the real rover's 0.30 m/s; sim:
                                # the simulator's profile, up to 2.0 m/s)
  lane_borrow: any              # any | true | false, default any: true = the frenet lane
                                # controller may pass a blocked lane through the oncoming lane
                                # (start_sim_session.sh --lane-borrow); not with mppi
entities:                       # optional: boxes on the course
  - id: box1
    box: {length_m: 0.20, width_m: 0.20, height_m: 0.30}
    position: {lane: {road: loop, lane: forward, s: 3.5, offset: 0.0}}   # centre of the footprint
    yaw_deg: 0.0                # against the position's heading (a lane's direction), default 0
    added: init                 # init (default): before the story; never: only by add_entity
  - id: walker                  # a box that moves (move_entity below)
    box: {length_m: 0.10, width_m: 0.10, height_m: 0.30}
    position: {course: {x: 0.0, y: 2.6, yaw_deg: 0.0}}
    keep_yaw: true              # move_entity keeps its heading (default false: it turns with its path)
  - id: crate                   # a light box the rover can push
    box: {length_m: 0.30, width_m: 0.30, height_m: 0.08}
    position: {lane: {road: loop, lane: forward, s: 2.5}}
    static: false               # default true: a static box does not move when the rover touches it
    mass_kg: 0.5                # with static: false only, and then required
init:
  position: {place: start}      # where base_link must stand when the story starts
  tolerance: {along_m: 0.20, across_m: 0.06, yaw_deg: 10}     # the defaults
  otherwise: drive              # drive (default) | fail
  timeout_s: 300                # the drive there, default 300
story:                          # the acts, in order
  - act: to_the_stop_line
    action: {acquire_position: {place: stop_J2}}
    timeout_s: 120              # sim s; required for acquire_position and for an own stop_trigger
    expect:                     # this act's verdicts
      goal: succeeded
      stop_error: {along_m: 0.10, across_m: 0.089, yaw_deg: 20}
  - act: wait_at_the_line
    action: {wait: 3.0}
    expect: {moved_m: 0.01}
  - act: on_to_the_bays
    action: {acquire_position: {place: goal_bays}}
    events:                     # optional; each fires once, while its act runs
      - event: operator_cancels
        start_trigger: [[{traveled_distance: 2.0}]]
        action: cancel_goal
      - event: walker_crosses   # a box moves along a path (events only)
        start_trigger: [[{elapsed: 1.0}]]
        action: {move_entity: {entity: walker, path: [{course: {x: 0.0, y: 1.4, yaw_deg: 0.0}}],
                               speed_mps: 0.15, stop_decel_mps2: 3.0}}   # stop_decel optional
    stop_trigger: [[{goal: done}, {stand_still: 1.0}]]       # optional; this is the default
    timeout_s: 180
    expect: {goal: canceled}
expect:                         # verdicts over the whole story
  lane_deviation: {max_m: 0.089, p95_m: 0.05}
  backward_m: 0.02
  position_state: confirmed
  tilt_deg: 5
```

Every limit in the package's scenario files carries a comment saying where it comes from
(geometry, a parameter of the stack, or the lead's own rule); none is "what a run showed plus a
bit". A limit that depends on the speed is computed from the speed the run measured and the
stack's parameters, never fixed for one speed.

### Mapping to OpenSCENARIO

The file uses the names of ASAM OpenSCENARIO XML 1.4.0
(<https://publications.pages.asam.net/standards/ASAM_OpenSCENARIO/ASAM_OpenSCENARIO_XML/v1.4.0/>)
where a concept matches. It is not OpenSCENARIO XML, and no OpenSCENARIO tool reads it. In
OpenSCENARIO the `Storyboard` holds `Init`, the `Story` and a `StopTrigger`; a `Story` holds
`Act`s; an `Act` holds `ManeuverGroup`s (with `Maneuver`s and their `Event`s), a `StartTrigger`
and a `StopTrigger`. Here a file has one story, an act has one action of the rover (the
maneuver) and its events, and acts run one after the other. Base_link, the rear axle centre, is
OpenSCENARIO's vehicle origin (section 6.3.4, projected to the ground). OpenSCENARIO has no test
verdicts ("ASAM OpenSCENARIO does not include concepts for creating test verdicts"); `expect` is
this package's own.

Positions (`<position>`):

| here | OpenSCENARIO | note |
|---|---|---|
| `{place: NAME}` | none | a named place of the course file |
| `{lane: {road, lane, s, offset}}` | `LanePosition` (`roadId`, `laneId`, `s`, `offset`) | lane ids are names (`forward`, `backward`); `s` along the road, `offset` left of the lane centre |
| `{course: {x, y, yaw_deg}}` | `WorldPosition` (x, y, h) | in the course frame, degrees, not radians |

A place and a lane position give the same base_link pose as `course_map.geometry` gives for the
course's own places.

Actions:

| here | OpenSCENARIO | what the runner does |
|---|---|---|
| `{acquire_position: <position>}` | `AcquirePositionAction` | a NavigateToPose goal in frame `course` |
| `{wait: SECONDS}` | none (an act that ends on a time condition) | nothing, that long |
| `cancel_goal` | none | cancels the running goal (the operator's "Cancel goal") |
| `{set_position: {position, error: {along_m, across_m, yaw_deg}, sigma_xy_m, sigma_yaw_deg}}` | none | publishes `/course_localizer/initial_pose` (error and sigmas optional; the error is along and across the position's heading) |
| `{add_entity: ID}` | `AddEntityAction` | adds the box to Gazebo (static model with collision and visual) |
| `{delete_entity: ID}` | `DeleteEntityAction` | removes it from Gazebo |
| `{move_entity: {entity, path, speed_mps, stop_decel_mps2}}` | `FollowTrajectoryAction` (a `Polyline` trajectory) with a `SpeedAction` (step shape: the speed from the start) | moves the box from where it is through the path's positions at the speed, in sim time (below) |

Events take `cancel_goal`, `set_position`, `add_entity`, `delete_entity` and `move_entity`; an act's
action is what the rover does, so `move_entity` is an event's only. There is no teleport of the
rover: moving its model would break odometry and SLAM, which stay real; `init` checks where the
rover is, or drives it there.

`move_entity`: the box goes from where it is (its file position, or where an earlier move left
it) through the path's positions, at `speed_mps` from the start. A leg between two lane positions
of the same lane follows the lane (the offset goes over evenly); any other leg is straight in the
course frame. The box's heading follows its direction of motion, unless the entity has
`keep_yaw: true` (a walker). Without `stop_decel_mps2` it stops at the last position at once; with
it, it brakes at that rate so that it stands at the last position. It stays where it stopped; the
move goes on across acts until it ends, the box is removed, or the run ends. The runner sends a new
pose every 0.05 s of sim time through the world's `set_pose` service (`/world/<world>/set_pose`,
from one helper process, as gz.transport's Python request holds the GIL; measured in an isolated
gz-sim 8.11: about 1 ms a request, the pose feed shows the new pose 0.017 s of sim time later). A
static box moved this way takes its collision along. `result.json` has a `moves` list (start, end,
length, halts) and, at the end, the counts of the `set_pose` answers.

Safety stop of a moving box: it never drives into the rover. Before each new pose the runner
measures the clearance between the box's footprint there and the rover's outline (as
`min_clearance_m` does); at 0.02 m or less the box halts where it is, and it goes on once its next
pose would be farther. A static model pushed into the rover by pose commands could throw the rover
over and spoil the session; in this Gazebo a box moved into a resting body also passes through it
without pushing it. The verdicts still see the true clearance (a box halted at 0.03 m fails a
0.05 m limit). The log and the result's table say when a box halted, and where.

Entities: OpenSCENARIO `Entities` / `MiscObject` (category obstacle), sizes as a `BoundingBox`;
other road users (a car, a walker) are boxes too, moved by `move_entity`. `static: false` with
`mass_kg` makes a light box (a solid box's inertia) the rover can push instead of a fixed step.
The runner adds them through the world's create service (`/world/<world>/create`, an SDF model
named `scenario_<id>`) and removes them through `/world/<world>/remove`, in the session's Gazebo
partition, and checks that the model appeared in or left the pose feed. The box stands on the
floor, so the depth camera, `/scan` and the costmaps see it.

Conditions (a trigger is a list of condition groups, true when any group is true; a group is a
list of conditions, true when all of them are true):

| here | OpenSCENARIO | meaning |
|---|---|---|
| `{stand_still: S}` | `StandStillCondition` | true speed below 0.01 m/s for S s, counted from the act's start |
| `{traveled_distance: M}` | `TraveledDistanceCondition` | path of base_link since the act started |
| `{elapsed: S}` | `StoryboardElementStateCondition` with a delay | seconds since the act started |
| `{goal: succeeded / aborted / canceled / done}` | none | the act's goal has that result (`done`: any) |
| `{position_state: confirmed / unconfirmed / unknown}` | none | the localizer's state |

Default stop triggers: `acquire_position` `[[{goal: done}, {stand_still: 1.0}]]`; `wait`
`[[{elapsed: SECONDS}]]`; `set_position` and `cancel_goal` at once.

### Verdicts (`expect`)

Measured on Gazebo's true pose of base_link in the course frame. Each prints the measured value,
the limit and PASS or FAIL. The first four belong to an act whose action is `acquire_position`.

| key | measured |
|---|---|
| `goal: succeeded / aborted / canceled` | the result of the act's goal |
| `error_code: N`, `reason_contains: TEXT` | with `goal:`, the goal's error code and message (a refusal, e.g. 91 position unconfirmed) |
| `stop_error: {along_m, across_m, yaw_deg}` | base_link when the act ends against its target: along the target's heading (+ past it), across it (+ left of it), heading difference; the limits bound the absolute values |
| `lane_deviation: {max_m, p95_m}` | distance of base_link from the centre of the lane or connector it is on, samples faster than 0.05 m/s; the report gives the values per section too |
| `backward_m: M` | longest stretch driven against base_link's heading (standing does not end it) |
| `moved_m: M` | largest distance of base_link from where it stood when the act started |
| `stop_distance: {after: EVENT, decel_mps2: D, latency_s: L}` | path from the event until the rover stands, against `v^2 / (2 D) + v L`, v = the true speed when the event fired (over the last 0.02 s of pose messages); the result keeps v, the limit and the latency the stop needed |
| `clearance_at: {event: EVENT, max_m: M}` | clearance to the nearest box in the sample at which the event fired (with `stand_still` in the event's trigger: the gap the rover stopped at) |
| `min_clearance_m: M` | smallest distance between the rover's outline (rectangle from base_link: front 0.237 m, rear 0.066 m, half width 0.087 m) and any box; at most 0 is contact; the report names the box and where, and the smallest clearance per Nav2 recovery count |
| `forward_after_stop: {stop: TRIGGER, max_m: M}` | (act only) how far base_link got ahead of the place of its first stop while a box was in the world, along the heading it stood with: the first stop is the first sample at which `stop` holds (conditions counted as for the act's events), later samples count while a box is there; backing up is allowed, 0 when the rover never got past that place |
| `corner_offset: {lane: {road, lane}, from_s, to_s, left_max_m, right_max_m}` | the corners of the rover's outline across the named lane's centre line (left of the lane's direction positive): the largest offset to the left and to the right, each against its limit (give one or both), over the samples whose base_link lies on that lane between road stations `from_s` and `to_s` and within 1.0 m of it; a list of such stretches judges each on its own. The report adds the path driven with a corner beyond the inner face of the line on the lane's left (on a two-lane road the centre line) and the road stations where. On the hall 0.19 m is that face (lane centre to line centre 0.20 m, line 0.02 m wide) |
| `position_state: confirmed` | the localizer's state in every sample |
| `estimate_error: {along_p95_m, across_p95_m}` | the stack's own base_link (TF `course -> ackermann/base_link`) against the true one, along and across the true heading; always reported |
| `duration_s: S` | seconds of the act (or story) |
| `tilt_deg: D` | largest roll or pitch |

A limit input may be a number or a stack parameter read at run time, written `node/name` or
`node/name[index]` for an element of a list, e.g. `velocity_smoother/max_decel[0]`; the size of its
value is used (Nav2 writes decelerations as negative numbers). Every result records the stack's
speed and acceleration parameters (Frenet controller, velocity smoother, and those of the
session's PX4 drive mode: RoverManual's mapping or Rover Speed Rate's) and
the real-time factor, so runs at different speeds can be compared.

New verdicts go into `judges.VERDICTS`: a function (limit, JudgeInput) returning verdicts, plus the
key's check in `scenario._expect`.

## Lane borrowing

The scenarios `pass_box_on_arc`, `both_lanes_blocked`, `no_pass_in_junction`,
`no_pass_near_goal` and `both_lanes_blocked_then_clear` (and the passes of the next section)
check the frenet lane controller's lane borrowing (change `add-lane-borrow-pass`: pass a box that blocks the lane through the oncoming lane, only as far as
needed; never in a junction zone or on a path's last metre; stop when both lanes are blocked).
They need `lane_borrow: true` and the simulator's speed profile (lane goals up to 2.0 m/s, the
general case in the simulator; the six older scenarios are the regression set at the rover's
0.30 m/s), so `run_scenario.sh` starts their session with `--lane-borrow` (a running session
without lane borrowing or at the rover's speed does not fit: nothing runs, `--fresh` restarts
it). Besides `session.env`, the runner reads the running
controller's own `controller_server/FollowLane.lane_borrow` and gives NOT RUN when it does not
match a `true` or `false` scenario (a stack without the parameter counts as `false`); it records
it, `borrow_max_speed_mps`, `pass_clearance_m` and `collision_check_length_m` with the stack
parameters. They judge the pass with `corner_offset` against the own lane, not with
`lane_deviation`, which reads the pass's offset as a deviation. Whether the controller started
and ended a borrow is in its own log (`sim.log` of the session: "lane blocked, passing through the
oncoming lane", "back in the own lane"); the runner does not count those lines.

## Scenarios with other road users, low objects and parking

Twelve scenario files (eleven cases) added on 2026-12-10, all at the simulator's speed profile (`speed_profile:
sim`), on the hall course, every other road user a box. Each is taken from a public test or
scenario catalogue; the files are not those tests. Speeds of other road users are divided by 9
(the hall course is about 1:9 of a road, times kept equal: the rover's 2.0 m/s stands for about
65 km/h, a walker's 0.15 m/s for 5 km/h, a slow car's 0.5 m/s for 18 km/h). Each file's header
has its geometry and designed numbers.

| file | init | route (route graph, as ComputeRoute) | what happens | taken from | lane_borrow | expected today |
|---|---|---|---|---|---|---|
| `pass_box_on_straight` | start | J1 left, cross road, J2 left, top straight | pass a box on the top straight past J2 | CARLA 12a (obstacle in lane, through the opposite-direction lane; here without traffic) | true | PASS |
| `pass_box_on_right_curve` | start | J1 left, cross road, J2 right, inner lane | pass a box in the right curve of the east half circle | CARLA 12a (as above, on a curve) | true | PASS |
| `pass_box_at_lane_edge` | start | outer lane round the east half circle | pass a box half over the edge line, moving out only as far as needed | CARLA 14a (hazard at the lane edge; CARLA's moves, this one stands) | true | PASS |
| `box_appears_after_curve` | check_one_b | outer lane | a box appears 1.8 m ahead just after the east half circle, inside J2; stop | CARLA 17 (obstacle avoidance without prior action) | any | PASS |
| `low_object_in_lane` | start | outer lane | a light box 0.08 m high in the lane | the idea of ISO 3691-4's test piece lying on the floor (sizes not checked) | any | FAIL (known gap: below the scan) |
| `follow_slow_box` | check_one_b | outer lane, shared with the car | follow a box at 0.5 m/s that parks in bay P1 | Euro NCAP CCRm | false | PASS |
| `box_ahead_brakes` | check_one_b | outer lane, shared with the car | a box ahead at 1.5 m/s brakes at 3.0 m/s^2 while the rover closes at 2.0 m/s | Euro NCAP CCRb, CARLA 16 (leading vehicle brakes) | false | PASS |
| `oncoming_box_during_pass` | start | outer lane round the east half circle | `pass_box_on_arc` with a box coming in the oncoming lane | CARLA 12a with opposite-direction traffic | true | FAIL (known gap: no oncoming traffic model) |
| `crossing_box_nearside` | check_one_b | outer lane | a walker crosses from the bays' side | Euro NCAP CPNA | false | PASS (the collision monitor brakes first, see its header) |
| `crossing_box_behind_parked` | check_one_b | outer lane | a walker steps out from behind a van in bay P1 | Euro NCAP CPNCO, CARLA 18 (pedestrian behind a parked vehicle) | false | PASS (as above) |
| `park_nose_in`, `park_parallel` | start | J1 left, cross road, J2 left, top straight | a goal in bay A2 (nose in) and in bay P1 (parallel) | ISO 23374-1 (automated valet parking; not checked in detail) | any | FAIL (known gap: Nav2 reports the goal reached on the lane beside the bay) |

From the start place the shortest route to the top straight west of J2 is the cross road, not the
east half circle; scenarios that need the rover to come round the half circle at speed start on
it (place `check_one_b`). `test/test_routes.py` checks every file against the route graph: every
`traveled_distance` condition within the route, an event that sets a box going or adds it firing
before the rover meets that box, and the cars of `follow_slow_box` and `box_ahead_brakes` ahead of
the rover on its route.

CARLA numbers are those of the CARLA leaderboard's scenario list (leaderboard.carla.org/scenarios),
Euro NCAP names those of its 2026 crash avoidance tests.

## What this package does not cover

Other road users as anything but boxes (a box moved along a path), stop lines other than through
goals, and real rovers.

Heights are not scaled with the course. The hall course is about 1:9 of a road (lane 0.40 m
against 3.5 m), and the scenarios divide the speeds of other road users by 9 (times kept equal), but
a box stands for a person or a car only if it reaches above the depth camera's scan plane (0.221 m
above the floor, where `/scan` is taken). A person scaled 1:9 (0.20 m) would be below that plane
and invisible to the rover; the walkers are 0.30 m high for that reason.
