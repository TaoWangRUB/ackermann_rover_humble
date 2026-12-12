## ADDED Requirements

### Requirement: Lane goals need a confirmed course position
Both lane trees (`navigate_to_pose_on_lanes_{drive}.xml`) SHALL tick a `CoursePositionConfirmed` condition before everything else on every tick (a reactive sequence over the whole tree). It SHALL succeed only while the newest `/course_localizer/status` is at most `max_age_s` (3.0 s, by the message's source time) old and says `position=confirmed`, or has no `position` key and says `state=initialised` (the marker-only localizer). Otherwise it SHALL fail with an error code of its own on `course_position_error_code` (91 unconfirmed, 92 unknown, 93 no fresh status) and the reason on `course_position_error_msg`, and log the reason once per goal. The goal SHALL then end as failed: no retry, no recovery, and a running controller or recovery action (BackUp included) SHALL be halted.

#### Scenario: Goal while unconfirmed
- **WHEN** a lane goal arrives while the course position is unconfirmed
- **THEN** the goal SHALL fail within 2 s without a route request, a controller goal or a recovery, and the rover SHALL not move

#### Scenario: Position lost while driving
- **WHEN** the course position becomes unconfirmed or unknown while a lane goal is driven
- **THEN** the controller SHALL be halted within 1 s of the status change and the goal SHALL fail with the guard's code and reason, without BackUp

#### Scenario: Running recovery
- **WHEN** the position stops being confirmed while a recovery action runs
- **THEN** the recovery SHALL be halted and the guard's code SHALL be the result's code, not the controller's

#### Scenario: Localizer silent
- **WHEN** no course status arrived for more than `max_age_s`
- **THEN** a lane goal SHALL fail with code 93 and the reason naming the topic

### Requirement: Error reason in the NavigateToPose result
With a route graph the bringup SHALL run NavigateToPose with the navigator plugin `ackermann_nav2_bringup::NavigateToPoseWithErrorMsg`, which behaves as Nav2's and in addition fills the result's `error_msg` from the blackboard entry `<name>_msg` of the error code name whose value is the result's `error_code`. `course_position_error_code` SHALL be one of bt_navigator's `error_code_names` and the guard's codes SHALL be below every Nav2 code (1 to 99 are unused by Nav2 1.3.11), so that the guard's reason is the one reported.

#### Scenario: Refused goal
- **WHEN** the guard refuses a goal because the position is unconfirmed
- **THEN** the result SHALL carry `error_code` 91 and `error_msg` starting with `course position unconfirmed:`

#### Scenario: Goal frame the navigator cannot transform
- **WHEN** the position is unknown (no `course -> map`) and the goal is in the `course` frame
- **THEN** the goal SHALL be refused at reception by Nav2's navigator, before the tree runs and without motion; its result then carries no reason (Nav2 1.3.11 aborts it without a result), the reason is only in bt_navigator's log

### Requirement: The followed path ends at the goal
In both lane trees an `EndPathAtGoal` action SHALL take the route server's path and give the path that `FollowPath` follows, computed once per goal and again when the goal is updated. With the goal in the path's frame (through TF): if the goal projects onto the path's last `tail_m` (0.6 m), the path SHALL be cut there; if it lies beyond the path's end, the path SHALL be extended straight along its last heading by at most `max_extension_m` (0.3 m), with poses at the path's spacing. The last pose SHALL be the projection with the heading of the path there. If the goal is more than `max_goal_offset_m` (0.5 m) from the path or before its tail, TF cannot transform it, or the path has fewer than two distinct poses, the path SHALL stay as it is, with a warning. The followed path SHALL be published on `lane_plan`, and the relay SHALL republish it on `/plan` while the goal is active.

#### Scenario: Goal between two route nodes
- **WHEN** the goal lies halfway between two route nodes, so that either node can be the route's end
- **THEN** the followed path SHALL end at the goal's projection either way (within 1 mm)

#### Scenario: Goal beside the lane
- **WHEN** the goal is 0.3 m beside the lane
- **THEN** the path SHALL end at the goal's projection onto the lane, not at the goal

#### Scenario: Goal far beyond the route's end
- **WHEN** the goal lies 1 m beyond the route's end along its heading
- **THEN** the path SHALL be extended by 0.3 m only

#### Scenario: Path cut inside a curve
- **WHEN** the goal projects onto a chord inside the 0.70 m junction turn
- **THEN** the Frenet lane controller SHALL stop within 3.5 cm along and 2 cm across of the cut, with its curvature commands within the limit, in the closed-loop model
