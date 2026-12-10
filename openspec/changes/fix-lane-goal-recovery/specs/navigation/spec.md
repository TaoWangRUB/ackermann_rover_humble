## ADDED Requirements

### Requirement: Lane goal retries keep the goal on the course
In both lane trees (`navigate_to_pose_on_lanes_{drive}.xml`) the route request and `EndPathAtGoal` SHALL get the goal from a `HoldGoalInFrame` action, not straight from bt_navigator's blackboard entry. `HoldGoalInFrame` SHALL convert a goal it has not converted before into the route server's frame (`route_frame`, passed by the bringup from the route server's parameters) at the goal's own stamp, or with the latest transform if that time is not available, and SHALL put it out in that frame with a zero stamp. While the same goal comes in, it SHALL put out the identical pose without a new lookup. Without any transform it SHALL put the goal out unchanged and convert it at a later tick; it SHALL not fail the tree for want of a transform.

#### Scenario: Retry long after the goal was accepted
- **WHEN** a lane goal fails for want of progress more than 10 s after it was accepted and the recovery restarts the tree
- **THEN** the route request of every retry SHALL succeed without a transform error, with the same goal pose on the course as the first route

#### Scenario: Course placement corrected during the goal
- **WHEN** the `course` to `map` transform changes after the goal was accepted
- **THEN** a retry SHALL route to the goal's course pose of the first route, not to a pose moved by the correction

#### Scenario: No transform yet
- **WHEN** the goal's frame cannot be transformed into the route's frame
- **THEN** the goal SHALL reach the route request unchanged, which reports its own transform error, and the goal SHALL be converted at a later tick

### Requirement: The lane recovery keeps obstacles in the costmaps
The recovery of both lane trees SHALL NOT clear any costmap. Forward-only, the recovery SHALL wait 5 s; reversible, it SHALL wait 5 s and back up 0.30 m, taking turns. The outer recovery SHALL then route again from where the rover stands (at most 6 retries).

#### Scenario: Obstacle inside the camera's minimum range stays
- **WHEN** the rover has stopped for an obstacle on the lane that stays, closer to the depth camera than its minimum range, and the goal fails for want of progress
- **THEN** no retry SHALL bring the rover more than 0.05 m forward of its first stop (one step of the lane controller's collision check, the resolution its stop is placed with) or nearer than 0.05 m to the obstacle, and the goal SHALL fail with code 105 after the retries

#### Scenario: Obstacle removed during the recovery
- **WHEN** the obstacle is removed after the first failure for want of progress
- **THEN** a later retry SHALL drive on and the goal SHALL succeed

#### Scenario: Obstacle removed before any recovery
- **WHEN** the obstacle is removed a few seconds after the rover stopped for it
- **THEN** the rover SHALL drive on without a recovery and the goal SHALL succeed
