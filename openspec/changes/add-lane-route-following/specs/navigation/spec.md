## ADDED Requirements

### Requirement: Route server only with a lane course
Nav2 SHALL start the route server (`nav2_route`) only when `route_graph` names a route graph; empty, the default, SHALL leave the node list, the parameters and the behaviour trees as they were.

#### Scenario: No course
- **WHEN** `route_graph` is empty
- **THEN** no route server and no route relay SHALL run, and NavigateToPose SHALL use `navigate_to_pose_{drive}.xml` with the free-space planner

#### Scenario: Lane course
- **WHEN** `route_graph` names a graph and `bt_xml` is empty
- **THEN** the route server SHALL be lifecycle-managed with `route_frame` `course` and that graph, and NavigateToPose SHALL use `navigate_to_pose_on_lanes_{drive}.xml`

### Requirement: Goals are driven along the lanes
With the lane trees, a NavigateToPose goal SHALL be answered by a route along the lane graph (in driving direction only) from the node nearest the rover to the node nearest the goal, computed once per goal, and followed by the controller.

#### Scenario: Goal on another road
- **WHEN** the rover stands on the lane of the loop and the goal is on the cross road's lane
- **THEN** the rover SHALL follow the loop lane, turn at the junction into the cross road and stop at the goal, never backwards and never on the opposite lane

#### Scenario: Goal off the lanes
- **WHEN** the goal lies between the lanes
- **THEN** the route SHALL end at the lane node nearest to the goal and the rover SHALL stop there

#### Scenario: No route
- **WHEN** the route server finds no route
- **THEN** the goal SHALL fail; transient errors (TF, timeout) SHALL be retried after the recoveries

### Requirement: The route is visible as the global plan
While NavigateToPose has an active goal, the route SHALL be published on `/plan` at least once a second, and SHALL stop with the goal.

#### Scenario: Control Center
- **WHEN** a lane route is driven
- **THEN** the Control Center's ego view SHALL show the route as the global plan until the goal ends
