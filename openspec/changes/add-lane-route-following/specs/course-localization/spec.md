## ADDED Requirements

### Requirement: Route graph from the lane map
For a course with roads the generator SHALL write `route_graph.geojson` beside the lane map: nodes (frame `course`) along the centre line of every lane and junction connector in driving direction at most 0.25 m apart, directed edges between consecutive nodes, one shared node where a piece ends and its successors begin. A course without roads SHALL get none. A piece that does not end where its successor starts SHALL be refused.

#### Scenario: Reachability and direction
- **WHEN** the graph of the hall course is built
- **THEN** every lane and connector SHALL be on a route from place `start`, no edge SHALL run against its lane's direction, and the route from `start` to `goal_cross` SHALL be `loop/F0`, `J1/through_left`, `cross/F0`

### Requirement: Deviation from the lane centre
A script SHALL measure the true sideways deviation of the rover from the lane centre from Gazebo's pose and the lane map, and print the mean, 95 % and maximum per section type (straight, curve, junction).

#### Scenario: Opposite lane
- **WHEN** the rover heads along a lane's centre line in the opposite direction
- **THEN** the deviation SHALL be measured against the lane it heads along, not the one it is on
