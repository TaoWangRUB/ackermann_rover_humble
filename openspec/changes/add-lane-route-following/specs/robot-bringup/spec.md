## ADDED Requirements

### Requirement: Route server follows the course
With a course that has roads, the top-level bringup SHALL pass the generated route graph to Nav2 (`route_graph`). Without a course, or with a course without roads, it SHALL pass nothing. A `nav2_bt_xml` given by the user SHALL still be used.

#### Scenario: No course
- **WHEN** `course` is empty
- **THEN** Nav2 SHALL be launched with an empty `route_graph`

#### Scenario: Hall course
- **WHEN** `course:=hall`
- **THEN** Nav2 SHALL be launched with the generated `route_graph.geojson`
