## ADDED Requirements

### Requirement: Hall world for a course
With `use_gazebo:=true` and a course that has a hall (`sim.hall`), the top-level bringup SHALL start the generated hall world in place of the world in `gazebo_args`, keep the other gz arguments, and use the world given there (or the default world) as the hall's shell. The course files SHALL go to one temporary directory per launch, which SHALL be removed when the launch shuts down; directories left by launches that were killed SHALL be removed by the next launch.

#### Scenario: Hall course
- **WHEN** `course:=hall` and `gazebo_args:="-s -r <base world>"`
- **THEN** Gazebo SHALL run headless and started with the generated hall world, named as the base world

#### Scenario: Repeated launches
- **WHEN** launches with a course are started and stopped one after the other
- **THEN** no more than one course directory per running launch SHALL remain

### Requirement: Start place and heading
The top-level bringup SHALL take `yaw` (radians, default 0) and pass it with `x`, `y` and `z` to the spawn. With a course in simulation it SHALL take `start`: a place of the course, spawned at through `sim.world_pose`; empty, the default, SHALL mean the course's `sim.start` (or `x`, `y`, `yaw` when it has none); `none` SHALL keep `x`, `y` and `yaw`. Without a course, `start` SHALL change nothing.

#### Scenario: Default start
- **WHEN** `course:=hall` is given without `start`
- **THEN** the rover SHALL be spawned at the course's start place, heading along its lane

#### Scenario: Unknown place
- **WHEN** `start` names no place of the course
- **THEN** the launch SHALL fail with a message listing the places

#### Scenario: No course
- **WHEN** no course is given
- **THEN** the spawn SHALL use `x`, `y`, `z` and `yaw` as given, and the node list and RTAB-Map parameters SHALL be as before
