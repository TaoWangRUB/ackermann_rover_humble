## ADDED Requirements

### Requirement: Course argument
The top-level bringup SHALL take an optional `course` argument (a course file, or the name of a course in `course_map`). Empty, the default, SHALL leave the launch as it was: no new node and no changed RTAB-Map parameter. With a course it SHALL generate the course files, add the marker detection settings to RTAB-Map, start the course localiser and, in simulation, replace the world in `gazebo_args` by the base world with the course's markers (a course with a hall: by the generated hall world, see `add-course-lane-world`).

#### Scenario: No course
- **WHEN** `course` is empty
- **THEN** the node list and the RTAB-Map parameters SHALL be the same as without the argument

#### Scenario: Course in simulation
- **WHEN** `use_gazebo:=true`, `rtabmap:=true` and a course, e.g. `course:=hall`
- **THEN** Gazebo SHALL load the generated world, RTAB-Map SHALL run with marker detection and the course localiser SHALL run

### Requirement: Simulation odometry origin
The top-level bringup SHALL take `sim_odom_origin` (`auto`, `start`, `world`). With `start` the simulated T265 odometry SHALL start at zero in the plane, like the real T265, whose frame is gravity-aligned: x, y and yaw of the first sample SHALL be taken away, and height, roll and pitch SHALL pass through as Gazebo reports them. With `world` it SHALL start at the rover's Gazebo world pose, as before. `auto` SHALL mean `start` with a course and `world` without. The origin of a separately mounted odometry sensor (the real T265) SHALL be handled as before.

#### Scenario: Course in simulation
- **WHEN** a course is given and `sim_odom_origin` is `auto`
- **THEN** `odom -> ackermann/base_link` SHALL start at x, y and yaw zero whatever the spawn position, and its height, roll and pitch SHALL be those of the Gazebo pose, also when the first sample is taken while the rover still settles after the spawn

#### Scenario: Start with a heading
- **WHEN** the first odometry sample has a yaw of 40 degrees and the rover then moves 0.3 m straight ahead and turns by 30 degrees
- **THEN** `odom -> ackermann/base_link` SHALL be (0.3 m, 0, 30 degrees) with the height, roll and pitch of the Gazebo pose
