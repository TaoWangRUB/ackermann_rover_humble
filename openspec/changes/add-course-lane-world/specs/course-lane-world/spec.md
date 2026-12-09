## ADDED Requirements

### Requirement: Course file format 2
A course file of format 2 SHALL hold everything of format 1 plus roads, T-junctions, parking groups, places, the paint style and, for the simulation, an optional hall and an optional start place (`sim.start`). A road SHALL be a start pose and a list of straight and arc pieces, open or closed, with one lane per direction and right-hand traffic; stations s SHALL run along the road centre line for both lanes. Unknown keys SHALL be refused, format 1 files SHALL load as before, and loading SHALL need neither OpenCV nor numpy.

#### Scenario: Format 1 file
- **WHEN** a format 1 course file (markers only) is loaded
- **THEN** it SHALL load as before, with no roads, places or hall

#### Scenario: Start place that does not exist
- **WHEN** `sim.start` names no place of the course
- **THEN** loading SHALL fail with a message naming `sim.start`

#### Scenario: Format 2 without roads
- **WHEN** a format 2 file has no `roads`
- **THEN** loading SHALL fail and say that a course with markers only is format 1

### Requirement: Lane geometry
The geometry SHALL derive from the course file the lane pieces of every road, the connectors of every T-junction (corner fillets of the given radius on the edge lines, a stop line on the side road), the lane graph (successors found by matching end poses), the bays and the poses of the places, and SHALL refuse a layout whose closed roads do not close, whose pieces do not join tangentially, whose lane radius is below the rover's minimum, whose road surface or bays come closer than 0.3 m to a wall or object, whose bays do not fit the rover, or whose markers stand on the road.

#### Scenario: T-junction worked example
- **WHEN** a side road meets a straight through road at a right angle with lane width w and corner radius r
- **THEN** the mouth line SHALL be at w + r from the through road's centre line, the right-turn connector SHALL have radius r + w/2 and the left-turn connector r + 3w/2

#### Scenario: Radius below the rover's
- **WHEN** a lane would need a radius below 1.3 times the rover's minimum turning radius
- **THEN** building the layout SHALL fail and name the lane

### Requirement: Marker plate
Every marker SHALL have a white margin of at least 2 cells of its pattern all round its black square (0.25 times the side of the black square for AprilTag 36h11, 5 cm for a 0.20 m marker), in the simulation world and when printed. The whole plate SHALL stay at least 0.02 m off the road surface, the bays, the walls and the objects.

#### Scenario: Marker in front of a darker background
- **WHEN** a marker of the hall course stands in front of a darker wall and is in view 1.26 m from the camera
- **THEN** RTAB-Map (OpenCV 4.6) SHALL detect it and make it a landmark

#### Scenario: Plate over the road
- **WHEN** a marker's centre keeps 0.10 m from the road surface but its plate, standing across the road edge, reaches over it
- **THEN** building the layout SHALL fail and name the marker and its plate width

### Requirement: Lane map
The generator SHALL write `lane_map.json` for a format 2 course: lane pieces and connectors with their segments, centre polylines (points at most 0.02 m apart), predecessors and successors; painted lines with type, colour, width and centre polyline; stop lines; bays; places; markers; the hall. It SHALL be deterministic and SHALL NOT need OpenCV or numpy.

#### Scenario: Same course, same file
- **WHEN** the lane map is generated twice from the same course file, also on different machines
- **THEN** the two files SHALL be byte for byte the same

### Requirement: Hall world
For a course with `sim.hall` and a base world, the generator SHALL write a Gazebo world that keeps the base world's shell (world name, physics, plugins, light, coordinates; not its models) and adds the hall: a floor whose texture is painted from the same geometry as the lane map, the walls and objects with textures for visual SLAM, and the course's markers, all placed through `sim.world_pose`. Meshes and textures SHALL lie beside the world file and be referenced by relative paths. A preview picture of the layout SHALL be written on request.

#### Scenario: Paint where the lane map says
- **WHEN** the floor texture is sampled at the points of the lane map's painted lines
- **THEN** the pixels SHALL have the line's colour

#### Scenario: World valid
- **WHEN** the generated world is checked with `gz sdf -k`
- **THEN** it SHALL be valid

### Requirement: Simulation check of the lane world
`scripts/check_course_sim.sh` SHALL check the hall course in a headless simulation on an isolated DDS domain and Gazebo partition, with a throwaway RTAB-Map database: the rover at rest at its start place, the marker cases, painted lines projected into the camera image, a visibility table per line type and a lap of the loop.

#### Scenario: Rest at the start place
- **WHEN** the launch spawns the rover at `sim.start`
- **THEN** it SHALL stand upright (roll and pitch within 2 degrees) for 10 s, within 3 cm of the place and within 1 degree of the lane's heading

#### Scenario: Painted lines in the camera image
- **WHEN** the rover stands on a straight, on a curve and at most 0.8 m before a stop line and the lane map's painted line points 0.3 m to 1.5 m ahead are projected into the camera image with Gazebo's true pose
- **THEN** at least 90 % of them SHALL fall on pixels of the line's colour within 3 px at each place

#### Scenario: Lap
- **WHEN** the rover is moved with `set_pose` once round the loop along its lane's centre line in steps of at most 0.25 m and 15 degrees
- **THEN** the course pose error at every step, the loop closures, proximity links and landmark closures and the warnings and errors of the launch SHALL be reported, against a target of 5 cm and 3 degrees
