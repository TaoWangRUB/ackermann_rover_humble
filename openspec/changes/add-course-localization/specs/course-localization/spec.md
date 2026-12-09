## ADDED Requirements

### Requirement: Course file
A course SHALL be described by one YAML file (format 1, or format 2 of change `add-course-lane-world`, which keeps all of format 1 and adds the road layout) holding its name, its frame (`course`), optionally the pose of the course frame in the simulation world, and its fiducial markers: dictionary, size, detection range and per marker an id greater than zero, the position of the marker face and the direction it faces, in the course frame. Format 1 SHALL refuse lanes and unknown keys.

#### Scenario: Invalid marker id
- **WHEN** a course file lists marker id 0, an id outside the dictionary or an id twice
- **THEN** loading the course SHALL fail with a message naming the marker

#### Scenario: Lanes in a format 1 file
- **WHEN** a course file of format 1 contains `lanes`
- **THEN** loading SHALL fail and say that lanes are reserved for a later format

### Requirement: Generation from one source
The generator SHALL derive the RTAB-Map marker detection settings, the localiser parameters and, in simulation, the Gazebo world with the markers from the course file at launch, into a temporary directory. Generating the settings and the localiser parameters SHALL NOT need OpenCV.

#### Scenario: Settings on a machine without OpenCV
- **WHEN** the settings are generated where `cv2` cannot be imported
- **THEN** the RTAB-Map settings and the localiser parameters SHALL be written

#### Scenario: Simulation world
- **WHEN** a world is generated from a course with a simulation pose and a base world, and the course has no hall (a course with a hall: see `add-course-lane-world`)
- **THEN** the world SHALL be the base world, same world name, plus one static model per marker at the course position mapped into the world, its pattern drawn from the course's dictionary

### Requirement: Course to map alignment
The localiser SHALL fit the transform `course -> map` in 2D (x, y, yaw) from the positions of the landmarks RTAB-Map reports for markers that are in the course file. It SHALL ignore landmark ids that are not in the course file, need at least two markers that agree and a minimum baseline between them, reject a fit whose RMS residual is above a threshold, and leave out a marker that disagrees with the others. Marker orientation SHALL NOT be used. All thresholds SHALL be parameters.

#### Scenario: Two known markers in view
- **WHEN** the rover stands with two known markers 1.0 to 1.2 m in view
- **THEN** the localiser SHALL be initialised within 5 s of RTAB-Map's first update, and the pose of `ackermann/base_link` in `course` SHALL be within 5 cm and 3 degrees of the true pose

#### Scenario: One marker
- **WHEN** RTAB-Map has a landmark for only one known marker
- **THEN** the localiser SHALL stay not initialised until a second known marker has been seen

#### Scenario: Unknown ids
- **WHEN** RTAB-Map reports landmarks whose ids are not in the course file
- **THEN** they SHALL NOT be used and SHALL be listed in the state as unknown

### Requirement: Position known or unknown
The localiser SHALL publish a latched state (`std_msgs/String`, `key=value;...` with `detail` last) that says initialised or not initialised, the markers used and the fit residual. It SHALL publish TF `course -> map` only while initialised, and SHALL return to not initialised when RTAB-Map's landmarks are gone (reset) or RTAB-Map sends nothing for a timeout.

#### Scenario: No marker in view
- **WHEN** no known marker has been seen
- **THEN** the state SHALL be not initialised and no `course -> map` transform SHALL be published

#### Scenario: RTAB-Map reset
- **WHEN** RTAB-Map is reset and its landmarks vanish
- **THEN** the state SHALL become not initialised and `course -> map` SHALL no longer be published

#### Scenario: RTAB-Map re-optimises its map
- **WHEN** the localiser is initialised and RTAB-Map closes a loop or adds a proximity link, which re-optimises its map
- **THEN** the known markers SHALL stay among RTAB-Map's landmarks and the localiser SHALL stay initialised, with the pose still within 5 cm and 3 degrees of the true pose

### Requirement: Light on the rover
The localiser SHALL NOT subscribe to an image topic.

#### Scenario: Subscriptions
- **WHEN** the localiser runs
- **THEN** its only input topic SHALL be RTAB-Map's `/labels`

### Requirement: RTAB-Map's map stays its own
The course SHALL NOT move RTAB-Map's `map` frame onto the course frame: no `Marker/Priors`, `Optimizer/PriorsIgnored` untouched, and nothing but RTAB-Map publishes `map -> odom`. The markers SHALL enter RTAB-Map's graph as landmarks with position only (`Marker/VarianceOrientationIgnored`), so a marker seen again may correct RTAB-Map's map like a loop closure.

#### Scenario: Standing and a short move
- **WHEN** the rover stands with two markers in view and then turns by 25 degrees, once with the course and once without it on the same world and timeline
- **THEN** `map -> odom` SHALL be within 2 cm and 0.5 degrees between the two runs
