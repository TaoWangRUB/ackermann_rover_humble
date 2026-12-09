## Why

The rover is to drive on a pre-made course map that will later hold lanes.
That map is fixed to the hall, in a frame of its own (`course`). RTAB-Map runs
as live SLAM, and its `map` frame starts wherever the rover stood when it was
switched on. Today nothing relates the two, so the rover does not know where
it is on the course unless someone places it on a mark.

## What Changes

- **Course file.** A YAML file per course: the pose of the course in the
  simulation world (sim only) and the fiducial markers (id, position and
  facing in the course frame, size, dictionary, detection range). Room for
  lanes later; format 1 refuses them.
- **Generator** (`course_map`): from the course file, at launch, into a
  temporary directory: the RTAB-Map marker detection settings, the localiser
  parameters and, in simulation, the Gazebo world (base world plus one model
  per marker). One source of truth. The settings need no OpenCV, so the rover
  can generate them.
- **Detection inside RTAB-Map** (`RGBD/MarkerDetection`) on the image it
  already has. No second image subscription. RTAB-Map registers the markers
  as landmarks in its graph (its default), position only
  (`Marker/VarianceOrientationIgnored`): a marker seen again also closes a
  loop in RTAB-Map's own map, and the landmarks survive its re-optimisations.
- **Localiser** (`course_localizer`, C++, composable): reads the landmark ids
  and positions RTAB-Map reports and fits `course -> map` in 2D (x, y, yaw)
  from at least two known markers with a minimum baseline. Positions only,
  marker orientation is not used. Publishes the TF only while the fit is
  valid, and a latched state: initialised or not, markers used, residual.
  After an RTAB-Map reset it returns to not initialised.
- **Bring-up**: `course:=<name or file>` on `robot_bringup.launch.py`. Empty
  (default): nothing changes, no node, no parameter. With a course: the
  generated world in simulation, the marker settings for RTAB-Map, the node.
- **Simulation odometry starts at zero in the plane** with a course, like
  the real T265, whose frame is gravity-aligned: x, y and yaw of the first
  sample are taken away, height, roll and pitch pass through
  (`sim_odom_origin`, explicit; without a course the sim stays as it was).
- **Sim check** (`scripts/check_course_sim.sh`): headless sim on an isolated
  DDS domain, a small matrix against Gazebo's true pose, teardown.

RTAB-Map's map frame is never moved onto the course frame: `Marker/Priors`
are not used (they shift RTAB-Map's map frame and need a second graph node)
and `Optimizer/PriorsIgnored` is not touched. The landmarks may correct
RTAB-Map's `map -> odom` a little, as any loop closure does; standing and
after a short move it stays within 2 cm and 0.5 degrees of a run without the
course.

## Capabilities

### New Capabilities
- `course-localization`: course file, generator, localiser node and its state.

### Modified Capabilities
- `robot-bringup`: the `course` and `sim_odom_origin` arguments.
- `slam`: a marker settings slot in the RTAB-Map launch.

## Impact

- Code: new package `src/course_map`; `src/robot_bringup` (launch,
  package.xml); `src/rtabmap_bringup` (launch); `src/realsense_camera_bringup`
  (`odom_tf_relay`: new parameter `latch_origin_for_base_frame_input`,
  default off, plane-only origin for an input already in the base frame); `scripts/check_course_sim.sh`.
- Topics: `/course_localizer/status` (`std_msgs/String`, latched), TF
  `course -> map`. The node subscribes to RTAB-Map's `/labels`; while it does,
  RTAB-Map also publishes that topic (one text marker per graph node and per
  landmark).
- Real rover: unchanged unless a course is given. Not tried on the rover yet.
- Not part of this change: lanes, routes, a course on the rover, printed
  markers and their placement in the hall, using the course position in Nav2.
