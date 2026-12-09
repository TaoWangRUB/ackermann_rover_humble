## Why

The course map so far holds only markers (change `add-course-localization`).
The driving scenarios need lanes: a road layout the rover can follow, junctions
with stop lines, parking bays and named places, painted on the floor of a
simulated hall so that a camera sees what the map says. One file has to be
the source of all of it, so that the map, the painted floor and the markers
can never disagree.

## What Changes

- **Course file format 2.** Format 1 plus roads (a centre line of straight
  and arc pieces, open or closed, one lane per direction, right-hand traffic,
  stations s as in OpenDRIVE), T-junctions, parking groups (parallel or
  perpendicular bays), places (on a lane, in a bay or absolute), the paint
  style and, for the simulation, a hall (walls, pillars, crates) and the start
  place (`sim.start`). Format 1 files load as before.
- **Geometry** (`course_map.geometry`, pure Python, also on the rover): lane
  pieces, junction connectors, lane graph, stop lines, bays and places, with
  checks: roads close and join tangentially, no radius below the rover's,
  clearances to walls and objects, bays fit the rover, markers off the road.
- **Lane map** (`lane_map.json`): lanes with centre polylines, painted lines
  with type and colour, stop lines, bays, places, markers and the hall, in the
  course frame. Deterministic; needs neither OpenCV nor numpy.
- **Hall world**: floor texture drawn from the same geometry (anti-aliased
  paint), walls and objects with textures for visual SLAM, the markers, all
  inside the shell (physics, plugins, light, coordinates, world name) of a
  base world such as `warehouse.sdf`. A preview picture with labels.
- **Course `hall`** (`config/courses/hall.yaml`): a 5 m x 4 m loop with a
  cross road (two T-junctions), five bays, twenty markers in a 11.8 m x 7.45 m
  hall. The format 1 demo course becomes a test fixture.
- **Bring-up**: `course:=hall` starts the generated hall world in place of the
  world in `gazebo_args` (other gz arguments kept); `start:=<place>` spawns the
  rover at a place (default `sim.start`; `none` keeps `x`, `y`, `yaw`); new
  `yaw` argument; one temporary directory per launch, removed again.
- **Sim check** (`scripts/check_course_sim.sh`) moves to the hall: rest,
  marker cases, painted lines projected into the camera image, a visibility
  table per line type, and a lap of the loop with the course pose error.

## Capabilities

### New Capabilities
- `course-lane-world`: course file format 2, lane geometry, lane map, hall world, its simulation check.

### Modified Capabilities
- `robot-bringup`: hall world for a course with a hall, start place, `yaw`.

## Impact

- Code: `src/course_map` (course.py, new geometry.py and hall.py, generate.py,
  course_gen, course_sim_check.py, config/courses/hall.yaml, tests);
  `src/robot_bringup/launch/robot_bringup.launch.py`;
  `src/description_robot/launch/gazebo_bringup.launch.py` (`yaw`, passed to
  the spawn); `scripts/check_course_sim.sh`.
- Depends on `add-course-localization` (course file format 1, generator,
  localiser, `course` argument). Its course file statement is adjusted:
  format 2 extends format 1.
- Without `course`, nothing changes (node list and RTAB-Map parameters as
  before; `yaw` defaults to 0).
- Not part of this change: lane detection in the camera image, routes and
  following them, a course on the real rover.
