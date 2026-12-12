## Why

In the simulator at the 2 m/s speed profile (2026-12-10) a box that had been taken away kept
blocking the lane:

- `no_pass_near_goal`: the rover stopped before the box in its lane as designed; after the box
  was deleted it never drove on ("obstacle on the trajectory, stopping before it" for 97 s of
  simulated time, then the goal aborted after a wait and a back-up).
- `both_lanes_blocked`: after both boxes were deleted the rover still drove around the place of
  the own-lane box.

Measured in the running session, the rover standing 0.4 m before the place of the deleted box:

- the local costmap still held nine lethal cells in the shape of the box's near and left faces,
  0.19 to 0.39 m from the camera, inside its field of view;
- the scan returned 1.9 to 4.5 m in those directions, so its rays passed through those cells;
- in the costmap's voxel grid those cells were marked in height level 3 (0.15 to 0.20 m) only;
- the scan plane lay at 0.221 m, height level 4 (0.20 to 0.25 m).

`/scan` is a single plane (depthimage_to_laserscan). The local costmap took it with Nav2's
`VoxelLayer` at 0.05 m per level, which clears only the voxels a ray crosses. The level scan
plane is 2 cm above a level boundary, so a mark made while the plane was a little lower lands
one level down, and no later ray ever crosses it. How the plane got lower is my reading, not
measured: the rover pitches forward when it brakes from 2 m/s (the runs show up to 1.7 degrees
of tilt), which lowers a point 1 m ahead by 3 cm. At 0.30 m/s the rover hardly pitches, which
fits that the 0.30 m/s runs did not show it.

The same file configures the real rover, so the rover has the same defect (a bump or a hard
brake is enough).

## What Changes

- The local costmap takes `/scan` with the flat `nav2_costmap_2d::ObstacleLayer` instead of the
  `VoxelLayer`, in `nav2_params.yaml` and `nav2_params_rpp.yaml`, with the same source settings
  (marking and clearing, mark up to 2.5 m, clear up to 3.0 m). A ray then clears every cell it
  crosses, whatever the height of the scan plane was when the cell was marked. The global
  costmap already uses this layer.
- The voxel grid topic `/local_costmap/voxel_grid` is no longer published (nothing reads it).
- A unit test keeps the scan layer flat in both files.

## Capabilities

### New Capabilities
- none.

### Modified Capabilities
- `navigation`: the local costmap's obstacle layer and what a cleared obstacle means.

## Impact

- `src/ackermann_nav2_bringup/config/nav2_params.yaml`, `nav2_params_rpp.yaml`,
  `test/test_nav2_bringup_launch.py`.
- Simulator and rover alike (same file). Not yet driven on the rover.
- Unchanged: the scan itself, the collision monitor (it reads `/scan` directly), the global
  costmap, inflation, footprint.
