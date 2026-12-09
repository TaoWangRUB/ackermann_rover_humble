# Course localisation: task tracker

Branch: `task/motion-control-tuning` (uncommitted, for review). See
`design.md` for the contracts and the measurements.

## 1. Contracts

- [x] 1.1 Course file format 1 (`course_map/course.py`), demo course `config/courses/demo.yaml` (now the test fixture `test/fixtures/demo.yaml`; the installed course is `hall`, change `add-course-lane-world`).
- [x] 1.2 State topic `/course_localizer/status` and TF `course -> map` (design D7).

## 2. Generator (`course_map`)

- [x] 2.1 RTAB-Map marker settings and localiser parameters without OpenCV.
- [x] 2.2 Simulation world: base world plus marker models built from boxes.
- [x] 2.3 `course_gen` command line; pytest cases (format checks, no OpenCV, world, gazebo arguments).

## 3. Localiser (`course_map`)

- [x] 3.1 `rigid_fit_2d`: pair proposals, refit, ranking, checks; gtest cases (exact, noisy, one marker, too close, unknown ids, wrong-id outlier, biased markers).
- [x] 3.2 `course_localizer` component: `/labels` in, TF and status out, timeout, reset.

## 4. Launch

- [x] 4.1 `rtabmap_slam.launch.py`: `marker_params_file` slot (empty stub by default).
- [x] 4.2 `robot_bringup.launch.py`: `course`, `sim_odom_origin`; generated world in simulation.
- [x] 4.3 `odom_tf_relay`: `latch_origin_for_base_frame_input` (default off): plane-only origin (x, y, yaw) for an input already in the base frame; gtest `test_planar_origin`.

## 5. Measurement and verification

- [x] 5.1 Dictionary and size compared in simulation (range, position error, false landmarks); `Marker/MaxRange` and `Marker/CornerRefinementMethod` set from it.
- [x] 5.2 Build and unit tests in the dev container.
- [x] 5.3 `scripts/check_course_sim.sh`: two markers, no marker, one then two (and reset), feature off against a reference taken before the change, `map -> odom` with and without the course, loop closure (landmarks stay, state stays), sim odometry origin (start yaw 40 deg).
- [x] 5.4 Landmarks in RTAB-Map's graph (`Optimizer/LandmarksIgnored` default): A/B over a loop closure; `/labels` size and CPU up to 200 graph nodes.
- [ ] 5.5 Real rover: print markers, place them in the hall, measure their course positions, run with `course:=<hall>` (not part of this increment).
- [x] 5.6 Odometry origin with PX4 SITL (design D9): with `sim_odom_origin` = `start` PX4's gz_bridge (world pose) and the VO bridge (`/t265/odom_base`, from the start) disagreed in `vehicle_visual_odometry` and arming was blocked (measured 2026-12-09 by the driving session). Fixed the same day: the rover model's two OdometryPublisher plugins publish their odometry with covariance under their own names, so PX4 gets odometry from the VO bridge alone, as on the rover; `scripts/start_sim_session.sh` no longer passes `sim_odom_origin:=world`. Checked in the hall session: one `vehicle_visual_odometry` instance, `pos_test_ratio` 0.0002, READY, armed drive and a Nav2 goal as before (design D9).
