# Marker-free course start: task tracker

Phase A without the simulator (code, unit tests, synthetic study and
replay); phase B in the simulator with marker detection off.

## 1. Position states and prior (phase A)
- [x] 1.1 `course_map_filter`: `state_from_prior`, `base_from_state`, `rover_sigmas`, `cov_from_rover_sigmas`; gtest `PriorThroughTheLeverArm`.
- [x] 1.2 `course_position_tracker.{hpp,cpp}`: unknown / unconfirmed / confirmed and every transition; gtests `test_course_position_tracker` (17, with the pose file).
- [x] 1.3 `course_pose_file.{hpp,cpp}`: atomic write, checked read, floor sigmas, lane map hash.

## 2. course_localizer (phase A)
- [x] 2.1 `start_mode`, `start_pose`, `start_place`, `start_sigma_*`, `test_start_error`, `use_markers`, `pose_file`, `remembered_min_sigma_*`, `initial_pose_topic`, `pose_topic`, `lane_status_topic`, confirm / unconfirm / timeout parameters, `acquire_max_*` (lost limits).
- [x] 2.2 Tracker in filter mode, the old marker-only mode unchanged; labels timeout and invalid fits only for a marker-sourced position; 10 Hz odometry, pose message, pose file at standstill and shutdown; status keys.
- [x] 2.3 gtests `test_course_localizer_start` (7, the node): markers mode as before (exact status), place start unconfirmed -> confirmed, timeout to unknown with the test start error, ambiguity holds confirmation back, initial pose, labels timeout rules, pose file and remembered / auto starts.

## 3. Lane node search (phase A)
- [x] 3.1 `lane_acquire.{hpp,cpp}`: distance field, grid score, refinement (`match_to_map_from`), clustering, ridge test, cost profile; gtests `test_lane_acquire` (6).
- [x] 3.2 `lane_marking_localizer`: `course_pose_topic`, `course_pose_timeout_s`, `acquire_*`; status keys `mode`, `candidates`, `refined`, `best_fraction`, `second_fraction`, `acquire`.

## 4. Launch and script (phase A)
- [x] 4.1 `robot_bringup.launch.py`: `course_start`, `course_markers`, `course_pose_file`, `course_start_sigma`, `course_start_error`.
- [x] 4.2 `start_sim_session.sh`: `--course-start`, `--course-markers on|off`, `--course-pose-file`, `--start-pose-error`.

## 5. Proof without the simulator (phase A)
- [x] 5.1 All earlier `course_map` tests pass unchanged (164 cases; 209 results with the new ones).
- [x] 5.2 Acquisition study (D7.3, `study_lane_start acquire`): targets NOT met (middle window correct 82.1 %, false 3 of 4980); see design.md.
- [x] 5.3 Replay (D7.4, `study_lane_start replay all`): main targets met; remembered along 9.6 cm NOT met; carried cases as expected; see design.md.

## 5b. Review changes (part 1, no simulator)
- [x] 5b.1 F1 cost profile: unit error fixed; rules compared (phase A / reach / second moment), second moment chosen, applied to tracking fits too; gtests `ProfileOfAQuadraticValleyIsTheFitsVariance`, `ASecondMinimumCloseByWidensATrackingFit`.
- [x] 5b.2 F2 a marker fit replaces an unconfirmed state; gtests `AMarkerFitReplacesAnUnconfirmedPrior`, node `LabelsTimeoutDropsOnlyAMarkerPosition` (updated).
- [x] 5b.3 F3 best solution by one scan (no sort with a non-strict ordering); second = highest other matched fraction.
- [x] 5b.4 F4 driven distance from an anchor (1 cm); gtest `OdometryJitterAtStandstillIsNotDriving`.
- [x] 5b.5 F5 `test_ignore_marker_fits_after_first` after a marker fit was taken; node gtest `FirstMarkerFitCountsAfterAPrior`.
- [x] 5b.6 F6 LogInfo when the start is marker-free and lane poses are off.
- [x] 5b.7 F7 support share measured (main 1.00, remembered 0.95, carried (b) 0.00) and added (20 frames, half); gtests `ConfirmationNeedsTheSupportShare`, `LowSupportUnconfirmsAndThenLoses`, `FramesWithTooFewPointsCountForNeitherSide`, node `LaneFramesThatDoNotAgreeUnconfirm`.
- [x] 5b.8 Exact lane update through base_link (found in the replays); earlier filter tests unchanged.
- [x] 5b.9 Tracking thresholds 0.02 m / 1 deg; study and replays re-run; 218 results, 0 failures.
- [x] 5b.10 F9 same view = same measurement: tracker view anchor (`same_view_xy_m` 0.02, `same_view_yaw_deg` 1, 0 = off), filter `update_lane(..., same_view)` per direction down to the pose's own variance; status `lane_same_view`; gtests `TheSameViewAgainIsNotNewInformation`, `ABiasedViewWhileStandingMovesTheEstimateOnce`, `NewViewsWhileDrivingAreKalmanUpdatesAsBefore`, filter `TheSameViewIsNeverBelowEitherAndAddsNothingTwice`; replays re-run (design.md); 222 results, 0 failures.

## 6. Simulator (phase B, on the lead's go)
- [x] 6.1 Place start with `course_markers:=false`, true pose from Gazebo: passed in phase G (7.11); in phase B NOT passed. R1 (start error 0.10 / 0.08 / 8 deg, drift) FAILED: aliased acquisition fit at the first motion, 0.37 m along off, cross reached at the wrong place, east and bays aborted; R6 (same start, Frenet) passed 3 of 3. Numbers and open points in design.md.
- [x] 6.2 Remembered start across a session restart (R2): confirmed 0.7 s standing, 3 of 3 goals; file from a session standing at start (no drive there).
- [x] 6.3 Carried rover (file says another place) (R3): never confirmed, unknown at 19.9 s, TF stops.
- [x] 6.4 Decide the tracking thresholds: 0.02 m / 1 deg (part 1 of the review, study numbers in design.md).
- [x] 6.5 Carried (b), look-alike (R4): confirms at 1.4 s standing (wrong place), unconfirmed after 0.43 m driven, unknown 20 s later.
- [x] 6.6 Step-2 check with markers (R5): 3 of 3, no regression against step 2.
- [x] 6.7 R1 with the Frenet controller (R6): 3 of 3, lane deviation 0.020 / 0.025 m.

## 7. Real frames (phase G, after phase B)
- [x] 7.1 Step 0: pitch hypothesis measured in the simulator and refuted (|pitch| <= 0.025 deg at the frame stamps); F10 dropped.
- [x] 7.2 Real-frame bench: lane node `frame_dump_file` (launch `lane_frame_dump`, script `--lane-frame-dump`), recordings D1 and D2a-c, `study_lane_start real / realgrid / realcal / realframe`, replay checked against the sessions (D1 within 1.5 mm, same states).
- [x] 7.3 Cause per point: one far point on an arc chord carries 93 % of the along information (D1 #151, step 0 #1443); far points carry D2a #136's wrong fit.
- [x] 7.4 G1 support covariance (`fit_support_min_points` 3, `fit_support_share` 0.03, both branches, pose unchanged); gtests `OneFarPointDoesNotCarryAlong`, `TenFarPointsStillCarryAlong`, `RealFrameOneFarPointOnAnArcChord` (fixture `test/fixtures/lane_frame_d1_151.txt`).
- [x] 7.5 G5 fit range 2.3 m ahead of base_link (`fit_max_x_m`); gtest `PointsBeyondTheRangeAreNotUsed`; 2.2 m not taken (synthetic widest window -2.1 points).
- [x] 7.6 G3 branch thresholds decided on the bench and the study: 0.02 m / 1 deg kept; `tracking_first` in the code, off.
- [x] 7.7 F11 support streak (5) and widening by the start sigmas; gtests `AStreakOfRefusedFramesUnconfirmsAndWidens`, `AWrongTightStateRecoversOnTheStreak`, node `LaneFramesThatDoNotAgreeUnconfirm` (updated); injection bench in design.md (2.55 s at the drive start, above the 2 s target).
- [x] 7.8 F12 pose file only after >= 5 accepted and no refused lane frame since the stop (also the shutdown write; no lane condition with markers); gtest `PoseFileOnlyOnSolidGround`, node `PoseFileAtStandstillThenRememberedStart` (updated).
- [x] 7.9 F13 start script reports the localizer's position and source when the start is not the markers.
- [x] 7.10 Bench (45 start errors on D1, D2a-c) and synthetic study before / after the chosen set: no jump, no fallback, study within 1 point; `colcon test` course_map 229 results, 0 failures.
- [x] 7.11 Simulator (fresh sessions): R1 three times passed (3 of 3 goals each, no jump, never unconfirmed after the first confirmation), R2 remembered 3 of 3, R5 markers 3 of 3 (no regression), R6 Frenet 3 of 3; table in design.md.
- [x] 7.12 Dropped: G2 (profile over the whole window), G4 (selection by robust cost): the minimum is where the far point puts it; the fault is the confidence.

## 8. Review round (phase H)
- [x] 8.1 H1 pose file withdrawn once the rover leaves the place it describes (odometry beyond `remembered_min_sigma_*` from the write; a file found at start tied to the first odometry); tracker `pose_file_holds` / `pose_file_left`, node removal with INFO / WARN; gtests `PoseFileLeftOnceBeyondTheFloorSigmas`, node `PoseFileRemovedWhenTheRoverLeaves`; design.md D5, spec scenario.
- [x] 8.2 H2 member comments of `course_localizer.cpp` (`marker_fit_taken_`, `support_min_points_`).
- [x] 8.3 H3 start script: "course position confirmed by a marker fit" when `source=markers`.
- [x] 8.4 H4 pose and lane status paired by arrival order: open point in design.md (measured, not fixed).

## 9. Support count without a shared flag (phase I)
- [x] 9.1 I1 tracker: a lane pose counts its own frame (`support_entry` in `lane_pose`, gate-accepted / refused, whatever its points; `count_lane_support`, off without `lane_status_topic`); `lane_frame(had_pose, ambiguous, t, enough_points)` counts only frames without a pose; `accepted_since_frame_` removed.
- [x] 9.2 I1 node: `on_lane_status` from the lane node's cumulative `frames` and `published` (one new frame without a pose -> refused with enough points; several -> the last only when none gave a pose, the others frames only); lane node unchanged.
- [x] 9.3 gtests: tracker `APoseCountsItsFrameWhateverItsPoints`, `OrderOfPoseAndFrameReportDoesNotMatter` (pose then frame, frame then pose, two frames per status: same window, stop counters, position, state); node `StatusBeforePoseCountsEveryFrameOnce`, `StatusCoveringTwoFramesCountsBothPoses` (both fail on the code before I1), `MarkersModeLanePosesMakeNoSupportEntries`; all lane_frame call sites updated; study adapted.
- [x] 9.4 Bench (45 start errors on D1, D2a-c) and replays (main, remembered, carried a and b) against a build of the code before I1: identical.
- [x] 9.5 Simulator: run 1 (R1 settings + pose file) and run 2 (no test settings, pose file, standing 3 min, forward test, goal cross); results in design.md.
- [x] 9.6 I2 (offline): sigma along of the 588 moving tracking fits of H5, in design.md.

## 10. No time drift while the odometry stands (phase J)
- [x] 10.1 J1 filter `set_time_drift(bool)` (default on; off: `predict` advances the clock and adds nothing, so do the updates); tracker `odometry()` turns it off after `standstill_s` (2 s) within 5 mm / 0.3 deg of the standstill anchor (the pose file's detector), on at the first tick beyond it; no new parameter; markers mode the same; comments in the filter and tracker headers and the node.
- [x] 10.2 Tests written first, failing on the code before J1: tracker `StandingThreeHoursKeepsTheSigmas`, `AStreakAfterThreeHoursStandingIsNotLost`, `RememberedAfterThreeHoursStandingConfirms`, `StandingWithNoLineInViewStaysConfirmed`, `TimeNoiseStopsAfterTheStopAndStartsWithTheDrive`, `CreepingOdometryKeepsTheTimeNoise` (2 mm/s part); `MovingKeepsTheTimeAndDistanceNoise` passes before and after (guard); filter `TimeDriftOffAddsNothingAndKeepsTheClock`; node `StandingDoesNotGrowTheSigmasNorLoseTheRememberedStart`. course_map 245 tests, 0 failures.
- [x] 10.3 Bench (45 start errors on D1, D2a-c) and replays against the code before J1: no outcome changed; final errors that moved more than 1 mm / 0.05 deg listed with the reason in design.md (D1 ends standing; replay main).
- [x] 10.4 Simulator: S1 standing (covariance constant; before 9.0e-6 m^2/s); S2 the R1 run with 120 s standing before the drive: every condition met except "0 lane poses refused", which was the lead's mistake (1 gate refusal of a bad lane pose at a turn; the same spots and filter sigmas as before J1); the lead's own run leadV3; S3 the pose file after long standing holds the stop's sigmas and the remembered restart confirms in 1.3 s; S4 markers regression equal to R5. Results in design.md "Phase J".
- [x] 10.5 design.md "Phase J", spec (standing rule, scenarios "Standing for hours" and "Remembered start after a long stop").
