## Context

`course_localizer` gives `course -> map` from RTAB-Map's marker landmarks;
with lane poses on (`add-lane-marking-localization`) a filter on
`course -> odom` takes the marker fits and the lane poses of
`lane_marking_localizer`. The filter starts only at a marker fit, and the
lane node's fit has a narrow basin (correction limits 0.15 m and 6 deg, 5
Gauss-Newton rounds, weak prior 0.5 m / 10 deg), so the lines cannot find a
position that is decimetres off. This change starts the position from a
prior (a place, a pose, the remembered pose, an operator tool), widens the
lane node's search to the uncertainty of that prior, and says how far the
position is backed.

Phase A (this document): code, unit tests and measurements without the
simulator. Phase B: the same in the simulator with marker detection off.
Phase G: real frames recorded in the simulator, the cause of phase B's
R1 failure and the fixes (support covariance, fit range, support streak,
pose file on solid ground).

## Goals / Non-Goals

Goals: a position without markers that the lines confirm; honest states for
consumers; a remembered pose across restarts; defaults unchanged.

Non-goals: refusing lane goals while unconfirmed (a later item for the
scenario runner: lane goals are NOT refused while unconfirmed); a global
search over the whole course (the window never exceeds 0.5 m / 25 deg); a
heading error near 180 deg on a symmetric two-lane road cannot be told from
lines (limit).

## Decisions

### D1. Three position states (CoursePositionTracker)

`course_map/course_position_tracker.{hpp,cpp}`, no ROS: owns the
`CourseMapFilter` and the rules, so the node, the unit tests and the replay
study run the same code.

- prior -> `unconfirmed`; a valid marker fit -> `confirmed`; it replaces
  the state unless the position is already confirmed (then covariance
  intersection as before), so a wrong remembered pose plus one marker fit
  is the fit, not a position between the two;
- `unconfirmed -> confirmed`: at least `confirm_min_lane_poses` (5) lane
  poses accepted since the prior, none of the last 5 lane outcomes
  ambiguous, sigma across <= 0.03 m and sigma yaw <= 1.5 deg (along is
  reported, not required), and of the last 20 counted lane frames (see
  "Counting" below; a frame without a pose counts only with enough points
  for a fit, >= 40 after occlusion) at least half gave an accepted lane
  pose;
- `confirmed -> unconfirmed`: sigma across > 0.08 m, or no lane pose and no
  marker fit over 4.0 m of driving, or a full window of 20 such frames with
  less than half accepted (`support_window`, `support_min_share`; measured
  below: normal driving >= 0.95, a rover carried to a look-alike straight
  0.00 once it drives on), or the last `support_streak` (5) counted lane
  frames all without an accepted lane pose (phase G, F11: a
  wrong state with a small sigma refuses every good fit after it while the
  share stays above half for 20 frames); backing must then be earned again
  (the count restarts). On the two support rules (not on sigma across or
  distance) the state covariance is widened once by the start sigmas
  (0.10 m along and across, 10 deg, rover frame; the localizer's
  `start_sigma_*`), and the next lane pose is a new view, so the good fits
  pass the gate again;
- `unconfirmed -> unknown`: a sigma beyond half the largest search window
  (0.25 m, 12.5 deg), or `confirm_timeout_s` (20 s) after a prior with at
  least 5 lane frames and no lane pose accepted, or 20 s of such frames
  arriving with the accepted share below half ("the position does not
  agree with the lines in view"). Frames with too few points count for
  neither side.

Sigmas are those of the rover's pose (H P H^T) along and across its
heading. `state=initialised` if and only if confirmed.

How the node learns "images arriving" and "ambiguous": from the lane node's
latched status (`frames` counter and the new `acquire` key) on
`lane_status_topic` (empty = off: then no timeout rule and no ambiguity
flags). Ambiguous frames publish no pose, so the flag cannot travel with the
pose message.

Counting (phase I, I1): pose and status are two topics with no order
between them, and one status can cover several frames (the status queue
has depth 1), so nothing is paired by arrival. A lane pose counts its own
frame when the tracker handles it: gate-accepted -> an accepted entry,
gate-refused -> a refused entry, whatever the frame's point count. A
status counts only the frames without a pose, from the lane node's
cumulative `frames` and `published`: one new frame and no new pose -> a
refused entry if its `points` >= `support_min_points` (40), else neither
side; one new frame with a pose -> nothing (its pose counted itself);
several new frames and no new pose -> the last as one frame without a
pose, the others as frames only; several with a pose -> frames only.
Every new frame counts for the timeout rules; `acquire=ambiguous` marks
the last frame (an ambiguous search publishes no pose). A pose the node
drops before the tracker (wrong frame id, no TF at its stamp) counts for
neither side. Without `lane_status_topic` (markers mode) lane poses make
no support entries (`count_lane_support` off): the support window stays
empty as before. The stop counters of the pose file (D5) are the same
entries. Before phase I an accepted pose set a flag that the next status
consumed: a status handled before its own pose (the executor serves the
status subscription first; it is created first) counted its frame as
refused and handed the pose to the next frame, and of two statuses
coalesced into one message the first consumed the flag and the last
counted as refused.

Motion noise: only from `odometry()` (10 Hz timer with the newest
odom -> base); `lane_pose()` does no motion step, so distance is not counted
twice. Before, the node added it at each lane pose with the odometry at the
image stamp; the total is the same. The driven distance (motion noise and
the 4 m rule) is counted from an anchor: only when the odometry is more
than 1 cm from it (`motion_step_m`), so odometry jitter at standstill is
not driving (1 mm per tick would be 4 m in 400 s).

Time noise (`q_xy`, `q_yaw` per second, phase J): only while the odometry
moves. Once the odometry has stood within 5 mm and 0.3 deg of its anchor
for `standstill_s` (2 s; the pose file's stop detector), `odometry()` turns
the filter's time term off (`set_time_drift`); the filter's clock runs on,
and the first tick beyond the anchor turns it on again.

The test setting `test_ignore_marker_fits_after_first` ignores marker fits
once one went into the tracker (not once the position is known: a prior
made it drop the first fit too).

### D2. Where the first position comes from

`start_mode` markers (default) / place / pose / remembered / auto;
`start_pose` [x, y, yaw_deg] (the launch file resolves a place name);
`start_sigma_xy_m` 0.10, `start_sigma_yaw_deg` 10; test setting
`test_start_error` [along, across, yaw_deg] added to the start prior and
shown in the status. `/course_localizer/initial_pose`
(PoseWithCovarianceStamped in the course frame; all-zero covariance = the
default sigmas) sets a new prior at any time. A prior enters the filter at
the next odometry tick that has odom -> base in TF (it waits for TF).

The filter runs ("filter mode") when lane poses are on, start_mode is not
`markers`, or `use_markers` is false. Otherwise the node is exactly as
before (lane off, markers): no filter, no new subscriptions, the same
status string (tested). `use_markers` false: no labels subscription at all.
With markers in use, an invalid fit or the labels timeout drops only a
marker-sourced position (as before); a position from a prior stays.

Deviation from the brief: `initial_pose` is not listened to in the old
marker-only mode (lane off, start_mode markers): that mode has no filter and
no odometry; keeping it exactly as before wins.

### D3. Prior into the filter

`state_from_prior(prior, Sigma, q)`: T = prior * q^-1; covariance
H^-1 Sigma H^-T with H the lane update's Jacobian at T, so a lane pose right
after the prior sees exactly Sigma as H P H^T (test
`PriorThroughTheLeverArm`: 5 m of lever arm, round trip exact to 1e-12,
first lane update weighed against the prior). `base_from_state` is the way
back. `/course_localizer/pose`: base in course with H P H^T, 10 Hz while
not unknown.

Lane update (found in the review's replays, not in the brief): x += K y
moves base_link by H dT only to first order; a large yaw correction also
shifts it by (1 - cos dyaw) times the lever arm (8 deg at 3.2 m: 3 cm),
which the update then reports with a sigma of millimetres; the next 16
frames of the main replay were rejected by the gate. `update_lane` now
moves base_link by H dT and takes T from it exactly (the earlier filter
tests pass unchanged).

Same view = same measurement (F9, the lead's review after part 1). Standing
at `start`, the lane fits of frame after frame carry the same error (the
same chords, the same far points), and the Kalman update fused them as if
independent: the remembered case summed a bias of one sign to 6.5 cm along
with a sigma that kept shrinking. The tracker keeps the odometry of the
last lane pose fused as a new view; a lane pose within `same_view_xy_m`
(0.02) and `same_view_yaw_deg` (1) of it is the same view again: the same
Mahalanobis gate, then not the Kalman update but, in each direction of the
simultaneous diagonalisation of P and the pose's covariance (state
space), nothing where the state is the more precise and the smallest step
that brings the variance down to the pose's own where it is not (gain
(d - 1) / (d + 1), d = the state's variance in units of the pose's). So a
repeated view never takes the covariance below its own and never moves the
state where the state is already better; the anchor moves only on a new
view, so a creeping rover still gets a Kalman update every 2 cm. It counts
as accepted for confirmation and the support share; 0 = off; status key
`lane_same_view` (count). Deviation from the lead's suggestion (covariance
intersection through `update_fit`): one weight for all three axes failed
the unit test, along moved 21.9 mm instead of under 15 (8.8 mm without the
time noise) and sigma along grew 0.049 -> 0.077 m: the time noise on the
tight axes (across, yaw) pulls the weight below 1 and every partial fusion
takes a share of the biased along. Taking the pose outright where it is
more precise (gain 1, one-dimensional covariance intersection) made the
state follow each frame's noise, and along with it where a direction mixes
in a little along (main replay: along at the start drifted 0.095 -> 0.122 m
while standing).

### D4. Search as wide as the uncertainty (lane_acquire)

`course_map/lane_acquire.{hpp,cpp}`, used by `lane_marking_localizer`.
Tracking (sigma xy <= 0.02 m and yaw <= 1 deg, or no pose message within
1 s) is `match_to_map` as before (test `SmallUncertaintyIsTodaysSingleFit`)
followed by the support covariance of step 8 and the cost profile of
step 7. Both branches use only points up to `fit_max_x_m` (2.3 m) ahead of
base_link (phase G, G5; the detector reaches about 2.4 m). The thresholds were 0.04 m / 2 deg
in phase A; 0.02 m / 1 deg gives fewer false results (measured below).
Acquisition:

1. Window +-2.5 sigma per direction in the rover frame (at most 0.5 m,
   25 deg); grid steps 0.10 m along, 0.06 m across, 3 deg.
2. Coarse score of every grid pose: 80 thinned points, kernel
   1 - (d / 0.05 m)^2 on a distance field (1 cm cells, distances in mm up to
   0.25 m, one raster per paint; 25 ms to build for the hall).
3. Local maxima (plateaus allowed) at least half the best score; every
   maximum refined (up to 24) with `match_to_map_from` (start at the seed,
   weak prior and correction limits relative to the stack's prior, limits
   relaxed to the window, 15 rounds, at least 40 points and 60 % on lines).
4. Solutions outside the searched box plus one step are not used (the
   search cannot tell whether another lies beyond).
5. Clustering by Mahalanobis distance (chi2 3 dof 99 %, or within 1 cm and
   0.3 deg); the representative of a cluster is the fit that converged, then
   the lower robust chi2 per point. Best across clusters: matched fraction
   (0.02), then RMS (2 mm), then nearest the prior, by one scan against the
   current best (the tolerance bands make it no strict weak ordering, so no
   sort); the second is the other solution with the highest matched
   fraction.
6. Uniqueness: another solution within 0.10 in matched fraction is either
   on the same ridge (share of points within 2.5 cm of a line stays within
   0.10 at 1/4, 1/2, 3/4 of the way: one solution, covariance widened by
   d d^T) or a second place; a second place more than 0.10 m across or
   3 deg away is `ambiguous` (no pose).
7. Cost profile along the weakest direction v of the covariance (yaw at
   1 m per rad; lambda = its variance there), in both branches: steps of
   h = min(2 cm / 0.5 deg, sigma / 2), at most 40 nominal steps of reach a
   side; robust cost of the points (Huber, the gate as cap) relative to the
   fit; weights w_k = exp(-delta cost_k / (2 s)) with s = the factor the
   matcher put on its own covariance (reduced chi2 x covariance_scale), a
   side ending where the exponent passes 12.5 or the pose leaves the
   searched box (acquisition only); var = h^2 sum k^2 w_k / sum w_k. Widened
   to var along v when var > 1.2 lambda (a quadratic valley gives lambda
   back: test `ProfileOfAQuadraticValleyIsTheFitsVariance`; a second minimum
   1 cm away widens: `ASecondMinimumCloseByWidensATrackingFit`); skipped when
   lambda already exceeds a flat profile's (h K)^2 / 3. Phase A's version
   compared dir^T C dir = h^2 lambda with a variance in steps^2 (a unit
   error) and so added (reach h)^2 / 11.345 on top of lambda.
8. Support covariance (phase G, G1), on every valid fit before step 7
   (acquisition: on the best solution before the ridge widening): the
   information H of the fit at its pose (the matcher's association within
   the gate, Huber weights, the weak prior), its weakest direction v (yaw
   at 1 m per rad), the m points with the largest w_i (J_i v)^2 left out,
   the weakest direction of the rest, and again the m largest among all
   points; reported covariance = inv(H without them) x the matcher's scale.
   m = max(`fit_support_min_points` 3, `fit_support_share` 0.03 x matched
   points). The pose is unchanged; only what it claims to know along its
   weakest direction must rest on more than m points. Tests
   `OneFarPointDoesNotCarryAlong`, `TenFarPointsStillCarryAlong`,
   `PointsBeyondTheRangeAreNotUsed`, `RealFrameOneFarPointOnAnArcChord`
   (fixture `test/fixtures/lane_frame_d1_151.txt`, the real frame of the
   cause below).

Measured basin of the fine fit (paint as laid, noise model below): across
+-0.06 m 90-93 %, along +-0.10 m 86-88 %, yaw +-3 deg 90-93 %, cell corners
of 0.10/0.06/3 deg 89.3 %. Steps 6 and 7 came from the failures of the
first versions (see Measurements): fits that ran out of rounds on the slope
of the arc valley and won the "nearest the prior" tie, a seed next to the
truth skipped as "explained" by a wrong solution, and several shallow
minima along the rotation about an arc's centre.

### D5. Remembered position

`course_map/course_pose_file.{hpp,cpp}`: YAML (format, course, map_hash,
x, y, yaw_deg, three sigmas, wall_time), written to a temporary file and
renamed; written once per stop (confirmed and 2 s still) and at shutdown
while confirmed; with `lane_status_topic` (marker-free start) both only
when since the stop at least `pose_file_min_lane_frames` (5) counted
lane frames (D1, "Counting") gave an accepted lane pose and none counted
as refused (phase G, F12: R1 wrote a wrong pose at a stop while still confirmed;
with markers there are no lane frames to count, so no lane condition).

The file is true only while the rover stands where it was written (phase
H, H1). Once the odometry is more than `remembered_min_sigma_xy_m`
(0.05 m) or `remembered_min_sigma_yaw_deg` (3 deg) from the odometry at
the write, the node removes the file ("pose file ... removed: the rover
left the place it describes"; WARN when the removal fails); those are the
floor sigmas of the remembered prior, so inside them the file is still a
valid prior. A file found at start (any start mode, valid or not) is tied
to the first odometry the node gets in the same way. The next stop on
solid ground writes it again; the shutdown write is unchanged. An
odometry jump (a VIO restart) counts as leaving: the safe side. Why:
without it the file of the previous stop stayed on disk while the rover
drove on (the lead's run: 19 s and 4.9 m), and a power cut while driving,
a shutdown within 2 s of stopping or one refused frame at a stop (F12:
no write for that stop) left the pose of another place for the next
`remembered` start, which on a look-alike stretch confirms while standing
(carried case b). Tracker: `pose_file_holds(q)` and `pose_file_left()`
(true once); tests `PoseFileLeftOnceBeyondTheFloorSigmas`, node
`PoseFileRemovedWhenTheRoverLeaves`. Not watched in the marker-only mode
without the filter (lane poses off, markers start), which neither reads
nor writes the file. Read: every key, finite numbers, format 1, no negative
sigma, course name and FNV-1a hash of the semantic map parameters must
match. Prior sigmas = max(file, 0.05 m / 3 deg).

Limit: "confirmed" means the position agrees with the lines in view. It is
not proof against a rover carried to a place that looks the same (another
straight, the next bay): measured below (carried case b).

### D6. Launch and script

`course_start` (markers | place:<name> | pose:<x>,<y>,<yaw_deg> |
remembered | auto), `course_markers` (false: RTAB-Map gets the empty marker
parameters `empty_overrides.yaml` instead of the generated
`rtabmap_markers.yaml` - the only way tag detection reaches RTAB-Map - and
`use_markers` false), `course_pose_file` (empty = off; with remembered/auto
`~/.ros/course_map/<course>.pose.yaml`), `course_start_sigma`, test
setting `course_start_error`. Only when the start is marker-free does the
lane node get `course_pose_topic` and the localizer `lane_status_topic`, so
with the defaults the lane node only tracks, as before.
`start_sim_session.sh`: `--course-start`, `--course-markers on|off`,
`--course-pose-file`, `--start-pose-error`, `--lane-frame-dump` (lane node
`frame_dump_file`: every frame's points, prior, uncertainty and result, for
the real-frame bench). With a start other than the markers the script
reports what `/course_localizer/status` says (confirmed by the lane lines /
from the start, not yet confirmed / unknown, and the source) instead of
"course -> map is known (two markers seen)" (phase G, F13).

## Measurements (phase A, no simulator)

The tables of this section are phase A's (profile with the unit error,
tracking below 0.04 m / 2 deg); the numbers after the review's changes are
in "After the review" below.

Tool: `test/study_lane_start.cpp` (built with the tests, not run by ctest)
on the hall's generated course files (`test/study_lane_start_prep.py`).
Synthetic views (`test/lane_synth.hpp`): the paint as laid (lane map
polylines) sampled every 5 mm, within the camera's field and 2.2 m, 3 cm
floor cells as the detector, occlusion at the true pose; noise chosen to
match the simulator's measured floor points: core N(0, 1.4 mm + 0.6 mm/m),
tail 3 % + 6 %/m uniform 0.5-3 cm, 0.7 % at 5-10 cm, 3 % false points.
Over the 249 views: median 1.8 mm, 95 % 2.1 cm, > 5 cm 0.74 % (simulator:
1.8 mm, 1.99 cm, 0.7 %); line points per view median 166, min 82 (all >= 40).
The matcher uses the semantic map as the node does.

### Acquisition (D7.3): 249 route graph nodes x 20 draws per window

Correct = across <= 2 cm and yaw <= 1 deg; unresolved = no pose (ambiguous
or no fit); false = published and beyond 4 own sigmas and beyond 3 cm or
2 deg; other = neither (in brackets: of those, the fit's own 2 sigma says
> 2 cm or > 1 deg); "ceiling" = correct where the fit from the true pose
itself is correct.

Middle window (0.20 m, 0.15 m, 10 deg):

| kind | n | correct | unresolved (ambiguous) | false | other (says so) | ceiling | along err p95 | along err/sigma p95 | ms median/p95/max |
|---|---|---|---|---|---|---|---|---|---|
| start | 20 | 100.0 % | 0.0 % | 0 | 0.0 % | 100.0 % | 0.132 m | 0.44 | 0.6/1.1/1.2 |
| straight | 640 | 82.5 % | 5.6 % (5.6) | 0.16 % | 11.7 % (11.7) | 94.1 % | 0.072 | 1.22 | 0.7/1.7/2.6 |
| arc | 1860 | 67.0 % | 17.2 % (17.1) | 0 | 15.9 % (15.8) | 70.9 % | 0.059 | 1.05 | 0.8/1.7/2.9 |
| approach | 720 | 97.2 % | 0.1 % (0.0) | 0 | 2.6 % (2.6) | 97.2 % | 0.007 | 1.92 | 0.5/1.0/2.4 |
| junction | 1480 | 91.8 % | 0.9 % (0.9) | 0 | 7.3 % (7.3) | 92.4 % | 0.026 | 1.15 | 0.6/1.4/2.6 |
| bays | 260 | 90.4 % | 4.6 % (4.6) | 0.77 % | 4.2 % (4.2) | 90.4 % | 0.028 | 1.76 | 0.9/1.7/2.7 |
| all | 4980 | 82.1 % | 7.7 % (7.6) | 0.06 % (3) | 10.2 % (10.2) | 85.4 % | 0.053 | 1.31 | 0.7/1.6/2.9 |

All windows, all kinds:

| window | mode | correct | unresolved (ambiguous) | false | other (says so) | along err/sigma p95 | ms median/p95/max |
|---|---|---|---|---|---|---|---|
| 0.10, 0.08, 5 | tracking (today's fit) | 85.1 % | 4.4 % (0.0) | 1.33 % | 9.2 % (9.0) | 2.38 | 0.1/0.3/0.7 |
| 0.20, 0.15, 10 | acquisition | 82.1 % | 7.7 % (7.6) | 0.06 % | 10.2 % (10.2) | 1.31 | 0.7/1.6/2.9 |
| 0.30, 0.25, 20 | acquisition | 71.1 % | 21.5 % (21.4) | 0.30 % | 7.1 % (6.9) | 1.35 | 1.2/2.4/5.2 |

Targets for the middle window: correct >= 99 % where >= 40 points: NOT
MET (82.1 %; every view has >= 40 points). False = 0: NOT MET (3 of
4980). Where and why:

- Arcs (67 % correct, 17 % ambiguous, 16 % honestly imprecise): rotation
  about the arc's centre is nearly unobservable in one frame; the fit from
  the true pose itself reaches 1.6 deg yaw error (the 1 deg criterion
  fails there), and distinct shallow minima 2-4 deg apart along that
  valley are reported as ambiguous when the fit between them drops.
- Junction mouths: across is not observable (own sigma 0.5 m): imprecise
  and reported as such.
- False 1: straight 87 (2.39, 1.80, -1 deg) next to an arc: a valley
  minimum 4.6 deg off with sigma 1.0 deg after widening.
- False 2: bays 217 (-1.85, 2.20, 180 deg), 2 draws: a converged minimum
  0.12 m along and 2.9 deg off with a better matched fraction than the
  truth (0.965 vs 0.960) and sigma along 7 mm; the coarse grid has a single
  maximum there, so the truth is never refined.
- The target is out of reach of a single frame with this criterion: the
  narrow window, which is today's tracking fit, gets 85.1 % with 1.33 %
  false.

Failed attempts (all in the notes with numbers): the matcher on the paint as
laid instead of the semantic map (6.0 % false); 15 GN rounds alone (0.38 %
false); coarse score tolerance 3 cm (12 false) or 4 cm (5 false) instead of
5 cm; more score points or a lower seed ratio (no change).

Proposal from the measurement (not applied, brief defaults kept): tracking
thresholds 0.02 m / 1 deg instead of 0.04 m / 2 deg. A 2 deg sigma means a
5 deg window, where the fine fit's basin is 84-86 %; the narrow window
through acquisition gives 88.7 % correct and 0.10 % false instead of
85.1 % / 1.33 %.

### Replay (D7.4): tracker + search, no ROS

Odometry drift 1.02 / 0.3 deg/m (odom_drift.hpp), views every 0.2 s,
odometry to the tracker at 10 Hz, 0.3 m/s, 3 s stops at goals, no markers.

| case | confirmed after | error after confirmation (95 % / max) | fell back | unknown |
|---|---|---|---|---|
| main: start + (0.10 along, 0.08 across, 8 deg), sigmas 0.10 m / 10 deg; start -> goal_cross -> goal_east -> goal_bays, 20.6 m | 4.5 s, 0.45 m | across 2.8 / 5.0 mm, along 1.09 / 1.64 cm, yaw 0.32 / 0.46 deg | never | never |
| remembered: main's end pose from the file, 0.05 m / 3 deg; goal_bays -> start, 8.4 m | 1.1 s, standing | across 4.5 / 6.7 mm, along 9.6 / 9.8 cm, yaw 0.46 / 0.61 deg | never | never |
| carried (a): file says goal_cross, rover at start | never | - | - | at 20.1 s (100 frames, no lane pose) |
| carried (b): file says start, rover on the parallel top straight 4.0 m across | 1.3 s, standing | across 4.0 m (wrong place) | never within 4.2 m | never |

Targets (main): confirmed before 1.0 m MET (0.45 m); across 95 % <= 1 cm
MET; along 95 % <= 4 cm MET; never unknown MET. Remembered: along NOT MET
(9.6 cm): on the route along stays within 3.6 cm; the error comes standing
at the end at place `start`, where single tracking fits (today's
`match_to_map`, unchanged) give along errors of 0.13-0.17 m with own sigma
17-26 mm in some frames (association flips at line ends) and the filter
takes them; the replay's frames at standstill have independent noise, real
ones do not. Carried (b) is the known limit of D5; driving on, the tracking
fits are rejected (correction > 0.15 m) but a few accepted ones reset the
unsupported distance, so it is still confirmed after 4.2 m.

Unit tests (phase A): `test_course_position_tracker` (17), `test_lane_acquire` (6),
`test_course_map_filter` +1, `test_course_localizer_start` (7, the node);
the 164 earlier cases pass unchanged (209 results in all).

### After the review (part 1, no simulator)

Profile rules on the acquisition study (all kinds, 4980 per window; err /
sigma over the published results, along / across / yaw; > 3 sigma = on any
axis; a Gaussian gives p95 1.96, p99 2.58, about 0.8 % beyond 3 sigma on one
of three axes):

| window | rule | correct | unresolved | false | other | err/sigma p95 | err/sigma p99 | > 3 sigma | ms median / max |
|---|---|---|---|---|---|---|---|---|---|
| 0.10, 0.08, 5 (tracking 0.04/2) | (a) phase A | 85.1 % | 4.4 % | 1.33 % | 9.2 % | 2.38 / 2.04 / 2.17 | 5.62 / 3.41 / 5.15 | 3.17 % | 0.08 / 0.67 |
| | (b) reach | 85.1 % | 4.4 % | 0.48 % | 10.0 % | 1.81 / 1.79 / 1.79 | 2.51 / 2.33 / 2.65 | 0.90 % | 0.26 / 1.82 |
| | (c) moment | 85.1 % | 4.4 % | 0.30 % | 10.2 % | 1.72 / 1.69 / 1.75 | 2.38 / 2.26 / 2.42 | 0.57 % | 0.33 / 2.02 |
| 0.10, 0.08, 5 (tracking 0.02/1) | (a) | 88.7 % | 0.0 % | 0.10 % | 11.1 % | 1.31 / 1.56 / 1.41 | 2.14 / 1.84 / 1.82 | 0.14 % | 0.25 / 1.63 |
| | (b) | 88.7 % | 0.0 % | 0.14 % | 11.1 % | 1.67 / 1.77 / 1.74 | 2.33 / 2.16 / 2.08 | 0.14 % | 0.35 / 1.73 |
| | (c) | 88.7 % | 0.0 % | 0.12 % | 11.1 % | 1.67 / 1.68 / 1.72 | 2.34 / 2.16 / 2.12 | 0.12 % | 0.43 / 2.27 |
| 0.20, 0.15, 10 | (a) | 82.1 % | 7.7 % | 0.06 % | 10.2 % | 1.31 / 1.53 / 1.43 | 2.33 / 1.79 / 1.82 | 0.11 % | 0.39 / 2.80 |
| | (b) | 82.1 % | 7.7 % | 0.10 % | 10.2 % | 1.67 / 1.73 / 1.73 | 2.33 / 2.16 / 2.10 | 0.13 % | 0.46 / 2.25 |
| | (c) | 82.1 % | 7.7 % | 0.10 % | 10.2 % | 1.58 / 1.67 / 1.69 | 2.20 / 2.00 / 2.09 | 0.11 % | 0.54 / 2.11 |
| 0.30, 0.25, 20 | (a) | 71.1 % | 21.5 % | 0.30 % | 7.1 % | 1.37 / 1.59 / 1.45 | 2.33 / 2.12 / 1.84 | 0.56 % | 0.70 / 3.68 |
| | (b) | 71.1 % | 21.5 % | 0.44 % | 6.9 % | 1.63 / 1.73 / 1.72 | 2.34 / 2.17 / 2.08 | 0.56 % | 0.76 / 3.70 |
| | (c) | 71.1 % | 21.5 % | 0.44 % | 6.9 % | 1.57 / 1.65 / 1.68 | 2.25 / 2.16 / 2.09 | 0.56 % | 0.82 / 4.25 |

Without any profile the middle window has 0.24 % false, p99 3.17 / 2.48 /
2.77 and 1.26 % beyond 3 sigma.

Chosen: rule (c), the best calibrated (inside the Gaussian values on every
axis and window, lowest tails; (a) is too wide, p95 1.3-1.6, and hid two
false results; (b) has p99 2.51 / 2.65 and 0.90 % beyond 3 sigma in the
tracking branch). Tracking thresholds 0.02 m / 1 deg (lowest false in the
narrow window, 0.12 % vs 0.30 %, then the higher correct share, 88.7 % vs
85.1 %; max 2.3 ms). Middle window with the chosen setting: 82.1 %
correct, 7.7 % unresolved, 0.10 % false (5 of 4980: straight 87 and bays
217 x2 as in phase A; arc 247 (-2.74, -2.19, -3 deg) x2, 0.42 m along off
with sigma 0.07 m: the valley between the arc and the straight is curved,
the straight profile leaves it), 10.2 % other. The targets (correct >= 99 %,
false = 0) stay NOT MET.

Replays with the chosen setting (and the exact lane update, the support
rule, the driven-distance anchor):

| case | confirmed after | error after confirmation (95 % / max) | fell back | unknown |
|---|---|---|---|---|
| main | 1.1 s, standing (0.00 m) | across 2.7 / 5.0 mm, along 1.74 / 6.27 cm, yaw 0.44 / 0.62 deg | never | never |
| remembered | 1.1 s, standing | across 4.2 / 6.5 mm, along 6.5 / 7.0 cm, yaw 0.49 / 0.58 deg | never | never |
| carried (a) | never | - | - | at 20.1 s (100 frames, no lane pose) |
| carried (b) | 1.1 s, standing, 4.0 m across off | across 4.0 m | unconfirmed after 0.83 m of driving (9 of 20 frames accepted) | not within the 17 s left of the run |

Main targets all MET (confirmed standing; the along error at that moment
is 6.3 cm, along is not required for confirmation). Main: 418 frames (18
in acquisition), tracking 0.38 ms median / 1.28 ms max, acquisition 0.27 /
0.92 ms.

Support share (frames with >= 40 points, windows of 20): main min 1.00,
remembered min 0.95, carried (b) min 0.00 (median 1.00: the look-alike
straight agrees until the rover drives into the junction). Before the exact
lane update main's minimum was 0.15 (the start transient above), which
would not have separated them.

Remembered case at `start` (study `diag`, 40 views): the along information
of a view there comes from 0.2-0.8 points per view at the far end of the
view (2.4-2.6 m ahead) on the first chords of the arc (semantic segments
(0.10, -1.60)-(0.20, -1.59) and (0.20, -1.59)-(0.29, -1.56)); a tail error
on that point moves the fit 0.12-0.17 m along with a local sigma of
26-120 mm, while the robust cost along the heading is nearly flat over
-0.10..+0.14 m. Rule (c) widens those fits to sigma 0.10-0.46 m (err / sigma
<= 1.2 in all 40 views): it covers them frame by frame. The filter still
ends 6.5 cm (95 %) along off: those errors all have the same sign (the
paint's arc lies outside the chord), so they are not independent.

Unit tests after the review: `test_course_position_tracker` 22,
`test_lane_acquire` 8, `test_course_localizer_start` 9, filter +1; the 164
earlier cases pass unchanged (218 results in all).

Replays after F9 (same view, D3). The replay's images at standstill have
independent noise (an average of them is better than one); the variant
"frozen" repeats the first image's noise while the rover stands (`replay
... frozen_standing 1`), closer to a camera that sees the same scene:

| case | confirmed after | error after confirmation (95 % / max) | along standing at the end | same-view poses | fell back | unknown |
|---|---|---|---|---|---|---|
| main | 1.1 s, standing | across 2.7 / 5.0 mm, along 1.84 / 9.71 cm, yaw 0.52 / 0.61 deg | 0.09 cm | 73 of 418 | never | never |
| main, F9 off | 1.1 s, standing | across 2.7 / 5.0 mm, along 1.74 / 6.27 cm, yaw 0.44 / 0.62 deg | 0.16 cm | - | never | never |
| remembered | 1.1 s, standing | across 4.2 / 6.5 mm, along 4.27 / 4.34 cm, yaw 0.49 / 0.58 deg | 4.34 cm | 44 of 185 | never | never |
| remembered, F9 off | 1.1 s, standing | along 6.50 / 6.96 cm | 6.95 cm | - | never | never |
| carried (a) | never | - | - | 0 | - | at 20.1 s |
| carried (b) | 1.5 s, standing, 4.0 m across off | across 4.0 m | 32 cm | 129 of 138 | twice | not within the run |
| main, frozen | 1.1 s | across 3.1 / 4.7 mm, along 1.00 / 9.67 cm, yaw 0.26 / 0.47 deg | 0.04 cm | 73 | never | never |
| main, frozen, F9 off | 1.1 s | across 3.2 / 4.7 mm, along 1.06 / 8.25 cm, yaw 0.15 / 0.47 deg | 0.04 cm | - | never | never |
| remembered, frozen | 1.1 s | along 3.76 / 3.77 cm | 3.77 cm | 44 | never | never |
| remembered, frozen, F9 off | 1.1 s | along 3.80 / 3.82 cm | 3.82 cm | - | never | never |

Main targets still MET, but the figures are worse with F9 in the replay as
it was: along 95 % 1.74 -> 1.84 cm, yaw 95 % 0.44 -> 0.52 deg, along max
6.3 -> 9.7 cm. All of it comes from standing: at `start` before driving the
along error stays at the prior's 0.10 m (sigma 0.098 m reported) instead of
15 independent views averaging it to 0.06 m, and at the goal stops it stays
at the arrival value. At the goal stops F9 makes the sigmas honest: |error| /
sigma 95 % yaw 3.0 -> 2.1, across 2.0 -> 1.0. Remembered, measured: along
4.34 cm standing at `start` (6.95 cm before F9), in two parts: 3.3 cm
arrive with the rover (the odometry's 2 % scale over the last 1.4 m of
straight, where the lines give no along; sigma along 2.1 cm reported, 1.6
sigma), 0.9 cm come from the first view there; the 43 views after it add
nothing. With frozen noise F9 changes the estimates little (Kalman over
identical poses converges to that pose too) and mainly the sigmas. The
lead accepted F9 as built (per direction, gain (d - 1) / (d + 1), on by
default) after these figures.

## Measurements (phase B, simulator)

Main tree with this change (workspace build of `course_map` and
`robot_bringup`, 222 results, 0 failures), sessions by
`scripts/start_sim_session.sh` (domain 78, headless), one run per case
(n = 1). Truth: Gazebo's model pose mapped into the course frame; error =
TF course -> ackermann/base_link minus truth at the same sim time, along /
across the true heading (the frame of the reported sigmas). Drive set: a
short forward test (0.07-0.14 m), then goal_cross, goal_east, goal_bays,
controller MPPI unless said. "Moving" = speed >= 0.05 m/s.

| run | start | confirmed | standing before the first drive: error (reported sigma) | same-view poses standing | goals | error moving, 95 % / max | lane deviation 95 % / max | acquisition frames | lane ms median / max |
|---|---|---|---|---|---|---|---|---|---|
| R1 | place:start, markers off, start error 0.10 m along, 0.08 m across, 8 deg, odometry drift 1.02 / 0.3 | 1.1 s after the first lane frame, standing | along +10.07 cm (9.6), across +0.01 cm (0.2), yaw +0.046 deg (0.08); 1481 of 1481 confirmed samples within 2 sigma | 192 of 193 | FAILED: cross reached at the wrong place, east and bays aborted | across 38.3 / 38.4 cm, along 36.6 / 37.0 cm (n 266) | 0.487 / 0.495 m (cross) | 264 of 264 | 1.74 / 6.12 |
| R2 | remembered (file of a place:start session standing at start), drift | 0.7 s, standing | along -0.02 cm (10.2), across -0.02 cm (0.2), yaw +0.006 deg (0.08); 1023 of 1023 within 2 sigma | 134 of 135 | 3 of 3 | across 0.34 / 0.52 cm, along 2.18 / 4.53 cm, yaw 0.70 / 0.92 deg (n 1290) | 0.150 / 0.199 m | 153 of 398 | 1.84 / 8.07 |
| R5 | markers, first marker fit only, drift (step-2 check) | by markers | - | - | 3 of 3 | across 0.47 / 0.95 cm, along 2.16 / 3.52 cm, yaw 0.62 / 0.90 deg (n 1353) | 0.132 / 0.202 m | 0 of 455 | 2.00 / 7.87 |
| R6 | as R1, Frenet controller | 2.0 s, standing | along +9.95 cm (9.4), across -0.01 cm (0.2), yaw 0.000 deg (0.08); 1069 of 1069 within 2 sigma | 159 of 160 | 3 of 3 | across 0.36 / 0.71 cm, along 2.93 / 7.04 cm, yaw 0.82 / 0.91 deg (n 1340) | 0.020 / 0.025 m | 178 of 431 | 2.20 / 10.97 |

Step 2 with the same R5 settings (earlier run mfd3): across 0.53 / 1.49 cm,
along 2.13 / 5.40 cm, yaw 0.65 / 0.94 deg, lane deviation 0.152 / 0.201 m;
R5 shows no regression. In R1 and R6, 1 to 2 samples of the unconfirmed
phase fall outside 2 sigma at the first update (the TF sample still carries
the old state while the status already has the new sigmas).

R1 failure (log kept). At the first motion (forward test, 0.07 m driven)
one acquisition fit, 0.366 m along from the truth with sigma 0.043 m, passed
the gate and moved the estimate to +0.33 m along. My reading, not proven:
the centre line's dash pattern (period 0.40 m) gave a second solution inside
the search window (correction limit 2.5 x 0.096 m along sigma + half a grid
step = 0.30 m; the wrong fit corrected by 0.266 m), and that frame's profile
did not show it. After the update the window followed
the small sigma, and every later correct fit was refused by the lane node's
correction limit (0.27-0.39 m above 0.16-0.21 m). The support share then
did its job: unconfirmed at 89.2 s (9 of 20), unknown at 109.3 s. Two
faults beside it: the pose file was written with the wrong pose (x -1.807,
truth -2.13) at the forward test's stop while still confirmed, and Nav2
took the cross goal while the position was unconfirmed and reached it at the
wrong place (0.6 m off). Not reproduced offline: 30 synthetic views at the
failing pose (`study_lane_start at`) all gave fits within 3 sigma (sigma
along 0.09-0.16 m). R6, the same start, did not fail: its first-motion fit
said -0.149 m with sigma 0.119 m, and the along error went 10.1 -> 4.5 cm
in the forward test and below 0.5 cm 1.4 s after the cross goal started.
So 1 of 2 runs with this start error failed.

R2 is easier than the replay's remembered case: the file came from a
session that stood at start, so the 3.3 cm the replay carries in from
the drive there are not in it.

R3, carried (a) (file says start, rover at goal_cross): unconfirmed at 0 s,
unknown at 19.9 s (48 frames, no lane pose accepted); TF course ->
base_link last at 20.0 s. As expected.

R4, carried (b) (rover at start, `pose:` at the top straight, 4.0 m
across): unconfirmed at 0 s -> confirmed at 1.4 s, standing, at the wrong
place (support 0.80-0.85; same view 180 of 181) -> rover driven 0.43 m
straight from 74.0 s -> unconfirmed at 77.8 s (9 of 20) -> unknown at 97.8 s
(20 s low support). The look-alike still confirms while standing; driving
less than half a metre takes it back.

## Phase G: real frames (after phase B)

Phase B's R1 failure was not reproduced by synthetic views, so from here
on decisions rest on frames recorded in the simulator. Results with n; the
logs are kept in the session's scratch folder (not in the repository).

### Step 0: the pitch hypothesis, refuted

Hypothesis (the lead's): the rover pitches when it starts to drive, the
floor points slide along and a fit at the first motion is off along. Probe
on a standing session, three launches at 0.3 m/s for 2.5 s, Gazebo's true
pose at 124 Hz: pitch 0.0000 deg standing; per launch a nose-down peak of
-0.042 / -0.093 / -0.031 deg for 0.02-0.06 s at +0.8 to +1.2 s, and
+0.009 to +0.014 deg nose-up at the start for less than 0.1 s. At the lane
frame stamps of the first second |pitch| <= 0.025 deg (0.86 cm predicted
at the far end of the view). TF odom -> base_link carries roll / pitch
equal to Gazebo's within 0.003 / 0.005 deg. Launch 1 (from the search
branch, sigma along 0.12 m): first-motion fits +7.5 cm (sigma 18.9),
+5.5 (12.6), -11.2 (5.0), +2.3 cm (2.8) at pitch 0.0000; launches 2 and 3
(tracking branch): fit errors <= 1.8 cm. So the bad fits came from the
search branch on real frames, not from pitch. Dropped: F10 (pitch as a
fourth unknown of the fit).

### Real-frame bench

The lane node writes every frame (`--lane-frame-dump`: points with paint,
covariance and the occluded flag, prior, uncertainty, result); a probe
records odometry, Gazebo's true pose and both statuses. Recordings: D1
(place:start, no start error, drift 1.02 / 0.3, forward test + the three
goals, 509 frames) and D2a-c (R1's start: 0.10 m along, 0.08 m across,
8 deg, standing + forward test, 165 / 177 / 169 frames); step 0's
launches (285 frames, covariances from the camera model). The study's
real replay (`study_lane_start real` / `realgrid` / `realcal`) feeds the
recorded frames and odometry to `locate()` and the tracker exactly as the
nodes run them. Check against the sessions: D1 estimate minus the logged
one along p95 0.2 mm, max 1.5 mm, across max 0.63 mm, yaw max 0.010 deg,
same position states; D2a max 0.1 mm. No D2 session caught an R1-class
frame (162, 173, 164 fits).

Bench = 45 replays per recording, start error along {-0.2, -0.1, 0, 0.1,
0.2} m x across {-0.08, 0, 0.08} m x yaw {-8, 0, 8} deg. A jump is an
accepted lane pose after which the estimate is more than 0.15 m from the
truth and 0.05 m further than before it.

### Cause, per point

- Step 0's frame 1443 (launch 1, +0.88 s) and D1 frame 151 in the replay
  with R1's start (the same place): 93.1 % / 93.2 % of the along
  information (share of u^T H u along the weakest direction u) comes from
  ONE far point, (2.359, 0.604) / (2.359, 0.650) m in base_link, matched
  to arc chord segment 204; at the true pose it belongs to segment 205,
  3.65 / 3.42 cm from it. Fits -0.112 / -0.1015 m along with the
  matcher's sigma along 0.027 m (4.2 / 3.8 sigma). No point is matched at
  the truth but unmatched at the winner; the robust cost of the winner is
  lower than at the truth (37.0 / 45.8 against 49.3 / 57.4); the
  tracking fit started at the truth goes to the same place (-0.112 /
  -0.102 m). The minimum is really there: one far point decides along,
  and the covariance believes it. With G1 the sigma along of frame 151's
  fit is 0.50 m (the weak prior), the pose unchanged.
- D2a frame 136 with G1 alone (start error +0.10 m along): the wider
  window let a seed at +0.352 m converge to +0.3835 m; 80 % of its along
  information came from 5 far points (x 2.09 m on segment 204, residual
  -2 cm; 4 at x 2.387 m on segment 202, +8.4 cm). The correct solution had
  no along information and had not converged; it fell into the same
  cluster (Mahalanobis with sigma along 0.5 m), and the converged wrong
  fit became its representative. G1 left sigma 0.080 m (4.8 sigma): a
  jump. Points beyond 2.3 m ahead of base_link removed it (G5).
- The along fits still above 3 sigma (D1 #168: -1.33 cm at sigma 2.3 mm;
  #339: -0.91 cm at 1.4 mm) are moving tracking frames at 0.3 m/s whose
  information rests on many points (80 % from 51 / 57 points, the top
  point 3 %). Both errors are behind the truth; an image stamp about
  30-45 ms off the simulated truth would explain them (my reading, not
  verified). Neither G1 nor G5 can touch them.

### Real-frame calibration (fits from the logged priors, both branches)

1305 frames of D1, D2a-c and step 0 (11 without truth); |error| / sigma
of the fits, along / across / yaw the true heading:

| variant | along p95 / p99 / max, above 3 | across p95 / p99 / max, above 3 | yaw p95 / p99 / max, above 3 | sigma along after / before on well-supported fits (median / p90) | first sigma along < 3 cm before the first arc, D1 / step 0 |
|---|---|---|---|---|---|
| before (n 1293) | 1.31 / 2.22 / 6.70, 2 | 1.49 / 2.23 / 6.55, 4 | 1.85 / 2.62 / 5.74, 10 | - | 1.92 / 2.06 m |
| G1 m = 3 | 1.11 / 1.96 / 6.66, 2 | 1.48 / 2.25 / 6.27, 2 | 1.87 / 2.57 / 5.46, 9 | 1.011 / 1.175 | 1.92 / 1.96 m |
| G1 m = max(3, 3 %) | 1.04 / 1.92 / 6.62, 2 | 1.48 / 2.12 / 6.07, 2 | 1.85 / 2.52 / 5.31, 9 | 1.024 / 1.251 | 1.92 / 1.96 m |
| G1 m = 6 | 1.01 / 1.87 / 6.60, 2 | 1.48 / 1.82 / 5.97, 1 | 1.83 / 2.49 / 5.23, 9 | 1.028 / 1.281 | 1.92 / 1.89 m |
| G5 2.2 m alone | 1.57 / 2.01 / 6.83, 3 | 1.89 / 1.90 / 6.80, 4 | 2.31 / 2.32 / 6.03, 5 | 1.013 / 1.068 | 1.69 / 1.74 m |
| chosen: G1 max(3, 3 %) + G5 2.3 m (n 1292) | 1.27 / 1.92 / 6.80, 2 | 2.05 / 2.05 / 6.41, 2 | 2.48 / 2.50 / 5.72, 6 | 1.032 / 1.379 | 1.76 / 1.78 m |

"Well supported" = the 3 most informative points carry less than half of
the weakest direction (783 of 1291 fits). No m removes the last two along
fits above 3 sigma (the moving frames above). With G5 the p95 of across
and yaw rises to about 2 because many near-identical standing frames sit
at the same value; their max and the count above 3 fall. D2a-c never
come closer than 2.25 m to the arc, so they have no entry in the last
column.

### Bench before / after (45 replays each)

| recording | before: runs with a jump / fell back | G1 alone | G5 2.2 alone | F11 alone | chosen (G1 + G5 2.3 + F11) |
|---|---|---|---|---|---|
| D1 (full run) | 0 / 0, largest increase 0.047 m | 0 / 0 (0.011 m) | 0 / 0 (0.033 m) | 0 / 0 (0.047 m) | 0 / 0, largest increase 0.011 m |
| D2a | 2 / 2 | 9 / 9 | 0 / 0 | 2 / 2 | 0 / 0 |
| D2b | 2 / 11 | 0 / 0 | 0 / 0 | 2 / 11 | 0 / 0 |
| D2c | 0 / 1 | 0 / 0 | 0 / 0 | 0 / 1 | 0 / 0 |

All 45 x 4 replays confirm (D1 after 1.6 s). D1 tracker samples with
|error| / sigma above 3: before 1620 of 80640 (along 1440, across 45, yaw
135), chosen 1260 (along 1215, across 0, yaw 45). Fits above 3 sigma
along: 90 in 45 runs before and after (the two moving frames, in every
run). G5 at 2.0, 2.2, 2.25 and 2.3 m all give 0 jumps. Share of frames in
the search branch on D1: 30.2 % before, 30.6 % chosen; D2a-c are all
search (standing + forward test only).

### Synthetic study (D7.3 windows 0.10/0.08/5, 0.20/0.15/10, 0.30/0.25/20)

| variant | correct % | false % |
|---|---|---|
| before | 88.7 / 82.1 / 71.1 | 0.12 / 0.10 / 0.44 |
| G1 max(3, 3 %) | 88.7 / 82.1 / 71.1 | 0.12 / 0.06 / 0.08 |
| G1 + G5 2.2 | 88.6 / 81.0 / 69.0 | - |
| G1 + G5 2.25 | 88.7 / 81.5 / 70.1 | - |
| chosen (G1 + G5 2.3) | 88.6 / 81.6 / 70.4 | 0.06 / 0.00 / 0.04 |

The range limit costs correct results in the widest window (2.2 m: -2.1
points, beyond the 1-point limit); 2.3 m stays within it (-0.7) and
still removes D2a's jump, so 2.3 m. Replays: main and remembered
unchanged (confirmed 1.1 s, never fell back); carried (a) unknown at
20.1 s; carried (b) with 30 s more standing at the end: before unknown
at 52.4 s, F11 + G1 53.8 s, chosen 36.5 s (the widening makes the wrong
place lose sooner).

### F11 by injection (D1, start error 0.10 / 0.08 / 8 deg, one lane pose +0.27 m along with sigma 0.043 m)

| injected at | without F11 | F11 (G1 off or on, no G5) | chosen |
|---|---|---|---|
| the drive start (frame 151) | unknown 23.9 s later | unconfirmed +1.5 s, back within 5 cm after 1.95 s, confirmed +2.97 s | back after 2.55 s, confirmed again, never unknown |
| the forward test (58.3 s) | unconfirmed +5.7 s, unknown +25 s, never back | unconfirmed +3.1 s, back after 8.05 s | back after 9.75 s, confirmed again, never unknown |

The 2 s target is missed by 0.55 s with the chosen set (one accepted
wrong fit, frame 153 at +0.128 m with sigma 0.080 m, restarted the
streak) and by far after the forward test, where the rover stands 6 s
with no along information in view. Unit test
`AWrongTightStateRecoversOnTheStreak` (5 Hz, 0.3 m/s): back within 2 s,
confirmed, never unknown; without F11 not back within 2 s.

### Branch thresholds (G3): kept 0.02 m / 1 deg

On the real bench and the calibration the three choices (0.02 m / 1 deg,
0.04 m / 2 deg, tracking first) give identical results (D1 search share
30.3 %): the logged priors' sigmas are below 0.02 m or above 0.04 m. The
synthetic study with G1 decides: 0.04 / 2 correct 85.2 % against 88.7 %
in the smallest window (-3.5 points), false 0.22 % against 0.12 %,
|error| / sigma above 3 0.53 % against 0.12 %; tracking first 88.4 %
(-0.3), false 0.22 %. So 0.02 m / 1 deg stays (not the 0.04 / 2 the lead
expected).

### Dropped

- F10 (pitch as a fourth unknown): step 0 refuted the pitch.
- G2 (profile over the whole window) and G4 (selection by robust cost
  over all points): the evidence put the minimum where one far point
  puts it, with a lower robust cost than the truth; a wider profile or
  another selection would pick the same pose. The fault was the
  confidence, which G1 addresses.
- `tracking_first` (G3's third option) is in the code (`AcquireParams`,
  off), the lane node does not set it.

### Simulator with the chosen set (part D, fresh sessions)

Workspace build with G1 + G5 + F11-F13; every run a fresh session of
`start_sim_session.sh` (domain 78, headless) with the lane frame dump on;
truth, errors and drive set as in phase B. Goals were sent only while
the status said confirmed (none had to be held back). Pass for R1: 3 of 3
goals, no jump (a TF sample more than 0.15 m from the truth and 0.05 m
further than the one before), never unconfirmed after the first
confirmation.

| run | confirmed after the first lane frame | goals | after the first confirmation | error moving 95 % / max | along below 3 cm after | lane deviation 95 % / max | search frames | pose file against truth |
|---|---|---|---|---|---|---|---|---|
| R1a (as phase B's R1) | 1.1 s, standing | 3 of 3 | confirmed throughout (1910 status samples), 0 jumps, largest step 0.010 m | across 0.31 / 0.61 cm, along 2.39 / 10.55 cm, yaw 0.72 / 0.93 deg (n 1254) | 0.65 m driven | 0.124 / 0.154 m | 152 of 383 (39.7 %) | -0.09 / -0.23 cm, 0.13 deg |
| R1b | 1.4 s | 3 of 3 | confirmed throughout (1933), 0 jumps, 0.007 m | across 0.43 / 0.77, along 3.71 / 10.42, yaw 1.06 / 1.27 (n 1332) | 0.56 m | 0.121 / 0.159 m | 158 of 399 (39.6 %) | +0.04 / +0.12 cm, 0.01 deg |
| R1c | 2.1 s | 3 of 3 | confirmed throughout (1962), 0 jumps, 0.010 m | across 0.32 / 0.44, along 1.50 / 10.42, yaw 0.47 / 0.57 (n 1432) | 0.58 m | 0.121 / 0.180 m | 153 of 408 (37.5 %) | -0.08 / -0.29 cm, 0.15 deg |
| R2 remembered (file written standing at start) | 1.4 s | 3 of 3 | confirmed throughout (1971), 0 jumps, 0.010 m | across 0.37 / 0.98, along 2.44 / 3.21, yaw 0.77 / 1.13 (n 1301) | - (start error 0) | 0.144 / 0.177 m | 178 of 430 (41.4 %) | file of R2a: -0.01 / -0.04 cm, 0.02 deg |
| R5 markers, first fit only, drift | by markers | 3 of 3 | confirmed throughout (2017), 0 jumps, 0.006 m | across 0.42 / 1.12, along 2.00 / 2.38, yaw 0.63 / 0.80 (n 1471) | - | 0.146 / 0.184 m | 0 of 417 (markers mode: no covariance topic) | - (no file) |
| R6 as R1, Frenet | 1.0 s | 3 of 3 | confirmed throughout (2040), 0 jumps, 0.009 m | across 0.36 / 0.95, along 2.42 / 10.40, yaw 0.69 / 0.75 (n 1640) | 0.55 m | 0.019 / 0.024 m | 140 of 409 (34.2 %) | -0.11 / -0.22 cm, 0.13 deg |

The along maximum of about 10.4 cm in R1a-c and R6 is the start error
along (not observable while standing: confirmed with sigma along 10.1 cm,
the error within 2 sigma in every sample) until the rover has driven
0.55-0.65 m. No R1-class fit (along error above 0.15 m with a sigma below
a third of it) in 377, 393, 403 fits of R1a-c. The fits furthest outside
their sigma are again moving tracking fits behind the truth (R1a frame
333: -1.1 cm at 1 mm, 9.4 sigma; R1c: 8.4 sigma), the open point below.
R5 against phase B's R5: across 0.47 / 0.95, along 2.16 / 3.52, yaw
0.62 / 0.90, lane deviation 0.132 / 0.202 m: no regression. The pose files
were written at the stop after the bays goal (R2a: at start) within 3 mm
and 0.2 deg of the truth. The start script printed "course position
confirmed by the lane lines (start: place)" for the final session (F13).

## Phase I: support count without a shared flag

The rule is in D1 ("Counting"). Measured before the change (H4): the
final session of phase H (no test settings, standing at start, 244 of 244
frames published, 244 lane poses accepted, none refused) showed a support
share of 0.65-0.90 over full windows (n 361 + 142 status samples).

On the code before I1 the two new node tests fail: status before pose for
30 frames gives `support_share=1.00/20` but no pose file (the first
status counts its frame as refused before its pose arrives, and every
pose is then counted for the next frame); a status covering two frames
with two published poses gives `support_share=0.00/15` and never
confirms (the first frame of the pair consumes the flag, the last counts
as refused). Both pass after I1. The tracker test feeds the same frames
pose-then-report, report-then-pose and two frames per status: the same
support window, stop counters, position and state in all three.

Bench and replays against a build of the same source with the old
counting put back (only the tracker's counting differs): the 45 start
errors on D1, D2a, D2b, D2c and the replays main, remembered, carried (a)
and (b) give identical numbers (timing aside); against the phase G output
files only the detail text differs ("the last 5 lane frames gave no
accepted lane pose", without "with enough points"). Poses from frames
with fewer than 40 points, the one expected difference, changed no number
there.

Simulator (fresh sessions of `start_sim_session.sh`, workspace build with
I1; goals sent only while confirmed, none held back):

- Run 1, R1's settings (start error 0.10 / 0.08 / 8 deg, odometry drift)
  with a pose file (`step3_I1a`): 3 of 3 goals, 0 jumps (largest step
  0.010 m), confirmed in all 1846 status samples after the first
  confirmation; moving error across p95 0.35 / max 0.66 cm, along 1.95 /
  10.43 cm (the start error before the first drive), yaw 0.55 / 0.77 deg
  (n 1201); support share 1.00 in all 1855 samples (389 frames, 389
  published, 389 accepted, none refused). Pose file: written 0.4 s after
  the confirmation (C2) and at the four stops; each write within 3 of
  the file's own sigmas (along 1.02, 1.07, 0.27, 2.11, 0.35 sigma; across
  at most 1.21, yaw at most 1.34; C4'); removed 5.6-9.4 cm of path after
  each write (C3); at most 9.4 cm of path driven with a file on disk
  (C5').
- Run 2, no test settings, a pose file, standing, then the forward test
  and the goal cross (`step3_I1b`): stood 192.9 s of wall clock but only
  107.9 s of simulated time after the confirmation (real-time factor
  about 0.56); goal reached, 0 jumps, confirmed throughout (1210
  samples); share 1.00 in 1099 of 1221 samples, the 122 others 0.95/20
  while driving to cross (sim 128.1-133.5 s), each with the one
  gate-refused pose of the run (Mahalanobis 20.4, yaw innovation 0.76 deg)
  within the 20 frames before it; 383 frames, 383 published, 382
  accepted, 1 refused. Pose file 0.1 s after the confirmation, at the
  forward-test stop and at the stop after the goal (each write within
  0.44 of its sigmas).
- A repeat of run 2 with 185 s of simulated standing was started and
  stopped before any motion (the lead took over); run 2 as it stands meets
  its conditions (about 260 lane frames while standing).
- The lead's own runs with its own tools (R1's settings and a pose file;
  true pose from Gazebo against TF course -> base_link, own analysis of the
  recorder file): `leadV1` on the phase G build and `leadV2` on this
  build. Both: 3 of 3 goals, confirmed while standing (1.8 / 2.9 s) and
  never anything else afterwards, every lane pose accepted (398 / 415),
  moving error across p95 0.39 / 0.38 cm (max 0.78 / 0.51), along p95
  1.53 / 2.75 cm, yaw p95 0.46 / 0.70 deg; the 10 cm start error along is
  gone 0.62 / 0.64 m after the first motion and along stays within 2.08 /
  2.80 cm after the first metre. `leadV2`: support share 1.00 in all 1911
  samples; the pose file is removed after each departure and written again
  at each stop (0.1 to 1.9 cm from the true pose once the rover has driven;
  10 cm off along with sigma 9.8 cm before that). `leadV1` (before H1)
  showed the gap H1 closes: the file of the last stop stayed on disk for
  19 s and 4.9 m of driving.

### Reported sigma along of moving tracking fits (I2, offline)

The 588 moving tracking fits of H5 (D1, R1a, R1c; speed >= 0.05 m/s;
error at the image stamp; sigma along from the published covariance
about the fit's heading; D1's dump is from the code before G1, R1a and
R1c from today's): sigma along median 0.50 cm, p10 0.15, p90 2.84 cm. It
is two groups: 367 fits below 1 cm (median 0.21 cm, p90 0.74) and 221 at
1 cm or more (median 2.26 cm, p90 4.64). |error| / sigma along: all fits
median 0.48, p95 2.00, above 3 in 8 (1.4 %); below 1 cm median 0.48,
p95 2.13, above 3 in 8 of 367 (2.2 %); 1 cm or more median 0.49, p95
1.86, above 3 in 0 of 221. So the 11 mm scatter of H5 is the mixture of
the two groups, each fit's sigma describes its own error (95 % within
2 sigma), and the tail beyond 3 sigma lies only in the tight group.

## Phase J: no time drift while the odometry stands

Finding (the lead, final session of phase I, `--course-markers off
--course-start place:start`, rover standing at `start`, confirmed, 740 lane
poses accepted, none refused): `/course_localizer/pose` over 36.9 s of sim
time gave var_xx 1.324910e-02 -> 1.358140e-02, d var_xx / dt = 9.000e-06
m^2/s, exactly `process_sigma_xy_m_per_sqrt_s`^2 (0.003^2); sigma along
0.1151 -> 0.1165 m. At `start` the lines in view are parallel, no lane pose
carries information along, and the variance along grew without bound.

Cause: `CourseMapFilter::predict(t)` added `q_xy dt` and `q_yaw dt` at every
odometry tick (10 Hz) whatever the rover did. The term comes from step 2,
where a marker in view always bounded it; step 3 has a mode in which one
direction can stay unobserved for any length of time.

Consequences (old code, the tests below): standing 3 h with lines that
carry nothing along took sigma along 0.098 -> 0.343 m; a confirmed position
is not checked against the lost rule, so it stayed confirmed, but the first
streak of refused frames then gave unconfirmed + widen + lost in one call
(unknown); the pose file stored the grown sigma and the remembered start
from it was lost at once; with no line in view across grew too
(unconfirmed, then lost). On the real rover these are an hour or two of a
parked rover with the stack running.

Fix (J1, the lead's decision): the time term applies only while the
odometry moves. `CourseMapFilter::set_time_drift(bool)` (default on): off,
`predict` advances the filter's clock and adds nothing (so the updates,
which call `predict` themselves, add nothing either, and the first tick
after the stop adds one tick, not the stop). `CoursePositionTracker::
odometry()` turns it off once the standstill detector of the pose file
(odometry within 5 mm and 0.3 deg of its anchor) has held for
`standstill_s` (2 s), and on at the first tick beyond the anchor. The
state course -> odom changes only when the odometry departs from the
rover's true motion; while both stand it cannot change. No new parameter;
markers mode gets the same. Unchanged: the per-metre terms, the lost rule,
`remembered_prior`, no sigma cap. Odometry that creeps reports motion and
gets the time term back: at 3 mm/s it leaves the anchor every 1.7 s, never
still for 2 s, so the time term runs all the time; at 2 mm/s it leaves it
every 2.5 s, still 0.5 s of each 2.5 s, so the term runs 78 % of the time
(the brief expected all of it; the boundary is 5 mm per 2 s = 2.5 mm/s).

Tests, written first, on the code before J1:

| test | before J1 | after |
|---|---|---|
| T1 `StandingThreeHoursKeepsTheSigmas` (place start, lines with nothing along, 3 h) | FAIL: sigma along 0.343 m (0.098 at 2 s) | 0.09815 m at 2 s and after 3 h |
| T2 `AStreakAfterThreeHoursStandingIsNotLost` (then 5 refused frames, then lane poses) | FAIL: unknown, "position lost: sigma along 0.357 m" | unconfirmed, then confirmed |
| T3 `RememberedAfterThreeHoursStandingConfirms` (sigmas after 3 h into `remembered_prior`) | FAIL: sigmas grew; the remembered start lost (sigma along 0.343 m) | sigmas of 2 s after the stop; confirmed |
| T4 `StandingWithNoLineInViewStaysConfirmed` (frames with too few points, 3 h) | FAIL: not confirmed, lost at across 0.230 m | confirmed, sigmas unchanged (1e-6) |
| T5 `MovingKeepsTheTimeAndDistanceNoise` (0.3 m/s for 10 s, covariance against a filter fed by hand) | pass (guard) | equal to the last digit; q dt for the whole 10 s |
| T6 `TimeNoiseStopsAfterTheStopAndStartsWithTheDrive` (no per-metre terms) | FAIL: 3.0 s of time noise in 3 s standing (expected 2), var along +0.036 m^2 in 1 h | 2 s after the stop, nothing in 1 h, 0.1 s at the first moving tick |
| T7 `CreepingOdometryKeepsTheTimeNoise` (3 mm/s and 2 mm/s) | 3 mm/s pass (guard); 2 mm/s FAIL: share 1.00 (expected 0.8) | 1.0000 and 0.7817 |
| filter `TimeDriftOffAddsNothingAndKeepsTheClock` (off: `predict` adds nothing and the clock runs; `update_lane` and `update_fit` at later stamps equal a filter without time noise; on again: only the time after it) | new API, not compilable | pass |
| node `StandingDoesNotGrowTheSigmasNorLoseTheRememberedStart` (`process_sigma_xy_m_per_sqrt_s` 0.08, standing; the file at shutdown; a second node with `remembered`) | FAIL: sigma along 0.150 at the stop, 0.321 in the file, the remembered start unknown | file = stop; confirmed |

`colcon test` course_map: 245 tests, 0 failures.

Bench and replays against a build of the same source with the time drift
always on (= the phase I code; it reproduces the phase I files). Outcomes:
all 180 grid cases and the four replays unchanged (confirmed, unknown at
the same times). Final errors that moved more than 1 mm / 0.05 deg: all 45
D1 cases (D1 ends standing): across -4.4 -> -3.2 mm, yaw 0.252 -> 0.194 deg;
replay main along -0.9 -> +0.7 mm (1.6 mm; standing at the end max 1.4 ->
0.8 mm); carried (b), which ends unknown, along 78.7 -> 80.2 mm. D2a-c
within 0.4 mm / 0.016 deg. Main replay moving p95 along 18.2 -> 18.7 mm,
yaw 0.488 -> 0.521 deg. Samples beyond 3 sigma on D1: 1260 -> 2385, all
added ones in D1's stop at 100-110 s (24 per case) and the first tick of
the drive-off after it (1 per case): a moving fit left along -2.8 cm with
sigma 0.88 cm (3.2 sigma, the tight group's tail of I2), and the time
noise no longer dilutes that below 3 sigma after about 4 s of standing.

Simulator (fresh sessions, workspace build with J1):

- S1 standing (`step3_J1`, markers off, `place:start`): 75.05 s of sim
  time after the confirmation, 1395 pose samples, every status confirmed:
  var_xx 9.632702e-03 m^2 in every sample (d var_xx / dt 0, limit 1e-8;
  before 9.0e-6), var_yy and var_yaw the same, the pose did not move.
- S2 R1's settings with a pose file and 122 s of sim time standing after
  the confirmation before the first drive (`step3_J2`): covariance constant
  while standing (sigma along 9.8 cm with the 10 cm start error); 3 of 3
  goals, confirmed in all 2795 statuses after the first confirmation, 0
  jumps (largest step 0.009 m), support share at least 0.95; moving error
  across p95 0.45 / max 1.44 cm, along 2.40 / 10.49 cm (the start error
  until the first metre), yaw 0.59 / 0.81 deg (n 1713); C2, C3, C4', C5'
  (7.9 cm) pass. One condition FAILED: 1 lane pose of 1118 refused (0
  required): sim 243.1 s, 14 s after the last stop, turning through the
  cross junction at 0.26 rad/s, gate m^2 13.8 (limit 11.35), innovation
  yaw -0.44 deg; the estimate was within 0.5 mm and 0.10 deg of the truth,
  the pose about 1.2 cm and 0.33 deg off with a reported yaw sigma of
  0.066 deg: a lane pose outlier the gate refused, while moving, where J1
  changes nothing (phase I's run 2 on the code before J1 had one of the
  same kind). Per the lead's rule no tuning and no further runs by the
  agent; the lead's ruling and the remaining runs follow below.
- S3 (file part, the same run): the rover stood 128.9 s of sim time at
  the last goal; the tracker's sigma along 0.002 m at 2 s, 60 s and at the
  end; the published covariance over 122 s: var_xx -1.2e-15, var_yy
  1.5e-12 m^2/s; the file after the clean stop (written at the stop and
  at shutdown) sigma along 1.58 mm (0.42 mm from the tracker's value),
  2.4 / 3.5 mm and 0.22 deg from the truth. Before J1 the same stop would
  have stored about 3.4 cm.

The lead's ruling on the refused lane pose, and the remaining runs (run
by the lead with the same scripts, after a rebuild and 245 tests, 0
failures):

- The condition "0 lane poses refused" was the lead's mistake, and the
  refusals are not an effect of J1. Over all recorded runs the gate values
  above 8 sit at the same turns (true pose about (0.86, 1.79) heading 132
  deg and (1.43, -1.38) heading 125 deg, yaw rate 17-21 deg/s): one lane
  pose there asks for a yaw correction of -0.4 to -0.66 deg with a reported
  yaw sigma of 0.06-0.09 deg. Before J1: refused in R1a (gate value 12.1),
  R1b (12.1 and 28.2) and I1b (20.4, at (0.87, -1.76)); below the limit in
  H1 (8.6, 8.7), I1a (9.1), leadV2 (9.0), R1c (9.9). After J1: refused in
  J2 (13.8) and leadV3 (13.4). The filter's sigmas before those updates
  are the same before and after J1 (along 0.005-0.007 m, across 0.003-0.004
  m, yaw 0.10-0.12 deg), and the estimate at the refused frames is within
  0.5 cm and 0.25 deg of the truth: the gate refuses a bad lane pose, as
  designed. The conditions that count: no streak of refused frames,
  support share >= 0.9, confirmed throughout. S2 meets them.
- The lead's own run (`leadV3`, R1 settings, own tools): 3 of 3 goals,
  confirmed from sim 2.0 s to the end, 421 lane poses accepted, 1 refused
  by the gate, support share at least 0.95; moving error across p95 0.36 /
  max 0.73 cm, along 2.43 cm, yaw 0.72 deg; the 10 cm start error along is
  gone 0.66 m after the first motion; the pose file is removed after each
  departure and written again at each stop (0.001, 0.019, 0.003 m from the
  truth once the rover has driven).
- S3 remembered restart (`step3_J3`, `step3_J3r`): place start at `start`
  with a pose file, 177 s of sim time standing after the confirmation:
  sigma along 0.098 m 2 s after the confirmation and at the end; the file
  after the clean stop holds 0.098147 m (0.15 mm from the tracker's
  value). Restart with `--course-start remembered` at the same place:
  unconfirmed with source=remembered (sigma along 0.098 m, across 0.050 m,
  yaw 3.00 deg), confirmed 1.3 s later, error below 0.03 cm.
- S4 markers regression (`step3_J4`, R5 settings): 3 of 3 goals, confirmed
  by a marker fit and nothing else after it, 407 lane poses accepted, 0
  refused, no jump (largest increase 0.007 m); moving error p95 across
  0.43 cm, along 2.32 cm, yaw 0.78 deg (R5: 0.42, 2.00, 0.64); lane
  deviation p95 0.147 m (R5: 0.146).

Remaining limit: a rover moved while its odometry is frozen (carried, or
the odometry stalls) keeps a confident wrong position until lines in view
disagree (the support rules). Odometry creeping slower than 2.5 mm/s gets
the time term only in parts (2 s after each 5 mm).

## Risks / Trade-offs

- A single acquisition frame on an arc or beside bays can still be wrong;
  since phase G its reported sigma along must rest on more than
  max(3, 3 %) points (G1) and only points up to 2.3 m ahead are used (G5).
  A wrong state that still gets in is dropped by the streak rule (F11)
  within about 1.5 s (injection bench) and its covariance widened, so the
  good fits pass again.
- G1 makes the along sigma larger where few points carry it (all fits:
  median x 1.38; well-supported fits x 1.03); the along information then
  arrives a little later on the approach to the first arc (sigma along
  below 3 cm at 1.76 m before it instead of 1.92 m on D1).
- G5 drops the far end of the view (beyond 2.3 m): the synthetic study's
  widest window loses 0.7 points of correct results.
- Along information from far points on a curve's chord is biased; the
  profile widens each fit, and since F9 a view repeated at standstill no
  longer sums the bias.
- The marker start with lane poses on runs through the tracker (same
  rules; course -> map starts at the fused fit, the status has new keys).
- Since phase J a stop keeps the last moving fit's error and sigma as they
  are: a fit from the tight group's tail (I2; on D1 -2.8 cm with sigma
  0.88 cm) stays beyond 3 sigma for the whole stop, and a pose file written
  there carries it (the remembered start's floor of 5 cm / 3 deg covers
  it). Before, the time noise hid it after a few seconds.

## Open points (after phase G)

- Moving tracking fits behind the truth by 0.9-1.3 cm with a sigma of
  1-2 mm (D1 #168, #339, above 3 sigma in every replay): an image stamp
  offset against the simulated truth was my reading; H5 found no lag
  (along = a + b v over 588 moving fits: b +0.4 ms +- 24.4). I2: they are
  the tail of the fits with sigma along below 1 cm (8 of 367 beyond 3
  sigma, 2.2 %); the fits at 1 cm or more have none (0 of 221).
- F11 recovery after an injected wrong pose: 2.55 s at the drive start
  (target 2 s), 9.75 s when the rover then stands with no along
  information in view.
- Nav2 accepts goals while the position is unconfirmed (my run tooling
  refuses to send them).
- The support share and the pose file's lane condition are not wired in
  markers mode (by design so far).
- Pose and lane status were two topics paired by arrival order (phase H,
  H4): fixed in phase I (D1, "Counting"; measurement in "Phase I"). A
  status covering several frames that include a pose cannot say which of
  them gave none: those frames count as frames only (for the timeout
  rules, not for the support window).
- Remembered start after a drive to the stop: the simulator spawns only at
  named places, so R2 starts from a file written standing at start.
- Carried (b) confirms while standing; it needs motion to fall back.
- At two turns of the hall one lane pose asks for a yaw correction of
  -0.4 to -0.66 deg with its own yaw sigma at 0.06-0.09 deg (gate value 8
  to 28; refused once or twice in half of the runs, the estimate right each
  time; "Phase J"). The cause in the lane node is not looked at.
- The bays false minimum (coarse grid resolution there) and arcs
  (ambiguity rate 17 % in the middle window).
