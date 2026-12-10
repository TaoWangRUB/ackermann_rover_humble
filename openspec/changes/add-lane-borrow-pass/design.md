## Context

`FollowLane` (`add-frenet-pursuit-controller`) plans 13 candidates per plan:
horizons 2.0 s to 8.0 s in 0.5 s steps times one end offset, the lane
centre. Each is a quintic d(s) from the start state to (d_end, 0, 0) over the
distance S the speed profile covers in T, checked every 0.05 m for curvature
(at most 1/0.45 m) and lateral acceleration (at most 1.0 m/s^2), with cost
jerk + time + 100 d_end^2. Collisions are checked lazily in cost order over
`collision_check_length_m` (2.0 m) with the costmap's footprint every 0.05 m;
if every candidate collides, the one reaching furthest is taken and stops
`obstacle_stop_margin_m` (0.10 m) before the first contact. The plan is held
and re-planned every 5 cycles, or at once on events (new path, speed limit,
tracking error, collision on the held trajectory).

Facts this design rests on (the lead checked them; geometry from
`course_map`):

- Course `hall`: one lane per direction on every road, right-hand traffic
  (the `forward` lane right of the road centre line), lane centre to each
  line centre 0.20 m, lines 0.02 m wide (inner face 0.19 m from the lane
  centre). Junction zones on the loop's straights at course x 0.1 to 1.9 on
  both straights; the half circles have radius 2.0 m on the centre line
  (forward lane 2.2 m outside, backward lane 1.8 m inside).
- Rover outline from base_link (the rear axle centre): front 0.237 m, rear
  0.066 m, half width 0.087 m. The costmaps' footprint is a circle,
  `robot_radius` 0.22 m around base_link: 0.133 m wider than the body on
  each side, 0.017 m short of the front; the front corners (0.2525 m from
  base_link) lie 0.0325 m outside it. `collision_monitor` uses the same
  circle with `/scan`.
- `/scan` comes from the depth camera (0.198 m ahead of base_link): forward
  field of view only, `obstacle_max_range` 2.5 m. The camera's minimum
  range is 0.3 m. A box the rover passes leaves the view and stays marked
  in the local costmap's voxel layer (rolling 8 x 8 m, 0.05 m cells).
- Measured by the lead in the simulator (2026-12-10, scan frame fix in
  place): the rover stops 0.13 m before a box (outline to box); the camera
  is then about 0.17 m from the box, inside its minimum range, so the box is
  held in the local costmap from memory alone. Clearing the local costmap by
  hand let the rover move forward within 0.22 s. The lane trees clear both
  costmaps on every recovery today; that is being changed separately.
- Speeds: the stack drives at 0.30 m/s (the real rover). The simulator is
  being calibrated to drive up to 2.0 m/s (accel and decel 3.0 m/s^2,
  lateral 1.0 m/s^2: 1.48 m/s in the forward lane's half circles, 1.34 m/s
  in the backward lane's); the real rover stays at 0.30 m/s. The
  simulator's speed file (`nav2_params_sim_speed.yaml`, change
  `add-sim-speed-profile`, on which this change sits) sets
  `collision_check_length_m` 2.2 m, `obstacle_stop_margin_m` 0.15 m,
  `stop_approach_m` 0.5 m and `lateral_length_speed_mps` 0.30 m/s.
- Control period (lead, from the Nav2 binaries): the controller loop runs
  on wall time at 10 Hz, so in the simulator one cycle is 0.1 s times the
  real-time factor, 0.025 to 0.037 s of sim time; on the rover 0.1 s. Every
  closed-loop test runs at 0.025, 0.037, 0.05 and 0.1 s.

## What the user asked for (verbatim)

- "how many sampling points or trajectories from frenet planner" (answer: 13
  per plan, horizons 2.0 to 8.0 s in 0.5 s steps, one end offset, the lane
  centre).
- "so if there's obstacle in the same host lane, then it will stop" (yes).
- "no i actually want to have a lane change scenario as well, so basically
  samping laterally as well"
- Chosen: "Oncoming-lane pass first (Recommended)": "No course change. The
  Frenet planner samples end offsets across its own lane and the oncoming
  lane. When a box blocks the lane it moves out, passes and returns. It
  refuses near junctions and the goal, and stops if both lanes are blocked.
  A two-lane road can come later."
- Chosen: "Only as far as needed (Recommended)": "End offsets sampled every
  5 cm across both lanes. The cost prefers the smallest offset that clears
  the box with a margin, so the rover may straddle the centre line. This is
  how a driver passes a parked car, and it spends the least time in the
  oncoming lane."
- Standing decisions: simulator only; the real stack stays in the loop;
  every distance error is taken at `ackermann/base_link` along or across a
  heading.

## Goals / Non-Goals

Goals: pass a static box that blocks the own lane through the oncoming
lane, no further out than needed and with a planning clearance, and return;
refuse in junction zones and near the goal; stop as before when both lanes
are blocked; no change at all with borrowing off; with 143 candidates the
longest control cycle fits its budget (100 ms of wall time).

Non-goals: oncoming or moving traffic, reversing, a rectangle footprint for
the costmaps and the collision monitor (parking needs it too: a separate
change), two-lane roads, the real rover.

## Decisions

### D1. Lateral samples

End offsets k * `lateral_sample_step_m` (0.05) for every k whose offset puts
the body, parallel to the reference at the rover's station, inside the
corridor; version 1's `lateral_end_offsets_m` are added (0 is on the grid).
Each offset gets the 13 horizons. On a straight the corridor allows base_link
offsets -0.083 to +0.483 m: k = -1 to 9, 11 offsets, 143 candidates; on the
east half circle (forward lane R 2.2 m, oncoming lane inside) -0.0711 to
+0.4843 m, again 11. d is base_link's offset from the reference line (the
path = own lane centre), left positive.

Why: the user's 5 cm; one grid per plan, from the rover's station, keeps the
number of candidates fixed and known.

### D2. Corridor

Every corner of the body outline stays `line_margin_m` (0.02) inside the
inner faces of the bounding lines: on the own lane's outer side its edge
line, on the other side the centre line, or where borrowing is allowed the
oncoming lane's edge line. With the hall's lanes: corners within 0.17 m of
the own lane centre on the outer side, and 0.17 m (own lane) or 0.57 m
(borrowing) on the oncoming side; base_link on a straight -0.083 to +0.083 m
or up to +0.483 m. The corners are checked at every checked pose (0.05 m).
Lane width, line width and the oncoming side come from the launch file (the
course's lane map), not from constants (D3).

Corner model: the corners are placed with the body's heading relative to the
reference (from d and d' = dd/ds) in the tangent frame at base_link's
station, the reference taken as a circle of the local curvature; the
corner's station follows from that circle and its offset is taken again from
the local circle there. Exact on straights and arcs. Error against the exact
projection of the corners onto the hall lap's reference line: on the half
circles at most 0.02 mm across and 0.12 mm along; where the curvature
changes at most 0.04 mm across and 1.42 mm along (`CornerModelAgainstTheProjection`).

### D3. Where borrowing is allowed

Everywhere on a path except: (a) junction zones, (b) the last
`no_borrow_before_path_end_m` (1.0) of the path, so the rover is back in its
lane before the goal, (c) anywhere if `lane_borrow` is false (package
default; then `lateral_sample_step_m` and `pass_clearance_m` are unused and
the planner is exactly version 1).

The launch file reads `lane_map.json`, which `course_map` writes beside the
route graph, and passes to `FollowLane`: `lane_width_m`, `line_width_m`,
`oncoming_lane_side` (where a lane's opposite lane lies, seen along the
lane; one side for the whole course or nothing is passed),
`no_borrow_zones` (polygons, course frame) and `no_borrow_zones_frame`. Per
junction: the through road between its split stations (a band of plus or
minus one lane width about the road centre, both lanes), the side road from
the junction to its mouth line (same band), and every connector (its own
width): 12 zones on the hall. The zones go as one JSON string parameter,
because an empty YAML list reaches rclpy as a BOOL array.

Switching it on (lead's rule): the lane overlay
`nav2_params_follow_lane.yaml` keeps `lane_borrow: false` until the pass is
verified in the simulator; `nav2_bringup.launch.py` has a launch argument
`lane_borrow` (default false) that sets `FollowLane.lane_borrow`, and
`robot_bringup.launch.py` declares the same argument and passes it through.
The launch log says which it is. Only with the argument true does the
launch file read the lane map and pass the values above; with it false the
controller gets the same parameter sources as before this change (the
parameter file and the overlay; the speed change's launch test counts
them). The speed lines of the overlay are
untouched.

The plugin maps the zones onto the reference line when a path arrives:
stations whose reference point lies in a polygon, widened by
`borrow_zone_margin_m` (0.30) at both ends. If the path's frame is not the
zones' frame, that path is driven without borrowing (one warning per frame);
without zones, or without lane geometry, the plugin warns once at configure
and plans as with `lane_borrow` false.

### D4. Choice

Every candidate is checked lazily, in this walk order: the smallest |k|
first ("only as far as needed"), at equal |k| the one away from the
oncoming lane, then the lowest cost. A candidate is valid when it is within
the limits (curvature and lateral acceleration, with its own curvature),
inside the corridor (D2, over the length of D5), slow enough outside the own
lane (D10) and free of contact with the costmap's footprint over
`collision_check_length_m`. The first valid candidate with no pose in the
band (D12) is taken. If every valid candidate has a pose in the band, the
band poses of every valid one are counted over the checked length and the
fewest wins, the first in walk order among equals. Collision checks run
coarse to fine over the same 0.05 m poses (start, end, then halving
strides), so a blocked candidate is found early. With a free lane the first
candidate (k = 0, cheapest) is version 1's choice and costs the same checks
(`FreeLaneCostsNoMoreCollisionChecks`).

Departure from the lead's order (lead: fewest band poses, smallest |d_end|,
lowest cost, at equal |d_end| the right one; walk by |d_end| and cost): the
walk keeps the side before the cost. With the cost before the side, two
offsets of equal size on both sides almost never tie on cost, so the rule
"at equal |d_end| the right one" would almost never apply. On the hall the
right one is the one away from the oncoming lane, so both orders name the
same side. For the lead to confirm.

Two rules keep the own lane's offsets honest: a candidate from inside the
own lane to an end inside it must keep the body inside the own lane all
along (no corner cut through the oncoming lane); a rover outside its lane
without a borrow (pushed off, still turning in) returns as without
borrowing.

Version 1's rule where the rover stays in its lane: the walk goes one end
offset at a time; when none of the candidates to an end offset is within
the limits and they keep the rover in its lane (no move-out, no way back
during a borrow), the least violating of them counts as within the limits,
as version 1 takes it when nothing is feasible. At the simulator's speed the
curves are driven at the lateral acceleration limit (1.48 m/s on r 2.2 m),
and the start state can put every candidate to the lane centre slightly over
it; without this rule the walk went on to the next end offset, 0.05 m off
the centre, and the lane deviation doubled (T13 free lanes: up to 8.1 cm
against 3.7 cm; with the rule identical). Candidates that leave the own lane
must always be within the limits (and D13's margin).

If nothing is valid: version 1's plan on `lateral_end_offsets_m`, without
the band, with version 1's sort (least violating first if none is
feasible) and its obstacle stop, capped by D11 while the own lane is
blocked, and with D13's road check. Version 1's plan is the only one that
makes "both lanes blocked stops as version 1" hold exactly, and its
candidates end in the own lane. During a borrow it is not used: D13 (b).

The candidates' lateral length is version 1's: the distance the speed
profile covers in T, at most T x `lateral_length_speed_mps` when that is set
(0.30 m/s in the simulator's file), at least `min_lateral_length_m`.

### D5. Commitment and what the window can see

Re-plan rules as before. A borrow goes on as long as it is needed; it ends
when the plan ends in the own lane and the body is in it (INFO line).

Collisions are known only over the checked length
(`collision_check_length_m`, 2.0 m): the costmap beyond it is not looked at,
and the depth scan reaches about 2.5 m. The lane map is known everywhere.
So a candidate that moves out (starts in the own lane, ends outside it) is
checked against the corridor (zones, path end, lane bounds; not against
obstacles) from its start to the end of the checked length plus its own
lateral length S, with its end offset held beyond S, or to the path end if
that is nearer: the rover moves out only where the map leaves it room to
come back. Every other candidate is checked against the corridor over the
checked length, as before.

Cause, confirmed with a trace before the change (lead's request): the lead
suspected that a move-out was judged only over its own length; it was
judged over the checked window (2.0 m), and that window ended before the
zone, so a move-out that could not come back before the zone looked valid.
With the look-ahead, a 0.2 m box ending 0.8 m before a zone stops the rover
before the box in its lane, with no move-out, where version 1 stops
(`LongBoxesAndBoxesBeforeAZone`).

What the window cannot see stays a limit: a box longer than the room
between the window's end and the next zone (the 2.8 m box ending 0.2 m
before a zone) looks passable when the move-out starts; the rover then ends
beside the box in the oncoming lane, before the zone. Documented by its
test; nothing beyond the checked length is claimed.

### D6. Collision footprint

Contact is checked with the costmap's footprint (Nav2's footprint check on
the costmap, the 0.22 m circle), so the plan agrees with
`collision_monitor`. The body outline is used for the corridor only. With
the circle, a 0.20 m box centred in the lane needs base_link at d >= 0.32 m
plus up to one cell; with the 0.02 m band (D12) the first band-free grid
offset is 0.35 m. The re-check of the held trajectory every cycle and the
obstacle stop use the plain footprint, as in version 1.

### D7. Speed and planning time

The longest control cycle with 143 candidates must fit the cycle's budget:
the controller server calls the plugin every 100 ms of wall time, in the
simulator and on the rover (lead's rule, round 3; before it was 10 ms, 10 %
of the control period). Optimised only if it does not fit. Measured (Test
results, Planning time): the worst cycle is a few per cent of the budget in
the plugin and about a third of it in the library's slower cell model, so
nothing is optimised.

### D8. Visibility

The plan debug line gains the chosen end offset, the corridor at the rover,
the candidates evaluated, whether only the own lane's offsets were left,
and, when no candidate kept the clearance, the band poses of the chosen
one; a debug line while the own lane is blocked (station, time); one INFO
line when a borrow starts (end offset, station) and one when the rover is
back in its lane, both throttled to 2 s. The configure line names the
clearance. The optional MarkerArray of the candidates is not done.

### D9. Persistence before a borrow (lead's rule)

A single plan with a lethal cell must never move the rover out of its lane.
A borrow starts only after the own lane has been blocked in every plan for
at least `borrow_confirm_s` (1.0 s on the node clock, which is sim time in
the simulator), with the first contact staying within
`borrow_confirm_station_tolerance_m` (0.15 m, three cells) of the same path
station. Blocked means no candidate inside the own lane is free of contact,
so version 1 would stop (the band does not count here); the station is
version 1's first contact. One plan with the own lane free, or a contact
that moved by more than the tolerance, restarts the count. Until the borrow
is confirmed the rover approaches and brakes for the stop point, slowed by
D11. In the plan that confirms, the planner runs a second time with the
oncoming lane allowed (that cycle costs two plans). A started borrow goes on
as long as it is needed; returning needs no confirmation. `FrenetPursuit`
keeps the count on the time its caller passes (the plugin: the node clock;
the closed-loop tests: model time).

Plans are made every 5 cycles (or on events), so the confirming plan comes
1.0 s after the first blocked plan at 0.025, 0.05 and 0.1 s, and 1.11 s at
0.037 s (the first plan at or after 1.0 s).

### D10. Speed while outside the own lane (lead's rule)

Every candidate that leaves the own lane (and, during a borrow, the way
back) gets a speed profile capped at `borrow_max_speed_mps` (0.30) that
brakes down to it from the start speed at the profile's `max_decel`
(`SpeedProfile::capFromStart`); the body may be outside the own lane only
where that profile is down to the cap. Version 1's profile is unchanged
(`SpeedProfile::build` has its old signature again). The lateral
acceleration check uses the candidate's own curvature (reference curvature
plus lateral motion, exact Frenet formula from d, d', d'') at the profile's
speed at every checked station over the lateral move [0, S].

Beyond S the parallel offset is not checked (as in version 1): there the
curvature is kappa / (1 - kappa d_end); own-lane offsets of plus or minus
0.05 m on the 2.2 m half circle at 1.48 m/s give 1.02 m/s^2 (2 % over),
borrow offsets at 0.30 m/s are far below. Not changed (lead: only if a few
lines): the fix that keeps the choice as it is caps the speed profile with
the offset's curvature, a further backward and forward pass per candidate;
a plain check beyond S instead rejects those own-lane offsets on the half
circle at the simulator's speed and changes the choice there.

### D11. Slow down while the own lane is blocked (lead's rule)

From the first plan whose own lane is blocked (D9), and for as long as the
block lasts, the plan's speed profile (version 1's obstacle stop) is capped
at the smaller of the target speed and `borrow_max_speed_mps`, braking down
to it from the start speed at `max_decel`. The D9 confirmation time runs
during the braking. At 0.30 m/s cruise it changes nothing; at 2.0 m/s the
rover is down to 0.30 m/s 0.65 m after the first blocked plan instead of
braking late for the stop point (`BlockedLaneSlowsToTheBorrowSpeed`: 1.00
against 2.00 m/s at 0.5 m, 0.30 against 2.00 m/s at 1.0 m, same stop
point). With borrowing on, the cap also applies on paths or stretches where
borrowing is not allowed (zones, path end, zones in another frame): there
the rover stops from 0.30 m/s; with borrowing off nothing changes.

### D12. Planning clearance (lead's rule)

Every candidate pose is checked with two footprints: the costmap's
footprint (contact) and the same footprint grown by `pass_clearance_m` (the
band): for a circle the radius plus the clearance, for a polygon Nav2's
`padFootprint`. The choice is D4's. The band also holds inside the own
lane, and it does not change "blocked" (D9). With `lane_borrow` false there
is no band. A negative clearance is refused at configure.

Default 0.02 m, by the lead's rule: the largest lateral tracking error of
base_link from the held trajectory during a pass in the closed loop, plus
the 1.4 mm the circle can cut between two check poses 0.05 m apart, rounded
up to a full centimetre, at least 0.02 m. Measured
(`DefaultClearanceCoversTheTrackingError`, measured plant):

| settings | 0.025 s | 0.037 s | 0.05 s | 0.1 s |
|---|---|---|---|---|
| rover (0.30 m/s), passes T3 to T5b | 5.1 mm | 4.8 mm | 4.7 mm | 5.7 mm |
| simulator (2.0 m/s, T13) | 10.9 mm | 11.3 mm | 12.1 mm | 11.7 mm |

12.1 + 1.4 = 13.6 mm, rounded up 0.02 m. A first run with 0.03 m gave
tracking errors 0.6 to 1.1 mm larger (6.2 / 5.5 / 5.3 / 6.4 mm, rover
settings).

### D13. A borrow never leaves the road (lead's rule, Findings 6)

Three parts with three roles:

- **The rule (b): a held trajectory stays the plan until a valid one
  replaces it.** During a borrow, when the corridor plan finds no valid
  candidate (none feasible, or none free of contact and inside the
  corridor), the held trajectory is checked from base_link's station over
  `collision_check_length_m` (the path end at most): free of contact and
  inside the corridor (borrowing allowed) at every pose 0.05 m apart, it is
  kept as it is; otherwise the rover stops on it `obstacle_stop_margin_m`
  before the first pose that is not (a new speed profile on the same
  geometry from the current speed, capped at `borrow_max_speed_mps`). The
  held trajectory is re-checked every cycle as before (contact only), and
  every re-plan repeats this check. Before, the plan on the own end offsets
  took over here: from the held state's curvature at the full target speed,
  infeasible, not checked against the corridor, without a stop, and it ended
  in the own lane, which counted as the end of the borrow.
- **The safety net (c): no executed trajectory leaves the road.** Whenever
  the plan on the own end offsets is used with a corridor (lane borrowing
  enabled: the own lane blocked before a confirmation, a rover outside the
  corridor, a refused move-out), a pose whose body reaches further out of
  the corridor (borrowing allowed) than at the start counts like a
  collision: the candidate is rejected, and if every candidate is, the one
  that gets furthest stops `obstacle_stop_margin_m` before its first such
  pose, as before an obstacle. "Further out than at the start": a rover
  already out of the corridor (pushed off, cutting a junction) may come back
  but not go further out; from inside the corridor every pose outside it
  counts. Such a stop is marked as a stop for the road's edge
  (`Trajectory::road_stop`): it does not count as a blocked own lane, so it
  never confirms a borrow, and the plugin's warning says so. Without a
  corridor (`lane_borrow` false) nothing changes.
- **The margin (a): a borrow starts only with steering authority left.** A
  candidate that moves out of the own lane (starts in it, ends outside it)
  is valid only if its curvature stays within
  `borrow_move_out_curvature_share` (default 0.8) of the curvature limit
  (1/0.45 m). The remaining 20 % is steering authority to correct the
  tracking error during the move-out: the drive's dead time and lag (0.125 +
  0.105 s) and the noise put base_link off the planned trajectory, and the
  pure pursuit needs curvature beyond the plan's to bring it back; a plan at
  the limit leaves none, so the next re-plan from the measured state finds
  no feasible candidate (Findings 6). A box that leaves less room than that
  is stopped for in the lane (the plan on the own end offsets, D11's speed).

### D14. The way back keeps the clearance (lead's rule, Findings 11)

During a borrow (borrowing allowed and the rover's body outside its own
lane), a candidate that ends in the own lane, the way back, is valid only if
it keeps the band (`pass_clearance_m`) free over the checked length. A way
back that is free of contact but has a pose in the band is refused; it is
not kept for the band count either. If nothing valid remains, D13 (b)
applies unchanged: the held trajectory stays while it is free of contact and
inside the corridor, otherwise the rover stops on it before the first pose
that is not. The band count (fewest band poses, D12) stays for every other
candidate: move-outs, passes beside the box, plans within the own lane
(Findings 8 unchanged). The planner counts the refusals
(`PlanStats::way_back_band_refusals`), and the plugin's plan debug line
names them.

What it does in the case it was made for
(`BoxAheadInTheOncomingLaneDuringABorrow`, the second box 0.8 m beyond the
first, four periods, two seeds): every way back inside the band is refused
(24 to 206 refusals per run); the rover slows on its held trajectory
(stopped on in 4 to 16 plans) and, further on and slower, a way back that
keeps the band free fits and is taken before the rover comes to a stand
(base_link then up to 0.041 m right of the lane centre, away from the
second box). All 8 runs go back and reach the goal with the circle 0.017 to
0.018 m and the body 0.150 to 0.151 m from the boxes (before: the circle
overlapping the cells by up to 1 mm in 6 runs, body 0.132 m). With the
second box 0.3 m beyond, no way back fits at all and the rover stands on its
held trajectory before it (unchanged by D14).

Reasons (the lead's):

1. The band is the measured tracking error plus the sampling. A way back
   inside it put the costmap circle into the cells in 6 of 8 runs (the
   second box 0.8 m beyond the first, Findings 11; overlap up to 1 mm at
   0.025 to 0.05 s). That is contact in the stack's own model, and the
   collision monitor's circle (the same 0.22 m) could stop the rover in the
   gap, across both lanes.
2. The design already stops the rover on its held trajectory when the
   oncoming lane gets blocked during a borrow (Limits). A gap too short for a
   way back with the clearance is the same case.
3. Holding a free pass trajectory is safer than returning without margin.

### D15. A pass starts only into space the camera sees (lead's rule, simulator 2026-12-10; an option, off by default)

What the simulator showed (lead, simulator speed profile, scenario `both_lanes_blocked`:
two 0.20 m boxes side by side at the middle of the east half circle, own lane r 2.2 m,
oncoming lane r 1.8 m inside, left of the rover): the rover started a pass, moved 0.37 m out
of its lane towards the oncoming box and stopped 0.12 m before it, across both lanes. Timeline
(sim seconds, ground truth; camera 0.198 m ahead of base_link, `/scan` -39.9..+40.0 degrees,
640 rays, the costmap marks up to 2.5 m): 3.4..3.7 own box in view at 2.4 m, 39 degrees left,
first blocked plan, braking to 0.30 m/s (D11); about 4.6 D9 confirmed, the planner takes the
pass with end offset +0.45 m while the oncoming box (1.66 m, 45 degrees left) is outside the
view and so not in the costmap; 5.3..5.6 the oncoming box enters the view (1.4 m, 38..34
degrees), base_link at +0.02 m, the body still in its lane; the held pass now collides (D13
(b)) and the rover follows it to its stop point (+0.37 m, 0.12 m from the box). Two gaps, both
in the design: unseen space was taken as free, and a pass found blocked while the body was
still in its lane went on out of the lane (D16).

The rule: a candidate that moves out of the own lane (starts in it, ends outside it) is valid
only if every checked pose of it (0.05 m apart) whose body is outside the own lane, from its
start up to the own lane's first contact plus `borrow_view_beyond_contact_m` (0.22 m, the
costmap circle's radius: base_link abreast of the obstacle's near face), is in view of the
newest scan. A pose is in view when every ray towards the costmap footprint there (the circle;
for a polygon its circumscribed circle) reaches it: the circle's whole bearing interval lies
inside the scan's angle range, no ray in it is NaN, each ray's range is at least the distance
to the circle's near edge (+inf reaches), the centre is at most `borrow_view_max_range_m` (2.5
m, the local costmap's `obstacle_max_range`) from the sensor, and the scan is at most
`borrow_view_max_age_s` (0.5 s, node clock) old. A sensor inside the circle sees it in every
direction, which no scan covers: not in view. No scan, an old scan or a failed transform: not
in view, so no pass. A borrow in progress is not checked again (D13 (b) and D16 take over).

Code: `scan_view.{hpp,cpp}` (the circle against a scan, ROS-free, with the reason for the
tests); the view check is a third pose function beside `collides` and `in_band`, handed through
`FrenetPursuit::step` to `FrenetPlanner::plan`; empty is no rule (the library's default, every
earlier test). `FrenetPursuit` passes it only to the confirming plan, with the stretch's end
(the own lane plan's first contact plus the margin). In the planner the check runs after the
contact and corridor checks and before the band, so a candidate refused for the view is never
counted for the band either; `PlanStats::move_out_view_refusals`. The plugin subscribes
`borrow_view_scan_topic` (default empty: no rule, see "Default" below; `/scan` switches it on;
only with `lane_borrow`) with the sensor
QoS, keeps the newest message under a mutex, takes the pose into the scan's frame with the
transform at the scan's stamp, and logs one INFO line, throttled to 2 s, while a confirmed pass
waits ("lane blocked, the oncoming lane beside the obstacle is not in view yet"); the
configure line names the rule; the plan debug line counts the refusals.

Until the view is there the rover approaches in its lane at D11's speed: after a refused move
out `blocked_` stays set with its first time, so every later plan while the lane stays blocked
at the same station runs the confirming plan again (read in the code, and measured: 7 to 189
plans per run "waited for the view" in the closed loop below).

The default margin: 0.22 m as the lead set it. No run below was decided by the stretch's end:
the poses refused were the move out's first poses outside the lane and the poses beside the box
(Findings 13, 14); a sweep of the margin was not made.

Default: off (lead's decision, 2026-12-10, after the test results below). As built the rule is
too strict for this rover and course: in the closed loop with the camera model no pass ever
starts on the forward lane's half circles (0 of 12 at both settings; the space beside the box is
outside the +-40 degree scan at every distance, Findings 13), and passes on the backward lane's
half circles drop to 8 of 12 (rover settings) and 10 of 12 (simulator profile, Findings 14).
D16 alone keeps the rover in its lane with both lanes blocked (12 of 12 given up, body corners
at most 0.141 m against the 0.19 m line face). So `borrow_view_scan_topic` defaults to the
empty string and the rule is kept as an option (set the topic, e.g. `/scan`, to switch it on);
D16 stays on. A variant with a commit point and a memory of seen space is open (the 3 s memory
variant in the test results is a test only).

### D16. A pass blocked before the body left the lane is given up (lead's rule)

During a borrow, when the re-plan finds no valid candidate (D13 (b)'s case) and the body is
still inside the own lane (the corridor's own-lane test on the measured pose, as "back in the
own lane" uses it), the borrow ends: the plan is the own lane's (version 1's obstacle stop
with D11's speed and D13 (c)'s road check, the plan `FrenetPlanner::plan` already made), the
confirmation count starts again from this plan, so a new pass needs a new confirmation (D9)
and, with D15 switched on, the view. One INFO line ("pass given up: the oncoming lane is blocked, stopping in
the own lane"). With the body already outside the own lane nothing changes (D13 (b)). The
switch `LaneBorrowParams::give_up_blocked_move_out` (default true, not a plugin parameter)
exists only for the tests that show the case without D16.

## Control periods in the closed-loop tests

Every lane-borrow closed-loop test runs at 0.025, 0.037, 0.05 and 0.1 s
(Context). The model plant is sampled every 0.01 s. For a period that is not
a multiple of it the harness reads the pose at the last sample before the
cycle (up to 7 ms old at 0.037 s); the lane-borrow tests set
`SimConfig::sample_at_cycle`, which moves the plant to the cycle time and
checks the clearance there (that extra sample is left out of the error
statistics). It is off by default, so the tests of `add-sim-speed-profile`
at 0.025 and 0.037 s keep their numbers (T1).

## Interactions with the simulator speed profile (`add-sim-speed-profile`)

That change (on which this one now sits) added the obstacle hold, the stop
approach, the lateral length speed, the speed command's hold over the
control period and the control period measured from the calls. Checked
against lane borrowing:

- **Obstacle hold against the borrow confirmation.** The hold starts only
  when the rover has reached its obstacle stop and ends when the held plan
  has no obstacle stop (or its stop point moved on by 0.10 m). A pass plan
  has no obstacle stop, so taking one ends the hold and the rover drives
  (by construction; the plugin and the closed loop run the same code). In
  practice the two do not meet: the hold starts at the stop point,
  `obstacle_stop_margin_m` before the circle's contact (0.32 m from base_link
  to the box's face at the rover's settings, 0.37 m with the simulator's
  file), and from there no move-out fits within the share of the curvature
  limit (`MoveOutNeedsRoomBeforeTheBox`, rover settings: from standstill a
  move-out needs base_link 0.85 m before the box's face at 80 % of the
  limit (the move-out taken uses 76 %), 0.75 m at 100 %). The confirmation (1.0 s at 0.30 m/s
  from the first blocked plan) comes long before the stop unless the box
  appears within about 0.6 m, and then no move-out fits either. During a
  borrow the stop on the held trajectory (D13 b) is an obstacle stop, so the
  hold works there as in the own lane.
- **Stop approach against D11.** Both only lower the speed profile:
  `stop_approach_m` holds `min_speed_mps` (0.30 m/s) over the last 0.5 m
  before a stop, D11 caps the whole blocked approach at
  `borrow_max_speed_mps` (0.30 m/s), braking down to it at the maximum
  deceleration from the first blocked plan. `capFromStart` never raises a
  speed and never moves the stop, so the stop point stays version 1's with
  the approach (T13 both lanes blocked: the stop within one cycle's travel
  of version 1's, no contact). With the rover's files both are inactive or
  equal (0.30 m/s throughout).
- **Lateral length speed against the move-outs at 2 m/s.** The corridor's
  candidates did not apply `lateral_length_speed_mps` (this change was
  written before it); now every corridor candidate uses the same lateral
  length as version 1's: min(distance the profile covers in T, T x 0.30 m/s),
  at least `min_lateral_length_m`. Without it, lane following at 2 m/s with
  borrowing enabled had the growing offsets that the speed change removed
  (T13 free lanes: identical to version 1 now). For a move-out nothing
  changes: D11 brings the rover to 0.30 m/s before the confirmation
  (braking from 2.0 m/s takes 0.57 s, the confirmation 1.0 s), and at
  0.30 m/s the capped profile covers exactly T x 0.30 m in T, so the
  move-outs keep their lengths (0.60 to 2.40 m for T 2 to 8 s).
- **Hold and the back-up recovery.** After the lane tree backs up 0.30 m and
  sends a new path, the new path resets the hold and the confirmation; the
  rover stands 0.62 m (rover) or 0.67 m (simulator file) before the box's
  face. Standing there, no move-out fits (bench: after one back-up of
  0.30 m none, after two, at 0.92 m, one would). But the rover does not
  stand there: it drives on towards its stop point at 0.30 m/s while the new
  confirmation runs (1.0 s, about 0.3 m), so when a borrow is allowed it is
  back at about its stop point: no borrow starts after one back-up. By the
  late-box sweep (a box seen from 1.15 to 1.20 m before its face on is
  passed) a pass after back-ups needs base_link about 1.2 m before the face
  when the new path arrives, three back-ups of 0.30 m (my estimate from the
  sweep; the rover starts from standstill there, so it is a little
  optimistic). Should it: my reading is no special rule. A
  borrow after a back-up would be an ordinary borrow under every rule here
  (confirmed block, move-out within the margin, corridor and zones); with a
  0.30 m back-up it cannot happen, and making it happen would need a longer
  back-up or a confirmation that does not restart on a new path, both
  outside this change.

## The cost estimate and its test

The lead estimated that with version 1's cost, sampled end offsets let the
rover hold an offset with no obstacle. Checked
(`VersionOneCostWithSampledOffsetsHoldsAnOffset`, start at 0.30 m/s,
S = 0.3 T):

| start d | candidate | cost |
|---|---|---|
| 0.04 m | d_end 0.05, T 2.0 s | 3.18 (the lead's number) |
| 0.04 m | d_end 0.05, cheapest (T 2.5 s) | 3.05 |
| 0.04 m | d_end 0, cheapest (T 3.5 s) | 4.40 (the lead's number) |
| 0.05 m | d_end 0.05, cheapest | 2.25 |
| 0.05 m | d_end 0, cheapest (T 4.0 s) | 4.72 |

So with the cost alone the rover would hold 0.05 m. The choice order of D4
(smallest |d_end| first) returns to 0 (`ChoosesTheSmallestFreeOffsetAwayFromTheOncomingLane`),
and with no obstacle every plan on the hall routes ends at 0 (T2 below).

## Approach budget with D11 (kinematic estimate and closed loop)

Kinematic estimate (`budget2.py` in the work notes). From the moment the
box's first contact enters the checked window (L ahead of base_link; the
face of a centred 0.20 m box 0.22 m further): detection within one control
period (the held trajectory is re-checked every cycle), the plant's 0.10 s
dead time at the cruise speed, D11's braking to 0.30 m/s at the maximum
deceleration, the rest of the D9 confirmation at 0.30 m/s, then the
move-out on the candidate grid at 0.30 m/s: the shortest S within the
curvature limit, of which the first 77 % bring base_link to d 0.32 m, where
the circle clears the box's corner at its face. L needed = total - 0.22 m.
On the straight S 0.90 m sits on the curvature limit (the planner's check
takes it, a finer one puts it 0.4 % over); the estimate uses the next
horizon, S 1.05 m.

| case | v0 m/s | period s | confirmed after s | detection m | dead time m | brake m | at 0.30 m/s m | S (its peak curvature) / to d 0.32 m | total m | L needed m |
|---|---|---|---|---|---|---|---|---|---|---|
| straight, simulator | 2.00 | 0.025 | 1.00 | 0.05 | 0.20 | 0.65 | 0.10 | 1.05 (76 %) / 0.81 | 1.81 | 1.59 |
| straight, simulator | 2.00 | 0.037 | 1.11 | 0.07 | 0.20 | 0.65 | 0.13 | 1.05 (76 %) / 0.81 | 1.86 | 1.64 |
| straight, simulator | 2.00 | 0.05 | 1.00 | 0.10 | 0.20 | 0.65 | 0.10 | 1.05 (76 %) / 0.81 | 1.86 | 1.64 |
| straight, simulator | 2.00 | 0.1 | 1.00 | 0.20 | 0.20 | 0.65 | 0.10 | 1.05 (76 %) / 0.81 | 1.96 | 1.74 |
| forward lane half circle (R 2.2), simulator | 1.48 | 0.025 | 1.00 | 0.04 | 0.15 | 0.35 | 0.15 | 1.05 (98 %) / 0.81 | 1.49 | 1.27 |
| same | 1.48 | 0.037 | 1.11 | 0.05 | 0.15 | 0.35 | 0.18 | 1.05 (98 %) / 0.81 | 1.55 | 1.33 |
| same | 1.48 | 0.05 | 1.00 | 0.07 | 0.15 | 0.35 | 0.15 | 1.05 (98 %) / 0.81 | 1.53 | 1.31 |
| same | 1.48 | 0.1 | 1.00 | 0.15 | 0.15 | 0.35 | 0.15 | 1.05 (98 %) / 0.81 | 1.61 | 1.39 |
| backward lane half circle (R 1.8), simulator | 1.34 | 0.025 | 1.00 | 0.03 | 0.13 | 0.28 | 0.17 | 0.90 (95 %) / 0.69 | 1.31 | 1.09 |
| same | 1.34 | 0.037 | 1.11 | 0.05 | 0.13 | 0.28 | 0.20 | 0.90 (95 %) / 0.69 | 1.36 | 1.14 |
| same | 1.34 | 0.05 | 1.00 | 0.07 | 0.13 | 0.28 | 0.17 | 0.90 (95 %) / 0.69 | 1.34 | 1.12 |
| same | 1.34 | 0.1 | 1.00 | 0.13 | 0.13 | 0.28 | 0.17 | 0.90 (95 %) / 0.69 | 1.41 | 1.19 |
| straight, rover | 0.30 | 0.025 | 1.00 | 0.01 | 0.03 | 0 | 0.27 | 1.05 (76 %) / 0.81 | 1.11 | 0.89 |
| straight, rover | 0.30 | 0.1 | 1.00 | 0.03 | 0.03 | 0 | 0.27 | 1.05 (76 %) / 0.81 | 1.14 | 0.92 |

The half circle rows above assume a move-out at 95 to 98 % of the curvature
limit, which D13 (a) now refuses; the closed loop below is the measure.

Closed loop with the simulator's file as the plugin reads it (2.0 m/s,
3.0 m/s^2, stop approach 0.5 m, margin 0.15 m, lateral lengths at 0.30 m/s,
D11 and D13; `DISABLED_CheckLengthSweep`, run by hand: the T13 pass cases,
8 seeds at each of the 4 periods, 32 runs per cell):

| L | straight, 2.0 m/s | forward lane half circle, 1.48 m/s |
|---|---|---|
| 1.40 m | 1 of 32 pass, 31 stop in the lane (no contact, none off the road) | 32 of 32 |
| 1.50 m | 24 of 32 pass (every run at 0.025 to 0.05 s); at 0.1 s all 8 stop in the lane (no contact, none off the road) | 32 of 32 |
| 1.60 m | 32 of 32 | 32 of 32 |
| 1.80 m to 2.40 m | 32 of 32 at every length | 32 of 32 at every length |

Commanded curvature at 2.2 m: up to 40 % of the limit on the straight, up to
78 % on the half circle (0.1 s); at 1.6 m up to 93 %.

Answer to the lead's question: with the simulator file's values the pass
needs a checked length of 1.6 m in the closed loop at every period (1.5 m
at the simulator's own periods, 0.025 to 0.037 s); below it the rover stops
in its lane (no contact, never off the road, D13). The file's 2.2 m covers
it with 0.6 m to spare, and its own reason for 2.2 m (stopping
from 2.0 m/s for an obstacle that has just appeared) is the larger one. At
the rover's 0.30 m/s the 2.0 m default leaves about 1.1 m to spare.

## Test results

On `add-sim-speed-profile` (2aff927). Commands (container
`jazzy_slam_x86_64`, worktree as overlay, niced, one worker): `colcon build
--base-paths src --symlink-install --packages-select
frenet_pursuit_controller ackermann_nav2_bringup robot_bringup`, `colcon
test` and `colcon test-result --all` (domain 72, localhost discovery):
178 results, 0 failures, 0 errors, 5 disabled (the speed change's 4 sweeps
and this change's check length sweep, run by hand): frenet_pursuit_controller
105 (the speed change's 61 + 44: lane corridor 9, lane borrow 27, plugin 6
and the 2 new test executables), ackermann_nav2_bringup 69 (62 + 7 launch
cases), robot_bringup 4 (unchanged). Closed loop: the package's model of the measured plant (0.10 s dead
time and lag on speed and steering, pose noise) at control periods 0.025,
0.037, 0.05 and 0.1 s, three seeds unless said otherwise; boxes as lethal
cells of a 0.05 m grid, the 0.22 m circle as contact and 0.24 m as the band.
"Circle" is the costmap circle's clearance to lethal cells, "body" the
outline's clearance to the box. "Simulator file": the controller as the
plugin reads it from `nav2_params.yaml`, `nav2_params_follow_lane.yaml` and
`nav2_params_sim_speed.yaml`, on the simulator's drive (as `test_sim_speed`).

| test | result | status |
|---|---|---|
| T1 borrowing off: every test of `add-sim-speed-profile`, same output | 2aff927's own test binaries (its worktree's build, not rebuilt) against this build: reference line 8, planner 10, pure pursuit 4, closed loop 9, control period 9, sim speed 4 (4 disabled), plugin's 6: printed output identical apart from times; the speed change's launch tests (`test_speed_params_launch` 7, robot_bringup's `test_nav2_speed_params` 3) pass unchanged | PASS |
| T2 borrowing on, no obstacle, rover settings (straights from 0.10 m and +-10 deg, lap, both junction sequences; ideal model and plant at 4 periods) | 55 runs: largest difference to version 1 0.000 mm, no plan with d_end != 0, no borrow | PASS |
| T3 box on the forward lane's half circle | 12 of 12 reach the goal; d max 0.340-0.361 m; corners up to 0.448 m (edge line face 0.59); body 0.148-0.151 m; circle 0.018-0.019 m, no cell touched; back within 2 cm 1.42-1.82 m after the box | PASS |
| T4 the same on a straight | 12 of 12; d max 0.341-0.348 m; corners up to 0.445 m; body 0.151-0.152 m; circle 0.018-0.019 m; back 1.43-1.62 m after | PASS |
| T5 box beside the lane, an in-lane offset is enough with the clearance | d max 0.050-0.052 m, corners up to 0.144 m (centre line face 0.19), no borrow; body 0.162-0.164 m, circle 0.020-0.021 m | PASS |
| T5b in-lane offsets all in contact | borrows; d max 0.102-0.105 m, corners up to 0.199 m; body 0.161-0.164 m, circle 0.019-0.021 m; back 0.54-1.30 m after | PASS |
| T5c own lane free of contact only inside the band | no borrow; passes in its lane at d 0.071-0.077 m; circle 0.018-0.020 m | documents Findings 8 |
| T6 both lanes blocked | no borrow, d max 0.001 m; no contact in any run, with or without borrowing (body 0.034-0.088 m, circle 0.051-0.105 m); stops where version 1 stops (one cycle's travel + 1 cm) | PASS |
| T7 box inside J1's zone | as T6 (body 0.044-0.088 m) | PASS |
| T8 box within the last 1.0 m | as T6 (body 0.037-0.068 m) | PASS |
| T9 box appearing 0.6 m before its face | as T6 | PASS |
| T10 long boxes and boxes before a zone | 3.0 m box on a free road: passes, d max 0.351-0.352 m, body 0.152-0.153 m, back 1.64-1.85 m after; 2.8 m box ending 0.2 m before a zone: stops beside it in the oncoming lane before the zone (D13 (b): the held trajectory is stopped before its first pose in the zone), d 0.35 m, body 0.153-0.154 m, circle 0.020-0.021 m, no cell; 0.2 m box ending 0.8 m before a zone: stops in its lane where version 1 stops, no contact | PASS (the 2.8 m case documents D5's limit) |
| Late boxes, rover settings (0.5 to 2.0 m before the face, every 0.05 m, 4 periods, 2 seeds, 248 runs, each also with version 1 alone) | up to 1.10 m: stop in the lane, no borrow start; 1.15 m: 4 pass, 4 stop; from 1.20 m: every run passes. None off the road (corners up to 0.567 m), none touching (body 0.034 m or more), version 1 alone touching in none; no borrow started and given up; held trajectory kept in 2 plans and stopped on in 1 (1.15 m, passes that completed) | PASS |
| D13 (b): a second box in the oncoming lane 0.3 m beyond the first, appearing during the move-out (4 periods, 2 seeds) | 8 of 8 stop on the held trajectory before it, past the first box in the oncoming lane (x 5.09-5.11 m, d 0.35 m), and stand there to the end of the run (22.6-22.7 s); while standing body 0.051-0.071 m and circle 0.030-0.033 m from the boxes (over the run circle 0.021-0.022 m); on the road | PASS |
| D14: the same, 0.8 m beyond | every way back inside the band refused (24-206 per run); the rover slows on the held trajectory (4-16 plans) and goes back once a way back with the band free fits, without standing still; 8 of 8 reach the goal; circle 0.017-0.018 m, body 0.150-0.151 m, no cell; on the road (before D14: circle overlapping by up to 1 mm in 6 runs) | PASS |
| D14 in the planner (`WayBackDuringABorrowKeepsTheBandFree`) | rover 0.35 m out, borrowing, a band every way back reaches: 30 ways back refused, plan stays out at +0.20 m (the first offset clear of the band); a band only the centre and -0.05 m reach: way back to +0.05 m taken; no band: way back to 0; the same band in the own lane without a borrow: nothing refused, fewest band poses taken (d_end 0) | PASS |
| D13 (c): the fallback at the road's edge (planner) | rover at the own lane's edge line heading out, body 0.032 m beyond the corridor: stop where it stands, marked as a road stop, not a blocked lane; version 1's plan from there goes 0.084 m out without a stop | PASS |
| Room for a move-out from standstill (bench) | 0.85 m before the face at 80 % (76 % taken), 0.75 m at 100 %; at the obstacle stop (0.32 m) and after one back-up (0.62 m): none; after two (0.92 m): one | PASS (none at the stop) |
| Footprint already in contact | never moves, own lane blocked for the whole 15 s run | documents the limit |
| D9 short-lived cell (0.30, 0.60, 0.95 s) | never moves out (24 runs) | PASS |
| D9 cell jumping between stations | 0.30 m jumps: no borrow; 0.10 m jumps: borrows and passes, d max up to 0.448 m | PASS |
| D11 blocked lane slows (planner) | 1.00 m/s at 0.5 m, 0.30 m/s at 1.0 m (version 1: 2.00 both); same stop point | PASS |
| D12 band ranks the contact-free candidates (planner) | with the band d_end +0.05 m, without 0.00 | PASS |
| T11 planning time | see Planning time below | PASS |
| T12 launch | 7 cases of this change in `test_nav2_bringup_launch`: the hall's lane map to parameters (12 zones), no lane map, overlay off, argument default, the controller's parameter sources with borrowing on (3), off (2, as before) and without a course (1) | PASS |
| T13 simulator file, free lanes with borrowing on (straights, lap, both junction sequences, 4 periods) | 20 runs: largest difference to version 1 0.000 mm, no borrow, no d_end != 0 (with version 1's rule within the lane, D4) | PASS |
| T13 simulator file, passes (half circle with the hall's zones, straight; 4 periods x 3 seeds) | 24 of 24 reach the goal; d max 0.340-0.421 m; corners up to 0.515 m; body 0.150-0.152 m; circle 0.018-0.019 m, no cell; back 1.41-2.16 m after; stop at the path end within 1.4 cm | PASS |
| T13 simulator file, both lanes blocked | 12 stops, no contact (body 0.088-0.131 m), no move-out; stop within one check step + one cycle's travel + 1 cm of version 1's (the plans start at other stations once D11 slows the rover) | PASS |
| T13 simulator file, late boxes (0.5 to 2.5 m, every 0.05 m, 4 periods, 2 seeds, 328 runs) | up to 1.60 m: stop in the lane; 1.65-1.75 m: mixed; from 1.80 m: every run passes. None off the road (corners up to 0.568 m); touching only at 0.50 m (8 of 8) and 0.55 m (5 of 8), exactly where version 1 alone touches (the box appears inside its stopping distance from 2.0 m/s); no borrow started and given up; held trajectory stopped on in 2 plans (1.65 m, passes that completed) | PASS |
| Clearance default | largest tracking error during a pass: rover 5.7 mm, simulator file 12.0 mm; + 1.4 mm, needed 0.02 m, default 0.02 m | PASS |
| Plugin: off by default, zones in another frame, confirmation on the node clock, pass with a real costmap | as before (pass: y max 0.394 m, back within 2 cm at x 4.79 m, body 0.201 m, no lethal footprint) | PASS |

### Test results of D15 and D16

On `wip/borrow-view` (base 564fd89, the main tree of 2026-12-10), same commands (domain 72):
`frenet_pursuit_controller` 118 results, 0 failures, 6 skipped (the earlier 105 with 4 skipped,
plus 13: scan view 1, planner 1, closed loop 6 at the rover's settings and 2 at the simulator's
profile, plugin 3, and 2 disabled ones run by hand); `ackermann_nav2_bringup` 104, 0 failures
(unchanged by this step; the lead's count was 103, the difference not looked into);
`robot_bringup` 4; `driving_scenarios` 271. `test_lane_borrow` runs 160 s (limit 900 s).

Closed loop with the camera model (`test/camera_model.hpp`): the costmap the controller reads
holds only what the camera has seen (+-40 degrees, 640 rays, from 0.198 m ahead of base_link,
30 Hz, hits nearer than 0.3 m give no depth, marks up to 2.5 m, occlusion by nearer boxes,
marks stay, costmap update every second control cycle), and the same scans answer the view
check. "Gap": base_link's distance along the lane to the own box's near face, at the
controller's station.

| test | result | status |
|---|---|---|
| Both lanes blocked on the east half circle, simulator profile, the camera that sees the oncoming box where the simulator did (+-36.5 degrees), 4 periods x 3 seeds | before D15/D16: 12 of 12 move out (confirmed at gap 1.81-1.89 m, base_link up to 0.265-0.285 m, corners up to 0.402-0.418 m) and stand across both lanes, body 0.073-0.120 m from the boxes; D15+D16: no move out, 2-7 plans waited for the view (41-145 moves out refused), corners up to 0.092-0.096 m, the stop of version 1 (end s 5.37-5.43 against 5.39-5.43); D15 alone: the same; D16 alone: 12 of 12 given up, corners up to 0.113-0.141 m, base_link up to 0.027-0.054 m, no contact | PASS |
| The same with the nominal camera (+-40 degrees), simulator profile and rover settings | the oncoming box is in the costmap before the confirmation: no move out even before D15/D16 (0 of 12 each); with them the stop of version 1 within one check step | documents Findings 12 |
| One box, camera and D15/D16, straight | rover: 12 of 12 pass, borrow start at gap 1.88-1.92 m; simulator profile: 12 of 12, 1.56-1.67 m; no contact, on the road | PASS |
| One box, forward lane's half circle (left curve, r 2.2 m) | 0 of 12 at both settings: the rover stops before the box in its lane (first confirming plan at gap 1.88-1.92 m rover, 1.81-1.89 m simulator; 177-189 plans waited for the view); no contact | documents Findings 13 |
| One box, backward lane's half circle (right curve, r 1.8 m) | rover 8 of 12 (the 4 others stop in the lane: 0.037 s seed 1, and 0.1 s), borrow start at 1.87-1.91 m; simulator 10 of 12, 1.69-1.81 m; no contact, on the road | documents Findings 14 |
| Room for a move out at 0.30 m/s (bench, lane centre, box fully known, a scan from the rover) | without / with the view rule: straight 0.85 / 1.55 m; forward half circle 1.00 m / none up to 2.2 m (rover) and 2.4 m (simulator file); backward half circle 0.85 / 2.10 m (2.30 m with the simulator file). Refused poses: the move out's first poses outside the lane (0.40-0.60 m ahead of base_link: sensor inside the circle, outside the angles) and the poses beside the box | documents Findings 14 |
| Variant, view memory 3 s (by hand) | straight 12/12, backward half circle 12/12 at both settings, forward half circle 0/12; both lanes blocked (first-sight camera) stays in the lane | proposal |
| D16 alone (a box appears in the oncoming lane beside the own box as the move out starts; costmap knows every box; rover settings, 4 periods x 2 seeds) | 8 of 8 given up, corners up to 0.088-0.090 m, body 0.034-0.080 m from the boxes, stop within one check step + one cycle's travel + 1 cm of version 1's, no new pass; without D16: corners up to 0.426-0.440 m | PASS |
| D13 (b) unchanged with the body outside (`BoxAheadInTheOncomingLaneDuringABorrow`) | as before; no give-up | PASS |
| Planner (`MoveOutOnlyIntoSpaceInView`) | box 1.5 m ahead: no check d_end +0.35; check that sees nothing: obstacle stop, 20 refused; sees everything: same plan as without; blind only beyond the stretch: same plan; blind left of +0.30 m: refused; an in-lane plan is not checked | PASS |
| A borrow in progress is not checked (the check sees nothing from the borrow's start on) | 4 of 4 complete, no refusal | PASS |
| Scan view geometry | in view, too far, sensor inside, outside the angles, ray short of the near edge, NaN, rays outside the interval ignored, negative increment | PASS |
| Plugin with a real costmap and a published scan | no scan: stops before the box in its lane (y max 0.000 m), one INFO "not in view yet"; the camera's scan: passes (y max 0.394 m, back within 2 cm at x 4.79 m, body 0.201 m, no lethal footprint, as without the rule); the scan cut to +-10 degrees: stops in the lane, the INFO line | PASS |

### Planning time against the cycle budget

The controller server calls the plugin every 100 ms of wall time, in the
simulator and on the rover; the planner runs every fifth cycle, or at once
on an event (collision on the held trajectory, tracking error, new path).
The longest cycle is the confirming one, which plans twice (the own lane,
then with the borrow allowed: 143 candidates and the fallback with its road
check). Measured CPU time on this laptop, two runs in this round (load
average about 14 from another agent's simulator in the first; it varies by
a factor of two to three between runs):

| case | library (cell model) mean / p95 / max | plugin (costmap) mean / p95 / max |
|---|---|---|
| both lanes blocked, confirming cycle (two plans) | 1.4-2.1 / 2.2-2.7 / 2.7-3.2 ms | 2.2-2.4 / 2.9-3.2 / 3.4-3.9 ms |
| full band count during a borrow (every valid candidate has a band pose) | 6.1-9.8 / 9.7-11.8 / 11.2-13.4 ms | 1.2 / 1.6-1.8 / 1.9-2.5 ms |
| version 1, all blocked (13 candidates) | 0.1-0.2 / 0.2-0.3 / 0.4-0.6 ms | |

Worst case against the 100 ms budget. The longest cycle is the confirming
one when its second plan has to count the band (the own lane's plan, then
the full count): in the plugin 3.9 + 2.5 ms, about 6 % of the budget. In the
library's cell model, which scans every cell inside the circle for each
check (11 x 11 for the band), 3.2 + 13.4 ms here, and with the lead's
earlier full count (10.6 ms mean, 28 ms max on a more loaded laptop) 3.2 +
28 ms, about a third of the budget. D13 (b)'s check of the held trajectory
adds at most one footprint and one corridor check per pose over the checked
length (44 poses), well below the fallback's cost it replaces. A re-plan in
every cycle (a tracking error or a collision on the held trajectory in each
cycle) costs at most the same per cycle. Not measured on the Xavier NX: the
plugin's worst cycle would have to be about 15 times slower there than here
to fill the budget; I have no measured factor between the two CPUs. No
optimisation.

## Findings (for the lead)

1. **Grazing the box (round 1)**: settled by D12. Every pass of a single
   box keeps the circle 16 mm or more from the cells (two boxes close
   together: Findings 11).
2. **Stuck beside the box with a real costmap (round 1)**: settled; the
   plugin pass completes (Test results). My reading: the band keeps the
   plan off the cells, so it no longer switches between offsets that each
   just clear until a check pose touches a cell.
3. **D5's move-out towards a zone (round 1)**: settled for what the map can
   tell (D5); the 2.8 m box stays a limit.
4. **Version 1 at the simulator's limits (T13)**: settled by the speed
   change. With its file (checked length 2.2 m, stop margin 0.15 m, stop
   approach 0.5 m) version 1 alone stops clear of the boxes in every T13 run
   (both lanes blocked: body 0.088 m or more); it touches only a box that
   appears inside its stopping distance from 2.0 m/s (late boxes 0.50 and
   0.55 m before the face), where no plan can help.
5. **Version 1's stop crept at short control periods**: settled by the
   speed change's obstacle hold. No version 1 run touches a box now, at any
   period, with either file, so every stop test asserts no contact for both
   runs outright (lead's rule). Two comparisons with version 1 stay, each
   where a difference remains: the stop point (within one cycle's travel at
   0.30 m/s plus 1 cm, and one check step more with the simulator's file),
   because lane borrowing changes the approach (D11's cap, D13's road
   check) and must not move the stop; the check step because the two runs
   plan from different stations once D11 slows the rover, and the first
   contact is found on each plan's own 0.05 m grid. And in the late-box
   sweeps, contact is asserted only where version 1 alone has none, because
   with the simulator's file a box that appears 0.50 or 0.55 m before its
   face is touched by version 1 too (inside its stopping distance).
6. **A late borrow at the curvature limit, and version 1's plan replacing a
   held borrow (round 2)**: settled by D13 (lead's decision: (b) the rule,
   (c) the safety net, (a) the margin). Round 2's cause: a borrow confirmed
   late took the only free move-out at 100 % of the curvature limit; the
   next plan from the measured state found no feasible candidate, so
   version 1's plan took over, unchecked against the corridor and without
   a stop, ended "in the own lane" and the rover left the road (simulator
   limits, 4 of 8 seeds at a checked length of 1.5 m; at the rover's
   settings contact in 4 of 14 late starts). With D13, as tests (Test
   results): the late-box sweeps at both settings have no run off the road
   and no contact where version 1 alone has none; no borrow starts and is
   then given up (every stop is in the own lane before a move-out), which is
   (a)'s work. (b) acted in the sweeps only where passes and stops mix
   (held trajectory kept in 2 plans and stopped on in 1 at 1.15 m, rover
   settings; stopped on in 2 at 1.65 m, simulator file), each time until a
   valid plan replaced it and the pass completed; it is tested directly
   (`BoxAheadInTheOncomingLaneDuringABorrow`: both lanes blocked during a
   borrow, the rover stops on the held trajectory before the second box);
   (c) is tested directly in the planner (`FallbackStopsBeforeTheRoadsEdge`).
7. **The body's front corners lie outside the circle.** The front corners
   (0.2525 m from base_link) stick out of the 0.22 m circle by 0.0325 m, so
   a stop can touch the box with the body while the circle stays clear
   (seen: circle +0.007 m, body 0.000 m, in version 1). Affects every stop,
   not only this change; the rectangle footprint is a non-goal here.
8. **A lane free only inside the band is passed in the lane (D9 with D12).**
   "Blocked" counts contact only, so where an in-lane offset is free of
   contact but inside the band, the rover passes in its lane with less than
   the clearance (T5c: circle 0.018-0.020 m) and never borrows.
9. **Lane following at 2 m/s with borrowing on differed from version 1
   (found in the rebase).** At the simulator's speed the half circles are
   driven at the lateral acceleration limit, and the start state can put
   every candidate to the lane centre slightly over it; the corridor's walk
   then went on to the next end offset, 0.05 m off the centre (lane
   deviation up to 8.1 cm against version 1's 3.7 cm). Fixed with version
   1's rule within the lane (D4): identical to version 1 now.
10. **The corridor's candidates ignored `lateral_length_speed_mps` (found in
    the rebase).** Written before the speed change, they used the full
    distance the profile covers in T; with borrowing on at 2 m/s that
    brought back the growing offsets the speed change removed. Fixed: every
    corridor candidate uses version 1's lateral length (D4, Interactions).
11. **The way back between two boxes ran inside the band (round 3)**:
    settled by D14 (lead's decision: a way back must keep the band free).
    A second box in the oncoming lane 0.8 m beyond the first, seen during
    the move-out: the way back between them fitted the curvature limit but
    not with the band free, so it was taken on the fewest band poses (D12),
    and the costmap circle overlapped the boxes' cells by up to 1 mm in 6 of
    8 runs (0.025 to 0.05 s; body 0.132 m clear). With D14 every such way
    back is refused; the rover slows on its held trajectory until a way back
    with the band free fits, and goes back with the circle 0.017 m or more
    from the cells (D14).
12. **A pass into space the camera had not seen (simulator, 2026-12-10)**: settled by D15 and
    D16 (lead's rules), see D15 for the timeline. In the closed loop with the camera model
    (`test/camera_model.hpp`) the nominal camera (+-40 degrees) does not reproduce it: the
    oncoming box's nearest corner enters the scan when base_link is about 2.2 m before the own
    box's near face (1.8 m from the camera), before the confirming plan (1.81 to 1.89 m), so no
    move out starts even without D15 and D16 (0 of 12 runs at the simulator's profile, 0 of 12
    at the rover's). The simulator saw that box only at 1.4 m; why is not known (my guesses,
    not checked: the projection of the simulated depth camera, the rover's pose on the curve,
    the costmap's clearing of a corner cell hit by few rays). With the scan narrowed to
    +-36.5 degrees the model sees it there too, and then reproduces the failure: 12 of 12 runs
    move out (base_link up to 0.265-0.285 m, body corners up to 0.402-0.418 m left of the lane
    centre, the centre line's face at 0.19 m) and stand across both lanes before the oncoming
    box. With D15 and D16 no run moves out; each rule alone keeps the body in the lane too (see
    Test results).
13. **No pass on the forward lane's half circles with this camera (D15)**: on a left curve of
    radius 2.2 m with the oncoming lane inside, the poses beside a box (base_link +0.35 m, from
    0.60 m before the near face to the face) lie outside the scan's +-40 degrees at every
    distance from 3.0 m to 0.5 m (`DISABLED_WhereTheCameraSeesTheOncomingLane`: 0 of 13 in
    view at every gap, always "outside the scan's angles"; within the marking range none was
    ever in view, so a memory of seen space does not help either; with a 0.05 m circle instead
    of the footprint, i.e. nearly the poses' centres, still 0 of 13: the space itself is never in
    the scan, not just the circle's edge). So with D15 the rover stops
    before such a box in its lane: 0 of 12 at both settings. The scenario `pass_box_on_arc`
    (that place) will stop in its lane at the simulator's profile; it no longer passes. I did
    not tune this away (the brief); the choice is the lead's (Limits, and the hand-back).
    Lead's decision: D15 is off by default (D15, "Default"), so with the defaults the rover
    passes there as before D15.
14. **The move out's first poses are never in view**: the poses of a move out whose body has
    just left the own lane lie 0.40 to 0.60 m ahead of base_link (0.2 to 0.4 m ahead of the
    camera) and a few centimetres out; their 0.22 m circle contains the camera ("sensor
    inside") or spreads beyond 40 degrees. Only a long move out (the longest horizons) leaves
    the lane far enough ahead to be seen, so the room a move out needs grows (bench at 0.30
    m/s, the box fully in the costmap): straight 0.85 m without the rule, 1.55 m with it;
    backward lane's half circle 0.85 m, 2.10 m (2.30 m with the simulator's file); forward
    lane's half circle 1.00 m, none. The closed loop starts its passes at 1.56 to 1.92 m (Test
    results). These poses were in view earlier on the approach: with a view memory of 3 s (a
    test variant: a pose counts as in view if one of the scans of the last 3 s, one kept every
    0.2 s, saw it) the backward half circle passes 12 of 12 at both settings (8 and 10 of 12
    without), the straight stays 12 of 12, the forward half circle stays 0 of 12, and both
    lanes blocked stays in the lane (4 of 4 runs, simulator profile, first-sight camera).

## Limits

- Static obstacles only; there is no model of oncoming traffic. With D15
  switched on the oncoming lane counts as free only where the newest scan
  sees it at the move out (up to just past the obstacle's near face); beyond
  that stretch, and during the pass, it counts as free where the costmap
  shows it free.
- With D15 off (the default) nothing guarantees that the oncoming lane was
  seen before the body leaves the lane: unseen space counts as free, as
  before D15. D16 covers what comes into view while the body is still in
  its own lane (the pass is given up, the rover stops in its lane); an
  obstacle that comes into view only after the body has left the lane is
  D13 (b)'s case (the rover stops on its held trajectory, possibly across
  both lanes).
- D15 with the depth camera's +-40 degrees (why it is off by default): no pass on the forward lane's
  half circles of the hall (Findings 13), and a move out needs more room
  before the box (Findings 14): 1.55 m on a straight, about 2.1 m on the
  backward lane's half circle (bench). A box seen later is stopped for in
  the lane.
- D15 trusts the scan: a NaN ray in the circle's bearing interval blocks the
  pass, a +inf ray counts as free. If the simulated or real depth camera
  gives NaN for free space, no pass ever starts; if it gives +inf for rays it
  could not measure (too near, dark), unseen space counts as seen.
- Sensor range: the depth scan reaches about 2.5 m, forward only. A pass at
  0.30 m/s takes about 3 m (out, beside, back), about 10 s; with an oncoming
  vehicle at the same speed the gap closes by 6 m in that time, so the rover
  would have to see about 6 m ahead when it moves out (my estimate). The
  scan is far too short to see oncoming traffic in time.
- Nothing beyond the checked length is known (D5): a box longer than the
  room before the next zone can leave the rover beside it in the oncoming
  lane, stopped on the held trajectory before the zone (D13 (b)). The same
  for a second box that blocks the oncoming lane during a borrow. No
  reverse: it stays there.
- A gap too short for a way back with the clearance leaves the rover
  stopped in the oncoming lane before the second box (D14 with D13 (b));
  Nav2's recovery (wait, back-up) follows; there is no other way out.
- A box seen late is stopped for in the own lane (D13 (a)): it needs about
  1.2 m before its face at the rover's settings and 1.8 m with the
  simulator's file for a pass, less than that ends in a stop (measured
  before D15, with a costmap that knows the box at once; D15 asks for more,
  Findings 14).
- D13 (c) stops `obstacle_stop_margin_m` before the first pose further out
  than the start; a rover already at the road's edge heading out gets a
  stop where it stands, which the plant cannot hold at speed: a last net,
  not a guarantee.
- Costmap memory: beside the box the camera cannot see it (forward view),
  and closer than 0.3 m it cannot see it either (the lead's measurement at
  the stop, Context). During a pass the plan relies on the local costmap's
  memory of the box. A costmap clear while the rover is beside the box
  removes the box, and the next plan sees a free own lane and returns into
  it. No workaround in the plugin; the recoveries are being changed
  separately.
- A rover whose footprint already touches a lethal cell stays held by
  version 1's stop (every candidate is in contact at its first pose); Nav2's
  progress checker then ends the attempt and the recovery (wait, or back up)
  takes over. No special rule (lead's decision); documented by its test.
- The closed-loop plant was measured at 0.30 m/s; the numbers at 2.0 m/s
  are provisional.
- The simulator has not been run with D15 and D16 (it was run before them,
  2026-12-10, Findings 12).

## Simulator checks (written, not run)

Four scenario files of the runner (`src/driving_scenarios/scenarios/`), each with
`session: {speed_profile: rover, lane_borrow: true}`: `pass_box_on_arc` (box on
the forward lane at the top of the east half circle, road s 8.14, goal before
J2's zone at s 11.5), `both_lanes_blocked` (boxes side by side in both lanes
there), `no_pass_in_junction` (the `stop_for_box` box at s 3.5 inside J1's
zone, goal `check_one_b`) and `no_pass_near_goal` (goal 0.6 m of lane after the
box). Every limit says in the file where it comes from. They run at the rover's
speed (0.30 m/s, where the approach budget fits everywhere); at 2.0 m/s with D11
and D13 the pass needs a checked length of at least 1.6 m (Approach budget), and
the simulator's file gives 2.2 m, but no scenario is written for that yet.

### Simulator checks: what the runner got

The runner on the main branch (2b0ae39, with the speed profile and the PX4
watches on top) already had what the four scenarios use as it is: boxes on any
lane (`{lane: {road, lane, s, offset}}`), `add_entity` / `delete_entity` by
event, `acquire_position` to a lane position, the stop triggers, and the
verdicts `goal`, `stop_error`, `min_clearance_m`, `clearance_at`,
`forward_after_stop`, `backward_m`, `tilt_deg`, `position_state`. Its lane guard
(base_link more than 0.30 m from every lane centre aborts the drive) holds during
a pass: at the pass offset 0.35 m base_link is 0.05 m from the oncoming lane's
centre; a rover leaving the road trips it. Its samples locate base_link on the
lane it heads along (`course_map` `locate` with the yaw), which during a pass is
the own lane.

Added (add-driving-scenarios D10, the smallest set for a first check):

| need | addition |
|---|---|
| a session with lane borrowing | `start_sim_session.sh --lane-borrow` (only with a course that has roads and `--lane-controller frenet`, else exit 2) adds `lane_borrow:=true` to the launch line, says it in its summary and writes `LANE_BORROW=true\|false` to `session.env`; scenario key `session.lane_borrow: true\|false\|any` (default any) compared by the runner and `run_scenario.sh`, `--describe` prints `SCENARIO_LANE_BORROW`, `run_scenario.sh` starts a session with `--lane-borrow` for `true` |
| the stack really borrows | the runner reads `controller_server/FollowLane.lane_borrow` and gives NOT RUN when it does not match (a stack without the parameter counts as false); it records it with `borrow_max_speed_mps`, `pass_clearance_m` and `collision_check_length_m` |
| the body's corners against a named lane | verdict `corner_offset: {lane: {road, lane}, from_s, to_s, left_max_m, right_max_m}`, one stretch or a list: the largest corner offset left and right of the named lane's centre over the samples on that stretch; the report gives the path driven with a corner beyond the centre line's inner face and its road stations |

The limits the scenarios take: `pass_box_on_arc` left 0.54 m over the route
(T3's rule: base_link at most the first free grid offset 0.35 m, 0.40 m with one
cell more, plus one step, 0.45 m; its farthest corner 0.536 m on this half
circle), right 0.19 m (the right edge line's face), and left 0.19 m over the
path's last metre (`no_borrow_before_path_end_m`); the three refusals left and
right 0.19 m over the route (never across a line) with the stop verdicts of
`stop_for_box`.

Left out, not needed for a first check at the rover's speed:

- A lane deviation that skips the pass (`except_road_s`): the four judge
  `corner_offset`; `lane_keep_lap` keeps judging the lane deviation.
- The speed while across the centre line (`max_speed_across`): at speed profile
  `rover` every lane speed is 0.30 m/s, equal to `borrow_max_speed_mps`. Needed
  for a pass at the simulator's profile.
- Borrow starts and backs counted from FollowLane's INFO lines on `/rosout`
  (`borrows`): the corner offsets say whether the rover moved out; the lines are
  in the session's `sim.log` for a look. A status topic of FollowLane would be
  firmer than the log text, later.
- The simulator's speed profile for these scenarios (they declare `rover`).

Not needed any more: a speed limit action (the speed profile is a session key),
and "the stop against version 1's stop point" (`clearance_at` and
`forward_after_stop` hold the stop as `stop_for_box` does).

### Simulator checks after D15 and D16: what to watch

Written while D15 was on by default. With D15 off (the default since the lead's decision) the
configure line says "no view rule", no "not in view yet" line is expected, `both_lanes_blocked`
relies on D16 ("pass given up" while the body is in the lane, then the stop in the lane) and
`pass_box_on_arc` is expected to pass as before D15. The list as written for D15 on:

Not run here (the brief: no simulator). At the simulator's profile:

- `both_lanes_blocked`: expected a stop in the own lane before the boxes
  with no move out (`corner_offset` left within 0.19 m). In `sim.log`:
  "lane blocked, the oncoming lane beside the obstacle is not in view yet"
  (every 2 s while it waits), no "passing through the oncoming lane"; if the
  simulator still starts a pass, "pass given up" must follow while the body
  is in the lane. The configure line must name the view rule with `/scan`.
- `pass_box_on_arc`: expected to FAIL its `goal` verdict now: the rover
  stops before the box in its lane and waits (Findings 13); the progress
  checker and the lane tree's recovery follow. That is the rule as given,
  not a bug; the scenario needs the lead's decision (Limits).
- Before judging either: `/scan` must carry +inf (not NaN) for rays that see
  nothing within the camera's range, the scan's frame must resolve in TF at
  the scan's stamp, and its age on the node clock must stay below 0.5 s
  (with sim time). Any of these failing shows as the INFO line and no pass
  anywhere, also on straights.

## Risks / Trade-offs

- [Lane borrowing in the stack] → the overlay keeps it off and the launch
  argument defaults to false; nothing changes unless someone switches it on
  (and then only on lanes, with the course's lane map).
- [Full band count above 10 ms in the library's cell model] → 2.5 ms at
  most in the plugin with the real costmap, and either fits the 100 ms
  cycle (Planning time); not optimised (checking both footprints at a pose
  in one query is a possible saving, not measured).
- [Two plans in the confirming cycle] → within the 100 ms budget.
- [The way back refused inside the band (D14)] → a rover in a gap that
  fits a way back only inside the clearance waits on its held trajectory or
  stays there; measured in the closed loop only.
- [A string parameter for polygons] → validated at configure; a parse error
  disables borrowing with a warning.
