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
back) gets a speed profile capped at `borrow_max_speed_mps` (0.50 m/s, the
user's pass speed since 2026-12-10; 0.30 m/s before) that
brakes down to it from the start speed at the profile's `max_decel`
(`SpeedProfile::capFromStart`); the body may be outside the own lane only
where that profile is down to the cap. Version 1's profile is unchanged
(`SpeedProfile::build` has its old signature again). The lateral
acceleration check uses the candidate's own curvature (reference curvature
plus lateral motion, exact Frenet formula from d, d', d'') at the profile's
speed at every checked station over the lateral move [0, S].

At 0.50 m/s the lateral acceleration limit (1.0 m/s^2) does not bind on a
move out: within D13 (a)'s 80 % of the curvature limit (1.78 1/m) a move out
has at most 0.25 x 1.78 = 0.44 m/s^2. The same lateral lengths are taken as
at 0.30 m/s, none newly refused (`MoveOutLimitsAtThePassSpeed`, 2026-12-10:
moves to +0.35, +0.40 and +0.45 m from the lane centre on the straight and
both half circles, the simulator file's lengths T x 0.30 m/s, which the
capped profile's 0.50 T does not shorten: e.g. to +0.35 m 1.05 to 2.40 m on
the straight and the backward lane's half circle, 1.35 to 2.40 m on the
forward lane's; the rover's file cruises at 0.30 m/s, below the cap, so
nothing changes there).

Beyond S the parallel offset is not checked (as in version 1): there the
curvature is kappa / (1 - kappa d_end); own-lane offsets of plus or minus
0.05 m on the 2.2 m half circle at 1.48 m/s give 1.02 m/s^2 (2 % over),
borrow offsets at 0.50 m/s are far below (+0.35 m: 0.14 m/s^2 on the forward
lane's half circle, 0.12 m/s^2 on the backward lane's). Not changed (lead: only if a few
lines): the fix that keeps the choice as it is caps the speed profile with
the offset's curvature, a further backward and forward pass per candidate;
a plain check beyond S instead rejects those own-lane offsets on the half
circle at the simulator's speed and changes the choice there.

### D11. Slow down while the own lane is blocked (lead's rule)

From the first plan whose own lane is blocked (D9), and for as long as the
block lasts, the plan's speed profile (version 1's obstacle stop) is capped
at the smaller of the target speed and `borrow_max_speed_mps`, braking down
to it from the start speed at `max_decel`. The D9 confirmation time runs
during the braking. At 0.30 m/s cruise (the rover) it changes nothing; at
2.0 m/s the rover is down to the pass speed 0.50 m/s 0.625 m after the first
blocked plan instead of braking late for the stop point
(`BlockedLaneSlowsToTheBorrowSpeed`, 2026-12-10: 1.00 against 2.00 m/s at
0.5 m, 0.50 against 2.00 m/s at 1.0 m, same stop point; with 0.30 m/s it was
down 0.65 m after the first blocked plan). With borrowing on, the cap also
applies on paths or stretches where borrowing is not allowed (zones, path
end, zones in another frame): there the rover approaches at 0.50 m/s and the
stop is commanded from `min_speed_mps` (0.30 m/s, the simulator file's
`stop_approach_m` over the last 0.5 m); with borrowing off nothing changes.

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
| simulator (2.0 m/s, T13), pass at 0.30 m/s (before 2026-12-10) | 10.9 mm | 11.3 mm | 12.1 mm | 11.7 mm |
| simulator (2.0 m/s, T13), pass at 0.50 m/s (2026-12-10) | 9.8 mm | 9.1 mm | 9.7 mm | 8.2 mm |

12.1 + 1.4 = 13.6 mm, rounded up 0.02 m. Re-derived at the pass speed 0.50
m/s (2026-12-10, the same test, both settings, all four periods): the
largest is 9.8 mm (simulator, 0.025 s), 9.8 + 1.4 = 11.2 mm, rounded up
0.02 m: the default stays 0.02 m. The rover's row is unchanged (it cruises at
0.30 m/s, below the cap). A first run with 0.03 m gave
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
  every re-plan repeats this check. Since 2026-12-11 the re-plan's check
  takes the poses where the held trajectory's own plan checked them (its
  start plus whole check steps): between two of them the footprint can cut
  up to 1.4 mm into a cell, and a body corner can reach a millimetre
  further out, than the plan saw; checked from base_link's station
  instead, such a pose blocked a free pass, and left a rover beside its box
  1 mm "out of the corridor" at its own station, stopped there for good
  (Findings 17). The every-cycle check (a re-plan trigger only) is
  unchanged. Before, the plan on the own end offsets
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

**Superseded by D17 (2026-12-10, user's decision): the code below (`scan_view`, the planner's
view refusal, `borrow_view_max_age_s`) is removed; the text stays as the record of why.**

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

### D16. A pass blocked before the body left the lane is given up (lead's rule; as built after the simulator's give-up, 2026-12-11)

During a borrow, when the re-plan finds no valid candidate (`PlanStats::own_offsets_only`), the
order is (the lead's R1 and R3, Findings 17; R2 measured and not built):

1. **The held pass is checked first (R1).** The held trajectory is checked as D13 (b) checks it
   (`FrenetPlanner::firstBlocked`: free of contact and inside the corridor with borrowing allowed,
   from base_link's station over `collision_check_length_m`), on the poses its own plan was checked
   on: its start s0 plus whole check steps (the argument `grid_s0`), not base_link's station plus
   whole steps. Free: it stays the plan (`held_kept`), whatever the re-plan found and also while the
   body is still inside the own lane. A pass is given up only when its held trajectory is blocked.
2. **Blocked, body inside the own lane (the corridor's own-lane test on the measured pose, as
   "back in the own lane" uses it): given up (D16).** The borrow ends, the plan is the own lane's
   (version 1's obstacle stop with D11's speed and D13 (c)'s road check, the plan
   `FrenetPlanner::plan` already made), the confirmation count starts again from this plan (a new
   pass needs a new confirmation, D9, and with D17 the view), `pass_given_up`, INFO "pass given up:
   the pass trajectory is blocked by an obstacle / by the lane corridor's edge at <s> m along the
   path (<s - s_rover> m ahead), stopping in the own lane".
3. **Blocked, body already outside the own lane:** D13 (b) unchanged (the rover stops on the held
   trajectory before its first blocked pose).
4. **A move out keeps the band free (R3, `FrenetPlanner`, the twin of D14).** A candidate from
   inside the own lane to an end outside it with a pose in the band is refused and not counted for
   the band (`PlanStats::move_out_band_refusals`, named in the plan debug line). A box that leaves
   room for a move out only inside the clearance is stopped for in the own lane, and while the body
   is still in its lane a re-plan does not swap the held move out (band free when the pass started)
   for one inside the clearance; with nothing valid, step 1 keeps the held one.

`StepResult::pass_blocked_s` and `pass_blocked_on_road` say where and what blocked the held pass
(set when the pass is given up or the rover stops on it). The switch
`LaneBorrowParams::give_up_blocked_move_out` (default true, not a plugin parameter) still exists
only for the tests that show the case without D16: off, a blocked held pass is always stopped on
(D13 (b)).

**R2 (the lead's: give up only if the own lane's stop plan keeps the body inside the own lane,
else stop on the held trajectory) is not built.** With R1 (on the plan's poses) and R3 it never
fired in any sweep (no held pass was blocked with the body still in the lane), so it changes none
of the acceptance runs; where it does fire, an oncoming box that appears 0.5 to 0.6 s after the
move out started (`DISABLED_OncomingBoxDuringTheMoveOut`, simulator profile), it took the body
further out: the rover followed its held pass to the stop before the oncoming box, corners at the
end 0.440 and 0.447 m, against 0.228 and 0.291 m when the pass is given up (rover settings: never
fired, all given up, corners at most 0.110 m). Both leave the body over the centre line in that
case; neither is a way back (both lanes are blocked). The lead's choice; the code of R2 is a few
lines (an `insideCorridor` own-lane check of the plan taken, from base_link's station to its
stop).

Why (Findings 17): the simulator's give-up and the model's (late boxes, 0.85 m before the face at
the simulator's profile, 0.84 m at the rover's) were re-plans from inside a move out that found
nothing valid while the held pass was free (D13 (a)'s move-out share applies to every candidate
that starts in the own lane and ends outside it, also in the middle of a move out), or was found in
contact only between the poses its plan had checked (less than the 1.4 mm the band covers). The own
lane's stop plan that D16 then took is the candidate that gets furthest before the box (version
1's fallback), which from a rover already turning out is the one that bends out most: its body
went 0.14 to 0.16 m beyond the own lane in the plan, and the rover stood half outside. R3 because
R1 alone let one late pass keep a held move out that had been taken inside the band, and complete
it with the costmap circle in the box's cells by less than 0.5 mm.

With D17 D16 also ends a wait for the view: the rover moving to, or standing at, the commit point
has its body inside the own lane, so when the oncoming lane turns out blocked once the camera sees
it, the held move out is blocked, and the own lane's stop (the rover stands at the lane edge,
heading along the lane) stays in the lane: the pass is given up and the rover stops before the box.

History: D16 as first built (2026-12-10) gave the pass up whenever the re-plan found no valid
candidate with the body inside the own lane, without looking at the held trajectory or at where the
own lane's stop plan goes; the simulator's `pass_box_on_straight` showed the result (Findings 17).

### D17. The view rule as a hold at the lane edge: seen space with a memory, a commit point (user's decision, 2026-12-10; an option, off by default)

The user's words: "build the form till oncoming lane was seen". D15 was too strict for this
camera: from the lane centre the space beside a box on a left curve is never in the scan
(Findings 13), and the move out's first poses outside the lane are never in view at the moment
of planning (Findings 14). With D15 off unseen space counted as free, and only D16 protected,
and only if the obstacle came into view while the body was still in its lane. D17 replaces D15:

1. **Seen space, with a memory** (`seen_space.{hpp,cpp}`, ROS-free). A grid in the local
   costmap's frame and cell size (0.05 m) keeps for each cell the time it was last seen. A scan
   marks the cells along each ray from the sensor (Amanatides-Woo traversal) up to the ray's
   range, at most `borrow_view_max_range_m` (2.5 m, where the costmap stops marking): NaN, -inf
   and returns nearer than `range_min` mark nothing; +inf and returns beyond `range_max` mark up
   to min(2.5 m, `range_max`); the cell of a hit counts as seen, nothing behind it. The cells the
   costmap circle overlaps where base_link stood at the scan's stamp count as seen too. A cell
   counts as seen for `borrow_view_memory_s` (30 s; the design already relies on the costmap's
   unlimited memory of free space and of the box beside the rover, static world; longer than a
   wait at the lane edge should last). The memory is a fixed window of n x n slots (n = the
   costmap's width in cells, 160 for the 8 m rolling window), a cell (i, j) kept in slot
   (i mod n, j mod n) with its own indices: it follows the rover with no copying and no
   allocation after configure. Cost of one scan (640 rays that all reach 2.5 m, the most cells,
   41 140 written): CPU mean 272 us, p95 299 us, max 751 us on this laptop
   (`SeenSpaceMarksAndForgets`).
2. **The plugin feeds it.** The subscription of `borrow_view_scan_topic` (sensor QoS, only with
   lane borrowing) queues every scan (at most 64); each control cycle marks the queued scans with
   the sensor's pose and base_link's pose from TF at the scan's stamp (costmap frame); a scan whose
   transform is not there yet is tried again in the next two cycles, then dropped (a scan without
   a transform marks nothing). The seen space is touched by the control thread only, so it needs
   no lock; the queue has its own mutex. The view check of a pose takes it into the costmap frame
   with the cycle's path-to-costmap transform.
3. **A pose is in view** when every cell the costmap footprint's circle (for a polygon its
   circumscribed circle) overlaps at that pose was seen within the memory, at the node clock's
   time of the cycle.
4. **The stretch** (as D15): every checked pose (0.05 m) of the chosen move out whose body is
   outside the own lane, from its start up to the own lane's first contact (of the confirming
   plan, kept for the borrow) plus `borrow_view_beyond_contact_m` (0.22 m).
5. **The commit point.** A move out is never refused for the view; the planner's choice stays
   D4's. If the stretch of the chosen move out is in view, the pass runs as before, without a
   stop. If not, the same trajectory is kept, but its speed profile stops at the commit point:
   the last station from the plan's start up to which the body stays inside the own lane (the
   corridor's own-lane test that "back in the own lane" and D16 use; found on the 0.05 m grid and
   narrowed to 1 mm, `FrenetPlanner::ownLaneEnd`), less `borrow_view_stop_margin_m`. The stop is
   built like the obstacle stop: `SpeedProfile::build` to that station from the plan's start
   speed, capped at the pass speed (`capFromStart`), the half-cycle rule, and the obstacle hold
   (`Trajectory::view_stop` holds as `obstacle_stop` does: the hold ends with a plan without such
   a stop, or when the stop point moves on by 0.10 m).
6. **While the view is missing** the held move out's stretch is checked against the seen space
   every cycle (when no other re-plan reason fired); once it is seen, a re-plan follows at once
   (`ReplanReason::kViewCleared`). Every move out planned while the view is pending (the cycle
   re-plans, the view-cleared one) is checked again: seen, the pass goes on with its normal
   profile (a rover that has not stopped yet does not stop); not seen, it gets its own commit
   point. Past this check the pass is not checked again (D13 (b) and D16 take over). During the
   wait D13 (b)'s stop on the held trajectory (only with the body outside the lane, which the
   commit point prevents) never lies beyond the commit point.
7. **Still missing at the commit point**: the rover stands there, its body in the own lane, for
   as long as the lane stays blocked and the stretch unseen; INFO, throttled to 2 s: "lane
   blocked, waiting at the lane edge: the oncoming lane beside the obstacle has not been seen
   yet". No time-out of its own (Nav2's progress checker ends the attempt). If the own lane
   becomes free meanwhile, the plan ends in the own lane and the borrow ends as before; if the
   oncoming lane turns out blocked, D16 gives the pass up. Other log lines: the borrow start line
   adds "the oncoming lane beside the obstacle has not been seen yet: moving out up to the lane
   edge only, at <commit point> m"; when it is seen, INFO "the oncoming lane beside the obstacle
   has been seen: passing"; the plan debug line names the commit point. `StepResult` has
   `view_pending` (with `s_commit`), `stopped_for_view` and `view_cleared`.
8. **Parameters** (refused at configure when not positive / negative):
   `borrow_view_scan_topic` (empty = no rule), `borrow_view_max_range_m` 2.5,
   `borrow_view_beyond_contact_m` 0.22, `borrow_view_memory_s` 30 (new),
   `borrow_view_stop_margin_m` 0.0 (new). `borrow_view_max_age_s` is removed: a scan is marked
   once, at its stamp's time, and how long it counts is the memory's business; nothing is left
   for an age limit to decide.

**The margin** (`DISABLED_CommitPointMarginSweep`, 2026-12-10): the camera cut so that it never
sees the oncoming lane beside the box (that run: the part beyond the centre line within 1.0 m of
the box's centre; the tests now use 0.6 m, which does not move the commit point), the rover
waiting at the commit point; the largest body
corner left of the own lane's centre while the view was missing, over the three single-box cases,
four periods and three seeds, at the rover's settings on the measured plant and three variants
(dead times x1.6, steering lag 0.19 s, speed lag 0.11 s) and at the simulator's profile on its
plant and the four variants of `test_sim_speed`:

| margin | rover, measured plant | rover, worst variant | simulator, measured plant | simulator, worst variant |
|---|---|---|---|---|
| 0.00 m | 0.172 m | 0.176 m | 0.174 m | 0.183 m (speed lag 0.11 s, forward half circle) |
| 0.02 m | 0.167 m | 0.172 m | 0.169 m | 0.174 m |
| 0.05 m | 0.160 m | 0.163 m | 0.160 m | 0.163 m |
| 0.10 m | 0.148 m | 0.152 m | 0.144 m | 0.149 m |

Every margin keeps the corners inside the centre line's inner face (0.19 m): the commit point is
already 0.02 m inside it (the corridor's `line_margin_m`), and the stop overshoots that by 13 mm
at most. Default 0.0 m, the smallest; a larger margin also stops the rover earlier, with less
heading towards the oncoming lane, which is what lets the camera see it (Findings 16).

**Default: off** (`borrow_view_scan_topic` empty, the brief's rule: on only if the acceptance is
met). It is not met on the forward lane's half circles: one box there passes in 10 of 12 runs at
the rover's settings and 4 of 12 at the simulator's profile; the other runs wait at the commit
point for good (Findings 16, Test results of D17). Every other case of the acceptance passes.
With the rule off nothing differs from before (the library gets no view check; the earlier tests
are unchanged).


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
  `borrow_max_speed_mps` (0.50 m/s since 2026-12-10, 0.30 m/s before), braking down to it at the maximum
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
  changes: D11 brings the rover to the pass speed before the confirmation
  (2026-12-10: braking from 2.0 to 0.50 m/s takes 0.50 s and 0.625 m, the
  confirmation 1.0 s), and at 0.50 m/s the capped profile covers 0.50 T in
  T, more than T x 0.30 m, so the lateral length is T x 0.30 m and the
  move-outs keep their lengths (0.60 to 2.40 m for T 2 to 8 s), as at the
  0.30 m/s before (`MoveOutLimitsAtThePassSpeed`).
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

Re-derived for the pass speed 0.50 m/s on 2026-12-10 (`budget3.py` in the work notes, the
same model as `budget2.py` of the earlier round, which it reproduces with 0.30 m/s). From the
moment the box's first contact enters the checked window (L ahead of base_link; the face of a
centred 0.20 m box 0.22 m further): detection within one control period (the held trajectory
is re-checked every cycle), the plant's 0.10 s dead time at the cruise speed, D11's braking to
the pass speed (0.50 m/s) at the maximum deceleration, the rest of the D9 confirmation at the
pass speed, then the move-out on the candidate grid: the shortest S within the curvature
limit, of which the first 77 % bring base_link to d 0.32 m, where the circle clears the box's
corner at its face (the simulator file's lateral lengths are T x 0.30 m at either pass speed).
L needed = total - 0.22 m. On the straight S 0.90 m sits on the curvature limit (the planner's
check takes it, a finer one puts it 0.4 % over); the estimate uses the next horizon, S 1.05 m.

| case | v0 m/s | period s | confirmed after s | detection m | dead time m | brake m | at the pass speed m | S (its peak curvature) / to d 0.32 m | total m | L needed m |
|---|---|---|---|---|---|---|---|---|---|---|
| straight, simulator | 2.00 | 0.025 | 1.00 | 0.05 | 0.20 | 0.62 | 0.20 | 1.05 (76 %) / 0.81 | 1.89 | 1.67 |
| straight, simulator | 2.00 | 0.037 | 1.11 | 0.07 | 0.20 | 0.62 | 0.26 | 1.05 (76 %) / 0.81 | 1.96 | 1.74 |
| straight, simulator | 2.00 | 0.05 | 1.00 | 0.10 | 0.20 | 0.62 | 0.20 | 1.05 (76 %) / 0.81 | 1.94 | 1.72 |
| straight, simulator | 2.00 | 0.1 | 1.00 | 0.20 | 0.20 | 0.62 | 0.20 | 1.05 (76 %) / 0.81 | 2.04 | 1.82 |
| forward half circle (R 2.2), simulator | 1.48 | 0.025 | 1.00 | 0.04 | 0.15 | 0.32 | 0.29 | 1.05 (98 %) / 0.81 | 1.61 | 1.39 |
| forward half circle (R 2.2), simulator | 1.48 | 0.037 | 1.11 | 0.05 | 0.15 | 0.32 | 0.34 | 1.05 (98 %) / 0.81 | 1.68 | 1.46 |
| forward half circle (R 2.2), simulator | 1.48 | 0.05 | 1.00 | 0.07 | 0.15 | 0.32 | 0.29 | 1.05 (98 %) / 0.81 | 1.64 | 1.42 |
| forward half circle (R 2.2), simulator | 1.48 | 0.1 | 1.00 | 0.15 | 0.15 | 0.32 | 0.29 | 1.05 (98 %) / 0.81 | 1.72 | 1.50 |
| backward half circle (R 1.8), simulator | 1.34 | 0.025 | 1.00 | 0.03 | 0.13 | 0.26 | 0.31 | 0.90 (95 %) / 0.69 | 1.43 | 1.21 |
| backward half circle (R 1.8), simulator | 1.34 | 0.037 | 1.11 | 0.05 | 0.13 | 0.26 | 0.36 | 0.90 (95 %) / 0.69 | 1.50 | 1.28 |
| backward half circle (R 1.8), simulator | 1.34 | 0.05 | 1.00 | 0.07 | 0.13 | 0.26 | 0.31 | 0.90 (95 %) / 0.69 | 1.46 | 1.24 |
| backward half circle (R 1.8), simulator | 1.34 | 0.1 | 1.00 | 0.13 | 0.13 | 0.26 | 0.31 | 0.90 (95 %) / 0.69 | 1.53 | 1.31 |
| straight, rover | 0.30 | 0.025 | 1.00 | 0.01 | 0.03 | 0 | 0.27 | 1.05 (76 %) / 0.81 | 1.11 | 0.89 |
| straight, rover | 0.30 | 0.1 | 1.00 | 0.03 | 0.03 | 0 | 0.27 | 1.05 (76 %) / 0.81 | 1.14 | 0.92 |

Against the pass speed 0.30 m/s (the earlier table) the simulator rows need 0.07 to 0.13 m more:
the braking ends 0.03 m sooner, but the rest of the confirmation is driven at 0.50 m/s
instead of 0.30 m/s (straight 1.67-1.82 m against 1.59-1.74 m). The rover rows do not change
(0.30 m/s cruise, below the cap).

The half circle rows above assume a move-out at 95 to 98 % of the curvature
limit, which D13 (a) now refuses; the closed loop below is the measure.

Closed loop with the simulator's file as the plugin reads it (2.0 m/s,
3.0 m/s^2, stop approach 0.5 m, margin 0.15 m, lateral lengths at 0.30 m/s,
D11 and D13; `DISABLED_CheckLengthSweep`, run by hand: the T13 pass cases,
8 seeds at each of the 4 periods, 32 runs per cell), pass speed 0.50 m/s
(2026-12-10):

| L | straight, 2.0 m/s | forward lane half circle, 1.48 m/s |
|---|---|---|
| 1.40 m | 0 of 32 pass, 32 stop in the lane (no contact, none off the road) | 0 of 32, 32 stop in the lane (no contact) |
| 1.50 m | 3 of 32 pass (0.025 s), 29 stop in the lane (no contact, none off the road) | 29 of 32 pass (0.037 s: 5 of 8); at 0.1 s 4 of the 8 passes touch the box |
| 1.60 m | 32 of 32 | 32 of 32 |
| 1.80 m to 2.40 m | 32 of 32 at every length | 32 of 32 at every length |

Commanded curvature at 2.2 m: up to 38 % of the limit on the straight, up to 49 % on the half
circle; at 1.6 m up to 82 %. With the pass speed 0.30 m/s (before): 1.40 m 1 of 32 on the
straight and 32 of 32 on the half circle, 1.50 m 24 of 32 and 32 of 32, from 1.60 m 32 of 32.

Answer to the lead's question: with the simulator file's values the pass needs a checked length
of 1.6 m in the closed loop at every period, at the pass speed 0.50 m/s as at 0.30 m/s; at
1.5 m only some runs pass, and 4 passes on the half circle at 0.1 s touch the box. Below 1.6 m
the rover stops in its lane (no contact, never off the road, D13). The file's 2.2 m covers it
with 0.6 m to spare (not more than 2.0 m is needed, so the file is not changed), and its own
reason for 2.2 m (stopping from 2.0 m/s for an obstacle that has just appeared) is the larger
one. At the rover's 0.30 m/s the 2.0 m default leaves about 1.1 m to spare.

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
| Late boxes, rover settings (0.5 to 2.0 m before the face, every 0.05 m, 4 periods, 2 seeds, 248 runs, each also with version 1 alone) | up to 1.10 m: stop in the lane, no borrow start; 1.15 m: 4 pass, 4 stop; from 1.20 m: every run passes. None off the road (corners up to 0.567 m), none touching (body 0.034 m or more), version 1 alone touching in none; no borrow started and given up; held trajectory kept in 2 plans and stopped on in 1 (1.15 m, passes that completed). After the give-up fix (2026-12-11, R3): up to 1.20 m stop in the lane, from 1.25 m every run passes; none given up, none off the road, none touching | PASS |
| D13 (b): a second box in the oncoming lane 0.3 m beyond the first, appearing during the move-out (4 periods, 2 seeds) | 8 of 8 stop on the held trajectory before it, past the first box in the oncoming lane (x 5.09-5.11 m, d 0.35 m), and stand there to the end of the run (22.6-22.7 s); while standing body 0.051-0.071 m and circle 0.030-0.033 m from the boxes (over the run circle 0.021-0.022 m); on the road | PASS |
| D14: the same, 0.8 m beyond | every way back inside the band refused (24-206 per run); the rover slows on the held trajectory (4-16 plans) and goes back once a way back with the band free fits, without standing still; 8 of 8 reach the goal; circle 0.017-0.018 m, body 0.150-0.151 m, no cell; on the road (before D14: circle overlapping by up to 1 mm in 6 runs) | PASS |
| D14 in the planner (`WayBackDuringABorrowKeepsTheBandFree`) | rover 0.35 m out, borrowing, a band every way back reaches: 30 ways back refused, plan stays out at +0.20 m (the first offset clear of the band); a band only the centre and -0.05 m reach: way back to +0.05 m taken; no band: way back to 0; the same band in the own lane without a borrow: nothing refused, fewest band poses taken (d_end 0) | PASS |
| D13 (c): the fallback at the road's edge (planner) | rover at the own lane's edge line heading out, body 0.032 m beyond the corridor: stop where it stands, marked as a road stop, not a blocked lane; version 1's plan from there goes 0.084 m out without a stop | PASS |
| Room for a move-out from standstill (bench) | 0.85 m before the face at 80 % (76 % taken), 0.75 m at 100 %; at the obstacle stop (0.32 m) and after one back-up (0.62 m): none; after two (0.92 m): one | PASS (none at the stop) |
| Footprint already in contact | never moves, own lane blocked for the whole 15 s run | documents the limit |
| D9 short-lived cell (0.30, 0.60, 0.95 s) | never moves out (24 runs) | PASS |
| D9 cell jumping between stations | 0.30 m jumps: no borrow; 0.10 m jumps: borrows and passes, d max up to 0.448 m | PASS |
| D11 blocked lane slows (planner) | 1.00 m/s at 0.5 m, 0.30 m/s at 1.0 m (version 1: 2.00 both); same stop point. Pass speed 0.50 m/s (2026-12-10): 1.00 m/s at 0.5 m, 0.50 m/s at 1.0 m | PASS |
| D12 band ranks the contact-free candidates (planner) | with the band d_end +0.05 m, without 0.00 | PASS |
| T11 planning time | see Planning time below | PASS |
| T12 launch | 7 cases of this change in `test_nav2_bringup_launch`: the hall's lane map to parameters (12 zones), no lane map, overlay off, argument default, the controller's parameter sources with borrowing on (3), off (2, as before) and without a course (1) | PASS |
| T13 simulator file, free lanes with borrowing on (straights, lap, both junction sequences, 4 periods) | 20 runs: largest difference to version 1 0.000 mm, no borrow, no d_end != 0 (with version 1's rule within the lane, D4) | PASS |
| T13 simulator file, passes (half circle with the hall's zones, straight; 4 periods x 3 seeds) | 24 of 24 reach the goal; d max 0.340-0.421 m; corners up to 0.515 m; body 0.150-0.152 m; circle 0.018-0.019 m, no cell; back 1.41-2.16 m after; stop at the path end within 1.4 cm. Pass speed 0.50 m/s (2026-12-10): 24 of 24; d max 0.340-0.353 m; corners up to 0.457 m; body 0.148-0.154 m; circle 0.016-0.021 m, no cell; back 1.42-1.74 m after; stop within 1.0 cm | PASS |
| T13 simulator file, both lanes blocked | 12 stops, no contact (body 0.088-0.131 m), no move-out; stop within one check step + one cycle's travel + 1 cm of version 1's (the plans start at other stations once D11 slows the rover). Pass speed 0.50 m/s (2026-12-10): the same, body 0.094-0.138 m | PASS |
| T13 simulator file, late boxes (0.5 to 2.5 m, every 0.05 m, 4 periods, 2 seeds, 328 runs) | up to 1.60 m: stop in the lane; 1.65-1.75 m: mixed; from 1.80 m: every run passes. None off the road (corners up to 0.568 m); touching only at 0.50 m (8 of 8) and 0.55 m (5 of 8), exactly where version 1 alone touches (the box appears inside its stopping distance from 2.0 m/s); no borrow started and given up; held trajectory stopped on in 2 plans (1.65 m, passes that completed). Pass speed 0.50 m/s (2026-12-10, on the main tree of that day): up to 1.65 m stop in the lane; 1.70-1.80 m mixed; from 1.85 m every run passes; none off the road (corners up to 0.571 m); touching at 0.50 m (4 of 8), 0.55 m (2) and 0.60 m (1), each where version 1 alone touches too (version 1's own counts differ from the earlier round's on this tree); one run at 1.70 m (0.025 s, seed 1) started a borrow and stopped in the lane with a body corner 0.249 m left of the lane centre (0.06 m over the centre line's face, see Findings 15). After the give-up fix (2026-12-11, R1 and R3): up to 1.75 m stop in the lane, 1.80 m (3 of 8 pass) and 1.85 m (7 of 8) mixed, from 1.90 m every run passes; none given up, none off the road; touching at 0.50 m (4 of 8), 0.55 m (2) and 0.60 m (1), each where version 1 alone touches too (Findings 17) | PASS |
| Clearance default | largest tracking error during a pass: rover 5.7 mm, simulator file 12.0 mm; + 1.4 mm, needed 0.02 m, default 0.02 m. Pass speed 0.50 m/s (2026-12-10): rover 5.7 mm, simulator file 9.8 mm, needed 0.02 m (D12) | PASS |
| Plugin: off by default, zones in another frame, confirmation on the node clock, pass with a real costmap | as before (pass: y max 0.394 m, back within 2 cm at x 4.79 m, body 0.201 m, no lethal footprint) | PASS |

### Test results of D15 and D16

History: D15 is superseded by D17 (its tests are replaced by those of "Test results of D17" below).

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

### Test results of D17 (2026-12-10)

Main tree (`task/motion-control-tuning`, base ce27f40, the pass speed 0.50 m/s in place), container
`jazzy_slam_x86_64`, `colcon build --symlink-install --packages-select frenet_pursuit_controller`,
tests on ROS domain 76 with localhost discovery. `test_lane_borrow` 40 tests pass, 4 disabled (run
by hand), 5 min 13 s (limit 900 s). Closed loop with the camera model (`test/camera_model.hpp`):
the same scans feed the costmap (newest scan every second control cycle) and the seen space
(every scan, marked in the next control cycle, as the plugin does). Rover settings (0.30 m/s) and
the simulator's profile (2.0 m/s, pass at 0.50 m/s), periods 0.025, 0.037, 0.05 and 0.1 s, three
seeds: 12 runs per cell. "Gap": base_link's distance along the lane to the box's near face. The
"cut" camera cannot see the oncoming lane beyond the centre line within 0.6 m of the box's centre
(from 0.5 m before its near face). Margin `borrow_view_stop_margin_m` 0.0.

| test | rover settings | simulator profile | status |
|---|---|---|---|
| One box, straight | 12 of 12 pass; the stretch seen at the confirmation (gap 1.88-1.92 m) in every run, no wait, commanded speed never 0 in the pass; without the rule 12 of 12 | 12 of 12, confirmation at gap 1.45-1.58 m, no wait, speed never 0; without the rule 12 of 12 | PASS |
| One box, forward lane's half circle (left curve, r 2.2 m) | 10 of 12 pass; all 12 move out to the lane edge first (commit point 1.25-1.30 m before the face); the passing runs see the stretch at d +0.025 to +0.048 m, heading +7.9 to +11.1 degrees, after standing 0 to 1.3 s; 2 runs (0.025 s seed 2, 0.05 s seed 1) wait there for good (65 s to the end of the run), body corner at most 0.167 m; without the rule 12 of 12 | 4 of 12 pass (at d +0.046/+0.047 m, heading +11.6/+11.7 degrees, after 0.10-0.13 s); 8 wait for good (75 s); corner at most 0.172 m; without the rule 12 of 12 | does not reach 12 of 12 (Findings 16) |
| One box, backward lane's half circle (right curve, r 1.8 m) | 12 of 12 pass; 8 move out towards the commit point first and see the stretch on the way (d -0.001 to +0.023 m, heading up to +7.6 degrees), none stops; speed never 0 in the runs without a wait | 12 of 12; 7 see it on the way (d about +0.01 m), none stops | PASS |
| All single-box runs with the rule | no contact (body at least 0.146 m from the box), never off the road (corners up to 0.469 m against 0.59 m), body inside the own lane while the view is missing (corner at most 0.167 m) | body at least 0.149 m, corners up to 0.512 m, at most 0.172 m while missing | PASS |
| Both lanes blocked, east half circle, nominal camera (+-40 degrees) | 12 of 12: no move out (the oncoming box is in the costmap before the confirmation), version 1's stop; corners at most 0.089 m, body 0.024 m or more from the boxes | 12 of 12 the same; corners at most 0.096 m, body 0.065 m or more | PASS |
| Both lanes blocked, camera that sees the oncoming box late (+-36.5 degrees, Findings 12) | 12 of 12 ended by D16 (moved towards the lane edge, the oncoming box seen, pass given up); corners at most 0.116 m (line face 0.19 m), body 0.022 m or more, circle 0.051 m or more, never stood at the commit point; before both rules 12 of 12 left the own lane; D17 alone (D16 off) corners up to 0.422 m; D16 alone corners up to 0.095 m | 10 ended by D16, 2 by version 1's stop (no move out); corners at most 0.150 m; before both rules 10 of 12 left the lane; D17 alone up to 0.427 m; D16 alone up to 0.123 m | PASS |
| The oncoming lane never seen (cut camera) | every case 12 of 12 stand at the commit point (1.25-1.40 m before the face) for 44 s to the run's end, creep 0.0000 m after the stop, body corner at most 0.172 m, `stopped_for_view` set, no pass, nothing given up | 12 of 12 per case, commit point 1.05-1.29 m before the face, 47-54 s, creep 0, corner at most 0.174 m | PASS |
| The view comes late (cut camera until 3 s at the commit point, then nominal) | straight and backward half circle 12 of 12 stand 3.0-3.1 s then pass, body 0.145 m or more from the box, on the road; forward half circle 8 of 12 pass, 4 wait on (Findings 16) | straight and backward 12 of 12; forward 2 of 12 pass, 10 wait on | PASS (forward half circle as Findings 16) |
| A pass past the check is not checked again (view lost from the borrow start) | 4 of 4 periods complete, no wait, no give-up | | PASS |
| D16 alone (box appears beside the own box as the move out starts) | unchanged: 8 of 8 given up, in the lane | | PASS |
| Seen space (`SeenSpaceMarksAndForgets`) | rays: hit cell seen, nothing behind it; NaN, -inf, nearer than range_min nothing; +inf and beyond range_max up to 2.5 m (or the scan's range_max); behind the sensor and outside the angles nothing; 30 s memory; the footprint circle; the window (a cell 8 m away takes the slot). One scan of 640 rays all reaching 2.5 m: 41 140 cells, CPU mean 272-283 us, p95 about 300 us, max 625-751 us | | PASS |
| Commit point in the planner (`CommitPointOfAMoveOut`) | move out to +0.35 m (S 1.65 m) leaves the own lane 0.405 m after its start (base_link d +0.035 m), inside there and outside 2 mm on; the stretch check needs only the poses outside the lane up to the station; a plan in the own lane has none | | PASS |
| Plugin with a real costmap and published scans (`PluginBorrowViewTest`) | no scan: stops at the lane edge (base_link y at most 0.031 m, body corner 0.149 m), INFO "waiting at the lane edge" and the borrow line "moving out up to the lane edge only"; the camera's scans: passes (y max 0.392 m, body 0.197 m from the box, no lethal footprint, no wait); scans cut to +-10 degrees: stops at the lane edge (corner 0.158 m), INFO | | PASS |
| Margin sweep (`DISABLED_CommitPointMarginSweep`) | see D17: corner while waiting at most 0.176 m (0.0 m margin, plant variants) | at most 0.183 m | default 0.0 m |
| Variants by hand (`DISABLED_ViewVariants`) | cells by centre: forward half circle 12 of 12 (seen at heading +4.4 to +5.7 degrees, none stood); whole oncoming lane cut until 3 s, then nominal: every case waits on (4 of 4) | cells by centre: forward half circle 4 of 12; whole lane cut: waits on | documents Findings 16 and Limits |

### Test results of the give-up fix (D16 as built, 2026-12-11)

Worktree `wip/pass-give-up` (base dc418df), container `jazzy_slam_x86_64`, `colcon build
--packages-select frenet_pursuit_controller --symlink-install` (niced, worktree overlay), tests on
ROS domain 72 with localhost discovery. "Before" is dc418df's `frenet_pursuit.cpp` and plugin with
the planner without R3, built against the new headers (only new fields, left at their defaults),
so the same test binary runs both. `colcon test`: 133 results, 0 failures, 13 skipped (before
this step 124 and 7: new `MoveOutKeepsTheBandFree` and the two `LatePassPassesOrStopsInTheLane`, and
six disabled tests run by hand). Late-box sweep (`DISABLED_LateBoxSweep`,
`DISABLED_GiveUpLateBoxSweep`): a 0.20 m box on the own lane's centre appears when base_link's true
station is "gap" before its near face; the straight (no zones), the forward lane's and the backward
lane's half circles (the hall's zones); four periods; "P" pass completed (no contact, on the road,
back in the lane), "S" stopped in the own lane without a move out, "Go" given up and standing with
a body corner beyond the centre line's inner face (0.19 m), "Gi" given up and standing in the lane,
"GP" given up then passed, "M" moved out and standing (not given up).

Acceptance, three seeds (12 runs per cell), simulator profile:

| gap m | straight before | after | forward half circle before | after | backward half circle before | after |
|---|---|---|---|---|---|---|
| 1.20-1.40 | 12 S | same | 12 S | same | 12 S | same |
| 1.45 | 12 S | same | 12 S | same | 6 P 6 S | 12 S |
| 1.50 | 12 S | same | 12 S | same | 9 P 3 S | 3 P 9 S |
| 1.55 | 12 S | same | 12 S | same | 12 P | 8 P 4 S |
| 1.60 | 12 S | same | 12 S | same | 12 P | 10 P 2 S |
| 1.65 | 12 S | same | 4 P 8 S | 12 S | 12 P | same |
| 1.70 | 10 S 2 Go | 12 S | 6 P 6 S | 3 P 9 S | 12 P | same |
| 1.75 | 6 P 6 S | 12 S | 12 P | 10 P 2 S | 12 P | same |
| 1.80 | 10 P 2 S | 4 P 8 S | 12 P | same | 12 P | same |
| 1.85 | 12 P | 10 P 2 S | 12 P | same | 12 P | same |
| 1.90-2.20 | 12 P | same | 12 P | same | 12 P | same |

Rover settings (0.30 m/s):

| gap m | straight before | after | forward half circle before | after | backward half circle before | after |
|---|---|---|---|---|---|---|
| 1.20 | 12 P | 12 S | 12 S | same | 12 P | 2 P 10 S |
| 1.25 | 12 P | same | 12 S | same | 12 P | same |
| 1.30 | 12 P | same | 9 P 3 S | 12 S | 12 P | same |
| 1.35 | 12 P | same | 12 P | 9 P 3 S | 12 P | same |
| 1.40-2.20 | 12 P | same | 12 P | same | 12 P | same |

Before: 2 of 1512 runs started a pass, gave it up and stand outside the lane (simulator profile,
straight, 1.70 m, 0.025 s, seeds 1 and 3; corners 0.249 and 0.300 m, after the give-up and at the
end). After: none given up, none standing outside, none touching (circle and body), none off the
road; every run passes or stops in its own lane. The largest corner after a give-up: no give-up
left in the sweeps after the fix (before: 0.300 m).

Ten seeds around the edges (40 runs per cell), simulator profile 1.55 to 1.95 m:

| gap m | straight before | after | forward half circle before | after | backward half circle before | after |
|---|---|---|---|---|---|---|
| 1.55 | 40 S | same | 40 S | same | 40 P | 27 P 13 S |
| 1.60 | 40 S | same | 40 S | same | 40 P | 36 P 4 S |
| 1.65 | 40 S | same | 12 P 28 S | 40 S | 40 P | same |
| 1.70 | 5 P 33 S 2 Go | 40 S | 21 P 19 S | 10 P 30 S | 40 P | same |
| 1.75 | 20 P 20 S | 40 S | 40 P | 35 P 5 S | 40 P | same |
| 1.80 | 37 P 3 S | 16 P 24 S | 40 P | same | 40 P | same |
| 1.85 | 40 P | 31 P 9 S | 40 P | same | 40 P | same |
| 1.90-1.95 | 40 P | same | 40 P | same | 40 P | same |

Rover settings 0.90 to 1.50 m:

| gap m | straight before | after | forward half circle before | after | backward half circle before | after |
|---|---|---|---|---|---|---|
| 0.90-1.10 | 40 S | same | 40 S | same | 40 S | same |
| 1.15 | 10 P 20 S 2 Gi 8 Go | 40 S | 40 S | same | 30 P 10 S | 40 S |
| 1.20 | 40 P | 40 S | 40 S | same | 40 P | 8 P 32 S |
| 1.25 | 40 P | same | 40 S | same | 39 P 1 M | 40 P |
| 1.30 | 40 P | same | 30 P 10 S | 40 S | 40 P | same |
| 1.35 | 40 P | same | 39 P 1 GP | 34 P 6 S | 40 P | same |
| 1.40-1.50 | 40 P | same | 40 P | same | 40 P | same |

Before, at the rover's settings: 10 give-ups at 1.15 m on the straight (8 standing outside,
corners up to 0.318 m), one on the forward half circle at 1.35 m that passed afterwards (corner
0.563 m after the give-up), and one run that moved out and stood beside the box in the oncoming
lane for good (backward half circle, 1.25 m, 0.05 s, seed 8, Findings 17). After: none of these;
the seed 8 run keeps its held way back once and passes.

| test | result | status |
|---|---|---|
| The simulator's geometry (`DISABLED_AfterTheJ2Turn`, `DISABLED_GiveUpAfterTheJ2Turn`): the box 1.8 to 2.4 m after J2's left turn, known, seen by the camera model, or appearing 1.8 to 2.4 m before it (the box at the simulator's 2.117 m), three seeds | 468 runs per setting before and after: every run passes, none given up (confirmations 0.94 to 1.86 m before the face); the simulator's give-up is not reproduced there (Findings 17) | documents |
| Both lanes blocked on the east half circle with the camera (`BothLanesBlockedOnTheArcWithTheCamera`, both settings, nominal and first-sight camera) | unchanged: nominal camera no move out (corners at most 0.089 / 0.096 m); first-sight camera, D17+D16: rover 12 of 12 given up (corners at most 0.116 m), simulator 10 given up and 2 version 1's stop (0.150 m); D16 alone 0.095 / 0.123 m; the body never leaves the own lane | PASS |
| D16 alone, a box appears beside the own box as the move out starts (`PassBlockedBeforeTheBodyLeftTheLaneIsGivenUp`) | unchanged: 8 of 8 given up, corners at most 0.090 m | PASS |
| The runs that stood outside before (`LatePassPassesOrStopsInTheLane`: rover 1.15 m, 0.025 s seeds 1 to 3, 0.05 s seeds 2 and 7; simulator 1.70 m, 0.025 s seeds 1 and 3) | before: fail (given up, standing outside); after: each stops in its lane | PASS |
| R3 in the planner (`MoveOutKeepsTheBandFree`, rover on the lane centre, the box's near face 1.6 m ahead) | the circle's band: move out to +0.35 m (1 refused); a band every move out reaches: 23 refused, the own lane's obstacle stop; no band: +0.35 m | PASS |
| Room for a move out from standstill (`MoveOutNeedsRoomBeforeTheBox`) | 0.95 m before the face at 80 % (was 0.85 m), 0.80 m at 100 % (was 0.75 m); at the obstacle stop and after one or two back-ups of 0.30 m none (two used to fit), after three (1.22 m) one | PASS (none at the stop) |
| Oncoming box appearing 0 to 0.6 s after the move out started (`DISABLED_OncomingBoxDuringTheMoveOut`, by hand) | unchanged by the fix (same output before and after): all 84 runs per setting given up; corners at the end at most 0.088 m (rover, every delay), at the simulator's profile 0.088 to 0.133 m up to 0.4 s, 0.228 m at 0.5 s and 0.291 m at 0.6 s (Limits); nothing touched. With R2 (measured, not built): simulator 0.5 s 1 run and 0.6 s 12 runs stopped on the held pass instead, corners at the end 0.440 and 0.447 m | documents D16 and R2 |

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

15. **A late pass given up at the pass speed 0.50 m/s, the body briefly over the centre line
    (2026-12-10)**: in the simulator file's late-box sweep (328 runs) one run (box seen 1.70 m
    before its face, 0.025 s, seed 1) was confirmed only 0.85 m before the face (the first blocked
    plan at 1.69 m: the confirmation second is driven at 0.50 m/s, 0.5 m, instead of 0.3 m), moved
    out at 79 % of the curvature limit (S 1.05 m), and the next re-plan (base_link at d +0.008 m,
    heading +8.2 degrees) found 96 of 143 candidates feasible and every one of them in contact with
    the box (one more outside the corridor, 4 over the move-out share). D16 gave the pass up (the
    body still inside the own lane by the measured pose), and the rover stopped before the box in
    its lane, but the steering's lag took a body corner to 0.249 m left of the lane centre (0.06 m
    over the centre line's inner face, 0.34 m inside the oncoming lane's edge line) before it came
    back: no contact, on the road. Not seen at 0.30 m/s. My reading: D13 (a)'s share keeps the
    re-plan feasible, but not free of the box when the move out starts this late; D16 judges the
    measured pose, not where the turning body still goes. Not changed (no rule asked for); for the
    lead. Correction (2026-12-11, Findings 17): the corner did not come back; that run stands at
    the end with the corner at 0.249 m (and the same sweep has a second such run, seed 3, 0.300 m).
    Settled by D16 as built (Findings 17).

16. **D17 on the forward lane's half circles: the oncoming lane's inner half beside the box comes
    into the scan only at the commit point (2026-12-10)**: one box on the forward lane (left
    curve, r 2.2 m, the case D15 could not do). With the view rule on, the rover moves out towards
    the commit point, turning left, and the stretch comes into view in its last centimetres: at
    base_link d +0.025 to +0.048 m and heading +7.9 to +11.1 degrees against the lane (rover
    settings), +0.046 to +0.047 m and +11.6 to +11.7 degrees (simulator profile). 10 of 12 runs pass
    at the rover's settings and 4 of 12 at the simulator's profile; the others stand at the commit
    point (d about +0.046 m, heading about +11 degrees) for good. What stays unseen
    (`DISABLED_WhereTheStretchIsNotSeen`; rover 0.025 s seed 2, simulator 0.1 s seed 1): one or two
    cells of the oncoming lane's inner half beside the box (lane d +0.46 to +0.54 m; 0.59 to
    0.72 m ahead and 0.38 to 0.48 m left of base_link, 42.7 to 44 degrees off the camera's axis,
    3 to 4 degrees outside the scan), under the edge of the footprint circle of the stretch's
    poses at d +0.22 to +0.32 m. On the approach from the lane centre those cells lie 43 to 47
    degrees off the axis (no memory helps), and only the turn towards the commit point brings them
    in. A variant that counts only the cells whose centre lies inside the circle (not the rule):
    rover 12 of 12, simulator still 4 of 12. I did not tune this away (brief); what the lead could
    choose, none taken: accept the wait (Nav2's progress checker and the lane tree's recovery end
    it), a wider or second sensor, or let the commit point take the body nearer the centre line
    (more heading at the stop). The default stays off (D17).

17. **A pass confirmed, then given up half way, the rover standing half outside its lane
    (simulator, 2026-12-11, `pass_box_on_straight`, pass speed 0.50 m/s; settled by D16 as built)**.
    The simulator (lead's evidence, `step8/accept3`): the rover came out of J2's left turn onto the
    top straight, the box 2.1 m after the turn's end. Sim 60.51 s first "obstacle on the trajectory"
    (in the turn, 0.98 m/s, 2.14 m from the box); 61.97 s "passing through the oncoming lane: end
    offset +0.40 m" (base_link on the lane centre, heading +0.1 degrees, 0.50 m/s, 1.62 m before the
    near face); 62.73 s, 0.76 s later, "pass given up: the oncoming lane is blocked" (d +0.036 m,
    heading +11.0 degrees, 1.0 m before the face) although the box was the only one in the world;
    the rover went on out of its lane (d +0.18 m at road s 15.14) and stood from 65.45 s at d
    +0.195 m, body corner 0.283 m left of the lane centre (the centre line's face at 0.19 m), 0.054
    m from the box, 24 s, until the goal was aborted.

    Reproduced in the closed loop (dc418df's library, `DISABLED_GiveUpLateBoxSweep`,
    `DISABLED_LateBoxSweep`): a box that appears late on the straight. At the simulator's profile 2
    of the 756 runs of the acceptance sweep (gap 1.70 m, 0.025 s, seeds 1 and 3; with ten seeds 2
    of 40 at that gap, none elsewhere in 1.55 to 1.95 m): confirmed 0.85 m before the near face,
    given up 0.66 to 0.68 m before it, standing at the end with a corner 0.249 and 0.300 m left of
    the lane centre. At the rover's settings none in 1.2 to 2.2 m, but at 1.15 m (ten seeds) 10 of
    40 runs gave up (confirmed 0.84 m before the face), 8 of them stand outside the lane (corners up
    to 0.318 m), so it is not limited to 0.50 m/s. The simulator's own geometry
    (`DISABLED_GiveUpAfterTheJ2Turn`: the loop, J1, the cross road, J2's left turn, the box 1.8 to
    2.4 m after the turn, known from the start, seen by the camera model, or appearing 1.8 to 2.4 m
    before it) never gave up, before or after (0 of 468 runs per setting; confirmations 0.94 to
    1.86 m before the face, all passing): the model does not reproduce a give-up after a
    confirmation 1.62 m before the box. My reading, not checked: the simulator's move out lagged
    further behind its plan than the model's (its control loop missed the 10 Hz rate in that run)
    or its re-plan started from the measured state; the log has no plan debug line to tell.

    Why the re-plan had no valid candidate (diagnostics at each of the 12 give-ups, the re-plan
    repeated from the same start): it started from the held trajectory's state (tracking within 1
    cm), base_link d 0.000 to +0.016 m with slope up to 0.22, the box 0.66 to 0.84 m ahead; 96 to
    134 of 143 candidates were feasible, 4 to 6 refused by D13 (a)'s move-out share (it applies to
    every candidate from inside the own lane to outside it, also in the middle of a move out), all
    others in contact with the box. With the share at 1.0 the same re-plan found a valid move out
    (+0.35 or +0.40 m) in all 12; without the costmap too. Not the band (no way back was refused;
    before R3 the band did not refuse a move out), not a tracking lag.

    Was the held pass free: in 8 of the 12 yes (free and inside the corridor from base_link's
    station). In the other 4 (sim seed 3; rover 0.025 s seed 7, 0.05 s seeds 2 and 7) it was in
    contact at one pose (1.4 mm sagitta) that lay between the poses its own plan had checked: the
    check starts at base_link's station, the plan's at its start; on the plan's poses all 12 were
    free.

    Why the rover then stood half outside: D16 took the own lane's plan, version 1's fallback, which
    takes the candidate that gets furthest before the obstacle; from a rover already turning out
    that is the one that bends out most: its body went 0.143 to 0.164 m beyond the own lane in the
    plan itself (0.000 and 0.020 m in the runs that gave up at the start of the move out), and the
    plant's lag added the rest (sim seed 1: 0.020 m in the plan, the corner at 0.249 m).

    The lead's reading checked: right that D16 ignored the held trajectory (8 of 12 were free) and
    that the own lane's stop swings out from that state. Where it falls short: (1) the held
    trajectory was "blocked" in 4 of 12 by the check's pose grid alone, so R1 as first worded (the
    check from base_link's station) would not have kept it; the held check now takes the plan's
    poses (D13 (b)). (2) The swing out is mostly in the plan, not only the steering's lag (the
    furthest-reaching fallback candidate). (3) It happens at 0.30 m/s too.

    The steps as measured (`wip/pass-give-up`, the lead's order): R1 (held check from base_link's
    station) with R2: no give-up left the lane, and seed 3 (held "blocked" between the plan's poses)
    was refused by R2, stopped on its held pass and then passed; but seed 1 now kept its free held
    pass and completed it with the costmap circle in the box's cells by less than 0.5 mm (6 samples;
    body 0.132 m): that pass had started on a move out with 4 poses in the band (no band-free move
    out 0.85 m before the face). The plan's pose grid also for the every-cycle check (tried, dropped)
    let seed 3 keep its pass in the cells the same way. R3 (a move out keeps the band) removes both:
    such late boxes are stopped for in the lane. The held check on the plan's poses (in D13 (b)
    only) was then added for the stuck run below. With these, R2 never fired in any sweep, and in
    the one case where it fires (an oncoming box appearing during the move out) it takes the body
    further out than giving up (D16): not built (D16, "R2"). Cost of R3: passes start 0.05 to 0.10 m
    later in the sweeps (Test results), and from standstill a move out needs 0.95 m before the face
    instead of 0.85 m (after three back-ups of 0.30 m, not two).

    Found on the way (before the fix as well): a rover beside its box in the oncoming lane whose
    held way back was "out of the corridor" by a millimetre at its own station, between two of the
    plan's poses, was stopped on it for good by D13 (b) (rover settings, backward half circle, gap
    1.25 m, 0.05 s, seed 8: corner 0.569 m, 131 held stops). The held check on the plan's poses
    settles it: the run keeps its held way back once and passes.

## Limits

- Static obstacles only; there is no model of oncoming traffic. With D17
  switched on the oncoming lane counts as free only where the scan has seen
  it within the memory, up to just past the obstacle's near face; beyond
  that stretch, and during the pass, it counts as free where the costmap
  shows it free.
- What "seen" (D17) does not cover: obstacles low enough to stay under the
  scan plane (one plane, about 0.22 m high) and anything the scan cannot
  return; traffic or anything that enters seen space from outside the
  camera's view within the memory (30 s: a static world is assumed); the way
  back into the own lane, which is still planned on the costmap alone.
- The seen space and the costmap are fed differently: every scan is marked
  in the next control cycle, the costmap marks the newest scan at its own
  update (5 Hz of wall time). The view can therefore clear up to one costmap
  update before the costmap holds an obstacle that scan saw; the pass then
  goes on until the costmap has it, and D16 gives it up while the body is
  still in its lane (closed loop: no body ever left the lane, both lanes
  blocked); a body already outside is D13 (b)'s case.
- The move out's first poses lie beside the rover at the commit point,
  where the forward camera cannot look: they must have been seen on the
  approach. A camera that could not see the oncoming lane near the rover on
  the approach leaves the rover waiting for good, even when the view comes
  back (variant `DISABLED_ViewVariants`, whole oncoming lane cut: 4 of 4
  per case wait).
- With D17 off (the default) nothing guarantees that the oncoming lane was
  seen before the body leaves the lane: unseen space counts as free, as
  before D15. D16 covers what comes into view while the body is still in
  its own lane (the pass is given up, the rover stops in its lane); an
  obstacle that comes into view only after the body has left the lane is
  D13 (b)'s case (the rover stops on its held trajectory, possibly across
  both lanes).
- D17 with the depth camera's +-40 degrees (why it is off by default): on the
  forward lane's half circles the rover waits at the lane edge in some runs
  (Findings 16).
- D17 trusts the scan: a NaN ray marks nothing, a +inf ray marks free space up
  to 2.5 m. If the simulated or real depth camera gives NaN for free space,
  no pass ever leaves the lane; if it gives +inf for rays it could not
  measure (too near, dark), unseen space counts as seen.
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
  Findings 14). Since R3 (D16 as built, 2026-12-11) a move out must keep the
  band free, which asks 0.05 to 0.10 m more: every run passes from 1.25 m
  (rover, straight and backward half circle) and 1.40 m (forward half
  circle), from 1.90 m (simulator's file, straight), 1.80 m and 1.65 m on the
  half circles; from standstill a move out needs 0.95 m before the face.
- A pass whose held trajectory becomes truly blocked (an obstacle in the
  oncoming lane seen during the move out) while the body is still in the own
  lane is given up, and the own lane's stop (version 1's fallback, the
  furthest-reaching candidate) can still swing the body over the centre
  line: an oncoming box appearing 0.5 or 0.6 s after the move out started
  left corners of 0.228 and 0.291 m at the simulator's profile (0.4 s and
  earlier at most 0.154 m; the rover's settings at most 0.110 m;
  `DISABLED_OncomingBoxDuringTheMoveOut`). The lead's R2 would stop on the
  held pass instead, further out (0.447 m). A fallback that prefers a stop
  inside the own lane is not built.
- The closed loop does not reproduce the simulator's give-up after a
  confirmation 1.62 m before the box (Findings 17); the fix rests on the
  mechanism the model shows at late confirmations (0.84 to 0.85 m), which
  the simulator's log is consistent with but cannot confirm.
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
- The simulator has not been run with D17, nor with the pass speed 0.50 m/s
  (D16 with D15 off was run, 2026-12-10, tasks 5.5).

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

### Simulator checks after the give-up fix: what to run and watch (written, not run)

D16 as built (R1 to R3, the held check on the plan's poses) on the simulator profile, D17 off (the
default), pass speed 0.50 m/s:

1. `pass_box_on_straight`, at least three runs (the run of 2026-12-11 failed, the one before passed:
   it goes one way or the other). Expected: the pass completes (corner offset left at most 0.59 m,
   back within the centre line's face before the last metre) or, if the box is confirmed too late
   for a move out that keeps the band, a stop in the own lane; never "pass given up" with the
   rover then standing over the centre line. Watch the INFO lines: "pass given up: the pass
   trajectory is blocked by an obstacle / by the lane corridor's edge at <s> m along the path (<d>
   m ahead)" should not appear here (if it does, it now names the pose that blocked the pass, which
   tells whether the box's cells grew towards the oncoming lane or the corridor ended). With the
   controller's debug log on, the re-plan lines
   during the move out may say "none valid: lane centre plan" (the held pass is then kept) and
   "N ways back and M moves out refused inside the clearance".
2. `both_lanes_blocked` (D16's own case): unchanged, the stop in the own lane; with D17 on, the
   give-up line now names the oncoming box ("blocked by an obstacle at ...").
3. `pass_box_on_arc` and `pass_box_on_right_curve`: still pass; R3 asks 0.05 to 0.10 m more room
   for the move out, which a box known in time leaves (the model's single-box passes, confirmed
   1.45 to 1.9 m before the box, all still pass: `PassesABox`, `SingleBoxPassesWithTheCamera`).
4. The not-in-scope items seen in the failed run (the next route started on the oncoming lane: "the
   rover heads 3.12 rad off the path"; the view rule on left curves) are unchanged by this fix.

### Simulator checks after D17: what to watch (written, not run)

D17 is off by default; the pass speed 0.50 m/s is on. For the four pass scenarios as they are
(no view rule): the configure line says "no view rule"; `pass_box_on_arc` passes at 0.50 m/s
("lane blocked, passing through the oncoming lane: end offset ..." then "back in the own lane"),
the runner's `borrow_max_speed_mps` must read 0.50; `both_lanes_blocked` relies on D16 ("pass given
up: the oncoming lane is blocked, stopping in the own lane") or no move out, `corner_offset` left
within 0.19 m.

To see D17, start the session with `FollowLane.borrow_view_scan_topic: /scan` (a parameter
override; no file of the stack sets it). Then the configure line reads "leaving the lane only once
the scan '/scan' has seen the oncoming lane beside the obstacle (up to 2.50 m from the sensor, seen
within the last 30.0 s, up to 0.22 m beyond the first contact), else waiting at the lane edge (0.00
m before it)".

- `pass_box_on_arc` (the forward lane's half circle): the borrow line ends "the oncoming lane
  beside the obstacle has not been seen yet: moving out up to the lane edge only, at <s> m" (the
  closed loop: commit point 1.0-1.3 m before the box). Then either "the oncoming lane beside the
  obstacle has been seen: passing" within about a second (closed loop: 4 of 12 at the simulator's
  profile) and the pass as before, or "lane blocked, waiting at the lane edge: ..." every 2 s and
  the rover standing with base_link about 0.05 m left of the lane centre, heading about 11 degrees
  towards the oncoming lane, body corner at most 0.19 m (`corner_offset` left) until the progress
  checker ends the goal (Findings 16). Which one happens, and the heading and offset at the wait,
  are the numbers to bring back.
- `both_lanes_blocked`: the borrow line with "moving out up to the lane edge only", then "pass given
  up" while the body is in the lane (closed loop: 10 of 12 with the late-seeing camera, the others
  no move out), never a stand at the lane edge, `corner_offset` left at most 0.19 m (closed loop
  0.150 m). A "waiting at the lane edge" line here means the oncoming box was not seen from the
  lane edge: then the 3 s stand trigger of the scenario fires there (see its comment).
- Before judging: `/scan` must carry +inf (not NaN) for rays that see nothing; the scan's frame and
  base_link must resolve in TF at the scan's stamp (a scan without them marks nothing); the waiting
  line reports the time one scan takes to mark (closed loop: about 0.3 ms).

### Simulator checks after D15 and D16: what to watch (history, D15 superseded)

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
