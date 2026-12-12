## ADDED Requirements

### Requirement: Lane borrowing is off by default
The lane controller `FollowLane` SHALL pass a blocked lane through the oncoming lane only when its parameter `lane_borrow` is true; the package default SHALL be false. With `lane_borrow` false the planner SHALL sample only `lateral_end_offsets_m`, SHALL check no planning clearance and SHALL behave exactly as without this change.

#### Scenario: Package defaults
- **WHEN** the plugin is configured with no parameters set
- **THEN** `lane_borrow` SHALL be false and every earlier closed-loop and plugin test SHALL give the same lane, stop and curvature numbers as before

### Requirement: End offsets sampled across a lane corridor
With `lane_borrow` true and the lane geometry known, every plan SHALL sample end offsets k * `lateral_sample_step_m` (0.05 m) for every k whose offset keeps the body outline, parallel to the reference at the rover's station, inside the corridor, each with every horizon from `horizon_min_s` to `horizon_max_s`. The corridor SHALL bound every corner of the body outline (front `outline_front_m`, rear `outline_rear_m`, half width `outline_half_width_m` from base_link) by the inner faces of the painted lines less `line_margin_m`: on the own lane's outer side its edge line, on the oncoming side the centre line, or where borrowing is allowed the oncoming lane's edge line. The corners SHALL be checked at every checked pose of a candidate.

#### Scenario: Hall lanes on a straight
- **WHEN** the lanes are 0.40 m wide with 0.02 m lines and the oncoming lane is on the left
- **THEN** base_link's offsets SHALL lie between -0.083 m and +0.083 m in the own lane and up to +0.483 m with borrowing, and a plan SHALL have 11 end offsets times 13 horizons

#### Scenario: Corner model on the half circles
- **WHEN** the corners of the body are placed along the hall lap's reference line
- **THEN** their offsets SHALL be within 0.1 mm of the exact projection on the half circles

### Requirement: Only as far as needed
Candidates SHALL be walked in this order: the smallest |end offset| first, at equal |end offset| the one away from the oncoming lane, then the lowest cost. A candidate SHALL be valid when it is within the curvature and lateral acceleration limits (with its own curvature), free of contact with the costmap's footprint over `collision_check_length_m`, and inside the corridor. The first valid candidate that keeps the planning clearance at every checked pose SHALL be chosen; if every valid candidate has a pose inside the clearance, the valid candidate with the fewest such poses SHALL be chosen, the first in walk order among equals. A candidate from inside the own lane to an end offset inside it SHALL keep the body inside the own lane. Where none of the candidates to one end offset is within the limits and they keep the rover in its lane (no move-out, not the way back during a borrow), the least violating of them SHALL count as within the limits, as the plan without borrowing takes it. Every candidate SHALL have the lateral length of the plan without borrowing (the distance the speed profile covers in its horizon, at most the horizon times `lateral_length_speed_mps` when that is set, at least `min_lateral_length_m`). If no candidate is valid, the plan SHALL be the one without borrowing, including its stop `obstacle_stop_margin_m` before the first contact, with the road check of the requirement "A borrow never leaves the road"; during a borrow the held trajectory rule of that requirement SHALL apply instead.

#### Scenario: Free lane
- **WHEN** nothing blocks the lane and the rover follows the hall's routes with borrowing on, at the rover's speed or with the simulator's speed file (2.0 m/s)
- **THEN** every plan SHALL end on the lane centre and the lane deviation SHALL equal the deviation without borrowing within 1 mm

#### Scenario: Offset held by the cost alone
- **WHEN** the rover is 0.05 m beside the lane centre with no obstacle
- **THEN** the plan SHALL return to the lane centre, although with the cost alone holding 0.05 m is cheaper

#### Scenario: Box in the own lane
- **WHEN** a 0.20 x 0.20 m box is centred in the own lane on a half circle of the hall, the oncoming lane is free and the costmap holds the box from the start (no view rule)
- **THEN** the rover SHALL pass it with base_link at most one grid step beyond the first offset at which the footprint grown by the planning clearance clears the box, its footprint SHALL never enter a lethal cell, its body SHALL never cross the oncoming lane's edge line, and it SHALL return to within 0.02 m of the lane centre and reach the goal

#### Scenario: Box beside the lane, room in the own lane
- **WHEN** a box stands beside the own lane so that an offset inside the own lane clears it with the planning clearance
- **THEN** the rover SHALL pass it with an offset inside its own lane, without a borrow, and never cross the centre line

#### Scenario: Box beside the lane, no room in the own lane
- **WHEN** every offset inside the own lane touches a box that stands beside it
- **THEN** the rover SHALL move into the oncoming lane only after the confirmation time and pass the box with its footprint outside every lethal cell

#### Scenario: Box in the own lane at the simulator's speed
- **WHEN** the controller has the simulator's speed file (2.0 m/s, checked length 2.2 m) and a box in the own lane on a straight or a half circle is in the costmap from the start
- **THEN** the rover SHALL pass it as at the rover's speed: no lethal cell entered, the body on the road, back in its lane and at the goal

#### Scenario: Both lanes blocked
- **WHEN** boxes block both lanes and `borrow_wait_gap_m` is 0
- **THEN** the rover SHALL stop before them without touching them, where it stops without borrowing (within one control cycle's travel at the lowest speed plus 1 cm, plus one check step with the simulator's speed file), and never move out of its lane; with the default gap it SHALL stop at the wait point instead (see "With the own lane blocked and no pass possible, the rover waits where a pass can still start")

#### Scenario: Footprint already in contact
- **WHEN** the costmap's footprint at the rover's pose already touches a lethal cell in its lane
- **THEN** the rover SHALL not move and SHALL not move out of its lane

### Requirement: Planning clearance
With `lane_borrow` true, every candidate pose SHALL also be checked with the costmap's footprint grown by `pass_clearance_m` (default 0.09 m): for a polygon the footprint padded by it (Nav2's `padFootprint`), for a circular footprint the radius plus the clearance. The clearance SHALL rank the candidates that are free of contact; it SHALL not count when deciding whether the own lane is blocked, and the re-check of the held trajectory and the obstacle stop SHALL use the plain footprint. During a borrow (borrowing allowed and the body outside the own lane), a candidate that ends in the own lane (the way back) SHALL be valid only if it keeps the clearance at every checked pose; a way back inside the clearance SHALL be refused and not ranked, so that the held trajectory rule of the requirement "A borrow never leaves the road" applies when nothing valid remains. The same SHALL hold for a move out of the own lane (a candidate that starts inside the own lane and ends outside it): one with a pose inside the clearance SHALL be refused and not ranked, so that a box that leaves room for a pass only inside the clearance is stopped for in the own lane. A negative `pass_clearance_m` SHALL be refused at configure.

#### Scenario: Clearance ranks the candidates
- **WHEN** the lane centre is free of contact but inside the clearance of a box beside it, and an offset of 0.05 m keeps the clearance
- **THEN** the plan SHALL end 0.05 m from the lane centre, and without the clearance it SHALL end on the lane centre

#### Scenario: Way back inside the clearance
- **WHEN** during a borrow a way back into the own lane is free of contact but has a pose inside the clearance
- **THEN** it SHALL not be taken; a way back to another end offset that keeps the clearance SHALL be taken where one exists, otherwise a candidate that stays outside the own lane; with the rover in its own lane and no borrow, the candidate with the fewest poses inside the clearance SHALL still be taken

#### Scenario: Move out inside the clearance
- **WHEN** the rover is in its own lane before a box and every move out past it has a pose inside the clearance
- **THEN** no move out SHALL be taken and the plan SHALL be the own lane's obstacle stop; with the clearance of the costmap's footprint and room enough, the move out that keeps it SHALL be taken

#### Scenario: Second box in the oncoming lane during a borrow
- **WHEN** a second box appears in the oncoming lane 0.8 m beyond the box being passed, where ways back between them fit only inside the clearance at first
- **THEN** the rover SHALL not go back inside the clearance, SHALL touch neither box with the costmap's footprint or its body, and SHALL keep its body on the road

#### Scenario: Default covers the tracking error
- **WHEN** the passes are driven in the closed loop at control periods 0.025, 0.037, 0.05 and 0.1 s
- **THEN** one costmap cell (0.05 m, so that a held pass survives the obstacle's picture growing by one cell) plus the largest tracking error of the footprint's vertices during a pass plus the most the footprint can cut between two check poses 0.05 m apart (at the curvature limit), rounded up to a full centimetre, SHALL not exceed the default `pass_clearance_m`

#### Scenario: The obstacle's picture grows by one cell during a pass
- **WHEN** a box in the own lane is being passed on a straight or on the forward lane's half circle and its picture in the costmap grows by one cell on every side at any time from the borrow's start on, at the rover's settings and the simulator's profile
- **THEN** the pass SHALL be completed without being given up, and neither the costmap's footprint nor the body SHALL touch the grown picture

### Requirement: One collision shape for the whole stack
Both costmaps SHALL use the body's outline from base_link (front 0.237 m, rear 0.066 m, half width 0.087 m, the outline `FollowLane`'s corridor uses) as `footprint`, grown by `footprint_padding` (0.05 m) on every side, in every Nav2 parameter file of the stack (`nav2_params.yaml`, `nav2_params_rpp.yaml`), and SHALL set no `robot_radius`. `FollowLane`'s contact and band checks, the collision monitor's footprint approach and the behaviours SHALL take that footprint from the local costmap (directly or through `published_footprint`). `FollowLane` SHALL warn once at configure when the costmap's unpadded footprint is not the outline its corridor uses, or is a circle.

#### Scenario: The parameter files
- **WHEN** the local and the global costmap of both parameter files are read
- **THEN** each SHALL have the outline as its footprint and the same padding, and none SHALL have `robot_radius`

#### Scenario: A parked car beside the lane
- **WHEN** a 0.30 x 0.20 m box stands beside the own lane with its side 0.26 m from the lane centre, at every alignment of the box against the costmap's cells, at the rover's settings and the simulator's profile, with lane borrowing off or on
- **THEN** the rover SHALL drive by without planning a stop and without a borrow

### Requirement: No borrowing near junctions and the goal
The oncoming lane SHALL not be used on the stations of a path that lie in a no-borrow zone (polygons in `no_borrow_zones`, frame `no_borrow_zones_frame`), widened by `borrow_zone_margin_m` along the path at both ends, nor on the last `no_borrow_before_path_end_m` of the path. A candidate that moves out of the own lane SHALL be inside the corridor from its start to the end of the checked length plus its own lateral length, with its end offset held beyond its lateral length, or to the path end if that is nearer. A path in another frame than the zones SHALL be driven without borrowing, with a warning. Without zones or without lane geometry the controller SHALL warn at configure and not borrow.

#### Scenario: Box in a junction zone
- **WHEN** a box blocks the own lane inside junction J1's zone of the hall
- **THEN** the rover SHALL stop before it and keep its body inside its own lane

#### Scenario: Box shortly before a zone
- **WHEN** a 0.2 m box in the own lane ends 0.8 m before a junction zone
- **THEN** the rover SHALL stop before it inside its own lane without moving out

#### Scenario: Box near the goal
- **WHEN** a box blocks the own lane within the last 1.0 m before the path end
- **THEN** the rover SHALL stop before it without borrowing

#### Scenario: Zones in another frame
- **WHEN** the path is in `course` and the zones are given in `map`
- **THEN** the rover SHALL stop before a box in its lane and stay in its lane

### Requirement: A borrow needs a confirmed block
A borrow SHALL start only after the own lane has been blocked in every plan for at least `borrow_confirm_s` (1.0 s on the node clock) with the first contact within `borrow_confirm_station_tolerance_m` (0.15 m) of the same path station; blocked means no candidate inside the own lane is free of contact. A plan with the own lane free, or a first contact that moved by more than the tolerance, SHALL restart the count. Until then the rover SHALL brake for the stop point as without borrowing, slowed as the requirement on speed says. A started borrow SHALL go on as long as it is needed; returning to the own lane SHALL need no confirmation.

#### Scenario: Short-lived obstacle
- **WHEN** a lethal cell blocks the own lane for less than `borrow_confirm_s`
- **THEN** base_link SHALL never leave the own lane's corridor

#### Scenario: Obstacle jumping between stations
- **WHEN** the first contact jumps between stations more than the tolerance apart
- **THEN** no borrow SHALL start

#### Scenario: Confirmation time in the plugin
- **WHEN** a box blocks the lane ahead of a rover standing still
- **THEN** the plugin SHALL command no turn before 0.95 s and SHALL start the move-out after the confirmation time

### Requirement: Slow outside the own lane and while it is blocked
Every trajectory that leaves the own lane, and the way back during a borrow, SHALL have a speed profile capped at `borrow_max_speed_mps` (default 0.50 m/s) that brakes down to it from the start speed within the maximum deceleration, and the body SHALL be outside the own lane only where the speed is down to that cap. The lateral acceleration check SHALL use the candidate's own curvature. From the first plan that finds the own lane blocked, and for as long as the block lasts, the plan's speed profile SHALL be capped at the smaller of the target speed and `borrow_max_speed_mps`, braking down to it from the start speed at the maximum deceleration.

#### Scenario: Blocked lane at the simulator's speed
- **WHEN** a plan starts at 2.0 m/s (deceleration 3.0 m/s^2) and a box blocks the own lane 2.0 m ahead
- **THEN** the planned speed SHALL be at most 1.0 m/s 0.5 m ahead and at most the pass speed (0.50 m/s) 1.0 m ahead, never above the braking curve, and the stop point SHALL be the one without borrowing

#### Scenario: Move outs at the pass speed
- **WHEN** the move outs to the pass offsets (0.35 to 0.45 m) are checked at 0.50 m/s with the simulator file's lateral lengths, on a straight and on both half circles of the hall
- **THEN** the same lateral lengths SHALL be within the limits as at 0.30 m/s (the lateral acceleration limit SHALL not refuse a move out within the share of the curvature limit)

### Requirement: A borrow never leaves the road
With `lane_borrow` true no trajectory that is executed SHALL take the body further out of the corridor with borrowing allowed (the road) than it is at the plan's start. (a) A candidate that moves out of the own lane (starts in it, ends outside it) SHALL be valid only if its curvature stays within `borrow_move_out_curvature_share` (default 0.8, in (0, 1]) of the curvature limit; a box that leaves less room SHALL be stopped for in the own lane. (b) During a borrow, when the plan finds no valid candidate, the held trajectory SHALL stay the plan if it is free of contact and inside the road at every checked pose over `collision_check_length_m` from base_link's station, the poses taken where its plan checked them (from its start, every check step); otherwise the rover SHALL stop on it `obstacle_stop_margin_m` before the first pose that is not, at most at `borrow_max_speed_mps`. (c) Whenever the plan without borrowing is used with lane borrowing enabled, a pose further out of the road than at the start SHALL count as a collision; if every candidate has one, the rover SHALL stop before it as before an obstacle, and that stop SHALL not count as a blocked own lane.

#### Scenario: Boxes that appear late
- **WHEN** a box appears in the own lane on a straight at any distance from 0.5 m to 2.0 m (rover settings) or 2.5 m (simulator's speed file) before its face, at control periods 0.025, 0.037, 0.05 and 0.1 s
- **THEN** no body corner SHALL cross the road's lines, and the rover SHALL touch the box (with its body or the costmap's footprint) only where it also touches it without borrowing

#### Scenario: Room for a move-out
- **WHEN** the rover stands at its obstacle stop before a box in its lane
- **THEN** no move-out SHALL be planned from there

#### Scenario: Both lanes blocked during a borrow
- **WHEN** a second box appears in the oncoming lane 0.3 m beyond a box the rover is moving out around
- **THEN** the rover SHALL stop on its held trajectory before the second box without touching either box and with its body on the road

#### Scenario: Rover at the road's edge heading out
- **WHEN** the rover's body is already beyond the corridor at the own lane's edge line and every candidate of the plan without borrowing goes further out
- **THEN** the plan SHALL stop where the rover stands, marked as a stop for the road's edge and not as a blocked lane

### Requirement: A pass leaves the own lane only once the oncoming lane beside the obstacle has been seen
The view rule SHALL be on by default with lane borrowing: the default of `borrow_view_scan_topic` SHALL be `/scan`, and the empty string SHALL switch the rule off (unseen space then counts as free). With `lane_borrow` true and `borrow_view_scan_topic` set, the controller SHALL keep a memory of the space the scan has seen: a grid in the local costmap's frame and cell size holding for each cell the time it was last seen; every scan SHALL mark the cells along each ray from the sensor up to the ray's range, at most `borrow_view_max_range_m` (default 2.5 m), with the sensor's pose from TF at the scan's stamp (a scan without a transform SHALL mark nothing); NaN, -inf and returns nearer than the scan's minimum range SHALL mark nothing, +inf SHALL mark up to the maximum, the cell of a hit SHALL count as seen and nothing behind it; the cells under the costmap footprint's area where the rover stood when the scan was taken SHALL count as seen; a cell SHALL count as seen for `borrow_view_memory_s` (default 150 s, at least `borrow_wait_limit_s`: a shorter memory SHALL be warned about at configure). A pose SHALL be in view when every cell whose square overlaps the area of the costmap footprint (the padded polygon at the pose's heading; inside as well as along its edges, a cell it only touches not) at that pose counts as seen. The stretch of a move out SHALL be every checked pose of it whose body is outside the own lane, from its start up to the own lane's first contact plus `borrow_view_beyond_contact_m` (default 0.29 m, the footprint's front). The planner's choice SHALL not depend on the view. If the stretch of the chosen move out is in view, the pass SHALL run without a stop; if not, the same trajectory SHALL be taken with its speed profile stopping at the commit point, the last station at which the stopped body is still inside the own lane less `borrow_view_stop_margin_m` (default 0.0 m), built like an obstacle stop. While the view is missing, the held stretch SHALL be checked against the seen space every cycle and every move out planned meanwhile SHALL be checked; once the stretch is in view a re-plan SHALL follow at once and the pass SHALL go on with its normal profile, and a pass past this check SHALL not be checked again. A rover at the commit point SHALL stand there while the lane stays blocked and the stretch is not in view, with one INFO line, throttled. Nonsense values of the parameters SHALL be refused at configure.

#### Scenario: Stretch seen on the approach
- **WHEN** the view rule is on and one box blocks the own lane on a straight or on either lane's half circle, the costmap and the seen space fed by the same camera model (near limit 0.15 m or 0.30 m), at the rover's settings or the simulator's profile and control periods 0.025 to 0.1 s
- **THEN** the rover SHALL pass in every run, and where the stretch was seen before the move out the commanded speed SHALL never be 0 between the confirmation and the end of the pass

#### Scenario: The oncoming lane never seen
- **WHEN** the view rule is on and the camera cannot see the oncoming lane beside the box
- **THEN** the rover SHALL stand at the commit point for 30 s of model time with its body inside the own lane, without creeping, and the waiting state SHALL be set

#### Scenario: The view comes late
- **WHEN** the camera cannot see the oncoming lane beside the box until the rover has stood at the commit point for 3 s, and then can
- **THEN** the rover SHALL stand, then pass, without contact and on the road

#### Scenario: Both lanes blocked, the oncoming box seen late
- **WHEN** the view rule is on and boxes block both lanes side by side on the east half circle, with the nominal camera or one that sees the oncoming box only after the confirmation
- **THEN** no body corner SHALL cross the centre line, nothing SHALL be touched, and the rover SHALL end stopped before its box (the pass given up, or no move out)

#### Scenario: Box on the forward lane's half circle
- **WHEN** the view rule is on and a box blocks the forward lane at the middle of a hall half circle (a left curve; the space beside the box lies at the edge of the camera's view)
- **THEN** the rover SHALL pass in every run, the stretch coming into view on the way to the commit point, never touching the box or leaving the road

#### Scenario: Plugin with scans
- **WHEN** the view rule is on and the plugin drives past a box with a real costmap and no scan, or scans that do not cover the oncoming lane beside the box
- **THEN** the rover SHALL stop at the lane edge before the box with its body inside the own lane and log that it waits at the lane edge; with the camera's scans it SHALL pass

### Requirement: A pass blocked before the body left the lane is given up
During a borrow, when no candidate is valid, the held trajectory rule (b) of "A borrow never leaves the road" SHALL be applied first: a held pass trajectory that is free of contact and inside the road SHALL stay the plan whatever the re-plan found, also while the body is still inside the own lane. Only when the held trajectory is blocked (a pose in contact or out of the road over the checked length) and the body (the corridor's own-lane test on the measured pose) is still inside the own lane SHALL the pass be given up: the borrow SHALL end, the plan SHALL be the own lane's (its obstacle stop at no more than `borrow_max_speed_mps`), and a new pass SHALL need a new confirmation; this SHALL also end a wait for the view at the commit point. One INFO line SHALL say that the pass was given up and name what blocked it (an obstacle or the corridor's edge) and where. With the body already outside the own lane rule (b) SHALL apply unchanged.

#### Scenario: Box appears in the oncoming lane as the move out starts
- **WHEN** a box appears in the oncoming lane beside the box being passed in the cycle the move out starts
- **THEN** the pass SHALL be given up, the body SHALL never leave the own lane, the rover SHALL stop before the first box without touching either, within one check step plus one control cycle's travel plus 1 cm of where it stops without lane borrowing, and no new pass SHALL start

#### Scenario: Body already outside
- **WHEN** a second box appears in the oncoming lane while the body is already outside the own lane
- **THEN** the pass SHALL not be given up and the rover SHALL stop on its held trajectory as before

#### Scenario: Re-plan without a valid candidate while the held pass is free
- **WHEN** a box seen late (1.15 m before its near face at the rover's settings, 1.70 m at the simulator's speed file) is passed, and a re-plan during the move out, with the body still in the own lane, finds no valid candidate while the held pass trajectory is free
- **THEN** the pass SHALL not be given up; every run of the late-box sweep (gaps 1.2 m to 2.2 m, the straight and both half circles, both settings, four control periods, three seeds) SHALL either complete its pass without contact or stop in its own lane, and no run SHALL end standing with a body corner beyond the centre line's inner face

### Requirement: With the own lane blocked and no pass possible, the rover waits where a pass can still start
With `lane_borrow` true, when a plan finds the own lane blocked by an obstacle (not by the road's edge), no pass is possible now (the plan with the oncoming lane allowed finds no valid candidate: the confirming plan once the block is confirmed, before that an extra plan from the rover's state with its speed capped at `borrow_max_speed_mps`) and borrowing is allowed at every station from the wait point over `collision_check_length_m`, the controller SHALL stop at the wait point, `borrow_wait_gap_m` (default 0.85 m: the room a pass needs from standstill in the closed loop, 0.80 m, plus one costmap cell) before the station at which the costmap footprint first touches the blockage on the own lane's stop plan, instead of `obstacle_stop_margin_m` before it, if it can still stop there at `max_decel_mps2`; otherwise it SHALL stop as before. Once taken, the rover SHALL wait there until a pass starts or the own lane is free; it SHALL never back up for it and SHALL not move closer than the wait point while waiting: a wait point that moves back SHALL not be followed, one that moves on by at least 0.8 of the costmap's cell SHALL be. A pass that becomes possible SHALL start from there (from standstill). Where borrowing is not allowed, with `lane_borrow` false and with `borrow_wait_gap_m` 0, the stop SHALL be as before. One INFO line SHALL say when the rover takes the wait point and one when it goes on. A negative gap SHALL be refused at configure.

#### Scenario: Both lanes blocked, the oncoming lane clears
- **WHEN** boxes block both lanes on a straight or a hall half circle and the oncoming box is taken away after the rover has stood 5 s, the costmap holding the boxes, at the rover's settings or the simulator's profile and control periods 0.025 to 0.1 s
- **THEN** the rover SHALL stand at the wait point with its body in its lane, then pass from there without contact, on the road, and come back into its lane; with `borrow_wait_gap_m` 0 it SHALL stand where it stopped before and not pass

#### Scenario: Both lanes stay blocked
- **WHEN** nothing is taken away
- **THEN** the rover SHALL stand at the wait point for 60 s, its body in its lane, without creeping and without a move out

#### Scenario: The own lane clears
- **WHEN** the box in the own lane is taken away while the rover waits
- **THEN** the rover SHALL drive on in its lane

#### Scenario: A pass is possible
- **WHEN** one box blocks the own lane and the oncoming lane is free (with or without the view rule)
- **THEN** the wait point SHALL never be taken and the pass SHALL be as before

#### Scenario: No borrowing at the place
- **WHEN** the blockage is in a no-borrow zone or near the goal
- **THEN** the rover SHALL stop where it stops without borrowing

### Requirement: The wait before a blocked lane holds
With `lane_borrow` true the rover SHALL never drive past a wait point without a confirmed pass or a free own lane. While the own lane is blocked and the block is not confirmed yet, the approach SHALL stop at the wait point (where borrowing is allowed there and the rover can still stop there, as for the wait), also when a pass looks possible; once the block is confirmed a pass SHALL start from where the rover is. What the controller knows about a blockage (its place in the path's frame, since when it is blocked there, whether the rover waits for it, since when it stands there and where it is held) SHALL outlive the path and the controller server's reset after a goal: the first cycle on a new path SHALL take it over when its place lies on the new path (within a quarter of the lane width, heading the same way, ahead of the rover) and a plan found it there at most `borrow_block_memory_s` (default 30 s) ago, and SHALL drop it otherwise; a path in another frame SHALL drop it. While the rover stands held at a wait point or at the lane edge for the view, the wait SHALL count as progress for the lane trees' progress check (Nav2's rule otherwise, `lane_progress_checker`, `frenet_pursuit_controller::LaneWaitProgressChecker`) for at most `borrow_wait_limit_s` (default 120 s); beyond it the controller SHALL end the goal with FOLLOW_PATH error 107 and a message that says in plain words that the lane has been blocked for that long, the rover standing; the lane trees SHALL not retry it. With `borrow_wait_limit_s` 0 a wait SHALL not count as progress and the controller SHALL end nothing. Goals outside the lanes SHALL keep Nav2's own progress checker. Negative values SHALL be refused at configure.

#### Scenario: Nav2's progress check while the rover waits
- **WHEN** both lanes are blocked, the rover waits at the wait point, Nav2's progress check (0.5 m in 10 s) runs around the controller and the oncoming box is taken away 20 s after the stop, on a straight or a hall half circle, at the rover's settings or the simulator's profile and control periods 0.025 to 0.1 s
- **THEN** the progress check SHALL never fail, the rover SHALL not move past the wait point, and the pass SHALL start from the wait point after the box went and complete

#### Scenario: The path sent again during the wait
- **WHEN** the route is sent again 3 s into the wait (after the server's reset and 5 s of nothing, or without them) and the oncoming box is taken away 12 s after the stop
- **THEN** the new path SHALL take the known block over, the rover SHALL stay at the wait point, and the pass SHALL start from there

#### Scenario: The wait limit
- **WHEN** both lanes stay blocked and the limit is 20 s
- **THEN** the wait SHALL count as progress until the limit and the goal SHALL end at the limit (within half a second) with the rover standing at the wait point, its body in its lane, without a move out

#### Scenario: A long wait ends in a pass with the view rule
- **WHEN** both lanes are blocked on the simulator's geometry (the top straight after J2), the camera model feeds the costmap and the view, and the oncoming box is taken away after 40 s at the wait point, at the rover's settings or the simulator's profile
- **THEN** every run SHALL pass from the wait point within 1 s of the removal, none standing at the lane edge

#### Scenario: What a new path drops
- **WHEN** a new path runs on the oncoming lane, or along the same line the other way, or the block lies behind the rover, or was last found longer ago than `borrow_block_memory_s`
- **THEN** the known block SHALL be dropped and nothing of it applied

#### Scenario: Cases that do not change
- **WHEN** lane borrowing is off, or a box appears nearer than the rover can stop at the wait point, or the goal lies before the wait point, or a box crosses the lane and leaves it
- **THEN** the rover SHALL stop or drive as before; a box that appears where the rover can still stop at the wait point SHALL be stopped for there before the confirmation and passed from there if a pass is possible, never worse than before

#### Scenario: The plugins and the lane trees
- **WHEN** FollowLane and `LaneWaitProgressChecker` are loaded on one node and the rover waits before both lanes blocked longer than `movement_time_allowance`
- **THEN** every progress check SHALL pass, and at `borrow_wait_limit_s` the controller SHALL throw `ControllerTimedOut` with "the lane has been blocked for"; a FollowPath failure 107 SHALL end both lane trees at once without a recovery

### Requirement: Lane geometry and zones from the course
With a route graph whose course has a lane map and the launch argument `lane_borrow` true, `nav2_bringup.launch.py` SHALL pass `FollowLane` the lane width, the line width, the side of the oncoming lane and the no-borrow zones in the course frame: per junction the through road between its split stations, the side road from the junction to its mouth line, and every connector. Without a lane map the launch SHALL pass none of these. The lane overlay SHALL keep `lane_borrow` false; a launch argument `lane_borrow` of `nav2_bringup.launch.py` (default false), which `robot_bringup.launch.py` SHALL declare and pass through, SHALL set it. With the argument false the controller SHALL get the same parameter sources as without this change (the parameter file and the lane overlay).

#### Scenario: Hall course
- **WHEN** the stack starts with the hall's route graph
- **THEN** `FollowLane` SHALL get lane width 0.40 m, line width 0.02 m, oncoming side left and 12 zones that cover both junctions, their mouths and connectors

#### Scenario: No lane map
- **WHEN** the route graph has no lane map beside it
- **THEN** `FollowLane` SHALL get no lane geometry and no zones, and the launch SHALL say that it does not pass blocked lanes

#### Scenario: Switched on at launch
- **WHEN** the stack starts with a course that has lanes and `lane_borrow:=true`
- **THEN** `FollowLane` SHALL get `lane_borrow` true with the lane geometry, and without the argument it SHALL get only the parameter file and the overlay (`lane_borrow` false), the launch log saying which

### Requirement: Planning time with lateral samples
With 143 candidates the longest control cycle (the confirming one, which plans twice, or a plan that counts the planning clearance of every valid candidate) SHALL fit the control cycle's budget of 100 ms of wall time, in the library and in the plugin with a real costmap. With a free lane a plan SHALL make no more collision checks than without borrowing.

#### Scenario: Both lanes blocked
- **WHEN** a wall blocks both lanes at the distance that costs the most and the borrow is confirmed
- **THEN** the cycle, the own lane's plan included, SHALL take less than 100 ms of CPU time

#### Scenario: Full clearance count
- **WHEN** every valid candidate has a pose inside the planning clearance
- **THEN** the plan SHALL take less than 100 ms of CPU time

### Requirement: Borrowing visible in the log
The plan debug line SHALL include the chosen end offset, the corridor at the rover and, when no candidate kept the planning clearance, the chosen one's poses inside it; one INFO line SHALL report a borrow start (end offset, station) and one the return to the own lane, each throttled.

#### Scenario: Pass
- **WHEN** the rover passes a box through the oncoming lane
- **THEN** the log SHALL show one line when the borrow starts and one when the rover is back in its lane
