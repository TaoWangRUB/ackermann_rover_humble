// Lane corridor: where the rover's body may be while it follows its lane (ROS-free).
//
// The reference line is the own lane's centre; offsets are left positive. The
// corridor bounds every point of the body outline (a rectangle around
// base_link) by the inner faces of the painted lines, less line_margin_m:
//  - on the own lane's outer side: always the own lane's edge line;
//  - on the oncoming side: the centre line, or the oncoming lane's edge line
//    where borrowing is allowed.
// Borrowing (using the oncoming lane to pass a blocked lane) is allowed
// everywhere on a path except in the no-borrow zones (polygons around the
// junctions, in the path frame, mapped onto the reference line when the path
// arrives and widened by borrow_zone_margin_m at both ends) and on the last
// no_borrow_before_path_end_m of the path, so the rover is back in its lane
// before the goal.
//
// Corner model: the corners are placed with the body's heading relative to
// the reference (from d and d' = dd/ds), first in the tangent frame of the
// reference point at base_link's s, where the reference is taken as a circle
// of the local curvature; the corner's station s_c follows from that circle.
// The corner's offset is then taken again from the reference point at s_c,
// with the local circle there. On a straight or an arc this is exact; where
// the curvature changes, the remaining error is second order in the corner's
// distance along the tangent at s_c (a few millimetres at most; measured in
// test_lane_corridor).
#ifndef FRENET_PURSUIT_CONTROLLER__LANE_CORRIDOR_HPP_
#define FRENET_PURSUIT_CONTROLLER__LANE_CORRIDOR_HPP_

#include <string>
#include <utility>
#include <vector>

#include "frenet_pursuit_controller/reference_line.hpp"

namespace frenet_pursuit_controller
{

struct LaneBorrowParams
{
  /// Off: the planner samples only its own end offsets (lateral_end_offsets_m), as without
  /// a corridor.
  bool enabled{false};
  /// Step of the end offset grid across the corridor.
  double lateral_sample_step_m{0.05};
  /// Lane width, line centre to line centre; 0 or less: unknown, no corridor.
  double lane_width_m{0.0};
  double line_width_m{0.0};
  /// The body outline stays this far inside the inner face of a line.
  double line_margin_m{0.02};
  /// Side of the oncoming lane: left for right-hand traffic.
  bool oncoming_left{true};
  /// Body outline from base_link: front, rear, half width.
  double outline_front_m{0.237};
  double outline_rear_m{0.066};
  double outline_half_width_m{0.087};
  /// No borrowing on the last this many metres of the path.
  double no_borrow_before_path_end_m{1.0};
  /// The no-borrow zones are widened by this along the reference line at both ends.
  double borrow_zone_margin_m{0.30};
  /// No-borrow zones: polygons in the path frame.
  std::vector<std::vector<Point2>> no_borrow_zones;
  /// A borrow starts only after the own lane has been blocked in every plan for this long
  /// (seconds of the caller's clock) ...
  double confirm_s{1.0};
  /// ... with the first contact staying within this of the same station.
  double confirm_station_tolerance_m{0.15};
  /// Speed cap of every trajectory that leaves the own lane, and of the approach while the own
  /// lane is blocked (the user's pass speed, 0.50 m/s; a rover cruising slower keeps its speed).
  double max_speed_mps{0.50};
  /// A move out of the own lane is taken only if its curvature stays within this share of the
  /// planner's curvature limit. The rest is steering authority to correct the tracking error
  /// while the rover moves out; a box that leaves less room is stopped for in the lane.
  double move_out_curvature_share{0.8};
  /// Clearance the planner keeps where it can: the footprint grown by this is the band whose
  /// poses rank the candidates free of contact (the caller makes the band check). One costmap
  /// cell (a held pass survives the obstacle's picture growing by a cell) + the largest tracking
  /// error during a pass + the footprint's cut between check poses, rounded up (design D12).
  double pass_clearance_m{0.10};
  /// View rule (D17), used when the caller gives a view check (seen space): the stretch of a
  /// move out that must have been seen is every pose of it whose body is outside the own lane,
  /// from its start up to the own lane's first contact plus this (the costmap footprint's front:
  /// base_link abreast of the obstacle's near face).
  double view_beyond_contact_m{0.29};
  /// While that stretch has not been seen, the move out's speed profile stops at the commit
  /// point: the last station where the stopped body is still inside the own lane, less this.
  double view_stop_margin_m{0.0};
  /// D18: with the own lane blocked where borrowing is allowed and no pass possible now (no valid
  /// candidate with the oncoming lane allowed), the rover stops this far before the blockage
  /// instead of obstacle_stop_margin_m and waits there: along the path, from base_link's station
  /// where it stands to the station at which the costmap footprint first touches the blockage on
  /// the own lane's stop plan (the same distance obstacle_stop_margin_m keeps). The room a pass
  /// needs from standstill, measured in the closed loop, plus a margin (design D18). 0: off (the
  /// stop of version 1 as before).
  double wait_gap_m{0.85};
  /// A wait point that moves on (away from the rover) by at least this is followed; one that
  /// moves back is not (the rover does not back up). The plugin sets it from the costmap's cell
  /// (0.8 cell: a cell of the obstacle's picture, less what the station's refinement scatters).
  double wait_follow_m{0.04};
  /// D19 (rule B): while the rover stands held at a wait point (D18) or at the lane edge for the
  /// view (D17), the wait counts as progress (the plugin tells Nav2's progress check so) for up to
  /// this long (seconds of the caller's clock); beyond it the wait ends as a failure that says why
  /// (StepResult::wait_limit_reached). 0: off (a wait is no progress, and nothing ends it here).
  double wait_limit_s{120.0};
  /// D19 (rule A): what is known about a blockage (its place, whether the rover waits for it, since
  /// when) outlives the path: a new path whose reference line runs over that place takes it over
  /// at its first cycle, if the block was last found there at most this long ago (else it is
  /// dropped and found again by the plans, as before).
  double block_memory_s{30.0};
  /// D19 (rule A): while the own lane is blocked and the block is not confirmed yet (D9), the
  /// approach stops at the wait point (where it can still stop there), also when a pass looks
  /// possible. Only the tests that show the case without it turn it off; not a plugin parameter.
  bool cap_unconfirmed_approach{true};
  /// D16: during a borrow, when no candidate is valid and the body is still inside the own lane,
  /// the borrow ends and the rover stops in its lane (a new pass needs a new confirmation). Only
  /// the tests that show the case without D16 turn it off; not a parameter of the plugin.
  bool give_up_blocked_move_out{true};
};

/// Parses polygons written as [[[x, y], [x, y], ...], [[x, y], ...]] (JSON numbers).
/// Empty text or [] gives no polygons. Returns an empty string on success, else what is wrong.
std::string parsePolygons(const std::string & text, std::vector<std::vector<Point2>> * polygons);

/// Why no corridor can be built from these parameters (lane geometry missing or too narrow
/// for the body, no sample step); empty when it can. params.enabled is not looked at.
std::string laneGeometryProblem(const LaneBorrowParams & params);

/// Even-odd point in polygon test.
bool pointInPolygon(const std::vector<Point2> & polygon, double x, double y);

/// A body corner as seen from the reference line.
struct CornerOffset
{
  double s{0.0};  ///< station of the corner's foot on the reference
  double d{0.0};  ///< lateral offset of the corner (left positive)
};

class LaneCorridor
{
public:
  /// Sets the corridor up for the path of ref. borrow_on_path false: the oncoming lane is
  /// not used anywhere on this path (the own lane's offsets are still sampled). The corridor
  /// stays inactive when params.enabled is false or the lane geometry is missing or too
  /// narrow for the body; the planner then works on its own end offsets only.
  void build(const ReferenceLine & ref, const LaneBorrowParams & params, bool borrow_on_path);
  void clear();

  bool active() const {return active_;}
  bool borrowOnPath() const {return borrow_on_path_;}
  const LaneBorrowParams & params() const {return params_;}

  /// Borrowing allowed at station s.
  bool borrowAllowed(double s) const;
  /// Bounds for every point of the body outline at station s (left positive). allow_borrow
  /// false: the own lane only.
  double outlineMin(double s, bool allow_borrow = true) const;
  double outlineMax(double s, bool allow_borrow = true) const;

  /// The four corners (front left, front right, rear left, rear right) of the body with
  /// base_link at offset d and slope dd (= dd/ds) at station s. False where the model breaks
  /// down: base_link or a corner near or beyond the reference's centre of curvature.
  bool corners(
    const ReferenceLine & ref, double s, double d, double dd, CornerOffset out[4]) const;
  /// True if that body lies inside the corridor.
  bool contains(
    const ReferenceLine & ref, double s, double d, double dd, bool allow_borrow = true) const;
  /// How far that body reaches out of the corridor (m): 0 inside it, +infinity where the
  /// corner model breaks down or the corridor is inactive.
  double excess(
    const ReferenceLine & ref, double s, double d, double dd, bool allow_borrow = true) const;

  /// End offsets k * lateral_sample_step_m for which the body parallel to the reference at
  /// station s lies inside the corridor, as (k, offset), k ascending; k = 0 always included.
  std::vector<std::pair<int, double>> endOffsets(const ReferenceLine & ref, double s) const;
  /// base_link offset range at station s for the body parallel to the reference (bisection).
  std::pair<double, double> baseBounds(
    const ReferenceLine & ref, double s, bool allow_borrow = true) const;

  /// Stations where borrowing is not allowed: [from, to], ascending, merged (the end rule
  /// included, its upper end +infinity).
  const std::vector<std::pair<double, double>> & noBorrowIntervals() const {return no_borrow_;}

private:
  LaneBorrowParams params_;
  bool active_{false};
  bool borrow_on_path_{false};
  double inner_own_{0.0};   ///< own lane: inner faces of its lines less the margin
  double inner_far_{0.0};   ///< oncoming lane's edge line: inner face less the margin
  std::vector<std::pair<double, double>> no_borrow_;
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__LANE_CORRIDOR_HPP_
