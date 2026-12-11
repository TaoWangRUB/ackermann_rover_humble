// Frenet planner, low-speed form (ROS-free).
//
// Lateral offset d(s) as a quintic from the start state (d, d', d'') to the
// lane centre (end offset, 0, 0) over the distance S the speed profile covers
// in the horizon T; candidates for T from horizon_min_s to horizon_max_s and
// for every lateral end offset (lateral_end_offsets_m, only 0 by default).
// Cost = jerk + time + end offset (Werling et al. 2010: C = k_j J + k_t T +
// k_d d1^2). Candidates beyond the curvature limit, the lateral acceleration
// limit or in collision are rejected; the cheapest remaining one is taken.
//
// With an active lane corridor (lane_corridor.hpp) the end offsets are a grid
// across the corridor at the rover instead. A candidate is valid when it is
// feasible, inside the corridor and free of collisions over the checked length
// (end offset held to its end). Where none of the candidates to one end offset
// is feasible and they keep the rover in its own lane, the least violating of
// them counts as feasible, as in version 1 (at a curve's speed limit the start
// state can put every candidate slightly over the lateral acceleration limit).
// Among the valid ones the choice is: the fewest poses inside the clearance
// band (the footprint grown by the pass clearance; only when a band check is
// given), then the smallest |end offset| (pass a blocked lane only as far as
// needed), at equal |end offset| the one away from the oncoming lane, then the
// lowest cost. The candidates are walked in the order of the last three and the
// first valid one without a pose in the band is taken; only if there is none,
// the band poses of every valid one are counted. The way back into the own lane
// during a borrow (start outside the own lane, borrow allowed, end inside it) and
// a move out of it (start inside, end outside) are valid only with no pose in the
// band: one inside it is refused, not counted.
// If no candidate is valid, the plan is made as without a corridor, on
// lateral_end_offsets_m only, without the band (so a blocked road ends in the
// obstacle stop within the own lane); that stop's speed profile is capped at
// the corridor's max_speed_mps, braking down to it at decel_max, so a pass can
// start slowly once the block is confirmed. That plan must not leave the road
// either: a pose whose body reaches further out of the corridor than at the
// start counts like a collision (a stop before it, marked as a stop for the
// road's edge, which does not block the lane).
//
// End offsets outside the own lane are offered only when the caller allows a
// borrow. A candidate whose body is outside the own lane anywhere (at its end
// or at the start) is driven at no more than the corridor's max_speed_mps: its
// speed profile brakes down to that at decel_max, and the body may leave the
// own lane only where the speed is down. Every other candidate must keep the
// body inside the own lane. A move out of the own lane must also leave room to
// come back: the corridor (the map, not the obstacles) is checked on beyond the
// checked length for the candidate's own manoeuvre length, with the end offset
// held, so a no-borrow zone or the path's end just beyond the checked length
// rejects it. A move out is taken only if its curvature stays within
// move_out_curvature_share of the curvature limit. Whether the space a move out goes into has
// been seen (the view rule, D17) is the caller's: inViewOutsideOwnLane and ownLaneEnd below.
#ifndef FRENET_PURSUIT_CONTROLLER__FRENET_PLANNER_HPP_
#define FRENET_PURSUIT_CONTROLLER__FRENET_PLANNER_HPP_

#include <functional>
#include <limits>
#include <vector>

#include "frenet_pursuit_controller/frenet.hpp"
#include "frenet_pursuit_controller/lane_corridor.hpp"
#include "frenet_pursuit_controller/reference_line.hpp"
#include "frenet_pursuit_controller/speed_profile.hpp"

namespace frenet_pursuit_controller
{

/// True if the vehicle at (x, y, yaw) in the path frame collides.
using CollisionFn = std::function<bool (double x, double y, double yaw)>;
/// True if the space under the vehicle's footprint at (x, y, yaw) in the path frame has been seen
/// by the sensor (D17).
using ViewFn = std::function<bool (double x, double y, double yaw)>;

struct PlannerParams
{
  double horizon_min_s{2.0};
  double horizon_max_s{8.0};
  double horizon_step_s{0.5};
  /// Lateral end offsets d1 tried (m) without a lane corridor (and when no candidate in the
  /// corridor is valid); by default the lane centre only.
  std::vector<double> lateral_end_offsets_m{0.0};
  double weight_jerk{1.0};
  double weight_time{1.0};
  double weight_end_offset{100.0};
  /// Curvature limit: 1 / minimum turning radius.
  double max_curvature{1.0 / 0.45};
  /// Shortest lateral manoeuvre (m), also near the path end.
  double min_lateral_length_m{0.3};
  /// When > 0: a candidate of horizon T removes its offset over at most T x this speed (m),
  /// so the lateral manoeuvres keep the lengths they have at this speed also when the vehicle
  /// drives faster; the curvature and lateral acceleration limits then decide which ones are
  /// feasible. 0: over the distance the speed profile covers in T.
  double lateral_length_speed_mps{0.0};
  /// Sampling step of the feasibility and collision checks.
  double check_step_m{0.05};
  /// How far ahead the trajectory is checked against the costmap.
  double collision_check_length_m{2.0};
  /// Distance kept to the first colliding pose when stopping for an obstacle.
  double obstacle_stop_margin_m{0.10};
  SpeedProfileParams speed;
};

/// The planned trajectory, kept in Frenet coordinates: d(s) is the quintic on
/// [s0, s0 + S] and the end offset after it (before s0: the start state continued linearly).
struct Trajectory
{
  bool valid{false};
  double s0{0.0};
  double S{0.0};          ///< length of the lateral manoeuvre along the reference
  double T{0.0};          ///< chosen horizon (s)
  double s_horizon{0.0};  ///< s reached at T
  double d_end{0.0};
  double cost{0.0};
  double max_abs_kappa{0.0};
  bool feasible{true};       ///< within curvature and lateral acceleration limits
  bool obstacle_stop{false};  ///< speed profile stops before an obstacle
  double s_collision{0.0};    ///< first colliding s when obstacle_stop
  /// With obstacle_stop: what is there is the road's edge (a pose outside the lane corridor),
  /// not an obstacle.
  bool road_stop{false};
  /// The speed profile stops at the commit point of a move out (the last station where the
  /// stopped body is still inside the own lane, less the caller's margin) because the space it
  /// moves into has not been seen yet (D17); not an obstacle.
  bool view_stop{false};
  /// With obstacle_stop: the stop is the wait point before a blockage that no pass can get round
  /// now (D18), borrow.wait_gap_m before the first contact instead of obstacle_stop_margin_m.
  bool wait_stop{false};
  /// With wait_stop: the stop is the wait point only because the block is not confirmed yet (D19,
  /// rule A: the approach is capped there); a pass may still start once it is confirmed.
  bool wait_cap{false};
  QuinticPolynomial lat;
  SpeedProfile profile;

  double d(double s) const;
  double dd(double s) const;
  double ddd(double s) const;
  CartesianState cartesian(const ReferenceLine & ref, double s) const;
};

struct PlanStats
{
  int candidates{0};
  /// Candidates whose limits were checked: all of them without a lane corridor; with one,
  /// those up to the chosen one in the order of choice.
  int evaluated{0};
  int feasible{0};          ///< of the evaluated ones
  int collision_checks{0};
  /// With a lane corridor: collision-free candidates rejected because the body would leave it.
  int corridor_rejections{0};
  /// With a lane corridor: no candidate in it was valid, the plan was made on
  /// lateral_end_offsets_m as without one.
  bool own_offsets_only{false};
  /// With a lane corridor: that plan stops for an obstacle, so the own lane is blocked, and
  /// the station where it first collides.
  bool own_lane_blocked{false};
  double first_contact_s{std::numeric_limits<double>::quiet_NaN()};
  /// With a lane corridor and a band check: the band checks made; and when no valid candidate
  /// kept the band free, so the band poses of every valid one were counted, the count of the
  /// chosen one.
  int band_checks{0};
  bool band_counted{false};
  int band_poses{0};
  /// With a lane corridor: valid moves out of the own lane rejected because their curvature
  /// exceeds move_out_curvature_share of the limit.
  int move_out_rejections{0};
  /// With a lane corridor, during a borrow: ways back into the own lane that were free of
  /// contact but had a pose in the band, refused.
  int way_back_band_refusals{0};
  /// With a lane corridor: moves out of the own lane (start inside it, end outside) that were
  /// free of contact but had a pose in the band, refused.
  int move_out_band_refusals{0};
};

class FrenetPlanner
{
public:
  explicit FrenetPlanner(const PlannerParams & params = PlannerParams())
  : params_(params) {}

  void setParams(const PlannerParams & params) {params_ = params;}
  const PlannerParams & params() const {return params_;}

  /// Plans from the start state; s_path_end: where the path ends (stop).
  /// collides may be empty (no collision checks). corridor: the lane corridor of this
  /// reference line, or null (none). allow_borrow false: no end offset outside the own lane.
  /// in_band: true if the footprint grown by the pass clearance touches an obstacle at
  /// (x, y, yaw); used with an active corridor only; empty: no band.
  Trajectory plan(
    const ReferenceLine & ref, const FrenetState & start, double v_target, double s_path_end,
    const CollisionFn & collides, PlanStats * stats = nullptr,
    const LaneCorridor * corridor = nullptr, bool allow_borrow = true,
    const CollisionFn & in_band = CollisionFn()) const;

  /// True if every pose of the trajectory on [s_from, s_to] (every check_step_m) whose body is
  /// outside the own lane is in view (D17: the stretch of a move out that must have been seen).
  bool inViewOutsideOwnLane(
    const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
    const LaneCorridor & corridor, const ViewFn & in_view) const;

  /// The last station from s_from on up to which the body on the trajectory stays inside the own
  /// lane (the corridor's own-lane test): the first station outside it is found on the
  /// check_step_m grid up to s_to and narrowed to 1 mm by bisection. s_from itself if the body is
  /// outside there, +infinity if it stays inside up to s_to.
  double ownLaneEnd(
    const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
    const LaneCorridor & corridor) const;

  /// First s in [s_from, s_to] where the trajectory collides, or +infinity. The poses are
  /// check_step_m apart from s_from on, and s_to; with grid_s0 given, from the first station
  /// grid_s0 + k check_step_m at or after s_from on instead: the held trajectory is checked on the
  /// poses its plan was checked on (from its start s0), so a pose between two of them, where the
  /// footprint can cut up to the sampling's sagitta into a cell the plan's poses cleared, does not
  /// count as a new collision.
  double firstCollision(
    const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
    const CollisionFn & collides, int * checks = nullptr,
    double grid_s0 = std::numeric_limits<double>::quiet_NaN()) const;

  /// True if the trajectory is free of collisions on [s_from, s_to]: the same poses as
  /// firstCollision, checked from coarse to fine (start, end, then halving the stride), so an
  /// obstacle on it is usually found after a few checks.
  bool collisionFree(
    const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
    const CollisionFn & collides, int * checks = nullptr) const;

  /// First s in [s_from, s_to] where the trajectory collides or, with a corridor, where the
  /// body reaches further out of it than max_excess (allow_borrow true), or +infinity; on_road
  /// tells which (true: the corridor). The same poses as firstCollision (grid_s0 as there).
  double firstBlocked(
    const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
    const CollisionFn & collides, const LaneCorridor * corridor, double max_excess,
    bool * on_road, int * checks = nullptr,
    double grid_s0 = std::numeric_limits<double>::quiet_NaN()) const;

  /// How many of the poses of firstCollision on [s_from, s_to] collide.
  int collidingPoses(
    const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
    const CollisionFn & collides, int * checks = nullptr) const;

  /// True if the body stays inside the corridor along the trajectory on [s_from, s_to],
  /// checked every check_step_m (from coarse to fine as collisionFree). allow_borrow false:
  /// inside the own lane.
  bool insideCorridor(
    const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
    const LaneCorridor & corridor, bool allow_borrow = true) const;

  /// True if the trajectory's speed is at most v_max wherever on [s_from, s_to] the body is
  /// outside the own lane.
  bool slowOutsideOwnLane(
    const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
    const LaneCorridor & corridor, double v_max) const;

private:
  /// The first checked station at or after s_from: s_from itself, or with grid_s0 the first
  /// station of the grid grid_s0 + k check_step_m.
  double firstCheckStation(double s_from, double grid_s0) const;

  /// The plan on lateral_end_offsets_m (without a corridor). road: the corridor whose edge
  /// counts like an obstacle (see firstBlocked; null: none).
  Trajectory planOwnOffsets(
    const ReferenceLine & ref, const FrenetState & start, double v_target, double s_path_end,
    const CollisionFn & collides, PlanStats * stats, const LaneCorridor * road) const;

  /// The plan within an active corridor; false if no candidate is valid.
  bool planInCorridor(
    const ReferenceLine & ref, const FrenetState & start, double v_target, double s_path_end,
    const CollisionFn & collides, const CollisionFn & in_band, const LaneCorridor & corridor,
    bool allow_borrow, PlanStats * stats, Trajectory * out) const;

  PlannerParams params_;
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__FRENET_PLANNER_HPP_
