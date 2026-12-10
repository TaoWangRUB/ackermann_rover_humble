// Frenet planner, low-speed form (ROS-free).
//
// Lateral offset d(s) as a quintic from the start state (d, d', d'') to the
// lane centre (end offset, 0, 0) over the distance S the speed profile covers
// in the horizon T; candidates for T from horizon_min_s to horizon_max_s (and
// for every lateral end offset, only 0 in version 1). Cost = jerk + time + end
// offset (Werling et al. 2010: C = k_j J + k_t T + k_d d1^2). Candidates beyond
// the curvature limit, the lateral acceleration limit or in collision are
// rejected; the cheapest remaining one is taken.
#ifndef FRENET_PURSUIT_CONTROLLER__FRENET_PLANNER_HPP_
#define FRENET_PURSUIT_CONTROLLER__FRENET_PLANNER_HPP_

#include <functional>
#include <vector>

#include "frenet_pursuit_controller/frenet.hpp"
#include "frenet_pursuit_controller/reference_line.hpp"
#include "frenet_pursuit_controller/speed_profile.hpp"

namespace frenet_pursuit_controller
{

/// True if the vehicle at (x, y, yaw) in the path frame collides.
using CollisionFn = std::function<bool (double x, double y, double yaw)>;

struct PlannerParams
{
  double horizon_min_s{2.0};
  double horizon_max_s{8.0};
  double horizon_step_s{0.5};
  /// Lateral end offsets d1 tried (m); version 1 plans to the lane centre only.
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
  int feasible{0};
  int collision_checks{0};
};

class FrenetPlanner
{
public:
  explicit FrenetPlanner(const PlannerParams & params = PlannerParams())
  : params_(params) {}

  void setParams(const PlannerParams & params) {params_ = params;}
  const PlannerParams & params() const {return params_;}

  /// Plans from the start state; s_path_end: where the path ends (stop).
  /// collides may be empty (no collision checks).
  Trajectory plan(
    const ReferenceLine & ref, const FrenetState & start, double v_target, double s_path_end,
    const CollisionFn & collides, PlanStats * stats = nullptr) const;

  /// First s in [s_from, s_to] where the trajectory collides, or +infinity.
  double firstCollision(
    const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
    const CollisionFn & collides, int * checks = nullptr) const;

private:
  PlannerParams params_;
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__FRENET_PLANNER_HPP_
