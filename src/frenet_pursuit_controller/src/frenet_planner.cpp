#include "frenet_pursuit_controller/frenet_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace frenet_pursuit_controller
{

double Trajectory::d(double s) const
{
  const double x = s - s0;
  if (x < 0.0) {
    return lat.p(0.0) + lat.dp(0.0) * x;
  }
  if (x > S) {
    return d_end;
  }
  return lat.p(x);
}

double Trajectory::dd(double s) const
{
  const double x = s - s0;
  if (x < 0.0) {
    return lat.dp(0.0);
  }
  if (x > S) {
    return 0.0;
  }
  return lat.dp(x);
}

double Trajectory::ddd(double s) const
{
  const double x = s - s0;
  if (x < 0.0 || x > S) {
    return 0.0;
  }
  return lat.ddp(x);
}

CartesianState Trajectory::cartesian(const ReferenceLine & ref, double s) const
{
  CartesianState c = frenetToCartesian(ref, s, d(s), dd(s), ddd(s));
  c.v = profile.speedAt(s);
  return c;
}

double FrenetPlanner::firstCollision(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  const CollisionFn & collides, int * checks) const
{
  if (!collides || s_to < s_from) {
    return std::numeric_limits<double>::infinity();
  }
  const double step = std::max(0.01, params_.check_step_m);
  const int n = static_cast<int>(std::ceil((s_to - s_from) / step));
  for (int i = 0; i <= n; ++i) {
    const double s = std::min(s_to, s_from + i * step);
    const CartesianState c = traj.cartesian(ref, s);
    if (checks) {
      ++(*checks);
    }
    if (collides(c.x, c.y, c.theta)) {
      return s;
    }
  }
  return std::numeric_limits<double>::infinity();
}

Trajectory FrenetPlanner::plan(
  const ReferenceLine & ref, const FrenetState & start, double v_target, double s_path_end,
  const CollisionFn & collides, PlanStats * stats) const
{
  struct Candidate
  {
    Trajectory traj;
    double violation{0.0};  // max of |kappa| / kappa_max and a_lat / a_lat_max
  };

  SpeedProfile profile;
  profile.build(ref, start.s, start.v, v_target, s_path_end, params_.speed);

  const double step = std::max(0.01, params_.check_step_m);
  const double hstep = std::max(0.05, params_.horizon_step_s);
  std::vector<Candidate> cands;
  for (double T = params_.horizon_min_s; T <= params_.horizon_max_s + 1e-9; T += hstep) {
    const double s_T = profile.sAtTime(T);
    double lateral = s_T - start.s;
    if (params_.lateral_length_speed_mps > 0.0) {
      lateral = std::min(lateral, T * params_.lateral_length_speed_mps);
    }
    const double S = std::max(lateral, params_.min_lateral_length_m);
    for (const double d1 : params_.lateral_end_offsets_m) {
      Candidate c;
      Trajectory & t = c.traj;
      t.valid = true;
      t.s0 = start.s;
      t.S = S;
      t.T = T;
      t.s_horizon = std::max(s_T, start.s);
      t.d_end = d1;
      t.lat = QuinticPolynomial::fit(start.d, start.dd, start.ddd, d1, 0.0, 0.0, S);
      t.cost = params_.weight_jerk * t.lat.jerkSquaredIntegral() + params_.weight_time * T +
        params_.weight_end_offset * d1 * d1;
      const int n = std::max(1, static_cast<int>(std::ceil(S / step)));
      for (int i = 0; i <= n; ++i) {
        const double x = S * i / n;
        const RefPoint r = ref.at(start.s + x);
        const double k = frenetCurvature(r, t.lat.p(x), t.lat.dp(x), t.lat.ddp(x));
        const double v = profile.speedAt(start.s + x);
        t.max_abs_kappa = std::max(t.max_abs_kappa, std::fabs(k));
        if (params_.max_curvature > 0.0) {
          c.violation = std::max(c.violation, std::fabs(k) / params_.max_curvature);
        }
        if (params_.speed.lateral_accel_max > 0.0) {
          c.violation = std::max(c.violation, v * v * std::fabs(k) / params_.speed.lateral_accel_max);
        }
      }
      t.feasible = c.violation <= 1.0;
      cands.push_back(std::move(c));
    }
  }
  if (stats) {
    stats->candidates = static_cast<int>(cands.size());
    stats->feasible = static_cast<int>(std::count_if(cands.begin(), cands.end(),
      [](const Candidate & c) {return c.traj.feasible;}));
  }
  if (cands.empty()) {
    return Trajectory{};
  }
  // Feasible ones by cost; if none is feasible, the least violating first.
  std::sort(cands.begin(), cands.end(), [](const Candidate & a, const Candidate & b) {
      if (a.traj.feasible != b.traj.feasible) {
        return a.traj.feasible;
      }
      if (!a.traj.feasible && a.violation != b.violation) {
        return a.violation < b.violation;
      }
      return a.traj.cost < b.traj.cost;
    });

  if (!collides) {
    Trajectory t = cands.front().traj;
    t.profile = profile;
    return t;
  }

  const double check_to = std::min(start.s + params_.collision_check_length_m, s_path_end);
  int checks = 0;
  std::size_t best = 0;
  double best_s = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < cands.size(); ++i) {
    Trajectory & t = cands[i].traj;
    t.profile = profile;
    const double sc = firstCollision(ref, t, start.s, check_to, collides, &checks);
    if (std::isinf(sc)) {
      if (stats) {
        stats->collision_checks = checks;
      }
      return t;
    }
    // Rejected; remember the one that gets furthest (feasible ones sort first).
    if (sc > best_s + 1e-6) {
      best_s = sc;
      best = i;
    }
  }
  if (stats) {
    stats->collision_checks = checks;
  }
  // Every candidate collides: take the one that gets furthest and stop before the obstacle.
  Trajectory t = cands[best].traj;
  t.obstacle_stop = true;
  t.s_collision = best_s;
  const double s_stop = std::max(start.s, std::min(s_path_end, best_s - params_.obstacle_stop_margin_m));
  t.profile.build(ref, start.s, start.v, v_target, s_stop, params_.speed);
  return t;
}

}  // namespace frenet_pursuit_controller
