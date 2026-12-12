#include "frenet_pursuit_controller/frenet_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <utility>
#include <vector>

namespace frenet_pursuit_controller
{

namespace
{

struct Candidate
{
  Trajectory traj;
  double violation{0.0};  // max of |kappa| / kappa_max and a_lat / a_lat_max
  int k{0};               // grid index of the end offset in a lane corridor
  bool leaves_own_lane{false};  // in a lane corridor: a move out of the own lane, or back during
                                // a borrow (driven at the borrow speed)
  bool ends_outside{false};     // in a lane corridor: the end offset is outside the own lane
};

/// The candidate from the start state to end offset d1 over S (horizon T, reaching s_T), with
/// its cost; its limits are checked by checkLimits.
Candidate initCandidate(
  const FrenetState & start, const PlannerParams & params, double T, double s_T, double S,
  double d1)
{
  Candidate c;
  Trajectory & t = c.traj;
  t.valid = true;
  t.s0 = start.s;
  t.S = S;
  t.T = T;
  t.s_horizon = std::max(s_T, start.s);
  t.d_end = d1;
  t.lat = QuinticPolynomial::fit(start.d, start.dd, start.ddd, d1, 0.0, 0.0, S);
  t.cost = params.weight_jerk * t.lat.jerkSquaredIntegral() + params.weight_time * T +
    params.weight_end_offset * d1 * d1;
  return c;
}

/// The candidate's worst ratio to the curvature and lateral acceleration limits, and whether
/// it stays within them.
void checkLimits(
  Candidate & c, const ReferenceLine & ref, const FrenetState & start, const SpeedProfile & profile,
  const PlannerParams & params, double step)
{
  Trajectory & t = c.traj;
  const double S = t.S;
  const int n = std::max(1, static_cast<int>(std::ceil(S / step)));
  for (int i = 0; i <= n; ++i) {
    const double x = S * i / n;
    const RefPoint r = ref.at(start.s + x);
    const double k = frenetCurvature(r, t.lat.p(x), t.lat.dp(x), t.lat.ddp(x));
    const double v = profile.speedAt(start.s + x);
    t.max_abs_kappa = std::max(t.max_abs_kappa, std::fabs(k));
    if (params.max_curvature > 0.0) {
      c.violation = std::max(c.violation, std::fabs(k) / params.max_curvature);
    }
    if (params.speed.lateral_accel_max > 0.0) {
      c.violation = std::max(c.violation, v * v * std::fabs(k) / params.speed.lateral_accel_max);
    }
  }
  t.feasible = c.violation <= 1.0;
}

Candidate makeCandidate(
  const ReferenceLine & ref, const FrenetState & start, const SpeedProfile & profile,
  const PlannerParams & params, double T, double s_T, double S, double d1, double step)
{
  Candidate c = initCandidate(start, params, T, s_T, S, d1);
  checkLimits(c, ref, start, profile, params, step);
  return c;
}

/// True if fails(i) for one of i = 0 .. n, tried from coarse to fine: 0, n, then every
/// stride-th index with the stride halved each round. A long obstacle or a zone ahead is then
/// found after a few tries.
template<typename Fails>
bool anyFails(int n, Fails fails)
{
  if (fails(0) || (n > 0 && fails(n))) {
    return true;
  }
  int stride = 1;
  while (2 * stride < n) {
    stride *= 2;
  }
  for (; stride >= 1; stride /= 2) {
    for (int i = stride; i < n; i += stride) {
      // Indices of a coarser round (multiples of 2 * stride) were tried already.
      if (i % (2 * stride) != 0 && fails(i)) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace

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

double FrenetPlanner::firstCheckStation(double s_from, double grid_s0) const
{
  if (std::isnan(grid_s0)) {
    return s_from;
  }
  const double step = std::max(0.01, params_.check_step_m);
  return grid_s0 + std::ceil((s_from - grid_s0) / step - 1e-9) * step;
}

double FrenetPlanner::firstCollision(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  const CollisionFn & collides, int * checks, double grid_s0) const
{
  if (!collides || s_to < s_from) {
    return std::numeric_limits<double>::infinity();
  }
  const double step = std::max(0.01, params_.check_step_m);
  const double first = firstCheckStation(s_from, grid_s0);
  const int n = std::max(0, static_cast<int>(std::ceil((s_to - first) / step)));
  for (int i = 0; i <= n; ++i) {
    const double s = std::min(s_to, first + i * step);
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

double FrenetPlanner::firstBlocked(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  const CollisionFn & collides, const LaneCorridor * corridor, double max_excess,
  bool * on_road, int * checks, double grid_s0) const
{
  if (on_road) {
    *on_road = false;
  }
  if (corridor == nullptr || !corridor->active()) {
    return firstCollision(ref, traj, s_from, s_to, collides, checks, grid_s0);
  }
  if (s_to < s_from) {
    return std::numeric_limits<double>::infinity();
  }
  const double step = std::max(0.01, params_.check_step_m);
  const double first = firstCheckStation(s_from, grid_s0);
  const int n = std::max(0, static_cast<int>(std::ceil((s_to - first) / step)));
  for (int i = 0; i <= n; ++i) {
    const double s = std::min(s_to, first + i * step);
    if (collides) {
      const CartesianState c = traj.cartesian(ref, s);
      if (checks) {
        ++(*checks);
      }
      if (collides(c.x, c.y, c.theta)) {
        return s;
      }
    }
    if (corridor->excess(ref, s, traj.d(s), traj.dd(s), true) > max_excess) {
      if (on_road) {
        *on_road = true;
      }
      return s;
    }
  }
  return std::numeric_limits<double>::infinity();
}

bool FrenetPlanner::collisionFree(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  const CollisionFn & collides, int * checks) const
{
  if (!collides || s_to < s_from) {
    return true;
  }
  const double step = std::max(0.01, params_.check_step_m);
  const int n = static_cast<int>(std::ceil((s_to - s_from) / step));
  return !anyFails(n, [&](int i) {
             const double s = std::min(s_to, s_from + i * step);
             const CartesianState c = traj.cartesian(ref, s);
             if (checks) {
               ++(*checks);
             }
             return collides(c.x, c.y, c.theta);
           });
}

int FrenetPlanner::collidingPoses(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  const CollisionFn & collides, int * checks) const
{
  if (!collides || s_to < s_from) {
    return 0;
  }
  const double step = std::max(0.01, params_.check_step_m);
  const int n = static_cast<int>(std::ceil((s_to - s_from) / step));
  int count = 0;
  for (int i = 0; i <= n; ++i) {
    const double s = std::min(s_to, s_from + i * step);
    const CartesianState c = traj.cartesian(ref, s);
    if (checks) {
      ++(*checks);
    }
    count += collides(c.x, c.y, c.theta) ? 1 : 0;
  }
  return count;
}

bool FrenetPlanner::insideCorridor(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  const LaneCorridor & corridor, bool allow_borrow) const
{
  const double step = std::max(0.01, params_.check_step_m);
  const int n = s_to > s_from ? static_cast<int>(std::ceil((s_to - s_from) / step)) : 0;
  return !anyFails(n, [&](int i) {
             const double s = (n == 0) ? s_from : std::min(s_to, s_from + i * step);
             return !corridor.contains(ref, s, traj.d(s), traj.dd(s), allow_borrow);
           });
}

bool FrenetPlanner::inViewOutsideOwnLane(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  const LaneCorridor & corridor, const ViewFn & in_view) const
{
  if (!in_view || s_to < s_from) {
    return true;
  }
  const double step = std::max(0.01, params_.check_step_m);
  const int n = s_to > s_from ? static_cast<int>(std::ceil((s_to - s_from) / step)) : 0;
  return !anyFails(n, [&](int i) {
             const double s = (n == 0) ? s_from : std::min(s_to, s_from + i * step);
             if (corridor.contains(ref, s, traj.d(s), traj.dd(s), false)) {
               return false;   // the body is inside the own lane here: no view needed
             }
             const CartesianState c = traj.cartesian(ref, s);
             return !in_view(c.x, c.y, c.theta);
           });
}

double FrenetPlanner::ownLaneEnd(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  const LaneCorridor & corridor) const
{
  const auto inside = [&](double s) {
      return corridor.contains(ref, s, traj.d(s), traj.dd(s), false);
    };
  if (!inside(s_from)) {
    return s_from;
  }
  const double step = std::max(0.01, params_.check_step_m);
  const int n = s_to > s_from ? static_cast<int>(std::ceil((s_to - s_from) / step)) : 0;
  double lo = s_from;
  for (int i = 1; i <= n; ++i) {
    const double s = std::min(s_to, s_from + i * step);
    if (!inside(s)) {
      double hi = s;
      while (hi - lo > 1e-3) {
        const double mid = 0.5 * (lo + hi);
        if (inside(mid)) {
          lo = mid;
        } else {
          hi = mid;
        }
      }
      return lo;
    }
    lo = s;
  }
  return std::numeric_limits<double>::infinity();
}

bool FrenetPlanner::slowOutsideOwnLane(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  const LaneCorridor & corridor, double v_max) const
{
  const double step = std::max(0.01, params_.check_step_m);
  const int n = s_to > s_from ? static_cast<int>(std::ceil((s_to - s_from) / step)) : 0;
  for (int i = 0; i <= n; ++i) {
    const double s = (n == 0) ? s_from : std::min(s_to, s_from + i * step);
    if (traj.profile.speedAt(s) > v_max + 1e-6 &&
      !corridor.contains(ref, s, traj.d(s), traj.dd(s), false))
    {
      return false;
    }
  }
  return true;
}

bool FrenetPlanner::planInCorridor(
  const ReferenceLine & ref, const FrenetState & start, double v_target, double s_path_end,
  const CollisionFn & collides, const CollisionFn & in_band, const LaneCorridor & corridor,
  bool allow_borrow, PlanStats * stats, Trajectory * out) const
{
  SpeedProfile profile;
  profile.build(ref, start.s, start.v, v_target, s_path_end, params_.speed);
  // Trajectories outside the own lane: at most the borrow speed, braking down to it from the
  // start speed at decel_max.
  const double v_borrow = std::min(v_target, corridor.params().max_speed_mps);
  SpeedProfile capped = profile;
  capped.capFromStart(v_borrow, params_.speed.forObstacle().decel_max);
  const bool start_in_own_lane = corridor.contains(ref, start.s, start.d, start.dd, false);

  const double step = std::max(0.01, params_.check_step_m);
  const double hstep = std::max(0.05, params_.horizon_step_s);
  std::vector<std::pair<int, double>> offsets;
  std::vector<bool> own_end;
  for (const auto & offset : corridor.endOffsets(ref, start.s)) {
    const bool own = corridor.contains(ref, start.s, offset.second, 0.0, false);
    if (own || allow_borrow) {
      offsets.push_back(offset);
      own_end.push_back(own);
    }
  }
  std::vector<Candidate> cands;
  for (double T = params_.horizon_min_s; T <= params_.horizon_max_s + 1e-9; T += hstep) {
    for (std::size_t i = 0; i < offsets.size(); ++i) {
      // Slow: a move out, and the way back while a borrow goes on. A rover that is outside its
      // lane without a borrow (pushed off, or still turning in) returns as without borrowing.
      const bool leaves = !own_end[i] || (!start_in_own_lane && allow_borrow);
      const double s_T = (leaves ? capped : profile).sAtTime(T);
      double lateral = s_T - start.s;
      if (params_.lateral_length_speed_mps > 0.0) {
        lateral = std::min(lateral, T * params_.lateral_length_speed_mps);
      }
      const double S = std::max(lateral, params_.min_lateral_length_m);
      cands.push_back(initCandidate(start, params_, T, s_T, S, offsets[i].second));
      cands.back().k = offsets[i].first;
      cands.back().leaves_own_lane = leaves;
      cands.back().ends_outside = !own_end[i];
    }
  }
  if (stats) {
    stats->candidates = static_cast<int>(cands.size());
  }
  // Only as far as needed: the smallest |end offset| first, at equal |end offset| the one
  // away from the oncoming lane, then the cheapest.
  const int towards_oncoming = corridor.params().oncoming_left ? 1 : -1;
  std::sort(cands.begin(), cands.end(),
    [towards_oncoming](const Candidate & a, const Candidate & b) {
      if (std::abs(a.k) != std::abs(b.k)) {
        return std::abs(a.k) < std::abs(b.k);
      }
      const bool a_out = a.k * towards_oncoming > 0;
      const bool b_out = b.k * towards_oncoming > 0;
      if (a_out != b_out) {
        return b_out;
      }
      return a.traj.cost < b.traj.cost;
    });

  // Lazily, in that order: within the limits, free of collisions and inside the corridor over
  // the checked length (collisions first: a blocked candidate is usually rejected after a few
  // checks, while the corridor check costs four corners per pose), then without a pose in the
  // band. The valid ones with a pose in the band are kept for the count below.
  const double check_to = std::min(start.s + params_.collision_check_length_m, s_path_end);
  // A move out keeps a share of the curvature limit free for correcting the tracking error.
  const double move_out_kappa = params_.max_curvature > 0.0 ?
    corridor.params().move_out_curvature_share * params_.max_curvature :
    std::numeric_limits<double>::infinity();
  int evaluated = 0;
  int feasible = 0;
  int checks = 0;
  int rejected = 0;
  int band_checks = 0;
  int move_out_rejections = 0;
  int way_back_refusals = 0;
  int move_out_band_refusals = 0;
  bool found = false;
  std::vector<std::size_t> in_band_only;
  // Free of contact, the move-out margin, inside the corridor; then free of the band (found) or
  // kept for the band count.
  const auto valid = [&](std::size_t i) {
      Candidate & c = cands[i];
      if (start_in_own_lane && c.ends_outside && c.traj.max_abs_kappa > move_out_kappa + 1e-9) {
        ++move_out_rejections;
        return false;
      }
      Trajectory & t = c.traj;
      t.profile = c.leaves_own_lane ? capped : profile;
      if (!collisionFree(ref, t, start.s, check_to, collides, &checks)) {
        return false;
      }
      // From inside the own lane to an end inside it: inside the own lane all along. Out of it:
      // inside the corridor where borrowing is allowed, and only once the speed is down; and room
      // to come back after the checked length, for as long as the move out takes (zones and the
      // path's end are known there, obstacles are not). Back from outside: inside the corridor.
      bool inside = false;
      if (!c.leaves_own_lane && start_in_own_lane) {
        inside = insideCorridor(ref, t, start.s, check_to, corridor, false);
      } else {
        const double corridor_to = (start_in_own_lane && c.ends_outside) ?
          std::min(check_to + t.S, s_path_end) : check_to;
        inside = insideCorridor(ref, t, start.s, corridor_to, corridor, true) &&
          (!start_in_own_lane ||
          slowOutsideOwnLane(ref, t, start.s, check_to, corridor, v_borrow));
      }
      if (!inside) {
        ++rejected;
        return false;
      }
      if (in_band && !collisionFree(ref, t, start.s, check_to, in_band, &band_checks)) {
        // During a borrow the way back into the own lane must keep the band free: a way back
        // inside the clearance is refused, not counted below, so the held trajectory stays the
        // plan (or the rover stops on it) until a way back with the clearance fits.
        if (allow_borrow && !start_in_own_lane && !c.ends_outside) {
          ++way_back_refusals;
          return false;
        }
        // So must a move out of the own lane: a pass is not started without room for the
        // clearance (a box seen late is stopped for in the lane), and while the body is still in
        // the lane a re-plan does not swap the held move out for one inside the clearance.
        if (start_in_own_lane && c.ends_outside) {
          ++move_out_band_refusals;
          return false;
        }
        in_band_only.push_back(i);
        return false;
      }
      *out = t;
      return true;
    };
  // Walked one end offset at a time (the candidates of one end offset are adjacent).
  for (std::size_t g0 = 0; g0 < cands.size() && !found; ) {
    std::size_t g1 = g0;
    while (g1 < cands.size() && cands[g1].k == cands[g0].k) {
      ++g1;
    }
    bool any_feasible = false;
    for (std::size_t i = g0; i < g1 && !found; ++i) {
      Candidate & c = cands[i];
      checkLimits(c, ref, start, c.leaves_own_lane ? capped : profile, params_, step);
      ++evaluated;
      if (!c.traj.feasible) {
        continue;
      }
      any_feasible = true;
      ++feasible;
      found = valid(i);
    }
    // Version 1's rule where the rover stays in its lane: when none of this end offset's
    // candidates is within the limits, the least violating one counts (at a curve's speed limit
    // the start state can put every candidate slightly over the lateral acceleration limit).
    // A candidate that leaves the own lane is always within the limits.
    if (!found && !any_feasible && !cands[g0].leaves_own_lane) {
      std::size_t least = g0;
      for (std::size_t i = g0 + 1; i < g1; ++i) {
        if (cands[i].violation < cands[least].violation) {
          least = i;
        }
      }
      found = valid(least);
    }
    g0 = g1;
  }
  // No valid candidate keeps the band free: the one with the fewest poses in the band, the
  // first in the order of choice among equals.
  int band_poses = 0;
  const bool counted = !found && !in_band_only.empty();
  if (counted) {
    std::size_t best = in_band_only.front();
    band_poses = std::numeric_limits<int>::max();
    for (const std::size_t i : in_band_only) {
      const int n = collidingPoses(ref, cands[i].traj, start.s, check_to, in_band, &band_checks);
      if (n < band_poses) {
        band_poses = n;
        best = i;
      }
    }
    *out = cands[best].traj;
    found = true;
  }
  if (stats) {
    stats->evaluated = evaluated;
    stats->feasible = feasible;
    stats->collision_checks = checks;
    stats->corridor_rejections = rejected;
    stats->band_checks = band_checks;
    stats->band_counted = counted;
    stats->band_poses = band_poses;
    stats->move_out_rejections = move_out_rejections;
    stats->way_back_band_refusals = way_back_refusals;
    stats->move_out_band_refusals = move_out_band_refusals;
  }
  return found;
}

Trajectory FrenetPlanner::plan(
  const ReferenceLine & ref, const FrenetState & start, double v_target, double s_path_end,
  const CollisionFn & collides, PlanStats * stats, const LaneCorridor * corridor,
  bool allow_borrow, const CollisionFn & in_band) const
{
  if (corridor != nullptr && corridor->active()) {
    Trajectory t;
    PlanStats in_corridor;
    if (planInCorridor(ref, start, v_target, s_path_end, collides, in_band, *corridor,
      allow_borrow, &in_corridor, &t))
    {
      if (stats) {
        *stats = in_corridor;
      }
      return t;
    }
    // Nothing valid in the corridor (blocked, or the rover is outside it): plan on the own
    // end offsets as without a corridor, which ends in the obstacle stop if the lane is blocked,
    // and before the road's edge if that plan would leave the road.
    PlanStats own;
    t = planOwnOffsets(ref, start, v_target, s_path_end, collides, &own, corridor);
    if (t.obstacle_stop) {
      // The own lane is blocked: down to the borrow speed at decel_max for as long as it stays
      // blocked, so a pass can start at that speed once the block is confirmed.
      t.profile.capFromStart(std::min(v_target, corridor->params().max_speed_mps),
        params_.speed.forObstacle().decel_max);
    }
    if (stats) {
      *stats = in_corridor;
      stats->collision_checks += own.collision_checks;
      stats->own_offsets_only = true;
      stats->own_lane_blocked = t.obstacle_stop && !t.road_stop;
      if (stats->own_lane_blocked) {
        stats->first_contact_s = t.s_collision;
      }
    }
    return t;
  }
  return planOwnOffsets(ref, start, v_target, s_path_end, collides, stats, nullptr);
}

Trajectory FrenetPlanner::planOwnOffsets(
  const ReferenceLine & ref, const FrenetState & start, double v_target, double s_path_end,
  const CollisionFn & collides, PlanStats * stats, const LaneCorridor * road) const
{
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
      cands.push_back(makeCandidate(ref, start, profile, params_, T, s_T, S, d1, step));
    }
  }
  if (stats) {
    stats->candidates = static_cast<int>(cands.size());
    stats->evaluated = stats->candidates;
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

  if (road != nullptr && !road->active()) {
    road = nullptr;
  }
  if (!collides && road == nullptr) {
    Trajectory t = cands.front().traj;
    t.profile = profile;
    return t;
  }

  // With a road: no further out of the corridor than the body is at the start (a rover that
  // is already out of it may come back, but not go further out).
  const double max_excess = road != nullptr ?
    std::max(0.0, road->excess(ref, start.s, start.d, start.dd, true)) + 1e-3 : 0.0;
  const double check_to = std::min(start.s + params_.collision_check_length_m, s_path_end);
  int checks = 0;
  std::size_t best = 0;
  double best_s = -std::numeric_limits<double>::infinity();
  bool best_on_road = false;
  for (std::size_t i = 0; i < cands.size(); ++i) {
    Trajectory & t = cands[i].traj;
    t.profile = profile;
    bool on_road = false;
    const double sc = road != nullptr ?
      firstBlocked(ref, t, start.s, check_to, collides, road, max_excess, &on_road, &checks) :
      firstCollision(ref, t, start.s, check_to, collides, &checks);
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
      best_on_road = on_road;
    }
  }
  if (stats) {
    stats->collision_checks = checks;
  }
  // Every candidate collides (or leaves the road): take the one that gets furthest and stop
  // before the obstacle.
  Trajectory t = cands[best].traj;
  t.obstacle_stop = true;
  t.s_collision = best_s;
  t.road_stop = best_on_road;
  const double s_stop = std::max(start.s, std::min(s_path_end, best_s - params_.obstacle_stop_margin_m));
  t.profile.build(ref, start.s, start.v, v_target, s_stop, params_.speed.forObstacle());
  return t;
}

}  // namespace frenet_pursuit_controller
