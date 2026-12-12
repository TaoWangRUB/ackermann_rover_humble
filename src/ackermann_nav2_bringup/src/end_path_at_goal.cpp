#include "ackermann_nav2_bringup/end_path_at_goal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ackermann_nav2_bringup
{

const char * toString(EndAtGoalOutcome o)
{
  switch (o) {
    case EndAtGoalOutcome::kCut: return "cut";
    case EndAtGoalOutcome::kExtended: return "extended";
    case EndAtGoalOutcome::kExtendedCapped: return "extended (capped)";
    case EndAtGoalOutcome::kTooFewPoses: return "fewer than two poses";
    case EndAtGoalOutcome::kGoalBeforeTail: return "goal before the path's tail";
    case EndAtGoalOutcome::kGoalTooFar: return "goal too far from the path";
  }
  return "?";
}

namespace
{

constexpr double kSamePoint = 1e-3;   // m: a cut this close to a pose ends the path at that pose

}  // namespace

EndAtGoalResult endPathAtGoal(
  const std::vector<PathPose> & path, double gx, double gy, const EndAtGoalParams & params)
{
  EndAtGoalResult r;
  r.path = path;
  const std::size_t n = path.size();
  if (n < 2) {
    r.outcome = EndAtGoalOutcome::kTooFewPoses;
    return r;
  }
  std::vector<double> s(n, 0.0);
  for (std::size_t i = 1; i < n; ++i) {
    s[i] = s[i - 1] + std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
  }
  const double length = s.back();
  if (!(length > 1e-6)) {
    r.outcome = EndAtGoalOutcome::kTooFewPoses;
    return r;
  }
  const double tail_start = std::max(0.0, length - std::max(0.0, params.tail_m));

  // Nearest point of the tail.
  double best_d2 = std::numeric_limits<double>::max();
  std::size_t best_i = 0;
  double best_t = 0.0;
  bool best_before_tail = false;
  int tail_segments = 0;
  for (std::size_t i = 0; i + 1 < n; ++i) {
    if (s[i + 1] <= tail_start) {
      continue;
    }
    const double len = s[i + 1] - s[i];
    if (len < 1e-9) {
      continue;
    }
    ++tail_segments;
    const double dx = path[i + 1].x - path[i].x;
    const double dy = path[i + 1].y - path[i].y;
    const double t_lo = std::clamp((tail_start - s[i]) / len, 0.0, 1.0);
    const double t_raw = ((gx - path[i].x) * dx + (gy - path[i].y) * dy) / (len * len);
    const double t = std::clamp(t_raw, t_lo, 1.0);
    const double px = path[i].x + t * dx;
    const double py = path[i].y + t * dy;
    const double d2 = (gx - px) * (gx - px) + (gy - py) * (gy - py);
    if (d2 < best_d2) {
      best_d2 = d2;
      best_i = i;
      best_t = t;
      // Clamped at the start of the tail (not at an inner pose): the goal lies before it.
      best_before_tail = t_raw < t_lo && s[i] <= tail_start + 1e-12;
    }
  }

  // The straight continuation beyond the end, along the last heading.
  const PathPose & end = path.back();
  std::size_t k = n - 1;
  while (k > 0 && std::hypot(end.x - path[k - 1].x, end.y - path[k - 1].y) <= 1e-6) {
    --k;
  }
  const PathPose & before_end = path[k - 1];
  const double ul = std::hypot(end.x - before_end.x, end.y - before_end.y);
  const double ux = (end.x - before_end.x) / ul;
  const double uy = (end.y - before_end.y) / ul;
  const double end_yaw = std::atan2(uy, ux);
  const double along = (gx - end.x) * ux + (gy - end.y) * uy;
  const double lateral = std::fabs(-(gx - end.x) * uy + (gy - end.y) * ux);

  if (along > 0.0 && lateral * lateral <= best_d2) {
    r.goal_offset_m = lateral;
    if (lateral > params.max_goal_offset_m) {
      r.outcome = EndAtGoalOutcome::kGoalTooFar;
      return r;
    }
    const double max_ext = std::max(0.0, params.max_extension_m);
    const double e = std::min(along, max_ext);
    r.outcome = along > max_ext + 1e-9 ? EndAtGoalOutcome::kExtendedCapped : EndAtGoalOutcome::kExtended;
    r.length_change_m = e;
    r.path.back().yaw = end_yaw;
    if (e <= kSamePoint) {
      // At the end already: the old end stays the last pose.
      r.outcome = EndAtGoalOutcome::kCut;
      r.length_change_m = 0.0;
      return r;
    }
    const double tail_len = length - tail_start;
    const double spacing = std::clamp(tail_segments > 0 ? tail_len / tail_segments : e, 0.01, 1.0);
    for (int j = 1; j * spacing < e - kSamePoint; ++j) {
      r.path.push_back({end.x + j * spacing * ux, end.y + j * spacing * uy, end_yaw});
    }
    r.path.push_back({end.x + e * ux, end.y + e * uy, end_yaw});
    return r;
  }

  r.goal_offset_m = std::sqrt(best_d2);
  if (best_before_tail) {
    r.outcome = EndAtGoalOutcome::kGoalBeforeTail;
    return r;
  }
  if (r.goal_offset_m > params.max_goal_offset_m) {
    r.outcome = EndAtGoalOutcome::kGoalTooFar;
    return r;
  }
  const PathPose & a = path[best_i];
  const PathPose & b = path[best_i + 1];
  const double seg_len = s[best_i + 1] - s[best_i];
  const double from_a = best_t * seg_len;
  r.outcome = EndAtGoalOutcome::kCut;
  r.length_change_m = s[best_i] + from_a - length;
  r.path.assign(path.begin(), path.begin() + static_cast<std::ptrdiff_t>(best_i) + 1);
  if (from_a <= kSamePoint) {
    // The cut is at pose best_i: it ends the path, heading as the rover arrives there.
    double yaw = std::atan2(b.y - a.y, b.x - a.x);
    for (std::size_t j = best_i; j > 0; --j) {
      const PathPose & p0 = path[j - 1];
      if (std::hypot(a.x - p0.x, a.y - p0.y) > 1e-9) {
        yaw = std::atan2(a.y - p0.y, a.x - p0.x);
        break;
      }
    }
    r.path.back().yaw = yaw;
    return r;
  }
  r.path.push_back({a.x + best_t * (b.x - a.x), a.y + best_t * (b.y - a.y),
      std::atan2(b.y - a.y, b.x - a.x)});
  return r;
}

}  // namespace ackermann_nav2_bringup
