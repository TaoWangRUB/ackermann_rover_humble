#include "frenet_pursuit_controller/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>

namespace frenet_pursuit_controller
{

Pose2 predictPose(const Pose2 & pose, double v, double w, double dt)
{
  Pose2 out = pose;
  if (dt <= 0.0) {
    return out;
  }
  const double dyaw = w * dt;
  if (std::fabs(dyaw) < 1e-6) {
    out.x += v * dt * std::cos(pose.yaw + 0.5 * dyaw);
    out.y += v * dt * std::sin(pose.yaw + 0.5 * dyaw);
  } else {
    const double r = v / w;
    out.x += r * (std::sin(pose.yaw + dyaw) - std::sin(pose.yaw));
    out.y -= r * (std::cos(pose.yaw + dyaw) - std::cos(pose.yaw));
  }
  out.yaw = normalizeAngle(pose.yaw + dyaw);
  return out;
}

double lookaheadDistance(const PurePursuitParams & params, double v)
{
  return std::clamp(std::fabs(v) * params.lookahead_time_s, params.lookahead_min_m,
    std::max(params.lookahead_min_m, params.lookahead_max_m));
}

PursuitResult purePursuit(
  const ReferenceLine & ref, const Trajectory & traj, const Pose2 & pose,
  double v, double yaw_rate, double s_hint, const PurePursuitParams & params)
{
  PursuitResult out;
  const double v_fwd = std::max(0.0, v);
  out.predicted = predictPose(pose, v_fwd, yaw_rate, params.latency_s);
  const double travel = v_fwd * std::max(0.0, params.latency_s);
  const auto proj = ref.project(out.predicted.x, out.predicted.y,
      s_hint - 0.3, s_hint + travel + 0.5);
  out.s_predicted = proj.s;

  const double L = lookaheadDistance(params, v_fwd);
  const double step = std::max(0.005, params.search_step_m);
  const Pose2 & p = out.predicted;
  // First trajectory point at distance >= L from the predicted pose, then the
  // exact crossing on the segment before it.
  Point2 prev = ref.toCartesian(proj.s, traj.d(proj.s));
  double prev_dist = std::hypot(prev.x - p.x, prev.y - p.y);
  Point2 target = prev;
  const int max_steps = static_cast<int>(std::ceil((L + 1.0) / step));
  for (int i = 1; i <= max_steps; ++i) {
    const double s = proj.s + i * step;
    const Point2 cur = ref.toCartesian(s, traj.d(s));
    const double dist = std::hypot(cur.x - p.x, cur.y - p.y);
    target = cur;
    if (dist >= L) {
      if (prev_dist < L) {
        // Solve |prev + t (cur - prev) - p| = L for t in [0, 1].
        const double ax = prev.x - p.x;
        const double ay = prev.y - p.y;
        const double bx = cur.x - prev.x;
        const double by = cur.y - prev.y;
        const double qa = bx * bx + by * by;
        const double qb = 2.0 * (ax * bx + ay * by);
        const double qc = ax * ax + ay * ay - L * L;
        const double disc = std::max(0.0, qb * qb - 4.0 * qa * qc);
        const double t = qa > 0.0 ? std::clamp((-qb + std::sqrt(disc)) / (2.0 * qa), 0.0, 1.0) : 1.0;
        target = {prev.x + t * bx, prev.y + t * by};
      }
      break;
    }
    prev = cur;
    prev_dist = dist;
  }
  out.target = target;
  const double c = std::cos(p.yaw);
  const double sn = std::sin(p.yaw);
  const double dx = c * (target.x - p.x) + sn * (target.y - p.y);
  const double dy = -sn * (target.x - p.x) + c * (target.y - p.y);
  const double l2 = dx * dx + dy * dy;
  out.lookahead = std::sqrt(l2);
  out.raw_curvature = l2 > 1e-9 ? 2.0 * dy / l2 : 0.0;
  if (dx < 0.0) {
    // Target behind the predicted pose (should not happen on a forward path): turn fully toward it.
    out.raw_curvature = (dy >= 0.0 ? 1.0 : -1.0) * params.max_curvature;
  }
  out.curvature = std::clamp(out.raw_curvature, -params.max_curvature, params.max_curvature);
  return out;
}

}  // namespace frenet_pursuit_controller
