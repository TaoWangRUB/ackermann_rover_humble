#include "frenet_pursuit_controller/feedforward_feedback.hpp"

#include <algorithm>
#include <cmath>

namespace frenet_pursuit_controller
{

double meanTrajectoryCurvature(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  double step_m, bool manoeuvre)
{
  const auto kappa = [&](double s) {
      return manoeuvre ? traj.cartesian(ref, s).kappa : ref.at(s).kappa;
    };
  if (s_to <= s_from) {
    return kappa(s_from);
  }
  // Trapezoidal mean on n equal intervals.
  const double step = std::max(0.005, step_m);
  const int n = std::max(1, static_cast<int>(std::ceil((s_to - s_from) / step)));
  double sum = 0.0;
  for (int i = 0; i <= n; ++i) {
    const double s = s_from + (s_to - s_from) * static_cast<double>(i) / n;
    const double w = (i == 0 || i == n) ? 0.5 : 1.0;
    sum += w * kappa(s);
  }
  return sum / n;
}

double feedbackLength(const FeedforwardFeedbackParams & params, double v)
{
  const double lo = std::max(1e-3, params.length_min_m);
  return std::clamp(std::fabs(v) * params.length_time_s, lo, std::max(lo, params.length_max_m));
}

PursuitResult feedforwardFeedback(
  const ReferenceLine & ref, const Trajectory & traj, const Pose2 & pose,
  double v, double yaw_rate, double s_hint, const PurePursuitParams & pursuit,
  const FeedforwardFeedbackParams & params, double control_period_s,
  FeedforwardFeedbackResult * detail)
{
  PursuitResult out;
  const double v_fwd = std::max(0.0, v);
  out.predicted = predictPose(pose, v_fwd, yaw_rate, pursuit.latency_s);
  const double travel = v_fwd * std::max(0.0, pursuit.latency_s);
  const auto proj = ref.project(out.predicted.x, out.predicted.y,
      s_hint - 0.3, s_hint + travel + 0.5);
  out.s_predicted = proj.s;

  // Feed-forward: the trajectory's mean curvature over the window where the command acts.
  const double lead = std::max(0.0, params.lead_s) +
    std::max(0.0, params.lead_periods) * std::max(0.0, control_period_s);
  const double s_centre = proj.s + v_fwd * lead;
  const double half = 0.5 * v_fwd * std::max(0.0, params.window_s);
  FeedforwardFeedbackResult d;
  d.feedforward = meanTrajectoryCurvature(ref, traj, s_centre - half, s_centre + half,
      params.sample_step_m, params.feedforward_manoeuvre);

  // Feedback on the errors of the predicted pose against the trajectory at its station.
  const CartesianState c = traj.cartesian(ref, proj.s);
  d.lateral_error = proj.d - traj.d(proj.s);
  d.heading_error = normalizeAngle(out.predicted.yaw - c.theta);
  d.length = feedbackLength(params, v_fwd);
  const double zeta = std::max(0.05, params.damping);
  const double k_psi = 2.0 * zeta / d.length;
  const double psi_max = std::max(0.0, params.max_approach_rad);
  d.heading_ref = std::clamp(-d.lateral_error / (2.0 * zeta * d.length), -psi_max, psi_max);
  out.raw_curvature = d.feedforward - k_psi * normalizeAngle(d.heading_error - d.heading_ref);
  out.curvature = std::clamp(out.raw_curvature, -pursuit.max_curvature, pursuit.max_curvature);
  out.lookahead = d.length;
  out.target = ref.toCartesian(s_centre, traj.d(s_centre));
  out.feedforward = d.feedforward;
  if (detail) {
    *detail = d;
  }
  return out;
}

}  // namespace frenet_pursuit_controller
