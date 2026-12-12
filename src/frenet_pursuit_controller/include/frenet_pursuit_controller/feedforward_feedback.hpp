// Feed-forward plus feedback steering on the held trajectory (ROS-free), reference point = rear
// axle; the second steering law beside pure pursuit (FrenetPursuitParams::steering_law).
//
// The pose is predicted latency_s ahead with the measured speed and yaw rate, as pure pursuit
// does (PurePursuitParams::latency_s), and projected onto the reference line (station s_p).
//
// Feed-forward: the trajectory's own curvature (Trajectory::cartesian().kappa: the reference
// line's curvature with the lateral manoeuvre d(s)), not at a look-ahead point but where the
// command acts: the mean over a window of v x window_s centred v x lead_s beyond s_p. The lead is
// the part of the steering path the pose prediction does not cover (with a share of the control
// period: the hold); the window turns a curvature
// step of the lane (straight -> arc) into a ramp centred on the step, which the drive and the
// velocity smoother's angular limit can follow, and it averages the reference line's curvature
// ripple between the route's nodes (0.25 m apart). At standstill the window is a point.
//
// Feedback: lateral error e_y and heading error e_psi of the predicted pose against the
// trajectory at s_p (left / counter-clockwise positive), as a second-order response along the
// path: e_y'' + 2 zeta / l e_y' + e_y / l^2 = 0, i.e. k_y = 1 / l^2, k_psi = 2 zeta / l (pure
// pursuit with look-ahead L is about l = L / 1.41, zeta = 0.71). The response length l is
// scheduled with the speed like pure pursuit's look-ahead: clamp(v x length_time_s, length_min_m,
// length_max_m). Written as a heading to aim at,
//   psi_ref = clamp(-e_y / (2 zeta l), -max_approach_rad, max_approach_rad)
//   curvature = kappa_ff - k_psi (e_psi - psi_ref)
// which is the linear law for small errors; a large lateral error approaches the trajectory at
// no more than max_approach_rad (no saturation cycle). Limited to the turning radius.
#ifndef FRENET_PURSUIT_CONTROLLER__FEEDFORWARD_FEEDBACK_HPP_
#define FRENET_PURSUIT_CONTROLLER__FEEDFORWARD_FEEDBACK_HPP_

#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/pure_pursuit.hpp"
#include "frenet_pursuit_controller/reference_line.hpp"

namespace frenet_pursuit_controller
{

/// Which law turns the held trajectory into the curvature command.
enum class SteeringLaw
{
  kPurePursuit,            ///< pure_pursuit.hpp (default)
  kFeedforwardFeedback,    ///< this file
};

struct FeedforwardFeedbackParams
{
  /// Feed-forward station: lead_s + lead_periods x the control period of travel beyond the
  /// predicted station (the command is held for a period and resampled by the velocity smoother:
  /// on average it acts half a period plus half a smoother tick later).
  double lead_s{0.05};
  double lead_periods{1.0};
  /// Feed-forward window (s of travel), centred on that station; 0: the curvature at the station.
  double window_s{0.30};
  /// Response length l = clamp(v x length_time_s, length_min_m, length_max_m).
  double length_time_s{0.5};
  double length_min_m{0.25};
  double length_max_m{0.6};
  /// Damping of the error response.
  double damping{0.8};
  /// Largest heading (rad) the feedback aims at against the trajectory.
  double max_approach_rad{0.35};
  /// Step of the window's sampling.
  double sample_step_m{0.02};
  /// true: the feed-forward is the trajectory's curvature (the lane's with the lateral
  /// manoeuvre); false: the reference line's (the lane's) alone, the manoeuvre left to the
  /// feedback.
  bool feedforward_manoeuvre{true};
};

struct FeedforwardFeedbackResult
{
  double feedforward{0.0};      ///< kappa_ff
  double lateral_error{0.0};    ///< e_y at the predicted pose
  double heading_error{0.0};    ///< e_psi at the predicted pose
  double length{0.0};           ///< response length l
  double heading_ref{0.0};      ///< psi_ref
};

/// Mean curvature of the trajectory over [s_from, s_to] (the point value if s_to <= s_from);
/// with manoeuvre false the reference line's.
double meanTrajectoryCurvature(
  const ReferenceLine & ref, const Trajectory & traj, double s_from, double s_to,
  double step_m, bool manoeuvre = true);

/// Response length for the speed v.
double feedbackLength(const FeedforwardFeedbackParams & params, double v);

/// One step of the law. s_hint: the vehicle's s on the reference line now. The result carries
/// the predicted pose, its station, the curvature (limited by pursuit.max_curvature) and, as
/// target, the feed-forward window's centre on the trajectory (for the look-ahead marker);
/// lookahead holds the response length. detail (optional) gets the law's terms.
PursuitResult feedforwardFeedback(
  const ReferenceLine & ref, const Trajectory & traj, const Pose2 & pose,
  double v, double yaw_rate, double s_hint, const PurePursuitParams & pursuit,
  const FeedforwardFeedbackParams & params, double control_period_s = 0.0,
  FeedforwardFeedbackResult * detail = nullptr);

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__FEEDFORWARD_FEEDBACK_HPP_
