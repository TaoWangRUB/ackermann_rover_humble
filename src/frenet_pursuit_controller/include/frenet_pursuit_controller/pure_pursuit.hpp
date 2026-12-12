// Pure pursuit on the held trajectory (ROS-free), reference point = rear axle
// (Coulter, CMU-RI-TR-92-01). The pose is first predicted latency_s ahead with
// the current speed and yaw rate (the command acts that much later); the
// target point lies on the trajectory at the look-ahead distance
// L = clamp(v * lookahead_time_s, lookahead_min_m, lookahead_max_m) from the
// predicted pose; curvature = 2 y / L^2 in the predicted vehicle frame, limited
// to the turning radius. Past the path end the reference line continues along
// its last heading, so the end does not pull the target point around.
#ifndef FRENET_PURSUIT_CONTROLLER__PURE_PURSUIT_HPP_
#define FRENET_PURSUIT_CONTROLLER__PURE_PURSUIT_HPP_

#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/reference_line.hpp"

namespace frenet_pursuit_controller
{

struct PurePursuitParams
{
  double lookahead_time_s{0.6};
  double lookahead_min_m{0.25};
  double lookahead_max_m{0.6};
  /// Time from the measured pose to the command taking effect (delay + lag of
  /// the drive): the pose is predicted this far ahead for the target point.
  double latency_s{0.25};
  /// The same for the speed (where the speed is looked up and the stop is
  /// decided); negative: latency_s. The drive's speed and steering may respond
  /// differently; after a zero command a first-order speed lag tau after a
  /// delay t_d still rolls v (t_d + tau).
  double speed_latency_s{-1.0};
  double max_curvature{1.0 / 0.45};
  /// Step of the target point search along the trajectory.
  double search_step_m{0.02};
  /// The speed command holds over this many control periods: it is the profile's lowest
  /// speed from the predicted station (speed_latency_s) to the station that much travel
  /// later, so a speed limit ahead holds until the next command (0: the speed at the
  /// predicted station). The stop itself keeps its half-cycle rule.
  double speed_hold_periods{0.0};
  /// The drive's run-on after a zero speed command, as a time: the stop is commanded when the
  /// predicted station (speed_latency_s) is within half a cycle's travel plus v x stop_run_on_s
  /// of the stop (v the measured speed, at most the profile's v_min: every stop is approached at
  /// v_min), so a drive that coasts out after a zero command (PX4's speed loop is off at a zero
  /// setpoint; the motor brakes with its own time constant) stands at the stop. 0: half a cycle's
  /// travel only.
  double stop_run_on_s{0.0};
};

struct PursuitResult
{
  Pose2 predicted;          ///< pose predicted latency_s ahead
  double s_predicted{0.0};  ///< its s on the reference line
  double lookahead{0.0};    ///< distance to the target point
  Point2 target;
  double curvature{0.0};       ///< limited
  double raw_curvature{0.0};   ///< before the limit
  /// The feed-forward law only (feedforward_feedback.hpp): its feed-forward curvature.
  double feedforward{0.0};
};

/// Pose after time dt on a circular arc with speed v and yaw rate w.
Pose2 predictPose(const Pose2 & pose, double v, double w, double dt);

/// Look-ahead distance for the speed v.
double lookaheadDistance(const PurePursuitParams & params, double v);

/// Pure pursuit step. s_hint: the vehicle's s on the reference line now.
PursuitResult purePursuit(
  const ReferenceLine & ref, const Trajectory & traj, const Pose2 & pose,
  double v, double yaw_rate, double s_hint, const PurePursuitParams & params);

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__PURE_PURSUIT_HPP_
