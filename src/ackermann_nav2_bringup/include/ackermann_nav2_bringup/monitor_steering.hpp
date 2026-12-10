// The two mappings of the collision monitor's steering adapter (MonitorSteeringAdapter). No ROS
// dependencies: the node and the unit tests use the same functions.
//
// On the rover's command chain angular.z is a steering command, not a yaw rate: px4_bringup's
// RoverManual (rover_manual_mapping.hpp, map_cmd_vel) sets PX4's normalised steering
//   s = clamp(-angular.z / max_steering_rate, -1, 1),   mirrored (s = -s) while reversing with a
//                                                        bidirectional ESC,
// whatever the speed, and PX4 turns s (+1 = full right) into a wheel angle. Nav2's collision
// monitor reads angular.z as a yaw rate (its approach projection) and scales linear.x and
// angular.z by the same ratio when it slows the rover, so it took steering away in curves.
//
// The adapter therefore
//   - to the monitor: keeps linear.x and puts the yaw rate the rover really turns at into
//     angular.z (yawRateOf);
//   - from the monitor: keeps the monitor's linear.x and puts the newest steering command back
//     into angular.z, unchanged (steeringToDrive).
//
// Wheel angle (CCW positive, bicycle model) of a command u:
//   forward:               delta = steering_per_command * clamp(u, -max_command, max_command)
//   reversing, mirrored:   delta = -steering_per_command * clamp(u, ...)  (the drive's mirror)
// Yaw rate (rear axle reference, valid for v < 0 too): w = v * tan(delta) / wheel_base.
// Reversing with the mirror gives w = |v| * tan(k * u) / wheel_base: a positive command turns
// the rover to the left (CCW) in both directions, as the drive's mirror intends.
// Without the mirror (forward-only ESC) the drive does not move for v < 0 at all; Nav2 then never
// sends v < 0 (min_velocity 0), and the geometric value of the unmirrored wheel angle is given.
#ifndef ACKERMANN_NAV2_BRINGUP__MONITOR_STEERING_HPP_
#define ACKERMANN_NAV2_BRINGUP__MONITOR_STEERING_HPP_

#include <algorithm>
#include <cmath>

namespace ackermann_nav2_bringup
{

struct SteeringGeometry
{
  double wheel_base_m{0.174};          ///< FollowLane wheel_base_m
  double steering_per_command{0.36};   ///< wheel angle (rad) per unit of angular.z (FollowLane
                                       ///< steering_per_angular_command)
  double max_steering_command{1.0};    ///< |angular.z| at full lock = the drive's
                                       ///< max_steering_rate (px4_bringup, default 1.0)
  bool mirror_when_reversing{true};    ///< the drive's bidirectional_esc (reversible_drive)
};

/// Wheel angle (rad, CCW positive) the drive sets for the steering command u at speed v.
inline double wheelAngle(double v, double u, const SteeringGeometry & g)
{
  if (!std::isfinite(u) || !(g.max_steering_command > 0.0)) {
    return 0.0;   // the drive: non-finite turn rate or no steering scale = straight wheels
  }
  const double u_c = std::clamp(u, -g.max_steering_command, g.max_steering_command);
  double delta = g.steering_per_command * u_c;
  if (g.mirror_when_reversing && v < 0.0) {
    delta = -delta;
  }
  return delta;
}

/// Yaw rate (rad/s, CCW positive) the rover turns at for speed v and steering command u; 0 at
/// v = 0 and for a non-finite speed or a non-positive wheel base.
inline double yawRateOf(double v, double u, const SteeringGeometry & g)
{
  if (!std::isfinite(v) || v == 0.0 || !(g.wheel_base_m > 0.0)) {
    return 0.0;
  }
  return v * std::tan(wheelAngle(v, u, g)) / g.wheel_base_m;
}

/// The angular.z for the drive: the newest steering command, unchanged, when there is one that
/// is at most timeout_s old (wall time); otherwise (none, too old, non-finite) 0.
inline double steeringToDrive(bool have_command, double command, double age_s, double timeout_s)
{
  if (!have_command || !std::isfinite(command) || !(age_s <= timeout_s)) {
    return 0.0;
  }
  return command;
}

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__MONITOR_STEERING_HPP_
