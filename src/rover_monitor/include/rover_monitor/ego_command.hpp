#pragma once

// The ego view's command as the drive executes it. No ROS dependencies: the
// node and the unit test use the same function.
//
// On this rover /cmd_vel angular.z is a steering command, not a yaw rate:
// px4_bringup's RoverManual (rover_manual_mapping.hpp, map_cmd_vel) sets PX4's
// normalised steering s = clamp(-angular.z / max_steering_rate, -1, 1) whatever
// the speed, mirrored (s = -s) while reversing with a bidirectional ESC, and
// PX4 turns s into a wheel angle. The lane controller FollowLane sends that
// convention (angular_output "steering"). The Control Center draws the
// command's arc, turn rate, radius and wheel angle from a yaw rate, so the
// probe sends the yaw rate the drive makes of the command.
//
// The same mapping as the collision monitor's steering adapter
// (ackermann_nav2_bringup/monitor_steering.hpp, wheelAngle and yawRateOf):
//   wheel angle (CCW positive, bicycle model)
//     forward:             delta =  steering_per_command * clamp(u, -max, max)
//     reversing, mirrored: delta = -steering_per_command * clamp(u, -max, max)
//   yaw rate (rear axle = base_link):  w = v * tan(delta) / wheel_base
// A positive command turns the rover to the left in both directions while the
// drive mirrors; at v = 0 the rover does not turn (w = 0).

#include <algorithm>
#include <cmath>

namespace rover_monitor
{
namespace ego
{

struct CommandSteering
{
  /// true: angular.z is a steering command (RoverManual); false: a yaw rate, sent as it is.
  bool angular_is_steering{false};
  /// Wheel angle (rad) per unit of angular.z (FollowLane steering_per_angular_command).
  double steering_per_command{0.36};
  /// |angular.z| at full lock (RoverManual max_steering_rate).
  double max_steering_command{1.0};
  /// The drive mirrors the wheels while reversing (RoverManual bidirectional_esc).
  bool mirror_when_reversing{true};
};

/// Wheel angle (rad, CCW positive) the drive sets for the steering command u at speed v.
inline double commandWheelAngle(double v, double u, const CommandSteering & s)
{
  if (!std::isfinite(u) || !(s.max_steering_command > 0.0)) {
    return 0.0;  // the drive: non-finite command or no steering scale = straight wheels
  }
  double delta = s.steering_per_command *
    std::clamp(u, -s.max_steering_command, s.max_steering_command);
  if (s.mirror_when_reversing && v < 0.0) {
    delta = -delta;
  }
  return delta;
}

/// The yaw rate (rad/s, CCW positive) to send for a command (v = linear.x,
/// angular_z): angular_z itself when it is a yaw rate, otherwise the yaw rate
/// the drive makes of the steering command at the commanded speed; 0 at v = 0,
/// for a non-finite value and without a wheelbase.
inline double commandYawRate(
  double v, double angular_z, double wheel_base_m, const CommandSteering & s)
{
  if (!s.angular_is_steering) {
    return angular_z;
  }
  if (!std::isfinite(v) || v == 0.0 || !(wheel_base_m > 0.0)) {
    return 0.0;
  }
  return v * std::tan(commandWheelAngle(v, angular_z, s)) / wheel_base_m;
}

}  // namespace ego
}  // namespace rover_monitor
