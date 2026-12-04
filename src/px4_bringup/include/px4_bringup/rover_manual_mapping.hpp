#pragma once

// cmd_vel -> normalised PX4 throttle and steering for RoverManual (open loop).
// Kept free of ROS and PX4 types so the mapping can be unit-tested.

#include <algorithm>
#include <cmath>

namespace px4_bringup
{

struct RoverManualMapping
{
  float max_speed{2.0f};           ///< m/s that maps to full throttle
  float max_steering_rate{1.0f};   ///< rad/s that maps to full steering lock
  bool bidirectional_esc{false};   ///< true: throttle [-1, 1], 0 = stop
  // The four below only apply with a bidirectional ESC; the defaults keep the
  // plain linear mapping.
  float min_throttle{0.0f};        ///< |throttle| the ESC needs to turn the motor
  float max_throttle_forward{1.0f};
  float max_throttle_reverse{1.0f};  ///< magnitude
  float speed_deadband{0.0f};      ///< |linear.x| below this is a stop [m/s]
};

struct ThrottleSteering
{
  float throttle;
  float steering;  ///< PX4 convention: -1 full left, +1 full right
};

/// Map a cmd_vel (linear.x in m/s, angular.z in rad/s, ROS CCW-positive) to
/// PX4 throttle and steering.
///
/// Bidirectional ESC: a command at or above speed_deadband never maps below
/// min_throttle (below it the ESC does not turn the motor at all), is capped per
/// direction, and anything smaller is an exact stop (0). Steering is the turn
/// rate scaled by max_steering_rate; when reversing it is mirrored, because an
/// Ackermann vehicle needs the opposite wheel angle to turn the same way
/// backwards.
///
/// Unidirectional ESC: throttle [0, 1] is remapped to [-1, 1] so that a stop
/// stays at -1 (PWM_MIN); negative speeds are a stop.
///
/// A non-finite speed is treated as a stop and a non-finite turn rate as
/// straight wheels.
inline ThrottleSteering map_cmd_vel(double linear_x, double angular_z, const RoverManualMapping & m)
{
  const float stop = m.bidirectional_esc ? 0.0f : -1.0f;
  ThrottleSteering out{stop, 0.0f};
  const float v = std::isfinite(linear_x) ? static_cast<float>(linear_x) : 0.0f;
  const float wz = std::isfinite(angular_z) ? static_cast<float>(angular_z) : 0.0f;

  if (m.max_speed > 0.0f) {
    const float magnitude = std::min(std::fabs(v) / m.max_speed, 1.0f);
    if (m.bidirectional_esc) {
      if (v != 0.0f && std::fabs(v) >= m.speed_deadband) {
        const float cap = v > 0.0f ? m.max_throttle_forward : m.max_throttle_reverse;
        const float t = std::min(std::max(magnitude, m.min_throttle), cap);
        out.throttle = v > 0.0f ? t : -t;
      }
    } else if (v > 0.0f) {
      out.throttle = magnitude * 2.0f - 1.0f;
    }
  }

  if (m.max_steering_rate > 0.0f) {
    // ROS CCW+ turn rate -> PX4 right+ steering.
    float s = std::clamp(-wz / m.max_steering_rate, -1.0f, 1.0f);
    if (m.bidirectional_esc && v < 0.0f) {
      s = -s;
    }
    out.steering = s;
  }
  return out;
}

}  // namespace px4_bringup
