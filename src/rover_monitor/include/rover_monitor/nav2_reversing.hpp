#pragma once

// NAV2_REVERSING warning: Nav2 is commanding a reverse drive. With a
// reversible ESC the rover may reverse where the path needs it, but forward is
// preferred, so the operator gets a warning, not a stop. Plain C++ so the rule
// can be unit-tested without a ROS graph.

#include <cmath>
#include <optional>

namespace rover_monitor
{

class ReverseWatch
{
public:
  /// threshold_mps: a command counts as reverse at or below -threshold_mps
  /// (RoverManual stops below its 0.05 m/s dead band, so smaller ones never
  /// drive). hold_s: the warning stays this long after the last reverse
  /// command, so a short BackUp is still seen at the 2 Hz health rate.
  ReverseWatch(double threshold_mps, double hold_s)
  : threshold_mps_(std::fabs(threshold_mps)), hold_s_(hold_s) {}

  /// A Nav2 velocity command: linear.x [m/s] at now_s [s, steady clock].
  void on_command(double linear_x, double now_s)
  {
    if (std::isfinite(linear_x) && linear_x < 0.0 && linear_x <= -threshold_mps_) {
      last_reverse_s_ = now_s;
    }
  }

  bool active(double now_s) const
  {
    if (!last_reverse_s_) {
      return false;
    }
    const double age = now_s - *last_reverse_s_;
    return age >= 0.0 && age <= hold_s_;
  }

private:
  double threshold_mps_;
  double hold_s_;
  std::optional<double> last_reverse_s_;
};

}  // namespace rover_monitor
