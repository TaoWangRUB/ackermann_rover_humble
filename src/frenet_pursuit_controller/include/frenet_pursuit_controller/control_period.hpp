// The control period as it really is, measured from the times of the controller's calls (ROS-free).
//
// Nav2's controller server (Jazzy, nav2_controller 1.3.11) paces its loop with rclcpp::WallRate:
// controller_frequency cycles per second of wall time. The vehicle moves in the time of the node
// clock, which in a simulation is sim time. With the loop on wall time one cycle lasts
// 1 / frequency times the real-time factor in sim time: shorter than 1 / frequency when the
// simulation runs slower than real time (0.025 s at 10 Hz and a real-time factor of 0.25), and
// longer when the loop overruns. A loop paced on sim time gives 1 / frequency. The interval between
// calls on the node clock is right in both cases, so that is what is measured.
//
// Estimate: the mean of the last `window` intervals (time span / number of intervals), so a
// sim clock that advances in coarse steps (some intervals 0, the next one longer) averages out.
// The estimate is taken only at calls where the clock moved. An interval longer than
// max_interval_s (a pause between goals, a stalled simulation), a clock that runs backwards (a
// reset simulation) or one that stands for more than max_standing calls in a row (a paused
// simulation) starts a new window; until the new window holds an interval, the last estimate
// stays.
#ifndef FRENET_PURSUIT_CONTROLLER__CONTROL_PERIOD_HPP_
#define FRENET_PURSUIT_CONTROLLER__CONTROL_PERIOD_HPP_

#include <cstddef>
#include <deque>

namespace frenet_pursuit_controller
{

class ControlPeriodEstimator
{
public:
  /// nominal_s: the estimate before anything is measured (1 / controller_frequency).
  explicit ControlPeriodEstimator(
    double nominal_s = 0.1, std::size_t window = 10, double max_interval_s = 1.0,
    int max_standing = 2);

  /// A call at time t_s (node clock, seconds). Returns true when the estimate changed.
  bool update(double t_s);

  /// The current estimate (s).
  double period() const {return period_s_;}
  /// Intervals in the current window.
  std::size_t intervals() const {return times_.empty() ? 0 : times_.size() - 1;}

private:
  std::deque<double> times_;
  std::size_t window_;
  double max_interval_s_;
  int max_standing_;
  int standing_{0};
  double period_s_;
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__CONTROL_PERIOD_HPP_
