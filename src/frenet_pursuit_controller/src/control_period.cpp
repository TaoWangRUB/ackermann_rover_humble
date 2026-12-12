#include "frenet_pursuit_controller/control_period.hpp"

#include <algorithm>
#include <cmath>

namespace frenet_pursuit_controller
{

ControlPeriodEstimator::ControlPeriodEstimator(
  double nominal_s, std::size_t window, double max_interval_s, int max_standing)
: window_(std::max<std::size_t>(2, window)),
  max_interval_s_(max_interval_s > 0.0 ? max_interval_s : 1.0),
  max_standing_(std::max(0, max_standing)),
  period_s_(nominal_s > 0.0 ? nominal_s : 0.1)
{
}

bool ControlPeriodEstimator::update(double t_s)
{
  if (!std::isfinite(t_s)) {
    return false;
  }
  bool moved = true;
  if (!times_.empty()) {
    const double dt = t_s - times_.back();
    if (dt < 0.0 || dt > max_interval_s_) {
      // Clock reset or a pause: the interval says nothing about the loop.
      times_.clear();
      standing_ = 0;
    } else if (dt == 0.0) {
      // A coarse clock gives a zero interval now and then; more than max_standing in a row: the
      // clock stands (a paused simulation), so start again from here once it moves.
      if (++standing_ > max_standing_) {
        times_.assign(1, t_s);
        return false;
      }
      moved = false;
    } else {
      standing_ = 0;
    }
  }
  times_.push_back(t_s);
  while (times_.size() > window_ + 1) {
    times_.pop_front();
  }
  const double span = times_.back() - times_.front();
  if (!moved || times_.size() < 2 || span <= 0.0) {
    return false;
  }
  const double p = span / static_cast<double>(times_.size() - 1);
  const bool changed = std::fabs(p - period_s_) > 1e-12;
  period_s_ = p;
  return changed;
}

}  // namespace frenet_pursuit_controller
