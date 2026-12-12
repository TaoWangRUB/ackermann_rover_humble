#include "frenet_pursuit_controller/speed_profile.hpp"

#include <algorithm>
#include <cmath>

namespace frenet_pursuit_controller
{

void SpeedProfile::build(
  const ReferenceLine & ref, double s_start, double v_start, double v_target,
  double s_stop, const SpeedProfileParams & params)
{
  v_.clear();
  t_.clear();
  s_start_ = s_start;
  s_stop_ = s_stop;
  v_min_ = std::max(0.0, params.v_min);
  const double grid_end = std::min(s_stop, s_start + std::max(params.step_m, params.max_length_m));
  stops_on_grid_ = (grid_end >= s_stop - 1e-9);
  if (grid_end <= s_start + 1e-6) {
    // Already at (or past) the stop.
    step_ = std::max(1e-3, params.step_m);
    v_.push_back(0.0);
    t_.push_back(0.0);
    stops_on_grid_ = true;
    s_stop_ = std::min(s_stop, s_start);
    return;
  }
  const int n = std::max(1, static_cast<int>(std::ceil((grid_end - s_start) / params.step_m - 1e-9)));
  step_ = (grid_end - s_start) / n;
  const double vt = std::max(v_min_, std::min(v_target, params.v_max));

  std::vector<double> cap(static_cast<std::size_t>(n) + 1);
  for (int i = 0; i <= n; ++i) {
    const double s = s_start + i * step_;
    double k = 0.0;
    for (double ds : {-step_, 0.0, step_}) {
      k = std::max(k, std::fabs(ref.at(s + ds).kappa));
    }
    double c = vt;
    if (k > 1e-6 && params.lateral_accel_max > 0.0) {
      c = std::min(c, std::sqrt(params.lateral_accel_max / k));
    }
    cap[static_cast<std::size_t>(i)] = std::max(c, v_min_);
  }

  // Backward pass: brake into the stop (approach at v_min, 0 at the stop).
  std::vector<double> back(cap);
  if (stops_on_grid_) {
    back.back() = std::min(back.back(), v_min_);
    // The approach: v_min over the last stop_approach_m before the stop.
    for (int i = n - 1; i >= 0; --i) {
      if (s_stop - (s_start + i * step_) > params.stop_approach_m + 1e-9) {
        break;
      }
      back[static_cast<std::size_t>(i)] = std::min(back[static_cast<std::size_t>(i)], v_min_);
    }
  }
  const double dec = std::max(1e-3, params.decel_max);
  for (int i = n - 1; i >= 0; --i) {
    const auto k = static_cast<std::size_t>(i);
    back[k] = std::min(back[k], std::sqrt(back[k + 1] * back[k + 1] + 2.0 * dec * step_));
  }

  // Forward pass from the start speed (at least v_min: the drive cannot crawl).
  const double acc = std::max(1e-3, params.accel_max);
  v_.resize(static_cast<std::size_t>(n) + 1);
  v_[0] = std::min(std::max(v_start, v_min_), back[0]);
  for (int i = 1; i <= n; ++i) {
    const auto k = static_cast<std::size_t>(i);
    v_[k] = std::min(back[k], std::sqrt(v_[k - 1] * v_[k - 1] + 2.0 * acc * step_));
    v_[k] = std::max(v_[k], v_min_);
  }
  computeTimes();
}

void SpeedProfile::capFromStart(double v_cap, double decel_max)
{
  if (v_.empty()) {
    return;
  }
  const double v0 = v_.front();
  const double cap = std::max(v_cap, v_min_);
  const double dec = std::max(1e-3, decel_max);
  for (std::size_t k = 1; k < v_.size(); ++k) {
    const double x = step_ * static_cast<double>(k);
    const double braking = std::sqrt(std::max(0.0, v0 * v0 - 2.0 * dec * x));
    v_[k] = std::min(v_[k], std::max(cap, braking));
  }
  computeTimes();
}

void SpeedProfile::computeTimes()
{
  t_.resize(v_.size());
  t_[0] = 0.0;
  for (std::size_t k = 1; k < v_.size(); ++k) {
    const double vm = 0.5 * (v_[k - 1] + v_[k]);
    t_[k] = t_[k - 1] + step_ / std::max(1e-3, vm);
  }
}

double SpeedProfile::speedAt(double s) const
{
  if (v_.empty() || s >= s_stop_ - 1e-9) {
    return 0.0;
  }
  if (s <= s_start_) {
    return v_.front();
  }
  const double f = (s - s_start_) / step_;
  const auto i = static_cast<std::size_t>(f);
  if (i + 1 >= v_.size()) {
    return std::max(v_.back(), v_min_);
  }
  // v^2 is linear in s at constant acceleration: interpolate v^2.
  const double t = f - static_cast<double>(i);
  const double v2 = v_[i] * v_[i] + t * (v_[i + 1] * v_[i + 1] - v_[i] * v_[i]);
  return std::sqrt(std::max(0.0, v2));
}

double SpeedProfile::timeAt(double s) const
{
  if (v_.empty() || s <= s_start_) {
    return 0.0;
  }
  const double f = (s - s_start_) / step_;
  const auto i = static_cast<std::size_t>(f);
  if (i + 1 >= v_.size()) {
    const double v_last = std::max(1e-3, v_.back());
    return t_.back() + (s - sEnd()) / v_last;
  }
  const double t = f - static_cast<double>(i);
  return t_[i] + t * (t_[i + 1] - t_[i]);
}

double SpeedProfile::sAtTime(double t) const
{
  if (v_.empty() || t <= 0.0) {
    return s_start_;
  }
  if (t >= t_.back()) {
    if (stops_on_grid_) {
      return s_stop_;
    }
    return sEnd() + (t - t_.back()) * v_.back();
  }
  const auto it = std::upper_bound(t_.begin(), t_.end(), t);
  const auto i = static_cast<std::size_t>(std::distance(t_.begin(), it)) - 1;
  const double span = t_[i + 1] - t_[i];
  const double frac = span > 0.0 ? (t - t_[i]) / span : 0.0;
  return s_start_ + (static_cast<double>(i) + frac) * step_;
}

}  // namespace frenet_pursuit_controller
