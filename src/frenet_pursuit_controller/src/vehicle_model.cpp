#include "frenet_pursuit_controller/vehicle_model.hpp"

#include <algorithm>
#include <cmath>

namespace frenet_pursuit_controller
{

void VehicleModel::reset(const Pose2 & pose, double v, double steer)
{
  pose_ = pose;
  v_ = v;
  steer_ = steer;
  v_target_ = v;
  steer_target_ = steer;
  yaw_rate_target_ = 0.0;
  last_steer_cmd_ = steer;
  t_ = 0.0;
  speed_queue_.clear();
  steer_queue_.clear();
}

void VehicleModel::command(double t, double v, double yaw_rate)
{
  double steer = last_steer_cmd_;
  if (params_.yaw_rate_closed) {
    speed_queue_.push_back({t + params_.speed_delay_s, v, 0.0});
    steer_queue_.push_back({t + params_.steer_delay_s, 0.0, yaw_rate});
    return;
  }
  if (params_.steer_per_yaw_rate > 0.0) {
    const double gain = (yaw_rate < 0.0 && params_.steer_per_yaw_rate_right > 0.0) ?
      params_.steer_per_yaw_rate_right : params_.steer_per_yaw_rate;
    steer = gain * yaw_rate;
  } else if (std::fabs(v) > 1e-3) {
    steer = std::atan(params_.wheel_base_m * yaw_rate / v);
  }
  steer = std::clamp(steer, -params_.max_steer_rad, params_.max_steer_rad);
  last_steer_cmd_ = steer;
  speed_queue_.push_back({t + params_.speed_delay_s, v, 0.0});
  steer_queue_.push_back({t + params_.steer_delay_s, 0.0, steer});
}

void VehicleModel::displace(double dx, double dy)
{
  pose_.x += dx;
  pose_.y += dy;
}

double VehicleModel::yawRate() const
{
  return v_ * std::tan(steer_) / params_.wheel_base_m;
}

void VehicleModel::advanceTo(double t)
{
  const double h = std::max(1e-5, params_.integration_step_s);
  while (t_ < t - 1e-12) {
    const double dt = std::min(h, t - t_);
    // Delayed commands take effect.
    while (!speed_queue_.empty() && speed_queue_.front().t <= t_ + 1e-12) {
      v_target_ = speed_queue_.front().v;
      speed_queue_.pop_front();
    }
    while (!steer_queue_.empty() && steer_queue_.front().t <= t_ + 1e-12) {
      if (params_.yaw_rate_closed) {
        yaw_rate_target_ = steer_queue_.front().steer;
      } else {
        steer_target_ = steer_queue_.front().steer;
      }
      steer_queue_.pop_front();
    }
    if (params_.yaw_rate_closed && v_ > 0.05) {
      steer_target_ = std::clamp(
          std::atan(params_.wheel_base_m * params_.yaw_rate_gain * yaw_rate_target_ / v_),
          -params_.max_steer_rad, params_.max_steer_rad);
    }
    // First-order lags (exact for a constant target over the step).
    const double speed_lag = (v_target_ <= 0.0 && params_.speed_lag_at_zero_s > 0.0) ?
      params_.speed_lag_at_zero_s : params_.speed_lag_s;
    const double av = speed_lag > 0.0 ? 1.0 - std::exp(-dt / speed_lag) : 1.0;
    const double as = params_.steer_lag_s > 0.0 ? 1.0 - std::exp(-dt / params_.steer_lag_s) : 1.0;
    const double v0 = v_;
    const double st0 = steer_;
    v_ = std::max(0.0, v_ + av * (v_target_ - v_));
    double dsteer = as * (steer_target_ - steer_);
    if (params_.max_steer_rate_radps > 0.0) {
      const double lim = params_.max_steer_rate_radps * dt;
      dsteer = std::clamp(dsteer, -lim, lim);
    }
    steer_ = steer_ + dsteer;
    // Kinematic bicycle at the rear axle (midpoint rule).
    const double vm = 0.5 * (v0 + v_);
    const double stm = 0.5 * (st0 + steer_);
    const double w = vm * std::tan(stm) / params_.wheel_base_m;
    const double yaw_mid = pose_.yaw + 0.5 * w * dt;
    pose_.x += vm * std::cos(yaw_mid) * dt;
    pose_.y += vm * std::sin(yaw_mid) * dt;
    pose_.yaw = normalizeAngle(pose_.yaw + w * dt);
    t_ += dt;
  }
}

}  // namespace frenet_pursuit_controller
