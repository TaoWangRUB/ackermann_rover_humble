#pragma once

// Odometry drift for the simulation (test setting, off by default): the
// simulated T265 odometry is the rover's exact pose, a real VIO drifts. With
// a scale s and a heading drift k (rad per metre driven), each step of the
// exact pose, taken in the rover's frame, is driven again with its length
// times s and its heading change plus k times its length:
//
//   step     = prev_exact^-1 * exact            (dx, dy, dyaw in the rover frame)
//   length   = hypot(dx, dy)
//   drifted  = prev_drifted * (s dx, s dy, dyaw + k length)
//
// So the odometry is too long by s along the path and turns k per metre
// more than the rover does, where the rover is; the error grows with the
// distance driven, not with time, as a VIO's does. Planar only: z, roll and
// pitch of the input are left as they are by the caller. The twist goes the
// same way: v' = s v (rover frame), w' = w + k |v|.

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace realsense_camera_bringup
{

struct Planar
{
  double x;
  double y;
  double yaw;
};

class OdomDrift
{
public:
  OdomDrift() = default;
  OdomDrift(double scale, double yaw_rad_per_m) : scale_(scale), k_(yaw_rad_per_m) {}

  /// "scale,yaw_deg_per_m", e.g. "1.02,0.3"; empty = off. Throws on bad input.
  static OdomDrift parse(const std::string & text)
  {
    if (text.empty()) {
      return OdomDrift{};
    }
    const auto comma = text.find(',');
    if (comma == std::string::npos) {
      throw std::invalid_argument("sim_odom_drift: expected 'scale,yaw_deg_per_m', got '" + text + "'");
    }
    std::size_t n1 = 0, n2 = 0;
    const std::string a = text.substr(0, comma), b = text.substr(comma + 1);
    double scale = 0.0, deg = 0.0;
    try {
      scale = std::stod(a, &n1);
      deg = std::stod(b, &n2);
    } catch (const std::exception &) {
      throw std::invalid_argument("sim_odom_drift: expected 'scale,yaw_deg_per_m', got '" + text + "'");
    }
    if (n1 != a.size() || n2 != b.size() || !std::isfinite(scale) || !std::isfinite(deg) || scale <= 0.0) {
      throw std::invalid_argument("sim_odom_drift: expected 'scale,yaw_deg_per_m' with scale > 0, got '" +
              text + "'");
    }
    return OdomDrift{scale, deg * M_PI / 180.0};
  }

  bool active() const {return scale_ != 1.0 || k_ != 0.0;}
  double scale() const {return scale_;}
  double yaw_rad_per_m() const {return k_;}
  double distance_m() const {return distance_;}

  /// The drifted pose for the next exact pose (the first is passed through).
  Planar apply(const Planar & exact)
  {
    if (!prev_exact_) {
      prev_exact_ = exact;
      drifted_ = exact;
      return drifted_;
    }
    const Planar & p = *prev_exact_;
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    const double ex = exact.x - p.x, ey = exact.y - p.y;
    const double dx = c * ex + s * ey, dy = -s * ex + c * ey;
    const double dyaw = std::remainder(exact.yaw - p.yaw, 2.0 * M_PI);
    const double length = std::hypot(dx, dy);
    distance_ += length;
    const double cd = std::cos(drifted_.yaw), sd = std::sin(drifted_.yaw);
    drifted_.x += scale_ * (cd * dx - sd * dy);
    drifted_.y += scale_ * (sd * dx + cd * dy);
    drifted_.yaw = std::remainder(drifted_.yaw + dyaw + k_ * length, 2.0 * M_PI);
    prev_exact_ = exact;
    return drifted_;
  }

  /// Rover-frame twist: v' = s v, w' = w + k |v|.
  void apply_twist(double & vx, double & vy, double & wz) const
  {
    const double speed = std::hypot(vx, vy);
    vx *= scale_;
    vy *= scale_;
    wz += k_ * speed;
  }

private:
  double scale_{1.0};
  double k_{0.0};
  double distance_{0.0};
  std::optional<Planar> prev_exact_;
  Planar drifted_{0.0, 0.0, 0.0};
};

}  // namespace realsense_camera_bringup
