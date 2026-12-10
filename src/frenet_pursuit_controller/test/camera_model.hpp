// A camera model for the closed-loop tests of lane borrowing: the costmap the controller reads
// holds only what the depth camera has seen, and the same scans answer the view rule (D15).
//
// The simulator's sensor chain (2026-12-10): the depth camera 0.198 m ahead of base_link (30 Hz,
// near clip 0.3 m), depthimage_to_laserscan to /scan (-39.9 .. +40.0 degrees, 640 rays), the
// local costmap's ObstacleLayer marking hits up to obstacle_max_range 2.5 m and updating at 5 Hz
// of wall time (every second cycle of the 10 Hz controller loop). Model: a scan every
// scan_period_s of plant time from the true pose (rays cast against the boxes present, the
// nearest box on a ray hides those behind it); a ray that hits nothing is +inf, a hit nearer than
// the near clip gives no depth (NaN), as the camera returns none there; the costmap update
// (called by the harness) marks the cell of every hit of the newest scan within mark_range_m of
// the sensor. Marks stay once made (the boxes do not move; nothing clears them). The view check
// is the plugin's: the costmap circle at the pose, taken into the newest scan's sensor frame,
// against that scan (scan_view.hpp), not older than max_age_s.
#ifndef FRENET_PURSUIT_CONTROLLER__TEST__CAMERA_MODEL_HPP_
#define FRENET_PURSUIT_CONTROLLER__TEST__CAMERA_MODEL_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "frenet_pursuit_controller/scan_view.hpp"
#include "obstacles.hpp"

namespace camera
{

using frenet_pursuit_controller::Pose2;
using frenet_pursuit_controller::ScanRays;

struct CameraParams
{
  double ahead_m{0.198};
  double angle_min_rad{-39.9 * M_PI / 180.0};
  double angle_max_rad{40.0 * M_PI / 180.0};
  int rays{640};
  double near_m{0.3};
  double mark_range_m{2.5};
  double scan_period_s{1.0 / 30.0};
  /// The view check (the plugin's parameters).
  double view_max_range_m{2.5};
  double view_max_age_s{0.5};
  double footprint_radius_m{obstacles::kRobotRadius};
  /// A variant of the view check (not the plugin's): a pose also counts as in view when it was in
  /// view of one of the scans of the last view_memory_s (one kept every 0.2 s), what a costmap
  /// that keeps seen free space would know. 0: the newest scan only (the rule as built).
  double view_memory_s{0.0};
};

/// Distance along the ray (ox, oy) + t (dx, dy), t >= 0, to the rectangle, or +inf.
inline double rayToRect(double ox, double oy, double dx, double dy, const obstacles::Rect & r)
{
  // Into the rectangle's frame.
  const double c = std::cos(r.yaw);
  const double s = std::sin(r.yaw);
  const double px = c * (ox - r.cx) + s * (oy - r.cy);
  const double py = -s * (ox - r.cx) + c * (oy - r.cy);
  const double ux = c * dx + s * dy;
  const double uy = -s * dx + c * dy;
  double t0 = 0.0;
  double t1 = std::numeric_limits<double>::infinity();
  const double p[2] = {px, py};
  const double u[2] = {ux, uy};
  const double h[2] = {r.hl, r.hw};
  for (int k = 0; k < 2; ++k) {
    if (std::fabs(u[k]) < 1e-12) {
      if (p[k] < -h[k] || p[k] > h[k]) {
        return std::numeric_limits<double>::infinity();
      }
      continue;
    }
    double a = (-h[k] - p[k]) / u[k];
    double b = (h[k] - p[k]) / u[k];
    if (a > b) {
      std::swap(a, b);
    }
    t0 = std::max(t0, a);
    t1 = std::min(t1, b);
    if (t0 > t1) {
      return std::numeric_limits<double>::infinity();
    }
  }
  return t0;
}

class CameraModel
{
public:
  explicit CameraModel(const CameraParams & p = CameraParams())
  : p_(p), seen_(-6.0, -6.0, 18.0, 6.0) {}

  const CameraParams & params() const {return p_;}

  /// A new scan is due at plant time t.
  bool due(double t) const {return t >= next_scan_ - 1e-9;}

  /// Takes a scan from the true pose of base_link at time t against the boxes present.
  void scan(double t, const Pose2 & base, const std::vector<obstacles::Rect> & boxes)
  {
    if (have_scan_) {
      scan_t_prev_ = scan_t_;
      sensor_prev_ = sensor_;
    }
    sensor_ = {base.x + p_.ahead_m * std::cos(base.yaw), base.y + p_.ahead_m * std::sin(base.yaw),
      base.yaw};
    scan_t_ = t;
    // The next scan one period after the one due now (the first: one period after t).
    next_scan_ = next_scan_ < t - p_.scan_period_s ? t + p_.scan_period_s :
      next_scan_ + p_.scan_period_s;
    if (next_scan_ <= t + 1e-9) {
      next_scan_ = t + p_.scan_period_s;
    }
    if (p_.view_memory_s > 0.0 && have_scan_ && t - kept_t_ >= 0.2 - 1e-9) {
      kept_.push_back({scan_t_prev_, sensor_prev_, rays_});
      kept_t_ = t;
      while (!kept_.empty() && t - kept_.front().t > p_.view_memory_s) {
        kept_.erase(kept_.begin());
      }
    }
    rays_.angle_min = p_.angle_min_rad;
    rays_.angle_increment = (p_.angle_max_rad - p_.angle_min_rad) / (p_.rays - 1);
    rays_.ranges.assign(static_cast<std::size_t>(p_.rays), 0.0f);
    hits_.clear();
    for (int i = 0; i < p_.rays; ++i) {
      const double a = sensor_.yaw + rays_.angle_min + i * rays_.angle_increment;
      const double dx = std::cos(a);
      const double dy = std::sin(a);
      double best = std::numeric_limits<double>::infinity();
      for (const auto & b : boxes) {
        best = std::min(best, rayToRect(sensor_.x, sensor_.y, dx, dy, b));
      }
      float r = std::numeric_limits<float>::infinity();
      if (best < p_.near_m) {
        r = std::numeric_limits<float>::quiet_NaN();
      } else if (std::isfinite(best)) {
        r = static_cast<float>(best);
        if (best <= p_.mark_range_m) {
          // Just inside the box, so the cell is the one the hit lies in.
          hits_.push_back({sensor_.x + (best + 1e-6) * dx, sensor_.y + (best + 1e-6) * dy});
        }
      }
      rays_.ranges[static_cast<std::size_t>(i)] = r;
    }
    have_scan_ = true;
  }

  /// The costmap's update: marks the newest scan's hits.
  void updateCostmap()
  {
    for (const auto & h : hits_) {
      seen_.markPoint(h.x, h.y);
    }
  }

  const obstacles::Grid & costmap() const {return seen_;}

  /// The view rule's check at time now: the footprint circle at (x, y) in the newest scan.
  bool inView(double x, double y, double now) const
  {
    if (!have_scan_ || now - scan_t_ > p_.view_max_age_s) {
      return false;
    }
    if (sees(sensor_, rays_, x, y)) {
      return true;
    }
    for (const auto & k : kept_) {
      if (now - k.t <= p_.view_memory_s && sees(k.sensor, k.rays, x, y)) {
        return true;
      }
    }
    return false;
  }

  /// The newest scan and its sensor pose (for benches).
  const ScanRays & rays() const {return rays_;}
  const Pose2 & sensor() const {return sensor_;}

private:
  struct Kept
  {
    double t;
    Pose2 sensor;
    ScanRays rays;
  };

  bool sees(const Pose2 & sensor, const ScanRays & rays, double x, double y) const
  {
    const double c = std::cos(sensor.yaw);
    const double s = std::sin(sensor.yaw);
    const double sx = c * (x - sensor.x) + s * (y - sensor.y);
    const double sy = -s * (x - sensor.x) + c * (y - sensor.y);
    return frenet_pursuit_controller::scanSeesCircle(rays, sx, sy, p_.footprint_radius_m,
             p_.view_max_range_m);
  }

  CameraParams p_;
  std::vector<Kept> kept_;
  double kept_t_{-1e9};
  double scan_t_prev_{-1e9};
  Pose2 sensor_prev_{0.0, 0.0, 0.0};
  obstacles::Grid seen_;
  ScanRays rays_;
  Pose2 sensor_{0.0, 0.0, 0.0};
  double scan_t_{-1e9};
  double next_scan_{-1e9};
  bool have_scan_{false};
  std::vector<frenet_pursuit_controller::Point2> hits_;
};

}  // namespace camera

#endif  // FRENET_PURSUIT_CONTROLLER__TEST__CAMERA_MODEL_HPP_
