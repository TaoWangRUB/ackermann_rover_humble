// A camera model for the closed-loop tests of lane borrowing: the costmap the controller reads
// holds only what the depth camera has seen, and the same scans feed the view rule's seen space
// (D17, seen_space.hpp).
//
// The simulator's sensor chain (2026-12-10): the depth camera 0.198 m ahead of base_link (30 Hz,
// near clip 0.3 m, being set to 0.15 m, the D435i's least depth at 640 x 480), depthimage_to_laserscan to /scan (-39.9 .. +40.0 degrees, 640 rays), the
// local costmap's ObstacleLayer marking hits up to obstacle_max_range 2.5 m and updating at 5 Hz
// of wall time (every second cycle of the 10 Hz controller loop). Model: a scan every
// scan_period_s of plant time from the true pose (rays cast against the boxes present, the
// nearest box on a ray hides those behind it); a ray that hits nothing is +inf, a hit nearer than
// the near clip gives no depth (NaN), as the camera returns none there; the costmap update
// (called by the harness) marks the cell of every hit of the newest scan within mark_range_m of
// the sensor. Marks stay once made (the boxes do not move; nothing clears them). The seen space is
// the plugin's: every scan, queued, is marked at the next control cycle (updateSeen) with the
// sensor's pose and the costmap footprint (the padded rectangle) where base_link stood when it was
// taken; the view check asks whether every cell under the footprint's area at a pose (at its
// heading) was seen within view_memory_s, with the plugin's code (SeenSpace::polygonSeen). The
// camera's near limit (near_m, default 0.15 m) is a setting: CAMERA_NEAR_M in the environment
// changes it for runs by hand (the D17 gates gave the same tables at 0.30 and 0.15 m, 2026-12-11).
// A cut (a region the camera cannot see into) turns every ray that would enter it before its hit
// into NaN: the camera "cut so that it cannot see" the oncoming lane.
#ifndef FRENET_PURSUIT_CONTROLLER__TEST__CAMERA_MODEL_HPP_
#define FRENET_PURSUIT_CONTROLLER__TEST__CAMERA_MODEL_HPP_

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <utility>
#include <vector>

#include "frenet_pursuit_controller/seen_space.hpp"
#include "obstacles.hpp"

namespace camera
{

using frenet_pursuit_controller::Pose2;
using frenet_pursuit_controller::ScanRays;

/// Distance along the ray (ox, oy) + t (dx, dy), t >= 0, at which it enters a region, or +inf.
using CutFn = std::function<double (double ox, double oy, double dx, double dy)>;

struct CameraParams
{
  double ahead_m{0.198};
  double angle_min_rad{-39.9 * M_PI / 180.0};
  double angle_max_rad{40.0 * M_PI / 180.0};
  int rays{640};
  /// Hits nearer than this give no depth (NaN): the D435i's least depth at 640 x 480, 0.15 m
  /// (the simulated camera's near clip was 0.3 m until the lead set it to 0.15 m).
  double near_m{nearDefault()};
  double mark_range_m{2.5};
  double scan_period_s{1.0 / 30.0};
  /// The seen space (the plugin's parameters): rays mark up to view_max_range_m, a cell counts as
  /// seen for view_memory_s, the footprint's circle, the costmap's cell size and window.
  double view_max_range_m{2.5};
  double view_memory_s{150.0};
  double resolution_m{0.05};
  int window_cells{160};
  /// A region the camera cannot see into (empty: none).
  CutFn cut;
  /// A variant of the view check (not the plugin's since 2026-12-11): a circle of this radius
  /// around base_link instead of the footprint's area, for the check and for the rover's own place
  /// (the plugin's rule before: the footprint's circumscribed circle, 0.318 m; 0.234 m with the
  /// stack's footprint before). 0: the plugin's rule.
  double view_circle_radius_m{0.0};
  /// With the circle variant: a cell counts as under the circle only if its centre lies inside it
  /// (else every cell the circle overlaps).
  bool cells_centre_in{false};
  /// D19: the costmap update also clears, as Nav2's obstacle layer does (clearing: True,
  /// raytrace_max_range 3.0 m): the cells along every ray of the newest scan from the sensor up to
  /// its hit (the hit's cell stays) or up to raytrace_max_range_m; a ray that hits nothing clears up
  /// to that range when inf_clears (the hall's walls are within it, so the simulator's scan has a
  /// return there), NaN rays clear nothing. Off: marks stay once made (the model's default).
  bool clear_by_rays{false};
  double raytrace_max_range_m{3.0};
  bool inf_clears{true};

  static double nearDefault()
  {
    return std::getenv("CAMERA_NEAR_M") ? std::atof(std::getenv("CAMERA_NEAR_M")) : 0.15;
  }
};

/// The costmap footprint's vertices with base_link at (x, y, yaw), as the plugin places them.
inline std::vector<frenet_pursuit_controller::Point2> footprintPolygon(double x, double y, double yaw)
{
  const auto v = obstacles::footprintVertices(x, y, yaw);
  return {v.begin(), v.end()};
}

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

/// Cuts: the half plane y > y0 (the oncoming lane of a lane along x at y0 - 0.2 and beyond).
inline CutFn cutAbove(double y0)
{
  return [y0](double, double oy, double, double dy) {
           if (oy > y0) {
             return 0.0;
           }
           return dy > 1e-12 ? (y0 - oy) / dy : std::numeric_limits<double>::infinity();
         };
}

/// Cuts: inside (inside true) or outside the circle of radius r around (cx, cy).
inline CutFn cutCircle(double cx, double cy, double r, bool inside)
{
  return [cx, cy, r, inside](double ox, double oy, double dx, double dy) {
           const double px = ox - cx;
           const double py = oy - cy;
           const double c = px * px + py * py - r * r;   // < 0: the origin is inside the circle
           if ((c < 0.0) == inside) {
             return 0.0;
           }
           const double b = px * dx + py * dy;
           const double disc = b * b - c;
           if (disc < 0.0) {
             return std::numeric_limits<double>::infinity();
           }
           const double q = std::sqrt(disc);
           // Entering the inside: the nearer root ahead; leaving it (outside region): the far root.
           const double t = inside ? -b - q : -b + q;
           return t >= 0.0 ? t : std::numeric_limits<double>::infinity();
         };
}

/// Cuts: the part of a region (beyond: true where a point lies in it) within radius r of (cx, cy),
/// found along the ray every 0.01 m inside that circle (e.g. the oncoming lane beside an
/// obstacle).
inline CutFn cutNear(double cx, double cy, double r, std::function<bool(double, double)> beyond)
{
  return [cx, cy, r, beyond](double ox, double oy, double dx, double dy) {
           const double px = ox - cx;
           const double py = oy - cy;
           const double b = px * dx + py * dy;
           const double c = px * px + py * py - r * r;
           const double disc = b * b - c;
           if (disc < 0.0) {
             return std::numeric_limits<double>::infinity();
           }
           const double q = std::sqrt(disc);
           const double t0 = std::max(0.0, -b - q);
           const double t1 = -b + q;
           for (double t = t0; t <= t1; t += 0.01) {
             if (beyond(ox + t * dx, oy + t * dy)) {
               return t;
             }
           }
           return std::numeric_limits<double>::infinity();
         };
}

class CameraModel
{
public:
  explicit CameraModel(const CameraParams & p = CameraParams())
  : p_(p), costmap_(-6.0, -6.0, 18.0, 6.0), seen_(p.resolution_m, p.window_cells) {}

  const CameraParams & params() const {return p_;}
  /// Another camera from now on (the seen space and the costmap's marks stay).
  void setParams(const CameraParams & p) {p_ = p;}

  /// A new scan is due at plant time t.
  bool due(double t) const {return t >= next_scan_ - 1e-9;}

  /// Takes a scan from the true pose of base_link at time t against the boxes present.
  void scan(double t, const Pose2 & base, const std::vector<obstacles::Rect> & boxes)
  {
    sensor_ = {base.x + p_.ahead_m * std::cos(base.yaw), base.y + p_.ahead_m * std::sin(base.yaw),
      base.yaw};
    // The next scan one period after the one due now (the first: one period after t).
    next_scan_ = next_scan_ < t - p_.scan_period_s ? t + p_.scan_period_s :
      next_scan_ + p_.scan_period_s;
    if (next_scan_ <= t + 1e-9) {
      next_scan_ = t + p_.scan_period_s;
    }
    rays_.angle_min = p_.angle_min_rad;
    rays_.angle_increment = (p_.angle_max_rad - p_.angle_min_rad) / (p_.rays - 1);
    rays_.range_min = 0.1;
    rays_.range_max = 20.0;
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
      const double cut = p_.cut ? p_.cut(sensor_.x, sensor_.y, dx, dy) :
        std::numeric_limits<double>::infinity();
      if (best < p_.near_m || (cut < best && cut < p_.view_max_range_m)) {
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
    queued_.push_back({t, sensor_, base, rays_});
    have_scan_ = true;
  }

  /// The costmap's update: clears along the newest scan's rays (with clear_by_rays), then marks its
  /// hits.
  void updateCostmap()
  {
    if (p_.clear_by_rays && have_scan_) {
      const double res = p_.resolution_m;
      for (std::size_t i = 0; i < rays_.ranges.size(); ++i) {
        const double r = rays_.ranges[i];
        if (std::isnan(r)) {
          continue;
        }
        if (std::isinf(r) && !p_.inf_clears) {
          continue;
        }
        const double len = std::isfinite(r) ? std::min(r, p_.raytrace_max_range_m) :
          p_.raytrace_max_range_m;
        const double a = sensor_.yaw + rays_.angle_min + i * rays_.angle_increment;
        const double dx = std::cos(a);
        const double dy = std::sin(a);
        // The hit's cell (not cleared).
        const double hx = sensor_.x + (r + 1e-6) * dx;
        const double hy = sensor_.y + (r + 1e-6) * dy;
        const long hi = std::isfinite(r) ? static_cast<long>(std::floor(hx / res)) : 1L << 40;
        const long hj = std::isfinite(r) ? static_cast<long>(std::floor(hy / res)) : 1L << 40;
        for (double t = 0.0; t < len; t += 0.01) {
          const double x = sensor_.x + t * dx;
          const double y = sensor_.y + t * dy;
          if (static_cast<long>(std::floor(x / res)) == hi &&
            static_cast<long>(std::floor(y / res)) == hj)
          {
            break;
          }
          costmap_.clearPoint(x, y);
        }
      }
    }
    for (const auto & h : hits_) {
      costmap_.markPoint(h.x, h.y);
    }
  }

  /// The control cycle marks the scans queued since the last one in the seen space (as the
  /// plugin does); returns the number of scans marked.
  int updateSeen()
  {
    const int n = static_cast<int>(queued_.size());
    for (const auto & q : queued_) {
      seen_.markScan(q.rays, q.sensor.x, q.sensor.y, q.sensor.yaw, p_.view_max_range_m, q.t);
      if (p_.view_circle_radius_m > 0.0) {
        seen_.markCircle(q.base.x, q.base.y, p_.view_circle_radius_m, q.t);
      } else {
        seen_.markPolygon(footprintPolygon(q.base.x, q.base.y, q.base.yaw), q.t);
      }
    }
    queued_.clear();
    return n;
  }

  const obstacles::Grid & costmap() const {return costmap_;}
  /// A box taken away: its cells leave the costmap (the obstacle layer clears them by ray tracing
  /// once the camera sees through; here at once).
  void forget(const obstacles::Rect & b)
  {
    costmap_.remove(b);
    // The newest scan's hits on it are not marked again by the next update either.
    hits_.erase(std::remove_if(hits_.begin(), hits_.end(), [&b](const auto & h) {
        return obstacles::overlap(obstacles::Rect{h.x, h.y, 0.0, 1e-4, 1e-4}, b);
      }), hits_.end());
  }
  const frenet_pursuit_controller::SeenSpace & seenSpace() const {return seen_;}

  /// The view rule's check at time now: every cell under the footprint's area at (x, y, yaw) was
  /// seen (or, with the circle variant, under the circle at (x, y)).
  bool inView(double x, double y, double now, double yaw = 0.0) const
  {
    if (p_.view_circle_radius_m <= 0.0) {
      return seen_.polygonSeen(footprintPolygon(x, y, yaw), now, p_.view_memory_s);
    }
    if (!p_.cells_centre_in) {
      return seen_.circleSeen(x, y, p_.view_circle_radius_m, now, p_.view_memory_s);
    }
    const double res = p_.resolution_m;
    const double r = p_.view_circle_radius_m;
    for (double cx = (std::floor((x - r) / res) + 0.5) * res; cx <= x + r; cx += res) {
      for (double cy = (std::floor((y - r) / res) + 0.5) * res; cy <= y + r; cy += res) {
        if ((cx - x) * (cx - x) + (cy - y) * (cy - y) <= r * r &&
          !seen_.seen(cx, cy, now, p_.view_memory_s))
        {
          return false;
        }
      }
    }
    return true;
  }

  /// The newest scan and its sensor pose (for benches).
  const ScanRays & rays() const {return rays_;}
  const Pose2 & sensor() const {return sensor_;}

private:
  struct Queued
  {
    double t;
    Pose2 sensor;
    Pose2 base;
    ScanRays rays;
  };

  CameraParams p_;
  obstacles::Grid costmap_;
  frenet_pursuit_controller::SeenSpace seen_;
  std::vector<Queued> queued_;
  ScanRays rays_;
  Pose2 sensor_{0.0, 0.0, 0.0};
  double next_scan_{-1e9};
  bool have_scan_{false};
  std::vector<frenet_pursuit_controller::Point2> hits_;
};

}  // namespace camera

#endif  // FRENET_PURSUIT_CONTROLLER__TEST__CAMERA_MODEL_HPP_
