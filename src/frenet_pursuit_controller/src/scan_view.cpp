#include "frenet_pursuit_controller/scan_view.hpp"

#include <algorithm>
#include <cmath>

namespace frenet_pursuit_controller
{

const char * toString(ScanViewResult r)
{
  switch (r) {
    case ScanViewResult::kInView: return "in view";
    case ScanViewResult::kNoScan: return "no scan";
    case ScanViewResult::kTooFar: return "too far";
    case ScanViewResult::kSensorInside: return "sensor inside";
    case ScanViewResult::kOutsideAngles: return "outside the scan's angles";
    case ScanViewResult::kNaNRay: return "NaN ray";
    case ScanViewResult::kBlocked: return "ray ends before it";
  }
  return "?";
}

ScanViewResult scanViewOfCircle(
  const ScanRays & scan, double cx, double cy, double radius, double max_range)
{
  const int n = static_cast<int>(scan.ranges.size());
  if (n == 0 || !(std::fabs(scan.angle_increment) > 0.0)) {
    return ScanViewResult::kNoScan;
  }
  const double dist = std::hypot(cx, cy);
  if (dist > max_range) {
    return ScanViewResult::kTooFar;
  }
  if (dist <= radius) {
    return ScanViewResult::kSensorInside;
  }
  const double bearing = std::atan2(cy, cx);
  const double half = std::asin(std::min(1.0, radius / dist));
  const double lo = bearing - half;
  const double hi = bearing + half;
  // The scan's angle range, whatever the sign of the increment.
  const double a_first = scan.angle_min;
  const double a_last = scan.angle_min + (n - 1) * scan.angle_increment;
  const double a_lo = std::min(a_first, a_last);
  const double a_hi = std::max(a_first, a_last);
  if (lo < a_lo - 1e-9 || hi > a_hi + 1e-9) {
    return ScanViewResult::kOutsideAngles;
  }
  // The rays whose angle lies in [lo, hi].
  double i0 = (lo - scan.angle_min) / scan.angle_increment;
  double i1 = (hi - scan.angle_min) / scan.angle_increment;
  if (i0 > i1) {
    std::swap(i0, i1);
  }
  const int first = std::max(0, static_cast<int>(std::ceil(i0 - 1e-9)));
  const int last = std::min(n - 1, static_cast<int>(std::floor(i1 + 1e-9)));
  const double near_edge = dist - radius;
  for (int i = first; i <= last; ++i) {
    const float r = scan.ranges[static_cast<std::size_t>(i)];
    if (std::isnan(r)) {
      return ScanViewResult::kNaNRay;
    }
    if (static_cast<double>(r) < near_edge) {   // +inf reaches
      return ScanViewResult::kBlocked;
    }
  }
  return ScanViewResult::kInView;
}

}  // namespace frenet_pursuit_controller
