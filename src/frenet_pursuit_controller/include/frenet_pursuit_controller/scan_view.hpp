// What a planar range scan sees (ROS-free): the view rule of lane borrowing (D15).
//
// A circle (the costmap's footprint at a pose, or for a polygon its circumscribed circle) is in
// view of a scan when every ray of the scan towards it reaches it: the whole bearing interval of
// the circle, as seen from the sensor, lies inside the scan's angle range; no ray in it is NaN;
// each ray's range is at least the distance from the sensor to the circle's near edge (+inf counts
// as reaching); and the circle's centre is no farther from the sensor than max_range (where the
// costmap stops marking). A sensor inside the circle sees it in every direction, which no scan
// covers: not in view.
#ifndef FRENET_PURSUIT_CONTROLLER__SCAN_VIEW_HPP_
#define FRENET_PURSUIT_CONTROLLER__SCAN_VIEW_HPP_

#include <vector>

namespace frenet_pursuit_controller
{

/// The rays of one scan in the sensor's frame (x forward, angles counter-clockwise): ray i points
/// at angle_min + i * angle_increment.
struct ScanRays
{
  double angle_min{0.0};
  double angle_increment{0.0};
  std::vector<float> ranges;
};

/// Why a circle is or is not in view (for tests and logs).
enum class ScanViewResult
{
  kInView,
  kNoScan,        ///< no rays
  kTooFar,        ///< centre farther than max_range
  kSensorInside,  ///< the sensor lies inside the circle
  kOutsideAngles, ///< part of the bearing interval lies outside the scan's angle range
  kNaNRay,        ///< a ray towards the circle is NaN
  kBlocked,       ///< a ray towards the circle ends before the circle's near edge
};

const char * toString(ScanViewResult r);

/// The circle (centre cx, cy in the sensor's frame, radius) against the scan, see above.
ScanViewResult scanViewOfCircle(
  const ScanRays & scan, double cx, double cy, double radius, double max_range);

inline bool scanSeesCircle(
  const ScanRays & scan, double cx, double cy, double radius, double max_range)
{
  return scanViewOfCircle(scan, cx, cy, radius, max_range) == ScanViewResult::kInView;
}

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__SCAN_VIEW_HPP_
