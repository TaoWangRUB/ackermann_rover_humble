// Reference line: the path as a smooth arc-length curve with heading and curvature.
//
// ROS-free. The input points are the poses of a Nav2 path (any frame). Lane
// routes from nav2_route arrive as straight chords between graph nodes 0.25 m
// apart (5 cm poses on each chord), so a curve of radius 0.7 m has a kink of
// about 18 degrees at every node. Those kinks must not reach the curvature:
//
//  1. Douglas-Peucker with a few millimetres keeps exactly the corner points
//     (the graph nodes, which lie on the true lane centre) and drops the
//     collinear 5 cm points between them;
//  2. knots are added on segments longer than max_knot_spacing_m, so long
//     straights stay straight;
//  3. a natural cubic spline through the knots (parameter: chord length)
//     gives a curve with continuous heading and curvature that passes through
//     the nodes, so it lies on the true arcs, not on the chords;
//  4. the spline is tabulated at a uniform arc-length step with x, y, heading,
//     curvature and its derivative, and extended by straight lines along the
//     first and last heading, so look-ahead and projection work past both ends.
#ifndef FRENET_PURSUIT_CONTROLLER__REFERENCE_LINE_HPP_
#define FRENET_PURSUIT_CONTROLLER__REFERENCE_LINE_HPP_

#include <string>
#include <vector>

namespace frenet_pursuit_controller
{

struct Point2
{
  double x{0.0};
  double y{0.0};
};

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// One sample of the reference line. kappa: curvature (1/m, left positive);
/// dkappa: d kappa / d s.
struct RefPoint
{
  double s{0.0};
  double x{0.0};
  double y{0.0};
  double theta{0.0};
  double kappa{0.0};
  double dkappa{0.0};
};

struct ReferenceLineParams
{
  /// Douglas-Peucker tolerance: points closer than this to the simplified line are dropped.
  double simplify_tolerance_m{0.003};
  /// Longest distance between two spline knots (knots are added on longer segments).
  double max_knot_spacing_m{0.25};
  /// Step of the arc-length table.
  double sample_step_m{0.02};
  /// Straight extension before the start and after the end of the path.
  double extension_m{3.0};
  /// A direction change between two path segments above this is a reversal (cusp).
  double cusp_angle_rad{2.0};
};

class ReferenceLine
{
public:
  struct Projection
  {
    double s{0.0};
    double d{0.0};         ///< signed sideways offset, left of the direction of travel positive
    double distance{0.0};  ///< |d| up to numerics; the distance to the nearest table point
  };

  /// Builds the line. Returns an empty string on success, else the reason
  /// (too few points, reversal in the path).
  std::string build(const std::vector<Point2> & points, const ReferenceLineParams & params);

  bool valid() const {return !table_.empty();}
  /// Arc length of the path; the path ends at s = length().
  double length() const {return length_;}
  /// First and last s of the table (the straight extensions included).
  double sMin() const {return s_begin_;}
  double sMax() const {return s_begin_ + ds_ * static_cast<double>(table_.size() - 1);}

  /// Interpolated sample at s; beyond the table: the straight extensions continued.
  RefPoint at(double s) const;
  /// Point at (s, d).
  Point2 toCartesian(double s, double d) const;
  /// Nearest point of the line with s in [s_lo, s_hi] (clamped to the table).
  Projection project(double x, double y, double s_lo, double s_hi) const;

  const std::vector<Point2> & knots() const {return knots_;}
  const std::vector<RefPoint> & table() const {return table_;}
  double maxAbsCurvature() const {return max_abs_kappa_;}

private:
  std::vector<Point2> knots_;
  std::vector<RefPoint> table_;
  double ds_{0.02};
  double s_begin_{0.0};
  double length_{0.0};
  double max_abs_kappa_{0.0};
};

/// Douglas-Peucker simplification (first and last point kept). Exposed for tests.
std::vector<Point2> simplifyPolyline(const std::vector<Point2> & points, double tolerance);

/// Wraps an angle to (-pi, pi].
double normalizeAngle(double a);

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__REFERENCE_LINE_HPP_
