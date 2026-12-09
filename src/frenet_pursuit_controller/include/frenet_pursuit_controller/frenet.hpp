// Frenet frame tools (ROS-free): quintic polynomial and the conversion between
// a Cartesian vehicle state and the low-speed Frenet state (s, d, d', d''),
// where ' is the derivative by the reference arc length s (Werling, Ziegler,
// Kammel, Thrun, ICRA 2010, low-speed mode: lateral offset as a function of s).
#ifndef FRENET_PURSUIT_CONTROLLER__FRENET_HPP_
#define FRENET_PURSUIT_CONTROLLER__FRENET_HPP_

#include "frenet_pursuit_controller/reference_line.hpp"

namespace frenet_pursuit_controller
{

/// p(x) = a0 + a1 x + ... + a5 x^5 on [0, length].
struct QuinticPolynomial
{
  double a[6]{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double length{0.0};

  /// From p(0) = p0, p'(0) = v0, p''(0) = acc0 to p(L) = p1, p'(L) = v1, p''(L) = acc1.
  static QuinticPolynomial fit(
    double p0, double v0, double acc0, double p1, double v1, double acc1, double length);

  double p(double x) const
  {
    return a[0] + x * (a[1] + x * (a[2] + x * (a[3] + x * (a[4] + x * a[5]))));
  }
  double dp(double x) const
  {
    return a[1] + x * (2.0 * a[2] + x * (3.0 * a[3] + x * (4.0 * a[4] + x * 5.0 * a[5])));
  }
  double ddp(double x) const
  {
    return 2.0 * a[2] + x * (6.0 * a[3] + x * (12.0 * a[4] + x * 20.0 * a[5]));
  }
  double dddp(double x) const
  {
    return 6.0 * a[3] + x * (24.0 * a[4] + x * 60.0 * a[5]);
  }
  /// Integral of p'''(x)^2 over [0, length] (closed form).
  double jerkSquaredIntegral() const;
};

/// Low-speed Frenet state: derivatives by the reference arc length.
struct FrenetState
{
  double s{0.0};
  double d{0.0};
  double dd{0.0};   ///< d' = dd/ds
  double ddd{0.0};  ///< d'' = d^2 d / ds^2
  double v{0.0};    ///< speed along the path (m/s)
};

struct CartesianState
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
  double kappa{0.0};
  double v{0.0};
};

/// Cartesian state to Frenet, projected onto the reference with s in [s_lo, s_hi].
FrenetState cartesianToFrenet(
  const ReferenceLine & ref, const CartesianState & c, double s_lo, double s_hi);

/// Frenet (s, d, d', d'') to Cartesian position, heading and curvature (v left 0).
CartesianState frenetToCartesian(const ReferenceLine & ref, double s, double d, double dd, double ddd);

/// Heading of the curve (s, d(s)) relative to the reference heading.
double frenetHeadingOffset(const RefPoint & r, double d, double dd);

/// Curvature of the curve (s, d(s)) from the reference sample and d, d', d''.
double frenetCurvature(const RefPoint & r, double d, double dd, double ddd);

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__FRENET_HPP_
