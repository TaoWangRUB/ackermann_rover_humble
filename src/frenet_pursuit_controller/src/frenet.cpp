#include "frenet_pursuit_controller/frenet.hpp"

#include <algorithm>
#include <cmath>

namespace frenet_pursuit_controller
{

QuinticPolynomial QuinticPolynomial::fit(
  double p0, double v0, double acc0, double p1, double v1, double acc1, double length)
{
  QuinticPolynomial q;
  const double L = std::max(1e-6, length);
  q.length = L;
  q.a[0] = p0;
  q.a[1] = v0;
  q.a[2] = 0.5 * acc0;
  const double h = p1 - p0 - v0 * L - 0.5 * acc0 * L * L;
  const double dv = v1 - v0 - acc0 * L;
  const double da = acc1 - acc0;
  const double L2 = L * L;
  const double L3 = L2 * L;
  q.a[3] = (10.0 * h - 4.0 * dv * L + 0.5 * da * L2) / L3;
  q.a[4] = (-15.0 * h + 7.0 * dv * L - da * L2) / (L3 * L);
  q.a[5] = (6.0 * h - 3.0 * dv * L + 0.5 * da * L2) / (L3 * L2);
  return q;
}

double QuinticPolynomial::jerkSquaredIntegral() const
{
  // p''' = A + B x + C x^2
  const double A = 6.0 * a[3];
  const double B = 24.0 * a[4];
  const double C = 60.0 * a[5];
  const double L = length;
  const double L2 = L * L;
  const double L3 = L2 * L;
  return A * A * L + A * B * L2 + (B * B + 2.0 * A * C) * L3 / 3.0 + B * C * L3 * L / 2.0 +
         C * C * L3 * L2 / 5.0;
}

double frenetHeadingOffset(const RefPoint & r, double d, double dd)
{
  return std::atan2(dd, 1.0 - r.kappa * d);
}

double frenetCurvature(const RefPoint & r, double d, double dd, double ddd)
{
  const double one_minus = 1.0 - r.kappa * d;
  const double dtheta = std::atan2(dd, one_minus);
  const double c = std::cos(dtheta);
  const double tan_dt = std::tan(dtheta);
  const double num = (ddd + (r.dkappa * d + r.kappa * dd) * tan_dt) * c * c / one_minus + r.kappa;
  return num * c / one_minus;
}

FrenetState cartesianToFrenet(
  const ReferenceLine & ref, const CartesianState & c, double s_lo, double s_hi)
{
  const auto proj = ref.project(c.x, c.y, s_lo, s_hi);
  const RefPoint r = ref.at(proj.s);
  FrenetState f;
  f.s = proj.s;
  f.d = proj.d;
  f.v = c.v;
  const double one_minus = 1.0 - r.kappa * f.d;
  const double dtheta = normalizeAngle(c.theta - r.theta);
  const double cos_dt = std::cos(dtheta);
  const double tan_dt = std::tan(dtheta);
  f.dd = one_minus * tan_dt;
  f.ddd = -(r.dkappa * f.d + r.kappa * f.dd) * tan_dt +
    one_minus / (cos_dt * cos_dt) * (c.kappa * one_minus / cos_dt - r.kappa);
  return f;
}

CartesianState frenetToCartesian(const ReferenceLine & ref, double s, double d, double dd, double ddd)
{
  const RefPoint r = ref.at(s);
  CartesianState c;
  c.x = r.x - d * std::sin(r.theta);
  c.y = r.y + d * std::cos(r.theta);
  c.theta = normalizeAngle(r.theta + frenetHeadingOffset(r, d, dd));
  c.kappa = frenetCurvature(r, d, dd, ddd);
  return c;
}

}  // namespace frenet_pursuit_controller
