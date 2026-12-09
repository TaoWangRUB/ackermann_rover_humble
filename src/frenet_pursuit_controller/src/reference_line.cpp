#include "frenet_pursuit_controller/reference_line.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <utility>

namespace frenet_pursuit_controller
{

double normalizeAngle(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a <= 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

namespace
{

double distToSegment(const Point2 & p, const Point2 & a, const Point2 & b)
{
  const double vx = b.x - a.x;
  const double vy = b.y - a.y;
  const double len2 = vx * vx + vy * vy;
  double t = 0.0;
  if (len2 > 0.0) {
    t = std::clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / len2, 0.0, 1.0);
  }
  return std::hypot(p.x - (a.x + t * vx), p.y - (a.y + t * vy));
}

/// Second derivatives of a natural cubic spline through (u[i], f[i]).
std::vector<double> naturalSplineSecondDerivatives(
  const std::vector<double> & u, const std::vector<double> & f)
{
  const std::size_t n = u.size();
  std::vector<double> m(n, 0.0);
  if (n < 3) {
    return m;
  }
  // Tridiagonal system for m[1..n-2] (m[0] = m[n-1] = 0), Thomas algorithm.
  const std::size_t k = n - 2;
  std::vector<double> a(k), b(k), c(k), r(k);
  for (std::size_t i = 1; i + 1 < n; ++i) {
    const double h0 = u[i] - u[i - 1];
    const double h1 = u[i + 1] - u[i];
    a[i - 1] = h0;
    b[i - 1] = 2.0 * (h0 + h1);
    c[i - 1] = h1;
    r[i - 1] = 6.0 * ((f[i + 1] - f[i]) / h1 - (f[i] - f[i - 1]) / h0);
  }
  for (std::size_t i = 1; i < k; ++i) {
    const double w = a[i] / b[i - 1];
    b[i] -= w * c[i - 1];
    r[i] -= w * r[i - 1];
  }
  std::vector<double> x(k);
  x[k - 1] = r[k - 1] / b[k - 1];
  for (std::size_t i = k - 1; i-- > 0; ) {
    x[i] = (r[i] - c[i] * x[i + 1]) / b[i];
  }
  for (std::size_t i = 0; i < k; ++i) {
    m[i + 1] = x[i];
  }
  return m;
}

struct SplineEval
{
  double f, df, ddf;
};

SplineEval evalSpline(
  const std::vector<double> & u, const std::vector<double> & f,
  const std::vector<double> & m, std::size_t i, double uu)
{
  const double h = u[i + 1] - u[i];
  const double a = (u[i + 1] - uu) / h;
  const double b = (uu - u[i]) / h;
  SplineEval e;
  e.f = a * f[i] + b * f[i + 1] + ((a * a * a - a) * m[i] + (b * b * b - b) * m[i + 1]) * h * h / 6.0;
  e.df = (f[i + 1] - f[i]) / h - (3.0 * a * a - 1.0) * h * m[i] / 6.0 +
    (3.0 * b * b - 1.0) * h * m[i + 1] / 6.0;
  e.ddf = a * m[i] + b * m[i + 1];
  return e;
}

}  // namespace

std::vector<Point2> simplifyPolyline(const std::vector<Point2> & points, double tolerance)
{
  if (points.size() < 3) {
    return points;
  }
  std::vector<char> keep(points.size(), 0);
  keep.front() = 1;
  keep.back() = 1;
  std::vector<std::pair<std::size_t, std::size_t>> stack;
  stack.emplace_back(0, points.size() - 1);
  while (!stack.empty()) {
    const auto [i0, i1] = stack.back();
    stack.pop_back();
    double worst = -1.0;
    std::size_t worst_i = i0;
    for (std::size_t i = i0 + 1; i < i1; ++i) {
      const double dist = distToSegment(points[i], points[i0], points[i1]);
      if (dist > worst) {
        worst = dist;
        worst_i = i;
      }
    }
    if (worst > tolerance) {
      keep[worst_i] = 1;
      stack.emplace_back(i0, worst_i);
      stack.emplace_back(worst_i, i1);
    }
  }
  std::vector<Point2> out;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (keep[i]) {
      out.push_back(points[i]);
    }
  }
  return out;
}

std::string ReferenceLine::build(
  const std::vector<Point2> & points, const ReferenceLineParams & params)
{
  knots_.clear();
  table_.clear();
  length_ = 0.0;
  max_abs_kappa_ = 0.0;

  // Distinct points only.
  std::vector<Point2> pts;
  pts.reserve(points.size());
  for (const auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      return "path has a non-finite point";
    }
    if (pts.empty() || std::hypot(p.x - pts.back().x, p.y - pts.back().y) > 1e-4) {
      pts.push_back(p);
    }
  }
  if (pts.size() < 2) {
    return "path has fewer than two distinct points";
  }

  // Reversal check on directions over at least 1 cm (float noise in 5 cm
  // poses must not count).
  {
    Point2 last = pts.front();
    double prev_dir = 0.0;
    bool have_prev = false;
    for (std::size_t i = 1; i < pts.size(); ++i) {
      const double dx = pts[i].x - last.x;
      const double dy = pts[i].y - last.y;
      if (std::hypot(dx, dy) < 0.01) {
        continue;
      }
      const double dir = std::atan2(dy, dx);
      if (have_prev && std::fabs(normalizeAngle(dir - prev_dir)) > params.cusp_angle_rad) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
          "path reverses its direction at (%.2f, %.2f): this controller drives forward only",
          last.x, last.y);
        return buf;
      }
      prev_dir = dir;
      have_prev = true;
      last = pts[i];
    }
  }

  // Vertices: drop points that continue the previous direction (the 5 cm poses
  // inside a route edge). Without this, Douglas-Peucker can pick one of them
  // instead of the node at the edge's end when the edge is parallel to the
  // chord it splits (equal distances up to float noise), and the spline then
  // passes through a chord point inside the arc.
  std::vector<Point2> vertices{pts.front()};
  for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
    const Point2 & a = vertices.back();
    const Point2 & b = pts[i];
    const Point2 & c = pts[i + 1];
    const double ux = b.x - a.x;
    const double uy = b.y - a.y;
    const double vx = c.x - b.x;
    const double vy = c.y - b.y;
    const double turn = std::atan2(ux * vy - uy * vx, ux * vx + uy * vy);
    if (std::fabs(turn) > 1e-3) {
      vertices.push_back(b);
    }
  }
  vertices.push_back(pts.back());
  // Knots: corners of the polyline, at most max_knot_spacing_m apart.
  const std::vector<Point2> corners = simplifyPolyline(vertices, params.simplify_tolerance_m);
  knots_.push_back(corners.front());
  for (std::size_t i = 1; i < corners.size(); ++i) {
    const Point2 & a = corners[i - 1];
    const Point2 & b = corners[i];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    const int n = std::max(1, static_cast<int>(std::ceil(len / params.max_knot_spacing_m - 1e-9)));
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      knots_.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
    }
  }

  // Natural cubic spline x(u), y(u) with u = chord length.
  const std::size_t n = knots_.size();
  std::vector<double> u(n, 0.0), fx(n), fy(n);
  for (std::size_t i = 0; i < n; ++i) {
    fx[i] = knots_[i].x;
    fy[i] = knots_[i].y;
    if (i > 0) {
      u[i] = u[i - 1] + std::hypot(fx[i] - fx[i - 1], fy[i] - fy[i - 1]);
    }
  }
  const std::vector<double> mx = naturalSplineSecondDerivatives(u, fx);
  const std::vector<double> my = naturalSplineSecondDerivatives(u, fy);

  // Dense (u, s) table: arc length by Simpson's rule on |r'(u)|.
  const double ds_target = std::max(1e-3, params.sample_step_m);
  std::vector<double> dense_u{0.0}, dense_s{0.0};
  std::vector<std::size_t> dense_seg{0};
  auto speed = [&](std::size_t i, double uu) {
      const auto ex = evalSpline(u, fx, mx, i, uu);
      const auto ey = evalSpline(u, fy, my, i, uu);
      return std::hypot(ex.df, ey.df);
    };
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double h = u[i + 1] - u[i];
    const int m = std::max(4, static_cast<int>(std::ceil(h / (0.5 * ds_target))));
    const double du = h / m;
    for (int k = 0; k < m; ++k) {
      const double ua = u[i] + k * du;
      const double ub = ua + du;
      const double ds = du / 6.0 * (speed(i, ua) + 4.0 * speed(i, 0.5 * (ua + ub)) + speed(i, ub));
      dense_u.push_back(ub);
      dense_s.push_back(dense_s.back() + ds);
      dense_seg.push_back(i);
    }
  }
  length_ = dense_s.back();
  if (!(length_ > 1e-3)) {
    knots_.clear();
    return "path is shorter than 1 mm";
  }

  // Uniform arc-length table, last sample exactly at the end.
  const int steps = std::max(1, static_cast<int>(std::ceil(length_ / ds_target)));
  ds_ = length_ / steps;
  const int n_ext = static_cast<int>(std::ceil(std::max(0.0, params.extension_m) / ds_));
  std::vector<RefPoint> core(static_cast<std::size_t>(steps) + 1);
  std::size_t j = 0;
  for (int k = 0; k <= steps; ++k) {
    const double s = (k == steps) ? length_ : k * ds_;
    while (j + 2 < dense_s.size() && dense_s[j + 1] < s) {
      ++j;
    }
    const double s0 = dense_s[j];
    const double s1 = dense_s[j + 1];
    const double t = (s1 > s0) ? std::clamp((s - s0) / (s1 - s0), 0.0, 1.0) : 0.0;
    const double uu = dense_u[j] + t * (dense_u[j + 1] - dense_u[j]);
    const std::size_t seg = dense_seg[j + 1];
    const auto ex = evalSpline(u, fx, mx, seg, uu);
    const auto ey = evalSpline(u, fy, my, seg, uu);
    RefPoint & p = core[static_cast<std::size_t>(k)];
    p.s = s;
    p.x = ex.f;
    p.y = ey.f;
    p.theta = std::atan2(ey.df, ex.df);
    const double sp = std::hypot(ex.df, ey.df);
    p.kappa = (ex.df * ey.ddf - ey.df * ex.ddf) / std::max(1e-9, sp * sp * sp);
  }
  for (std::size_t k = 0; k < core.size(); ++k) {
    const std::size_t k0 = (k == 0) ? 0 : k - 1;
    const std::size_t k1 = std::min(core.size() - 1, k + 1);
    core[k].dkappa = (k1 > k0) ? (core[k1].kappa - core[k0].kappa) / (core[k1].s - core[k0].s) : 0.0;
    max_abs_kappa_ = std::max(max_abs_kappa_, std::fabs(core[k].kappa));
  }

  // Straight extensions.
  table_.reserve(core.size() + 2 * static_cast<std::size_t>(n_ext));
  const RefPoint & first = core.front();
  for (int k = n_ext; k >= 1; --k) {
    RefPoint p;
    p.s = -k * ds_;
    p.x = first.x + p.s * std::cos(first.theta);
    p.y = first.y + p.s * std::sin(first.theta);
    p.theta = first.theta;
    table_.push_back(p);
  }
  table_.insert(table_.end(), core.begin(), core.end());
  const RefPoint last = core.back();
  for (int k = 1; k <= n_ext; ++k) {
    RefPoint p;
    const double e = k * ds_;
    p.s = length_ + e;
    p.x = last.x + e * std::cos(last.theta);
    p.y = last.y + e * std::sin(last.theta);
    p.theta = last.theta;
    table_.push_back(p);
  }
  s_begin_ = table_.front().s;
  return "";
}

RefPoint ReferenceLine::at(double s) const
{
  if (table_.empty()) {
    return RefPoint{};
  }
  const double s_end = sMax();
  if (s <= s_begin_ || s >= s_end) {
    const RefPoint & base = (s <= s_begin_) ? table_.front() : table_.back();
    const double e = s - base.s;
    RefPoint p = base;
    p.s = s;
    p.x = base.x + e * std::cos(base.theta);
    p.y = base.y + e * std::sin(base.theta);
    p.kappa = (std::fabs(e) < 1e-12) ? base.kappa : 0.0;
    p.dkappa = 0.0;
    return p;
  }
  const double f = (s - s_begin_) / ds_;
  std::size_t i = static_cast<std::size_t>(f);
  if (i + 1 >= table_.size()) {
    i = table_.size() - 2;
  }
  const double t = f - static_cast<double>(i);
  const RefPoint & a = table_[i];
  const RefPoint & b = table_[i + 1];
  RefPoint p;
  p.s = s;
  p.x = a.x + t * (b.x - a.x);
  p.y = a.y + t * (b.y - a.y);
  p.theta = normalizeAngle(a.theta + t * normalizeAngle(b.theta - a.theta));
  p.kappa = a.kappa + t * (b.kappa - a.kappa);
  p.dkappa = a.dkappa + t * (b.dkappa - a.dkappa);
  return p;
}

Point2 ReferenceLine::toCartesian(double s, double d) const
{
  const RefPoint p = at(s);
  return {p.x - d * std::sin(p.theta), p.y + d * std::cos(p.theta)};
}

ReferenceLine::Projection ReferenceLine::project(double x, double y, double s_lo, double s_hi) const
{
  Projection out;
  if (table_.empty()) {
    return out;
  }
  const double last_s = sMax();
  s_lo = std::clamp(s_lo, s_begin_, last_s);
  s_hi = std::clamp(s_hi, s_begin_, last_s);
  if (s_hi < s_lo) {
    std::swap(s_lo, s_hi);
  }
  const std::size_t i_lo = static_cast<std::size_t>(std::floor((s_lo - s_begin_) / ds_));
  const std::size_t i_hi = std::min(table_.size() - 1,
      static_cast<std::size_t>(std::ceil((s_hi - s_begin_) / ds_)));
  std::size_t best = i_lo;
  double best_d2 = std::numeric_limits<double>::max();
  for (std::size_t i = i_lo; i <= i_hi; ++i) {
    const double dx = x - table_[i].x;
    const double dy = y - table_[i].y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best = i;
    }
  }
  // Refine on the neighbouring segments; the end segments may continue past
  // the table (straight extensions).
  double best_s = table_[best].s;
  double refined_d2 = best_d2;
  for (int side = -1; side <= 1; side += 2) {
    const long i0 = static_cast<long>(best) + (side < 0 ? -1 : 0);
    const long i1 = i0 + 1;
    if (i0 < 0 || i1 >= static_cast<long>(table_.size())) {
      continue;
    }
    const RefPoint & a = table_[static_cast<std::size_t>(i0)];
    const RefPoint & b = table_[static_cast<std::size_t>(i1)];
    const double vx = b.x - a.x;
    const double vy = b.y - a.y;
    const double len2 = vx * vx + vy * vy;
    if (len2 <= 0.0) {
      continue;
    }
    double t = ((x - a.x) * vx + (y - a.y) * vy) / len2;
    const bool open_lo = (i0 == 0);
    const bool open_hi = (i1 == static_cast<long>(table_.size()) - 1);
    t = std::max(t, open_lo ? -1e9 : 0.0);
    t = std::min(t, open_hi ? 1e9 : 1.0);
    const double px = a.x + t * vx;
    const double py = a.y + t * vy;
    const double d2 = (x - px) * (x - px) + (y - py) * (y - py);
    if (d2 < refined_d2) {
      refined_d2 = d2;
      best_s = a.s + t * (b.s - a.s);
    }
  }
  // Newton steps so that (x, y) - at(s) is normal to the interpolated heading:
  // then toCartesian(project(p)) gives p back (round trip of the conversions).
  double d = 0.0;
  for (int it = 0; it < 3; ++it) {
    const RefPoint q = at(best_s);
    const double dx = x - q.x;
    const double dy = y - q.y;
    const double c = std::cos(q.theta);
    const double sn = std::sin(q.theta);
    d = -dx * sn + dy * c;
    const double along = dx * c + dy * sn;
    const double denom = std::max(0.1, 1.0 - q.kappa * d);
    best_s += along / denom;
    if (std::fabs(along) < 1e-9) {
      break;
    }
  }
  const RefPoint p = at(best_s);
  out.s = best_s;
  out.d = -(x - p.x) * std::sin(p.theta) + (y - p.y) * std::cos(p.theta);
  out.distance = std::sqrt(std::max(0.0, refined_d2));
  return out;
}

}  // namespace frenet_pursuit_controller
