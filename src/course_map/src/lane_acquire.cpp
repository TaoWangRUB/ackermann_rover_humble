#include "course_map/lane_acquire.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>

namespace course_map
{
namespace lane
{

namespace
{

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

double seg_dist(const Segment & s, double x, double y)
{
  const double ex = s.bx - s.ax, ey = s.by - s.ay;
  const double L2 = ex * ex + ey * ey;
  double t = 0.0;
  if (L2 > 1e-18) {
    t = std::clamp(((x - s.ax) * ex + (y - s.ay) * ey) / L2, 0.0, 1.0);
  }
  return std::hypot(x - s.ax - t * ex, y - s.ay - t * ey);
}

bool inverse3(const double m[9], double out[9])
{
  const double a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5], g = m[6], h = m[7], k = m[8];
  const double A = e * k - f * h, B = -(d * k - f * g), C = d * h - e * g;
  const double det = a * A + b * B + c * C;
  if (!std::isfinite(det) || std::abs(det) < 1e-300) {
    return false;
  }
  const double inv = 1.0 / det;
  out[0] = A * inv;
  out[1] = -(b * k - c * h) * inv;
  out[2] = (b * f - c * e) * inv;
  out[3] = B * inv;
  out[4] = (a * k - c * g) * inv;
  out[5] = -(a * f - c * d) * inv;
  out[6] = C * inv;
  out[7] = -(a * h - b * g) * inv;
  out[8] = (a * e - b * d) * inv;
  return true;
}

// Eigenvector of the smallest eigenvalue of a symmetric 3x3 matrix (Jacobi).
void smallest_eigenvector(const double m[9], double v[3])
{
  double A[9], V[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  std::copy(m, m + 9, A);
  for (int sweep = 0; sweep < 30; ++sweep) {
    const double off = A[1] * A[1] + A[2] * A[2] + A[5] * A[5];
    if (!(off > 1e-30 * (A[0] * A[0] + A[4] * A[4] + A[8] * A[8]))) {
      break;
    }
    static const int P[3][2] = {{0, 1}, {0, 2}, {1, 2}};
    for (const auto & pq : P) {
      const int p = pq[0], q = pq[1];
      const double apq = A[3 * p + q];
      if (std::abs(apq) < 1e-300) {
        continue;
      }
      const double theta = (A[3 * q + q] - A[3 * p + p]) / (2.0 * apq);
      const double t = (theta >= 0.0 ? 1.0 : -1.0) / (std::abs(theta) + std::sqrt(theta * theta + 1.0));
      const double c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
      for (int k = 0; k < 3; ++k) {
        const double akp = A[3 * k + p], akq = A[3 * k + q];
        A[3 * k + p] = c * akp - s * akq;
        A[3 * k + q] = s * akp + c * akq;
      }
      for (int k = 0; k < 3; ++k) {
        const double apk = A[3 * p + k], aqk = A[3 * q + k];
        A[3 * p + k] = c * apk - s * aqk;
        A[3 * q + k] = s * apk + c * aqk;
      }
      for (int k = 0; k < 3; ++k) {
        const double vkp = V[3 * k + p], vkq = V[3 * k + q];
        V[3 * k + p] = c * vkp - s * vkq;
        V[3 * k + q] = s * vkp + c * vkq;
      }
    }
  }
  int i = 0;
  if (A[4] < A[3 * i + i]) {
    i = 1;
  }
  if (A[8] < A[3 * i + i]) {
    i = 2;
  }
  for (int k = 0; k < 3; ++k) {
    v[k] = V[3 * k + i];
  }
}

// d^T C^-1 d for d = a - b (x, y, yaw); infinity when C is singular.
double mahalanobis2(const Pose2 & a, const Pose2 & b, const double C[9])
{
  double Ci[9];
  if (!inverse3(C, Ci)) {
    return std::numeric_limits<double>::infinity();
  }
  const double d[3] = {a.x - b.x, a.y - b.y, wrap(a.yaw - b.yaw)};
  double m = 0.0;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      m += d[i] * Ci[3 * i + j] * d[j];
    }
  }
  return m;
}

// Grid values covering [-w, w] with spacing at most step (one value, 0, when
// the window lies within half a step).
std::vector<double> axis(double w, double step)
{
  if (!(w > 0.5 * step) || !(step > 0.0)) {
    return {0.0};
  }
  const int n = static_cast<int>(std::ceil(w / step - 1e-9));
  std::vector<double> v;
  for (int k = -n; k <= n; ++k) {
    v.push_back(w * k / n);
  }
  return v;
}

double fraction(const MatchResult & r)
{
  return r.points > 0 ? static_cast<double>(r.inliers) / static_cast<double>(r.points) : 0.0;
}

// Share of the points within tol of a line of their paint at pose p.
double share_on_lines(const std::vector<FloorPoint> & points, const DistanceField & field, const Pose2 & p, double tol)
{
  if (points.empty()) {
    return 0.0;
  }
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  std::size_t on = 0;
  for (const auto & q : points) {
    if (field.distance(p.x + c * q.x - s * q.y, p.y + s * q.x + c * q.y, q.paint) <= tol) {
      ++on;
    }
  }
  return static_cast<double>(on) / static_cast<double>(points.size());
}

// Robust cost of the points at a fixed pose, in the matcher's terms: Huber
// rho (x2, so e^2 near zero) of the point-to-line residual over its sigma,
// capped at the gate; a point without a line within the gate costs the cap.
double robust_cost(const std::vector<FloorPoint> & points, const LineMap & map, const Pose2 & p, const MatchParams & P)
{
  const double s0 = P.sigma_floor_m * P.sigma_floor_m, k = P.huber_k;
  auto rho2 = [k](double e) {e = std::abs(e); return e <= k ? e * e : 2.0 * k * e - k * k;};
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  double cost = 0.0;
  for (const auto & q : points) {
    const double px = p.x + c * q.x - s * q.y, py = p.y + s * q.x + c * q.y;
    double d;
    const int j = map.nearest(px, py, q.paint, P.gate_m, &d);
    double nx, ny, r = P.gate_m;
    if (j >= 0) {
      const Segment & sg = map.segments()[static_cast<std::size_t>(j)];
      const double L = std::hypot(sg.bx - sg.ax, sg.by - sg.ay);
      nx = -(sg.by - sg.ay) / L;
      ny = (sg.bx - sg.ax) / L;
      r = std::min(P.gate_m, std::abs(nx * (px - sg.ax) + ny * (py - sg.ay)));
    } else {
      nx = 1.0;
      ny = 0.0;
    }
    const double nbx = c * nx + s * ny, nby = -s * nx + c * ny;
    const double var = s0 + nbx * nbx * q.cxx + 2.0 * nbx * nby * q.cxy + nby * nby * q.cyy;
    cost += rho2(r / std::sqrt(var));
  }
  return cost;
}

// Profile of the robust cost along the weakest direction of cov (rules
// kProfileReach and kProfileMoment; see AcquireParams). Widens cov in that
// direction when the profile is wider than the fit says. in_box: the poses
// the search covered (empty: no limit, tracking).
void profile_widen(
  const std::vector<FloorPoint> & points, const LineMap & map, const MatchParams & mp, const MatchResult & fit,
  std::array<double, 9> & cov, const AcquireParams & ap, const std::function<bool(const Pose2 &)> & in_box,
  LocateResult & out)
{
  // Weakest direction: top eigenvector of cov with yaw at L metres per radian.
  const double L = 1.0;
  const double sc[3] = {1.0, 1.0, L};
  double Cz[9];
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < 3; ++b) {
      Cz[3 * a + b] = sc[a] * sc[b] * cov[static_cast<std::size_t>(3 * a + b)];
    }
  }
  double v[3] = {0.577, 0.577, 0.577};
  for (int it = 0; it < 60; ++it) {
    double w[3] = {0, 0, 0};
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        w[a] += Cz[3 * a + b] * v[b];
      }
    }
    const double n = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (!(n > 0.0)) {
      return;
    }
    for (int a = 0; a < 3; ++a) {
      v[a] = w[a] / n;
    }
  }
  double lambda = 0.0;   // v^T Cz v, m^2
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < 3; ++b) {
      lambda += v[a] * Cz[3 * a + b] * v[b];
    }
  }
  out.profile_lambda = lambda;
  if (!(lambda > 0.0) || !std::isfinite(lambda)) {
    return;
  }
  // Pose change per metre of t (t: the coordinate along v).
  const double u[3] = {v[0], v[1], v[2] / L};
  const double h_nom = 1.0 / std::max(std::hypot(u[0], u[1]) / ap.profile_step_m,
      std::abs(u[2]) / ap.profile_step_yaw_rad);
  const int K = std::max(1, ap.profile_max_steps);
  // A flat profile over the whole reach gives (h K)^2 / 3: nothing to learn.
  if (lambda >= (h_nom * K) * (h_nom * K) / 3.0) {
    return;
  }
  const double h = std::min(h_nom, 0.5 * std::sqrt(lambda));
  const int k_max = std::min(4 * K, static_cast<int>(std::ceil(h_nom * K / h)));
  const double scale = std::max(1e-9, fit.cov_scale);
  const double c0 = robust_cost(points, map, fit.pose, mp);
  double sw = 1.0, sk2w = 0.0;   // moment: k = 0 has weight 1
  int reach = 0;
  for (int side = -1; side <= 1; side += 2) {
    for (int k = 1; k <= k_max; ++k) {
      const double t = side * k * h;
      const Pose2 q{fit.pose.x + t * u[0], fit.pose.y + t * u[1], wrap(fit.pose.yaw + t * u[2])};
      if (in_box && !in_box(q)) {
        break;
      }
      const double dc = robust_cost(points, map, q, mp) - c0;
      if (ap.profile_rule == kProfileReach) {
        if (dc / scale > ap.same_chi2) {
          break;
        }
      } else {
        const double e = dc / (2.0 * scale);
        if (e > ap.profile_stop_exponent) {
          break;
        }
        const double w = std::exp(-e);
        sw += w;
        sk2w += static_cast<double>(k) * k * w;
      }
      reach = std::max(reach, k);
    }
  }
  out.profile_steps = reach;
  const double var = ap.profile_rule == kProfileReach ? (reach * h) * (reach * h) / ap.same_chi2 :
    h * h * sk2w / sw;
  out.profile_var = var;
  if (var > ap.profile_widen_ratio * lambda) {
    const double add = var - lambda;
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        cov[static_cast<std::size_t>(3 * a + b)] += add * u[a] * u[b];
      }
    }
    out.profile_widened = true;
  }
}

}  // namespace

bool on_one_ridge(
  const std::vector<FloorPoint> & points, const DistanceField & field, const Pose2 & a, const Pose2 & b,
  double tol_m, double drop)
{
  const double fa = share_on_lines(points, field, a, tol_m), fb = share_on_lines(points, field, b, tol_m);
  const double floor = std::min(fa, fb) - drop;
  const double dyaw = wrap(b.yaw - a.yaw);
  for (int k = 1; k <= 3; ++k) {
    const double t = 0.25 * k;
    const Pose2 m{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), wrap(a.yaw + t * dyaw)};
    if (share_on_lines(points, field, m, tol_m) < floor) {
      return false;
    }
  }
  return true;
}

void DistanceField::build(const std::vector<Segment> & segments, double cell_m, double max_m)
{
  cell_ = std::max(0.002, cell_m);
  inv_cell_ = 1.0 / cell_;
  max_m_ = std::clamp(max_m, 0.01, 0.255);
  nx_ = ny_ = 0;
  for (auto & m : mm_) {
    m.clear();
  }
  if (segments.empty()) {
    return;
  }
  double xmin = 1e18, xmax = -1e18, ymin = 1e18, ymax = -1e18;
  for (const auto & s : segments) {
    xmin = std::min({xmin, s.ax, s.bx});
    xmax = std::max({xmax, s.ax, s.bx});
    ymin = std::min({ymin, s.ay, s.by});
    ymax = std::max({ymax, s.ay, s.by});
  }
  x0_ = xmin - max_m_ - cell_;
  y0_ = ymin - max_m_ - cell_;
  nx_ = static_cast<int>((xmax + max_m_ + cell_ - x0_) * inv_cell_) + 1;
  ny_ = static_cast<int>((ymax + max_m_ + cell_ - y0_) * inv_cell_) + 1;
  const uint8_t far = static_cast<uint8_t>(std::lround(max_m_ * 1000.0));
  for (auto & m : mm_) {
    m.assign(static_cast<std::size_t>(nx_) * ny_, far);
  }
  for (const auto & s : segments) {
    if (s.paint >= kPaintCount) {
      continue;
    }
    auto & m = mm_[s.paint];
    const int cx0 = std::max(0, static_cast<int>((std::min(s.ax, s.bx) - max_m_ - x0_) * inv_cell_));
    const int cx1 = std::min(nx_ - 1, static_cast<int>((std::max(s.ax, s.bx) + max_m_ - x0_) * inv_cell_));
    const int cy0 = std::max(0, static_cast<int>((std::min(s.ay, s.by) - max_m_ - y0_) * inv_cell_));
    const int cy1 = std::min(ny_ - 1, static_cast<int>((std::max(s.ay, s.by) + max_m_ - y0_) * inv_cell_));
    for (int cy = cy0; cy <= cy1; ++cy) {
      const double y = y0_ + (cy + 0.5) * cell_;
      for (int cx = cx0; cx <= cx1; ++cx) {
        const double x = x0_ + (cx + 0.5) * cell_;
        const double d = seg_dist(s, x, y);
        if (d >= max_m_) {
          continue;
        }
        uint8_t & v = m[static_cast<std::size_t>(cy) * nx_ + cx];
        const auto mm = static_cast<uint8_t>(std::lround(d * 1000.0));
        if (mm < v) {
          v = mm;
        }
      }
    }
  }
}

std::size_t support_count(const AcquireParams & ap, std::size_t matched)
{
  const auto share = static_cast<std::size_t>(std::ceil(std::max(0.0, ap.support_share) *
    static_cast<double>(matched) - 1e-9));
  return std::max(ap.support_min_points, share);
}

SupportResult support_covariance(
  const std::vector<FloorPoint> & points, const LineMap & map, const MatchParams & P, const MatchResult & fit,
  std::size_t m)
{
  SupportResult out;
  out.cov = fit.cov;
  // The matcher's last evaluation at fit.pose: association, Huber weight,
  // Jacobian of each matched point, and the weak prior.
  struct Row
  {
    double J[3];
    double wi;
  };
  std::vector<Row> rows;
  rows.reserve(points.size());
  double H[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  H[0] = H[4] = 1.0 / (P.prior_sigma_xy_m * P.prior_sigma_xy_m);
  H[8] = 1.0 / (P.prior_sigma_yaw_rad * P.prior_sigma_yaw_rad);
  const double s0 = P.sigma_floor_m * P.sigma_floor_m;
  const Pose2 & p = fit.pose;
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  for (const auto & q : points) {
    const double px = p.x + c * q.x - s * q.y, py = p.y + s * q.x + c * q.y;
    double d;
    const int j = map.nearest(px, py, q.paint, P.gate_m, &d);
    if (j < 0) {
      continue;
    }
    const Segment & sg = map.segments()[static_cast<std::size_t>(j)];
    double ex = sg.bx - sg.ax, ey = sg.by - sg.ay;
    const double L = std::hypot(ex, ey);
    ex /= L;
    ey /= L;
    const double nx = -ey, ny = ex;
    const double r = nx * (px - sg.ax) + ny * (py - sg.ay);
    const double nbx = c * nx + s * ny, nby = -s * nx + c * ny;
    const double var = s0 + nbx * nbx * q.cxx + 2.0 * nbx * nby * q.cxy + nby * nby * q.cyy;
    const double e = r / std::sqrt(var);
    const double w = std::abs(e) <= P.huber_k ? 1.0 : P.huber_k / std::abs(e);
    Row row{{nx, ny, nx * -(py - p.y) + ny * (px - p.x)}, w / var};
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        H[3 * a + b] += row.wi * row.J[a] * row.J[b];
      }
    }
    rows.push_back(row);
  }
  out.matched = rows.size();
  m = std::min(m, rows.size());
  if (m == 0) {
    return out;
  }
  // The m rows with the most information in the weakest direction of Hd.
  std::vector<std::size_t> order(rows.size());
  std::vector<double> info(rows.size());
  auto pick = [&](const double Hd[9], std::vector<std::size_t> & drop) {
      double v[3];
      smallest_eigenvector(Hd, v);
      double total = 0.0;
      for (std::size_t i = 0; i < rows.size(); ++i) {
        const double jv = rows[i].J[0] * v[0] + rows[i].J[1] * v[1] + rows[i].J[2] * v[2];
        info[i] = rows[i].wi * jv * jv;
        total += info[i];
        order[i] = i;
      }
      std::partial_sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(m), order.end(),
        [&info](std::size_t a, std::size_t b) {return info[a] > info[b];});
      drop.assign(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(m));
      double top = 0.0;
      for (const std::size_t i : drop) {
        top += info[i];
      }
      return total > 0.0 ? top / total : 0.0;
    };
  auto without = [&](const std::vector<std::size_t> & drop, double Hr[9]) {
      std::copy(H, H + 9, Hr);
      for (const std::size_t i : drop) {
        for (int a = 0; a < 3; ++a) {
          for (int b = 0; b < 3; ++b) {
            Hr[3 * a + b] -= rows[i].wi * rows[i].J[a] * rows[i].J[b];
          }
        }
      }
    };
  std::vector<std::size_t> drop;
  double v0[3];
  smallest_eigenvector(H, v0);
  out.top_share = pick(H, drop);
  double Hr[9];
  without(drop, Hr);
  pick(Hr, drop);
  without(drop, Hr);
  double Ci[9];
  if (!inverse3(Hr, Ci)) {
    return out;
  }
  const double scale = fit.cov_scale;
  for (int i = 0; i < 9; ++i) {
    out.cov[static_cast<std::size_t>(i)] = Ci[i] * scale;
  }
  out.left_out = m;
  // sigma in the fit's weakest direction, after / before
  double vb = 0.0, va = 0.0;
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < 3; ++b) {
      vb += v0[a] * fit.cov[static_cast<std::size_t>(3 * a + b)] * v0[b];
      va += v0[a] * out.cov[static_cast<std::size_t>(3 * a + b)] * v0[b];
    }
  }
  out.sigma_ratio = vb > 0.0 ? std::sqrt(std::max(0.0, va) / vb) : 1.0;
  return out;
}

namespace
{

// The support rule on a valid fit: its covariance without the points that
// carry its weakest direction alone (fit.cov replaced; pose unchanged).
void apply_support(
  const std::vector<FloorPoint> & points, const LineMap & map, const MatchParams & mp, const AcquireParams & ap,
  MatchResult & fit, LocateResult & out)
{
  if (!fit.valid || (ap.support_min_points == 0 && !(ap.support_share > 0.0))) {
    return;
  }
  const SupportResult sr = support_covariance(points, map, mp, fit, support_count(ap, fit.matched));
  fit.cov = sr.cov;
  out.support_left_out = sr.left_out;
  out.support_top_share = sr.top_share;
  out.support_sigma_ratio = sr.sigma_ratio;
}

}  // namespace

LocateResult locate(
  const std::vector<FloorPoint> & all_points, const LineMap & map, const DistanceField & field,
  const Pose2 & prior, const Uncertainty & u, const MatchParams & mp, const AcquireParams & ap,
  std::vector<MatchResult> * refined_out, std::vector<SearchSeed> * seeds_out)
{
  // Range limit: the far points are left out of the search and the fit.
  std::vector<FloorPoint> near;
  if (ap.fit_max_x_m > 0.0) {
    near.reserve(all_points.size());
    for (const auto & q : all_points) {
      if (q.x <= ap.fit_max_x_m) {
        near.push_back(q);
      }
    }
  }
  const std::vector<FloorPoint> & points = ap.fit_max_x_m > 0.0 ? near : all_points;
  LocateResult out;
  out.acquisition = u.known && (std::max(u.along, u.across) > ap.tracking_sigma_xy_m ||
    u.yaw > ap.tracking_sigma_yaw_rad);
  if (!out.acquisition) {
    out.fit = match_to_map(points, map, prior, mp);
    if (!out.fit.valid && ap.tracking_first && u.known) {
      // tracking first: the search when the single fit fails
      out.tracking_failed = true;
      out.acquisition = true;
    } else {
      apply_support(points, map, mp, ap, out.fit, out);
      if (out.fit.valid && (ap.profile_rule == kProfileReach || ap.profile_rule == kProfileMoment)) {
        profile_widen(points, map, mp, out.fit, out.fit.cov, ap, {}, out);
      }
      return out;
    }
  }
  out.fit = MatchResult{};
  out.window_along = std::min(ap.window_sigmas * u.along, ap.max_xy_m);
  out.window_across = std::min(ap.window_sigmas * u.across, ap.max_xy_m);
  out.window_yaw = std::min(ap.window_sigmas * u.yaw, ap.max_yaw_rad);
  out.fit.pose = prior;
  out.fit.points = points.size();
  if (points.empty() || map.empty() || field.empty()) {
    out.acquire = "no_fit";
    out.fit.reason = points.empty() ? "no line points in view" : "no map lines";
    return out;
  }
  const std::vector<double> va = axis(out.window_along, ap.step_along_m);
  const std::vector<double> vc = axis(out.window_across, ap.step_across_m);
  const std::vector<double> vy = axis(out.window_yaw, ap.step_yaw_rad);
  const std::size_t na = va.size(), nc = vc.size(), ny = vy.size();
  out.candidates = na * nc * ny;

  // (1) Coarse score of every grid pose on a thinned set of points.
  std::vector<std::size_t> pick;
  const std::size_t n_score = std::min(points.size(), std::max<std::size_t>(1, ap.score_points));
  for (std::size_t i = 0; i < n_score; ++i) {
    pick.push_back(i * points.size() / n_score);
  }
  const double tol2 = ap.score_tolerance_m * ap.score_tolerance_m;
  const double ch = std::cos(prior.yaw), sh = std::sin(prior.yaw);
  std::vector<float> score(out.candidates, 0.0f);
  std::vector<double> rx(pick.size()), ry(pick.size());
  auto idx = [na, nc](std::size_t iy, std::size_t ia, std::size_t ic) {return (iy * na + ia) * nc + ic;};
  for (std::size_t iy = 0; iy < ny; ++iy) {
    const double yaw = prior.yaw + vy[iy];
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (std::size_t k = 0; k < pick.size(); ++k) {
      const FloorPoint & q = points[pick[k]];
      rx[k] = c * q.x - s * q.y;
      ry[k] = s * q.x + c * q.y;
    }
    for (std::size_t ia = 0; ia < na; ++ia) {
      for (std::size_t ic = 0; ic < nc; ++ic) {
        const double px = prior.x + ch * va[ia] - sh * vc[ic];
        const double py = prior.y + sh * va[ia] + ch * vc[ic];
        double sum = 0.0;
        for (std::size_t k = 0; k < pick.size(); ++k) {
          const double d = field.distance(px + rx[k], py + ry[k], points[pick[k]].paint);
          const double d2 = d * d;
          if (d2 < tol2) {
            sum += 1.0 - d2 / tol2;
          }
        }
        score[idx(iy, ia, ic)] = static_cast<float>(sum / static_cast<double>(pick.size()));
      }
    }
  }
  const float best_score = *std::max_element(score.begin(), score.end());

  // Local maxima (plateaus included) at least min_score_ratio of the best.
  struct Seed
  {
    float score;
    Pose2 pose;
  };
  std::vector<Seed> seeds;
  for (std::size_t iy = 0; iy < ny; ++iy) {
    for (std::size_t ia = 0; ia < na; ++ia) {
      for (std::size_t ic = 0; ic < nc; ++ic) {
        const float v = score[idx(iy, ia, ic)];
        if (!(v > 0.0f) || v < ap.min_score_ratio * best_score) {
          continue;
        }
        bool is_max = true;
        for (int dy = -1; dy <= 1 && is_max; ++dy) {
          for (int da = -1; da <= 1 && is_max; ++da) {
            for (int dc = -1; dc <= 1 && is_max; ++dc) {
              const long y2 = static_cast<long>(iy) + dy, a2 = static_cast<long>(ia) + da,
                c2 = static_cast<long>(ic) + dc;
              if ((dy == 0 && da == 0 && dc == 0) || y2 < 0 || a2 < 0 || c2 < 0 ||
                y2 >= static_cast<long>(ny) || a2 >= static_cast<long>(na) || c2 >= static_cast<long>(nc))
              {
                continue;
              }
              if (score[idx(static_cast<std::size_t>(y2), static_cast<std::size_t>(a2),
                static_cast<std::size_t>(c2))] > v)
              {
                is_max = false;
              }
            }
          }
        }
        if (is_max) {
          Pose2 p{prior.x + ch * va[ia] - sh * vc[ic], prior.y + sh * va[ia] + ch * vc[ic],
            wrap(prior.yaw + vy[iy])};
          seeds.push_back({v, p});
        }
      }
    }
  }
  std::stable_sort(seeds.begin(), seeds.end(), [](const Seed & a, const Seed & b) {return a.score > b.score;});
  out.seeds = seeds.size();
  if (seeds_out != nullptr) {
    seeds_out->clear();
    for (const Seed & sd : seeds) {
      seeds_out->push_back({sd.pose, sd.score});
    }
  }

  // (2) Refine the maxima, best first. Every maximum is refined (up to
  // max_refine): a seed next to a wrong solution can still lead to the right
  // one, so no seed is skipped because a solution seems to explain it.
  MatchParams rp = mp;
  rp.max_correction_m = std::max(mp.max_correction_m,
      std::hypot(out.window_along, out.window_across) + 0.5 * std::hypot(ap.step_along_m, ap.step_across_m));
  rp.max_correction_yaw_rad = std::max(mp.max_correction_yaw_rad, out.window_yaw + 0.5 * ap.step_yaw_rad);
  rp.max_rounds = std::max(mp.max_rounds, ap.refine_rounds);
  rp.min_points = std::max(mp.min_points, ap.min_points);
  rp.min_matched_fraction = std::max(mp.min_matched_fraction, ap.min_matched_fraction);
  std::vector<MatchResult> refined;
  for (const Seed & sd : seeds) {
    if (static_cast<int>(refined.size()) >= ap.max_refine) {
      break;
    }
    refined.push_back(match_to_map_from(points, map, sd.pose, prior, rp));
  }
  out.refined = refined.size();
  if (refined_out != nullptr) {
    *refined_out = refined;
  }

  // (3) Distinct solutions that pass, each the best of its cluster.
  auto better = [&prior, &u](const MatchResult & a, const MatchResult & b) {
      const double fa = fraction(a), fb = fraction(b);
      if (std::abs(fa - fb) > 0.02) {
        return fa > fb;
      }
      if (std::abs(a.rms_m - b.rms_m) > 0.002) {
        return a.rms_m < b.rms_m;
      }
      auto near = [&prior, &u](const MatchResult & r) {
          const double dx = r.pose.x - prior.x, dy = r.pose.y - prior.y;
          const double c = std::cos(prior.yaw), s = std::sin(prior.yaw);
          const double al = c * dx + s * dy, ac = -s * dx + c * dy, dyaw = wrap(r.pose.yaw - prior.yaw);
          return al * al / std::max(1e-6, u.along * u.along) + ac * ac / std::max(1e-6, u.across * u.across) +
                 dyaw * dyaw / std::max(1e-8, u.yaw * u.yaw);
        };
      return near(a) < near(b);
    };
  // A solution outside the searched box (plus a step) is not used: the
  // search cannot tell whether another one lies beyond it.
  auto in_box = [&](const Pose2 & p) {
      const double dx = p.x - prior.x, dy = p.y - prior.y;
      const double al = ch * dx + sh * dy, ac = -sh * dx + ch * dy;
      return std::abs(al) <= out.window_along + ap.step_along_m &&
             std::abs(ac) <= out.window_across + ap.step_across_m &&
             std::abs(wrap(p.yaw - prior.yaw)) <= out.window_yaw + ap.step_yaw_rad;
    };
  std::vector<MatchResult> sols;
  for (const auto & r : refined) {
    if (!r.valid || !in_box(r.pose)) {
      continue;
    }
    bool merged = false;
    for (auto & s : sols) {
      double C[9];
      for (int i = 0; i < 9; ++i) {
        C[i] = r.cov[static_cast<std::size_t>(i)] + s.cov[static_cast<std::size_t>(i)];
      }
      const bool close = std::hypot(r.pose.x - s.pose.x, r.pose.y - s.pose.y) < 0.01 &&
        std::abs(wrap(r.pose.yaw - s.pose.yaw)) < 0.3 * M_PI / 180.0;
      if (close || mahalanobis2(r.pose, s.pose, C) <= ap.same_chi2) {
        // One solution: keep the fit that reached the minimum (a fit that ran
        // out of rounds stopped on the slope of a flat valley), then the
        // lower cost.
        if ((r.converged && !s.converged) ||
          (r.converged == s.converged && r.mean_chi2 < s.mean_chi2))
        {
          s = r;
        }
        merged = true;
        break;
      }
    }
    if (!merged) {
      sols.push_back(r);
    }
  }
  out.solutions = sols.size();
  if (sols.empty()) {
    out.acquire = "no_fit";
    // Report the refined fit that came closest.
    const MatchResult * top = nullptr;
    for (const auto & r : refined) {
      if (top == nullptr || fraction(r) > fraction(*top)) {
        top = &r;
      }
    }
    if (top != nullptr) {
      out.fit = *top;
      out.best_fraction = fraction(*top);
    } else {
      out.fit.reason = "no candidate pose in the search window";
    }
    out.fit.valid = false;
    if (out.fit.reason.empty()) {
      out.fit.reason = "no fit in the search window";
    }
    return out;
  }
  // Best: one scan with `better` against the current best (its tolerance
  // bands make it no strict weak ordering, so no sort). Second: the other
  // solution with the highest matched fraction.
  std::size_t ib = 0;
  for (std::size_t i = 1; i < sols.size(); ++i) {
    if (better(sols[i], sols[ib])) {
      ib = i;
    }
  }
  MatchResult best = sols[ib];
  out.best_fraction = fraction(best);
  for (std::size_t i = 0; i < sols.size(); ++i) {
    if (i != ib && fraction(sols[i]) > out.second_fraction) {
      out.second_fraction = fraction(sols[i]);
      out.second_pose = sols[i].pose;
    }
  }
  // Uniqueness. Another solution about as good as the best is either on the
  // same ridge (the fit stays good all the way between them: one solution
  // with a large variance along the ridge, e.g. rotation about the centre of
  // an arc) or a second place; a second place more than ambiguous_across_m
  // across or ambiguous_yaw_rad away is an ambiguity.
  const double c = std::cos(best.pose.yaw), s = std::sin(best.pose.yaw);
  apply_support(points, map, mp, ap, best, out);
  std::array<double, 9> cov = best.cov;
  for (std::size_t i = 0; i < sols.size(); ++i) {
    if (i == ib || fraction(sols[i]) < out.best_fraction - ap.second_fraction) {
      continue;
    }
    const double d[3] = {sols[i].pose.x - best.pose.x, sols[i].pose.y - best.pose.y,
      wrap(sols[i].pose.yaw - best.pose.yaw)};
    const double across = -s * d[0] + c * d[1];
    const bool far = std::abs(across) > ap.ambiguous_across_m || std::abs(d[2]) > ap.ambiguous_yaw_rad;
    if (far && !on_one_ridge(points, field, best.pose, sols[i].pose, ap.ridge_tolerance_m, ap.second_fraction)) {
      out.acquire = "ambiguous";
      out.ambiguous = true;
      out.fit = best;
      out.fit.valid = false;
      char buf[160];
      std::snprintf(buf, sizeof(buf), "ambiguous: two solutions %.3f m across and %.2f deg apart "
        "(matched %.2f and %.2f)", across, d[2] * 180.0 / M_PI, out.best_fraction, fraction(sols[i]));
      out.fit.reason = buf;
      return out;
    }
    out.ridge = out.ridge || far;
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        cov[static_cast<std::size_t>(3 * a + b)] += d[a] * d[b];
      }
    }
  }
  // Profile along the weakest direction: the matcher's covariance is local
  // (one set of point-to-line associations). Where the fit stays as good
  // further out than that covariance says (the valley of rotation about the
  // centre of an arc holds several shallow minima), widen it to the profile.
  if (ap.profile_rule == kProfileReach || ap.profile_rule == kProfileMoment) {
    profile_widen(points, map, mp, best, cov, ap, in_box, out);
  }
  best.cov = cov;
  out.fit = best;
  out.acquire = "ok";
  return out;
}

}  // namespace lane
}  // namespace course_map
