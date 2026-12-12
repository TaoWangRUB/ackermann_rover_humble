#include "course_map/rigid_fit_2d.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace course_map
{

namespace
{

double distance(const Point2 & a, const Point2 & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

double error_of(const Transform2 & t, const Correspondence & c)
{
  return distance(t.apply(c.map), c.course);
}

double largest_baseline(const std::vector<Correspondence> & points, const std::vector<std::size_t> & idx)
{
  double best = 0.0;
  for (std::size_t a = 0; a < idx.size(); ++a) {
    for (std::size_t b = a + 1; b < idx.size(); ++b) {
      best = std::max(best, distance(points[idx[a]].course, points[idx[b]].course));
    }
  }
  return best;
}

std::vector<Correspondence> subset(const std::vector<Correspondence> & points, const std::vector<std::size_t> & idx)
{
  std::vector<Correspondence> out;
  out.reserve(idx.size());
  for (std::size_t i : idx) {
    out.push_back(points[i]);
  }
  return out;
}

std::vector<std::size_t> inliers_of(
  const Transform2 & t, const std::vector<Correspondence> & points, double threshold)
{
  std::vector<std::size_t> out;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (error_of(t, points[i]) <= threshold) {
      out.push_back(i);
    }
  }
  return out;
}

double rms_of(const Transform2 & t, const std::vector<Correspondence> & points, const std::vector<std::size_t> & idx)
{
  if (idx.empty()) {
    return 0.0;
  }
  double sum = 0.0;
  for (std::size_t i : idx) {
    const double e = error_of(t, points[i]);
    sum += e * e;
  }
  return std::sqrt(sum / static_cast<double>(idx.size()));
}

std::string format(const char * fmt, double a, double b)
{
  char buf[160];
  std::snprintf(buf, sizeof(buf), fmt, a, b);
  return buf;
}

}  // namespace

std::vector<Correspondence> match_known(
  const std::map<int, Point2> & known, const std::vector<Landmark> & landmarks,
  std::vector<int> * unknown)
{
  std::vector<Correspondence> out;
  for (const auto & l : landmarks) {
    const auto it = known.find(l.id);
    if (it == known.end()) {
      if (unknown) {
        unknown->push_back(l.id);
      }
      continue;
    }
    out.push_back(Correspondence{l.id, it->second, l.map});
  }
  std::sort(out.begin(), out.end(),
    [](const Correspondence & a, const Correspondence & b) {return a.id < b.id;});
  if (unknown) {
    std::sort(unknown->begin(), unknown->end());
  }
  return out;
}

Point2 Transform2::apply(const Point2 & p) const
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return Point2{c * p.x - s * p.y + x, s * p.x + c * p.y + y};
}

Transform2 fit_least_squares(const std::vector<Correspondence> & points)
{
  Transform2 t;
  if (points.empty()) {
    return t;
  }
  const double n = static_cast<double>(points.size());
  Point2 cm;
  Point2 cc;
  for (const auto & p : points) {
    cm.x += p.map.x;
    cm.y += p.map.y;
    cc.x += p.course.x;
    cc.y += p.course.y;
  }
  cm.x /= n;
  cm.y /= n;
  cc.x /= n;
  cc.y /= n;

  // Rotation that best maps the centred map points onto the centred course
  // points (2D Kabsch): yaw = atan2(sum of cross products, sum of dot products).
  double dot = 0.0;
  double cross = 0.0;
  for (const auto & p : points) {
    const double mx = p.map.x - cm.x;
    const double my = p.map.y - cm.y;
    const double kx = p.course.x - cc.x;
    const double ky = p.course.y - cc.y;
    dot += mx * kx + my * ky;
    cross += mx * ky - my * kx;
  }
  t.yaw = std::atan2(cross, dot);
  const double c = std::cos(t.yaw);
  const double s = std::sin(t.yaw);
  t.x = cc.x - (c * cm.x - s * cm.y);
  t.y = cc.y - (s * cm.x + c * cm.y);
  return t;
}

FitResult fit_course_to_map(const std::vector<Correspondence> & points, const FitOptions & options)
{
  FitResult r;
  const std::size_t need = std::max<std::size_t>(2, options.min_markers);
  if (points.size() < need) {
    r.reason = "known markers seen: " + std::to_string(points.size()) + ", need " + std::to_string(need);
    for (const auto & p : points) {
      r.rejected_ids.push_back(p.id);
    }
    return r;
  }

  std::vector<std::size_t> all(points.size());
  for (std::size_t i = 0; i < all.size(); ++i) {
    all[i] = i;
  }

  // 1. Pair proposals, each refitted on the markers that agree with it.
  //    Ranking: a set that passes the checks before one that does not, then
  //    more markers, then lower RMS. So markers with a common bias (far ones
  //    seen from one place) cannot outvote fewer accurate ones by number alone.
  struct Candidate
  {
    std::vector<std::size_t> used;
    Transform2 t;
    double rms{0.0};
    double baseline{0.0};
    bool passes{false};
  };
  bool any_pair = false;
  bool have_best = false;
  Candidate best;
  for (std::size_t i = 0; i < points.size(); ++i) {
    for (std::size_t j = i + 1; j < points.size(); ++j) {
      if (distance(points[i].course, points[j].course) < options.min_baseline_m) {
        continue;
      }
      any_pair = true;
      Candidate c;
      c.used = inliers_of(fit_least_squares({points[i], points[j]}), points, options.inlier_threshold_m);
      if (c.used.size() < 2) {
        continue;
      }
      // 2. Least-squares refit on the agreeing markers; one more pass in case
      //    the refit moves a marker across the inlier threshold.
      c.t = fit_least_squares(subset(points, c.used));
      for (int pass = 0; pass < 2; ++pass) {
        auto again = inliers_of(c.t, points, options.inlier_threshold_m);
        if (again.size() < 2 || again == c.used) {
          break;
        }
        c.used = again;
        c.t = fit_least_squares(subset(points, c.used));
      }
      // 3. While the set fails the RMS check, drop its worst marker: a marker
      //    a few centimetres off must not take the accurate ones down with it.
      auto evaluate = [&]() {
          c.rms = rms_of(c.t, points, c.used);
          c.baseline = largest_baseline(points, c.used);
          c.passes = c.used.size() >= need && c.baseline >= options.min_baseline_m &&
            c.rms <= options.max_rms_m;
        };
      evaluate();
      while (!c.passes && c.rms > options.max_rms_m && c.used.size() > need) {
        std::size_t worst = 0;
        for (std::size_t k = 1; k < c.used.size(); ++k) {
          if (error_of(c.t, points[c.used[k]]) > error_of(c.t, points[c.used[worst]])) {
            worst = k;
          }
        }
        c.used.erase(c.used.begin() + static_cast<std::ptrdiff_t>(worst));
        c.t = fit_least_squares(subset(points, c.used));
        evaluate();
      }
      const bool better = !have_best ||
        (c.passes != best.passes ? c.passes :
        (c.used.size() != best.used.size() ? c.used.size() > best.used.size() : c.rms < best.rms));
      if (better) {
        best = c;
        have_best = true;
      }
    }
  }

  if (!any_pair) {
    r.transform = fit_least_squares(points);
    r.rms_m = rms_of(r.transform, points, all);
    r.baseline_m = largest_baseline(points, all);
    r.reason = format("markers too close: baseline %.2f m < %.2f m", r.baseline_m, options.min_baseline_m);
    for (const auto & p : points) {
      r.rejected_ids.push_back(p.id);
    }
    return r;
  }
  if (!have_best) {
    r.transform = fit_least_squares(points);
    r.rms_m = rms_of(r.transform, points, all);
    r.baseline_m = largest_baseline(points, all);
    r.reason = format("markers disagree: no two agree within %.2f m (RMS of all %.3f m)",
      options.inlier_threshold_m, r.rms_m);
    for (const auto & p : points) {
      r.rejected_ids.push_back(p.id);
    }
    return r;
  }

  const std::vector<std::size_t> & used = best.used;
  const Transform2 t = best.t;

  // 4. Validity.
  r.transform = t;
  r.rms_m = rms_of(t, points, used);
  r.baseline_m = largest_baseline(points, used);
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (std::find(used.begin(), used.end(), i) != used.end()) {
      r.used_ids.push_back(points[i].id);
      r.max_error_m = std::max(r.max_error_m, error_of(t, points[i]));
    } else {
      r.rejected_ids.push_back(points[i].id);
    }
  }

  if (used.size() < need) {
    r.reason = "markers that agree: " + std::to_string(used.size()) + ", need " + std::to_string(need);
  } else if (r.baseline_m < options.min_baseline_m) {
    r.reason = format("markers too close: baseline %.2f m < %.2f m", r.baseline_m, options.min_baseline_m);
  } else if (r.rms_m > options.max_rms_m) {
    r.reason = format("residual too large: RMS %.3f m > %.3f m", r.rms_m, options.max_rms_m);
  } else {
    r.valid = true;
  }
  return r;
}

}  // namespace course_map
