#include "frenet_pursuit_controller/lane_corridor.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace frenet_pursuit_controller
{

namespace
{

constexpr double kInf = std::numeric_limits<double>::infinity();

/// Reads nested lists of numbers, character by character.
class ListReader
{
public:
  explicit ListReader(const std::string & text)
  : text_(text) {}

  bool eat(char c)
  {
    skipSpace();
    if (i_ < text_.size() && text_[i_] == c) {
      ++i_;
      return true;
    }
    return false;
  }

  bool number(double * value)
  {
    skipSpace();
    const char * begin = text_.c_str() + i_;
    char * end = nullptr;
    *value = std::strtod(begin, &end);
    if (end == begin) {
      return false;
    }
    i_ += static_cast<std::size_t>(end - begin);
    return std::isfinite(*value);
  }

  bool atEnd()
  {
    skipSpace();
    return i_ >= text_.size();
  }

  std::string where() const {return " at character " + std::to_string(i_ + 1);}

private:
  void skipSpace()
  {
    while (i_ < text_.size() && std::isspace(static_cast<unsigned char>(text_[i_]))) {
      ++i_;
    }
  }

  const std::string & text_;
  std::size_t i_{0};
};

}  // namespace

std::string parsePolygons(const std::string & text, std::vector<std::vector<Point2>> * polygons)
{
  polygons->clear();
  ListReader in(text);
  if (in.atEnd()) {
    return "";
  }
  if (!in.eat('[')) {
    return "expected '['" + in.where();
  }
  if (in.eat(']')) {
    return in.atEnd() ? "" : "text after the closing ']'" + in.where();
  }
  std::vector<std::vector<Point2>> out;
  do {
    if (!in.eat('[')) {
      return "expected '[' opening a polygon" + in.where();
    }
    std::vector<Point2> polygon;
    if (!in.eat(']')) {
      do {
        Point2 p;
        if (!in.eat('[')) {
          return "expected '[' opening a point" + in.where();
        }
        if (!in.number(&p.x)) {
          return "expected a number" + in.where();
        }
        if (!in.eat(',')) {
          return "expected ',' between x and y" + in.where();
        }
        if (!in.number(&p.y)) {
          return "expected a number" + in.where();
        }
        if (!in.eat(']')) {
          return "expected ']' closing a point" + in.where();
        }
        polygon.push_back(p);
      } while (in.eat(','));
      if (!in.eat(']')) {
        return "expected ']' closing a polygon" + in.where();
      }
    }
    if (polygon.size() < 3) {
      return "polygon " + std::to_string(out.size() + 1) + " has fewer than 3 points";
    }
    out.push_back(std::move(polygon));
  } while (in.eat(','));
  if (!in.eat(']')) {
    return "expected ']' closing the list" + in.where();
  }
  if (!in.atEnd()) {
    return "text after the closing ']'" + in.where();
  }
  *polygons = std::move(out);
  return "";
}

bool pointInPolygon(const std::vector<Point2> & polygon, double x, double y)
{
  bool inside = false;
  const std::size_t n = polygon.size();
  for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
    const Point2 & a = polygon[i];
    const Point2 & b = polygon[j];
    if ((a.y > y) != (b.y > y) && x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) {
      inside = !inside;
    }
  }
  return inside;
}

void LaneCorridor::clear()
{
  params_ = LaneBorrowParams{};
  active_ = false;
  borrow_on_path_ = false;
  inner_own_ = 0.0;
  inner_far_ = 0.0;
  no_borrow_.clear();
}

std::string laneGeometryProblem(const LaneBorrowParams & params)
{
  if (params.lane_width_m <= 0.0) {
    return "no lane width (lane_width_m is 0 or less)";
  }
  if (params.lateral_sample_step_m <= 0.0) {
    return "lateral_sample_step_m is 0 or less";
  }
  const double inner_own = 0.5 * params.lane_width_m - 0.5 * std::max(0.0, params.line_width_m) -
    params.line_margin_m;
  if (inner_own <= params.outline_half_width_m) {
    char text[160];
    std::snprintf(text, sizeof(text), "the body (half width %.3f m) does not fit between the own "
      "lane's lines (%.3f m from the lane centre, margin included)",
      params.outline_half_width_m, inner_own);
    return text;
  }
  return "";
}

void LaneCorridor::build(
  const ReferenceLine & ref, const LaneBorrowParams & params, bool borrow_on_path)
{
  clear();
  params_ = params;
  borrow_on_path_ = borrow_on_path;
  if (!params.enabled || !ref.valid() || !laneGeometryProblem(params).empty()) {
    return;
  }
  const double half_line = 0.5 * std::max(0.0, params.line_width_m);
  inner_own_ = 0.5 * params.lane_width_m - half_line - params.line_margin_m;
  inner_far_ = 1.5 * params.lane_width_m - half_line - params.line_margin_m;
  active_ = true;

  std::vector<std::pair<double, double>> runs;
  if (!borrow_on_path) {
    runs.push_back({-kInf, kInf});
  } else {
    // Bounding boxes first: most table points are far from every zone.
    struct Box
    {
      double x0, y0, x1, y1;
    };
    std::vector<Box> boxes;
    for (const auto & poly : params.no_borrow_zones) {
      Box b{kInf, kInf, -kInf, -kInf};
      for (const Point2 & p : poly) {
        b.x0 = std::min(b.x0, p.x);
        b.y0 = std::min(b.y0, p.y);
        b.x1 = std::max(b.x1, p.x);
        b.y1 = std::max(b.y1, p.y);
      }
      boxes.push_back(b);
    }
    const auto in_zone = [&](double x, double y) {
        for (std::size_t i = 0; i < boxes.size(); ++i) {
          const Box & b = boxes[i];
          if (x >= b.x0 && x <= b.x1 && y >= b.y0 && y <= b.y1 &&
            pointInPolygon(params.no_borrow_zones[i], x, y))
          {
            return true;
          }
        }
        return false;
      };
    // Stations of the reference line inside a zone, as runs of table points.
    const auto & table = ref.table();
    bool inside_prev = false;
    double from = 0.0;
    double s_prev = 0.0;
    for (const RefPoint & r : table) {
      const bool inside = in_zone(r.x, r.y);
      if (inside && !inside_prev) {
        from = r.s;
      } else if (!inside && inside_prev) {
        runs.push_back({from, s_prev});
      }
      inside_prev = inside;
      s_prev = r.s;
    }
    if (inside_prev) {
      runs.push_back({from, kInf});
    }
    const double margin = std::max(0.0, params.borrow_zone_margin_m);
    for (auto & run : runs) {
      run.first -= margin;
      run.second += margin;
    }
    runs.push_back({ref.length() - std::max(0.0, params.no_borrow_before_path_end_m), kInf});
  }
  std::sort(runs.begin(), runs.end());
  for (const auto & run : runs) {
    if (!no_borrow_.empty() && run.first <= no_borrow_.back().second) {
      no_borrow_.back().second = std::max(no_borrow_.back().second, run.second);
    } else {
      no_borrow_.push_back(run);
    }
  }
}

bool LaneCorridor::borrowAllowed(double s) const
{
  if (!active_ || !borrow_on_path_) {
    return false;
  }
  // The first interval starting after s; the one before it may cover s.
  const auto it = std::upper_bound(no_borrow_.begin(), no_borrow_.end(), s,
      [](double v, const std::pair<double, double> & iv) {return v < iv.first;});
  if (it == no_borrow_.begin()) {
    return true;
  }
  return s > std::prev(it)->second;
}

double LaneCorridor::outlineMin(double s, bool allow_borrow) const
{
  if (!params_.oncoming_left && allow_borrow && borrowAllowed(s)) {
    return -inner_far_;
  }
  return -inner_own_;
}

double LaneCorridor::outlineMax(double s, bool allow_borrow) const
{
  if (params_.oncoming_left && allow_borrow && borrowAllowed(s)) {
    return inner_far_;
  }
  return inner_own_;
}

bool LaneCorridor::corners(
  const ReferenceLine & ref, double s, double d, double dd, CornerOffset out[4]) const
{
  const RefPoint r = ref.at(s);
  const double k = r.kappa;
  // base_link must lie on the near side of the reference's centre of curvature.
  const double q0 = 1.0 - k * d;
  if (q0 < 0.05) {
    return false;
  }
  // The body's heading relative to the reference tangent (as frenetHeadingOffset).
  const double den = std::hypot(q0, dd);
  const double c = q0 / den;
  const double sn = dd / den;
  const double ct = std::cos(r.theta);
  const double st = std::sin(r.theta);
  const double front = params_.outline_front_m;
  const double rear = params_.outline_rear_m;
  const double half = params_.outline_half_width_m;
  const double lx[4] = {front, front, -rear, -rear};
  const double ly[4] = {half, -half, half, -half};
  for (int i = 0; i < 4; ++i) {
    // The corner in the tangent frame of r (x along the reference, y to the left).
    const double a = lx[i] * c - ly[i] * sn;
    const double cr = d + lx[i] * sn + ly[i] * c;
    const double q = 1.0 - k * cr;
    if (q < 0.05) {
      return false;
    }
    // Its station on the circle of the local curvature (to first order).
    const double s_est = s + a / q;
    // The corner's position, and its offset from the reference point at that station
    // with the circle of the curvature there.
    const double px = r.x + a * ct - cr * st;
    const double py = r.y + a * st + cr * ct;
    const RefPoint rc = ref.at(s_est);
    const double cc = std::cos(rc.theta);
    const double sc = std::sin(rc.theta);
    const double ex = px - rc.x;
    const double ey = py - rc.y;
    const double along = ex * cc + ey * sc;
    const double across = -ex * sc + ey * cc;
    const double kc = rc.kappa;
    const double qc = 1.0 - kc * across;
    if (qc < 0.05) {
      return false;
    }
    out[i].d = (2.0 * across - kc * (across * across + along * along)) /
      (1.0 + std::sqrt(kc * kc * along * along + qc * qc));
    out[i].s = s_est + along / qc;
  }
  return true;
}

bool LaneCorridor::contains(
  const ReferenceLine & ref, double s, double d, double dd, bool allow_borrow) const
{
  if (!active_) {
    return false;
  }
  CornerOffset c[4];
  if (!corners(ref, s, d, dd, c)) {
    return false;
  }
  for (int i = 0; i < 4; ++i) {
    const bool borrow = allow_borrow && borrowAllowed(c[i].s);
    const double lo = (!params_.oncoming_left && borrow) ? -inner_far_ : -inner_own_;
    const double hi = (params_.oncoming_left && borrow) ? inner_far_ : inner_own_;
    if (c[i].d < lo || c[i].d > hi) {
      return false;
    }
  }
  return true;
}

double LaneCorridor::excess(
  const ReferenceLine & ref, double s, double d, double dd, bool allow_borrow) const
{
  CornerOffset c[4];
  if (!active_ || !corners(ref, s, d, dd, c)) {
    return std::numeric_limits<double>::infinity();
  }
  double out = 0.0;
  for (int i = 0; i < 4; ++i) {
    const bool borrow = allow_borrow && borrowAllowed(c[i].s);
    const double lo = (!params_.oncoming_left && borrow) ? -inner_far_ : -inner_own_;
    const double hi = (params_.oncoming_left && borrow) ? inner_far_ : inner_own_;
    out = std::max(out, std::max(lo - c[i].d, c[i].d - hi));
  }
  return out;
}

std::vector<std::pair<int, double>> LaneCorridor::endOffsets(
  const ReferenceLine & ref, double s) const
{
  std::vector<std::pair<int, double>> out{{0, 0.0}};
  if (!active_) {
    return out;
  }
  const double step = params_.lateral_sample_step_m;
  const int k_max = static_cast<int>(std::ceil((inner_far_ + 0.5) / step));
  for (int k = 1; k <= k_max && contains(ref, s, k * step, 0.0); ++k) {
    out.push_back({k, k * step});
  }
  for (int k = -1; k >= -k_max && contains(ref, s, k * step, 0.0); --k) {
    out.push_back({k, k * step});
  }
  std::sort(out.begin(), out.end());
  return out;
}

std::pair<double, double> LaneCorridor::baseBounds(
  const ReferenceLine & ref, double s, bool allow_borrow) const
{
  if (!active_ || !contains(ref, s, 0.0, 0.0, allow_borrow)) {
    return {0.0, 0.0};
  }
  const auto edge = [&](double outside) {
      double in = 0.0;
      double out = outside;
      for (int i = 0; i < 30; ++i) {
        const double mid = 0.5 * (in + out);
        if (contains(ref, s, mid, 0.0, allow_borrow)) {
          in = mid;
        } else {
          out = mid;
        }
      }
      return in;
    };
  const double reach = inner_far_ + 0.5;
  return {edge(-reach), edge(reach)};
}

}  // namespace frenet_pursuit_controller
