#include "frenet_pursuit_controller/seen_space.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace frenet_pursuit_controller
{

void SeenSpace::configure(double resolution, int window_cells)
{
  res_ = resolution > 0.0 ? resolution : 0.05;
  n_ = std::max(1, window_cells);
  slots_.assign(static_cast<std::size_t>(n_) * static_cast<std::size_t>(n_),
    Slot{kEmpty, kEmpty, -std::numeric_limits<double>::infinity()});
}

void SeenSpace::clear()
{
  std::fill(slots_.begin(), slots_.end(),
    Slot{kEmpty, kEmpty, -std::numeric_limits<double>::infinity()});
}

std::int32_t SeenSpace::cellOf(double v) const
{
  return static_cast<std::int32_t>(std::floor(v / res_));
}

SeenSpace::Slot & SeenSpace::slot(std::int32_t i, std::int32_t j)
{
  const int a = ((i % n_) + n_) % n_;
  const int b = ((j % n_) + n_) % n_;
  return slots_[static_cast<std::size_t>(a) * static_cast<std::size_t>(n_) +
           static_cast<std::size_t>(b)];
}

const SeenSpace::Slot & SeenSpace::slot(std::int32_t i, std::int32_t j) const
{
  const int a = ((i % n_) + n_) % n_;
  const int b = ((j % n_) + n_) % n_;
  return slots_[static_cast<std::size_t>(a) * static_cast<std::size_t>(n_) +
           static_cast<std::size_t>(b)];
}

void SeenSpace::mark(std::int32_t i, std::int32_t j, double t)
{
  Slot & s = slot(i, j);
  if (s.i != i || s.j != j) {
    s = Slot{i, j, t};
  } else if (t > s.t) {
    s.t = t;
  }
}

bool SeenSpace::cellSeen(std::int32_t i, std::int32_t j, double t_now, double memory_s) const
{
  const Slot & s = slot(i, j);
  return s.i == i && s.j == j && s.t >= t_now - memory_s;
}

int SeenSpace::markSegment(double x0, double y0, double x1, double y1, double t)
{
  // Grid traversal (Amanatides and Woo 1987): every cell the segment passes through.
  std::int32_t i = cellOf(x0);
  std::int32_t j = cellOf(y0);
  const std::int32_t i1 = cellOf(x1);
  const std::int32_t j1 = cellOf(y1);
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  const int step_i = dx > 0.0 ? 1 : -1;
  const int step_j = dy > 0.0 ? 1 : -1;
  const double inf = std::numeric_limits<double>::infinity();
  // Parameter (0..1 along the segment) of the next cell boundary in x and in y, and per cell.
  double t_max_i = inf;
  double t_max_j = inf;
  double t_delta_i = inf;
  double t_delta_j = inf;
  if (std::fabs(dx) > 1e-12) {
    const double next = (dx > 0.0 ? (i + 1) : i) * res_;
    t_max_i = (next - x0) / dx;
    t_delta_i = res_ / std::fabs(dx);
  }
  if (std::fabs(dy) > 1e-12) {
    const double next = (dy > 0.0 ? (j + 1) : j) * res_;
    t_max_j = (next - y0) / dy;
    t_delta_j = res_ / std::fabs(dy);
  }
  const int cells = std::abs(i1 - i) + std::abs(j1 - j) + 1;
  int written = 0;
  for (int k = 0; k < cells; ++k) {
    mark(i, j, t);
    ++written;
    if (i == i1 && j == j1) {
      break;
    }
    if (t_max_i < t_max_j) {
      t_max_i += t_delta_i;
      i += step_i;
    } else {
      t_max_j += t_delta_j;
      j += step_j;
    }
  }
  return written;
}

int SeenSpace::markScan(
  const ScanRays & scan, double sx, double sy, double syaw, double max_range, double t)
{
  if (slots_.empty() || !(max_range > 0.0)) {
    return 0;
  }
  const double reach = std::min(max_range, scan.range_max);
  int written = 0;
  for (std::size_t k = 0; k < scan.ranges.size(); ++k) {
    const double r = static_cast<double>(scan.ranges[k]);
    if (std::isnan(r) || r < scan.range_min) {
      continue;   // no return the sensor can measure: nothing seen (-inf, too near)
    }
    // A hit within reach: up to it, its cell included. Nothing in range (+inf, or beyond the
    // sensor's range): up to the reach.
    const double len = r <= reach ? r : reach;
    if (!(len > 0.0)) {
      continue;
    }
    const double a = syaw + scan.angle_min + static_cast<double>(k) * scan.angle_increment;
    written += markSegment(sx, sy, sx + len * std::cos(a), sy + len * std::sin(a), t);
  }
  return written;
}

void SeenSpace::markCircle(double cx, double cy, double radius, double t)
{
  if (slots_.empty()) {
    return;
  }
  const std::int32_t ia = cellOf(cx - radius);
  const std::int32_t ib = cellOf(cx + radius);
  const std::int32_t ja = cellOf(cy - radius);
  const std::int32_t jb = cellOf(cy + radius);
  for (std::int32_t i = ia; i <= ib; ++i) {
    for (std::int32_t j = ja; j <= jb; ++j) {
      const double qx = std::max({i * res_ - cx, 0.0, cx - (i + 1) * res_});
      const double qy = std::max({j * res_ - cy, 0.0, cy - (j + 1) * res_});
      if (qx * qx + qy * qy < radius * radius) {
        mark(i, j, t);
      }
    }
  }
}

template<typename Visit>
bool SeenSpace::forEachPolygonCell(const std::vector<Point2> & polygon, Visit && visit) const
{
  const std::size_t n = polygon.size();
  if (n < 3) {
    return true;
  }
  constexpr double kEps = 1e-9;
  double xmin = std::numeric_limits<double>::infinity();
  double xmax = -xmin;
  for (const auto & p : polygon) {
    xmin = std::min(xmin, p.x);
    xmax = std::max(xmax, p.x);
  }
  // Columns whose x interval overlaps the polygon's by more than a hair (positive area).
  for (std::int32_t i = cellOf(xmin); i * res_ < xmax - kEps; ++i) {
    const double xa = i * res_;
    const double xb = (i + 1) * res_;
    if (xb <= xmin + kEps) {
      continue;
    }
    // The y extent of the polygon within the column: its vertices inside the column and its edges'
    // crossings of the column's two sides.
    double ymin = std::numeric_limits<double>::infinity();
    double ymax = -ymin;
    for (std::size_t k = 0; k < n; ++k) {
      const Point2 & a = polygon[k];
      const Point2 & b = polygon[(k + 1) % n];
      if (a.x >= xa && a.x <= xb) {
        ymin = std::min(ymin, a.y);
        ymax = std::max(ymax, a.y);
      }
      for (const double xl : {xa, xb}) {
        if ((a.x - xl) * (b.x - xl) < 0.0) {
          const double y = a.y + (b.y - a.y) * (xl - a.x) / (b.x - a.x);
          ymin = std::min(ymin, y);
          ymax = std::max(ymax, y);
        }
      }
    }
    if (!(ymax > ymin)) {
      continue;
    }
    for (std::int32_t j = cellOf(ymin); j * res_ < ymax - kEps; ++j) {
      if ((j + 1) * res_ <= ymin + kEps) {
        continue;
      }
      if (!visit(i, j)) {
        return false;
      }
    }
  }
  return true;
}

int SeenSpace::markPolygon(const std::vector<Point2> & polygon, double t)
{
  if (slots_.empty()) {
    return 0;
  }
  int written = 0;
  forEachPolygonCell(polygon, [&](std::int32_t i, std::int32_t j) {
      mark(i, j, t);
      ++written;
      return true;
    });
  return written;
}

bool SeenSpace::polygonSeen(
  const std::vector<Point2> & polygon, double t_now, double memory_s) const
{
  if (slots_.empty() || polygon.size() < 3) {
    return false;
  }
  return forEachPolygonCell(polygon, [&](std::int32_t i, std::int32_t j) {
             return cellSeen(i, j, t_now, memory_s);
           });
}

bool SeenSpace::seen(double x, double y, double t_now, double memory_s) const
{
  return !slots_.empty() && cellSeen(cellOf(x), cellOf(y), t_now, memory_s);
}

bool SeenSpace::circleSeen(
  double cx, double cy, double radius, double t_now, double memory_s) const
{
  if (slots_.empty()) {
    return false;
  }
  const std::int32_t ia = cellOf(cx - radius);
  const std::int32_t ib = cellOf(cx + radius);
  const std::int32_t ja = cellOf(cy - radius);
  const std::int32_t jb = cellOf(cy + radius);
  for (std::int32_t i = ia; i <= ib; ++i) {
    for (std::int32_t j = ja; j <= jb; ++j) {
      const double qx = std::max({i * res_ - cx, 0.0, cx - (i + 1) * res_});
      const double qy = std::max({j * res_ - cy, 0.0, cy - (j + 1) * res_});
      if (qx * qx + qy * qy < radius * radius && !cellSeen(i, j, t_now, memory_s)) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace frenet_pursuit_controller
