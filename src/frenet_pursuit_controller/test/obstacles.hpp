// Test fixtures: boxes on the course, the lethal cells a costmap would hold for them, and
// distances between the rover's body and the boxes.
//
// The costmap model: cells of 0.05 m with the origin on a multiple of the resolution (as the
// local costmap); a cell is lethal when its square overlaps a box. The collision check is the
// costmaps' footprint as the stack sets it (nav2_params.yaml): the body outline grown by
// footprint_padding on every side, a rectangle around base_link, checked as Nav2 checks it
// (FootprintCollisionChecker::footprintCost: the cells along each edge from one vertex's cell to
// the next, nav2_util::LineIterator; the inside is not looked at). The true overlap of that
// rectangle with the lethal cells' squares is kept apart (footprintClearance) for the checks of
// the tests. The 0.22 m circle the stack used before (robot_radius) stays as circleHits.
#ifndef FRENET_PURSUIT_CONTROLLER__TEST__OBSTACLES_HPP_
#define FRENET_PURSUIT_CONTROLLER__TEST__OBSTACLES_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <vector>

#include "frenet_pursuit_controller/reference_line.hpp"

namespace obstacles
{

using frenet_pursuit_controller::Point2;
using frenet_pursuit_controller::Pose2;

/// Rover outline from base_link (course_map/geometry.py, from the URDF).
constexpr double kFront = 0.237;
constexpr double kRear = 0.066;
constexpr double kHalfWidth = 0.087;
/// The costmaps' footprint radius before the outline (nav2_params.yaml robot_radius until
/// 2026-12-11); kept for the comparisons with the circle.
constexpr double kRobotRadius = 0.22;
/// The costmaps' footprint_padding (nav2_params.yaml; the plugin test checks the file against it).
/// FOOTPRINT_PADDING in the environment changes it for runs by hand.
inline double footprintPadding()
{
  static const double v = std::getenv("FOOTPRINT_PADDING") ?
    std::atof(std::getenv("FOOTPRINT_PADDING")) : 0.05;
  return v;
}

/// The footprint: the outline grown by the padding plus extra (the band: extra = the pass
/// clearance, as the plugin pads the costmap's footprint with padFootprint). Front, rear and half
/// width from base_link.
struct Footprint
{
  double front{0.0}, rear{0.0}, half_width{0.0};
};

inline Footprint footprint(double extra = 0.0)
{
  const double m = footprintPadding() + extra;
  return Footprint{kFront + m, kRear + m, kHalfWidth + m};
}

/// The footprint's circumscribed radius (the plugin's view radius: its farthest vertex).
inline double circumscribedRadius(const Footprint & f = footprint())
{
  return std::hypot(std::max(f.front, f.rear), f.half_width);
}

/// Oriented rectangle: centre, heading of its length, half length, half width.
struct Rect
{
  double cx{0.0}, cy{0.0}, yaw{0.0}, hl{0.0}, hw{0.0};

  std::array<Point2, 4> corners() const
  {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double lx[4] = {hl, hl, -hl, -hl};
    const double ly[4] = {hw, -hw, -hw, hw};
    std::array<Point2, 4> out;
    for (int i = 0; i < 4; ++i) {
      out[i] = {cx + c * lx[i] - s * ly[i], cy + s * lx[i] + c * ly[i]};
    }
    return out;
  }
};

inline Rect box(double cx, double cy, double yaw, double length, double width)
{
  return Rect{cx, cy, yaw, 0.5 * length, 0.5 * width};
}

/// The footprint as an oriented rectangle with base_link at pose p.
inline Rect footprintRect(const Pose2 & p, const Footprint & f = footprint())
{
  const double off = 0.5 * (f.front - f.rear);
  return Rect{p.x + off * std::cos(p.yaw), p.y + off * std::sin(p.yaw), p.yaw,
    0.5 * (f.front + f.rear), f.half_width};
}

/// The footprint's vertices in the order of the parameter file (front left, front right, rear
/// right, rear left) with base_link at (x, y, yaw).
inline std::array<Point2, 4> footprintVertices(
  double x, double y, double yaw, const Footprint & f = footprint())
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double px[4] = {f.front, f.front, -f.rear, -f.rear};
  const double py[4] = {f.half_width, -f.half_width, -f.half_width, f.half_width};
  std::array<Point2, 4> out;
  for (int i = 0; i < 4; ++i) {
    out[i] = {x + c * px[i] - s * py[i], y + s * px[i] + c * py[i]};
  }
  return out;
}

/// nav2_util::LineIterator (Bresenham between two cells), as FootprintCollisionChecker::lineCost
/// walks an edge: calls visit(i, j) for every cell from (x0, y0) to (x1, y1) inclusive; stops when
/// visit returns true and returns true then.
template<typename Visit>
bool lineCells(int x0, int y0, int x1, int y1, Visit visit)
{
  const int dx = std::abs(x1 - x0);
  const int dy = std::abs(y1 - y0);
  int xinc1 = x1 >= x0 ? 1 : -1;
  int xinc2 = xinc1;
  int yinc1 = y1 >= y0 ? 1 : -1;
  int yinc2 = yinc1;
  int den, num, numadd, numpixels;
  if (dx >= dy) {
    xinc1 = 0;
    yinc2 = 0;
    den = dx;
    num = dx / 2;
    numadd = dy;
    numpixels = dx;
  } else {
    xinc2 = 0;
    yinc1 = 0;
    den = dy;
    num = dy / 2;
    numadd = dx;
    numpixels = dy;
  }
  int x = x0;
  int y = y0;
  for (int k = 0; k <= numpixels; ++k) {
    if (visit(x, y)) {
      return true;
    }
    num += numadd;
    if (num >= den) {
      num -= den;
      x += xinc1;
      y += yinc1;
    }
    x += xinc2;
    y += yinc2;
  }
  return false;
}

/// The rover's body with base_link at pose p.
inline Rect body(const Pose2 & p)
{
  const double off = 0.5 * (kFront - kRear);
  return Rect{p.x + off * std::cos(p.yaw), p.y + off * std::sin(p.yaw), p.yaw,
    0.5 * (kFront + kRear), kHalfWidth};
}

inline double pointSegmentDistance(const Point2 & p, const Point2 & a, const Point2 & b)
{
  const double vx = b.x - a.x;
  const double vy = b.y - a.y;
  const double l2 = vx * vx + vy * vy;
  double t = l2 > 0.0 ? ((p.x - a.x) * vx + (p.y - a.y) * vy) / l2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  return std::hypot(p.x - (a.x + t * vx), p.y - (a.y + t * vy));
}

/// True if the rectangles overlap (separating axes); touching is not overlapping.
inline bool overlap(const Rect & a, const Rect & b)
{
  const auto ca = a.corners();
  const auto cb = b.corners();
  for (const Rect * r : {&a, &b}) {
    for (int k = 0; k < 2; ++k) {
      const double ang = r->yaw + k * M_PI / 2.0;
      const double ux = std::cos(ang);
      const double uy = std::sin(ang);
      double a0 = 1e18, a1 = -1e18, b0 = 1e18, b1 = -1e18;
      for (int i = 0; i < 4; ++i) {
        const double pa = ca[i].x * ux + ca[i].y * uy;
        const double pb = cb[i].x * ux + cb[i].y * uy;
        a0 = std::min(a0, pa);
        a1 = std::max(a1, pa);
        b0 = std::min(b0, pb);
        b1 = std::max(b1, pb);
      }
      if (a1 <= b0 + 1e-9 || b1 <= a0 + 1e-9) {
        return false;
      }
    }
  }
  return true;
}

/// Distance between two rectangles, 0 when they overlap.
inline double distance(const Rect & a, const Rect & b)
{
  if (overlap(a, b)) {
    return 0.0;
  }
  const auto ca = a.corners();
  const auto cb = b.corners();
  double d = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      d = std::min(d, pointSegmentDistance(ca[i], cb[j], cb[(j + 1) % 4]));
      d = std::min(d, pointSegmentDistance(cb[i], ca[j], ca[(j + 1) % 4]));
    }
  }
  return d;
}

/// The lethal cells of a costmap over the area [x0, x1] x [y0, y1].
class Grid
{
public:
  Grid(double x0, double y0, double x1, double y1, double res = 0.05)
  : res_(res),
    i0_(static_cast<int>(std::floor(x0 / res))),
    j0_(static_cast<int>(std::floor(y0 / res))),
    ni_(static_cast<int>(std::ceil(x1 / res)) - i0_),
    nj_(static_cast<int>(std::ceil(y1 / res)) - j0_),
    cells_(static_cast<std::size_t>(ni_) * static_cast<std::size_t>(nj_), 0)
  {
  }

  /// Marks every cell whose square overlaps the box.
  void add(const Rect & b)
  {
    const auto c = b.corners();
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    for (const auto & p : c) {
      x0 = std::min(x0, p.x);
      y0 = std::min(y0, p.y);
      x1 = std::max(x1, p.x);
      y1 = std::max(y1, p.y);
    }
    for (int i = static_cast<int>(std::floor(x0 / res_)); i * res_ < x1; ++i) {
      for (int j = static_cast<int>(std::floor(y0 / res_)); j * res_ < y1; ++j) {
        const Rect cell{(i + 0.5) * res_, (j + 0.5) * res_, 0.0, 0.5 * res_, 0.5 * res_};
        if (inside(i, j) && overlap(cell, b)) {
          cells_[index(i, j)] = 1;
        }
      }
    }
  }

  /// Marks the cell the point lies in (a scan's hit, as the costmap's obstacle layer marks it).
  void markPoint(double x, double y)
  {
    const int i = static_cast<int>(std::floor(x / res_));
    const int j = static_cast<int>(std::floor(y / res_));
    if (inside(i, j)) {
      cells_[index(i, j)] = 1;
    }
  }

  void clear() {std::fill(cells_.begin(), cells_.end(), 0);}

  /// Clears the cell the point lies in (the obstacle layer's ray tracing).
  void clearPoint(double x, double y)
  {
    const int i = static_cast<int>(std::floor(x / res_));
    const int j = static_cast<int>(std::floor(y / res_));
    if (inside(i, j)) {
      cells_[index(i, j)] = 0;
    }
  }

  /// Whether a cell whose square overlaps the box is lethal.
  bool anyLethalIn(const Rect & b) const
  {
    const auto c = b.corners();
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    for (const auto & p : c) {
      x0 = std::min(x0, p.x);
      y0 = std::min(y0, p.y);
      x1 = std::max(x1, p.x);
      y1 = std::max(y1, p.y);
    }
    for (int i = static_cast<int>(std::floor(x0 / res_)); i * res_ < x1; ++i) {
      for (int j = static_cast<int>(std::floor(y0 / res_)); j * res_ < y1; ++j) {
        const Rect cell{(i + 0.5) * res_, (j + 0.5) * res_, 0.0, 0.5 * res_, 0.5 * res_};
        if (lethal(i, j) && overlap(cell, b)) {
          return true;
        }
      }
    }
    return false;
  }

  /// Clears every cell whose square overlaps the box (a box taken away, its cells cleared as the
  /// obstacle layer's ray tracing clears them once the sensor sees through).
  void remove(const Rect & b)
  {
    const auto c = b.corners();
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    for (const auto & p : c) {
      x0 = std::min(x0, p.x);
      y0 = std::min(y0, p.y);
      x1 = std::max(x1, p.x);
      y1 = std::max(y1, p.y);
    }
    for (int i = static_cast<int>(std::floor(x0 / res_)); i * res_ < x1; ++i) {
      for (int j = static_cast<int>(std::floor(y0 / res_)); j * res_ < y1; ++j) {
        const Rect cell{(i + 0.5) * res_, (j + 0.5) * res_, 0.0, 0.5 * res_, 0.5 * res_};
        if (inside(i, j) && overlap(cell, b)) {
          cells_[index(i, j)] = 0;
        }
      }
    }
  }

  bool lethal(int i, int j) const {return inside(i, j) && cells_[index(i, j)] != 0;}

  /// Smallest distance from (x, y) to the square of a lethal cell within reach, else +inf.
  double distanceToLethal(double x, double y, double reach) const
  {
    double best = std::numeric_limits<double>::infinity();
    const int ia = static_cast<int>(std::floor((x - reach) / res_));
    const int ib = static_cast<int>(std::floor((x + reach) / res_));
    const int ja = static_cast<int>(std::floor((y - reach) / res_));
    const int jb = static_cast<int>(std::floor((y + reach) / res_));
    for (int i = ia; i <= ib; ++i) {
      for (int j = ja; j <= jb; ++j) {
        if (!lethal(i, j)) {
          continue;
        }
        const double dx = std::max({i * res_ - x, 0.0, x - (i + 1) * res_});
        const double dy = std::max({j * res_ - y, 0.0, y - (j + 1) * res_});
        best = std::min(best, std::hypot(dx, dy));
      }
    }
    return best;
  }

  /// The circular footprint the costmaps had before (robot_radius 0.22 m) at (x, y) overlaps a
  /// lethal cell.
  bool circleHits(double x, double y, double radius = kRobotRadius) const
  {
    return distanceToLethal(x, y, radius) < radius;
  }

  /// The costmaps' footprint at (x, y, yaw) touches a lethal cell as Nav2 checks it: the cells
  /// along its edges, from each vertex's cell to the next one's (Bresenham), the inside not.
  bool footprintHits(double x, double y, double yaw, const Footprint & f = footprint()) const
  {
    const auto v = footprintVertices(x, y, yaw, f);
    int ci[4], cj[4];
    for (int k = 0; k < 4; ++k) {
      ci[k] = static_cast<int>(std::floor(v[k].x / res_));
      cj[k] = static_cast<int>(std::floor(v[k].y / res_));
    }
    // Nav2's order: vertex k to k + 1, then the closing edge from the first vertex to the last
    // (FootprintCollisionChecker::footprintCost; Bresenham is not symmetric).
    const auto lethal_cell = [this](int i, int j) {return lethal(i, j);};
    for (int k = 0; k < 3; ++k) {
      if (lineCells(ci[k], cj[k], ci[k + 1], cj[k + 1], lethal_cell)) {
        return true;
      }
    }
    return lineCells(ci[0], cj[0], ci[3], cj[3], lethal_cell);
  }

  /// The true distance from the footprint at (x, y, yaw) to the nearest lethal cell's square
  /// (rectangle against squares), 0 when they overlap; +inf when none lies within reach.
  double footprintClearance(
    double x, double y, double yaw, double reach = 0.5, const Footprint & f = footprint()) const
  {
    const Rect fr = footprintRect({x, y, yaw}, f);
    const double r = circumscribedRadius(f) + reach;
    double best = std::numeric_limits<double>::infinity();
    const int ia = static_cast<int>(std::floor((x - r) / res_));
    const int ib = static_cast<int>(std::floor((x + r) / res_));
    const int ja = static_cast<int>(std::floor((y - r) / res_));
    const int jb = static_cast<int>(std::floor((y + r) / res_));
    for (int i = ia; i <= ib; ++i) {
      for (int j = ja; j <= jb; ++j) {
        if (!lethal(i, j)) {
          continue;
        }
        const Rect cell{(i + 0.5) * res_, (j + 0.5) * res_, 0.0, 0.5 * res_, 0.5 * res_};
        best = std::min(best, distance(fr, cell));
        if (best <= 0.0) {
          return 0.0;
        }
      }
    }
    return best;
  }

  /// The true footprint overlaps a lethal cell's square (touching is not overlapping).
  bool footprintOverlaps(double x, double y, double yaw, const Footprint & f = footprint()) const
  {
    const Rect fr = footprintRect({x, y, yaw}, f);
    const double r = circumscribedRadius(f);
    const int ia = static_cast<int>(std::floor((x - r) / res_));
    const int ib = static_cast<int>(std::floor((x + r) / res_));
    const int ja = static_cast<int>(std::floor((y - r) / res_));
    const int jb = static_cast<int>(std::floor((y + r) / res_));
    for (int i = ia; i <= ib; ++i) {
      for (int j = ja; j <= jb; ++j) {
        if (lethal(i, j) &&
          overlap(fr, Rect{(i + 0.5) * res_, (j + 0.5) * res_, 0.0, 0.5 * res_, 0.5 * res_}))
        {
          return true;
        }
      }
    }
    return false;
  }

  double resolution() const {return res_;}

private:
  bool inside(int i, int j) const
  {
    return i >= i0_ && j >= j0_ && i < i0_ + ni_ && j < j0_ + nj_;
  }
  std::size_t index(int i, int j) const
  {
    return static_cast<std::size_t>(i - i0_) * static_cast<std::size_t>(nj_) +
           static_cast<std::size_t>(j - j0_);
  }

  double res_;
  int i0_, j0_, ni_, nj_;
  std::vector<std::uint8_t> cells_;
};

}  // namespace obstacles

#endif  // FRENET_PURSUIT_CONTROLLER__TEST__OBSTACLES_HPP_
