// Test fixtures: lane pieces of the hall course and paths as nav2_route sends them.
//
// Geometry copied from the session's lane map (course_map generator, course
// "hall", frame `course`, lane width 0.40 m): the forward loop lane (straights,
// arcs of radius 2.2 m), the backward loop lane arc (radius 1.8 m) and the
// junction connectors (right turn radius 0.70 m, 1.10 m long; left turn radius
// 1.10 m, 1.73 m long). A route path is made like the route server makes it:
// graph nodes along every piece at equal steps of at most 0.25 m
// (course_map/route_graph.py), straight edges between them densified to
// poses every 5 cm (nav2_route PathConverter, float coordinates), so curves
// arrive as chords.
#ifndef FRENET_PURSUIT_CONTROLLER__TEST__HALL_ROUTES_HPP_
#define FRENET_PURSUIT_CONTROLLER__TEST__HALL_ROUTES_HPP_

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "frenet_pursuit_controller/reference_line.hpp"

namespace hall
{

using frenet_pursuit_controller::Point2;

enum Section {kStraight = 0, kCurve = 1, kJunction = 2};

struct Segment
{
  bool arc;
  double x, y, yaw;  // start pose
  double length;
  double curvature;  // arcs only, left positive
};

struct Piece
{
  std::string id;
  bool junction;
  std::vector<Segment> segments;
  double length() const
  {
    double l = 0.0;
    for (const auto & s : segments) {
      l += s.length;
    }
    return l;
  }
};

struct TruePoint
{
  double x, y, theta, kappa, s;
  int section;
};

inline const std::map<std::string, Piece> & pieces()
{
  static const std::map<std::string, Piece> p = {
    {"loop/F0", {"loop/F0", false, {{false, -2.5, -2.2, 0.0, 2.6, 0.0}}}},
    {"loop/F1", {"loop/F1", false, {{false, 0.1, -2.2, 0.0, 1.8, 0.0}}}},
    {"loop/F2", {"loop/F2", false, {
          {false, 1.9, -2.2, 0.0, 0.6, 0.0},
          {true, 2.5, -2.2, 0.0, 6.9115, 0.454545},
          {false, 2.5, 2.2, 3.141593, 0.6, 0.0}}}},
    {"loop/F3", {"loop/F3", false, {{false, 1.9, 2.2, 3.141593, 1.8, 0.0}}}},
    {"loop/F4", {"loop/F4", false, {
          {false, 0.1, 2.2, 3.141593, 2.6, 0.0},
          {true, -2.5, 2.2, 3.141593, 6.9115, 0.454545}}}},
    {"loop/B2", {"loop/B2", false, {
          {false, 1.9, 1.8, 0.0, 0.6, 0.0},
          {true, 2.5, 1.8, 0.0, 5.6549, -0.555556},
          {false, 2.5, -1.8, 3.141593, 0.6, 0.0}}}},
    {"loop/B1", {"loop/B1", false, {{false, 1.9, -1.8, 3.141593, 1.8, 0.0}}}},
    {"cross/F0", {"cross/F0", false, {{false, 1.2, -1.1, 1.570796, 2.2, 0.0}}}},
    {"J1/through_left", {"J1/through_left", true, {{true, 0.1, -2.2, 0.0, 1.7279, 0.909091}}}},
    {"J1/through_right", {"J1/through_right", true,
        {{true, 1.9, -1.8, 3.141593, 1.0996, -1.428571}}}},
    {"J2/side_right", {"J2/side_right", true, {{true, 1.2, 1.1, 1.570796, 1.0996, -1.428571}}}},
    {"J2/side_left", {"J2/side_left", true, {{true, 1.2, 1.1, 1.570796, 1.7279, 0.909091}}}},
  };
  return p;
}

/// Point and heading at distance u along a segment.
inline void segmentAt(const Segment & g, double u, double & x, double & y, double & th)
{
  if (!g.arc || std::fabs(g.curvature) < 1e-12) {
    x = g.x + u * std::cos(g.yaw);
    y = g.y + u * std::sin(g.yaw);
    th = g.yaw;
    return;
  }
  const double k = g.curvature;
  th = g.yaw + k * u;
  x = g.x + (std::sin(th) - std::sin(g.yaw)) / k;
  y = g.y - (std::cos(th) - std::cos(g.yaw)) / k;
}

/// Point at distance u along a piece.
inline TruePoint pieceAt(const Piece & p, double u)
{
  double acc = 0.0;
  for (std::size_t i = 0; i < p.segments.size(); ++i) {
    const auto & g = p.segments[i];
    if (u <= acc + g.length + 1e-12 || i + 1 == p.segments.size()) {
      TruePoint t{};
      segmentAt(g, std::min(u - acc, g.length), t.x, t.y, t.theta);
      t.kappa = g.arc ? g.curvature : 0.0;
      t.section = !g.arc ? kStraight : (p.junction ? kJunction : kCurve);
      return t;
    }
    acc += g.length;
  }
  return TruePoint{};
}

/// A synthetic straight piece.
inline Piece straight(double x, double y, double yaw, double length)
{
  return Piece{"straight", false, {{false, x, y, yaw, length, 0.0}}};
}

inline std::vector<Piece> route(const std::vector<std::string> & ids)
{
  std::vector<Piece> out;
  for (const auto & id : ids) {
    out.push_back(pieces().at(id));
  }
  return out;
}

/// The true lane centre, sampled every step metres, with section labels.
inline std::vector<TruePoint> trueCentre(const std::vector<Piece> & r, double step = 0.005)
{
  std::vector<TruePoint> out;
  double s0 = 0.0;
  for (const auto & p : r) {
    const double len = p.length();
    const int n = static_cast<int>(std::ceil(len / step));
    for (int k = (out.empty() ? 0 : 1); k <= n; ++k) {
      TruePoint t = pieceAt(p, len * k / n);
      t.s = s0 + len * k / n;
      out.push_back(t);
    }
    s0 += len;
  }
  return out;
}

/// Route graph nodes (equal steps of at most node_spacing per piece, shared at piece ends).
inline std::vector<Point2> routeNodes(const std::vector<Piece> & r, double node_spacing = 0.25)
{
  std::vector<Point2> nodes;
  for (const auto & p : r) {
    const double len = p.length();
    const int n = std::max(1, static_cast<int>(std::ceil(len / node_spacing - 1e-9)));
    for (int k = (nodes.empty() ? 0 : 1); k <= n; ++k) {
      const TruePoint t = pieceAt(p, len * k / n);
      nodes.push_back({t.x, t.y});
    }
  }
  return nodes;
}

/// The path the route server sends for the route: edges densified to poses every
/// `density` metres, in float precision, final node appended.
inline std::vector<Point2> routePath(const std::vector<Piece> & r, double density = 0.05)
{
  const auto nodes = routeNodes(r);
  std::vector<Point2> path;
  for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
    const float x0 = static_cast<float>(nodes[i].x);
    const float y0 = static_cast<float>(nodes[i].y);
    const float x1 = static_cast<float>(nodes[i + 1].x);
    const float y1 = static_cast<float>(nodes[i + 1].y);
    const float mag = std::hypot(x1 - x0, y1 - y0);
    const unsigned int num = static_cast<unsigned int>(std::ceil(mag / density));
    const float step = mag / num;
    const float ux = (x1 - x0) / mag;
    const float uy = (y1 - y0) / mag;
    float x = x0;
    float y = y0;
    path.push_back({x, y});
    for (unsigned int k = 0; k + 1 < num; ++k) {
      x += ux * step;
      y += uy * step;
      path.push_back({x, y});
    }
  }
  path.push_back({static_cast<float>(nodes.back().x), static_cast<float>(nodes.back().y)});
  return path;
}

/// Polygon of the band of half width h around a segment (left side forward, right side back).
inline std::vector<Point2> band(const Segment & g, double h, double step = 0.05)
{
  const int n = std::max(1, static_cast<int>(std::ceil(g.length / step)));
  std::vector<Point2> left;
  std::vector<Point2> right;
  for (int k = 0; k <= n; ++k) {
    double x = 0.0;
    double y = 0.0;
    double th = 0.0;
    segmentAt(g, g.length * k / n, x, y, th);
    left.push_back({x - h * std::sin(th), y + h * std::cos(th)});
    right.push_back({x + h * std::sin(th), y - h * std::cos(th)});
  }
  left.insert(left.end(), right.rbegin(), right.rend());
  return left;
}

/// The no-borrow zones of the hall's junctions J1 and J2, as nav2_bringup.launch.py makes them
/// from the lane map: the through road between the lane splits (both lanes), the side road from
/// the junction to its mouth line (both lanes) and every connector (its lane). Lane width w 0.40,
/// corner radius r 0.50: splits at +-(w + r) along the through road, mouth line w + r up the side
/// road, connectors of radius r + w/2 (right turns) and r + 3w/2 (left turns), from
/// course_map/geometry.py (_connectors). Junction frames: J1 at (1.0, -2.0) with local +x along
/// course +x, J2 at (1.0, 2.0) with local +x along course -x; local +y points up the side road.
inline std::vector<std::vector<Point2>> noBorrowZones()
{
  const double w = 0.40;
  const double m = w + 0.50;
  const double rr = 0.50 + w / 2.0;
  const double rl = 0.50 + 1.5 * w;
  const double q = M_PI / 2.0;
  struct Frame
  {
    double x, y, yaw;
  };
  const Frame frames[2] = {{1.0, -2.0, 0.0}, {1.0, 2.0, M_PI}};
  std::vector<std::vector<Point2>> zones;
  for (const Frame & f : frames) {
    const double c = std::cos(f.yaw);
    const double s = std::sin(f.yaw);
    const auto to_course = [&](std::vector<Point2> local) {
        for (auto & p : local) {
          p = {f.x + c * p.x - s * p.y, f.y + s * p.x + c * p.y};
        }
        return local;
      };
    zones.push_back(to_course({{-m, -w}, {m, -w}, {m, w}, {-m, w}}));
    zones.push_back(to_course({{-w, 0.0}, {w, 0.0}, {w, m}, {-w, m}}));
    const Segment connectors[4] = {
      {true, -w / 2.0, m, -q, rr * q, -1.0 / rr},        // side_right
      {true, -w / 2.0, m, -q, rl * q, 1.0 / rl},         // side_left
      {true, m, w / 2.0, M_PI, rr * q, -1.0 / rr},       // through_right
      {true, -m, -w / 2.0, 0.0, rl * q, 1.0 / rl},       // through_left
    };
    for (const Segment & g : connectors) {
      zones.push_back(to_course(band(g, w / 2.0)));
    }
  }
  return zones;
}

}  // namespace hall

#endif  // FRENET_PURSUIT_CONTROLLER__TEST__HALL_ROUTES_HPP_
