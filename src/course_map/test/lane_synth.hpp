// Synthetic camera views of a course for the marker-free start study
// (study_lane_start.cpp) and tests: the floor points the lane detector would
// give at a true pose, made from the painted lines as laid (the lane map's
// polylines, points at most 2 cm apart: smooth arcs) instead of a rendered
// image. The matcher's map is the semantic map, whose polylines are thinned
// to 5 mm (28 cm chords on a 2 m arc), as in the node.
//
// Camera: the simulated D435i colour camera (640x480, fx = fy = 381.36, at
// base_link (0.198, 0.018, 0.183) looking along x; floor 0.0385 m below
// base_link). A painted line point counts as seen when it projects into the
// image and lies at most range_m (2.2) ahead of the camera, as in
// LaneDetector, and no plate, object or wall of the semantic map hides it
// (occluded_points at the true pose).
// Thinning: one point per 3 cm floor cell (base_link grid) and paint, at the
// centroid of the line samples in it (on the line's centre line), like the
// detector's cell centroids of run centres.
// Noise (chosen to match the simulator, V1 of add-lane-marking-localization:
// median 1.8 mm, 95 % 2.0 cm from the line centre): perpendicular to the
// line, core N(0, core_sigma_m + core_sigma_per_m * range); with
// probability tail_p0 + tail_p_per_m * range a tail error, uniform in
// [tail_min_m, tail_max_m] with a random sign; with probability far_p an
// error of 5 to 10 cm; plus false points (share
// false_share of the line points, at least one) anywhere on the floor in
// view, white 70 %, yellow 20 %, red 10 %.
// Point covariance: as LaneDetector, a 1 px error at the point's pixel.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "course_map/lane_marking.hpp"
#include "course_map/semantic_markers.hpp"

namespace lane_synth
{

using course_map::lane::CameraModel;
using course_map::lane::FloorPoint;
using course_map::lane::Pose2;
using course_map::lane::Segment;

inline CameraModel sim_camera()
{
  CameraModel c;
  c.width = 640;
  c.height = 480;
  c.fx = c.fy = 381.36246688;
  c.cx = 319.5;
  c.cy = 239.5;
  c.R = {0, 0, 1, -1, 0, 0, 0, -1, 0};
  c.t = {0.198, 0.018, 0.183};
  return c;
}

constexpr double kFloorZ = -0.0385;

// --- the generated parameter file ------------------------------------------

inline std::vector<std::string> split_list(const std::string & body)
{
  std::vector<std::string> out;
  std::string cur;
  bool quoted = false;
  for (std::size_t i = 0; i < body.size(); ++i) {
    const char ch = body[i];
    if (ch == '"') {
      quoted = !quoted;
      continue;
    }
    if (ch == '\\' && quoted && i + 1 < body.size()) {
      cur += body[++i];
      continue;
    }
    if (ch == ',' && !quoted) {
      out.push_back(cur);
      cur.clear();
      continue;
    }
    if (ch == ' ' && !quoted) {
      continue;
    }
    cur += ch;
  }
  if (!cur.empty() || !out.empty()) {
    out.push_back(cur);
  }
  return out;
}

inline std::map<std::string, std::vector<std::string>> read_lists(const std::string & path)
{
  std::map<std::string, std::vector<std::string>> out;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    const auto colon = line.find(": [");
    if (colon == std::string::npos || line.back() != ']') {
      continue;
    }
    std::string key = line.substr(0, colon);
    key.erase(0, key.find_first_not_of(' '));
    out[key] = split_list(line.substr(colon + 3, line.size() - colon - 4));
  }
  return out;
}

inline course_map::SemanticMapParams semantic_params(const std::string & localizer_yaml)
{
  auto L = read_lists(localizer_yaml);
  course_map::SemanticMapParams p;
  p.kinds = L["semantic_kinds"];
  p.labels = L["semantic_labels"];
  for (const auto & v : L["semantic_rgb"]) {p.rgb.push_back(std::stoll(v));}
  for (const auto & v : L["semantic_widths"]) {p.widths.push_back(std::stod(v));}
  for (const auto & v : L["semantic_point_counts"]) {p.point_counts.push_back(std::stoll(v));}
  for (const auto & v : L["semantic_xy"]) {p.xy.push_back(std::stod(v));}
  return p;
}

// Painted lines as laid: `paint n x1 y1 ... xn yn` per line (study prep).
inline std::vector<Segment> read_paint(const std::string & path)
{
  std::vector<Segment> out;
  std::ifstream f(path);
  int paint = 0, n = 0;
  while (f >> paint >> n) {
    double px = 0.0, py = 0.0;
    for (int i = 0; i < n; ++i) {
      double x, y;
      f >> x >> y;
      if (i > 0) {
        out.push_back(Segment{px, py, x, y, static_cast<uint8_t>(paint)});
      }
      px = x;
      py = y;
    }
  }
  return out;
}

// --- the view -----------------------------------------------------------------

struct NoiseModel
{
  double core_sigma_m{0.0014};
  double core_sigma_per_m{0.0006};
  double tail_p0{0.03};
  double tail_p_per_m{0.06};
  double tail_min_m{0.005};
  double tail_max_m{0.03};
  double far_p{0.007};          // 5 to 10 cm off the line (0.7 % beyond 5 cm in the simulator)
  double far_min_m{0.05};
  double far_max_m{0.10};
  double false_share{0.03};
};

class ViewMaker
{
public:
  ViewMaker(const std::vector<Segment> & lines, const std::vector<Segment> & occluders, double range_m = 2.2)
  : occluders_(occluders), range_(range_m), cam_(sim_camera())
  {
    // Line samples every 5 mm with the line's unit normal.
    for (const auto & s : lines) {
      const double L = std::hypot(s.bx - s.ax, s.by - s.ay);
      if (L < 1e-9) {
        continue;
      }
      const int n = std::max(1, static_cast<int>(std::ceil(L / 0.005)));
      const double nx = -(s.by - s.ay) / L, ny = (s.bx - s.ax) / L;
      for (int k = 0; k < n; ++k) {
        const double t = (k + 0.5) / n;
        samples_.push_back({s.ax + t * (s.bx - s.ax), s.ay + t * (s.by - s.ay), nx, ny, s.paint});
      }
    }
    // Floor pixels in range (for false points).
    for (int v = 0; v < cam_.height; v += 4) {
      for (int u = 0; u < cam_.width; u += 4) {
        double x, y;
        if (course_map::lane::floor_point(cam_, u, v, kFloorZ, x, y) && x - cam_.t[0] <= range_ && x > cam_.t[0]) {
          floor_px_.push_back({static_cast<double>(u), static_cast<double>(v)});
        }
      }
    }
  }

  const CameraModel & camera() const {return cam_;}

  // Pixel of a base_link floor point; false when behind the camera.
  bool project(double x, double y, double & u, double & v) const
  {
    const double dx = x - cam_.t[0], dy = y - cam_.t[1], dz = kFloorZ - cam_.t[2];
    const auto & R = cam_.R;   // p_base = R p_opt + t  ->  p_opt = R^T (p_base - t)
    const double ox = R[0] * dx + R[3] * dy + R[6] * dz;
    const double oy = R[1] * dx + R[4] * dy + R[7] * dz;
    const double oz = R[2] * dx + R[5] * dy + R[8] * dz;
    if (!(oz > 1e-6)) {
      return false;
    }
    u = cam_.fx * ox / oz + cam_.cx;
    v = cam_.fy * oy / oz + cam_.cy;
    return true;
  }

  bool in_view(double x, double y, double & u, double & v) const
  {
    if (!project(x, y, u, v) || u < 0.0 || v < 0.0 || u > cam_.width - 1.0 || v > cam_.height - 1.0) {
      return false;
    }
    return x - cam_.t[0] <= range_ && x - cam_.t[0] > 0.0;
  }

  void covariance(double u, double v, FloorPoint & fp) const
  {
    double x0, y0, xu, yu, xv, yv;
    using course_map::lane::floor_point;
    if (floor_point(cam_, u - 0.5, v, kFloorZ, x0, y0) && floor_point(cam_, u + 0.5, v, kFloorZ, xu, yu)) {
      xu -= x0;
      yu -= y0;
    } else {
      xu = yu = 0.0;
    }
    if (floor_point(cam_, u, v - 0.5, kFloorZ, x0, y0) && floor_point(cam_, u, v + 0.5, kFloorZ, xv, yv)) {
      xv -= x0;
      yv -= y0;
    } else {
      xv = yv = 0.0;
    }
    fp.cxx = static_cast<float>(xu * xu + xv * xv);
    fp.cxy = static_cast<float>(xu * yu + xv * yv);
    fp.cyy = static_cast<float>(yu * yu + yv * yv);
  }

  // Points seen at `pose` (base_link in the course frame). *line_points =
  // the true line points (before false points); *errors = each line point's
  // distance from its line's centre (for checking the noise model).
  std::vector<FloorPoint> view(
    const Pose2 & pose, std::mt19937 & rng, const NoiseModel & nm, std::size_t * line_points = nullptr,
    std::vector<double> * errors = nullptr) const
  {
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    struct Acc {double sx, sy, nx, ny; int n;};
    std::map<long, Acc> cells;
    const double reach = range_ + 0.5;
    for (const auto & q : samples_) {
      const double dx = q.x - pose.x, dy = q.y - pose.y;
      if (std::abs(dx) > reach || std::abs(dy) > reach) {
        continue;
      }
      const double bx = c * dx + s * dy, by = -s * dx + c * dy;
      double u, v;
      if (!in_view(bx, by, u, v)) {
        continue;
      }
      const long cx = static_cast<long>(std::floor(bx / 0.03)), cy = static_cast<long>(std::floor(by / 0.03));
      const long key = ((cx + 1000) * 2000 + (cy + 1000)) * 3 + q.paint;
      auto & a = cells[key];
      a.sx += bx;
      a.sy += by;
      // normal in base_link
      a.nx = c * q.nx + s * q.ny;
      a.ny = -s * q.nx + c * q.ny;
      a.n += 1;
    }
    std::vector<FloorPoint> pts;
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    std::normal_distribution<double> gauss(0.0, 1.0);
    for (const auto & [key, a] : cells) {
      if (a.n < 2) {
        continue;
      }
      FloorPoint fp;
      double x = a.sx / a.n, y = a.sy / a.n;
      const double r = std::hypot(x - cam_.t[0], y - cam_.t[1]);
      double e = gauss(rng) * (nm.core_sigma_m + nm.core_sigma_per_m * r);
      const double draw = uni(rng);
      if (draw < nm.far_p) {
        e = (uni(rng) < 0.5 ? -1.0 : 1.0) * (nm.far_min_m + uni(rng) * (nm.far_max_m - nm.far_min_m));
      } else if (draw < nm.far_p + nm.tail_p0 + nm.tail_p_per_m * r) {
        e = (uni(rng) < 0.5 ? -1.0 : 1.0) * (nm.tail_min_m + uni(rng) * (nm.tail_max_m - nm.tail_min_m));
      }
      x += e * a.nx;
      y += e * a.ny;
      fp.x = static_cast<float>(x);
      fp.y = static_cast<float>(y);
      fp.paint = static_cast<uint8_t>(key % 3);
      fp.pixels = static_cast<uint16_t>(a.n);
      double u, v;
      if (!project(x, y, u, v)) {
        continue;
      }
      covariance(u, v, fp);
      if (errors != nullptr) {
        errors->push_back(std::abs(e));
      }
      pts.push_back(fp);
    }
    // Hidden by plates, objects and walls at the true pose.
    const auto occ = course_map::lane::occluded_points(pts, occluders_, pose, cam_.t[0], cam_.t[1], 0.0);
    std::vector<FloorPoint> seen;
    for (std::size_t i = 0; i < pts.size(); ++i) {
      if (!occ[i]) {
        seen.push_back(pts[i]);
      }
    }
    if (line_points != nullptr) {
      *line_points = seen.size();
    }
    const std::size_t n_false = std::max<std::size_t>(1, static_cast<std::size_t>(
        std::lround(nm.false_share * static_cast<double>(seen.size()))));
    std::uniform_int_distribution<std::size_t> pick(0, floor_px_.size() - 1);
    for (std::size_t k = 0; k < n_false && !floor_px_.empty(); ++k) {
      const auto & px = floor_px_[pick(rng)];
      const double u = px[0] + 4.0 * uni(rng), v = px[1] + 4.0 * uni(rng);
      double x, y;
      if (!course_map::lane::floor_point(cam_, u, v, kFloorZ, x, y)) {
        continue;
      }
      FloorPoint fp;
      fp.x = static_cast<float>(x);
      fp.y = static_cast<float>(y);
      const double w = uni(rng);
      fp.paint = w < 0.7 ? course_map::lane::kWhite : (w < 0.9 ? course_map::lane::kYellow : course_map::lane::kRed);
      fp.pixels = 4;
      covariance(u, v, fp);
      seen.push_back(fp);
    }
    return seen;
  }

private:
  struct Sample {double x, y, nx, ny; uint8_t paint;};
  std::vector<Sample> samples_;
  std::vector<Segment> occluders_;
  double range_;
  CameraModel cam_;
  std::vector<std::array<double, 2>> floor_px_;
};

}  // namespace lane_synth
