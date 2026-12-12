#include "course_map/lane_marking.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <utility>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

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

// Normalised image coordinates without distortion (plumb_bob, fixed point).
void undistort(const std::vector<double> & D, double xd, double yd, double & x, double & y)
{
  x = xd;
  y = yd;
  if (D.empty()) {
    return;
  }
  const double k1 = D.size() > 0 ? D[0] : 0.0;
  const double k2 = D.size() > 1 ? D[1] : 0.0;
  const double p1 = D.size() > 2 ? D[2] : 0.0;
  const double p2 = D.size() > 3 ? D[3] : 0.0;
  const double k3 = D.size() > 4 ? D[4] : 0.0;
  if (k1 == 0.0 && k2 == 0.0 && p1 == 0.0 && p2 == 0.0 && k3 == 0.0) {
    return;
  }
  for (int i = 0; i < 20; ++i) {
    const double r2 = x * x + y * y;
    const double radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
    const double dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
    const double dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
    x = (xd - dx) / radial;
    y = (yd - dy) / radial;
  }
}

// 3x3 inverse (row-major, cofactors); false when singular.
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

}  // namespace

const char * paint_name(uint8_t paint)
{
  switch (paint) {
    case kWhite: return "white";
    case kYellow: return "yellow";
    case kRed: return "red";
    default: return "unknown";
  }
}

std::array<double, 3> pixel_ray(const CameraModel & cam, double u, double v)
{
  double x, y;
  undistort(cam.distortion, (u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, x, y);
  const auto & R = cam.R;
  return {R[0] * x + R[1] * y + R[2], R[3] * x + R[4] * y + R[5], R[6] * x + R[7] * y + R[8]};
}

bool floor_point(const CameraModel & cam, double u, double v, double floor_z, double & x, double & y)
{
  const auto d = pixel_ray(cam, u, v);
  // The ray must go down and meet the floor in front of the camera.
  if (!(d[2] < -1e-9)) {
    return false;
  }
  const double s = (floor_z - cam.t[2]) / d[2];
  if (!(s > 0.0) || !std::isfinite(s)) {
    return false;
  }
  x = cam.t[0] + s * d[0];
  y = cam.t[1] + s * d[1];
  return true;
}

bool LaneDetector::configure(const CameraModel & cam, const DetectionParams & params)
{
  ready_ = false;
  cam_ = cam;
  params_ = params;
  if (cam.width <= 0 || cam.height <= 0 || !(cam.fx > 0.0) || !(cam.fy > 0.0) ||
    !(params.cell_m > 0.0) || !(params.max_range_m > 0.0))
  {
    return false;
  }
  // Ahead of the camera = along its optical axis, projected onto the floor.
  double ax = cam.R[2], ay = cam.R[5];
  const double an = std::hypot(ax, ay);
  if (an < 1e-6) {
    return false;   // looking straight down: no "ahead"
  }
  ax /= an;
  ay /= an;

  const int W = cam.width, H = cam.height;
  std::vector<float> fx(static_cast<std::size_t>(W) * H, 0.0f), fy(fx.size(), 0.0f);
  std::vector<uint8_t> ok(fx.size(), 0);
  int row0 = H;
  double xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;
  for (int v = 0; v < H; ++v) {
    for (int u = 0; u < W; ++u) {
      double x, y;
      if (!floor_point(cam, u, v, params.floor_z, x, y)) {
        continue;
      }
      const double ahead = (x - cam.t[0]) * ax + (y - cam.t[1]) * ay;
      if (ahead > params.max_range_m || ahead <= 0.0) {
        continue;
      }
      const std::size_t i = static_cast<std::size_t>(v) * W + u;
      fx[i] = static_cast<float>(x);
      fy[i] = static_cast<float>(y);
      ok[i] = 1;
      row0 = std::min(row0, v);
      xmin = std::min(xmin, x);
      xmax = std::max(xmax, x);
      ymin = std::min(ymin, y);
      ymax = std::max(ymax, y);
    }
  }
  if (row0 >= H) {
    return false;
  }
  row0_ = row0;
  rows_ = H - row0;
  x0_ = xmin;
  y0_ = ymin;
  nx_ = static_cast<int>(std::floor((xmax - xmin) / params.cell_m)) + 1;
  ny_ = static_cast<int>(std::floor((ymax - ymin) / params.cell_m)) + 1;
  const std::size_t n = static_cast<std::size_t>(rows_) * W;
  fx_.assign(n, 0.0f);
  fy_.assign(n, 0.0f);
  cell_.assign(n, -1);
  for (int v = row0; v < H; ++v) {
    for (int u = 0; u < W; ++u) {
      const std::size_t src = static_cast<std::size_t>(v) * W + u;
      const std::size_t dst = static_cast<std::size_t>(v - row0) * W + u;
      if (!ok[src]) {
        continue;
      }
      fx_[dst] = fx[src];
      fy_[dst] = fy[src];
      const int cx = std::min(nx_ - 1, static_cast<int>((fx[src] - x0_) / params.cell_m));
      const int cy = std::min(ny_ - 1, static_cast<int>((fy[src] - y0_) / params.cell_m));
      cell_[dst] = cy * nx_ + cx;
    }
  }
  acc_.assign(static_cast<std::size_t>(nx_) * ny_ * kPaintCount, Acc{0, 0, 0, 0, 0, 0});
  touched_.clear();
  touched_.reserve(4096);
  ready_ = true;
  return true;
}

std::vector<FloorPoint> LaneDetector::detect(const uint8_t * rgb, std::size_t step, bool bgr)
{
  std::vector<FloorPoint> out;
  if (!ready_ || rgb == nullptr) {
    return out;
  }
  const int W = cam_.width, H = cam_.height;
  const int k = std::max(3, params_.tophat_kernel_px | 1);
  // Rows above the first one give the top-hat its surroundings there.
  const int top = std::max(0, row0_ - k / 2);
  const cv::Mat image(H, W, CV_8UC3, const_cast<uint8_t *>(rgb), step);
  const cv::Mat roi = image.rowRange(top, H);
  cv::Mat hsv, value, tophat;
  cv::cvtColor(roi, hsv, bgr ? cv::COLOR_BGR2HSV : cv::COLOR_RGB2HSV);
  cv::extractChannel(hsv, value, 2);
  cv::morphologyEx(value, tophat, cv::MORPH_TOPHAT,
    cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k)));

  const DetectionParams & p = params_;
  const std::size_t ncell = static_cast<std::size_t>(nx_) * ny_;
  const double max_run2 = p.max_run_m * p.max_run_m;
  auto classify = [&p](const uint8_t * px) -> int8_t {
      const int h = px[0], s = px[1], val = px[2];
      if (h >= p.yellow_h_min && h <= p.yellow_h_max && s >= p.yellow_s_min && val >= p.yellow_v_min) {
        return kYellow;
      }
      if ((h <= p.red_h_low_max || h >= p.red_h_high_min) && s >= p.red_s_min && val >= p.red_v_min) {
        return kRed;
      }
      if (s <= p.white_s_max && val >= p.white_v_min) {
        return kWhite;
      }
      return -1;
    };
  // Floor length of a run from pixel a to pixel b (table indices).
  auto run_too_long = [&](std::size_t a, std::size_t b) {
      const double dx = fx_[b] - fx_[a], dy = fy_[b] - fy_[a];
      return dx * dx + dy * dy > max_run2;
    };
  // A run centre (sub-pixel uc, vc) into its floor cell.
  auto add = [&](int paint, double uc, double vc, float w, uint32_t n) {
      double x, y;
      if (!floor_point(cam_, uc, vc, p.floor_z, x, y)) {
        return;
      }
      const int cx = static_cast<int>(std::floor((x - x0_) / p.cell_m));
      const int cy = static_cast<int>(std::floor((y - y0_) / p.cell_m));
      if (cx < 0 || cy < 0 || cx >= nx_ || cy >= ny_) {
        return;
      }
      const std::size_t ai = static_cast<std::size_t>(paint) * ncell + static_cast<std::size_t>(cy) * nx_ + cx;
      Acc & a = acc_[ai];
      if (a.n == 0) {
        touched_.push_back(static_cast<int32_t>(ai));
      }
      a.sx += w * static_cast<float>(x);
      a.sy += w * static_cast<float>(y);
      a.su += w * static_cast<float>(uc);
      a.sv += w * static_cast<float>(vc);
      a.sw += w;
      a.n += n;
    };
  // Column runs, one state per column, carried from row to row.
  col_paint_.assign(static_cast<std::size_t>(W), -1);
  col_v0_.assign(static_cast<std::size_t>(W), 0);
  col_w_.assign(static_cast<std::size_t>(W), 0.0f);
  col_wv_.assign(static_cast<std::size_t>(W), 0.0f);
  col_n_.assign(static_cast<std::size_t>(W), 0);
  auto flush_col = [&](int u, int v_end) {
      const int8_t pc = col_paint_[static_cast<std::size_t>(u)];
      if (pc < 0) {
        return;
      }
      const std::size_t a = static_cast<std::size_t>(col_v0_[static_cast<std::size_t>(u)] - row0_) * W + u;
      const std::size_t b = static_cast<std::size_t>(v_end - row0_) * W + u;
      const float w = col_w_[static_cast<std::size_t>(u)];
      if (w > 0.0f && !run_too_long(a, b)) {
        add(pc, u, col_wv_[static_cast<std::size_t>(u)] / w, w, col_n_[static_cast<std::size_t>(u)]);
      }
      col_paint_[static_cast<std::size_t>(u)] = -1;
    };
  for (int v = row0_; v < H; ++v) {
    const uint8_t * th = tophat.ptr<uint8_t>(v - top);
    const uint8_t * px = hsv.ptr<uint8_t>(v - top);
    const std::size_t row = static_cast<std::size_t>(v - row0_) * W;
    // Row run: paint, first pixel, weighted sums.
    int8_t run_paint = -1;
    int run_u0 = 0, run_u1 = 0;
    float run_w = 0.0f, run_wu = 0.0f;
    uint32_t run_n = 0;
    auto flush_row = [&]() {
        if (run_paint >= 0 && run_w > 0.0f && !run_too_long(row + run_u0, row + run_u1)) {
          add(run_paint, run_wu / run_w, v, run_w, run_n);
        }
        run_paint = -1;
      };
    for (int u = 0; u < W; ++u) {
      int8_t paint = -1;
      if (th[u] >= p.tophat_min && cell_[row + u] >= 0) {
        paint = classify(px + 3 * u);
      }
      const float w = static_cast<float>(th[u]);
      // along the row
      if (paint != run_paint) {
        flush_row();
        if (paint >= 0) {
          run_paint = paint;
          run_u0 = u;
          run_w = run_wu = 0.0f;
          run_n = 0;
        }
      }
      // down the column
      const std::size_t uu = static_cast<std::size_t>(u);
      if (paint != col_paint_[uu]) {
        flush_col(u, v - 1);
        if (paint >= 0) {
          col_paint_[uu] = paint;
          col_v0_[uu] = v;
          col_w_[uu] = col_wv_[uu] = 0.0f;
          col_n_[uu] = 0;
        }
      }
      if (paint < 0) {
        continue;
      }
      run_u1 = u;
      run_w += w;
      run_wu += w * static_cast<float>(u);
      ++run_n;
      col_w_[uu] += w;
      col_wv_[uu] += w * static_cast<float>(v);
      ++col_n_[uu];
    }
    flush_row();
  }
  for (int u = 0; u < W; ++u) {
    flush_col(u, H - 1);
  }

  out.reserve(touched_.size());
  const double sp2 = p.sigma_pixel_px * p.sigma_pixel_px;
  for (const int32_t ai : touched_) {
    Acc & a = acc_[static_cast<std::size_t>(ai)];
    if (a.n >= static_cast<uint32_t>(std::max(1, p.min_pixels_per_cell)) && a.sw > 0.0f) {
      FloorPoint fp;
      fp.x = a.sx / a.sw;
      fp.y = a.sy / a.sw;
      fp.paint = static_cast<uint8_t>(static_cast<std::size_t>(ai) / ncell);
      fp.pixels = static_cast<uint16_t>(std::min<uint32_t>(a.n, 65535));
      // Floor position per pixel around the centroid pixel: covariance of
      // the floor point for a pixel error of sigma_pixel_px.
      const double u = a.su / a.sw, v = a.sv / a.sw;
      double x0, y0, xu, yu, xv, yv;
      if (floor_point(cam_, u - 0.5, v, p.floor_z, x0, y0) &&
        floor_point(cam_, u + 0.5, v, p.floor_z, xu, yu))
      {
        xu -= x0;
        yu -= y0;
      } else {
        xu = yu = 0.0;
      }
      if (floor_point(cam_, u, v - 0.5, p.floor_z, x0, y0) &&
        floor_point(cam_, u, v + 0.5, p.floor_z, xv, yv))
      {
        xv -= x0;
        yv -= y0;
      } else {
        xv = yv = 0.0;
      }
      fp.cxx = static_cast<float>(sp2 * (xu * xu + xv * xv));
      fp.cxy = static_cast<float>(sp2 * (xu * yu + xv * yv));
      fp.cyy = static_cast<float>(sp2 * (yu * yu + yv * yv));
      out.push_back(fp);
    }
    a = Acc{0, 0, 0, 0, 0, 0};
  }
  touched_.clear();
  return out;
}

void LineMap::set(std::vector<Segment> segments, double max_gate_m, double cell_m)
{
  segments_ = std::move(segments);
  cell_ = std::max(0.05, cell_m);
  gate_max_ = std::max(0.0, max_gate_m);
  cells_.clear();
  nx_ = ny_ = 0;
  if (segments_.empty()) {
    return;
  }
  double xmin = 1e18, xmax = -1e18, ymin = 1e18, ymax = -1e18;
  for (const auto & s : segments_) {
    xmin = std::min({xmin, s.ax, s.bx});
    xmax = std::max({xmax, s.ax, s.bx});
    ymin = std::min({ymin, s.ay, s.by});
    ymax = std::max({ymax, s.ay, s.by});
  }
  x0_ = xmin - gate_max_ - cell_;
  y0_ = ymin - gate_max_ - cell_;
  nx_ = static_cast<int>((xmax + gate_max_ + cell_ - x0_) / cell_) + 1;
  ny_ = static_cast<int>((ymax + gate_max_ + cell_ - y0_) / cell_) + 1;
  cells_.assign(static_cast<std::size_t>(nx_) * ny_, {});
  for (std::size_t i = 0; i < segments_.size(); ++i) {
    const auto & s = segments_[i];
    const int cx0 = static_cast<int>((std::min(s.ax, s.bx) - gate_max_ - x0_) / cell_);
    const int cx1 = static_cast<int>((std::max(s.ax, s.bx) + gate_max_ - x0_) / cell_);
    const int cy0 = static_cast<int>((std::min(s.ay, s.by) - gate_max_ - y0_) / cell_);
    const int cy1 = static_cast<int>((std::max(s.ay, s.by) + gate_max_ - y0_) / cell_);
    for (int cy = std::max(0, cy0); cy <= std::min(ny_ - 1, cy1); ++cy) {
      for (int cx = std::max(0, cx0); cx <= std::min(nx_ - 1, cx1); ++cx) {
        cells_[static_cast<std::size_t>(cy) * nx_ + cx].push_back(static_cast<int32_t>(i));
      }
    }
  }
}

int LineMap::nearest(double x, double y, uint8_t paint, double gate_m, double * dist) const
{
  if (cells_.empty()) {
    return -1;
  }
  const int cx = static_cast<int>(std::floor((x - x0_) / cell_));
  const int cy = static_cast<int>(std::floor((y - y0_) / cell_));
  if (cx < 0 || cy < 0 || cx >= nx_ || cy >= ny_) {
    return -1;
  }
  const double gate = std::min(gate_m, gate_max_);
  int best = -1;
  double best_d = gate;
  for (const int32_t i : cells_[static_cast<std::size_t>(cy) * nx_ + cx]) {
    const Segment & s = segments_[static_cast<std::size_t>(i)];
    if (s.paint != paint) {
      continue;
    }
    const double d = seg_dist(s, x, y);
    if (d <= best_d) {
      best_d = d;
      best = i;
    }
  }
  if (dist != nullptr) {
    *dist = best_d;
  }
  return best;
}

std::vector<Segment> segments_from_semantic_map(
  const visualization_msgs::msg::MarkerArray & map, const std::string & frame_id,
  const MapPaints & paints, std::size_t * skipped)
{
  std::vector<Segment> out;
  std::size_t skip = 0;
  for (const auto & m : map.markers) {
    if (m.ns != "line" && m.ns != "stop_line") {
      continue;
    }
    if (m.type != visualization_msgs::msg::Marker::LINE_STRIP || m.points.size() < 2 ||
      m.header.frame_id != frame_id)
    {
      ++skip;
      continue;
    }
    const double r = m.color.r * 255.0, g = m.color.g * 255.0, b = m.color.b * 255.0;
    int best = -1;
    double best_d = paints.max_rgb_distance;
    for (int k = 0; k < kPaintCount; ++k) {
      const auto c = static_cast<uint32_t>(paints.rgb[static_cast<std::size_t>(k)]);
      const double d = std::sqrt(std::pow(r - ((c >> 16) & 0xFF), 2) +
          std::pow(g - ((c >> 8) & 0xFF), 2) + std::pow(b - (c & 0xFF), 2));
      if (d <= best_d) {
        best_d = d;
        best = k;
      }
    }
    if (best < 0) {
      ++skip;
      continue;
    }
    for (std::size_t i = 0; i + 1 < m.points.size(); ++i) {
      const auto & a = m.points[i];
      const auto & c = m.points[i + 1];
      if (std::hypot(c.x - a.x, c.y - a.y) < 1e-6) {
        continue;
      }
      out.push_back(Segment{a.x, a.y, c.x, c.y, static_cast<uint8_t>(best)});
    }
  }
  if (skipped != nullptr) {
    *skipped = skip;
  }
  return out;
}

std::vector<Segment> occluders_from_semantic_map(
  const visualization_msgs::msg::MarkerArray & map, const std::string & frame_id)
{
  std::vector<Segment> out;
  for (const auto & m : map.markers) {
    if ((m.ns != "marker" && m.ns != "obstacle" && m.ns != "floor") ||
      m.type != visualization_msgs::msg::Marker::LINE_STRIP || m.header.frame_id != frame_id)
    {
      continue;
    }
    for (std::size_t i = 0; i + 1 < m.points.size(); ++i) {
      out.push_back(Segment{m.points[i].x, m.points[i].y, m.points[i + 1].x, m.points[i + 1].y, kWhite});
    }
  }
  return out;
}

namespace
{

// Proper or touching intersection of segments p1-p2 and q1-q2.
bool crosses(double p1x, double p1y, double p2x, double p2y, const Segment & q)
{
  auto orient = [](double ax, double ay, double bx, double by, double cx, double cy) {
      return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    };
  const double d1 = orient(q.ax, q.ay, q.bx, q.by, p1x, p1y);
  const double d2 = orient(q.ax, q.ay, q.bx, q.by, p2x, p2y);
  const double d3 = orient(p1x, p1y, p2x, p2y, q.ax, q.ay);
  const double d4 = orient(p1x, p1y, p2x, p2y, q.bx, q.by);
  return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0));
}

}  // namespace

std::vector<uint8_t> occluded_points(
  const std::vector<FloorPoint> & points, const std::vector<Segment> & occluders, const Pose2 & pose,
  double camera_x, double camera_y, double margin_m)
{
  std::vector<uint8_t> out(points.size(), 0);
  if (occluders.empty()) {
    return out;
  }
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double cx = pose.x + c * camera_x - s * camera_y, cy = pose.y + s * camera_x + c * camera_y;
  // Only occluders that can lie between the camera and a point in range.
  double reach = 0.0;
  for (const auto & q : points) {
    reach = std::max(reach, std::hypot(q.x - camera_x, q.y - camera_y));
  }
  std::vector<const Segment *> near;
  for (const auto & o : occluders) {
    if (seg_dist(o, cx, cy) <= reach + margin_m) {
      near.push_back(&o);
    }
  }
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double px = pose.x + c * points[i].x - s * points[i].y;
    const double py = pose.y + s * points[i].x + c * points[i].y;
    for (const Segment * o : near) {
      if (crosses(cx, cy, px, py, *o) || seg_dist(*o, px, py) <= margin_m) {
        out[i] = 1;
        break;
      }
    }
  }
  return out;
}

MatchResult match_to_map(
  const std::vector<FloorPoint> & points, const LineMap & map, const Pose2 & initial,
  const MatchParams & P)
{
  return match_to_map_from(points, map, initial, initial, P);
}

MatchResult match_to_map_from(
  const std::vector<FloorPoint> & points, const LineMap & map, const Pose2 & start, const Pose2 & initial,
  const MatchParams & P)
{
  MatchResult res;
  res.points = points.size();
  res.pose = start;
  res.is_matched.assign(points.size(), 0);
  if (map.empty()) {
    res.reason = "no map lines";
    return res;
  }
  if (points.empty()) {
    res.reason = "no line points in view";
    return res;
  }
  const double s0 = P.sigma_floor_m * P.sigma_floor_m;
  const double prior[3] = {
    1.0 / (P.prior_sigma_xy_m * P.prior_sigma_xy_m), 1.0 / (P.prior_sigma_xy_m * P.prior_sigma_xy_m),
    1.0 / (P.prior_sigma_yaw_rad * P.prior_sigma_yaw_rad)};

  Pose2 pose = start;
  double Hm[9];
  double chi2 = 0.0;
  double sum_r2 = 0.0;
  std::size_t matched = 0;
  std::size_t inliers = 0;
  std::array<std::size_t, kPaintCount> by_paint{};

  // One pass: match at `pose`, build H and g. Returns the matched count.
  auto evaluate = [&](double g[3]) {
      std::fill(Hm, Hm + 9, 0.0);
      Hm[0] = prior[0];
      Hm[4] = prior[1];
      Hm[8] = prior[2];
      const double d0 = pose.x - initial.x, d1 = pose.y - initial.y, d2 = wrap(pose.yaw - initial.yaw);
      g[0] = prior[0] * d0;
      g[1] = prior[1] * d1;
      g[2] = prior[2] * d2;
      chi2 = 0.0;
      sum_r2 = 0.0;
      matched = 0;
      inliers = 0;
      by_paint = {};
      const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
      for (std::size_t i = 0; i < points.size(); ++i) {
        const FloorPoint & q = points[i];
        const double px = pose.x + c * q.x - s * q.y;
        const double py = pose.y + s * q.x + c * q.y;
        double d;
        const int j = map.nearest(px, py, q.paint, P.gate_m, &d);
        res.is_matched[i] = j >= 0 ? 1 : 0;
        if (j < 0) {
          continue;
        }
        const Segment & sg = map.segments()[static_cast<std::size_t>(j)];
        double ex = sg.bx - sg.ax, ey = sg.by - sg.ay;
        const double L = std::hypot(ex, ey);
        ex /= L;
        ey /= L;
        const double nx = -ey, ny = ex;     // normal in the course frame
        const double r = nx * (px - sg.ax) + ny * (py - sg.ay);
        // Normal in base_link for the point's covariance.
        const double nbx = c * nx + s * ny, nby = -s * nx + c * ny;
        const double var = s0 + nbx * nbx * q.cxx + 2.0 * nbx * nby * q.cxy + nby * nby * q.cyy;
        const double e = r / std::sqrt(var);
        const double w = std::abs(e) <= P.huber_k ? 1.0 : P.huber_k / std::abs(e);
        const double J[3] = {nx, ny, nx * -(py - pose.y) + ny * (px - pose.x)};
        const double wi = w / var;
        for (int a = 0; a < 3; ++a) {
          g[a] += wi * J[a] * r;
          for (int b = 0; b < 3; ++b) {
            Hm[3 * a + b] += wi * J[a] * J[b];
          }
        }
        chi2 += w * e * e;
        if (std::abs(e) <= P.inlier_k) {
          sum_r2 += r * r;
          ++inliers;
        }
        ++matched;
        ++by_paint[q.paint];
      }
      return matched;
    };

  double g[3];
  int rounds = 0;
  for (; rounds < std::max(1, P.max_rounds); ) {
    if (evaluate(g) < 3) {
      break;
    }
    double Hi[9];
    if (!inverse3(Hm, Hi)) {
      break;
    }
    const double dx = -(Hi[0] * g[0] + Hi[1] * g[1] + Hi[2] * g[2]);
    const double dy = -(Hi[3] * g[0] + Hi[4] * g[1] + Hi[5] * g[2]);
    const double dt = -(Hi[6] * g[0] + Hi[7] * g[1] + Hi[8] * g[2]);
    pose.x += dx;
    pose.y += dy;
    pose.yaw = wrap(pose.yaw + dt);
    ++rounds;
    if (std::hypot(dx, dy) < 1e-4 && std::abs(dt) < 1e-5) {
      res.converged = true;
      break;
    }
  }
  // Final matching and information at the solution.
  evaluate(g);
  res.rounds = rounds;
  res.mean_chi2 = matched > 0 ? chi2 / static_cast<double>(matched) : 0.0;
  res.pose = pose;
  res.matched = matched;
  res.inliers = inliers;
  res.matched_by_paint = by_paint;
  res.rms_m = inliers > 0 ? std::sqrt(sum_r2 / static_cast<double>(inliers)) : 0.0;
  res.dx = pose.x - initial.x;
  res.dy = pose.y - initial.y;
  res.dyaw = wrap(pose.yaw - initial.yaw);
  double Hi[9];
  if (matched < 3 || !inverse3(Hm, Hi)) {
    res.reason = "only " + std::to_string(matched) + " matched points";
    return res;
  }
  // Residuals larger than the point model says widen the covariance.
  const double dof = static_cast<double>(matched) - 3.0;
  const double red = dof > 0.0 ? std::max(1.0, chi2 / dof) : 1.0;
  res.cov_scale = red * P.covariance_scale;
  for (int i = 0; i < 9; ++i) {
    res.cov[static_cast<std::size_t>(i)] = Hi[i] * red * P.covariance_scale;
  }
  if (inliers < P.min_points) {
    res.reason = std::to_string(inliers) + " points on a line, need " + std::to_string(P.min_points);
  } else if (static_cast<double>(inliers) < P.min_matched_fraction * static_cast<double>(points.size())) {
    res.reason = std::to_string(inliers) + " of " + std::to_string(points.size()) +
      " points on a line, need " + std::to_string(static_cast<int>(std::lround(P.min_matched_fraction * 100))) + " %";
  } else if (res.rms_m > P.max_rms_m) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "RMS %.3f m above %.3f m", res.rms_m, P.max_rms_m);
    res.reason = buf;
  } else if (std::hypot(res.dx, res.dy) > P.max_correction_m) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "correction %.3f m above %.3f m", std::hypot(res.dx, res.dy),
      P.max_correction_m);
    res.reason = buf;
  } else if (std::abs(res.dyaw) > P.max_correction_yaw_rad) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "correction %.2f deg above %.2f deg", res.dyaw * 180.0 / M_PI,
      P.max_correction_yaw_rad * 180.0 / M_PI);
    res.reason = buf;
  } else {
    res.valid = true;
  }
  return res;
}

}  // namespace lane
}  // namespace course_map
