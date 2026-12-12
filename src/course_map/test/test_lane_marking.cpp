// Lane markings (course_map/lane_marking.hpp): a pixel's ray onto the floor
// against hand values; detection on images rendered from the hall course's
// semantic map (the generator's parameter file, as robot_bringup makes it)
// at a known pose; matching against that map from a first position that is
// off across the lane, in yaw, and in all three where lines cross; the
// variance along a straight; outliers.

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "course_map/lane_marking.hpp"
#include "course_map/semantic_markers.hpp"

namespace fs = std::filesystem;
using namespace course_map;        // NOLINT
using namespace course_map::lane;  // NOLINT

namespace
{

constexpr double kDeg = M_PI / 180.0;

// The sim camera (/d435i/camera_info, TF base_link -> d435i_depth_optical_frame).
CameraModel sim_camera()
{
  CameraModel c;
  c.width = 640;
  c.height = 480;
  c.fx = c.fy = 381.36246688;
  c.cx = 320.0;
  c.cy = 240.0;
  // optical z = base x, optical x = base -y, optical y = base -z
  c.R = {0, 0, 1, -1, 0, 0, 0, -1, 0};
  c.t = {0.198, 0.018, 0.183};
  return c;
}

constexpr double kFloorZ = -0.0385;

// --- the hall course's semantic map from the generator ---------------------

std::vector<std::string> split_list(const std::string & body)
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
    if ((ch == ' ') && !quoted) {
      continue;
    }
    cur += ch;
  }
  if (!cur.empty() || !out.empty()) {
    out.push_back(cur);
  }
  return out;
}

// key -> list body of the generated ROS parameter file (one list per line).
std::map<std::string, std::vector<std::string>> read_lists(const std::string & path)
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

class HallMap : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    char dir[] = "/tmp/course_map_lane_XXXXXX";
    ASSERT_NE(mkdtemp(dir), nullptr);
    dir_ = dir;
    const std::string src = COURSE_MAP_SOURCE_DIR;
    const std::string cmd = "PYTHONPATH='" + src + "':\"$PYTHONPATH\" python3 '" + src +
      "/scripts/course_gen' '" + src + "/config/courses/hall.yaml' --out-dir '" + dir_.string() +
      "' --no-preview > '" + (dir_ / "course_gen.log").string() + "' 2>&1";
    ASSERT_EQ(std::system(cmd.c_str()), 0) << "course_gen failed, see " << (dir_ / "course_gen.log");
    auto L = read_lists((dir_ / "course_localizer.yaml").string());
    SemanticMapParams p;
    p.kinds = L["semantic_kinds"];
    p.labels = L["semantic_labels"];
    for (const auto & v : L["semantic_rgb"]) {p.rgb.push_back(std::stoll(v));}
    for (const auto & v : L["semantic_widths"]) {p.widths.push_back(std::stod(v));}
    for (const auto & v : L["semantic_point_counts"]) {p.point_counts.push_back(std::stoll(v));}
    for (const auto & v : L["semantic_xy"]) {p.xy.push_back(std::stod(v));}
    std::string error;
    ASSERT_TRUE(semantic_markers(p, "course", markers_, &error)) << error;
    std::size_t skipped = 99;
    auto segs = segments_from_semantic_map(markers_, "course", MapPaints{}, &skipped);
    ASSERT_EQ(skipped, 0u);
    map_.set(segs, 0.3);
    // Rendering map: the same segments with a small gate.
    render_map_.set(segs, 0.05, 0.1);
  }
  static void TearDownTestSuite()
  {
    std::error_code ec;
    fs::remove_all(dir_, ec);
  }

  // Floor colour of a course point: the paint of a line it lies on, else
  // the floor (grey with a fixed pattern).
  static void floor_colour(double cx, double cy, uint8_t rgb[3])
  {
    static const uint8_t paint_rgb[3][3] = {{235, 235, 230}, {235, 190, 30}, {215, 45, 40}};
    static const double half_width[3] = {0.01, 0.01, 0.02};
    for (uint8_t k = 0; k < kPaintCount; ++k) {
      double d;
      if (render_map_.nearest(cx, cy, k, half_width[k], &d) >= 0) {
        rgb[0] = paint_rgb[k][0];
        rgb[1] = paint_rgb[k][1];
        rgb[2] = paint_rgb[k][2];
        return;
      }
    }
    // A fixed pattern of +-3 grey levels in 2 to 3 cm patches.
    const int n = static_cast<int>(std::floor(cx * 37.0) + std::floor(cy * 53.0));
    const uint8_t g = static_cast<uint8_t>(118 + (((n * 7919) % 7) + 7) % 7);
    rgb[0] = g;
    rgb[1] = g;
    rgb[2] = static_cast<uint8_t>(g - 4);
  }

  // RGB image of the floor seen from `pose` (base_link in the course frame),
  // 3 x 3 samples per pixel; above the horizon a plain wall.
  static std::vector<uint8_t> render(const CameraModel & cam, const Pose2 & pose)
  {
    std::vector<uint8_t> img(static_cast<std::size_t>(cam.width) * cam.height * 3, 90);
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    for (int v = 0; v < cam.height; ++v) {
      for (int u = 0; u < cam.width; ++u) {
        int sum[3] = {0, 0, 0}, n = 0;
        for (int a = -1; a <= 1; ++a) {
          for (int b = -1; b <= 1; ++b) {
            double x, y;
            if (!floor_point(cam, u + a / 3.0, v + b / 3.0, kFloorZ, x, y) || x > 8.0) {
              continue;
            }
            uint8_t rgb[3];
            floor_colour(pose.x + c * x - s * y, pose.y + s * x + c * y, rgb);
            for (int k = 0; k < 3; ++k) {
              sum[k] += rgb[k];
            }
            ++n;
          }
        }
        if (n == 9) {
          uint8_t * p = img.data() + (static_cast<std::size_t>(v) * cam.width + u) * 3;
          for (int k = 0; k < 3; ++k) {
            p[k] = static_cast<uint8_t>((sum[k] + 4) / 9);
          }
        }
      }
    }
    return img;
  }

  static std::vector<FloorPoint> detect_at(const Pose2 & pose)
  {
    LaneDetector det;
    EXPECT_TRUE(det.configure(sim_camera(), DetectionParams{}));
    auto img = render(sim_camera(), pose);
    return det.detect(img.data(), 640 * 3);
  }

  static fs::path dir_;
  static visualization_msgs::msg::MarkerArray markers_;
  static LineMap map_;
  static LineMap render_map_;
};

fs::path HallMap::dir_;
visualization_msgs::msg::MarkerArray HallMap::markers_;
LineMap HallMap::map_;
LineMap HallMap::render_map_;

// Places of the hall course (lane_map.json).
// Bottom straight, forward lane, 0.15 m behind the place start: J1's corner
// line (2.55 m ahead) is out of range, so no line crosses the lane in view.
const Pose2 kStart{-2.45, -2.2, 0.0};
const Pose2 kStopJ2{1.2, 0.5, M_PI / 2};      // cross road before J2's stop line
const Pose2 kEastArc{4.1085, -1.5009, 0.82};  // check_one_b: east half circle

double dist_to_paint(const LineMap & map, const FloorPoint & q, const Pose2 & pose)
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  double d = 1.0;
  if (map.nearest(pose.x + c * q.x - s * q.y, pose.y + s * q.x + c * q.y, q.paint, 0.3, &d) < 0) {
    return 1.0;
  }
  return d;
}

Pose2 offset(const Pose2 & p, double along, double across, double dyaw)
{
  return {p.x + std::cos(p.yaw) * along - std::sin(p.yaw) * across,
    p.y + std::sin(p.yaw) * along + std::cos(p.yaw) * across, p.yaw + dyaw};
}

// error of `got` against `truth` along / across truth's heading
void errors(const Pose2 & got, const Pose2 & truth, double & along, double & across, double & dyaw)
{
  const double dx = got.x - truth.x, dy = got.y - truth.y;
  along = std::cos(truth.yaw) * dx + std::sin(truth.yaw) * dy;
  across = -std::sin(truth.yaw) * dx + std::cos(truth.yaw) * dy;
  dyaw = std::atan2(std::sin(got.yaw - truth.yaw), std::cos(got.yaw - truth.yaw));
}

// variance of the fit along / across a heading
void sigmas(const MatchResult & r, double heading, double & s_along, double & s_across)
{
  const double c = std::cos(heading), s = std::sin(heading);
  const auto & P = r.cov;
  s_along = std::sqrt(c * c * P[0] + 2 * c * s * P[1] + s * s * P[4]);
  s_across = std::sqrt(s * s * P[0] - 2 * c * s * P[1] + c * c * P[4]);
}

}  // namespace

// --- ray onto the floor -----------------------------------------------------

TEST(LaneRay, FloorPointsOfTheSimCameraMatchHandValues)
{
  const CameraModel cam = sim_camera();
  const double h = 0.183 - kFloorZ;   // camera 0.2215 m above the floor
  double x, y;
  // Straight ahead, the row where the floor is 2.0 m in front of the camera.
  ASSERT_TRUE(floor_point(cam, 320.0, 240.0 + cam.fy * h / 2.0, kFloorZ, x, y));
  EXPECT_NEAR(x, 2.198, 1e-9);
  EXPECT_NEAR(y, 0.018, 1e-9);
  // Bottom row: the nearest floor the camera sees, 0.35 m ahead of it
  // (0.55 m ahead of base_link).
  ASSERT_TRUE(floor_point(cam, 320.0, 479.0, kFloorZ, x, y));
  EXPECT_NEAR(x, 0.198 + 0.2215 * 381.36246688 / 239.0, 1e-9);
  EXPECT_NEAR(x, 0.5514, 1e-4);
  // 100 px right of the centre at 1.0 m: 0.2622 m to the right.
  ASSERT_TRUE(floor_point(cam, 420.0, 240.0 + cam.fy * h / 1.0, kFloorZ, x, y));
  EXPECT_NEAR(x, 1.198, 1e-9);
  EXPECT_NEAR(y, 0.018 - 100.0 / 381.36246688, 1e-9);
  // Horizon and above: no floor.
  EXPECT_FALSE(floor_point(cam, 320.0, 240.0, kFloorZ, x, y));
  EXPECT_FALSE(floor_point(cam, 100.0, 10.0, kFloorZ, x, y));
}

TEST(LaneRay, TiltedCameraAndDistortion)
{
  // Camera pitched 30 deg down, 1 m above the floor: the centre pixel looks
  // at the floor 1/tan(30 deg) = 1.732 m ahead.
  CameraModel cam = sim_camera();
  const double p = 30.0 * kDeg;
  // optical z = (cos p, 0, -sin p), optical x = (0, -1, 0), optical y = (-sin p, 0, -cos p)
  cam.R = {0, -std::sin(p), std::cos(p), -1, 0, 0, 0, -std::cos(p), -std::sin(p)};
  cam.t = {0.0, 0.0, 1.0};
  double x, y;
  ASSERT_TRUE(floor_point(cam, 320.0, 240.0, 0.0, x, y));
  EXPECT_NEAR(x, 1.0 / std::tan(p), 1e-9);
  EXPECT_NEAR(y, 0.0, 1e-9);

  // Distortion: a pixel made by distorting a known direction comes back to it.
  cam = sim_camera();
  cam.distortion = {-0.05, 0.02, 0.001, -0.0005, 0.0};
  const double xn = 0.3, yn = 0.25;   // undistorted normalised coordinates
  const double r2 = xn * xn + yn * yn;
  const double rad = 1 + r2 * (-0.05 + r2 * 0.02);
  const double xd = xn * rad + 2 * 0.001 * xn * yn + -0.0005 * (r2 + 2 * xn * xn);
  const double yd = yn * rad + 0.001 * (r2 + 2 * yn * yn) + 2 * -0.0005 * xn * yn;
  const auto ray = pixel_ray(cam, cam.cx + cam.fx * xd, cam.cy + cam.fy * yd);
  // ray in base_link = (1, -xn, -yn) for this mount
  EXPECT_NEAR(ray[0], 1.0, 1e-9);
  EXPECT_NEAR(ray[1], -xn, 1e-9);
  EXPECT_NEAR(ray[2], -yn, 1e-9);
}

// --- detection ---------------------------------------------------------------

TEST_F(HallMap, MapHasThePaints)
{
  std::size_t n[3] = {0, 0, 0};
  for (const auto & s : map_.segments()) {
    ++n[s.paint];
  }
  EXPECT_GT(n[kWhite], 20u);
  EXPECT_GT(n[kYellow], 60u);   // every dash of the centre lines
  EXPECT_EQ(n[kRed], 2u);       // two stop lines, one segment each
}

// Every point up to 2 m ahead of the camera lies within 1 cm of a painted
// line of its paint (distance to the line's centre minus half its width).
// The distance to the centre line is printed: a point at a dash end can lie
// up to half a pixel row beyond it, which the matching does not see (it
// takes the distance to the infinite line).
TEST_F(HallMap, DetectedPointsLieOnTheLinesUpTo2m)
{
  for (const Pose2 & pose : {kStart, kStopJ2, kEastArc}) {
    const auto t0 = std::chrono::steady_clock::now();
    LaneDetector det;
    ASSERT_TRUE(det.configure(sim_camera(), DetectionParams{}));
    auto img = render(sim_camera(), pose);
    const auto t1 = std::chrono::steady_clock::now();
    const auto pts = det.detect(img.data(), 640 * 3);
    const auto t2 = std::chrono::steady_clock::now();
    std::size_t by_paint[3] = {0, 0, 0};
    double worst = 0.0;
    std::size_t counted = 0;
    std::vector<double> d;
    for (const auto & q : pts) {
      ++by_paint[q.paint];
      const double e = dist_to_paint(map_, q, pose);
      d.push_back(e);
      if (q.x - 0.198 <= 2.0) {
        const double half_width = q.paint == kRed ? 0.02 : 0.01;
        worst = std::max(worst, e - half_width);
        ++counted;
      }
      // within range of the camera, on the floor
      EXPECT_LE(q.x - 0.198, 2.2 + 1e-6);
      EXPECT_GE(q.x, 0.55 - 0.02);
    }
    std::sort(d.begin(), d.end());
    ASSERT_GT(pts.size(), 40u) << "pose " << pose.x << ", " << pose.y;
    EXPECT_LE(worst, 0.01) << "pose " << pose.x << ", " << pose.y;
    EXPECT_GT(counted, 40u);
    std::printf("pose (%.2f, %.2f, %.0f deg): %zu points (white %zu, yellow %zu, red %zu), "
      "distance to the line centres median %.4f m, 95 %% %.4f m, max %.4f m (all ranges); "
      "up to 2 m outside the painted line at most %.4f m; render %.0f ms, detect %.2f ms\n",
      pose.x, pose.y, pose.yaw / kDeg, pts.size(), by_paint[0], by_paint[1], by_paint[2],
      d[d.size() / 2], d[d.size() * 95 / 100], d.back(), std::max(0.0, worst),
      std::chrono::duration<double, std::milli>(t1 - t0).count(),
      std::chrono::duration<double, std::milli>(t2 - t1).count());
    EXPECT_GT(by_paint[kYellow], 5u);
    EXPECT_GT(by_paint[kWhite], 5u);
    if (pose.y == kStopJ2.y) {
      EXPECT_GT(by_paint[kRed], 3u);   // J2's stop line, 0.58 m ahead
    }
  }
}

TEST_F(HallMap, BrightFloorPatchesAndDarkLinesAreNotLines)
{
  // A plain floor without lines but with a big bright patch (wider than the
  // top-hat kernel) gives no points; nor does a dark stripe.
  CameraModel cam = sim_camera();
  std::vector<uint8_t> img(640 * 480 * 3, 100);
  for (int v = 300; v < 480; ++v) {
    for (int u = 100; u < 400; ++u) {
      uint8_t * p = img.data() + (v * 640 + u) * 3;
      p[0] = p[1] = p[2] = 240;   // white, but 300 px wide
    }
    for (int u = 500; u < 504; ++u) {
      uint8_t * p = img.data() + (v * 640 + u) * 3;
      p[0] = p[1] = p[2] = 20;    // dark thin stripe
    }
  }
  LaneDetector det;
  ASSERT_TRUE(det.configure(cam, DetectionParams{}));
  const auto pts = det.detect(img.data(), 640 * 3);
  // Only the patch's border columns can stand out (narrower than the kernel
  // at its corners): far fewer than a line gives.
  EXPECT_LT(pts.size(), 15u);
}

// --- matching ----------------------------------------------------------------

TEST_F(HallMap, StraightRecoversAcrossAndYawAndLeavesAlongOpen)
{
  const auto pts = detect_at(kStart);
  ASSERT_GT(pts.size(), 40u);
  const MatchParams mp;
  struct Case {double along, across, yaw;};
  for (const Case k : {Case{0.0, 0.08, 0.0}, Case{0.0, -0.08, 0.0}, Case{0.0, 0.0, 3.0 * kDeg},
      Case{0.0, 0.0, -3.0 * kDeg}, Case{0.05, 0.05, 1.5 * kDeg}})
  {
    const auto r = match_to_map(pts, map_, offset(kStart, k.along, k.across, k.yaw), mp);
    ASSERT_TRUE(r.valid) << r.reason << " (case " << k.along << " " << k.across << " " << k.yaw << ")";
    double along, across, dyaw;
    errors(r.pose, kStart, along, across, dyaw);
    EXPECT_NEAR(across, 0.0, 0.005) << "case " << k.across << " " << k.yaw;
    EXPECT_NEAR(dyaw, 0.0, 0.3 * kDeg) << "case " << k.across << " " << k.yaw;
    // along: no lines across the lane in view, so the first position stays
    EXPECT_NEAR(along, k.along, 0.03);
    double s_along, s_across;
    sigmas(r, kStart.yaw, s_along, s_across);
    EXPECT_GT(s_along, 0.2);       // the prior's 0.5 m, nearly
    EXPECT_LT(s_across, 0.005);
    EXPECT_LT(std::sqrt(r.cov[8]), 0.3 * kDeg);
    EXPECT_LT(r.rms_m, 0.01);
  }
}

TEST_F(HallMap, WhereLinesCrossAllThreeAreRecovered)
{
  const auto pts = detect_at(kStopJ2);
  ASSERT_GT(pts.size(), 40u);
  const MatchParams mp;
  struct Case {double along, across, yaw;};
  for (const Case k : {Case{0.06, 0.0, 0.0}, Case{-0.06, 0.04, 0.0}, Case{0.04, -0.05, 2.0 * kDeg},
      Case{-0.03, 0.03, -2.0 * kDeg}})
  {
    const auto r = match_to_map(pts, map_, offset(kStopJ2, k.along, k.across, k.yaw), mp);
    ASSERT_TRUE(r.valid) << r.reason;
    double along, across, dyaw;
    errors(r.pose, kStopJ2, along, across, dyaw);
    EXPECT_NEAR(along, 0.0, 0.01) << "case " << k.along << " " << k.across << " " << k.yaw;
    EXPECT_NEAR(across, 0.0, 0.005) << "case " << k.along << " " << k.across << " " << k.yaw;
    EXPECT_NEAR(dyaw, 0.0, 0.3 * kDeg);
    double s_along, s_across;
    sigmas(r, kStopJ2.yaw, s_along, s_across);
    EXPECT_LT(s_along, 0.02);   // the stop line and the cross lines fix it
    EXPECT_LT(s_across, 0.005);
  }
}

TEST_F(HallMap, CurveRecoversAcross)
{
  const auto pts = detect_at(kEastArc);
  ASSERT_GT(pts.size(), 40u);
  const auto r = match_to_map(pts, map_, offset(kEastArc, 0.0, 0.07, 1.0 * kDeg), MatchParams{});
  ASSERT_TRUE(r.valid) << r.reason;
  double along, across, dyaw;
  errors(r.pose, kEastArc, along, across, dyaw);
  EXPECT_NEAR(across, 0.0, 0.01);
  EXPECT_NEAR(dyaw, 0.0, 0.5 * kDeg);
  // Arcs: concentric lines hardly fix a rotation about the arc centre; the
  // fit's yaw and along error are coupled there. It comes out the same from
  // any start pose, with a small bias (measured 2026-12-09: +0.35 deg and
  // +1.3 cm here, own yaw sigma 0.59 deg) that the covariance covers.
  for (double a0 : {-0.05, 0.05}) {
    for (double y0 : {-1.0, 1.0}) {
      const auto q = match_to_map(pts, map_, offset(kEastArc, a0, 0.0, y0 * kDeg), MatchParams{});
      ASSERT_TRUE(q.valid) << q.reason;
      double al, ac, dy;
      errors(q.pose, kEastArc, al, ac, dy);
      EXPECT_NEAR(ac, 0.0, 0.005);
      EXPECT_NEAR(dy, dyaw, 0.05 * kDeg);   // independent of the start pose
      EXPECT_LT(std::abs(dy), 0.6 * kDeg);
      EXPECT_LT(std::abs(al), 0.03);
      EXPECT_GT(std::sqrt(q.cov[8]), std::abs(dy));   // the covariance covers it
    }
  }
}

TEST_F(HallMap, OnlyLinesAcrossTheLaneLeaveAcrossOpen)
{
  // On the cross road just before J2, heading north: the cross road's own
  // lines have ended, only the east-west road's lines (across) are in view.
  // The fit must say that the position across the cross road is unknown.
  const Pose2 mouth{1.1785, 1.0066, 1.4438};   // seen in the sim (82.7 deg)
  const auto pts = detect_at(mouth);
  ASSERT_GT(pts.size(), 20u);
  const auto r = match_to_map(pts, map_, offset(mouth, 0.0, 0.03, 0.5 * kDeg), MatchParams{});
  ASSERT_TRUE(r.valid) << r.reason;
  // across the cross road = course x here
  EXPECT_GT(std::sqrt(r.cov[0]), 0.1);
  EXPECT_LT(std::sqrt(r.cov[4]), 0.01);   // along it (course y) the lines fix it
}

TEST_F(HallMap, OutliersAreRejected)
{
  auto pts = detect_at(kStart);
  const std::size_t n_good = pts.size();
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> ux(0.6, 2.3), uy(-1.2, 1.2), off(0.04, 0.11);
  // Far outliers (outside the gate) and near ones (inside the gate, a few cm
  // beside the yellow line, all on one side): 30 % of the points.
  for (std::size_t i = 0; i < n_good * 3 / 10; ++i) {
    FloorPoint q;
    q.paint = kWhite;
    q.x = static_cast<float>(ux(rng));
    q.y = static_cast<float>(uy(rng));
    pts.push_back(q);
    FloorPoint near;
    near.paint = kYellow;
    near.x = static_cast<float>(ux(rng));
    near.y = static_cast<float>(0.2 + off(rng));   // the centre line is 0.2 m to the left
    pts.push_back(near);
  }
  const auto r = match_to_map(pts, map_, offset(kStart, 0.0, 0.05, 1.0 * kDeg), MatchParams{});
  ASSERT_TRUE(r.valid) << r.reason;
  double along, across, dyaw;
  errors(r.pose, kStart, along, across, dyaw);
  EXPECT_NEAR(across, 0.0, 0.01);
  EXPECT_NEAR(dyaw, 0.0, 0.5 * kDeg);
}

TEST_F(HallMap, InvalidFitsSayWhy)
{
  const auto pts = detect_at(kStart);
  // Too few points.
  std::vector<FloorPoint> few(pts.begin(), pts.begin() + 10);
  auto r = match_to_map(few, map_, kStart, MatchParams{});
  EXPECT_FALSE(r.valid);
  EXPECT_NE(r.reason.find("need 20"), std::string::npos) << r.reason;
  // A correction above the limit.
  MatchParams small;
  small.max_correction_m = 0.03;
  r = match_to_map(pts, map_, offset(kStart, 0.0, 0.08, 0.0), small);
  EXPECT_FALSE(r.valid);
  EXPECT_NE(r.reason.find("correction"), std::string::npos) << r.reason;
  // Nothing within the gate: far off.
  r = match_to_map(pts, map_, offset(kStart, 0.0, 0.5, 0.0), MatchParams{});
  EXPECT_FALSE(r.valid);
  // No points.
  r = match_to_map({}, map_, kStart, MatchParams{});
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.reason, "no line points in view");
}

TEST(LaneMap, NearestSegmentOfItsPaint)
{
  LineMap m;
  m.set({Segment{0, 0, 1, 0, kWhite}, Segment{0, 0.1, 1, 0.1, kYellow}}, 0.3);
  double d;
  EXPECT_EQ(m.nearest(0.5, 0.08, kWhite, 0.12, &d), 0);
  EXPECT_NEAR(d, 0.08, 1e-12);
  EXPECT_EQ(m.nearest(0.5, 0.08, kYellow, 0.12, &d), 1);
  EXPECT_NEAR(d, 0.02, 1e-12);
  EXPECT_EQ(m.nearest(0.5, 0.08, kRed, 0.12, &d), -1);
  EXPECT_EQ(m.nearest(0.5, 0.25, kWhite, 0.12, &d), -1);   // outside the gate
  EXPECT_EQ(m.nearest(1.1, 0.0, kWhite, 0.12, &d), 0);     // beyond the end, within the gate
  EXPECT_NEAR(d, 0.1, 1e-12);
  EXPECT_EQ(m.nearest(50.0, 50.0, kWhite, 0.12, &d), -1);  // off the grid
}

TEST(LaneMap, LinesFromTheSemanticMapByColour)
{
  visualization_msgs::msg::MarkerArray a;
  auto add = [&a](const std::string & ns, uint32_t rgb, const std::string & frame) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = frame;
      m.ns = ns;
      m.type = visualization_msgs::msg::Marker::LINE_STRIP;
      m.color.r = ((rgb >> 16) & 0xFF) / 255.0f;
      m.color.g = ((rgb >> 8) & 0xFF) / 255.0f;
      m.color.b = (rgb & 0xFF) / 255.0f;
      m.points.resize(3);
      m.points[1].x = 1.0;
      m.points[2].x = 1.0;
      m.points[2].y = 1.0;
      a.markers.push_back(m);
    };
  add("line", 0xEBEBE6, "course");       // white: 2 segments
  add("line", 0xEBBE1E, "course");       // yellow
  add("stop_line", 0xD72D28, "course");  // red
  add("lane_centre", 0xEBEBE6, "course");  // not paint
  add("line", 0x3C78D8, "course");       // blue: no paint
  add("line", 0xEBEBE6, "map");          // other frame
  std::size_t skipped = 0;
  const auto s = segments_from_semantic_map(a, "course", MapPaints{}, &skipped);
  ASSERT_EQ(s.size(), 6u);
  EXPECT_EQ(s[0].paint, kWhite);
  EXPECT_EQ(s[2].paint, kYellow);
  EXPECT_EQ(s[4].paint, kRed);
  EXPECT_EQ(skipped, 2u);
}

TEST_F(HallMap, PointsBehindPlatesObjectsAndWallsAreOccluded)
{
  const auto occ = occluders_from_semantic_map(markers_, "course");
  // 20 marker plates (one segment each), 7 objects and the hall (4 sides each).
  EXPECT_EQ(occ.size(), 20u + 7u * 4u + 4u);
  // From the place start, marker 1 at (-0.95, -2.70) stands 1.35 m ahead and
  // 0.5 m to the right (a plate across x = -0.95 from y = -2.83 to -2.57).
  FloorPoint behind;     // beyond the plate on the sight line
  behind.x = 1.9f;
  behind.y = -0.75f;
  FloorPoint before;     // on the edge line in front of the plate
  before.x = 1.0f;
  before.y = -0.2f;
  FloorPoint outside;    // beyond the south wall (y = -3.45)
  outside.x = 1.0f;
  outside.y = -1.4f;
  const Pose2 start{-2.3, -2.2, 0.0};
  const auto flags = occluded_points({behind, before, outside}, occ, start, 0.198, 0.018);
  ASSERT_EQ(flags.size(), 3u);
  EXPECT_EQ(flags[0], 1);
  EXPECT_EQ(flags[1], 0);
  EXPECT_EQ(flags[2], 1);
  // Nothing to hide behind: nothing occluded.
  EXPECT_EQ(occluded_points({behind}, {}, start, 0.198, 0.018)[0], 0);
}
