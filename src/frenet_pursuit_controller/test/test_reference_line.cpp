#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "frenet_pursuit_controller/reference_line.hpp"
#include "hall_routes.hpp"

using frenet_pursuit_controller::Point2;
using frenet_pursuit_controller::ReferenceLine;
using frenet_pursuit_controller::ReferenceLineParams;

namespace
{

/// Distance of (x, y) from the true centre polyline (dense).
double distanceToTrue(const std::vector<hall::TruePoint> & c, double x, double y)
{
  double best = 1e9;
  for (std::size_t i = 0; i + 1 < c.size(); ++i) {
    const double vx = c[i + 1].x - c[i].x;
    const double vy = c[i + 1].y - c[i].y;
    const double l2 = vx * vx + vy * vy;
    double t = l2 > 0 ? ((x - c[i].x) * vx + (y - c[i].y) * vy) / l2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    best = std::min(best, std::hypot(x - (c[i].x + t * vx), y - (c[i].y + t * vy)));
  }
  return best;
}

}  // namespace

TEST(ReferenceLine, StraightPath)
{
  std::vector<Point2> pts;
  for (int i = 0; i <= 100; ++i) {
    pts.push_back({0.05 * i, 1.0});
  }
  ReferenceLine ref;
  ASSERT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  EXPECT_NEAR(ref.length(), 5.0, 1e-6);
  EXPECT_LT(ref.maxAbsCurvature(), 1e-6);
  const auto p = ref.at(2.5);
  EXPECT_NEAR(p.x, 2.5, 1e-6);
  EXPECT_NEAR(p.y, 1.0, 1e-6);
  EXPECT_NEAR(p.theta, 0.0, 1e-9);
  // Straight extensions past both ends.
  const auto e = ref.at(6.0);
  EXPECT_NEAR(e.x, 6.0, 1e-6);
  EXPECT_NEAR(e.y, 1.0, 1e-6);
  const auto b = ref.at(-0.5);
  EXPECT_NEAR(b.x, -0.5, 1e-6);
  EXPECT_NEAR(b.y, 1.0, 1e-6);
  // Knots: two corners only, then at most 0.25 m apart.
  EXPECT_EQ(ref.knots().size(), 21u);
}

TEST(ReferenceLine, ProjectionSignAndExtension)
{
  std::vector<Point2> pts{{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}};
  ReferenceLine ref;
  ASSERT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  auto pr = ref.project(1.3, 0.1, ref.sMin(), ref.sMax());
  EXPECT_NEAR(pr.s, 1.3, 1e-6);
  EXPECT_NEAR(pr.d, 0.1, 1e-6);
  pr = ref.project(1.3, -0.07, ref.sMin(), ref.sMax());
  EXPECT_NEAR(pr.d, -0.07, 1e-6);
  // Past the end and before the start (on the straight extensions).
  pr = ref.project(2.4, 0.05, ref.sMin(), ref.sMax());
  EXPECT_NEAR(pr.s, 2.4, 1e-6);
  EXPECT_NEAR(pr.d, 0.05, 1e-6);
  pr = ref.project(-0.3, -0.05, ref.sMin(), ref.sMax());
  EXPECT_NEAR(pr.s, -0.3, 1e-6);
  EXPECT_NEAR(pr.d, -0.05, 1e-6);
  // Beyond the table: still on the straight continuation.
  pr = ref.project(9.0, 0.0, ref.sMin(), ref.sMax());
  EXPECT_NEAR(pr.s, 9.0, 1e-6);
}

TEST(ReferenceLine, ReversalIsRefused)
{
  std::vector<Point2> pts;
  for (int i = 0; i <= 20; ++i) {
    pts.push_back({0.05 * i, 0.0});
  }
  for (int i = 19; i >= 10; --i) {
    pts.push_back({0.05 * i, 0.0});
  }
  ReferenceLine ref;
  const std::string err = ref.build(pts, ReferenceLineParams{});
  EXPECT_NE(err.find("reverses"), std::string::npos) << err;
  EXPECT_FALSE(ref.valid());
}

TEST(ReferenceLine, TooShortIsRefused)
{
  ReferenceLine ref;
  EXPECT_NE(ref.build({{1.0, 1.0}, {1.0, 1.0}}, ReferenceLineParams{}), "");
  EXPECT_NE(ref.build({{1.0, 1.0}}, ReferenceLineParams{}), "");
}

// The route's chords (18 degrees per node at radius 0.70 m) must not reach the
// curvature, and the line must lie on the true arc, not on the chords.
class JunctionChords : public ::testing::TestWithParam<std::vector<std::string>>
{
};

TEST_P(JunctionChords, CurvatureAndPositionFollowTheArc)
{
  // Straight 2 m (synthetic, ending where the connector starts), the connector, straight 2 m.
  const auto conn = hall::route(GetParam());
  const auto & c0 = conn.front().segments.front();
  std::vector<hall::Piece> r;
  r.push_back(hall::straight(c0.x - 2.0 * std::cos(c0.yaw), c0.y - 2.0 * std::sin(c0.yaw), c0.yaw, 2.0));
  r.insert(r.end(), conn.begin(), conn.end());
  const auto end = hall::pieceAt(conn.back(), conn.back().length());
  r.push_back(hall::straight(end.x, end.y, end.theta, 2.0));

  const auto path = hall::routePath(r);
  const auto truth = hall::trueCentre(r);
  ReferenceLine ref;
  ASSERT_EQ(ref.build(path, ReferenceLineParams{}), "");

  double k_true = 0.0;
  double arc_from = 1e9;
  double arc_to = -1e9;
  double total = 0.0;
  for (const auto & tp : truth) {
    total = std::max(total, tp.s);
    if (std::fabs(tp.kappa) > 1e-9) {
      k_true = std::max(k_true, std::fabs(tp.kappa));
      arc_from = std::min(arc_from, tp.s);
      arc_to = std::max(arc_to, tp.s);
    }
  }
  double max_dev = 0.0;
  double max_k = 0.0;
  double max_k_err_mid = 0.0;  // more than one knot spacing inside the arc
  double max_k_straight = 0.0;  // 0.3 m or more from the arc
  for (double s = 0.0; s <= ref.length(); s += 0.01) {
    const auto p = ref.at(s);
    max_dev = std::max(max_dev, distanceToTrue(truth, p.x, p.y));
    max_k = std::max(max_k, std::fabs(p.kappa));
    if (s > arc_from + 0.3 && s < arc_to - 0.3) {
      max_k_err_mid = std::max(max_k_err_mid, std::fabs(std::fabs(p.kappa) - k_true));
    }
    if (s < arc_from - 0.3 || s > arc_to + 0.3) {
      max_k_straight = std::max(max_k_straight, std::fabs(p.kappa));
    }
  }
  // Chord sagitta for comparison: c^2 / (8 R).
  const double arc_len = arc_to - arc_from;
  const double chord = arc_len / std::ceil(arc_len / 0.25);
  const double sagitta = chord * chord * k_true / 8.0;
  RecordProperty("max_deviation_mm", std::to_string(max_dev * 1000.0));
  std::printf("[ref] %s: R %.2f m, chord %.3f m (sagitta %.1f mm): line within %.2f mm of the true "
    "centre; |kappa| max %.3f (true %.3f), mid-arc error %.3f, on the straights <= %.3f 1/m\n",
    GetParam().front().c_str(), 1.0 / k_true, chord, sagitta * 1000.0, max_dev * 1000.0, max_k,
    k_true, max_k_err_mid, max_k_straight);
  // On the true arc: the chords are up to the sagitta inside it; the spline
  // through the nodes only rounds the curvature step where the arc begins and ends.
  EXPECT_LT(max_dev, 0.0025);
  EXPECT_LT(max_dev, sagitta / 3.0);
  EXPECT_LT(max_k, 1.2 * k_true);       // no kink spikes (an 18 deg kink in 5 cm poses: 6 1/m)
  EXPECT_LT(max_k_err_mid, 0.10 * k_true);
  EXPECT_LT(max_k_straight, 0.15);
  EXPECT_NEAR(ref.length(), total, 0.01);
}

INSTANTIATE_TEST_SUITE_P(Hall, JunctionChords, ::testing::Values(
    std::vector<std::string>{"J2/side_right"},     // right turn, radius 0.70 m
    std::vector<std::string>{"J1/through_left"},   // left turn, radius 1.10 m
    std::vector<std::string>{"loop/B2"}));          // loop arc, radius 1.8 m

TEST(ReferenceLine, SimplifyKeepsCornersOnly)
{
  std::vector<Point2> pts;
  for (int i = 0; i <= 20; ++i) {
    pts.push_back({0.05 * i, 0.0});
  }
  for (int i = 1; i <= 20; ++i) {
    pts.push_back({1.0, 0.05 * i});
  }
  const auto s = frenet_pursuit_controller::simplifyPolyline(pts, 0.003);
  ASSERT_EQ(s.size(), 3u);
  EXPECT_NEAR(s[1].x, 1.0, 1e-9);
  EXPECT_NEAR(s[1].y, 0.0, 1e-9);
}
