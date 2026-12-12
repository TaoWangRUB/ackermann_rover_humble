// The lane node's search as wide as the uncertainty (lane_acquire.hpp) on
// small made-up maps with exact floor points: tracking is today's single
// fit, a wide prior is recovered, a ridge is one solution, two places are
// an ambiguity; along needs support (one far point does not carry it) and
// far points are left out; a real frame (fixture) where one far point gave a
// wrong along at a small sigma. The study on the hall
// (test/study_lane_start.cpp) measures it on the real course with a noise
// model and on real frames.
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "course_map/lane_acquire.hpp"
#include "course_map/lane_marking.hpp"

namespace course_map
{
namespace lane
{
namespace
{

constexpr double kDeg = M_PI / 180.0;

struct Scene
{
  std::vector<Segment> segments;
  LineMap map;
  DistanceField field;
  void done()
  {
    field.build(segments);
    map.set(segments, 0.3);
  }
};

// Floor points (base_link) a rover at `truth` sees on the segments: every
// 3 cm, 0.3 to 2.0 m ahead, within +-0.8 m to the side.
std::vector<FloorPoint> view(const Scene & s, const Pose2 & truth)
{
  std::vector<FloorPoint> pts;
  const double c = std::cos(truth.yaw), sn = std::sin(truth.yaw);
  for (const auto & g : s.segments) {
    const double L = std::hypot(g.bx - g.ax, g.by - g.ay);
    const int n = static_cast<int>(L / 0.03);
    for (int i = 0; i <= n; ++i) {
      const double x = g.ax + (g.bx - g.ax) * i / std::max(1, n), y = g.ay + (g.by - g.ay) * i / std::max(1, n);
      const double dx = x - truth.x, dy = y - truth.y;
      const double bx = c * dx + sn * dy, by = -sn * dx + c * dy;
      if (bx < 0.3 || bx > 2.0 || std::abs(by) > 0.8) {
        continue;
      }
      FloorPoint p;
      p.x = static_cast<float>(bx);
      p.y = static_cast<float>(by);
      p.paint = g.paint;
      p.cxx = p.cyy = static_cast<float>(0.002 * 0.002);
      pts.push_back(p);
    }
  }
  return pts;
}

Pose2 offset(const Pose2 & p, double along, double across, double dyaw)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  return Pose2{p.x + c * along - s * across, p.y + s * along + c * across, p.yaw + dyaw};
}

// A lane (white edges at y = +-0.2) with a red stop line across it at x = 1.
Scene lane_with_stop_line(bool stop_line)
{
  Scene s;
  s.segments.push_back(Segment{-3.0, -0.2, 3.0, -0.2, kWhite});
  s.segments.push_back(Segment{-3.0, 0.2, 3.0, 0.2, kWhite});
  if (stop_line) {
    s.segments.push_back(Segment{1.0, -0.2, 1.0, 0.2, kRed});
  }
  s.done();
  return s;
}

double sigma_along(const MatchResult & r, double heading)
{
  const double c = std::cos(heading), s = std::sin(heading);
  return std::sqrt(c * c * r.cov[0] + 2 * c * s * r.cov[1] + s * s * r.cov[4]);
}

TEST(LaneAcquire, SmallUncertaintyIsTodaysSingleFit)
{
  const Scene s = lane_with_stop_line(true);
  const Pose2 truth{0.0, 0.0, 0.0};
  const auto pts = view(s, truth);
  ASSERT_GT(pts.size(), 100u);
  const Pose2 prior = offset(truth, 0.02, -0.01, 0.5 * kDeg);
  const MatchParams mp;
  const AcquireParams ap;
  const MatchResult today = match_to_map(pts, s.map, prior, mp);
  for (const Uncertainty u : {Uncertainty{}, Uncertainty{true, 0.015, 0.01, 0.8 * kDeg}}) {
    const LocateResult r = locate(pts, s.map, s.field, prior, u, mp, ap);
    EXPECT_FALSE(r.acquisition);
    EXPECT_EQ(r.acquire, "");
    EXPECT_EQ(r.fit.valid, today.valid);
    EXPECT_EQ(r.fit.pose.x, today.pose.x);
    EXPECT_EQ(r.fit.pose.y, today.pose.y);
    EXPECT_EQ(r.fit.pose.yaw, today.pose.yaw);
    for (int i = 0; i < 9; ++i) {
      EXPECT_EQ(r.fit.cov[static_cast<std::size_t>(i)], today.cov[static_cast<std::size_t>(i)]);
    }
    EXPECT_EQ(r.candidates, 0u);
    EXPECT_FALSE(r.profile_widened);   // a quadratic valley: the profile agrees with the fit
  }
}

TEST(LaneAcquire, ProfileOfAQuadraticValleyIsTheFitsVariance)
{
  // Two crossing lines fix the pose: the cost along the fit's weakest
  // direction is the quadratic the covariance describes, so the profile's
  // second moment reproduces the fit's variance and nothing is widened.
  Scene s;
  s.segments.push_back(Segment{-2.0, 0.0, 3.0, 0.0, kWhite});
  s.segments.push_back(Segment{1.0, -1.5, 1.0, 1.5, kWhite});
  s.done();
  const Pose2 truth{0.0, 0.05, 2.0 * kDeg};
  const auto pts = view(s, truth);
  ASSERT_GT(pts.size(), 80u);
  const MatchParams mp;
  for (const int rule : {kProfileMoment, kProfileReach}) {
    AcquireParams ap;
    ap.profile_rule = rule;
    // Tracking (no uncertainty known) and acquisition (a wide one).
    for (const Uncertainty u : {Uncertainty{}, Uncertainty{true, 0.08, 0.06, 4.0 * kDeg}}) {
      const LocateResult r = locate(pts, s.map, s.field, offset(truth, 0.01, -0.01, 0.3 * kDeg), u, mp, ap);
      ASSERT_TRUE(r.fit.valid) << r.fit.reason;
      EXPECT_EQ(r.acquisition, u.known);
      EXPECT_GT(r.profile_lambda, 0.0);
      EXPECT_GT(r.profile_steps, 0);
      if (rule == kProfileMoment) {
        EXPECT_NEAR(r.profile_var / r.profile_lambda, 1.0, 0.2) << "lambda " << r.profile_lambda;
      }
      EXPECT_FALSE(r.profile_widened) << "var " << r.profile_var << " lambda " << r.profile_lambda;
    }
  }
}

TEST(LaneAcquire, ASecondMinimumCloseByWidensATrackingFit)
{
  // A lane whose along position comes from a short red line only; the map
  // has a second red line 1 cm beyond it that the rover does not see. The
  // fit's local covariance knows only the line it matched; the cost profile
  // along finds the second minimum and the variance is widened to cover it.
  Scene s;
  s.segments.push_back(Segment{-3.0, -0.3, 3.0, -0.3, kWhite});
  s.segments.push_back(Segment{-3.0, 0.3, 3.0, 0.3, kWhite});
  s.segments.push_back(Segment{1.00, -0.1, 1.00, 0.1, kRed});
  s.segments.push_back(Segment{1.01, -0.1, 1.01, 0.1, kRed});
  s.done();
  Scene seen;
  seen.segments = {s.segments[0], s.segments[1], s.segments[2]};
  seen.done();
  const Pose2 truth{0.0, 0.0, 0.0};
  const auto pts = view(seen, truth);
  const MatchParams mp;
  const AcquireParams ap;   // the default rule
  const Pose2 prior = offset(truth, 0.002, 0.0, 0.0);
  const LocateResult r = locate(pts, s.map, s.field, prior, Uncertainty{}, mp, ap);
  ASSERT_TRUE(r.fit.valid) << r.fit.reason;
  const MatchResult today = match_to_map(pts, s.map, prior, mp);
  EXPECT_TRUE(r.profile_widened) << "var " << r.profile_var << " lambda " << r.profile_lambda;
  EXPECT_GT(sigma_along(r.fit, 0.0), 2.0 * sigma_along(today, 0.0));
  EXPECT_EQ(r.fit.pose.x, today.pose.x);   // the pose stays the fit's
}

TEST(LaneAcquire, WidePriorIsRecoveredWhereTodaysFitIsNot)
{
  const Scene s = lane_with_stop_line(true);
  const Pose2 truth{0.0, 0.0, 0.0};
  const auto pts = view(s, truth);
  // 0.17 m along, 0.11 m across, 7 deg off: beyond today's correction limits.
  const Pose2 prior = offset(truth, 0.17, -0.11, 7.0 * kDeg);
  const MatchParams mp;
  EXPECT_FALSE(match_to_map(pts, s.map, prior, mp).valid);
  const LocateResult r = locate(pts, s.map, s.field, prior, Uncertainty{true, 0.08, 0.06, 4.0 * kDeg}, mp,
      AcquireParams{});
  EXPECT_TRUE(r.acquisition);
  EXPECT_GT(r.candidates, 100u);
  EXPECT_GE(r.refined, 1u);
  ASSERT_EQ(r.acquire, "ok") << r.fit.reason;
  ASSERT_TRUE(r.fit.valid) << r.fit.reason;
  EXPECT_NEAR(r.fit.pose.x, truth.x, 0.01);
  EXPECT_NEAR(r.fit.pose.y, truth.y, 0.005);
  EXPECT_NEAR(r.fit.pose.yaw, truth.yaw, 0.3 * kDeg);
}

TEST(LaneAcquire, ARidgeIsOneSolutionWithALargeVariance)
{
  // Two parallel lines only: along cannot be seen.
  const Scene s = lane_with_stop_line(false);
  const Pose2 truth{0.0, 0.0, 0.0};
  const auto pts = view(s, truth);
  const Pose2 prior = offset(truth, 0.15, 0.05, 3.0 * kDeg);
  const LocateResult r = locate(pts, s.map, s.field, prior, Uncertainty{true, 0.10, 0.06, 4.0 * kDeg},
      MatchParams{}, AcquireParams{});
  EXPECT_TRUE(r.acquisition);
  EXPECT_FALSE(r.ambiguous);
  ASSERT_EQ(r.acquire, "ok") << r.fit.reason;
  EXPECT_NEAR(r.fit.pose.y, truth.y, 0.005);
  EXPECT_NEAR(r.fit.pose.yaw, truth.yaw, 0.3 * kDeg);
  EXPECT_GT(sigma_along(r.fit, r.fit.pose.yaw), 0.1);
}

TEST(LaneAcquire, TwoPlacesThatLookTheSameAreAnAmbiguity)
{
  // Four equal white lines 0.3 m apart; the rover sees the two beside it.
  Scene s;
  for (double y : {-0.3, 0.0, 0.3, 0.6}) {
    s.segments.push_back(Segment{-3.0, y, 3.0, y, kWhite});
  }
  s.done();
  const Pose2 truth{0.0, 0.15, 0.0};
  std::vector<FloorPoint> pts;
  for (const auto & p : view(s, truth)) {
    if (std::abs(p.y) < 0.2) {
      pts.push_back(p);
    }
  }
  ASSERT_GT(pts.size(), 80u);
  // The prior halfway: the truth and the place 0.3 m to the left are both
  // inside the window (+-2.5 sigma across = +-0.35 m).
  const Pose2 prior = offset(truth, 0.0, 0.14, 1.0 * kDeg);
  const LocateResult r = locate(pts, s.map, s.field, prior, Uncertainty{true, 0.08, 0.14, 2.0 * kDeg},
      MatchParams{}, AcquireParams{});
  EXPECT_TRUE(r.acquisition);
  EXPECT_EQ(r.acquire, "ambiguous") << r.fit.reason;
  EXPECT_TRUE(r.ambiguous);
  EXPECT_FALSE(r.fit.valid);
  EXPECT_GE(r.solutions, 2u);
  EXPECT_NEAR(r.second_fraction, r.best_fraction, 0.05);
  // With a window that holds only the truth it is found.
  const LocateResult r2 = locate(pts, s.map, s.field, offset(truth, 0.0, 0.05, 1.0 * kDeg),
      Uncertainty{true, 0.08, 0.05, 2.0 * kDeg}, MatchParams{}, AcquireParams{});
  ASSERT_EQ(r2.acquire, "ok") << r2.fit.reason;
  EXPECT_NEAR(r2.fit.pose.y, truth.y, 0.005);
}

TEST(LaneAcquire, NothingInViewIsNoFit)
{
  const Scene s = lane_with_stop_line(true);
  const LocateResult r = locate({}, s.map, s.field, Pose2{0, 0, 0}, Uncertainty{true, 0.1, 0.1, 5.0 * kDeg},
      MatchParams{}, AcquireParams{});
  EXPECT_TRUE(r.acquisition);
  EXPECT_EQ(r.acquire, "no_fit");
  EXPECT_FALSE(r.fit.valid);
}

// --- support and range -------------------------------------------------------------

// Two lane edges along x (no along information at all) seen from 0.3 to 1.5 m
// ahead every 3 cm, and n_far points on an oblique white segment about 2.3 m
// ahead (18 deg to the heading): those carry all of the along information.
struct FarScene
{
  Scene s;
  std::vector<FloorPoint> pts;
};

FarScene lane_and_far_points(int n_far)
{
  FarScene f;
  const double a = 18.0 * kDeg;
  f.s.segments.push_back(Segment{-1.0, -0.2, 3.0, -0.2, kWhite});
  f.s.segments.push_back(Segment{-1.0, 0.2, 3.0, 0.2, kWhite});
  f.s.segments.push_back(Segment{2.2, 0.5, 2.2 + 0.4 * std::cos(a), 0.5 + 0.4 * std::sin(a), kWhite});
  f.s.done();
  auto add = [&f](double x, double y) {
      FloorPoint p;
      p.x = static_cast<float>(x);
      p.y = static_cast<float>(y);
      p.paint = kWhite;
      p.cxx = p.cyy = static_cast<float>(0.002 * 0.002);
      f.pts.push_back(p);
    };
  for (int i = 0; i <= 40; ++i) {
    add(0.3 + 0.03 * i, -0.2);
    add(0.3 + 0.03 * i, 0.2);
  }
  for (int i = 0; i < n_far; ++i) {
    const double t = 0.05 + 0.02 * i;
    add(2.2 + t * std::cos(a), 0.5 + t * std::sin(a));
  }
  return f;
}

AcquireParams with_support(double fit_max_x = 0.0)
{
  AcquireParams ap;
  ap.support_min_points = 3;
  ap.support_share = 0.03;
  ap.fit_max_x_m = fit_max_x;
  return ap;
}

TEST(LaneAcquire, OneFarPointDoesNotCarryAlong)
{
  const FarScene f = lane_and_far_points(1);
  const Pose2 truth{0.0, 0.0, 0.0};
  const MatchParams mp;
  const LocateResult plain = locate(f.pts, f.s.map, f.s.field, truth, Uncertainty{}, mp, AcquireParams{});
  const LocateResult sup = locate(f.pts, f.s.map, f.s.field, truth, Uncertainty{}, mp, with_support());
  ASSERT_TRUE(plain.fit.valid) << plain.fit.reason;
  ASSERT_TRUE(sup.fit.valid) << sup.fit.reason;
  // Without the rule one point says along to 2 cm.
  EXPECT_LT(std::sqrt(plain.fit.cov[0]), 0.03);
  // With it along is at the weak prior's level (0.5 m); the pose is the same.
  EXPECT_NEAR(std::sqrt(sup.fit.cov[0]), mp.prior_sigma_xy_m, 0.05);
  EXPECT_EQ(sup.fit.pose.x, plain.fit.pose.x);
  EXPECT_EQ(sup.fit.pose.y, plain.fit.pose.y);
  EXPECT_EQ(sup.fit.pose.yaw, plain.fit.pose.yaw);
  EXPECT_EQ(sup.support_left_out, 3u);
  // The far point is the top contributor to the weakest direction (the rest
  // is spread thin over the 82 edge points).
  EXPECT_GT(sup.support_top_share, 0.8);
  // Across and yaw come from the edges: hardly changed.
  EXPECT_LT(std::sqrt(sup.fit.cov[4]), 1.3 * std::sqrt(plain.fit.cov[4]));
  EXPECT_LT(std::sqrt(sup.fit.cov[8]), 1.3 * std::sqrt(plain.fit.cov[8]));
  // m = 0: the fit's own covariance.
  const SupportResult none = support_covariance(f.pts, f.s.map, mp, plain.fit, 0);
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_EQ(none.cov[i], plain.fit.cov[i]) << i;
  }
}

TEST(LaneAcquire, TenFarPointsStillCarryAlong)
{
  const FarScene f = lane_and_far_points(10);
  const Pose2 truth{0.0, 0.0, 0.0};
  const LocateResult plain = locate(f.pts, f.s.map, f.s.field, truth, Uncertainty{}, MatchParams{}, AcquireParams{});
  const LocateResult sup = locate(f.pts, f.s.map, f.s.field, truth, Uncertainty{}, MatchParams{}, with_support());
  ASSERT_TRUE(plain.fit.valid && sup.fit.valid);
  EXPECT_EQ(sup.support_left_out, 3u);   // 3 % of 92 matched is below 3
  const double ratio = std::sqrt(sup.fit.cov[0] / plain.fit.cov[0]);
  EXPECT_GT(ratio, 1.0);
  EXPECT_LT(ratio, 1.3);   // sqrt(10 / 7) = 1.20: seven points that agree still carry it
}

TEST(LaneAcquire, PointsBeyondTheRangeAreNotUsed)
{
  const FarScene f = lane_and_far_points(10);
  const LocateResult r = locate(f.pts, f.s.map, f.s.field, Pose2{0, 0, 0}, Uncertainty{}, MatchParams{},
      with_support(2.0));
  ASSERT_TRUE(r.fit.valid) << r.fit.reason;
  EXPECT_EQ(r.fit.points, 82u);
  EXPECT_NEAR(std::sqrt(r.fit.cov[0]), MatchParams{}.prior_sigma_xy_m, 0.05);
}

// A real frame (simulator, lane node frame dump; study_lane_start realframe
// with REAL_FIXTURE): D1 frame 151 replayed with the start error 0.10 m /
// 0.08 m / 8 deg. One far point (2.36 m ahead, on an arc chord, 3.4 cm off the
// paint as laid at the truth) carries 93 % of the along information: the
// search's fit is 10 cm off along at a sigma of 3.5 cm.
struct Fixture
{
  Scene s;
  Pose2 truth, prior;
  Uncertainty u;
  std::vector<FloorPoint> pts;
};

bool load_fixture(const std::string & path, Fixture & fx)
{
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream is(line);
    std::string tag;
    is >> tag;
    if (tag == "truth") {
      is >> fx.truth.x >> fx.truth.y >> fx.truth.yaw;
    } else if (tag == "prior") {
      is >> fx.prior.x >> fx.prior.y >> fx.prior.yaw;
    } else if (tag == "u") {
      int k = 0;
      is >> k >> fx.u.along >> fx.u.across >> fx.u.yaw;
      fx.u.known = k != 0;
    } else if (tag == "s") {
      unsigned paint = 0;
      Segment g{};
      is >> paint >> g.ax >> g.ay >> g.bx >> g.by;
      g.paint = static_cast<uint8_t>(paint);
      fx.s.segments.push_back(g);
    } else if (tag == "p") {
      unsigned paint = 0;
      FloorPoint p;
      is >> p.x >> p.y >> paint >> p.cxx >> p.cxy >> p.cyy;
      p.paint = static_cast<uint8_t>(paint);
      fx.pts.push_back(p);
    }
  }
  fx.s.done();
  return !fx.s.segments.empty() && !fx.pts.empty();
}

double along_error(const Pose2 & p, const Pose2 & truth)
{
  return std::cos(truth.yaw) * (p.x - truth.x) + std::sin(truth.yaw) * (p.y - truth.y);
}

double along_sigma(const std::array<double, 9> & C, double heading)
{
  const double c = std::cos(heading), s = std::sin(heading);
  return std::sqrt(c * c * C[0] + 2.0 * c * s * C[1] + s * s * C[4]);
}

TEST(LaneAcquire, RealFrameOneFarPointOnAnArcChord)
{
  Fixture fx;
  ASSERT_TRUE(load_fixture(std::string(COURSE_MAP_SOURCE_DIR) + "/test/fixtures/lane_frame_d1_151.txt", fx));
  ASSERT_EQ(fx.pts.size(), 129u);
  ASSERT_TRUE(fx.u.known);
  const MatchParams mp;
  const LocateResult plain = locate(fx.pts, fx.s.map, fx.s.field, fx.prior, fx.u, mp, AcquireParams{});
  ASSERT_TRUE(plain.fit.valid) << plain.fit.reason;
  EXPECT_TRUE(plain.acquisition);
  const double e = along_error(plain.fit.pose, fx.truth);
  const double s0 = along_sigma(plain.fit.cov, fx.truth.yaw);
  EXPECT_NEAR(e, -0.10, 0.01);
  EXPECT_LT(s0, 0.045);
  EXPECT_GT(std::abs(e) / s0, 2.2);
  // Along needs support: the same pose, along at the weak prior's level.
  const LocateResult sup = locate(fx.pts, fx.s.map, fx.s.field, fx.prior, fx.u, mp, with_support());
  ASSERT_TRUE(sup.fit.valid) << sup.fit.reason;
  EXPECT_EQ(sup.fit.pose.x, plain.fit.pose.x);
  EXPECT_EQ(sup.fit.pose.y, plain.fit.pose.y);
  EXPECT_GT(along_sigma(sup.fit.cov, fx.truth.yaw), 0.3);
  EXPECT_GT(sup.support_top_share, 0.9);
  // With the range limit too (the node's settings): 3 points beyond 2.3 m
  // left out, the error within 2 sigma.
  const LocateResult near = locate(fx.pts, fx.s.map, fx.s.field, fx.prior, fx.u, mp, with_support(2.3));
  ASSERT_TRUE(near.fit.valid) << near.fit.reason;
  EXPECT_EQ(near.fit.points, fx.pts.size() - 3);
  EXPECT_LT(std::abs(along_error(near.fit.pose, fx.truth)) / along_sigma(near.fit.cov, fx.truth.yaw), 2.0);
}

TEST(LaneAcquire, DistanceField)
{
  const Scene s = lane_with_stop_line(true);
  EXPECT_FALSE(s.field.empty());
  EXPECT_NEAR(s.field.distance(0.0, -0.2, kWhite), 0.0, 0.008);
  EXPECT_NEAR(s.field.distance(0.0, -0.1, kWhite), 0.1, 0.008);
  EXPECT_NEAR(s.field.distance(1.0, 0.0, kRed), 0.0, 0.008);
  EXPECT_NEAR(s.field.distance(0.0, 0.0, kRed), 0.25, 1e-9);     // beyond the field's range
  EXPECT_NEAR(s.field.distance(50.0, 0.0, kWhite), 0.25, 1e-9);  // outside the map
}

}  // namespace
}  // namespace lane
}  // namespace course_map
