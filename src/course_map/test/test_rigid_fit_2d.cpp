#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

#include "course_map/rigid_fit_2d.hpp"

using course_map::Correspondence;
using course_map::FitOptions;
using course_map::Landmark;
using course_map::Point2;
using course_map::Transform2;
using course_map::fit_course_to_map;
using course_map::match_known;

namespace
{

// course -> map used to make the test data: p_course = T * p_map.
const Transform2 kTruth{1.5, -0.7, 35.0 * M_PI / 180.0};

Point2 inverse(const Transform2 & t, const Point2 & pc)
{
  const double c = std::cos(t.yaw);
  const double s = std::sin(t.yaw);
  const double dx = pc.x - t.x;
  const double dy = pc.y - t.y;
  return Point2{c * dx + s * dy, -s * dx + c * dy};
}

// Known markers in the course frame.
const std::map<int, Point2> kCourse{
  {1, {2.0, 0.5}}, {2, {2.0, -0.4}}, {3, {0.5, -2.0}}, {4, {-1.0, 1.0}}, {7, {3.0, 3.0}}};

Correspondence seen(int id, double noise_x = 0.0, double noise_y = 0.0)
{
  const Point2 pc = kCourse.at(id);
  Point2 pm = inverse(kTruth, pc);
  pm.x += noise_x;
  pm.y += noise_y;
  return Correspondence{id, pc, pm};
}

double yaw_diff(double a, double b)
{
  return std::fabs(std::atan2(std::sin(a - b), std::cos(a - b)));
}

}  // namespace

TEST(RigidFit2D, ExactThreeMarkers)
{
  const auto r = fit_course_to_map({seen(1), seen(2), seen(3)}, FitOptions{});
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_NEAR(r.transform.x, kTruth.x, 1e-9);
  EXPECT_NEAR(r.transform.y, kTruth.y, 1e-9);
  EXPECT_LT(yaw_diff(r.transform.yaw, kTruth.yaw), 1e-9);
  EXPECT_NEAR(r.rms_m, 0.0, 1e-9);
  EXPECT_EQ(r.used_ids, (std::vector<int>{1, 2, 3}));
  EXPECT_TRUE(r.rejected_ids.empty());
}

TEST(RigidFit2D, ExactTwoMarkersIsEnough)
{
  const auto r = fit_course_to_map({seen(1), seen(2)}, FitOptions{});
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_NEAR(r.transform.x, kTruth.x, 1e-9);
  EXPECT_NEAR(r.transform.y, kTruth.y, 1e-9);
  EXPECT_LT(yaw_diff(r.transform.yaw, kTruth.yaw), 1e-9);
  EXPECT_NEAR(r.baseline_m, 0.9, 1e-9);
}

TEST(RigidFit2D, NoisyMarkers)
{
  // Up to 1 cm per marker, the size of the errors seen inside Marker/MaxRange.
  const auto r = fit_course_to_map(
    {seen(1, 0.008, -0.004), seen(2, -0.006, 0.010), seen(3, 0.003, 0.007), seen(4, -0.009, -0.002)},
    FitOptions{});
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_NEAR(r.transform.x, kTruth.x, 0.02);
  EXPECT_NEAR(r.transform.y, kTruth.y, 0.02);
  EXPECT_LT(yaw_diff(r.transform.yaw, kTruth.yaw), 1.0 * M_PI / 180.0);
  EXPECT_GT(r.rms_m, 0.0);
  EXPECT_LT(r.rms_m, 0.012);
  EXPECT_EQ(r.used_ids.size(), 4u);
}

TEST(RigidFit2D, SingleMarkerIsNotEnough)
{
  const auto r = fit_course_to_map({seen(1)}, FitOptions{});
  EXPECT_FALSE(r.valid);
  EXPECT_NE(r.reason.find("need 2"), std::string::npos) << r.reason;
  EXPECT_TRUE(r.used_ids.empty());
}

TEST(RigidFit2D, NoMarkers)
{
  const auto r = fit_course_to_map({}, FitOptions{});
  EXPECT_FALSE(r.valid);
  EXPECT_NE(r.reason.find("need 2"), std::string::npos) << r.reason;
}

TEST(RigidFit2D, MarkersTooClose)
{
  // Two markers 0.3 m apart: the yaw would rest on a 0.3 m baseline.
  const std::vector<Correspondence> pts{
    {1, {0.0, 0.0}, inverse(kTruth, {0.0, 0.0})}, {2, {0.3, 0.0}, inverse(kTruth, {0.3, 0.0})}};
  const auto r = fit_course_to_map(pts, FitOptions{});
  EXPECT_FALSE(r.valid);
  EXPECT_NE(r.reason.find("too close"), std::string::npos) << r.reason;

  FitOptions wide;
  wide.min_baseline_m = 0.25;
  EXPECT_TRUE(fit_course_to_map(pts, wide).valid);
}

TEST(RigidFit2D, ResidualTooLarge)
{
  // The two landmarks are 8 cm further apart than the markers: about 4 cm
  // error each, above max_rms_m (3 cm) but within the inlier threshold.
  const auto r = fit_course_to_map({seen(1), seen(2, 0.0, 0.0)}, FitOptions{});
  ASSERT_TRUE(r.valid);
  Correspondence a = seen(1);
  Correspondence b = seen(2);
  const double dx = b.map.x - a.map.x;
  const double dy = b.map.y - a.map.y;
  const double len = std::hypot(dx, dy);
  b.map.x += 0.08 * dx / len;
  b.map.y += 0.08 * dy / len;
  const auto bad = fit_course_to_map({a, b}, FitOptions{});
  EXPECT_FALSE(bad.valid);
  EXPECT_NE(bad.reason.find("residual"), std::string::npos) << bad.reason;
  EXPECT_NEAR(bad.rms_m, 0.04, 1e-6);
}

TEST(RigidFit2D, UnknownIdsAreNotUsed)
{
  std::vector<Landmark> lms;
  for (int id : {2, 1, 17, 3, 42}) {
    const Point2 pm = kCourse.count(id) ? inverse(kTruth, kCourse.at(id)) : Point2{0.3, 0.1};
    lms.push_back(Landmark{id, pm});
  }
  std::map<int, Point2> known = kCourse;
  known.erase(7);
  std::vector<int> unknown;
  const auto pts = match_known(known, lms, &unknown);
  ASSERT_EQ(pts.size(), 3u);
  EXPECT_EQ(pts[0].id, 1);
  EXPECT_EQ(pts[1].id, 2);
  EXPECT_EQ(pts[2].id, 3);
  EXPECT_EQ(unknown, (std::vector<int>{17, 42}));

  const auto r = fit_course_to_map(pts, FitOptions{});
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_NEAR(r.transform.x, kTruth.x, 1e-9);
}

TEST(RigidFit2D, OnlyUnknownIdsMeansNotInitialised)
{
  std::vector<int> unknown;
  const auto pts = match_known(kCourse, {{17, {0.0, 0.0}}, {18, {1.0, 0.0}}}, &unknown);
  EXPECT_TRUE(pts.empty());
  EXPECT_EQ(unknown.size(), 2u);
  EXPECT_FALSE(fit_course_to_map(pts, FitOptions{}).valid);
}

TEST(RigidFit2D, WrongIdOutlierIsLeftOut)
{
  // Marker 7's landmark is really somewhere else (wrong id or false
  // detection). Three good markers outvote it.
  Correspondence wrong = seen(7);
  wrong.map = inverse(kTruth, {0.2, 0.9});
  const auto r = fit_course_to_map({seen(1), seen(2), seen(3), wrong}, FitOptions{});
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_EQ(r.used_ids, (std::vector<int>{1, 2, 3}));
  EXPECT_EQ(r.rejected_ids, (std::vector<int>{7}));
  EXPECT_NEAR(r.transform.x, kTruth.x, 1e-9);
  EXPECT_NEAR(r.transform.y, kTruth.y, 1e-9);
  EXPECT_LT(yaw_diff(r.transform.yaw, kTruth.yaw), 1e-9);
}

TEST(RigidFit2D, WrongIdWithOnlyTwoMarkersIsRejected)
{
  // With two markers there is no majority: one wrong id makes them disagree.
  Correspondence wrong = seen(2);
  wrong.map = inverse(kTruth, {0.2, 0.9});
  const auto r = fit_course_to_map({seen(1), wrong}, FitOptions{});
  EXPECT_FALSE(r.valid);
  EXPECT_NE(r.reason.find("disagree"), std::string::npos) << r.reason;
}

TEST(RigidFit2D, BiasedMarkersDoNotOutvoteAccurateOnes)
{
  // Seen in the range trial: far markers all appear about 0.35 m too close
  // (same direction), the two near ones are accurate. The three far ones agree
  // with each other within the inlier threshold but not within max_rms_m.
  const std::map<int, Point2> course{
    {1, {0.0, 0.5}}, {2, {0.0, -0.6}}, {3, {2.5, -0.4}}, {4, {3.0, 0.3}}, {5, {3.5, -0.1}}};
  std::vector<Correspondence> pts;
  const double shift[] = {0.0, 0.0, -0.27, -0.35, -0.42};
  int k = 0;
  for (const auto & [id, pc] : course) {
    Point2 shifted{pc.x + shift[k++], pc.y};
    pts.push_back(Correspondence{id, pc, inverse(kTruth, shifted)});
  }
  const auto r = fit_course_to_map(pts, FitOptions{});
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_EQ(r.used_ids, (std::vector<int>{1, 2}));
  EXPECT_EQ(r.rejected_ids, (std::vector<int>{3, 4, 5}));
  EXPECT_NEAR(r.transform.x, kTruth.x, 1e-6);
  EXPECT_NEAR(r.transform.y, kTruth.y, 1e-6);
}

TEST(RigidFit2D, MarkerAFewCentimetresOffIsDropped)
{
  // Range trial, 0.15 m markers with no Marker/MaxRange: radial errors of
  // 1.3, 0.6, 4.8, 6.0, 18.9 and 10.3 cm at 1.0 .. 3.5 m. The near markers
  // with one or two of the middle ones must win, not the far pair 5, 6.
  const std::map<int, Point2> course{
    {1, {1.0, 0.4}}, {2, {1.4, -0.5}}, {3, {2.0, 0.07}}, {4, {2.5, -0.44}}, {5, {3.0, 0.26}}, {6, {3.5, -0.18}}};
  const double shift[] = {0.013, 0.006, 0.048, 0.060, 0.189, 0.103};
  std::vector<Correspondence> pts;
  int k = 0;
  for (const auto & [id, pc] : course) {
    pts.push_back(Correspondence{id, pc, inverse(kTruth, Point2{pc.x + shift[k++], pc.y})});
  }
  const auto r = fit_course_to_map(pts, FitOptions{});
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_NE(std::find(r.used_ids.begin(), r.used_ids.end(), 1), r.used_ids.end());
  EXPECT_NE(std::find(r.used_ids.begin(), r.used_ids.end(), 2), r.used_ids.end());
  EXPECT_EQ(std::find(r.used_ids.begin(), r.used_ids.end(), 5), r.used_ids.end());
  EXPECT_LE(r.rms_m, 0.03);
  EXPECT_NEAR(r.transform.x, kTruth.x, 0.05);
  EXPECT_NEAR(r.transform.y, kTruth.y, 0.05);
  EXPECT_LT(yaw_diff(r.transform.yaw, kTruth.yaw), 1.5 * M_PI / 180.0);
}

TEST(RigidFit2D, MinMarkersThree)
{
  FitOptions three;
  three.min_markers = 3;
  EXPECT_FALSE(fit_course_to_map({seen(1), seen(2)}, three).valid);
  EXPECT_TRUE(fit_course_to_map({seen(1), seen(2), seen(3)}, three).valid);
}
