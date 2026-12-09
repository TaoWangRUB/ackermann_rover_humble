#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/pure_pursuit.hpp"

using namespace frenet_pursuit_controller;  // NOLINT

namespace
{

Trajectory centreTrajectory(const ReferenceLine & ref, double v)
{
  FrenetPlanner planner;
  FrenetState st;
  st.s = 0.0;
  st.v = v;
  return planner.plan(ref, st, v, ref.length(), CollisionFn{});
}

}  // namespace

TEST(PurePursuit, PredictPoseOnAnArc)
{
  const Pose2 p0{1.0, 2.0, 0.3};
  // Straight.
  auto p = predictPose(p0, 0.5, 0.0, 2.0);
  EXPECT_NEAR(p.x, 1.0 + std::cos(0.3), 1e-9);
  EXPECT_NEAR(p.y, 2.0 + std::sin(0.3), 1e-9);
  // Quarter circle of radius 0.5 (v 0.5, w 1, t = pi/2).
  p = predictPose({0.0, 0.0, 0.0}, 0.5, 1.0, M_PI / 2.0);
  EXPECT_NEAR(p.x, 0.5, 1e-9);
  EXPECT_NEAR(p.y, 0.5, 1e-9);
  EXPECT_NEAR(p.yaw, M_PI / 2.0, 1e-9);
}

TEST(PurePursuit, LookaheadClamp)
{
  PurePursuitParams pp;
  pp.lookahead_time_s = 0.6;
  pp.lookahead_min_m = 0.25;
  pp.lookahead_max_m = 0.6;
  EXPECT_DOUBLE_EQ(lookaheadDistance(pp, 0.0), 0.25);
  EXPECT_NEAR(lookaheadDistance(pp, 0.5), 0.30, 1e-12);
  EXPECT_DOUBLE_EQ(lookaheadDistance(pp, 2.0), 0.6);
}

TEST(PurePursuit, OnACircleTheCurvatureIsTheCircles)
{
  const double R = 0.7;
  std::vector<Point2> pts;
  for (double a = 0.0; a <= 1.5 * M_PI; a += 0.005) {
    pts.push_back({R * std::sin(a), R * (1.0 - std::cos(a))});
  }
  ReferenceLine ref;
  ASSERT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  const Trajectory traj = centreTrajectory(ref, 0.5);
  PurePursuitParams pp;
  pp.latency_s = 0.0;
  // On the circle at angle 1 rad, heading along it.
  const double a = 1.0;
  const Pose2 pose{R * std::sin(a), R * (1.0 - std::cos(a)), a};
  const auto r = purePursuit(ref, traj, pose, 0.5, 0.5 / R, R * a, pp);
  EXPECT_NEAR(r.curvature, 1.0 / R, 0.01);
  EXPECT_NEAR(r.lookahead, 0.30, 1e-3);
  // With latency the pose is predicted along the arc: same answer.
  pp.latency_s = 0.25;
  const auto rl = purePursuit(ref, traj, pose, 0.5, 0.5 / R, R * a, pp);
  EXPECT_NEAR(rl.curvature, 1.0 / R, 0.01);
  EXPECT_NEAR(rl.s_predicted, R * a + 0.125, 2e-3);
}

TEST(PurePursuit, SteersBackToTheLineAndHoldsPastTheEnd)
{
  std::vector<Point2> pts;
  for (double x = 0.0; x <= 3.0 + 1e-9; x += 0.05) {
    pts.push_back({x, 0.0});
  }
  ReferenceLine ref;
  ASSERT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  const Trajectory traj = centreTrajectory(ref, 0.5);
  PurePursuitParams pp;
  pp.latency_s = 0.0;
  // 5 cm left of the line, parallel: turn right; 2 y / L^2 with y = -0.05, L = 0.3.
  auto r = purePursuit(ref, traj, {1.0, 0.05, 0.0}, 0.5, 0.0, 1.0, pp);
  EXPECT_LT(r.curvature, 0.0);
  EXPECT_NEAR(r.curvature, 2.0 * -0.05 / (0.3 * 0.3), 0.02);
  // Near the end, the target lies on the straight extension: no pull.
  r = purePursuit(ref, traj, {2.9, 0.0, 0.0}, 0.5, 0.0, 2.9, pp);
  EXPECT_NEAR(r.target.y, 0.0, 1e-6);
  EXPECT_GT(r.target.x, 3.0);
  EXPECT_NEAR(r.curvature, 0.0, 1e-6);
  // Curvature limit.
  r = purePursuit(ref, traj, {1.0, 0.25, -0.8}, 0.0, 0.0, 1.0, pp);
  EXPECT_LE(std::fabs(r.curvature), pp.max_curvature + 1e-12);
}
