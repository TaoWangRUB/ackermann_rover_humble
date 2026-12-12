#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "frenet_pursuit_controller/feedforward_feedback.hpp"
#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/frenet_pursuit.hpp"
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

// Feed-forward plus feedback (feedforward_feedback.hpp).

TEST(FeedforwardFeedback, OnAnArcTheFeedforwardIsTheArcsCurvature)
{
  const double R = 2.2;
  std::vector<Point2> pts;
  for (double a = 0.0; a <= 1.5; a += 0.002) {
    pts.push_back({R * std::sin(a), R * (1.0 - std::cos(a))});
  }
  ReferenceLine ref;
  ASSERT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  const Trajectory traj = centreTrajectory(ref, 1.5);
  PurePursuitParams pp;
  pp.latency_s = 0.05;
  FeedforwardFeedbackParams ff;
  const double a = 1.0;
  const Pose2 pose{R * std::sin(a), R * (1.0 - std::cos(a)), a};
  FeedforwardFeedbackResult d;
  const auto r = feedforwardFeedback(ref, traj, pose, 1.5, 1.5 / R, R * a, pp, ff, 0.0, &d);
  EXPECT_NEAR(d.feedforward, 1.0 / R, 0.01);
  EXPECT_NEAR(r.feedforward, d.feedforward, 1e-12);
  // On the arc with its heading: no feedback.
  EXPECT_NEAR(d.lateral_error, 0.0, 2e-3);
  EXPECT_NEAR(d.heading_error, 0.0, 5e-3);
  EXPECT_NEAR(r.curvature, 1.0 / R, 0.02);
  // The pose was predicted latency_s ahead along the arc; the window's centre lies lead_s beyond.
  EXPECT_NEAR(r.s_predicted, R * a + 1.5 * 0.05, 3e-3);
  EXPECT_NEAR(std::hypot(r.target.x - R * std::sin(a + 1.5 * 0.10 / R),
    r.target.y - R * (1.0 - std::cos(a + 1.5 * 0.10 / R))), 0.0, 5e-3);
  EXPECT_NEAR(r.lookahead, feedbackLength(ff, 1.5), 1e-12);
}

TEST(FeedforwardFeedback, WindowTurnsACurvatureStepIntoARamp)
{
  // Straight 2 m, then an arc of r 1.1 m to the left (finely sampled).
  std::vector<Point2> pts;
  for (double x = 0.0; x < 2.0; x += 0.01) {
    pts.push_back({x, 0.0});
  }
  const double R = 1.1;
  for (double a = 0.0; a <= 1.5; a += 0.005) {
    pts.push_back({2.0 + R * std::sin(a), R * (1.0 - std::cos(a))});
  }
  ReferenceLine ref;
  ASSERT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  const Trajectory traj = centreTrajectory(ref, 1.0);
  // A window centred on the step: about half the arc's curvature; before it: about 0.
  EXPECT_NEAR(meanTrajectoryCurvature(ref, traj, 1.8, 2.2, 0.02), 0.5 / R, 0.08);
  EXPECT_NEAR(meanTrajectoryCurvature(ref, traj, 1.0, 1.4, 0.02), 0.0, 0.02);
  EXPECT_NEAR(meanTrajectoryCurvature(ref, traj, 2.6, 3.0, 0.02), 1.0 / R, 0.03);
  // Zero width: the point value.
  EXPECT_NEAR(meanTrajectoryCurvature(ref, traj, 2.8, 2.8, 0.02), traj.cartesian(ref, 2.8).kappa,
    1e-12);
  // In the law: at 1 m/s, 0.10 m before the step with the window over the step, part of the
  // turn is already commanded.
  PurePursuitParams pp;
  pp.latency_s = 0.0;
  FeedforwardFeedbackParams ff;
  ff.lead_s = 0.10;
  ff.window_s = 0.30;
  const auto r = feedforwardFeedback(ref, traj, {1.9, 0.0, 0.0}, 1.0, 0.0, 1.9, pp, ff);
  EXPECT_GT(r.feedforward, 0.2 / R);
  EXPECT_LT(r.feedforward, 0.8 / R);
}

TEST(FeedforwardFeedback, FeedbackSignsGainsAndLimits)
{
  std::vector<Point2> pts;
  for (double x = 0.0; x <= 6.0 + 1e-9; x += 0.05) {
    pts.push_back({x, 0.0});
  }
  ReferenceLine ref;
  ASSERT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  const Trajectory traj = centreTrajectory(ref, 1.0);
  PurePursuitParams pp;
  pp.latency_s = 0.0;
  FeedforwardFeedbackParams ff;
  ff.length_time_s = 0.5;
  ff.length_min_m = 0.25;
  ff.length_max_m = 0.6;
  ff.damping = 0.8;
  ff.max_approach_rad = 0.35;
  // Speed schedule of the length.
  EXPECT_DOUBLE_EQ(feedbackLength(ff, 0.0), 0.25);
  EXPECT_NEAR(feedbackLength(ff, 1.0), 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(feedbackLength(ff, 2.0), 0.6);
  const double l = 0.5;
  // 2 cm left, parallel: turn right with k_y e_y = e_y / l^2.
  FeedforwardFeedbackResult d;
  auto r = feedforwardFeedback(ref, traj, {1.0, 0.02, 0.0}, 1.0, 0.0, 1.0, pp, ff, 0.0, &d);
  EXPECT_NEAR(d.lateral_error, 0.02, 1e-4);
  EXPECT_NEAR(r.curvature, -0.02 / (l * l), 1e-3);
  // On the line, heading 0.05 rad to the left: turn right with k_psi = 2 zeta / l.
  r = feedforwardFeedback(ref, traj, {1.0, 0.0, 0.05}, 1.0, 0.0, 1.0, pp, ff, 0.0, &d);
  EXPECT_NEAR(d.heading_error, 0.05, 1e-6);
  EXPECT_NEAR(r.curvature, -2.0 * 0.8 / l * 0.05, 1e-3);
  // Mirror image to the right.
  r = feedforwardFeedback(ref, traj, {1.0, -0.02, 0.0}, 1.0, 0.0, 1.0, pp, ff, 0.0, &d);
  EXPECT_NEAR(r.curvature, 0.02 / (l * l), 1e-3);
  // 0.5 m left: the heading aimed at is the approach limit; heading along it: no turn.
  r = feedforwardFeedback(ref, traj, {1.0, 0.5, -0.35}, 1.0, 0.0, 1.0, pp, ff, 0.0, &d);
  EXPECT_NEAR(d.heading_ref, -0.35, 1e-12);
  EXPECT_NEAR(r.curvature, 0.0, 1e-3);
  // ... steeper than the limit toward the line: turn away from it (left), not on toward it.
  r = feedforwardFeedback(ref, traj, {1.0, 0.5, -0.6}, 1.0, 0.0, 1.0, pp, ff, 0.0, &d);
  EXPECT_GT(r.curvature, 0.0);
  // Curvature limit.
  r = feedforwardFeedback(ref, traj, {1.0, 0.3, 1.0}, 0.3, 0.0, 1.0, pp, ff, 0.0, &d);
  EXPECT_LT(r.raw_curvature, -pp.max_curvature);
  EXPECT_DOUBLE_EQ(r.curvature, -pp.max_curvature);
}

TEST(FeedforwardFeedback, TheControllerUsesTheSelectedLaw)
{
  // Straight 2 m into an arc of r 2.2 m (finely sampled).
  std::vector<Point2> pts;
  for (double x = 0.0; x < 2.0; x += 0.05) {
    pts.push_back({x, 0.0});
  }
  for (double a = 0.0; a <= 1.5; a += 0.01) {
    pts.push_back({2.0 + 2.2 * std::sin(a), 2.2 * (1.0 - std::cos(a))});
  }
  FrenetPursuitParams p;
  EXPECT_EQ(p.steering_law, SteeringLaw::kPurePursuit);
  FrenetPursuit pp_ctrl(p);
  ASSERT_EQ(pp_ctrl.setPath(pts), "");
  p.steering_law = SteeringLaw::kFeedforwardFeedback;
  FrenetPursuit ff_ctrl(p);
  ASSERT_EQ(ff_ctrl.setPath(pts), "");
  // On the arc, on the path: pure pursuit has no feed-forward term, the law its arc's curvature.
  const double a = 0.8;
  const Pose2 pose{2.0 + 2.2 * std::sin(a), 2.2 * (1.0 - std::cos(a)), a};
  const StepResult rp = pp_ctrl.step(pose, 0.5, 0.5 / 2.2, CollisionFn());
  const StepResult rf = ff_ctrl.step(pose, 0.5, 0.5 / 2.2, CollisionFn());
  ASSERT_EQ(rp.status, StepStatus::kOk);
  ASSERT_EQ(rf.status, StepStatus::kOk);
  EXPECT_DOUBLE_EQ(rp.pursuit.feedforward, 0.0);
  EXPECT_NEAR(rf.pursuit.feedforward, 1.0 / 2.2, 0.02);
  EXPECT_NEAR(rf.curvature, 1.0 / 2.2, 0.05);
  // The speed command and the stop logic are the law's neighbours, not its part.
  EXPECT_DOUBLE_EQ(rp.v, rf.v);
  EXPECT_NEAR(rf.yaw_rate, rf.v * rf.curvature, 1e-12);
}

TEST(FeedforwardFeedback, YawRateForThePredictedSpeed)
{
  std::vector<Point2> pts;
  for (double x = 0.0; x < 2.0; x += 0.05) {
    pts.push_back({x, 0.0});
  }
  for (double a = 0.0; a <= 1.5; a += 0.01) {
    pts.push_back({2.0 + 2.2 * std::sin(a), 2.2 * (1.0 - std::cos(a))});
  }
  FrenetPursuitParams p;
  p.planner.speed.v_max = 1.0;
  p.planner.speed.accel_max = 3.0;
  p.pursuit.latency_s = 0.10;
  p.pursuit.speed_latency_s = 0.10;
  p.yaw_rate_speed = YawRateSpeed::kPredicted;
  FrenetPursuit ctrl(p);
  ASSERT_EQ(ctrl.setPath(pts), "");
  const double a = 0.8;
  const Pose2 pose{2.0 + 2.2 * std::sin(a), 2.2 * (1.0 - std::cos(a)), a};
  // Measured 0.5 m/s, command higher: the yaw rate is for 0.5 + (v_cmd - 0.5)(1 - e^-1).
  const StepResult r = ctrl.step(pose, 0.5, 0.5 / 2.2, CollisionFn());
  ASSERT_GT(r.v, 0.5);
  const double v_yaw = 0.5 + (r.v - 0.5) * (1.0 - std::exp(-1.0));
  EXPECT_NEAR(r.yaw_rate, v_yaw * r.curvature, 1e-9);
}
