#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "frenet_pursuit_controller/frenet.hpp"
#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/speed_profile.hpp"
#include "hall_routes.hpp"

using namespace frenet_pursuit_controller;  // NOLINT

namespace
{

ReferenceLine straightRef(double length = 10.0)
{
  std::vector<Point2> pts;
  for (double x = 0.0; x <= length + 1e-9; x += 0.05) {
    pts.push_back({x, 0.0});
  }
  ReferenceLine ref;
  EXPECT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  return ref;
}

ReferenceLine arcRef(double radius)
{
  std::vector<Point2> pts;
  for (double a = 0.0; a <= M_PI + 1e-9; a += 0.01) {
    pts.push_back({radius * std::sin(a), radius * (1.0 - std::cos(a))});
  }
  ReferenceLine ref;
  EXPECT_EQ(ref.build(pts, ReferenceLineParams{}), "");
  return ref;
}

}  // namespace

TEST(Quintic, BoundaryConditionsAndJerk)
{
  const auto q = QuinticPolynomial::fit(0.1, 0.2, -0.3, -0.05, 0.01, 0.02, 1.7);
  EXPECT_NEAR(q.p(0.0), 0.1, 1e-12);
  EXPECT_NEAR(q.dp(0.0), 0.2, 1e-12);
  EXPECT_NEAR(q.ddp(0.0), -0.3, 1e-12);
  EXPECT_NEAR(q.p(1.7), -0.05, 1e-9);
  EXPECT_NEAR(q.dp(1.7), 0.01, 1e-9);
  EXPECT_NEAR(q.ddp(1.7), 0.02, 1e-9);
  double num = 0.0;
  const int n = 20000;
  for (int i = 0; i < n; ++i) {
    const double x = 1.7 * (i + 0.5) / n;
    num += q.dddp(x) * q.dddp(x) * 1.7 / n;
  }
  EXPECT_NEAR(q.jerkSquaredIntegral(), num, 1e-6 * std::max(1.0, num));
  // Rest to rest: 720 h^2 / L^5.
  const auto r = QuinticPolynomial::fit(0.03, 0, 0, 0, 0, 0, 1.0);
  EXPECT_NEAR(r.jerkSquaredIntegral(), 720.0 * 0.03 * 0.03, 1e-9);
}

TEST(Frenet, RoundTripOnAnArc)
{
  const ReferenceLine ref = arcRef(1.1);
  CartesianState c;
  const auto r = ref.at(1.0);
  // 5 cm left of the reference, heading 0.1 rad off, curvature 0.5.
  c.x = r.x - 0.05 * std::sin(r.theta);
  c.y = r.y + 0.05 * std::cos(r.theta);
  c.theta = r.theta + 0.1;
  c.kappa = 0.5;
  const FrenetState f = cartesianToFrenet(ref, c, 0.5, 1.5);
  EXPECT_NEAR(f.s, 1.0, 1e-3);
  EXPECT_NEAR(f.d, 0.05, 1e-4);
  const CartesianState back = frenetToCartesian(ref, f.s, f.d, f.dd, f.ddd);
  EXPECT_NEAR(back.x, c.x, 1e-4);
  EXPECT_NEAR(back.y, c.y, 1e-4);
  EXPECT_NEAR(back.theta, c.theta, 1e-4);
  EXPECT_NEAR(back.kappa, c.kappa, 2e-3);
  // On the reference itself the curve's curvature is the reference's.
  const CartesianState on = frenetToCartesian(ref, 1.0, 0.0, 0.0, 0.0);
  EXPECT_NEAR(on.kappa, 1.0 / 1.1, 0.01);
}

TEST(SpeedProfile, LimitsMinimumSpeedAndStop)
{
  const ReferenceLine ref = straightRef(6.0);
  SpeedProfileParams p;
  p.v_max = 0.5;
  p.v_min = 0.3;
  p.accel_max = 0.5;
  p.decel_max = 0.5;
  SpeedProfile prof;
  prof.build(ref, 0.0, 0.0, 0.5, ref.length(), p);
  EXPECT_NEAR(prof.speedAt(0.0), 0.3, 1e-9);   // starts at v_min, not at 0
  EXPECT_NEAR(prof.speedAt(3.0), 0.5, 1e-9);
  EXPECT_DOUBLE_EQ(prof.speedAt(6.0), 0.0);
  EXPECT_DOUBLE_EQ(prof.speedAt(7.0), 0.0);
  double prev = prof.speedAt(0.0);
  for (double s = 0.01; s < 5.995; s += 0.01) {
    const double v = prof.speedAt(s);
    EXPECT_GE(v, 0.3 - 1e-9) << s;
    EXPECT_LE(v, 0.5 + 1e-9) << s;
    // v dv/ds within the limits (grid interpolation adds a little).
    const double a = (v * v - prev * prev) / (2 * 0.01);
    EXPECT_LE(a, 0.5 * 1.05 + 1e-6) << s;
    EXPECT_GE(a, -0.5 * 1.05 - 1e-6) << s;
    prev = v;
  }
  EXPECT_NEAR(prof.speedAt(6.0 - 1e-3), 0.3, 1e-2);  // approaches the stop at v_min
  // Time and distance are consistent.
  const double t = prof.timeAt(4.0);
  EXPECT_NEAR(prof.sAtTime(t), 4.0, 1e-6);
  EXPECT_NEAR(prof.sAtTime(1e3), 6.0, 1e-9);
}

TEST(SpeedProfile, SlowsForCurvature)
{
  const ReferenceLine ref = arcRef(0.5);
  SpeedProfileParams p;
  p.v_max = 1.0;
  p.v_min = 0.3;
  p.lateral_accel_max = 0.25;   // sqrt(0.25 * 0.5) = 0.354 m/s on the arc
  SpeedProfile prof;
  prof.build(ref, 0.0, 0.5, 1.0, ref.length(), p);
  EXPECT_NEAR(prof.speedAt(0.7), std::sqrt(0.25 * 0.5), 0.01);
}

TEST(SpeedProfile, ApproachesAStopAtMinimumSpeed)
{
  const ReferenceLine ref = straightRef(6.0);
  SpeedProfileParams p;
  p.v_max = 2.0;
  p.v_min = 0.3;
  p.accel_max = 3.0;
  p.decel_max = 3.0;
  SpeedProfile without;
  without.build(ref, 0.0, 2.0, 2.0, 5.0, p);
  p.stop_approach_m = 0.5;
  SpeedProfile with;
  with.build(ref, 0.0, 2.0, 2.0, 5.0, p);
  // Without an approach the profile brakes into the stop point itself.
  EXPECT_GT(without.speedAt(4.6), 0.6);
  // With it: the last 0.5 m at v_min, braking from 2.0 m/s before that, the stop unchanged.
  for (double s = 4.5; s < 4.995; s += 0.01) {
    EXPECT_NEAR(with.speedAt(s), 0.3, 1e-9) << s;
  }
  EXPECT_GT(with.speedAt(4.3), 0.3);
  EXPECT_NEAR(with.speedAt(1.0), 2.0, 1e-9);
  EXPECT_DOUBLE_EQ(with.speedAt(5.0), 0.0);
  EXPECT_DOUBLE_EQ(with.sStop(), without.sStop());
}

TEST(FrenetPlanner, LateralLengthOfASetSpeed)
{
  const ReferenceLine ref = straightRef(30.0);
  FrenetState st;
  st.s = 0.5;
  st.d = 0.10;
  st.v = 2.0;
  PlannerParams pp;
  pp.speed.v_max = 2.0;
  pp.speed.accel_max = 3.0;
  pp.speed.decel_max = 3.0;
  // By default an offset is removed over the distance driven in T: at 2.0 m/s at least 4 m.
  const Trajectory by_profile = FrenetPlanner(pp).plan(ref, st, 2.0, ref.length(),
      CollisionFn{});
  ASSERT_TRUE(by_profile.valid);
  EXPECT_GE(by_profile.S, 3.9);
  // With lateral_length_speed_mps 0.30: as long as at 0.30 m/s, 0.6 to 2.4 m.
  pp.lateral_length_speed_mps = 0.30;
  const Trajectory by_length = FrenetPlanner(pp).plan(ref, st, 2.0, ref.length(),
      CollisionFn{});
  ASSERT_TRUE(by_length.valid);
  EXPECT_TRUE(by_length.feasible);
  EXPECT_GE(by_length.S, 0.6 - 1e-9);
  EXPECT_LE(by_length.S, 2.4 + 1e-9);
  EXPECT_NEAR(by_length.S, by_length.T * 0.30, 1e-9);
  EXPECT_NEAR(by_length.d(st.s + by_length.S), 0.0, 1e-6);
}

TEST(FrenetPlanner, OffsetStartReachesTheCentreWithinLimits)
{
  const ReferenceLine ref = straightRef(10.0);
  PlannerParams pp;
  FrenetPlanner planner(pp);
  FrenetState st;
  st.s = 0.5;
  st.d = 0.10;
  st.dd = std::tan(10.0 * M_PI / 180.0);
  st.ddd = 0.0;
  st.v = 0.0;
  PlanStats stats;
  const Trajectory t = planner.plan(ref, st, 0.5, ref.length(), CollisionFn{}, &stats);
  ASSERT_TRUE(t.valid);
  EXPECT_TRUE(t.feasible);
  EXPECT_EQ(stats.candidates, 13);
  EXPECT_GE(t.T, pp.horizon_min_s);
  EXPECT_LE(t.T, pp.horizon_max_s);
  EXPECT_NEAR(t.d(st.s), 0.10, 1e-9);
  EXPECT_NEAR(t.dd(st.s), st.dd, 1e-9);
  EXPECT_NEAR(t.d(st.s + t.S), 0.0, 1e-9);
  EXPECT_NEAR(t.dd(st.s + t.S), 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(t.d(st.s + t.S + 1.0), 0.0);
  EXPECT_LE(t.max_abs_kappa, pp.max_curvature);
  std::printf("[plan] 0.10 m / 10 deg start: T %.1f s, S %.2f m, |kappa| max %.2f 1/m, cost %.3f, "
    "%d of %d feasible\n", t.T, t.S, t.max_abs_kappa, t.cost, stats.feasible, stats.candidates);
}

TEST(FrenetPlanner, OnTheCentreTakesTheShortestHorizon)
{
  const ReferenceLine ref = straightRef(10.0);
  FrenetPlanner planner;
  FrenetState st;
  st.s = 1.0;
  st.v = 0.5;
  const Trajectory t = planner.plan(ref, st, 0.5, ref.length(), CollisionFn{});
  ASSERT_TRUE(t.valid);
  EXPECT_DOUBLE_EQ(t.T, 2.0);
  EXPECT_NEAR(t.S, 1.0, 0.02);   // 2 s at 0.5 m/s
}

TEST(FrenetPlanner, StopsBeforeAnObstacle)
{
  const ReferenceLine ref = straightRef(10.0);
  PlannerParams pp;
  FrenetPlanner planner(pp);
  FrenetState st;
  st.s = 0.0;
  st.v = 0.5;
  // An obstacle across the lane at x in [1.5, 1.7].
  int calls = 0;
  const CollisionFn blocked = [&calls](double x, double, double) {
      ++calls;
      return x > 1.5 && x < 1.7;
    };
  const Trajectory t = planner.plan(ref, st, 0.5, ref.length(), blocked);
  ASSERT_TRUE(t.valid);
  EXPECT_TRUE(t.obstacle_stop);
  EXPECT_NEAR(t.s_collision, 1.5, 0.06);
  EXPECT_NEAR(t.profile.sStop(), t.s_collision - pp.obstacle_stop_margin_m, 1e-9);
  EXPECT_DOUBLE_EQ(t.profile.speedAt(t.profile.sStop()), 0.0);
  EXPECT_GT(calls, 0);
  // A free lane: no stop, checks only as far as collision_check_length_m.
  calls = 0;
  const CollisionFn free_fn = [&calls](double, double, double) {++calls; return false;};
  const Trajectory f = planner.plan(ref, st, 0.5, ref.length(), free_fn);
  EXPECT_FALSE(f.obstacle_stop);
  EXPECT_LE(calls, static_cast<int>(pp.collision_check_length_m / pp.check_step_m) + 2);
}

TEST(FrenetPlanner, CurvatureLimitRejectsShortManoeuvres)
{
  const ReferenceLine ref = straightRef(10.0);
  PlannerParams pp;
  FrenetPlanner planner(pp);
  FrenetState st;
  st.s = 0.5;
  st.d = 0.50;
  st.dd = 0.0;
  st.v = 0.5;
  PlanStats stats;
  const Trajectory t = planner.plan(ref, st, 0.5, ref.length(), CollisionFn{}, &stats);
  ASSERT_TRUE(t.valid);
  EXPECT_TRUE(t.feasible);
  EXPECT_LT(stats.feasible, stats.candidates);  // 2 s (1 m) for 0.5 m is too sharp
  EXPECT_LE(t.max_abs_kappa, pp.max_curvature);
  EXPECT_GT(t.T, pp.horizon_min_s);
}
