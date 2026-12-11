// Lane corridor and the planner's choice inside it (no ROS, no closed loop).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "frenet_pursuit_controller/frenet.hpp"
#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/lane_corridor.hpp"
#include "hall_routes.hpp"
#include "obstacles.hpp"

using namespace frenet_pursuit_controller;  // NOLINT

namespace
{

/// The hall's lane geometry (lane width 0.40 m, lines 0.02 m), borrowing on.
LaneBorrowParams hallBorrow()
{
  LaneBorrowParams p;
  p.enabled = true;
  p.lane_width_m = 0.40;
  p.line_width_m = 0.02;
  return p;
}

ReferenceLine referenceOf(const std::vector<hall::Piece> & route)
{
  ReferenceLine ref;
  const std::string err = ref.build(hall::routePath(route), ReferenceLineParams{});
  EXPECT_EQ(err, "");
  return ref;
}

std::vector<hall::Piece> lap()
{
  return hall::route({"loop/F0", "loop/F1", "loop/F2", "loop/F3", "loop/F4"});
}

/// The planner as the stack runs it: one speed, 0.30 m/s (min = max).
PlannerParams stackPlanner()
{
  PlannerParams p;
  p.speed.v_max = 0.30;
  p.speed.v_min = 0.30;
  p.speed.max_length_m = 3.4;   // as the plugin sets it: v_max * horizon_max_s + 1.0
  return p;
}

FrenetState at(double s, double d, double v = 0.30)
{
  FrenetState f;
  f.s = s;
  f.d = d;
  f.v = v;
  return f;
}

}  // namespace

TEST(LaneCorridor, ParsesPolygons)
{
  std::vector<std::vector<Point2>> p;
  EXPECT_EQ(parsePolygons("", &p), "");
  EXPECT_TRUE(p.empty());
  EXPECT_EQ(parsePolygons(" [ ] ", &p), "");
  EXPECT_TRUE(p.empty());
  EXPECT_EQ(parsePolygons("[[[0, 0], [1, 0], [1, 1]], [[2,2],[3,2],[3,3],[2.5,-3.5e-1]]]", &p), "");
  ASSERT_EQ(p.size(), 2u);
  EXPECT_EQ(p[0].size(), 3u);
  ASSERT_EQ(p[1].size(), 4u);
  EXPECT_DOUBLE_EQ(p[1][2].x, 3.0);
  EXPECT_DOUBLE_EQ(p[1][3].y, -0.35);
  for (const char * bad : {"[[[0, 0], [1, 0]]]", "[[[0, 0], [1, 0], [1, x]]]",
      "[[[0, 0], [1, 0], [1, 1]]] tail", "[[[0, 0], [1, 0], [1, 1]]", "[[0, 0], [1, 0], [1, 1]]",
      "[[[0, 0, 1], [1, 0], [1, 1]]]", "{}"})
  {
    EXPECT_NE(parsePolygons(bad, &p), "") << bad;
    EXPECT_TRUE(p.empty()) << bad;
  }
}

TEST(LaneCorridor, InactiveWithoutBorrowingOrLaneGeometry)
{
  const ReferenceLine ref = referenceOf({hall::straight(0.0, 0.0, 0.0, 10.0)});
  LaneCorridor c;
  LaneBorrowParams p = hallBorrow();
  p.enabled = false;
  c.build(ref, p, true);
  EXPECT_FALSE(c.active());
  p = hallBorrow();
  p.lane_width_m = 0.0;
  c.build(ref, p, true);
  EXPECT_FALSE(c.active());
  // A lane too narrow for the body (inner faces 0.08 m from the centre, body 0.087 m).
  p = hallBorrow();
  p.lane_width_m = 0.22;
  c.build(ref, p, true);
  EXPECT_FALSE(c.active());
  c.build(ref, hallBorrow(), true);
  EXPECT_TRUE(c.active());
}

// On a straight: own lane d in [-0.083, +0.083], with borrowing up to +0.483; end offsets
// -0.05 to +0.45 (11), within the last 1.0 m and on a path without borrowing -0.05 to +0.05 (3).
TEST(LaneCorridor, BoundsAndEndOffsetsOnAStraight)
{
  const ReferenceLine ref = referenceOf({hall::straight(0.0, 0.0, 0.0, 10.0)});
  LaneCorridor c;
  c.build(ref, hallBorrow(), true);
  ASSERT_TRUE(c.active());
  EXPECT_NEAR(c.outlineMax(2.0), 0.57, 1e-12);
  EXPECT_NEAR(c.outlineMax(2.0, false), 0.17, 1e-12);
  EXPECT_NEAR(c.outlineMin(2.0), -0.17, 1e-12);
  const auto own = c.baseBounds(ref, 2.0, false);
  EXPECT_NEAR(own.first, -0.083, 1e-6);
  EXPECT_NEAR(own.second, 0.083, 1e-6);
  const auto all = c.baseBounds(ref, 2.0);
  EXPECT_NEAR(all.first, -0.083, 1e-6);
  EXPECT_NEAR(all.second, 0.483, 1e-6);
  auto offsets = c.endOffsets(ref, 2.0);
  ASSERT_EQ(offsets.size(), 11u);
  EXPECT_EQ(offsets.front().first, -1);
  EXPECT_NEAR(offsets.front().second, -0.05, 1e-12);
  EXPECT_EQ(offsets.back().first, 9);
  EXPECT_NEAR(offsets.back().second, 0.45, 1e-12);
  // The end rule: no borrowing from 10 - 1.0 = 9.0 on, for every corner (front 0.237 m).
  EXPECT_TRUE(c.borrowAllowed(8.99));
  EXPECT_FALSE(c.borrowAllowed(9.01));
  EXPECT_EQ(c.endOffsets(ref, 8.70).size(), 11u);
  EXPECT_EQ(c.endOffsets(ref, 8.80).size(), 3u);
  // A path where the zones are not known: own lane only.
  c.build(ref, hallBorrow(), false);
  ASSERT_TRUE(c.active());
  EXPECT_FALSE(c.borrowAllowed(2.0));
  EXPECT_EQ(c.endOffsets(ref, 2.0).size(), 3u);
  // Oncoming lane on the right: mirrored.
  LaneBorrowParams right = hallBorrow();
  right.oncoming_left = false;
  c.build(ref, right, true);
  offsets = c.endOffsets(ref, 2.0);
  ASSERT_EQ(offsets.size(), 11u);
  EXPECT_EQ(offsets.front().first, -9);
  EXPECT_EQ(offsets.back().first, 1);
  EXPECT_NEAR(c.baseBounds(ref, 2.0).first, -0.483, 1e-6);
}

// The corner model against the exact projection of the corners onto the reference line.
TEST(LaneCorridor, CornerModelAgainstTheProjection)
{
  const auto route = lap();
  const ReferenceLine ref = referenceOf(route);
  LaneCorridor c;
  c.build(ref, hallBorrow(), true);
  ASSERT_TRUE(c.active());
  const auto truth = hall::trueCentre(route, 0.01);
  const auto section = [&](double s) {
      const auto it = std::lower_bound(truth.begin(), truth.end(), s,
          [](const hall::TruePoint & p, double v) {return p.s < v;});
      return (it == truth.end() ? truth.back() : *it).section;
    };
  const double lx[4] = {obstacles::kFront, obstacles::kFront, -obstacles::kRear, -obstacles::kRear};
  const double ly[4] = {obstacles::kHalfWidth, -obstacles::kHalfWidth, obstacles::kHalfWidth,
    -obstacles::kHalfWidth};
  double arc_d = 0.0, arc_s = 0.0, other_d = 0.0, other_s = 0.0;
  int n_arc = 0;
  for (double s = 0.5; s < ref.length() - 0.5; s += 0.05) {
    // On an arc: the body's whole reach (+-0.6 m) on the same half circle.
    const bool arc = section(s - 0.6) == hall::kCurve && section(s + 0.6) == hall::kCurve;
    for (const double d : {-0.08, 0.0, 0.25, 0.48}) {
      for (const double dd : {-0.3, 0.0, 0.3}) {
        CornerOffset model[4];
        ASSERT_TRUE(c.corners(ref, s, d, dd, model));
        const CartesianState b = frenetToCartesian(ref, s, d, dd, 0.0);
        for (int i = 0; i < 4; ++i) {
          const double x = b.x + lx[i] * std::cos(b.theta) - ly[i] * std::sin(b.theta);
          const double y = b.y + lx[i] * std::sin(b.theta) + ly[i] * std::cos(b.theta);
          const auto exact = ref.project(x, y, s - 1.0, s + 1.0);
          const double ed = std::fabs(model[i].d - exact.d);
          const double es = std::fabs(model[i].s - exact.s);
          if (arc) {
            arc_d = std::max(arc_d, ed);
            arc_s = std::max(arc_s, es);
            ++n_arc;
          } else {
            other_d = std::max(other_d, ed);
            other_s = std::max(other_s, es);
          }
        }
      }
    }
  }
  std::printf("[corners] half circles (%d corners): offset error max %.2f mm, station error max "
    "%.2f mm; elsewhere (straights, transitions): %.2f mm, %.2f mm\n", n_arc, 1000 * arc_d,
    1000 * arc_s, 1000 * other_d, 1000 * other_s);
  EXPECT_GT(n_arc, 1000);
  EXPECT_LT(arc_d, 0.0005);
  EXPECT_LT(other_d, 0.003);
  EXPECT_LT(arc_s, 0.002);
  EXPECT_LT(other_s, 0.01);
}

// The hall's junction zones on the lap become station intervals, widened by 0.30 m.
TEST(LaneCorridor, NoBorrowZonesBecomeStationIntervals)
{
  const ReferenceLine ref = referenceOf(lap());
  LaneBorrowParams p = hallBorrow();
  p.no_borrow_zones = hall::noBorrowZones();
  LaneCorridor c;
  c.build(ref, p, true);
  ASSERT_TRUE(c.active());
  const auto & iv = c.noBorrowIntervals();
  for (const auto & i : iv) {
    std::printf("[zones] no borrowing on s %.3f .. %.3f\n", i.first, i.second);
  }
  // J1 on F1 (s 2.6 .. 4.4), J2 on F3 (s 12.5115 .. 14.3115), the end rule (L - 1.0).
  ASSERT_EQ(iv.size(), 3u);
  EXPECT_NEAR(iv[0].first, 2.6 - 0.3, 0.03);
  EXPECT_NEAR(iv[0].second, 4.4 + 0.3, 0.03);
  EXPECT_NEAR(iv[1].first, 12.5115 - 0.3, 0.03);
  EXPECT_NEAR(iv[1].second, 14.3115 + 0.3, 0.03);
  EXPECT_NEAR(iv[2].first, ref.length() - 1.0, 1e-9);
  EXPECT_TRUE(std::isinf(iv[2].second));
  EXPECT_TRUE(c.borrowAllowed(1.0));
  EXPECT_FALSE(c.borrowAllowed(3.5));
  EXPECT_TRUE(c.borrowAllowed(8.0));
  EXPECT_FALSE(c.borrowAllowed(13.0));
  // End offsets: 11 on the straight west of J1 and on both half circles, 3 inside a zone.
  const double s_east = 2.6 + 1.8 + 0.6 + 0.5 * 6.9115;
  const double s_west = 2.6 + 1.8 + 8.1115 + 1.8 + 2.6 + 0.5 * 6.9115;
  EXPECT_EQ(c.endOffsets(ref, 1.0).size(), 11u);
  EXPECT_EQ(c.endOffsets(ref, 3.5).size(), 3u);
  EXPECT_EQ(c.endOffsets(ref, s_east).size(), 11u);
  EXPECT_EQ(c.endOffsets(ref, s_west).size(), 11u);
  const auto b = c.baseBounds(ref, s_east);
  std::printf("[zones] base_link bounds on the east half circle: %.4f .. %.4f m (straight: "
    "-0.083 .. 0.483)\n", b.first, b.second);
}

// Estimate checked here: with the version-1 cost, sampled end offsets let the rover hold 5 cm.
TEST(LaneCorridor, VersionOneCostWithSampledOffsetsHoldsAnOffset)
{
  const ReferenceLine ref = referenceOf({hall::straight(0.0, 0.0, 0.0, 12.0)});
  PlannerParams sampled = stackPlanner();
  sampled.lateral_end_offsets_m = {-0.05, 0.0, 0.05, 0.10};
  PlannerParams centre = stackPlanner();
  const FrenetPlanner with_offsets(sampled);
  const FrenetPlanner to_centre(centre);

  // From d = 0.04: d_end 0.05 at T 2 s costs 720 * 0.01^2 / 0.6^5 + 2 + 100 * 0.05^2 = 3.18
  // (rest-to-rest quintic: the integral of the squared third derivative is 720 D^2 / S^5).
  const QuinticPolynomial q = QuinticPolynomial::fit(0.04, 0.0, 0.0, 0.05, 0.0, 0.0, 0.6);
  EXPECT_NEAR(q.jerkSquaredIntegral(), 720 * 0.01 * 0.01 / std::pow(0.6, 5), 1e-9);
  EXPECT_NEAR(q.jerkSquaredIntegral() + 2.0 + 100 * 0.05 * 0.05, 3.18, 0.005);
  // The cheapest d_end 0.05 candidate is T 2.5 s (S 0.75 m): 0.30 + 2.5 + 0.25 = 3.05.
  Trajectory t = with_offsets.plan(ref, at(1.0, 0.04), 0.30, ref.length(), CollisionFn{});
  EXPECT_NEAR(t.d_end, 0.05, 1e-12);
  EXPECT_NEAR(t.T, 2.5, 1e-9);
  EXPECT_NEAR(t.S, 0.75, 1e-6);
  EXPECT_NEAR(t.cost, 720 * 0.01 * 0.01 / std::pow(0.75, 5) + 2.5 + 100 * 0.05 * 0.05, 1e-6);
  // The cheapest return to 0: 720 * 0.04^2 / 1.05^5 + 3.5 = 4.40 at T 3.5 s.
  Trajectory r = to_centre.plan(ref, at(1.0, 0.04), 0.30, ref.length(), CollisionFn{});
  EXPECT_NEAR(r.d_end, 0.0, 1e-12);
  EXPECT_NEAR(r.T, 3.5, 1e-9);
  EXPECT_NEAR(r.cost, 720 * 0.04 * 0.04 / std::pow(1.05, 5) + 3.5, 1e-6);
  EXPECT_LT(t.cost, r.cost);
  std::printf("[cost] from d 0.04: d_end 0.05 costs %.3f (T %.1f s; at T 2.0 s %.3f), the "
    "cheapest return to 0 %.3f (T %.1f s)\n", t.cost, t.T,
    q.jerkSquaredIntegral() + 2.0 + 100 * 0.05 * 0.05, r.cost, r.T);
  // From d = 0.05: staying costs 2.25, returning about 4.7.
  t = with_offsets.plan(ref, at(1.0, 0.05), 0.30, ref.length(), CollisionFn{});
  r = to_centre.plan(ref, at(1.0, 0.05), 0.30, ref.length(), CollisionFn{});
  EXPECT_NEAR(t.d_end, 0.05, 1e-12);
  EXPECT_NEAR(t.cost, 2.25, 1e-6);
  EXPECT_NEAR(r.cost, 4.72, 0.01);
  std::printf("[cost] from d 0.05: staying costs %.3f, returning %.3f (T %.1f s)\n", t.cost, r.cost,
    r.T);

  // The corridor's rule (smallest |end offset| first) returns to the centre from both.
  LaneCorridor c;
  c.build(ref, hallBorrow(), true);
  const FrenetPlanner planner(stackPlanner());
  for (const double d0 : {0.04, 0.05, 0.08, -0.07}) {
    PlanStats stats;
    const Trajectory k = planner.plan(ref, at(1.0, d0), 0.30, ref.length(), CollisionFn{}, &stats, &c);
    EXPECT_NEAR(k.d_end, 0.0, 1e-12) << d0;
    EXPECT_EQ(stats.candidates, 143) << d0;
    EXPECT_FALSE(stats.own_offsets_only) << d0;
    // Same choice as version 1 (the cheapest return to the centre).
    const Trajectory v1 = planner.plan(ref, at(1.0, d0), 0.30, ref.length(), CollisionFn{});
    EXPECT_NEAR(k.T, v1.T, 1e-12) << d0;
    EXPECT_NEAR(k.cost, v1.cost, 1e-12) << d0;
  }
}

// Smallest |end offset| first; at equal |end offset| the one away from the oncoming lane.
TEST(LaneCorridor, ChoosesTheSmallestFreeOffsetAwayFromTheOncomingLane)
{
  const ReferenceLine ref = referenceOf({hall::straight(0.0, 0.0, 0.0, 12.0)});
  const FrenetPlanner planner(stackPlanner());
  // base_link must not pass within 3 cm of the centre between x 3.0 and 3.2.
  const CollisionFn post = [](double x, double y, double) {
      return x > 3.0 && x < 3.2 && std::fabs(y) < 0.03;
    };
  LaneCorridor c;
  c.build(ref, hallBorrow(), true);
  Trajectory t = planner.plan(ref, at(1.0, 0.0), 0.30, ref.length(), post, nullptr, &c);
  EXPECT_NEAR(t.d_end, -0.05, 1e-12);
  EXPECT_FALSE(t.obstacle_stop);
  LaneBorrowParams right = hallBorrow();
  right.oncoming_left = false;
  c.build(ref, right, true);
  t = planner.plan(ref, at(1.0, 0.0), 0.30, ref.length(), post, nullptr, &c);
  EXPECT_NEAR(t.d_end, 0.05, 1e-12);

  // A 0.20 m box centred in the lane 1.4 m ahead, inside the checked 2 m: the first offset the
  // costmap footprint (the outline grown by footprint_padding) clears beside it.
  obstacles::Grid grid(-1.0, -2.0, 13.0, 2.0);
  grid.add(obstacles::box(2.5, 0.0, 0.0, 0.2, 0.2));
  const CollisionFn circle = [&grid](double x, double y, double yaw) {
      return grid.footprintHits(x, y, yaw);
    };
  c.build(ref, hallBorrow(), true);
  PlanStats stats;
  t = planner.plan(ref, at(1.0, 0.0), 0.30, ref.length(), circle, &stats, &c);
  EXPECT_FALSE(t.obstacle_stop);
  // Box cells up to y 0.10; the footprint's side (0.087 m + the padding) needs base_link at
  // y > 0.10 + 0.127 = 0.227 beside them: the grid offset 0.25 (with the 0.22 m circle: 0.32,
  // so 0.35).
  const double first_grid = 0.05 * std::ceil((0.10 + obstacles::footprint().half_width) / 0.05);
  EXPECT_NEAR(t.d_end, first_grid, 1e-12);
  std::printf("[choice] box 1.4 m ahead: d_end %.2f m, T %.1f s, S %.2f m; %d candidates, %d "
    "feasible, %d outside the corridor, %d collision checks\n", t.d_end, t.T, t.S, stats.candidates,
    stats.feasible, stats.corridor_rejections, stats.collision_checks);
  // Without borrowing on this path: blocked, version 1's obstacle stop.
  c.build(ref, hallBorrow(), false);
  t = planner.plan(ref, at(1.0, 0.0), 0.30, ref.length(), circle, &stats, &c);
  EXPECT_TRUE(t.obstacle_stop);
  EXPECT_NEAR(t.d_end, 0.0, 1e-12);
  EXPECT_TRUE(stats.own_offsets_only);
}

// Nothing valid in the corridor = version 1's plan, obstacle stop included.
TEST(LaneCorridor, BlockedRoadGivesVersionOnesObstacleStop)
{
  const ReferenceLine ref = referenceOf({hall::straight(0.0, 0.0, 0.0, 12.0)});
  const FrenetPlanner planner(stackPlanner());
  obstacles::Grid grid(-1.0, -2.0, 13.0, 2.0);
  grid.add(obstacles::box(3.0, 0.2, 0.0, 0.2, 1.0));   // across both lanes
  const CollisionFn circle = [&grid](double x, double y, double yaw) {
      return grid.footprintHits(x, y, yaw);
    };
  LaneCorridor c;
  c.build(ref, hallBorrow(), true);
  for (const double d0 : {0.0, 0.03, 0.30}) {
    PlanStats stats;
    const Trajectory k = planner.plan(ref, at(1.0, d0), 0.30, ref.length(), circle, &stats, &c);
    const Trajectory v1 = planner.plan(ref, at(1.0, d0), 0.30, ref.length(), circle);
    EXPECT_TRUE(stats.own_offsets_only) << d0;
    EXPECT_TRUE(k.obstacle_stop) << d0;
    EXPECT_NEAR(k.d_end, v1.d_end, 1e-12) << d0;
    EXPECT_NEAR(k.T, v1.T, 1e-12) << d0;
    EXPECT_NEAR(k.s_collision, v1.s_collision, 1e-12) << d0;
    EXPECT_NEAR(k.profile.sStop(), v1.profile.sStop(), 1e-12) << d0;
  }
}

// A free lane costs no more collision checks than version 1 (lazy checks in order).
TEST(LaneCorridor, FreeLaneCostsNoMoreCollisionChecks)
{
  const ReferenceLine ref = referenceOf({hall::straight(0.0, 0.0, 0.0, 12.0)});
  const FrenetPlanner planner(stackPlanner());
  const CollisionFn none = [](double, double, double) {return false;};
  LaneCorridor c;
  c.build(ref, hallBorrow(), true);
  PlanStats with, without;
  planner.plan(ref, at(1.0, 0.0), 0.30, ref.length(), none, &with, &c);
  planner.plan(ref, at(1.0, 0.0), 0.30, ref.length(), none, &without);
  EXPECT_EQ(with.collision_checks, without.collision_checks);
  EXPECT_EQ(with.corridor_rejections, 0);
  EXPECT_EQ(with.candidates, 143);
  EXPECT_EQ(without.candidates, 13);
}
