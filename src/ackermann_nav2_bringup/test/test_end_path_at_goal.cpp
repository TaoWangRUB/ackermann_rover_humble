// The lane route's path made to end at the goal: cut, extended, the tie at goal_cross (route
// ending at node 63 or at node 64 gives the same end), a goal beside the lane, far beyond the end
// (capped), a curved tail, a path with one pose.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "ackermann_nav2_bringup/end_path_at_goal.hpp"

using ackermann_nav2_bringup::EndAtGoalOutcome;
using ackermann_nav2_bringup::EndAtGoalParams;
using ackermann_nav2_bringup::endPathAtGoal;
using ackermann_nav2_bringup::PathPose;

namespace
{

/// A path as nav2_route makes it: straight edges between nodes densified to 5 cm poses in float
/// precision, each pose pointing to the next, the last along the last edge.
std::vector<PathPose> routePath(const std::vector<PathPose> & nodes, double density = 0.05)
{
  std::vector<PathPose> path;
  for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
    const float x0 = static_cast<float>(nodes[i].x);
    const float y0 = static_cast<float>(nodes[i].y);
    const float x1 = static_cast<float>(nodes[i + 1].x);
    const float y1 = static_cast<float>(nodes[i + 1].y);
    const float mag = std::hypot(x1 - x0, y1 - y0);
    const unsigned num = static_cast<unsigned>(std::ceil(mag / density));
    const float step = mag / num;
    const float ux = (x1 - x0) / mag;
    const float uy = (y1 - y0) / mag;
    float x = x0;
    float y = y0;
    path.push_back({x, y, 0.0});
    for (unsigned k = 0; k + 1 < num; ++k) {
      x += ux * step;
      y += uy * step;
      path.push_back({x, y, 0.0});
    }
  }
  path.push_back({static_cast<float>(nodes.back().x), static_cast<float>(nodes.back().y), 0.0});
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    path[i].yaw = std::atan2(path[i + 1].y - path[i].y, path[i + 1].x - path[i].x);
  }
  path.back().yaw = path[path.size() - 2].yaw;
  return path;
}

/// The crossing lane cross/F0 of the hall course: x 1.2, y from -1.1 north, nodes every 0.2444 m
/// (route graph: node 63 at y -0.1222, node 64 at y +0.1222), ending at the node of index last.
std::vector<PathPose> crossRoute(int last)
{
  std::vector<PathPose> nodes;
  for (int k = 0; k <= last; ++k) {
    nodes.push_back({1.2, -1.1 + 2.2 * k / 9.0, 0.0});
  }
  return routePath(nodes);
}

double pathLength(const std::vector<PathPose> & p)
{
  double l = 0.0;
  for (std::size_t i = 1; i < p.size(); ++i) {
    l += std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
  }
  return l;
}

double maxStep(const std::vector<PathPose> & p)
{
  double m = 0.0;
  for (std::size_t i = 1; i < p.size(); ++i) {
    m = std::max(m, std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y));
  }
  return m;
}

}  // namespace

TEST(EndPathAtGoal, CutWhenTheGoalIsBeforeTheEnd)
{
  const auto path = crossRoute(5);   // ends at node 64, y +0.1222
  const auto r = endPathAtGoal(path, 1.2, 0.0, {});
  ASSERT_EQ(r.outcome, EndAtGoalOutcome::kCut);
  EXPECT_NEAR(r.path.back().x, 1.2, 1e-6);
  EXPECT_NEAR(r.path.back().y, 0.0, 1e-6);
  EXPECT_NEAR(r.path.back().yaw, M_PI / 2, 1e-6);
  EXPECT_NEAR(r.length_change_m, -0.1222, 1e-4);
  EXPECT_NEAR(pathLength(r.path), pathLength(path) - 0.1222, 1e-4);
  EXPECT_NEAR(r.goal_offset_m, 0.0, 1e-6);
  // The poses before the cut are the route's, unchanged.
  for (std::size_t i = 0; i + 1 < r.path.size(); ++i) {
    EXPECT_EQ(r.path[i].x, path[i].x);
    EXPECT_EQ(r.path[i].y, path[i].y);
    EXPECT_EQ(r.path[i].yaw, path[i].yaw);
  }
}

TEST(EndPathAtGoal, ExtendedWhenTheGoalIsBeyondTheEnd)
{
  const auto path = crossRoute(4);   // ends at node 63, y -0.1222
  const auto r = endPathAtGoal(path, 1.2, 0.0, {});
  ASSERT_EQ(r.outcome, EndAtGoalOutcome::kExtended);
  EXPECT_NEAR(r.path.back().x, 1.2, 1e-6);
  EXPECT_NEAR(r.path.back().y, 0.0, 1e-6);
  EXPECT_NEAR(r.path.back().yaw, M_PI / 2, 1e-6);
  EXPECT_NEAR(r.length_change_m, 0.1222, 1e-4);
  // Poses at the path's spacing (about 5 cm), all along the last heading.
  EXPECT_GE(r.path.size(), path.size() + 2);
  EXPECT_LE(maxStep(r.path), 0.0501);
  for (std::size_t i = path.size(); i < r.path.size(); ++i) {
    EXPECT_NEAR(r.path[i].x, 1.2, 1e-6);
    EXPECT_NEAR(r.path[i].yaw, M_PI / 2, 1e-9);
  }
  // The route's own poses are kept.
  for (std::size_t i = 0; i < path.size(); ++i) {
    EXPECT_EQ(r.path[i].x, path[i].x);
    EXPECT_EQ(r.path[i].y, path[i].y);
  }
}

TEST(EndPathAtGoal, TheTieAtGoalCrossEndsAtTheSamePoint)
{
  // goal_cross (1.2, 0.0, 90 deg) lies midway between nodes 63 and 64: the route ends at either.
  const auto a = endPathAtGoal(crossRoute(4), 1.2, 0.0, {});
  const auto b = endPathAtGoal(crossRoute(5), 1.2, 0.0, {});
  EXPECT_NEAR(a.path.back().x, b.path.back().x, 1e-3);
  EXPECT_NEAR(a.path.back().y, b.path.back().y, 1e-3);
  EXPECT_NEAR(a.path.back().yaw, b.path.back().yaw, 1e-6);
  // And 2 cm either side of it, as the simulator runs send them.
  for (double gy : {-0.02, 0.02}) {
    const auto c = endPathAtGoal(crossRoute(4), 1.2, gy, {});
    const auto d = endPathAtGoal(crossRoute(5), 1.2, gy, {});
    EXPECT_NEAR(c.path.back().y, gy, 1e-6);
    EXPECT_NEAR(d.path.back().y, gy, 1e-6);
  }
}

TEST(EndPathAtGoal, GoalBesideTheLaneProjectsOntoIt)
{
  const auto path = crossRoute(5);
  // 0.3 m beside the lane (still within 0.5 m): the projection on the lane.
  const auto r = endPathAtGoal(path, 1.5, -0.05, {});
  ASSERT_EQ(r.outcome, EndAtGoalOutcome::kCut);
  EXPECT_NEAR(r.path.back().x, 1.2, 1e-6);
  EXPECT_NEAR(r.path.back().y, -0.05, 1e-6);
  EXPECT_NEAR(r.goal_offset_m, 0.3, 1e-6);
  // 0.6 m beside it: left as the route ends.
  const auto far = endPathAtGoal(path, 1.8, -0.05, {});
  EXPECT_EQ(far.outcome, EndAtGoalOutcome::kGoalTooFar);
  EXPECT_FALSE(far.applied());
  ASSERT_EQ(far.path.size(), path.size());
  EXPECT_EQ(far.path.back().y, path.back().y);
  // Beside the extension: too far sideways from the straight continuation as well.
  const auto side = endPathAtGoal(crossRoute(4), 0.6, 0.0, {});
  EXPECT_EQ(side.outcome, EndAtGoalOutcome::kGoalTooFar);
}

TEST(EndPathAtGoal, GoalFarBeyondTheEndIsCapped)
{
  const auto path = crossRoute(4);   // ends at y -0.1222
  const auto r = endPathAtGoal(path, 1.2, 1.0, {});
  ASSERT_EQ(r.outcome, EndAtGoalOutcome::kExtendedCapped);
  EXPECT_NEAR(r.path.back().y, -0.1222 + 0.3, 1e-4);
  EXPECT_NEAR(r.length_change_m, 0.3, 1e-9);
  EXPECT_TRUE(r.applied());
  // A different cap.
  EndAtGoalParams p;
  p.max_extension_m = 0.1;
  EXPECT_NEAR(endPathAtGoal(path, 1.2, 1.0, p).path.back().y, -0.1222 + 0.1, 1e-4);
}

TEST(EndPathAtGoal, GoalBeforeTheTailLeavesThePath)
{
  const auto path = crossRoute(9);   // y -1.1 .. 1.1, 2.2 m
  // 1.0 m before the end, on the lane: the projection is not on the last 0.6 m.
  const auto r = endPathAtGoal(path, 1.2, 0.1, {});
  EXPECT_EQ(r.outcome, EndAtGoalOutcome::kGoalBeforeTail);
  EXPECT_EQ(r.path.size(), path.size());
  // At 0.55 m before the end it is on the tail: cut.
  const auto c = endPathAtGoal(path, 1.2, 0.55, {});
  ASSERT_EQ(c.outcome, EndAtGoalOutcome::kCut);
  EXPECT_NEAR(c.path.back().y, 0.55, 1e-6);
}

TEST(EndPathAtGoal, CurvedTail)
{
  // The right junction turn (radius 0.70 m, 90 degrees, 1.10 m) as nav2_route sends it: nodes on
  // the arc 0.22 m apart, chords between them. Start (1.2, 1.1) heading north, turning right.
  const double r0 = 0.70;
  const double cx = 1.2 + r0;
  const double cy = 1.1;
  std::vector<PathPose> nodes;
  for (int k = 0; k <= 5; ++k) {
    const double a = M_PI - (M_PI / 2) * k / 5.0;   // from the west point of the circle, clockwise
    nodes.push_back({cx + r0 * std::cos(a), cy + r0 * std::sin(a), 0.0});
  }
  const auto path = routePath(nodes);
  // A goal on the true arc, 0.35 m before the end (between two nodes).
  const double a_goal = M_PI / 2 + 0.35 / r0;
  const double gx = cx + r0 * std::cos(a_goal);
  const double gy = cy + r0 * std::sin(a_goal);
  const auto r = endPathAtGoal(path, gx, gy, {});
  ASSERT_EQ(r.outcome, EndAtGoalOutcome::kCut);
  // On the chord next to the goal: within the chord's sagitta (0.22^2 / (8 * 0.7) = 8.6 mm).
  EXPECT_LE(std::hypot(r.path.back().x - gx, r.path.back().y - gy), 0.0087);
  EXPECT_NEAR(r.length_change_m, -0.35, 0.01);
  // The heading of the chord it lies on (the true tangent there is within half a chord's turn).
  const double tangent = a_goal - M_PI / 2;
  EXPECT_NEAR(std::remainder(r.path.back().yaw - tangent, 2 * M_PI), 0.0, 0.5 * 0.22 / r0 + 1e-3);
  // A goal 0.1 m beyond the end: straight along the last chord.
  const PathPose & e = path.back();
  const double h = path[path.size() - 2].yaw;
  const auto x = endPathAtGoal(path, e.x + 0.1 * std::cos(h), e.y + 0.1 * std::sin(h), {});
  ASSERT_EQ(x.outcome, EndAtGoalOutcome::kExtended);
  EXPECT_NEAR(x.path.back().yaw, h, 1e-6);
  EXPECT_NEAR(x.length_change_m, 0.1, 1e-6);
}

TEST(EndPathAtGoal, GoalAtTheEndKeepsTheEnd)
{
  const auto path = crossRoute(5);
  const auto r = endPathAtGoal(path, 1.2, path.back().y, {});
  ASSERT_EQ(r.outcome, EndAtGoalOutcome::kCut);
  EXPECT_NEAR(r.length_change_m, 0.0, 1e-6);
  EXPECT_EQ(r.path.size(), path.size());
  EXPECT_NEAR(r.path.back().y, path.back().y, 1e-9);
  // 0.5 mm beyond: still the old end (no pose closer than 1 mm to it).
  const auto s = endPathAtGoal(path, 1.2, path.back().y + 0.0005, {});
  EXPECT_EQ(s.path.size(), path.size());
}

TEST(EndPathAtGoal, CutOnAPoseUsesTheArrivingHeading)
{
  // Corner at (1, 0): east, then north. Goal exactly at the corner: the path ends there heading
  // east (as the rover arrives), not north.
  const auto path = routePath({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 0.3, 0.0}});
  const auto r = endPathAtGoal(path, 1.0, 0.0, {});
  ASSERT_EQ(r.outcome, EndAtGoalOutcome::kCut);
  EXPECT_NEAR(r.path.back().x, 1.0, 1e-6);
  EXPECT_NEAR(r.path.back().y, 0.0, 1e-6);
  EXPECT_NEAR(r.path.back().yaw, 0.0, 1e-6);
}

TEST(EndPathAtGoal, PathWithOnePoseOrNoLength)
{
  const std::vector<PathPose> one{{1.0, 2.0, 0.3}};
  const auto r = endPathAtGoal(one, 1.0, 2.5, {});
  EXPECT_EQ(r.outcome, EndAtGoalOutcome::kTooFewPoses);
  EXPECT_FALSE(r.applied());
  ASSERT_EQ(r.path.size(), 1u);
  EXPECT_EQ(r.path[0].yaw, 0.3);
  EXPECT_EQ(endPathAtGoal({}, 0.0, 0.0, {}).outcome, EndAtGoalOutcome::kTooFewPoses);
  const std::vector<PathPose> same{{1.0, 2.0, 0.0}, {1.0, 2.0, 0.0}};
  EXPECT_EQ(endPathAtGoal(same, 1.0, 2.5, {}).outcome, EndAtGoalOutcome::kTooFewPoses);
}
