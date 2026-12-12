// The blind-zone hold's rule (BlindZoneHold) with synthetic scans: no ROS graph.
// Scan geometry of the simulated D435i (640 rays over -39.9..+40.0 deg, 0.1251 deg apart,
// 0.1..20 m), background 3.0 m away unless a test says otherwise. Scans every 1/30 s.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <set>
#include <vector>

#include "ackermann_nav2_bringup/blind_zone_hold.hpp"

using ackermann_nav2_bringup::BlindZoneHold;
using ackermann_nav2_bringup::BlindZoneHoldParams;
using ackermann_nav2_bringup::BlindZoneHoldResult;
using ackermann_nav2_bringup::ScanGeometry;

namespace
{

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr std::size_t kRays = 640;
constexpr double kDt = 1.0 / 30.0;

ScanGeometry simGeometry()
{
  ScanGeometry g;
  g.angle_min = -0.6965892314910889;
  g.angle_increment = 0.002182659227401018;
  g.range_min = 0.1;
  g.range_max = 20.0;
  return g;
}

double bearingDeg(std::size_t i)
{
  const auto g = simGeometry();
  return (g.angle_min + static_cast<double>(i) * g.angle_increment) * 180.0 / M_PI;
}

std::size_t rayAt(double deg)
{
  const auto g = simGeometry();
  return static_cast<std::size_t>(std::lround((deg * M_PI / 180.0 - g.angle_min) /
         g.angle_increment));
}

// A scan: background everywhere, then an object over [from_deg, to_deg] at `range` (a value
// that may be NaN or -inf), and natural NaN columns.
struct ScanBuilder
{
  std::vector<float> r = std::vector<float>(kRays, 3.0f);
  ScanBuilder & object(double from_deg, double to_deg, float range)
  {
    for (std::size_t i = rayAt(from_deg); i <= rayAt(to_deg) && i < kRays; ++i) {
      r[i] = range;
    }
    return *this;
  }
  ScanBuilder & columns(const std::set<std::size_t> & cols)
  {
    for (auto c : cols) {
      r[c] = kNaN;
    }
    return *this;
  }
};

std::size_t heldIn(const BlindZoneHoldResult & res, double from_deg, double to_deg)
{
  std::size_t n = 0;
  for (std::size_t i = rayAt(from_deg); i <= rayAt(to_deg) && i < kRays; ++i) {
    n += std::isfinite(res.held[i]) ? 1 : 0;
  }
  return n;
}

std::size_t raysIn(double from_deg, double to_deg)
{
  return rayAt(to_deg) - rayAt(from_deg) + 1;
}

// Every fourth ray between -10 and +10 deg is a natural NaN column (depthimage_to_laserscan's
// bins that get no pixel near the image centre read NaN in every scan; seen in the simulator's
// scans: 20-28 NaN among 100-150 rays on the walker).
std::set<std::size_t> naturalColumns()
{
  std::set<std::size_t> c;
  for (std::size_t i = rayAt(-10.0); i <= rayAt(10.0); i += 4) {
    c.insert(i);
  }
  return c;
}

class Hold : public ::testing::Test
{
protected:
  BlindZoneHoldResult step(const std::vector<float> & ranges)
  {
    t_ += kDt;
    return hold_.update(t_, ranges, simGeometry());
  }

  // An object at [from, to] deg coming nearer from 0.60 to `last` m, then blind (-inf).
  BlindZoneHoldResult approachAndGoBlind(
    double from, double to, float last, float blind = -kInf,
    const std::set<std::size_t> & cols = {})
  {
    for (float r = 0.60f; r > last + 1e-4f; r -= 0.04f) {
      step(ScanBuilder().object(from, to, r).columns(cols).r);
    }
    step(ScanBuilder().object(from, to, last).columns(cols).r);
    return step(ScanBuilder().object(from, to, blind).columns(cols).r);
  }

  BlindZoneHold hold_;
  double t_{100.0};
};

}  // namespace

TEST_F(Hold, AnObjectThatComesNearAndGoesBlindIsHeldAtItsLastRange)
{
  const auto res = approachAndGoBlind(-5.0, 5.0, 0.32f);
  EXPECT_EQ(res.started, raysIn(-5.0, 5.0));
  EXPECT_EQ(heldIn(res, -5.0, 5.0), raysIn(-5.0, 5.0));
  EXPECT_EQ(res.held_count, raysIn(-5.0, 5.0));     // nothing else
  EXPECT_FLOAT_EQ(res.held[rayAt(0.0)], 0.32f);
  ASSERT_EQ(res.started_groups.size(), 1u);
  EXPECT_NEAR(res.started_groups[0].bearing_min_deg, -5.0, 0.1);
  EXPECT_NEAR(res.started_groups[0].bearing_max_deg, 5.0, 0.1);
  // Held while it stays blind, in every scan (NaN as well as -inf).
  for (int k = 0; k < 30; ++k) {
    const auto r = step(ScanBuilder().object(-5.0, 5.0, k % 2 ? -kInf : kNaN).r);
    EXPECT_EQ(r.held_count, raysIn(-5.0, 5.0)) << k;
  }
}

TEST_F(Hold, NaturalNanColumnsInsideTheObjectAreNotHeld)
{
  const auto cols = naturalColumns();
  const auto res = approachAndGoBlind(-5.0, 5.0, 0.32f, -kInf, cols);
  std::size_t inside = 0;
  for (auto c : cols) {
    if (c >= rayAt(-5.0) && c <= rayAt(5.0)) {
      ++inside;
      EXPECT_TRUE(std::isnan(res.held[c])) << c;
    }
  }
  EXPECT_EQ(res.held_count, raysIn(-5.0, 5.0) - inside);
  // The columns do not split the run: it is one group.
  EXPECT_EQ(hold_.heldGroups().size(), 1u);
}

TEST_F(Hold, ABlindRunThatMovesSidewaysIsFollowed)
{
  approachAndGoBlind(-5.0, 5.0, 0.32f, -kInf, naturalColumns());
  // Inside the blind zone the object moves 0.5 deg to the right per scan for 40 scans (20 deg):
  // its leading rays turn from the background to -inf, its trailing rays see the background.
  BlindZoneHoldResult res;
  for (int k = 1; k <= 40; ++k) {
    const double from = -5.0 + 0.5 * k;
    res = step(ScanBuilder().object(from, from + 10.0, -kInf).columns(naturalColumns()).r);
    EXPECT_EQ(heldIn(res, -40.0, from - 0.2), 0u) << k;   // the trailing side is released
  }
  // Held where it is now (15..25 deg), at the range it was last seen at, nowhere else.
  EXPECT_EQ(heldIn(res, 15.2, 24.8), raysIn(15.2, 24.8));
  EXPECT_EQ(res.held_count, heldIn(res, 15.0, 25.0));
  EXPECT_FLOAT_EQ(res.held[rayAt(24.0)], 0.32f);
}

TEST_F(Hold, AWideNaturalNanRegionBesideTheRunIsNotSwallowed)
{
  // NaN from +6 to +25 deg from the first scan on (a black surface, glare, out of range).
  auto with_region = [](ScanBuilder b) {return b.object(6.0, 25.0, kNaN);};
  for (float r = 0.60f; r > 0.33f; r -= 0.04f) {
    step(with_region(ScanBuilder().object(-5.0, 5.0, r)).r);
  }
  step(with_region(ScanBuilder().object(-5.0, 5.0, 0.32f)).r);
  auto res = step(with_region(ScanBuilder().object(-5.0, 5.0, -kInf)).r);
  EXPECT_EQ(heldIn(res, -5.0, 5.0), raysIn(-5.0, 5.0));
  EXPECT_EQ(heldIn(res, 5.6, 25.0), 0u);
  // The object moves into the region: it is not followed there (the region was blind before).
  for (int k = 1; k <= 10; ++k) {
    const double from = -5.0 + 0.5 * k;
    res = step(with_region(ScanBuilder().object(from, from + 10.0, -kInf)).r);
  }
  EXPECT_EQ(heldIn(res, 6.0, 25.0), 0u);
  // Held: the object's rays outside the region (0 to 6 deg), all of them.
  for (std::size_t i = 0; i < kRays; ++i) {
    const bool in_object = i >= rayAt(0.0) && i < rayAt(6.0);
    EXPECT_EQ(std::isfinite(res.held[i]), in_object) << i << " at " << bearingDeg(i) << " deg";
  }
}

TEST_F(Hold, RaysThatReadValidAgainAreReleasedAtOnce)
{
  approachAndGoBlind(-5.0, 5.0, 0.32f);
  // The left half sees the background again: released in that scan, the right half stays.
  auto res = step(ScanBuilder().object(0.1, 5.0, kNaN).r);
  EXPECT_EQ(heldIn(res, -5.0, 0.0), 0u);
  EXPECT_EQ(heldIn(res, 0.1, 5.0), raysIn(0.1, 5.0));
  EXPECT_EQ(res.released_by_view, raysIn(-5.0, 0.0));
  // A valid reading nearer than before (the object seen again) also releases.
  res = step(ScanBuilder().object(0.1, 5.0, 0.35f).r);
  EXPECT_EQ(res.held_count, 0u);
  EXPECT_TRUE(hold_.heldGroups().empty());
}

TEST_F(Hold, ARunIsReleasedAfterTheTimeoutAndNotRestartedWhileBlind)
{
  BlindZoneHoldParams p;
  p.hold_timeout_s = 2.0;
  hold_.setParams(p);
  auto res = approachAndGoBlind(-5.0, 5.0, 0.32f);
  const double start = t_;
  ASSERT_GT(res.held_count, 0u);
  while (t_ + kDt - start < 2.0) {
    res = step(ScanBuilder().object(-5.0, 5.0, -kInf).r);
    ASSERT_EQ(res.held_count, raysIn(-5.0, 5.0)) << t_ - start;
    ASSERT_TRUE(res.timed_out_groups.empty());
  }
  res = step(ScanBuilder().object(-5.0, 5.0, -kInf).r);
  EXPECT_EQ(res.held_count, 0u);
  ASSERT_EQ(res.timed_out_groups.size(), 1u);
  EXPECT_NEAR(res.timed_out_groups[0].bearing_min_deg, -5.0, 0.1);
  EXPECT_NEAR(res.timed_out_groups[0].bearing_max_deg, 5.0, 0.1);
  EXPECT_NEAR(res.timed_out_groups[0].run_start_s, start, 1e-9);
  EXPECT_FLOAT_EQ(static_cast<float>(res.timed_out_groups[0].range_min_m), 0.32f);
  // Still blind: no new run. Seen again close and blind again: a new run.
  res = step(ScanBuilder().object(-5.0, 5.0, kNaN).r);
  EXPECT_EQ(res.held_count, 0u);
  step(ScanBuilder().object(-5.0, 5.0, 0.31f).r);
  res = step(ScanBuilder().object(-5.0, 5.0, -kInf).r);
  EXPECT_EQ(res.held_count, raysIn(-5.0, 5.0));
}

TEST_F(Hold, PlusInfinityIsFreeSpace)
{
  // Near, then +inf: no run (the camera says nothing is within its range).
  auto res = approachAndGoBlind(-5.0, 5.0, 0.32f, kInf);
  EXPECT_EQ(res.held_count, 0u);
  // A held ray that reads +inf is released.
  approachAndGoBlind(-5.0, 5.0, 0.32f);
  res = step(ScanBuilder().object(-5.0, 5.0, kInf).r);
  EXPECT_EQ(res.held_count, 0u);
  EXPECT_EQ(res.released_by_view, raysIn(-5.0, 5.0));
}

TEST_F(Hold, AnObjectThatLeavesTheViewAtTheEdgeWhileSeenStartsNoRun)
{
  // A box beside a pass: seen at 0.35 m in the rightmost rays, moving out of the view; its rays
  // then see the background.
  BlindZoneHoldResult res;
  for (int k = 0; k <= 12; ++k) {
    const double from = 33.0 + 0.6 * k;
    res = step(ScanBuilder().object(from, 40.0, 0.35f).r);
    EXPECT_EQ(res.held_count, 0u);
  }
  res = step(ScanBuilder().r);
  EXPECT_EQ(res.held_count, 0u);
  EXPECT_EQ(res.started, 0u);
}

TEST_F(Hold, AStaticBoxTheRoverStopsBeforeIsHeldAtTheLastRange)
{
  // The rover drives on at 0.30 m/s after the box went blind at 0.31 m and stops 0.17 m before
  // it (FollowLane's stop on the costmap's memory); the box stays blind for 20 s.
  auto res = approachAndGoBlind(-12.0, 12.0, 0.31f, -kInf, naturalColumns());
  const std::size_t held = res.held_count;
  ASSERT_GT(held, 0u);
  for (int k = 0; k < 600; ++k) {
    res = step(ScanBuilder().object(-12.0, 12.0, -kInf).columns(naturalColumns()).r);
    ASSERT_EQ(res.held_count, held) << k;
  }
  EXPECT_FLOAT_EQ(res.held[rayAt(0.0) + 1], 0.31f);
}

TEST_F(Hold, AFarObjectThatGoesBlindStartsNoRun)
{
  // NaN has many causes on a real camera: an object 1 m away that turns NaN is not held.
  auto res = approachAndGoBlind(-5.0, 5.0, 0.60f, kNaN);
  EXPECT_EQ(res.held_count, 0u);
}

TEST_F(Hold, TheNearTestIsAlongTheCameraAxis)
{
  // 0.45 m at 35 deg is 0.369 m along the axis (< 0.40): held. 0.45 m straight ahead is not.
  auto res = approachAndGoBlind(34.0, 36.0, 0.45f);
  EXPECT_EQ(heldIn(res, 34.0, 36.0), raysIn(34.0, 36.0));
  hold_.reset();
  res = approachAndGoBlind(-1.0, 1.0, 0.45f);
  EXPECT_EQ(res.held_count, 0u);
}

TEST_F(Hold, ABlindReadingLongAfterTheLastNearOneStartsNoRun)
{
  step(ScanBuilder().object(-5.0, 5.0, 0.32f).r);
  t_ += 0.5;   // no scans for 0.5 s (more than start_window_s)
  const auto res = step(ScanBuilder().object(-5.0, 5.0, -kInf).r);
  EXPECT_EQ(res.held_count, 0u);
}

TEST_F(Hold, RaysThatTurnedBlindJustBeforeTheStartJoin)
{
  // The object's far edge (2..5 deg) went blind one scan earlier, from 0.45 m (not near): it
  // joins the run that starts on the near part and takes its range.
  step(ScanBuilder().object(-5.0, 2.0, 0.36f).object(2.1, 5.0, 0.45f).r);
  step(ScanBuilder().object(-5.0, 2.0, 0.33f).object(2.1, 5.0, kNaN).r);
  const auto res = step(ScanBuilder().object(-5.0, 5.0, -kInf).r);
  EXPECT_EQ(heldIn(res, -5.0, 5.0), raysIn(-5.0, 5.0));
  EXPECT_FLOAT_EQ(res.held[rayAt(4.0)], 0.33f);
}

TEST_F(Hold, SwitchedOffNothingIsHeld)
{
  BlindZoneHoldParams p;
  p.enabled = false;
  hold_.setParams(p);
  auto res = approachAndGoBlind(-5.0, 5.0, 0.32f);
  EXPECT_EQ(res.held_count, 0u);
  for (float v : res.held) {
    EXPECT_TRUE(std::isnan(v));
  }
  // Switched off while holding: dropped at once.
  p.enabled = true;
  hold_.setParams(p);
  res = approachAndGoBlind(-5.0, 5.0, 0.32f);
  ASSERT_GT(res.held_count, 0u);
  p.enabled = false;
  hold_.setParams(p);
  res = step(ScanBuilder().object(-5.0, 5.0, -kInf).r);
  EXPECT_EQ(res.held_count, 0u);
}

TEST_F(Hold, AnotherGeometryOrTimeGoingBackResets)
{
  approachAndGoBlind(-5.0, 5.0, 0.32f);
  auto g = simGeometry();
  g.angle_increment *= 1.01;
  auto res = hold_.update(t_ + kDt, ScanBuilder().object(-5.0, 5.0, -kInf).r, g);
  EXPECT_TRUE(res.reset);
  EXPECT_EQ(res.held_count, 0u);
  approachAndGoBlind(-5.0, 5.0, 0.32f);
  res = hold_.update(t_ - 5.0, ScanBuilder().object(-5.0, 5.0, -kInf).r, simGeometry());
  EXPECT_TRUE(res.reset);
  EXPECT_EQ(res.held_count, 0u);
}

// A limit, documented: rays beside a run that flicker between valid and NaN (an object's edge, a
// glossy surface on the real camera) join the run on each turn to NaN, at the run's range, and
// leave it on each valid reading. While the run lasts its bearings can grow this way.
TEST_F(Hold, FlickeringRaysBesideARunJoinItWhileBlind)
{
  approachAndGoBlind(-5.0, 5.0, 0.32f);
  auto res = step(ScanBuilder().object(-5.0, 5.0, -kInf).object(5.1, 8.0, kNaN).r);
  EXPECT_EQ(heldIn(res, 5.1, 8.0), raysIn(5.1, 8.0));
  EXPECT_FLOAT_EQ(res.held[rayAt(7.0)], 0.32f);
  res = step(ScanBuilder().object(-5.0, 5.0, -kInf).r);   // the flicker reads valid again
  EXPECT_EQ(heldIn(res, 5.1, 8.0), 0u);
  EXPECT_EQ(heldIn(res, -5.0, 5.0), raysIn(-5.0, 5.0));
}
