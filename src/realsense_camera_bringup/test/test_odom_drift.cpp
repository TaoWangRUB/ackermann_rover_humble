// Simulated odometry drift (realsense_camera_bringup/odom_drift.hpp): off by
// default, the error grows with the distance driven (scale along the path,
// heading per metre), not with time, and the twist drifts the same way.

#include <gtest/gtest.h>

#include <cmath>

#include "realsense_camera_bringup/odom_drift.hpp"

using realsense_camera_bringup::OdomDrift;
using realsense_camera_bringup::Planar;

TEST(OdomDrift, ParseAndOff)
{
  EXPECT_FALSE(OdomDrift::parse("").active());
  EXPECT_FALSE(OdomDrift::parse("1,0").active());
  const auto d = OdomDrift::parse("1.02,0.3");
  EXPECT_TRUE(d.active());
  EXPECT_DOUBLE_EQ(d.scale(), 1.02);
  EXPECT_NEAR(d.yaw_rad_per_m(), 0.3 * M_PI / 180.0, 1e-15);
  EXPECT_THROW(OdomDrift::parse("1.02"), std::invalid_argument);
  EXPECT_THROW(OdomDrift::parse("1.02,x"), std::invalid_argument);
  EXPECT_THROW(OdomDrift::parse("0,0.3"), std::invalid_argument);
  EXPECT_THROW(OdomDrift::parse("1.02,0.3,1"), std::invalid_argument);
  // Off: poses pass through unchanged.
  OdomDrift off;
  for (int i = 0; i < 10; ++i) {
    const Planar p{0.1 * i, 0.05 * i, 0.02 * i};
    const Planar q = off.apply(p);
    EXPECT_NEAR(q.x, p.x, 1e-12);
    EXPECT_NEAR(q.y, p.y, 1e-12);
    EXPECT_NEAR(q.yaw, p.yaw, 1e-12);
  }
}

TEST(OdomDrift, StraightIsTooLongByTheScale)
{
  OdomDrift d(1.02, 0.0);
  Planar q{};
  for (int i = 0; i <= 100; ++i) {
    q = d.apply(Planar{1.0 + 0.05 * i, 2.0, 0.0});   // 5 m along x from (1, 2)
  }
  EXPECT_NEAR(q.x, 1.0 + 5.0 * 1.02, 1e-9);
  EXPECT_NEAR(q.y, 2.0, 1e-12);
  EXPECT_NEAR(d.distance_m(), 5.0, 1e-9);
}

TEST(OdomDrift, HeadingDriftsPerMetreWhereTheRoverIs)
{
  // 0.3 deg per metre: after 4 m straight the heading is 1.2 deg off and the
  // path bends away by about k L^2 / 2.
  const double k = 0.3 * M_PI / 180.0;
  OdomDrift d(1.0, k);
  Planar q{};
  const int n = 400;
  for (int i = 0; i <= n; ++i) {
    q = d.apply(Planar{0.01 * i, 0.0, 0.0});
  }
  EXPECT_NEAR(q.yaw, 4.0 * k, 1e-9);
  EXPECT_NEAR(q.y, k * 4.0 * 4.0 / 2.0, 2e-4);
  // Standing still: no more drift.
  for (int i = 0; i < 50; ++i) {
    q = d.apply(Planar{4.0, 0.0, 0.0});
  }
  EXPECT_NEAR(q.yaw, 4.0 * k, 1e-9);
  // Twist.
  double vx = 0.3, vy = 0.0, wz = 0.1;
  d.apply_twist(vx, vy, wz);
  EXPECT_NEAR(vx, 0.3, 1e-12);
  EXPECT_NEAR(wz, 0.1 + k * 0.3, 1e-12);
}
