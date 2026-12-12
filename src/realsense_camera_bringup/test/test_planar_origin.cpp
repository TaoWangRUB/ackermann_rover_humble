#include <cmath>

#include <gtest/gtest.h>

#include "realsense_camera_bringup/planar_origin.hpp"

using realsense_camera_bringup::PlanarOrigin;
using realsense_camera_bringup::Pose3;
using realsense_camera_bringup::planar_origin_of;
using realsense_camera_bringup::subtract_planar_origin;

namespace
{
constexpr double kTol = 1e-9;
constexpr double kDeg = M_PI / 180.0;

// ZYX Euler angles (rad) to a pose.
Pose3 pose(double x, double y, double z, double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  return {x, y, z,
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
    cr * cp * cy + sr * sp * sy};
}

void rpy(const Pose3 & p, double & roll, double & pitch, double & yaw)
{
  roll = std::atan2(2 * (p.qw * p.qx + p.qy * p.qz), 1 - 2 * (p.qx * p.qx + p.qy * p.qy));
  pitch = std::asin(2 * (p.qw * p.qy - p.qz * p.qx));
  yaw = std::atan2(2 * (p.qw * p.qz + p.qx * p.qy), 1 - 2 * (p.qy * p.qy + p.qz * p.qz));
}

void expect_pose(const Pose3 & got, double x, double y, double z, double roll, double pitch, double yaw)
{
  EXPECT_NEAR(got.x, x, kTol);
  EXPECT_NEAR(got.y, y, kTol);
  EXPECT_NEAR(got.z, z, kTol);
  double r, p, w;
  rpy(got, r, p, w);
  EXPECT_NEAR(r, roll, kTol);
  EXPECT_NEAR(p, pitch, kTol);
  EXPECT_NEAR(std::remainder(w - yaw, 2 * M_PI), 0.0, kTol);
}
}  // namespace

TEST(PlanarOrigin, FirstSampleStartsAtZeroInThePlane)
{
  // Sampled while the rover drops after the spawn: high and a little tilted.
  const Pose3 first = pose(-0.6, 0.3, 0.092, 0.4 * kDeg, -1.1 * kDeg, 40.0 * kDeg);
  const PlanarOrigin o = planar_origin_of(first);
  EXPECT_NEAR(o.yaw, 40.0 * kDeg, kTol);
  expect_pose(subtract_planar_origin(o, first), 0, 0, 0.092, 0.4 * kDeg, -1.1 * kDeg, 0);
}

TEST(PlanarOrigin, HeightRollAndPitchPassThrough)
{
  const PlanarOrigin o = planar_origin_of(pose(-0.6, 0.3, 0.092, 0.4 * kDeg, -1.1 * kDeg, 40.0 * kDeg));
  // At rest on the wheels later: the height and tilt of now, not of the first sample.
  const Pose3 rest = pose(-0.6, 0.3, 0.0385, -0.2 * kDeg, 0.3 * kDeg, 40.0 * kDeg);
  expect_pose(subtract_planar_origin(o, rest), 0, 0, 0.0385, -0.2 * kDeg, 0.3 * kDeg, 0);
}

TEST(PlanarOrigin, MoveAheadWithStartYaw)
{
  const PlanarOrigin o = planar_origin_of(pose(-0.6, 0.3, 0.0385, 0, 0, 40.0 * kDeg));
  // 0.3 m straight ahead along the start heading and a turn by 30 deg.
  const double h = 40.0 * kDeg;
  const Pose3 moved = pose(-0.6 + 0.3 * std::cos(h), 0.3 + 0.3 * std::sin(h), 0.0385, 0, 0, 70.0 * kDeg);
  expect_pose(subtract_planar_origin(o, moved), 0.3, 0, 0.0385, 0, 0, 30.0 * kDeg);
}

TEST(PlanarOrigin, SidewaysMoveAndYawWrap)
{
  const PlanarOrigin o = planar_origin_of(pose(2.0, -1.0, 0.0, 0, 0, 170.0 * kDeg));
  // 0.5 m to the left of the start heading, turned on to -170 deg (= +20 deg).
  const double left = 170.0 * kDeg + M_PI / 2;
  const Pose3 moved = pose(2.0 + 0.5 * std::cos(left), -1.0 + 0.5 * std::sin(left), 0.0, 0, 0,
      -170.0 * kDeg);
  expect_pose(subtract_planar_origin(o, moved), 0, 0.5, 0, 0, 0, 20.0 * kDeg);
}

TEST(PlanarOrigin, TiltedPoseKeepsItsTiltAfterTheTurn)
{
  const PlanarOrigin o = planar_origin_of(pose(0, 0, 0, 0, 0, -75.0 * kDeg));
  const Pose3 tilted = pose(1.0, 1.0, 0.2, 5.0 * kDeg, -3.0 * kDeg, 10.0 * kDeg);
  const double c = std::cos(-75.0 * kDeg), s = std::sin(-75.0 * kDeg);
  expect_pose(subtract_planar_origin(o, tilted), c + s, -s + c, 0.2, 5.0 * kDeg, -3.0 * kDeg, 85.0 * kDeg);
}

TEST(PlanarOrigin, QuaternionNeedNotBeNormalised)
{
  Pose3 first = pose(0, 0, 0, 0, 0, 40.0 * kDeg);
  first.qz *= 3.0;
  first.qw *= 3.0;
  const PlanarOrigin o = planar_origin_of(first);
  EXPECT_NEAR(o.yaw, 40.0 * kDeg, kTol);
  Pose3 later = pose(0, 0, 0, 0, 0, 50.0 * kDeg);
  later.qx *= 2.0;
  later.qy *= 2.0;
  later.qz *= 2.0;
  later.qw *= 2.0;
  const Pose3 rel = subtract_planar_origin(o, later);
  EXPECT_NEAR(rel.qx * rel.qx + rel.qy * rel.qy + rel.qz * rel.qz + rel.qw * rel.qw, 1.0, kTol);
  expect_pose(rel, 0, 0, 0, 0, 0, 10.0 * kDeg);
}
