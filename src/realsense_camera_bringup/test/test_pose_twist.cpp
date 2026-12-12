#include <cmath>

#include <gtest/gtest.h>

#include "realsense_camera_bringup/pose_twist.hpp"

using realsense_camera_bringup::Vec3;
using realsense_camera_bringup::rotate_world_to_body;

namespace
{
constexpr double kTol = 1e-9;

void expect_vec(const Vec3 & got, double x, double y, double z)
{
  EXPECT_NEAR(got.x, x, kTol);
  EXPECT_NEAR(got.y, y, kTol);
  EXPECT_NEAR(got.z, z, kTol);
}
}  // namespace

TEST(PoseTwist, IdentityKeepsVector)
{
  expect_vec(rotate_world_to_body(0, 0, 0, 1, {0.3, -0.2, 0.1}), 0.3, -0.2, 0.1);
}

TEST(PoseTwist, YawAboutZ)
{
  // Body rotated +90 deg about z: body x points along world y. Moving along
  // world +y is moving straight ahead in the body frame.
  const double s = std::sin(M_PI / 4), c = std::cos(M_PI / 4);
  expect_vec(rotate_world_to_body(0, 0, s, c, {0.0, 1.0, 0.0}), 1.0, 0.0, 0.0);
  expect_vec(rotate_world_to_body(0, 0, s, c, {-1.0, 0.0, 0.0}), 0.0, 1.0, 0.0);
}

TEST(PoseTwist, T265YawAboutNativeYAxis)
{
  // The T265's native frame has y up, so a heading change is a rotation about
  // y. Rotated +90 deg about y, body x points along world -z.
  const double s = std::sin(M_PI / 4), c = std::cos(M_PI / 4);
  expect_vec(rotate_world_to_body(0, s, 0, c, {0.0, 0.0, -0.3}), 0.3, 0.0, 0.0);
}

TEST(PoseTwist, RoverCase95DegreesOffStartHeading)
{
  // The case measured on the rover: heading 95 deg from the start-up heading,
  // driving straight ahead at 0.27 m/s. The world-frame velocity has only a
  // small component along the start-up axis; the body-frame one is all ahead.
  const double yaw = 95.0 * M_PI / 180.0;
  const double v = 0.27;
  const Vec3 world{v * std::cos(yaw), v * std::sin(yaw), 0.0};
  expect_vec(rotate_world_to_body(0, 0, std::sin(yaw / 2), std::cos(yaw / 2), world), v, 0.0, 0.0);
}

TEST(PoseTwist, NonUnitQuaternionIsNormalised)
{
  const double s = std::sin(M_PI / 4), c = std::cos(M_PI / 4);
  expect_vec(rotate_world_to_body(0, 0, 3 * s, 3 * c, {0.0, 1.0, 0.0}), 1.0, 0.0, 0.0);
}

TEST(PoseTwist, InvalidQuaternionGivesNan)
{
  const Vec3 zero = rotate_world_to_body(0, 0, 0, 0, {1.0, 0.0, 0.0});
  EXPECT_TRUE(std::isnan(zero.x) && std::isnan(zero.y) && std::isnan(zero.z));
  const Vec3 bad = rotate_world_to_body(NAN, 0, 0, 1, {1.0, 0.0, 0.0});
  EXPECT_TRUE(std::isnan(bad.x));
}
