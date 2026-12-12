#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "realsense_camera_bringup/odom_validity.hpp"

using nav_msgs::msg::Odometry;
using realsense_camera_bringup::odom_pose_is_valid;

namespace
{
Odometry valid_odom()
{
  Odometry msg;
  msg.pose.pose.position.x = 1.0;
  msg.pose.pose.position.y = -2.0;
  msg.pose.pose.position.z = 0.1;
  msg.pose.pose.orientation.w = 1.0;
  return msg;
}
}  // namespace

TEST(OdomValidity, AcceptsFinitePose)
{
  EXPECT_TRUE(odom_pose_is_valid(valid_odom()));
}

TEST(OdomValidity, RejectsNanPosition)
{
  auto msg = valid_odom();
  msg.pose.pose.position.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(odom_pose_is_valid(msg));
}

TEST(OdomValidity, RejectsNanOrientation)
{
  auto msg = valid_odom();
  msg.pose.pose.orientation.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(odom_pose_is_valid(msg));
}

TEST(OdomValidity, RejectsInfinity)
{
  auto msg = valid_odom();
  msg.pose.pose.position.x = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(odom_pose_is_valid(msg));
}

TEST(OdomValidity, RejectsZeroQuaternion)
{
  auto msg = valid_odom();
  msg.pose.pose.orientation.w = 0.0;
  EXPECT_FALSE(odom_pose_is_valid(msg));
}

// A pose with every field NaN, the worst case of a source that lost tracking
// (2026-11-16: the relay's TF carried NaN after the T265 lost its pose in the
// dark).
TEST(OdomValidity, RejectsAllNanPose)
{
  auto msg = valid_odom();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  msg.pose.pose.position.x = msg.pose.pose.position.y = msg.pose.pose.position.z = nan;
  msg.pose.pose.orientation.x = msg.pose.pose.orientation.y = nan;
  msg.pose.pose.orientation.z = msg.pose.pose.orientation.w = nan;
  EXPECT_FALSE(odom_pose_is_valid(msg));
}
