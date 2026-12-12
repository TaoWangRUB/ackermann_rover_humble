#ifndef REALSENSE_CAMERA_BRINGUP__ODOM_VALIDITY_HPP_
#define REALSENSE_CAMERA_BRINGUP__ODOM_VALIDITY_HPP_

#include <cmath>

#include <nav_msgs/msg/odometry.hpp>

namespace realsense_camera_bringup
{

/// True when the pose of an odometry message can be used: position and
/// orientation are finite and the quaternion is not zero.
/// A T265 that lost tracking, e.g. in the dark, sends NaN poses.
inline bool odom_pose_is_valid(const nav_msgs::msg::Odometry & msg)
{
  const auto & p = msg.pose.pose.position;
  const auto & q = msg.pose.pose.orientation;
  if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
    std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w)))
  {
    return false;
  }
  return (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 1e-12;
}

}  // namespace realsense_camera_bringup

#endif  // REALSENSE_CAMERA_BRINGUP__ODOM_VALIDITY_HPP_
