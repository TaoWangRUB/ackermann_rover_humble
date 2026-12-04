#pragma once

// librealsense reports a pose stream's velocity and angular velocity (T265) in
// the pose's world frame, the frame the device started in. nav_msgs/Odometry
// carries its twist in child_frame_id (REP 105), and every consumer here
// assumes that: odom_tf_relay, Nav2's controller and the PX4 vision bridge
// (sent to PX4 as VELOCITY_FRAME_BODY_FRD). Measured on the rover 2026-12-04
// before this conversion existed: driving straight ahead at about 0.3 m/s with
// the heading 95 deg away from the start-up heading, twist.linear.x read about
// -0.03 m/s, the speed along the start-up axis.
//
// The official realsense-ros wrapper applies the same inverse rotation to both
// vectors (base_realsense_node.cpp, pose callback).

#include <cmath>
#include <limits>

namespace realsense_camera_bringup
{

struct Vec3
{
  double x;
  double y;
  double z;
};

/// Rotate a world-frame vector into the body frame: R(q)^T * v, where the unit
/// quaternion q = (qx, qy, qz, qw) rotates body-frame vectors into the world
/// frame (librealsense pose.rotation). q need not be normalised; a zero or
/// non-finite q yields NaN so that nobody trusts the result.
inline Vec3 rotate_world_to_body(double qx, double qy, double qz, double qw, const Vec3 & v)
{
  const double n = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (!std::isfinite(n) || n < 1e-9) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    return {nan, nan, nan};
  }
  // Inverse rotation = conjugate quaternion (-u, w) of the normalised q.
  const double ux = -qx / n;
  const double uy = -qy / n;
  const double uz = -qz / n;
  const double w = qw / n;
  // v' = v + w * t + u x t, with t = 2 * (u x v)
  const double tx = 2.0 * (uy * v.z - uz * v.y);
  const double ty = 2.0 * (uz * v.x - ux * v.z);
  const double tz = 2.0 * (ux * v.y - uy * v.x);
  return {
    v.x + w * tx + (uy * tz - uz * ty),
    v.y + w * ty + (uz * tx - ux * tz),
    v.z + w * tz + (ux * ty - uy * tx)};
}

}  // namespace realsense_camera_bringup
