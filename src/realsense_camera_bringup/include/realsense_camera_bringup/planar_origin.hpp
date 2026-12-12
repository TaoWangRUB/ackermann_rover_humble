#pragma once

// Planar origin for an odometry input whose child frame already is the base
// frame (Gazebo's odometry publisher in simulation, a gravity-aligned world).
//
// The real T265 starts at zero with a gravity-aligned frame: only its origin
// in the plane and its heading are arbitrary. To start the simulated odometry
// the same way, only x, y and yaw of the first sample are taken away:
//
//   origin  = translation (x0, y0, 0), rotation Rz(yaw0)
//   output  = origin^-1 * input
//   p_out   = Rz(-yaw0) * (p_in - (x0, y0, 0))
//   q_out   = qz(-yaw0) * q_in
//
// A rotation about the vertical keeps the frame gravity-aligned, so z, roll
// and pitch (ZYX Euler angles) of the output are those of the input, and the
// output yaw is the input yaw minus yaw0. A first sample taken while the
// rover still drops onto its wheels after the spawn therefore leaves no
// height offset or tilt in the odom frame.

#include <cmath>

namespace realsense_camera_bringup
{

struct PlanarOrigin
{
  double x;
  double y;
  double yaw;
};

struct Pose3
{
  double x;
  double y;
  double z;
  double qx;
  double qy;
  double qz;
  double qw;
};

/// Yaw (ZYX Euler, rad) of a quaternion; it need not be normalised.
inline double yaw_of(double qx, double qy, double qz, double qw)
{
  return std::atan2(2.0 * (qw * qz + qx * qy), qw * qw + qx * qx - qy * qy - qz * qz);
}

/// x, y and yaw of a pose: the origin to take away from all later poses.
inline PlanarOrigin planar_origin_of(const Pose3 & first)
{
  return {first.x, first.y, yaw_of(first.qx, first.qy, first.qz, first.qw)};
}

/// The pose relative to the planar origin (see the file comment). The output
/// quaternion is normalised.
inline Pose3 subtract_planar_origin(const PlanarOrigin & origin, const Pose3 & pose)
{
  const double c = std::cos(origin.yaw);
  const double s = std::sin(origin.yaw);
  const double dx = pose.x - origin.x;
  const double dy = pose.y - origin.y;
  // qz(-yaw0) = (0, 0, -sin(yaw0 / 2), cos(yaw0 / 2)), left-multiplied.
  const double hz = -std::sin(origin.yaw / 2.0);
  const double hw = std::cos(origin.yaw / 2.0);
  double qx = hw * pose.qx - hz * pose.qy;
  double qy = hw * pose.qy + hz * pose.qx;
  double qz = hw * pose.qz + hz * pose.qw;
  double qw = hw * pose.qw - hz * pose.qz;
  const double n = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (n > 0.0) {
    qx /= n;
    qy /= n;
    qz /= n;
    qw /= n;
  }
  return {c * dx + s * dy, -s * dx + c * dy, pose.z, qx, qy, qz, qw};
}

}  // namespace realsense_camera_bringup
