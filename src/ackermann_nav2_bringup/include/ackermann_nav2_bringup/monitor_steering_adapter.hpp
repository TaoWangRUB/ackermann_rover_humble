// MonitorSteeringAdapter: the collision monitor limits the speed only, the steering command
// passes through unchanged (mappings and their reasons: monitor_steering.hpp).
//
//   velocity_smoother -> command_in_topic (cmd_vel_smoothed, angular.z = steering command)
//     -> adapter -> monitor_in_topic (angular.z = true yaw rate) -> collision_monitor
//     -> monitor_out_topic -> adapter -> command_out_topic (cmd_vel: the monitor's speed, the
//        newest steering command)
//
// One message out per message in, in both directions; no timer. The only state is the newest
// steering command and its arrival time (steady clock: wall time, also with use_sim_time).
// All four topics are geometry_msgs/TwistStamped.
//
// Parameters: wheel_base_m, steering_per_command, max_steering_command, mirror_when_reversing
// (SteeringGeometry), steering_timeout_s (default 0.5), the four topic names.
#ifndef ACKERMANN_NAV2_BRINGUP__MONITOR_STEERING_ADAPTER_HPP_
#define ACKERMANN_NAV2_BRINGUP__MONITOR_STEERING_ADAPTER_HPP_

#include <chrono>

#include "ackermann_nav2_bringup/monitor_steering.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ackermann_nav2_bringup
{

class MonitorSteeringAdapter : public rclcpp::Node
{
public:
  explicit MonitorSteeringAdapter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  const SteeringGeometry & geometry() const {return geometry_;}

private:
  using Twist = geometry_msgs::msg::TwistStamped;

  void onCommand(Twist::UniquePtr msg);
  void onMonitorOutput(Twist::UniquePtr msg);

  SteeringGeometry geometry_;
  double steering_timeout_s_{0.5};

  bool have_steering_{false};
  double steering_{0.0};
  std::chrono::steady_clock::time_point steering_time_{};

  rclcpp::Publisher<Twist>::SharedPtr monitor_in_pub_;
  rclcpp::Publisher<Twist>::SharedPtr command_out_pub_;
  rclcpp::Subscription<Twist>::SharedPtr command_in_sub_;
  rclcpp::Subscription<Twist>::SharedPtr monitor_out_sub_;
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__MONITOR_STEERING_ADAPTER_HPP_
