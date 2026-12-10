#include "ackermann_nav2_bringup/monitor_steering_adapter.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace ackermann_nav2_bringup
{

MonitorSteeringAdapter::MonitorSteeringAdapter(const rclcpp::NodeOptions & options)
: rclcpp::Node("monitor_steering_adapter", options)
{
  geometry_.wheel_base_m = declare_parameter("wheel_base_m", geometry_.wheel_base_m);
  geometry_.steering_per_command =
    declare_parameter("steering_per_command", geometry_.steering_per_command);
  geometry_.max_steering_command =
    declare_parameter("max_steering_command", geometry_.max_steering_command);
  geometry_.mirror_when_reversing =
    declare_parameter("mirror_when_reversing", geometry_.mirror_when_reversing);
  steering_timeout_s_ = declare_parameter("steering_timeout_s", steering_timeout_s_);
  const auto command_in = declare_parameter("command_in_topic", std::string("cmd_vel_smoothed"));
  const auto monitor_in = declare_parameter("monitor_in_topic", std::string("cmd_vel_monitor_in"));
  const auto monitor_out =
    declare_parameter("monitor_out_topic", std::string("cmd_vel_monitor_out"));
  const auto command_out = declare_parameter("command_out_topic", std::string("cmd_vel"));

  if (!(geometry_.wheel_base_m > 0.0) || !(geometry_.steering_per_command > 0.0) ||
    !(geometry_.max_steering_command > 0.0) || !(steering_timeout_s_ > 0.0))
  {
    throw std::invalid_argument(
            "monitor_steering_adapter: wheel_base_m, steering_per_command, "
            "max_steering_command and steering_timeout_s must be > 0");
  }

  // Reliable, depth 10: matches the smoother's and the monitor's publishers and subscribers.
  const rclcpp::QoS qos(10);
  monitor_in_pub_ = create_publisher<Twist>(monitor_in, qos);
  command_out_pub_ = create_publisher<Twist>(command_out, qos);
  command_in_sub_ = create_subscription<Twist>(
    command_in, qos, [this](Twist::UniquePtr msg) {onCommand(std::move(msg));});
  monitor_out_sub_ = create_subscription<Twist>(
    monitor_out, qos, [this](Twist::UniquePtr msg) {onMonitorOutput(std::move(msg));});

  RCLCPP_INFO(
    get_logger(),
    "%s -> %s (yaw rate) -> collision monitor -> %s -> %s (steering kept); wheel base %.3f m, "
    "%.3f rad per unit, full lock at %.2f, mirrored reversing %s, steering timeout %.2f s",
    command_in_sub_->get_topic_name(), monitor_in_pub_->get_topic_name(),
    monitor_out_sub_->get_topic_name(), command_out_pub_->get_topic_name(),
    geometry_.wheel_base_m, geometry_.steering_per_command, geometry_.max_steering_command,
    geometry_.mirror_when_reversing ? "yes" : "no", steering_timeout_s_);
}

void MonitorSteeringAdapter::onCommand(Twist::UniquePtr msg)
{
  have_steering_ = true;
  steering_ = msg->twist.angular.z;
  steering_time_ = std::chrono::steady_clock::now();
  msg->twist.angular.z = yawRateOf(msg->twist.linear.x, steering_, geometry_);
  monitor_in_pub_->publish(std::move(msg));
}

void MonitorSteeringAdapter::onMonitorOutput(Twist::UniquePtr msg)
{
  const double age_s = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - steering_time_).count();
  msg->twist.angular.z = steeringToDrive(have_steering_, steering_, age_s, steering_timeout_s_);
  command_out_pub_->publish(std::move(msg));
}

}  // namespace ackermann_nav2_bringup

RCLCPP_COMPONENTS_REGISTER_NODE(ackermann_nav2_bringup::MonitorSteeringAdapter)
