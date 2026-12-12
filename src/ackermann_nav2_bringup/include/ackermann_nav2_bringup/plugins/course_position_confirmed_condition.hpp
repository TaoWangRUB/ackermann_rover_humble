// Behaviour tree condition CoursePositionConfirmed: SUCCESS while the rover's position on the
// course is confirmed, FAILURE otherwise (decision and error codes in
// ackermann_nav2_bringup/course_position_status.hpp).
//
// It listens to course_localizer's status (port status_topic; reliable, transient local, depth 1,
// as the localizer publishes it, so the newest status arrives at once). The age of a status is
// taken from its source timestamp (wall clock; the localizer republishes every 2 s), so a status
// that waited in the queue does not count as new. The subscription is served in tick(), from its
// own callback group, like Nav2's IsBatteryLow condition.
//
// On FAILURE it sets the output ports error_code_id (a CoursePositionErrorCode) and error_msg
// (the reason; on SUCCESS 0 and empty), and logs the reason once per goal (again only when the reason changes). With the
// error_code_id key in bt_navigator's error_code_names the code reaches the NavigateToPose result;
// the message reaches it through ackermann_nav2_bringup's navigator (navigate_to_pose_with_error_msg).
#ifndef ACKERMANN_NAV2_BRINGUP__PLUGINS__COURSE_POSITION_CONFIRMED_CONDITION_HPP_
#define ACKERMANN_NAV2_BRINGUP__PLUGINS__COURSE_POSITION_CONFIRMED_CONDITION_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "ackermann_nav2_bringup/course_position_status.hpp"

namespace ackermann_nav2_bringup
{

class CoursePositionConfirmed : public BT::ConditionNode
{
public:
  CoursePositionConfirmed(const std::string & name, const BT::NodeConfiguration & conf);
  CoursePositionConfirmed() = delete;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>(
        "status_topic", std::string("/course_localizer/status"), "course_localizer's status"),
      BT::InputPort<double>(
        "max_age_s", 3.0, "A status older than this counts as none (the localizer sends one "
        "at least every 2 s)"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>(
        "goal", "The goal, only to log the reason once per goal (default: the blackboard's goal)"),
      BT::OutputPort<uint16_t>("error_code_id", "Error code when the position is not confirmed"),
      BT::OutputPort<std::string>("error_msg", "Reason when the position is not confirmed"),
    };
  }

private:
  void onStatus(std_msgs::msg::String::ConstSharedPtr msg, const rclcpp::MessageInfo & info);

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  std::string topic_;
  std::chrono::system_clock::time_point started_;

  std::mutex mutex_;
  bool have_status_{false};
  CourseStatus status_;
  std::chrono::system_clock::time_point status_time_;

  // Logging once per goal.
  bool last_was_failure_{false};
  uint16_t last_code_{0};
  geometry_msgs::msg::PoseStamped last_goal_;
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__PLUGINS__COURSE_POSITION_CONFIRMED_CONDITION_HPP_
