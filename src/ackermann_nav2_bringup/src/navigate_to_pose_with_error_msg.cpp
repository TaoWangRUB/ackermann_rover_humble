#include "ackermann_nav2_bringup/navigate_to_pose_with_error_msg.hpp"

#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace ackermann_nav2_bringup
{

namespace
{

/// "x_error_code" -> "x_error_msg"; empty for a name that does not end in "_code".
std::string msgKey(const std::string & code_key)
{
  const std::string suffix = "_code";
  if (code_key.size() <= suffix.size() ||
    code_key.compare(code_key.size() - suffix.size(), suffix.size(), suffix) != 0)
  {
    return std::string();
  }
  return code_key.substr(0, code_key.size() - suffix.size()) + "_msg";
}

}  // namespace

std::string errorMsgFromBlackboard(
  const BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names,
  uint16_t code)
{
  if (code == 0) {
    return std::string();
  }
  for (const auto & name : error_code_names) {
    const std::string key = msgKey(name);
    if (key.empty()) {
      continue;
    }
    try {
      int value = 0;
      if (!blackboard.get<int>(name, value) || value != static_cast<int>(code)) {
        continue;
      }
      std::string msg;
      if (blackboard.get<std::string>(key, msg) && !msg.empty()) {
        return msg;
      }
    } catch (const std::exception &) {
      // An entry of another type: not ours.
    }
  }
  return std::string();
}

void clearErrorMsgs(BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names)
{
  for (const auto & name : error_code_names) {
    const std::string key = msgKey(name);
    if (!key.empty() && blackboard.getEntry(key)) {
      try {
        blackboard.set<std::string>(key, std::string());
      } catch (const std::exception &) {
      }
    }
  }
}

bool NavigateToPoseWithErrorMsg::configure(
  rclcpp_lifecycle::LifecycleNode::WeakPtr node,
  std::shared_ptr<nav2_util::OdomSmoother> odom_smoother)
{
  std::string route_frame;
  if (auto n = node.lock()) {
    // Declared by bt_navigator's action server before this runs.
    if (n->has_parameter("error_code_names")) {
      error_code_names_ = n->get_parameter("error_code_names").as_string_array();
    }
    if (!n->has_parameter("route_frame")) {
      n->declare_parameter("route_frame", std::string());
    }
    route_frame = n->get_parameter("route_frame").as_string();
  }
  const bool ok = nav2_bt_navigator::NavigateToPoseNavigator::configure(node, odom_smoother);
  // The blackboard exists by now and is the one every tree of this navigator is created with.
  if (!route_frame.empty() && bt_action_server_) {
    bt_action_server_->getBlackboard()->set<std::string>("route_frame", route_frame);
  }
  return ok;
}

void NavigateToPoseWithErrorMsg::goalCompleted(
  typename ActionT::Result::SharedPtr result,
  const nav2_behavior_tree::BtStatus final_bt_status)
{
  nav2_bt_navigator::NavigateToPoseNavigator::goalCompleted(result, final_bt_status);
  auto blackboard = bt_action_server_->getBlackboard();
  if (!blackboard) {
    return;
  }
  if (result && result->error_msg.empty()) {
    result->error_msg = errorMsgFromBlackboard(*blackboard, error_code_names_, result->error_code);
  }
  clearErrorMsgs(*blackboard, error_code_names_);
}

}  // namespace ackermann_nav2_bringup

PLUGINLIB_EXPORT_CLASS(ackermann_nav2_bringup::NavigateToPoseWithErrorMsg, nav2_core::NavigatorBase)
