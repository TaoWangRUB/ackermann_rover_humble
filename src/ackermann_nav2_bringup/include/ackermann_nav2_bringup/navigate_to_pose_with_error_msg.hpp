// NavigateToPose with the error message in the result.
//
// Nav2 1.3.11 (Jazzy) puts the lowest non-zero error code of bt_navigator's error_code_names into
// the NavigateToPose result but never fills its error_msg. This navigator is Nav2's own
// (nav2_bt_navigator::NavigateToPoseNavigator, behaviour unchanged) plus, when a goal ends: for
// each name in error_code_names that ends in "_code" whose blackboard value is the result's error
// code, the blackboard entry of the same name ending in "_msg" (course_position_error_code ->
// course_position_error_msg) becomes the result's error_msg. The "_msg" entries are cleared
// afterwards, as bt_navigator clears the codes. Later Nav2 versions do the same in bt_navigator
// itself (error_code_name_prefixes with "_error_code" / "_error_msg").
//
// It also puts its route_frame parameter (the route server's frame, which nav2_bringup.launch.py
// copies from the route server's parameters) on the blackboard as "route_frame", where the lane
// trees' HoldGoalInFrame reads it. No such parameter: no entry.
//
// Selected by nav2_bringup.launch.py for lane sessions only (route_graph set):
// bt_navigator navigate_to_pose.plugin = ackermann_nav2_bringup::NavigateToPoseWithErrorMsg.
#ifndef ACKERMANN_NAV2_BRINGUP__NAVIGATE_TO_POSE_WITH_ERROR_MSG_HPP_
#define ACKERMANN_NAV2_BRINGUP__NAVIGATE_TO_POSE_WITH_ERROR_MSG_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp/blackboard.h"
#include "nav2_bt_navigator/navigators/navigate_to_pose.hpp"

namespace ackermann_nav2_bringup
{

/// The blackboard's message for code (see the header comment); empty when there is none.
std::string errorMsgFromBlackboard(
  const BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names,
  uint16_t code);

/// Empties the "_msg" entries that belong to error_code_names (only entries that exist).
void clearErrorMsgs(BT::Blackboard & blackboard, const std::vector<std::string> & error_code_names);

class NavigateToPoseWithErrorMsg : public nav2_bt_navigator::NavigateToPoseNavigator
{
public:
  bool configure(
    rclcpp_lifecycle::LifecycleNode::WeakPtr node,
    std::shared_ptr<nav2_util::OdomSmoother> odom_smoother) override;

protected:
  void goalCompleted(
    typename ActionT::Result::SharedPtr result,
    const nav2_behavior_tree::BtStatus final_bt_status) override;

  std::vector<std::string> error_code_names_;
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__NAVIGATE_TO_POSE_WITH_ERROR_MSG_HPP_
