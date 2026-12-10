// The lane goal behaviour tree nodes, one plugin library for bt_navigator's plugin_lib_names
// (ackermann_lane_goal_bt_nodes): CoursePositionConfirmed, HoldGoalInFrame and EndPathAtGoal.
#include "behaviortree_cpp/bt_factory.h"

#include "ackermann_nav2_bringup/plugins/course_position_confirmed_condition.hpp"
#include "ackermann_nav2_bringup/plugins/end_path_at_goal_action.hpp"
#include "ackermann_nav2_bringup/plugins/hold_goal_in_frame_action.hpp"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<ackermann_nav2_bringup::CoursePositionConfirmed>("CoursePositionConfirmed");
  factory.registerNodeType<ackermann_nav2_bringup::EndPathAtGoal>("EndPathAtGoal");
  factory.registerNodeType<ackermann_nav2_bringup::HoldGoalInFrame>("HoldGoalInFrame");
}
