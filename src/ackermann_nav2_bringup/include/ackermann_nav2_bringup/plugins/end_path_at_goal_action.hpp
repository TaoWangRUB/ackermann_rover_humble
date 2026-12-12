// Behaviour tree node EndPathAtGoal: the lane route's path made to end at the goal's projection
// on the lane (geometry and rules in ackermann_nav2_bringup/end_path_at_goal.hpp). Synchronous;
// SUCCESS whenever it has a path: a path it cannot end at the goal (fewer than two poses, goal
// off the tail, no transform of the goal into the path's frame) goes out unchanged with a
// warning, as the route server made it.
//
// The goal comes in any frame and is transformed into the path's frame (latest transform) with
// the tree's TF buffer (blackboard "tf_buffer"). With topic_name set, every output path is also
// published there (the lane route relay shows it as /plan: the path the controller follows).
#ifndef ACKERMANN_NAV2_BRINGUP__PLUGINS__END_PATH_AT_GOAL_ACTION_HPP_
#define ACKERMANN_NAV2_BRINGUP__PLUGINS__END_PATH_AT_GOAL_ACTION_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include "ackermann_nav2_bringup/end_path_at_goal.hpp"

namespace ackermann_nav2_bringup
{

class EndPathAtGoal : public BT::SyncActionNode
{
public:
  EndPathAtGoal(const std::string & name, const BT::NodeConfiguration & conf);
  EndPathAtGoal() = delete;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("input_path", "The route's path"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "The goal (any frame)"),
      BT::OutputPort<nav_msgs::msg::Path>("output_path", "The path ending at the goal"),
      BT::InputPort<double>("tail_m", 0.6, "The goal is projected onto this last part of the path"),
      BT::InputPort<double>("max_extension_m", 0.3, "Longest straight extension beyond the end"),
      BT::InputPort<double>(
        "max_goal_offset_m", 0.5, "Goal farther than this from the tail: path left as it is"),
      BT::InputPort<double>("transform_tolerance", 0.5, "Wait for the goal's transform (s)"),
      BT::InputPort<std::string>(
        "topic_name", std::string(""), "Also publish the output path here (empty: no)"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__PLUGINS__END_PATH_AT_GOAL_ACTION_HPP_
