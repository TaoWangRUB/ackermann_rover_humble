#include "ackermann_nav2_bringup/plugins/hold_goal_in_frame_action.hpp"

#include <string>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer_interface.h"

namespace ackermann_nav2_bringup
{

namespace
{

bool samePose(const geometry_msgs::msg::PoseStamped & a, const geometry_msgs::msg::PoseStamped & b)
{
  const auto & p = a.pose.position;
  const auto & q = b.pose.position;
  const auto & r = a.pose.orientation;
  const auto & s = b.pose.orientation;
  return a.header.frame_id == b.header.frame_id && a.header.stamp == b.header.stamp &&
         p.x == q.x && p.y == q.y && p.z == q.z && r.x == s.x && r.y == s.y && r.z == s.z &&
         r.w == s.w;
}

}  // namespace

HoldGoalInFrame::HoldGoalInFrame(const std::string & name, const BT::NodeConfiguration & conf)
: BT::SyncActionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  tf_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
}

BT::NodeStatus HoldGoalInFrame::tick()
{
  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("input_goal", goal)) {
    // A tree without a goal for this node is wired wrongly; nothing downstream could route.
    RCLCPP_ERROR(node_->get_logger(), "HoldGoalInFrame: no input_goal");
    return BT::NodeStatus::FAILURE;
  }
  std::string frame;
  if (!getInput("frame", frame) || frame.empty()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000,
      "HoldGoalInFrame: no frame given; the goal goes on as it came in");
    setOutput("output_goal", goal);
    return BT::NodeStatus::SUCCESS;
  }

  // The same goal as last time, already converted into this frame: the held pose.
  if (converted_from_ && held_frame_ == frame && samePose(goal, *converted_from_)) {
    setOutput("output_goal", held_);
    return BT::NodeStatus::SUCCESS;
  }

  geometry_msgs::msg::PoseStamped out;
  if (goal.header.frame_id == frame) {
    out = goal;
  } else {
    // At the goal's own stamp (where it was given); the latest transform if that time is no
    // longer, or not yet, in the buffer.
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_->lookupTransform(frame, goal.header.frame_id, tf2_ros::fromMsg(goal.header.stamp));
    } catch (const tf2::TransformException &) {
      try {
        t = tf_->lookupTransform(frame, goal.header.frame_id, tf2::TimePointZero);
        RCLCPP_WARN(node_->get_logger(), "HoldGoalInFrame: no transform from '%s' to '%s' at the "
          "goal's stamp %.3f; converted with the latest one (%.3f)", goal.header.frame_id.c_str(),
          frame.c_str(), rclcpp::Time(goal.header.stamp).seconds(),
          rclcpp::Time(t.header.stamp).seconds());
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
          "HoldGoalInFrame: no transform from '%s' to '%s' (%s); the goal goes on as it came in "
          "and is converted at a later tick", goal.header.frame_id.c_str(), frame.c_str(),
          e.what());
        setOutput("output_goal", goal);
        return BT::NodeStatus::SUCCESS;
      }
    }
    tf2::doTransform(goal, out, t);
  }
  out.header.frame_id = frame;
  out.header.stamp = builtin_interfaces::msg::Time();
  converted_from_ = goal;
  held_ = out;
  held_frame_ = frame;
  RCLCPP_INFO(node_->get_logger(), "HoldGoalInFrame: goal (%.3f, %.3f) in %s held as (%.3f, %.3f) "
    "in %s", goal.pose.position.x, goal.pose.position.y, goal.header.frame_id.c_str(),
    out.pose.position.x, out.pose.position.y, frame.c_str());
  setOutput("output_goal", held_);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace ackermann_nav2_bringup
