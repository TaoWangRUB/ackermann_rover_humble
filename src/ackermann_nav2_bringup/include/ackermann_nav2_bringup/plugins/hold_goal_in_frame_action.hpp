// Behaviour tree node HoldGoalInFrame: the goal converted into one frame once per goal, and held.
//
// bt_navigator keeps the goal in its global frame (map), stamped with the moment it accepted the
// goal. A route request converts it at that stamp, and the TF buffers hold about 10 s: a retry
// later than that fails with a transform error. Converting with the latest transform instead
// would move a retried goal by every course correction since the goal was accepted. So the goal
// is converted into the frame once, at its own stamp (the latest transform if that time is not
// in the buffer), and every tick with the same goal gets that same pose, with a zero stamp, so
// that nobody downstream needs TF history.
//
// Synchronous, always SUCCESS once it has a goal: without a transform the goal goes out as it
// came in (the next node reports its own transform error) and is converted at a later tick.
// The TF buffer is the tree's (blackboard "tf_buffer").
#ifndef ACKERMANN_NAV2_BRINGUP__PLUGINS__HOLD_GOAL_IN_FRAME_ACTION_HPP_
#define ACKERMANN_NAV2_BRINGUP__PLUGINS__HOLD_GOAL_IN_FRAME_ACTION_HPP_

#include <memory>
#include <optional>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace ackermann_nav2_bringup
{

class HoldGoalInFrame : public BT::SyncActionNode
{
public:
  HoldGoalInFrame(const std::string & name, const BT::NodeConfiguration & conf);
  HoldGoalInFrame() = delete;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("input_goal", "The goal as bt_navigator keeps it"),
      BT::InputPort<std::string>("frame", "The frame to hold the goal in (the route's frame)"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>(
        "output_goal", "The goal in that frame with a zero stamp, the same while the goal is"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  // The last goal converted (as it came in) and the result: held while the same goal comes in.
  std::optional<geometry_msgs::msg::PoseStamped> converted_from_;
  geometry_msgs::msg::PoseStamped held_;
  std::string held_frame_;
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__PLUGINS__HOLD_GOAL_IN_FRAME_ACTION_HPP_
