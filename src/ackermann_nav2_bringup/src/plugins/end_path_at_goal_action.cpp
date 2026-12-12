#include "ackermann_nav2_bringup/plugins/end_path_at_goal_action.hpp"

#include <cmath>
#include <string>
#include <vector>

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace ackermann_nav2_bringup
{

namespace
{

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

}  // namespace

EndPathAtGoal::EndPathAtGoal(const std::string & name, const BT::NodeConfiguration & conf)
: BT::SyncActionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  tf_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  std::string topic;
  getInput("topic_name", topic);
  if (!topic.empty()) {
    pub_ = node_->create_publisher<nav_msgs::msg::Path>(
      topic, rclcpp::QoS(1).reliable().transient_local());
  }
}

BT::NodeStatus EndPathAtGoal::tick()
{
  nav_msgs::msg::Path in;
  if (!getInput("input_path", in)) {
    RCLCPP_ERROR(node_->get_logger(), "EndPathAtGoal: no input_path");
    return BT::NodeStatus::FAILURE;
  }
  auto finish = [this](const nav_msgs::msg::Path & path) {
      setOutput("output_path", path);
      if (pub_) {
        pub_->publish(path);
      }
      return BT::NodeStatus::SUCCESS;
    };

  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("goal", goal)) {
    RCLCPP_WARN(node_->get_logger(), "EndPathAtGoal: no goal; the path ends where the route ends");
    return finish(in);
  }
  // The goal in the path's frame, with the latest transform (the course placement changes slowly).
  geometry_msgs::msg::PoseStamped g = goal;
  if (!in.header.frame_id.empty() && goal.header.frame_id != in.header.frame_id) {
    double tolerance = 0.5;
    getInput("transform_tolerance", tolerance);
    try {
      const auto t = tf_->lookupTransform(in.header.frame_id, goal.header.frame_id,
          tf2::TimePointZero, tf2::durationFromSec(tolerance));
      tf2::doTransform(goal, g, t);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(node_->get_logger(), "EndPathAtGoal: goal not transformed from '%s' to '%s' (%s); "
        "the path ends where the route ends", goal.header.frame_id.c_str(), in.header.frame_id.c_str(),
        e.what());
      return finish(in);
    }
  }

  EndAtGoalParams params;
  getInput("tail_m", params.tail_m);
  getInput("max_extension_m", params.max_extension_m);
  getInput("max_goal_offset_m", params.max_goal_offset_m);
  std::vector<PathPose> poses;
  poses.reserve(in.poses.size());
  for (const auto & p : in.poses) {
    poses.push_back({p.pose.position.x, p.pose.position.y, tf2::getYaw(p.pose.orientation)});
  }
  const EndAtGoalResult r = endPathAtGoal(poses, g.pose.position.x, g.pose.position.y, params);
  if (!r.applied()) {
    RCLCPP_WARN(node_->get_logger(), "EndPathAtGoal: %s (goal (%.3f, %.3f) in %s, %.3f m from the "
      "path); the path ends where the route ends", toString(r.outcome), g.pose.position.x,
      g.pose.position.y, in.header.frame_id.c_str(), r.goal_offset_m);
    return finish(in);
  }

  nav_msgs::msg::Path out;
  out.header = in.header;
  out.poses.reserve(r.path.size());
  for (std::size_t j = 0; j < r.path.size(); ++j) {
    const PathPose & q = r.path[j];
    if (j < in.poses.size() && q.x == poses[j].x && q.y == poses[j].y) {
      out.poses.push_back(in.poses[j]);   // a pose of the route, kept
      if (std::fabs(std::remainder(q.yaw - poses[j].yaw, 2.0 * M_PI)) > 1e-6) {
        out.poses.back().pose.orientation = yawToQuaternion(q.yaw);
      }
      continue;
    }
    geometry_msgs::msg::PoseStamped ps;
    ps.header = in.header;
    ps.pose.position.x = q.x;
    ps.pose.position.y = q.y;
    ps.pose.orientation = yawToQuaternion(q.yaw);
    out.poses.push_back(ps);
  }
  const auto & old_end = in.poses.back().pose.position;
  const auto & new_end = out.poses.back().pose.position;
  RCLCPP_INFO(node_->get_logger(), "EndPathAtGoal: %s by %.3f m: route end (%.3f, %.3f) -> path end "
    "(%.3f, %.3f) in %s, goal %.3f m from it", toString(r.outcome), std::fabs(r.length_change_m),
    old_end.x, old_end.y, new_end.x, new_end.y, in.header.frame_id.c_str(), r.goal_offset_m);
  return finish(out);
}

}  // namespace ackermann_nav2_bringup
