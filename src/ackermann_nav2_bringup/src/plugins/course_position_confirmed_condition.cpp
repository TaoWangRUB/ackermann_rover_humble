#include "ackermann_nav2_bringup/plugins/course_position_confirmed_condition.hpp"

#include <string>

#include "nav2_behavior_tree/bt_utils.hpp"

namespace ackermann_nav2_bringup
{

namespace
{

bool sameGoal(const geometry_msgs::msg::PoseStamped & a, const geometry_msgs::msg::PoseStamped & b)
{
  return a.header.stamp == b.header.stamp && a.header.frame_id == b.header.frame_id &&
         a.pose.position.x == b.pose.position.x && a.pose.position.y == b.pose.position.y &&
         a.pose.orientation.z == b.pose.orientation.z && a.pose.orientation.w == b.pose.orientation.w;
}

}  // namespace

CoursePositionConfirmed::CoursePositionConfirmed(
  const std::string & name, const BT::NodeConfiguration & conf)
: BT::ConditionNode(name, conf),
  topic_("/course_localizer/status")
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  getInput("status_topic", topic_);
  callback_group_ = node_->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  // As course_localizer publishes it: reliable, transient local, depth 1.
  sub_ = node_->create_subscription<std_msgs::msg::String>(
    topic_, rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::String::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
      onStatus(msg, info);
    }, options);
  started_ = std::chrono::system_clock::now();
}

void CoursePositionConfirmed::onStatus(
  std_msgs::msg::String::ConstSharedPtr msg, const rclcpp::MessageInfo & info)
{
  // Source timestamp (the publisher's wall clock, nanoseconds since the epoch); the time of
  // arrival only if the middleware gives none.
  const int64_t ns = info.get_rmw_message_info().source_timestamp;
  const auto t = ns > 0 ?
    std::chrono::system_clock::time_point(
    std::chrono::duration_cast<std::chrono::system_clock::duration>(std::chrono::nanoseconds(ns))) :
    std::chrono::system_clock::now();
  std::lock_guard<std::mutex> lock(mutex_);
  status_ = parseCourseStatus(msg->data);
  status_time_ = t;
  have_status_ = true;
}

BT::NodeStatus CoursePositionConfirmed::tick()
{
  // All that waits, not only what the first wait sees: the first spin after the subscription was
  // added can return after the executor took in its new entities, before the status queued for it.
  callback_group_executor_.spin_all(std::chrono::milliseconds(10));

  double max_age_s = 3.0;
  getInput("max_age_s", max_age_s);
  const auto now = std::chrono::system_clock::now();
  CoursePositionDecision d;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double age = std::chrono::duration<double>(now - status_time_).count();
    const double waited = std::chrono::duration<double>(now - started_).count();
    d = decideCoursePosition(have_status_, status_, age, max_age_s, waited, topic_);
  }
  if (d.confirmed) {
    last_was_failure_ = false;
    setOutput("error_code_id", static_cast<uint16_t>(0));   // as Nav2's nodes do on success
    setOutput("error_msg", std::string());
    return BT::NodeStatus::SUCCESS;
  }

  geometry_msgs::msg::PoseStamped goal;
  getInputOrBlackboard("goal", goal);
  if (!last_was_failure_ || d.error_code != last_code_ || !sameGoal(goal, last_goal_)) {
    RCLCPP_WARN(node_->get_logger(), "CoursePositionConfirmed: lane goal refused or stopped (error "
      "code %u): %s", static_cast<unsigned>(d.error_code), d.reason.c_str());
  }
  last_was_failure_ = true;
  last_code_ = d.error_code;
  last_goal_ = goal;
  setOutput("error_code_id", d.error_code);
  setOutput("error_msg", d.reason);
  return BT::NodeStatus::FAILURE;
}

}  // namespace ackermann_nav2_bringup
