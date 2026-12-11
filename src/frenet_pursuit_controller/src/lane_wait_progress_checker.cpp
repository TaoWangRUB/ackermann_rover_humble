#include "frenet_pursuit_controller/lane_wait_progress_checker.hpp"

#include <map>
#include <mutex>
#include <string>

#include "nav2_util/node_utils.hpp"
#include "nav_2d_utils/conversions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace frenet_pursuit_controller
{

namespace
{

struct Board
{
  std::mutex mutex;
  std::map<std::string, LaneWaitReport> reports;
};

Board & board()
{
  static Board b;
  return b;
}

}  // namespace

std::string laneWaitBoardKey(const rclcpp_lifecycle::LifecycleNode & node)
{
  return node.get_fully_qualified_name();
}

void reportLaneWait(const std::string & key, const LaneWaitReport & report)
{
  Board & b = board();
  std::lock_guard<std::mutex> lock(b.mutex);
  b.reports[key] = report;
}

void clearLaneWaitReport(const std::string & key)
{
  Board & b = board();
  std::lock_guard<std::mutex> lock(b.mutex);
  b.reports.erase(key);
}

bool laneWaitReport(const std::string & key, LaneWaitReport * report)
{
  Board & b = board();
  std::lock_guard<std::mutex> lock(b.mutex);
  const auto it = b.reports.find(key);
  if (it == b.reports.end()) {
    return false;
  }
  *report = it->second;
  return true;
}

void LaneWaitProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & plugin_name)
{
  nav2_controller::SimpleProgressChecker::initialize(parent, plugin_name);
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("LaneWaitProgressChecker: unable to lock the node");
  }
  key_ = laneWaitBoardKey(*node);
  nav2_util::declare_parameter_if_not_declared(node, plugin_name + ".max_report_age_s",
    rclcpp::ParameterValue(1.0));
  node->get_parameter(plugin_name + ".max_report_age_s", max_report_age_s_);
  RCLCPP_INFO(node->get_logger(), "%s: Nav2's progress check (%.2f m within %.1f s), and a wait "
    "of the lane controller before a blocked lane counts as progress (up to its "
    "borrow_wait_limit_s)", plugin_name.c_str(), radius_, time_allowance_.seconds());
}

bool LaneWaitProgressChecker::check(geometry_msgs::msg::PoseStamped & current_pose)
{
  LaneWaitReport rep;
  last_was_wait_ = false;
  if (laneWaitReport(key_, &rep) && rep.counts_as_progress) {
    const double age = clock_->now().seconds() - rep.stamp_s;
    if (age >= -1e-3 && age <= max_report_age_s_) {
      // Waiting counts as progress: the baseline moves along, so Nav2's count starts afresh from
      // where and when the wait ends.
      resetBaselinePose(nav_2d_utils::poseToPose2D(current_pose.pose));
      last_was_wait_ = true;
      return true;
    }
  }
  return nav2_controller::SimpleProgressChecker::check(current_pose);
}

}  // namespace frenet_pursuit_controller

PLUGINLIB_EXPORT_CLASS(frenet_pursuit_controller::LaneWaitProgressChecker,
  nav2_core::ProgressChecker)
