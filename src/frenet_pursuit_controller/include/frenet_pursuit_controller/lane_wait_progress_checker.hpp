// Waiting counts as progress, up to a limit (design D19, rule B).
//
// Nav2's controller server asks its progress checker every cycle, before the controller, whether
// the rover has made progress (SimpleProgressChecker: moved required_movement_radius within
// movement_time_allowance); when not, the goal fails with "Failed to make progress" (FOLLOW_PATH
// error 105). A rover that waits before a blocked lane (D18) or at the lane edge for the view
// (D17) stands still on purpose, and Nav2's check ended such a wait after about 10 s (simulator,
// 2026-12-11, run bct1).
//
// LaneWaitProgressChecker is Nav2's SimpleProgressChecker (same parameters, same rule) with one
// addition: while the lane controller of the same controller server reports that its wait counts
// as progress, the check passes and its baseline (pose and time) moves along, so Nav2's count
// starts afresh when the wait ends. The lane controller (FollowLane) reports every cycle on a
// process-wide board keyed by the controller server node's full name: both plugins are loaded by
// that node into one process, so no topic is needed and the report of the previous cycle is the
// one the check reads. A report older than max_report_age_s (node clock) does not count (another
// controller drives, or FollowLane stopped reporting). The limit itself is FollowLane's
// (borrow_wait_limit_s): beyond it FollowLane stops reporting the wait as progress and ends the
// goal with the reason.
//
// Only the lane trees use it (progress_checker_id lane_progress_checker, set by
// nav2_bringup.launch.py with the FollowLane overlay); the free-space trees keep Nav2's own
// progress_checker unchanged.
#ifndef FRENET_PURSUIT_CONTROLLER__LANE_WAIT_PROGRESS_CHECKER_HPP_
#define FRENET_PURSUIT_CONTROLLER__LANE_WAIT_PROGRESS_CHECKER_HPP_

#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_controller/plugins/simple_progress_checker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace frenet_pursuit_controller
{

/// What the lane controller reports every cycle.
struct LaneWaitReport
{
  double stamp_s{0.0};                ///< node clock (s) of the cycle
  bool counts_as_progress{false};     ///< standing held at a wait point or the lane edge, within the limit
  double waited_s{0.0};               ///< how long it has stood there so far
};

/// The board's key for a node: its full name.
std::string laneWaitBoardKey(const rclcpp_lifecycle::LifecycleNode & node);
/// Writes, clears and reads the report of a node (thread-safe).
void reportLaneWait(const std::string & key, const LaneWaitReport & report);
void clearLaneWaitReport(const std::string & key);
bool laneWaitReport(const std::string & key, LaneWaitReport * report);

class LaneWaitProgressChecker : public nav2_controller::SimpleProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;
  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;

  /// The lane controller's wait counted as progress in the last check (for tests).
  bool lastCheckWasWait() const {return last_was_wait_;}

private:
  std::string key_;
  double max_report_age_s_{1.0};
  bool last_was_wait_{false};
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__LANE_WAIT_PROGRESS_CHECKER_HPP_
