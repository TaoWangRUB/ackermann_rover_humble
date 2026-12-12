// Nav2 controller plugin around FrenetPursuit (see frenet_pursuit.hpp).
//
// Plans in the path's frame (a lane route arrives in `course`): each cycle the
// rover's pose is looked up in that frame from TF, so a correction of the
// course position shows as a tracking error and nothing else. Only the
// collision checks use the costmap frame. Publishes the held trajectory as
// nav_msgs/Path (default topic `optimal_trajectory`, where the Control
// Center's ego view reads the controller's trajectory) and the look-ahead
// point as a visualization marker.
//
// With lane_borrow the planner may pass a blocked lane through the oncoming
// lane (see lane_corridor.hpp). The lane geometry and the junction zones where
// that is not allowed come as parameters from the launch file, the zones as
// polygons in the course frame; a path in another frame is driven without
// leaving its lane. With the view rule (D17; borrow_view_scan_topic, e.g. /scan; empty, the
// default: no rule) a pass leaves the own lane only once the space it moves into has been seen: the plugin
// keeps a memory of the space the scans have seen (seen_space.hpp, in the local costmap's frame
// and cell size): every scan of the topic is queued by the subscription and marked in the next
// control cycle with the sensor's pose from TF at the scan's stamp (a scan without a transform
// marks nothing), together with the costmap footprint at the rover's pose at that stamp. The
// core asks whether every cell under the costmap footprint's area (the padded polygon at the
// pose's heading) was seen within borrow_view_memory_s; while it is not, the move out stops at
// the commit point.
//
// The wait holds (D19): while the rover stands at a wait point (D18) or at the lane edge for the
// view (D17), every cycle reports to the lane wait board (lane_wait_progress_checker.hpp) that the
// wait counts as progress, up to borrow_wait_limit_s (default 120 s); the lane trees' progress
// checker (LaneWaitProgressChecker) reads it, so Nav2 does not end the goal for want of progress
// meanwhile. Beyond the limit the cycle throws nav2_core::ControllerTimedOut with the reason in
// plain words (FOLLOW_PATH error 107, which the lane trees do not retry): the goal ends with the
// rover standing. What is known about a blockage outlives the path and the controller server's
// reset() after a goal (frenet_pursuit.hpp), for borrow_block_memory_s; a path in another frame
// drops it.
#ifndef FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_CONTROLLER_HPP_
#define FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_CONTROLLER_HPP_

#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "frenet_pursuit_controller/control_period.hpp"
#include "frenet_pursuit_controller/frenet_pursuit.hpp"
#include "frenet_pursuit_controller/seen_space.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "visualization_msgs/msg/marker.hpp"

namespace frenet_pursuit_controller
{

class FrenetPursuitController : public nav2_core::Controller
{
public:
  FrenetPursuitController() = default;
  ~FrenetPursuitController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  /// Forgets path and trajectory. Overrides nav2_core::Controller::reset() on
  /// Iron and later; on Humble, which has no reset(), it is a plain method.
  void reset();

  /// The parameters as read in configure, with the run-time changes (for tests).
  const FrenetPursuitParams & params() const {return params_;}
  /// The control period the tracking uses: measured from the calls (control_period.hpp), the
  /// nominal 1 / controller_frequency until then (for tests).
  double controlPeriod() const {return core_.params().control_period_s;}

  /// The tracking and speed-profile parameters that can be changed at run time (ros2 param set,
  /// for tuning): pure pursuit (look-ahead, latencies, speed hold, stop_run_on_s) and the speed
  /// profile's limits (accelerations and decelerations, stop approach). A change takes
  /// effect at the next cycle (the speed profile at the next re-plan). Names without the plugin
  /// prefix.
  static const std::vector<std::string> & runtimeParameters();

private:
  void loadParameters(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);
  /// The node's parameter callback: runtimeParameters() of this plugin (doubles) are applied,
  /// and the string steering_law ("pure_pursuit" / "feedforward_feedback"; anything else is
  /// refused with the reason), from the next cycle on.
  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & parameters);
  void publishTrajectory(const StepResult & result, const rclcpp::Time & stamp);
  /// The footprint at (x, y, yaw) in the path frame touches a lethal cell of the costmap.
  bool touches(double x, double y, double yaw, const std::vector<geometry_msgs::msg::Point> & fp);
  /// Marks the scans queued since the last cycle in the seen space (D17).
  void markQueuedScans();
  /// The view footprint placed with base_link at (x, y, yaw) of the costmap frame, in view_polygon_.
  void placeFootprint(double x, double y, double yaw);
  /// The view check of this cycle (D17): empty without the rule; else whether the seen space covers
  /// the footprint at a pose (path frame, through this cycle's path -> costmap transform).
  ViewFn viewCheck(double t_now);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string plugin_name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("FrenetPursuitController")};
  rclcpp::Clock::SharedPtr clock_;

  FrenetPursuitParams params_;
  FrenetPursuit core_;
  std::mutex mutex_;
  // The control period measured from the calls on the node clock (sim time in a simulation; see
  // control_period.hpp for why).
  ControlPeriodEstimator period_estimator_;
  std::string path_frame_;
  bool collision_check_{true};
  // Frame of the no-borrow zones; a path in another frame is driven without borrowing.
  std::string zones_frame_;
  // The zones were given (a frame) and could be read.
  bool zones_usable_{false};
  // The last path frame a mismatch was reported for (one warning per frame).
  std::string mismatch_reported_frame_;
  // D19: the frame of the paths the known blockage was found on (a path in another frame drops
  // it); this controller's entry on the lane wait board (the node's full name); when the next
  // "waiting for ... s" line is due (seconds of the wait).
  std::string known_frame_;
  std::string board_key_;
  double next_wait_note_s_{10.0};

  // Collision check context of the current cycle: path frame -> costmap frame.
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> collision_checker_;
  double tf_cos_{1.0};
  double tf_sin_{0.0};
  double tf_x_{0.0};
  double tf_y_{0.0};
  double tf_yaw_{0.0};
  std::vector<geometry_msgs::msg::Point> footprint_;
  // The footprint grown by pass_clearance_m (lane borrowing only).
  std::vector<geometry_msgs::msg::Point> band_footprint_;

  // The view rule (D17): the scans queued by the subscription's callback, and the seen space they
  // are marked in (control thread only).
  struct QueuedScan
  {
    sensor_msgs::msg::LaserScan::ConstSharedPtr msg;
    int tries{0};
  };
  std::string view_scan_topic_;
  double view_max_range_m_{2.5};
  double view_memory_s_{150.0};
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::mutex scan_mutex_;
  std::deque<QueuedScan> scan_queue_;
  SeenSpace seen_;
  // The costmap's footprint (padded) around base_link, and the same placed at a pose in the
  // costmap frame (placeFootprint; scratch, control thread only): the view rule checks and marks
  // the cells under its area.
  std::vector<Point2> view_footprint_;
  std::vector<Point2> view_polygon_;
  // Wall time of marking one scan, the last one and the largest (microseconds, for the log).
  double mark_us_last_{0.0};
  double mark_us_max_{0.0};

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> trajectory_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::Marker>>
  lookahead_pub_;
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_CONTROLLER_HPP_
