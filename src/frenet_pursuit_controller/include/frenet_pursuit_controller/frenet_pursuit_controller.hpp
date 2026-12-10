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
// leaving its lane. With the view rule (D15, an option, off by default) a pass starts only into
// space the scan sees: the plugin keeps the newest message of borrow_view_scan_topic (default
// empty: no view rule; e.g. /scan to switch it on) and tells the
// planner whether the costmap footprint at a pose is in view of it (scan_view.hpp), with the
// pose taken into the scan's frame by the transform at the scan's stamp; no scan, a scan older
// than borrow_view_max_age_s or a failed transform: not in view.
#ifndef FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_CONTROLLER_HPP_
#define FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "frenet_pursuit_controller/control_period.hpp"
#include "frenet_pursuit_controller/frenet_pursuit.hpp"
#include "frenet_pursuit_controller/scan_view.hpp"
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

  /// The parameters as read in configure (for tests).
  const FrenetPursuitParams & params() const {return params_;}

private:
  void loadParameters(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);
  void publishTrajectory(const StepResult & result, const rclcpp::Time & stamp);
  /// The footprint at (x, y, yaw) in the path frame touches a lethal cell of the costmap.
  bool touches(double x, double y, double yaw, const std::vector<geometry_msgs::msg::Point> & fp);
  /// The view check of this cycle (D15): empty without the rule; "never in view" without a usable
  /// scan or transform.
  ViewFn viewCheck(const rclcpp::Time & now);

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

  // The view rule (D15): the newest scan, kept by the subscription's callback.
  std::string view_scan_topic_;
  double view_max_range_m_{2.5};
  double view_max_age_s_{0.5};
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  // This cycle's view context: the scan's rays, path frame -> scan frame, the footprint's
  // (circumscribed) radius.
  ScanRays view_rays_;
  double view_cos_{1.0};
  double view_sin_{0.0};
  double view_x_{0.0};
  double view_y_{0.0};
  double view_radius_{0.22};

  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> trajectory_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::Marker>>
  lookahead_pub_;
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_CONTROLLER_HPP_
