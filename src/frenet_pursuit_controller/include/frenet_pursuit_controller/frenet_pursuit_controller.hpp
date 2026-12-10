// Nav2 controller plugin around FrenetPursuit (see frenet_pursuit.hpp).
//
// Plans in the path's frame (a lane route arrives in `course`): each cycle the
// rover's pose is looked up in that frame from TF, so a correction of the
// course position shows as a tracking error and nothing else. Only the
// collision checks use the costmap frame. Publishes the held trajectory as
// nav_msgs/Path (default topic `optimal_trajectory`, where the Control
// Center's ego view reads the controller's trajectory) and the look-ahead
// point as a visualization marker.
#ifndef FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_CONTROLLER_HPP_
#define FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "frenet_pursuit_controller/control_period.hpp"
#include "frenet_pursuit_controller/frenet_pursuit.hpp"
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
  bool collides(double x, double y, double yaw);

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

  // Collision check context of the current cycle: path frame -> costmap frame.
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> collision_checker_;
  double tf_cos_{1.0};
  double tf_sin_{0.0};
  double tf_x_{0.0};
  double tf_y_{0.0};
  double tf_yaw_{0.0};
  std::vector<geometry_msgs::msg::Point> footprint_;

  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> trajectory_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::Marker>>
  lookahead_pub_;
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_CONTROLLER_HPP_
