#include "frenet_pursuit_controller/frenet_pursuit_controller.hpp"
#include "frenet_pursuit_controller/lane_wait_progress_checker.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "rclcpp/qos.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// Humble has no controller_exceptions.hpp; its controllers throw PlannerException.
#if __has_include("nav2_core/controller_exceptions.hpp")
#include "nav2_core/controller_exceptions.hpp"
#define FPC_THROW_INVALID_PATH(msg) throw nav2_core::InvalidPath(msg)
#define FPC_THROW_TF_ERROR(msg) throw nav2_core::ControllerTFError(msg)
#define FPC_THROW_NO_VALID_CONTROL(msg) throw nav2_core::NoValidControl(msg)
#define FPC_THROW_TIMED_OUT(msg) throw nav2_core::ControllerTimedOut(msg)
#else
#include "nav2_core/exceptions.hpp"
#define FPC_THROW_INVALID_PATH(msg) throw nav2_core::PlannerException(msg)
#define FPC_THROW_TF_ERROR(msg) throw nav2_core::PlannerException(msg)
#define FPC_THROW_NO_VALID_CONTROL(msg) throw nav2_core::PlannerException(msg)
#define FPC_THROW_TIMED_OUT(msg) throw nav2_core::PlannerException(msg)
#endif

namespace frenet_pursuit_controller
{

namespace
{

template<typename T>
T declareAndGet(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
  const T & default_value)
{
  nav2_util::declare_parameter_if_not_declared(node, name, rclcpp::ParameterValue(default_value));
  T value = default_value;
  node->get_parameter(name, value);
  return value;
}

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return tf2::getYaw(q);
}

}  // namespace

void FrenetPursuitController::loadParameters(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
  const std::string p = plugin_name_ + ".";
  FrenetPursuitParams fp;

  // Speeds and limits.
  auto & sp = fp.planner.speed;
  sp.v_max = declareAndGet(node, p + "max_speed_mps", 0.5);
  sp.v_min = declareAndGet(node, p + "min_speed_mps", 0.30);
  sp.accel_max = declareAndGet(node, p + "max_accel_mps2", 0.5);
  sp.decel_max = declareAndGet(node, p + "max_decel_mps2", 0.5);
  sp.obstacle_decel_max = declareAndGet(node, p + "max_obstacle_decel_mps2", 0.0);
  sp.lateral_accel_max = declareAndGet(node, p + "max_lateral_accel_mps2", 1.0);
  sp.stop_approach_m = declareAndGet(node, p + "stop_approach_m", sp.stop_approach_m);
  const double r_min = declareAndGet(node, p + "min_turning_radius_m", 0.45);
  const double k_max = r_min > 1e-3 ? 1.0 / r_min : 1e3;
  fp.planner.max_curvature = k_max;
  fp.pursuit.max_curvature = k_max;

  // Frenet planner.
  fp.planner.horizon_min_s = declareAndGet(node, p + "horizon_min_s", 2.0);
  fp.planner.horizon_max_s = declareAndGet(node, p + "horizon_max_s", 8.0);
  fp.planner.horizon_step_s = declareAndGet(node, p + "horizon_step_s", 0.5);
  fp.planner.lateral_end_offsets_m =
    declareAndGet(node, p + "lateral_end_offsets_m", std::vector<double>{0.0});
  if (fp.planner.lateral_end_offsets_m.empty()) {
    fp.planner.lateral_end_offsets_m = {0.0};
  }
  fp.planner.weight_jerk = declareAndGet(node, p + "weight_jerk", fp.planner.weight_jerk);
  fp.planner.weight_time = declareAndGet(node, p + "weight_time", fp.planner.weight_time);
  fp.planner.weight_end_offset =
    declareAndGet(node, p + "weight_end_offset", fp.planner.weight_end_offset);
  fp.planner.min_lateral_length_m =
    declareAndGet(node, p + "min_lateral_length_m", fp.planner.min_lateral_length_m);
  fp.planner.lateral_length_speed_mps =
    declareAndGet(node, p + "lateral_length_speed_mps", fp.planner.lateral_length_speed_mps);
  fp.planner.collision_check_length_m =
    declareAndGet(node, p + "collision_check_length_m", fp.planner.collision_check_length_m);
  fp.planner.obstacle_stop_margin_m =
    declareAndGet(node, p + "obstacle_stop_margin_m", fp.planner.obstacle_stop_margin_m);
  fp.obstacle_restart_distance_m =
    declareAndGet(node, p + "obstacle_restart_distance_m", fp.obstacle_restart_distance_m);
  sp.max_length_m = std::max(2.0, sp.v_max * fp.planner.horizon_max_s + 1.0);
  collision_check_ = declareAndGet(node, p + "collision_check", true);

  // Hold and re-plan.
  fp.replan_every_n_cycles = declareAndGet(node, p + "replan_every_n_cycles", 5);
  fp.replan_max_lateral_error_m =
    declareAndGet(node, p + "replan_max_lateral_error_m", fp.replan_max_lateral_error_m);
  fp.replan_max_heading_error_rad =
    declareAndGet(node, p + "replan_max_heading_error_rad", fp.replan_max_heading_error_rad);
  fp.start_from_held_max_lateral_error_m = declareAndGet(node,
      p + "start_from_held_max_lateral_error_m", fp.start_from_held_max_lateral_error_m);
  fp.start_from_held_max_heading_error_rad = declareAndGet(node,
      p + "start_from_held_max_heading_error_rad", fp.start_from_held_max_heading_error_rad);
  fp.max_heading_error_rad =
    declareAndGet(node, p + "max_heading_error_rad", fp.max_heading_error_rad);
  fp.max_distance_from_path_m =
    declareAndGet(node, p + "max_distance_from_path_m", fp.max_distance_from_path_m);

  // Pure pursuit.
  fp.pursuit.lookahead_time_s = declareAndGet(node, p + "lookahead_time_s", fp.pursuit.lookahead_time_s);
  fp.pursuit.lookahead_min_m = declareAndGet(node, p + "lookahead_min_m", fp.pursuit.lookahead_min_m);
  fp.pursuit.lookahead_max_m = declareAndGet(node, p + "lookahead_max_m", fp.pursuit.lookahead_max_m);
  fp.pursuit.latency_s = declareAndGet(node, p + "latency_s", fp.pursuit.latency_s);
  fp.pursuit.speed_latency_s = declareAndGet(node, p + "speed_latency_s", fp.pursuit.speed_latency_s);
  fp.pursuit.speed_hold_periods =
    declareAndGet(node, p + "speed_hold_periods", fp.pursuit.speed_hold_periods);
  fp.pursuit.stop_run_on_s = declareAndGet(node, p + "stop_run_on_s", fp.pursuit.stop_run_on_s);

  // Steering law: pure pursuit (default) or feed-forward plus feedback (feedforward_feedback.hpp).
  const std::string law = declareAndGet(node, p + "steering_law", std::string("pure_pursuit"));
  if (law == "pure_pursuit") {
    fp.steering_law = SteeringLaw::kPurePursuit;
  } else if (law == "feedforward_feedback") {
    fp.steering_law = SteeringLaw::kFeedforwardFeedback;
  } else {
    throw std::runtime_error("FrenetPursuitController: " + p + "steering_law must be "
            "'pure_pursuit' or 'feedforward_feedback', not '" + law + "'");
  }
  FeedforwardFeedbackParams & ff = fp.fffb;
  ff.lead_s = declareAndGet(node, p + "ff_lead_s", ff.lead_s);
  ff.lead_periods = declareAndGet(node, p + "ff_lead_periods", ff.lead_periods);
  ff.window_s = declareAndGet(node, p + "ff_window_s", ff.window_s);
  ff.length_time_s = declareAndGet(node, p + "fb_length_time_s", ff.length_time_s);
  ff.length_min_m = declareAndGet(node, p + "fb_length_min_m", ff.length_min_m);
  ff.length_max_m = declareAndGet(node, p + "fb_length_max_m", ff.length_max_m);
  ff.damping = declareAndGet(node, p + "fb_damping", ff.damping);
  ff.max_approach_rad = declareAndGet(node, p + "fb_max_approach_rad", ff.max_approach_rad);
  const std::string yaw_speed = declareAndGet(node, p + "yaw_rate_speed", std::string("command"));
  if (yaw_speed == "command") {
    fp.yaw_rate_speed = YawRateSpeed::kCommand;
  } else if (yaw_speed == "predicted") {
    fp.yaw_rate_speed = YawRateSpeed::kPredicted;
  } else {
    throw std::runtime_error("FrenetPursuitController: " + p + "yaw_rate_speed must be "
            "'command' or 'predicted', not '" + yaw_speed + "'");
  }

  // Angular command: yaw rate, or a steering command for a drive that maps the angular
  // command to a fixed steering angle per unit whatever the speed.
  const std::string angular = declareAndGet(node, p + "angular_output", std::string("yaw_rate"));
  if (angular == "yaw_rate") {
    fp.angular_output = AngularOutput::kYawRate;
  } else if (angular == "steering") {
    fp.angular_output = AngularOutput::kSteering;
  } else {
    throw std::runtime_error("FrenetPursuitController: " + p + "angular_output must be "
            "'yaw_rate' or 'steering', not '" + angular + "'");
  }
  fp.wheel_base_m = declareAndGet(node, p + "wheel_base_m", fp.wheel_base_m);
  fp.steering_per_angular_command =
    declareAndGet(node, p + "steering_per_angular_command", fp.steering_per_angular_command);
  if (fp.angular_output == AngularOutput::kSteering &&
    (fp.steering_per_angular_command <= 0.0 || fp.wheel_base_m <= 0.0))
  {
    throw std::runtime_error("FrenetPursuitController: angular_output 'steering' needs "
            "wheel_base_m > 0 and steering_per_angular_command > 0");
  }

  // Reference line.
  fp.reference.simplify_tolerance_m =
    declareAndGet(node, p + "path_simplify_tolerance_m", fp.reference.simplify_tolerance_m);
  fp.reference.max_knot_spacing_m =
    declareAndGet(node, p + "path_knot_spacing_m", fp.reference.max_knot_spacing_m);

  // Passing a blocked lane through the oncoming lane. Lane geometry, oncoming side and the
  // zones where it is not allowed come from the course (the launch file reads them from the
  // lane map); the body outline is the rover's.
  LaneBorrowParams & lb = fp.borrow;
  lb.enabled = declareAndGet(node, p + "lane_borrow", false);
  lb.lateral_sample_step_m =
    declareAndGet(node, p + "lateral_sample_step_m", lb.lateral_sample_step_m);
  lb.lane_width_m = declareAndGet(node, p + "lane_width_m", lb.lane_width_m);
  lb.line_width_m = declareAndGet(node, p + "line_width_m", lb.line_width_m);
  lb.line_margin_m = declareAndGet(node, p + "line_margin_m", lb.line_margin_m);
  const std::string oncoming =
    declareAndGet(node, p + "oncoming_lane_side", std::string("left"));
  if (oncoming != "left" && oncoming != "right") {
    throw std::runtime_error("FrenetPursuitController: " + p + "oncoming_lane_side must be "
            "'left' or 'right', not '" + oncoming + "'");
  }
  lb.oncoming_left = oncoming == "left";
  lb.outline_front_m = declareAndGet(node, p + "outline_front_m", lb.outline_front_m);
  lb.outline_rear_m = declareAndGet(node, p + "outline_rear_m", lb.outline_rear_m);
  lb.outline_half_width_m =
    declareAndGet(node, p + "outline_half_width_m", lb.outline_half_width_m);
  lb.no_borrow_before_path_end_m =
    declareAndGet(node, p + "no_borrow_before_path_end_m", lb.no_borrow_before_path_end_m);
  lb.borrow_zone_margin_m =
    declareAndGet(node, p + "borrow_zone_margin_m", lb.borrow_zone_margin_m);
  lb.confirm_s = declareAndGet(node, p + "borrow_confirm_s", lb.confirm_s);
  lb.confirm_station_tolerance_m = declareAndGet(node,
      p + "borrow_confirm_station_tolerance_m", lb.confirm_station_tolerance_m);
  lb.max_speed_mps = declareAndGet(node, p + "borrow_max_speed_mps", lb.max_speed_mps);
  lb.pass_clearance_m = declareAndGet(node, p + "pass_clearance_m", lb.pass_clearance_m);
  if (lb.pass_clearance_m < 0.0) {
    throw std::runtime_error("FrenetPursuitController: " + p + "pass_clearance_m must not be "
            "negative");
  }
  lb.move_out_curvature_share = declareAndGet(node, p + "borrow_move_out_curvature_share",
      lb.move_out_curvature_share);
  if (!(lb.move_out_curvature_share > 0.0 && lb.move_out_curvature_share <= 1.0)) {
    throw std::runtime_error("FrenetPursuitController: " + p + "borrow_move_out_curvature_share "
            "must be in (0, 1]");
  }
  // The view rule (D17): a pass leaves the own lane only once this scan has seen the space it
  // moves into (a memory of seen space, checked on the cells under the costmap footprint's area);
  // until then it stops at the commit point. On by default with lane borrowing (/scan, the depth
  // camera's scan); empty: no rule (design D17).
  view_scan_topic_ = declareAndGet(node, p + "borrow_view_scan_topic", std::string("/scan"));
  view_max_range_m_ = declareAndGet(node, p + "borrow_view_max_range_m", 2.5);
  // At least the wait limit (D19): the space beside the obstacle seen on the approach must still
  // count as seen when a wait of up to borrow_wait_limit_s ends in a pass (warned at configure).
  view_memory_s_ = declareAndGet(node, p + "borrow_view_memory_s", 150.0);
  lb.view_beyond_contact_m = declareAndGet(node, p + "borrow_view_beyond_contact_m",
      lb.view_beyond_contact_m);
  lb.view_stop_margin_m = declareAndGet(node, p + "borrow_view_stop_margin_m",
      lb.view_stop_margin_m);
  if (!(view_max_range_m_ > 0.0) || !(view_memory_s_ > 0.0) || !(lb.view_beyond_contact_m >= 0.0) ||
    !(lb.view_stop_margin_m >= 0.0))
  {
    throw std::runtime_error("FrenetPursuitController: " + p + "borrow_view_max_range_m and "
            "borrow_view_memory_s must be positive, borrow_view_beyond_contact_m and "
            "borrow_view_stop_margin_m not negative");
  }
  // Waiting where a pass can still start (D18): with the own lane blocked and no pass possible
  // now, the stop is this far before the blockage (0: off, the stop of version 1).
  lb.wait_gap_m = declareAndGet(node, p + "borrow_wait_gap_m", lb.wait_gap_m);
  if (!(lb.wait_gap_m >= 0.0)) {
    throw std::runtime_error("FrenetPursuitController: " + p + "borrow_wait_gap_m must not be "
            "negative");
  }
  // The wait holds (D19): a wait counts as progress for Nav2 for up to borrow_wait_limit_s (0:
  // never, and FollowLane does not end it), and what is known about a blockage outlives the path
  // for borrow_block_memory_s.
  lb.wait_limit_s = declareAndGet(node, p + "borrow_wait_limit_s", lb.wait_limit_s);
  lb.block_memory_s = declareAndGet(node, p + "borrow_block_memory_s", lb.block_memory_s);
  if (!(lb.wait_limit_s >= 0.0) || !(lb.block_memory_s >= 0.0)) {
    throw std::runtime_error("FrenetPursuitController: " + p + "borrow_wait_limit_s and "
            "borrow_block_memory_s must not be negative");
  }
  if (lb.enabled && !view_scan_topic_.empty() && lb.wait_gap_m > 0.0 && lb.wait_limit_s > 0.0 &&
    view_memory_s_ < lb.wait_limit_s)
  {
    RCLCPP_WARN(logger_, "%s: %sborrow_view_memory_s (%.0f s) is shorter than "
      "borrow_wait_limit_s (%.0f s): after a wait longer than the memory the space beside the "
      "obstacle seen on the approach counts as unseen again, and a pass that then starts may stop "
      "at the lane edge for good; set the memory to at least the wait limit (default 150 s for "
      "120 s)", plugin_name_.c_str(), p.c_str(), view_memory_s_, lb.wait_limit_s);
  }
  const std::string zones = declareAndGet(node, p + "no_borrow_zones", std::string(""));
  zones_frame_ = declareAndGet(node, p + "no_borrow_zones_frame", std::string(""));
  const std::string zones_error = parsePolygons(zones, &lb.no_borrow_zones);
  zones_usable_ = zones_error.empty() && !zones_frame_.empty();
  if (!zones_error.empty()) {
    lb.no_borrow_zones.clear();
    if (lb.enabled) {
      RCLCPP_ERROR(logger_, "%s: %sno_borrow_zones cannot be read (%s): no passing through "
        "the oncoming lane", plugin_name_.c_str(), p.c_str(), zones_error.c_str());
    }
  }

  // The control period starts as the controller server's nominal one and is then measured from
  // the calls (control_period.hpp).
  double frequency = 10.0;
  if (node->has_parameter("controller_frequency")) {
    node->get_parameter("controller_frequency", frequency);
  }
  fp.control_period_s = frequency > 0.0 ? 1.0 / frequency : 0.1;
  period_estimator_ = ControlPeriodEstimator(fp.control_period_s);

  params_ = fp;
}

void FrenetPursuitController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("FrenetPursuitController: unable to lock the node");
  }
  node_ = parent;
  plugin_name_ = name;
  board_key_ = laneWaitBoardKey(*node);
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  loadParameters(node);
  // A wait point (D18) that moves on by a cell of the obstacle's picture is followed: 0.8 cell
  // (the refined contact station scatters by a few millimetres).
  {
    const double res = costmap_ros_->getCostmap()->getResolution();
    if (res > 0.0) {
      params_.borrow.wait_follow_m = 0.8 * res;
    }
  }
  core_.setParams(params_);
  core_.reset();
  collision_checker_.setCostmap(costmap_ros_->getCostmap());
  param_cb_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & ps) {return onParameters(ps);});

  const std::string trajectory_topic =
    declareAndGet(node, plugin_name_ + ".trajectory_topic", std::string("optimal_trajectory"));
  const std::string lookahead_topic =
    declareAndGet(node, plugin_name_ + ".lookahead_topic", plugin_name_ + "/lookahead_point");
  trajectory_pub_ = node->create_publisher<nav_msgs::msg::Path>(trajectory_topic, 1);
  lookahead_pub_ = node->create_publisher<visualization_msgs::msg::Marker>(lookahead_topic, 1);

  const auto & sp = params_.planner.speed;
  char angular[96];
  if (params_.angular_output == AngularOutput::kSteering) {
    std::snprintf(angular, sizeof(angular), "steering (%.3f rad per unit, wheel base %.3f m)",
      params_.steering_per_angular_command, params_.wheel_base_m);
  } else {
    std::snprintf(angular, sizeof(angular), "yaw rate");
  }
  RCLCPP_INFO(logger_,
    "%s: Frenet planner + pure pursuit, %.1f Hz, speed %.2f..%.2f m/s, horizon %.1f..%.1f s, "
    "re-plan every %d cycles, look-ahead %.2f s in [%.2f, %.2f] m, latency %.3f s "
    "(speed %.3f s), min turning radius %.2f m, angular output %s", plugin_name_.c_str(),
    1.0 / params_.control_period_s,
    sp.v_min, sp.v_max, params_.planner.horizon_min_s, params_.planner.horizon_max_s,
    params_.replan_every_n_cycles, params_.pursuit.lookahead_time_s,
    params_.pursuit.lookahead_min_m, params_.pursuit.lookahead_max_m, params_.pursuit.latency_s,
    params_.pursuit.speed_latency_s < 0.0 ? params_.pursuit.latency_s :
    params_.pursuit.speed_latency_s,
    1.0 / params_.planner.max_curvature, angular);
  if (params_.steering_law == SteeringLaw::kFeedforwardFeedback) {
    const FeedforwardFeedbackParams & ff = params_.fffb;
    RCLCPP_INFO(logger_,
      "%s: steering law feedforward_feedback (instead of pure pursuit's look-ahead): feed-forward "
      "lead %.3f s + %.2f periods, window %.3f s; feedback length %.2f s in [%.2f, %.2f] m, "
      "damping %.2f, "
      "approach at most %.2f rad", plugin_name_.c_str(), ff.lead_s, ff.lead_periods, ff.window_s,
      ff.length_time_s, ff.length_min_m, ff.length_max_m, ff.damping, ff.max_approach_rad);
  }
  if (params_.yaw_rate_speed == YawRateSpeed::kPredicted) {
    RCLCPP_INFO(logger_, "%s: yaw rate made for the predicted speed, not the speed command",
      plugin_name_.c_str());
  }

  const LaneBorrowParams & lb = params_.borrow;
  if (lb.enabled) {
    const std::string problem = laneGeometryProblem(lb);
    if (!problem.empty()) {
      RCLCPP_WARN(logger_, "%s: lane_borrow is on but %s: the planner keeps to its end offsets "
        "on the lane centre, as with lane_borrow off", plugin_name_.c_str(), problem.c_str());
    } else if (!zones_usable_) {
      RCLCPP_WARN(logger_, "%s: lane_borrow is on but the no-borrow zones are %s: no passing "
        "through the oncoming lane; end offsets inside the own lane only", plugin_name_.c_str(),
        zones_frame_.empty() ? "not given (no_borrow_zones_frame is empty)" : "unreadable");
    } else {
      char view[320];
      if (view_scan_topic_.empty()) {
        std::snprintf(view, sizeof(view), "no view rule (borrow_view_scan_topic is empty): "
          "space the costmap has no mark in counts as free");
      } else {
        std::snprintf(view, sizeof(view), "leaving the lane only once the scan '%s' has seen the "
          "oncoming lane beside the obstacle (up to %.2f m from the sensor, seen within the last "
          "%.1f s, up to %.2f m beyond the first contact), else waiting at the lane edge (%.2f m "
          "before it)", view_scan_topic_.c_str(), view_max_range_m_, view_memory_s_,
          lb.view_beyond_contact_m, lb.view_stop_margin_m);
      }
      char wait[320];
      if (lb.wait_gap_m > 0.0) {
        char limit[96];
        if (lb.wait_limit_s > 0.0) {
          std::snprintf(limit, sizeof(limit), "for at most %.0f s (counted as progress)",
            lb.wait_limit_s);
        } else {
          std::snprintf(limit, sizeof(limit), "until Nav2's progress check ends it");
        }
        std::snprintf(wait, sizeof(wait), "with the lane blocked and no pass possible now, waiting "
          "%.2f m before the obstacle (where a pass can still start) %s, a known blockage kept "
          "over new paths for %.0f s", lb.wait_gap_m, limit, lb.block_memory_s);
      } else {
        std::snprintf(wait, sizeof(wait), "with the lane blocked and no pass possible now, stopping "
          "before the obstacle (borrow_wait_gap_m 0)");
      }
      RCLCPP_INFO(logger_, "%s: passes a blocked lane through the oncoming lane (on the %s) "
        "after %.2f s blocked at the same station (+-%.2f m), at %.2f m/s at most, moving out "
        "within %.0f %% of the curvature limit, %s, keeping "
        "%.3f m beyond the footprint where it can: lane %.3f m, lines %.3f m, end offsets every "
        "%.3f m, body %.3f m inside the lines; not in %zu zones (frame '%s', +%.2f m) nor on the "
        "last %.2f m of a path; a pass blocked before the body left the lane is given up; %s",
        plugin_name_.c_str(),
        lb.oncoming_left ? "left" : "right", lb.confirm_s, lb.confirm_station_tolerance_m,
        lb.max_speed_mps, 100.0 * lb.move_out_curvature_share, view, lb.pass_clearance_m,
        lb.lane_width_m, lb.line_width_m,
        lb.lateral_sample_step_m, lb.line_margin_m, lb.no_borrow_zones.size(),
        zones_frame_.c_str(), lb.borrow_zone_margin_m, lb.no_borrow_before_path_end_m, wait);
    }
  }

  // One collision shape (design D6): the costmap's footprint is the body outline the corridor
  // uses, grown by the costmap's footprint_padding. A footprint that is not that outline (another
  // rover's file, or the circle) is driven as given, with a warning once.
  if (costmap_ros_->getUseRadius()) {
    RCLCPP_WARN(logger_, "%s: the costmap's footprint is a circle (robot_radius), not the body "
      "outline (%.3f / %.3f / %.3f m): collision checks and the corridor use different shapes",
      plugin_name_.c_str(), lb.outline_front_m, lb.outline_rear_m, lb.outline_half_width_m);
  } else {
    double xmax = -1e9, xmin = 1e9, ymax = -1e9, ymin = 1e9;
    for (const auto & q : costmap_ros_->getUnpaddedRobotFootprint()) {
      xmax = std::max(xmax, q.x);
      xmin = std::min(xmin, q.x);
      ymax = std::max(ymax, q.y);
      ymin = std::min(ymin, q.y);
    }
    const double tol = 1e-3;
    if (std::fabs(xmax - lb.outline_front_m) > tol || std::fabs(-xmin - lb.outline_rear_m) > tol ||
      std::fabs(ymax - lb.outline_half_width_m) > tol ||
      std::fabs(-ymin - lb.outline_half_width_m) > tol)
    {
      RCLCPP_WARN(logger_, "%s: the costmap's footprint (front %.3f, rear %.3f, left %.3f, right "
        "%.3f m before its padding) is not the body outline the corridor uses (%.3f / %.3f / %.3f "
        "m)", plugin_name_.c_str(), xmax, -xmin, ymax, -ymin, lb.outline_front_m,
        lb.outline_rear_m, lb.outline_half_width_m);
    }
  }

  // The seen space for the view rule, in the local costmap's frame and cell size, as wide as the
  // costmap (all memory allocated here); the scans' subscription only with lane borrowing.
  scan_sub_.reset();
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan_queue_.clear();
  }
  const auto * cm = costmap_ros_->getCostmap();
  const int cells = static_cast<int>(std::max(cm->getSizeInCellsX(), cm->getSizeInCellsY()));
  seen_.configure(cm->getResolution() > 0.0 ? cm->getResolution() : 0.05,
    cells > 0 ? cells : 160);
  mark_us_last_ = 0.0;
  mark_us_max_ = 0.0;
  if (lb.enabled && !view_scan_topic_.empty()) {
    scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(view_scan_topic_,
        rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(scan_mutex_);
          scan_queue_.push_back({std::move(msg), 0});
          // A bounded queue (the control loop drains it every cycle).
          while (scan_queue_.size() > 64) {
            scan_queue_.pop_front();
          }
        });
  }
}

void FrenetPursuitController::markQueuedScans()
{
  std::deque<QueuedScan> todo;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    todo.swap(scan_queue_);
  }
  if (todo.empty()) {
    return;
  }
  const std::string frame = costmap_ros_->getGlobalFrameID();
  const std::string base = costmap_ros_->getBaseFrameID();
  std::deque<QueuedScan> retry;
  for (auto & q : todo) {
    const auto & m = *q.msg;
    try {
      // The sensor and the rover where they were when the scan was taken.
      const auto stamp = tf2_ros::fromMsg(m.header.stamp);
      const auto sensor = tf_->lookupTransform(frame, m.header.frame_id, stamp);
      const auto rover = tf_->lookupTransform(frame, base, stamp);
      const auto t0 = std::chrono::steady_clock::now();
      ScanRays rays;
      rays.angle_min = m.angle_min;
      rays.angle_increment = m.angle_increment;
      rays.range_min = m.range_min;
      rays.range_max = m.range_max > 0.0f ? m.range_max : std::numeric_limits<double>::infinity();
      rays.ranges = m.ranges;
      const double t = rclcpp::Time(m.header.stamp, clock_->get_clock_type()).seconds();
      seen_.markScan(rays, sensor.transform.translation.x, sensor.transform.translation.y,
        yawOf(sensor.transform.rotation), view_max_range_m_, t);
      placeFootprint(rover.transform.translation.x, rover.transform.translation.y,
        yawOf(rover.transform.rotation));
      seen_.markPolygon(view_polygon_, t);
      mark_us_last_ = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - t0).count();
      mark_us_max_ = std::max(mark_us_max_, mark_us_last_);
    } catch (const tf2::TransformException &) {
      // TF may not have reached the scan's stamp yet: tried again in the next cycles, then
      // dropped (a scan without a transform marks nothing).
      if (++q.tries < 3) {
        retry.push_back(q);
      }
    }
  }
  if (!retry.empty()) {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan_queue_.insert(scan_queue_.begin(), retry.begin(), retry.end());
  }
}

ViewFn FrenetPursuitController::viewCheck(double t_now)
{
  if (!params_.borrow.enabled || view_scan_topic_.empty()) {
    return ViewFn();
  }
  return [this, t_now](double x, double y, double yaw) {
           const double wx = tf_x_ + tf_cos_ * x - tf_sin_ * y;
           const double wy = tf_y_ + tf_sin_ * x + tf_cos_ * y;
           placeFootprint(wx, wy, yaw + tf_yaw_);
           return seen_.polygonSeen(view_polygon_, t_now, view_memory_s_);
         };
}

void FrenetPursuitController::placeFootprint(double x, double y, double yaw)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  view_polygon_.resize(view_footprint_.size());
  for (std::size_t i = 0; i < view_footprint_.size(); ++i) {
    const Point2 & q = view_footprint_[i];
    view_polygon_[i] = {x + c * q.x - s * q.y, y + s * q.x + c * q.y};
  }
}

const std::vector<std::string> & FrenetPursuitController::runtimeParameters()
{
  static const std::vector<std::string> names = {
    "lookahead_time_s", "lookahead_min_m", "lookahead_max_m", "latency_s", "speed_latency_s",
    "speed_hold_periods", "stop_run_on_s", "max_accel_mps2",
    "max_decel_mps2", "max_obstacle_decel_mps2", "max_lateral_accel_mps2", "stop_approach_m",
    "ff_lead_s", "ff_lead_periods", "ff_window_s", "fb_length_time_s", "fb_length_min_m",
    "fb_length_max_m",
    "fb_damping", "fb_max_approach_rad"};
  return names;
}

rcl_interfaces::msg::SetParametersResult FrenetPursuitController::onParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const std::string prefix = plugin_name_ + ".";
  std::lock_guard<std::mutex> lock(mutex_);
  FrenetPursuitParams p = params_;
  PurePursuitParams & pp = p.pursuit;
  SpeedProfileParams & sp = p.planner.speed;
  bool changed = false;
  for (const auto & param : parameters) {
    const std::string & full = param.get_name();
    if (full.rfind(prefix, 0) != 0) {
      continue;
    }
    const std::string name = full.substr(prefix.size());
    if (name == "steering_law") {
      // The law can change between cycles (the two laws keep no state of their own): the
      // simulator's comparison alternates them in one session.
      if (param.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        result.successful = false;
        result.reason = full + " must be a string: 'pure_pursuit' or 'feedforward_feedback'";
        return result;
      }
      const std::string law = param.as_string();
      if (law == "pure_pursuit") {
        p.steering_law = SteeringLaw::kPurePursuit;
      } else if (law == "feedforward_feedback") {
        p.steering_law = SteeringLaw::kFeedforwardFeedback;
      } else {
        result.successful = false;
        result.reason = full + " must be 'pure_pursuit' or 'feedforward_feedback', not '" + law +
          "'";
        return result;
      }
      changed = true;
      RCLCPP_INFO(logger_, "%s: steering_law set to %s at run time (from the next cycle)",
        plugin_name_.c_str(), law.c_str());
      continue;
    }
    const auto & names = runtimeParameters();
    if (std::find(names.begin(), names.end(), name) == names.end()) {
      continue;
    }
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      result.successful = false;
      result.reason = full + " must be a double";
      return result;
    }
    const double v = param.as_double();
    double * target =
      name == "lookahead_time_s" ? &pp.lookahead_time_s :
      name == "lookahead_min_m" ? &pp.lookahead_min_m :
      name == "lookahead_max_m" ? &pp.lookahead_max_m :
      name == "latency_s" ? &pp.latency_s :
      name == "speed_latency_s" ? &pp.speed_latency_s :
      name == "speed_hold_periods" ? &pp.speed_hold_periods :
      name == "stop_run_on_s" ? &pp.stop_run_on_s :
      name == "max_accel_mps2" ? &sp.accel_max :
      name == "max_decel_mps2" ? &sp.decel_max :
      name == "max_obstacle_decel_mps2" ? &sp.obstacle_decel_max :
      name == "max_lateral_accel_mps2" ? &sp.lateral_accel_max :
      name == "stop_approach_m" ? &sp.stop_approach_m :
      name == "ff_lead_s" ? &p.fffb.lead_s :
      name == "ff_lead_periods" ? &p.fffb.lead_periods :
      name == "ff_window_s" ? &p.fffb.window_s :
      name == "fb_length_time_s" ? &p.fffb.length_time_s :
      name == "fb_length_min_m" ? &p.fffb.length_min_m :
      name == "fb_length_max_m" ? &p.fffb.length_max_m :
      name == "fb_damping" ? &p.fffb.damping : &p.fffb.max_approach_rad;
    *target = v;
    changed = true;
    RCLCPP_INFO(logger_, "%s: %s set to %.4f at run time", plugin_name_.c_str(), name.c_str(), v);
  }
  if (changed) {
    params_ = p;
    core_.setParams(params_);
    // params_ holds the nominal control period (1 / controller_frequency, from configure); the
    // core runs on the measured one, which the estimator gives back only when its estimate
    // changes: put it back now (fffb_sim 2026-12-12: at a capped real-time factor the estimate
    // stays constant and a run-time set left the core on 0.5 s instead of 0.1 s of sim time).
    core_.setControlPeriod(period_estimator_.period());
  }
  return result;
}

void FrenetPursuitController::cleanup()
{
  param_cb_.reset();
  clearLaneWaitReport(board_key_);
  trajectory_pub_.reset();
  lookahead_pub_.reset();
  scan_sub_.reset();
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan_queue_.clear();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  core_.reset();
  core_.forgetKnownBlock();
  known_frame_.clear();
}

void FrenetPursuitController::activate()
{
  trajectory_pub_->on_activate();
  lookahead_pub_->on_activate();
}

void FrenetPursuitController::deactivate()
{
  clearLaneWaitReport(board_key_);
  trajectory_pub_->on_deactivate();
  lookahead_pub_->on_deactivate();
}

void FrenetPursuitController::reset()
{
  // The controller server resets its controllers after every goal (succeeded or failed). The
  // known blockage (D19) stays: its place is in the path frame, and the next path over it takes it
  // over (setPlan drops it when the frame changes).
  std::lock_guard<std::mutex> lock(mutex_);
  clearLaneWaitReport(board_key_);
  core_.reset();
  path_frame_.clear();
}

void FrenetPursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (path.poses.size() < 2) {
    FPC_THROW_INVALID_PATH("FrenetPursuitController: the path has fewer than two poses");
  }
  const std::string frame = path.header.frame_id.empty() ?
    costmap_ros_->getGlobalFrameID() : path.header.frame_id;
  if (frame != path_frame_) {
    core_.reset();
  }
  if (frame != known_frame_) {
    // The known blockage's place is in the frame of the paths it was found on.
    core_.forgetKnownBlock();
    known_frame_ = frame;
  }
  std::vector<Point2> points;
  points.reserve(path.poses.size());
  for (const auto & ps : path.poses) {
    points.push_back({ps.pose.position.x, ps.pose.position.y});
  }
  // The zones are polygons in their own frame: on a path in another frame the oncoming lane
  // is not used at all.
  const bool borrow_on_path = zones_usable_ && frame == zones_frame_;
  if (params_.borrow.enabled && zones_usable_ && !borrow_on_path &&
    frame != mismatch_reported_frame_)
  {
    RCLCPP_WARN(logger_, "%s: the path is in frame '%s' and the no-borrow zones in '%s': this "
      "path is driven without passing through the oncoming lane", plugin_name_.c_str(),
      frame.c_str(), zones_frame_.c_str());
    mismatch_reported_frame_ = frame;
  }
  const std::string err = core_.setPath(points, borrow_on_path);
  if (!err.empty()) {
    FPC_THROW_INVALID_PATH("FrenetPursuitController: " + err);
  }
  path_frame_ = frame;
}

void FrenetPursuitController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (speed_limit <= 0.0) {
    core_.setSpeedLimit(0.0);  // nav2_costmap_2d::NO_SPEED_LIMIT
  } else if (percentage) {
    core_.setSpeedLimit(params_.planner.speed.v_max * speed_limit / 100.0);
  } else {
    core_.setSpeedLimit(speed_limit);
  }
}

bool FrenetPursuitController::touches(
  double x, double y, double yaw, const std::vector<geometry_msgs::msg::Point> & fp)
{
  const double wx = tf_x_ + tf_cos_ * x - tf_sin_ * y;
  const double wy = tf_y_ + tf_sin_ * x + tf_cos_ * y;
  auto * costmap = costmap_ros_->getCostmap();
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap->worldToMap(wx, wy, mx, my)) {
    return false;  // outside the local costmap: nothing known there
  }
  const double cost = collision_checker_.footprintCostAtPose(wx, wy, yaw + tf_yaw_, fp);
  if (cost == static_cast<double>(nav2_costmap_2d::NO_INFORMATION)) {
    return false;  // unknown space is not an obstacle
  }
  return cost >= static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
}

geometry_msgs::msg::TwistStamped FrenetPursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!core_.hasPath()) {
    FPC_THROW_INVALID_PATH("FrenetPursuitController: no path");
  }

  // The control period as the vehicle sees it: the time between calls on the node clock. The
  // controller server paces its loop on wall time, so in a simulation slower than real time a
  // cycle is shorter in sim time than 1 / frequency (control_period.hpp).
  const double t_call = clock_->now().seconds();
  if (period_estimator_.update(t_call)) {
    core_.setControlPeriod(period_estimator_.period());
  }

  // The rover's pose in the path frame (latest transform).
  geometry_msgs::msg::PoseStamped in_path;
  try {
    const auto t = tf_->lookupTransform(path_frame_, pose.header.frame_id, tf2::TimePointZero);
    tf2::doTransform(pose, in_path, t);
  } catch (const tf2::TransformException & ex) {
    FPC_THROW_TF_ERROR(std::string("FrenetPursuitController: no transform from ") +
      pose.header.frame_id + " to " + path_frame_ + ": " + ex.what());
  }
  const Pose2 p{in_path.pose.position.x, in_path.pose.position.y, yawOf(in_path.pose.orientation)};

  // Collision checks and the view rule's seen space: path frame -> costmap frame.
  CollisionFn collides_fn;
  CollisionFn in_band_fn;
  std::unique_ptr<std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>> costmap_lock;
  const bool view_rule = params_.borrow.enabled && !view_scan_topic_.empty();
  if (collision_check_ || view_rule) {
    try {
      const auto t = tf_->lookupTransform(costmap_ros_->getGlobalFrameID(), path_frame_,
          tf2::TimePointZero);
      tf_x_ = t.transform.translation.x;
      tf_y_ = t.transform.translation.y;
      tf_yaw_ = yawOf(t.transform.rotation);
      tf_cos_ = std::cos(tf_yaw_);
      tf_sin_ = std::sin(tf_yaw_);
    } catch (const tf2::TransformException & ex) {
      FPC_THROW_TF_ERROR(std::string("FrenetPursuitController: no transform from ") +
        path_frame_ + " to " + costmap_ros_->getGlobalFrameID() + ": " + ex.what());
    }
  }
  if (collision_check_) {
    collision_checker_.setCostmap(costmap_ros_->getCostmap());
    footprint_ = costmap_ros_->getRobotFootprint();
    costmap_lock = std::make_unique<std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>>(
      *(costmap_ros_->getCostmap()->getMutex()));
    collides_fn = [this](double x, double y, double yaw) {
        return touches(x, y, yaw, footprint_);
      };
    const double clearance = params_.borrow.pass_clearance_m;
    if (params_.borrow.enabled && clearance > 0.0) {
      // The band: a circular footprint grown in radius, a polygon padded as the costmap pads.
      band_footprint_ = footprint_;
      if (costmap_ros_->getUseRadius()) {
        for (auto & q : band_footprint_) {
          const double r = std::hypot(q.x, q.y);
          if (r > 1e-9) {
            q.x *= (r + clearance) / r;
            q.y *= (r + clearance) / r;
          }
        }
      } else {
        nav2_costmap_2d::padFootprint(band_footprint_, clearance);
      }
      in_band_fn = [this](double x, double y, double yaw) {
          return touches(x, y, yaw, band_footprint_);
        };
    }
  }

  // The view rule: the scans since the last cycle into the seen space, then its check. The
  // borrow confirmation and the seen space's memory count on the node clock (sim time in a
  // simulation).
  if (view_rule) {
    // The costmap's footprint (padded; for a circle footprint its polygon) around base_link: the
    // cells under its area at a pose are the ones the view check asks for, and where the rover
    // stood when a scan was taken they count as seen (its own place is free).
    view_footprint_.clear();
    for (const auto & q : costmap_ros_->getRobotFootprint()) {
      view_footprint_.push_back({q.x, q.y});
    }
    markQueuedScans();
  }
  const ViewFn in_view_fn = viewCheck(t_call);
  const StepResult r = core_.step(p, velocity.linear.x, velocity.angular.z, collides_fn, t_call,
      in_band_fn, in_view_fn);
  costmap_lock.reset();
  // D19 (B): a wait at the wait point or at the lane edge counts as progress for Nav2's progress
  // check (LaneWaitProgressChecker reads this report) up to borrow_wait_limit_s.
  reportLaneWait(board_key_, LaneWaitReport{t_call, r.wait_counts_as_progress, r.waiting_s});

  switch (r.status) {
    case StepStatus::kOk:
      break;
    case StepStatus::kNoPath:
      FPC_THROW_INVALID_PATH("FrenetPursuitController: no path");
    case StepStatus::kOffPath:
      FPC_THROW_NO_VALID_CONTROL("FrenetPursuitController: the rover is " +
        std::to_string(std::fabs(r.lateral_error)) + " m from the path (more than " +
        std::to_string(params_.max_distance_from_path_m) + " m)");
    case StepStatus::kNeedsReversing:
      FPC_THROW_NO_VALID_CONTROL("FrenetPursuitController: the rover heads " +
        std::to_string(r.heading_error) + " rad off the path; following it would need "
        "reversing, and this controller drives forward only");
  }

  const rclcpp::Time now = clock_->now();
  publishTrajectory(r, now);
  if (r.replan != ReplanReason::kNone) {
    char corridor[384] = "";
    if (!std::isnan(r.corridor_min)) {
      char band[64] = "";
      if (r.plan_stats.band_counted) {
        std::snprintf(band, sizeof(band), ", none keeps the clearance: %d poses inside it",
          r.plan_stats.band_poses);
      }
      char way_back[128] = "";
      if (r.plan_stats.way_back_band_refusals > 0 || r.plan_stats.move_out_band_refusals > 0) {
        std::snprintf(way_back, sizeof(way_back), ", %d ways back and %d moves out refused inside "
          "the clearance", r.plan_stats.way_back_band_refusals,
          r.plan_stats.move_out_band_refusals);
      }
      char view[160] = "";
      if (r.wait_point) {
        std::snprintf(view, sizeof(view), ", no pass possible now: wait point %.2f m", r.s_wait);
      } else if (r.approach_capped) {
        std::snprintf(view, sizeof(view), ", block not confirmed yet: approach capped at the wait "
          "point %.2f m", r.s_wait);
      } else if (r.view_pending) {
        std::snprintf(view, sizeof(view), ", oncoming lane not seen yet: stop at the lane edge "
          "%.2f m", r.s_commit);
      }
      std::snprintf(corridor, sizeof(corridor), ", corridor at the rover %+.3f..%+.3f m, %d "
        "evaluated%s%s%s%s", r.corridor_min, r.corridor_max, r.plan_stats.evaluated,
        r.plan_stats.own_offsets_only ? ", none valid: lane centre plan" : "", band, way_back,
        view);
    }
    RCLCPP_DEBUG(logger_, "%s: re-planned (%s, from %s, period %.3f s): d_end %+.2f m, T %.1f s, "
      "S %.2f m, cost %.3f, %d/%d feasible, %d collision checks%s, %.0f us", plugin_name_.c_str(),
      toString(r.replan), r.start_from_held ? "held" : "measured",
      core_.params().control_period_s, r.d_end, core_.trajectory().T, core_.trajectory().S,
      core_.trajectory().cost, r.plan_stats.feasible, r.plan_stats.candidates,
      r.plan_stats.collision_checks, corridor, r.plan_time_us);
  }
  if (r.own_lane_blocked && !r.borrow_confirmed) {
    RCLCPP_DEBUG(logger_, "%s: own lane blocked at %.2f m along the path for %.2f s",
      plugin_name_.c_str(), r.plan_stats.first_contact_s, r.blocked_for_s);
  }
  if (r.borrow_started) {
    char pending[160] = "";
    if (r.view_pending) {
      std::snprintf(pending, sizeof(pending), "; the oncoming lane beside the obstacle has not "
        "been seen yet: moving out up to the lane edge only, at %.2f m", r.s_commit);
    }
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 2000, "%s: lane blocked, passing through the oncoming "
      "lane: end offset %+.2f m from the lane centre, at %.2f m along the path%s",
      plugin_name_.c_str(), r.d_end, r.s, pending);
  }
  if (r.stopped_for_view) {
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 2000, "%s: lane blocked, waiting at the lane edge: the "
      "oncoming lane beside the obstacle has not been seen yet (seen space: one scan marked in "
      "%.0f us, at most %.0f us)", plugin_name_.c_str(), mark_us_last_, mark_us_max_);
  }
  if (r.view_cleared) {
    RCLCPP_INFO(logger_, "%s: the oncoming lane beside the obstacle has been seen: passing, at "
      "%.2f m along the path", plugin_name_.c_str(), r.s);
  }
  if (r.wait_taken) {
    RCLCPP_INFO(logger_, "%s: lane blocked, no pass possible now: waiting %.2f m before it (at "
      "%.2f m along the path, the obstacle at %.2f m)", plugin_name_.c_str(),
      params_.borrow.wait_gap_m, r.s_wait, r.wait_contact_s);
  }
  if (r.wait_ended) {
    RCLCPP_INFO(logger_, "%s: the wait before the obstacle ends: %s, at %.2f m along the path",
      plugin_name_.c_str(), r.wait_ended_by_pass ? "a pass is possible, passing" :
      "the lane is free or no longer waited for", r.s);
  }
  if (r.pass_given_up) {
    RCLCPP_INFO(logger_, "%s: pass given up: the pass trajectory is blocked %s at %.2f m along "
      "the path (%.2f m ahead), stopping in the own lane", plugin_name_.c_str(),
      r.pass_blocked_on_road ? "by the lane corridor's edge" : "by an obstacle",
      r.pass_blocked_s, r.pass_blocked_s - r.s);
  }
  if (r.known_block_applied) {
    RCLCPP_INFO(logger_, "%s: a new path over the blockage known from before (last found %.1f s "
      "ago, at %.2f m along this path, blocked there for %.1f s%s): it is not driven past",
      plugin_name_.c_str(), r.known_block_age_s, r.known_block_s, r.blocked_total_s,
      r.wait_point ? ", waiting before it" : "");
  } else if (r.known_block_dropped) {
    RCLCPP_INFO(logger_, "%s: the blockage known from before is dropped (last found %.1f s ago; "
      "not on this path, or older than %.0f s): the plans find it again", plugin_name_.c_str(),
      r.known_block_age_s, params_.borrow.block_memory_s);
  }
  if (r.wait_counts_as_progress && r.waiting_s >= next_wait_note_s_) {
    RCLCPP_INFO(logger_, "%s: lane blocked, %s for %.0f s (counted as progress for at most %.0f s)",
      plugin_name_.c_str(), core_.trajectory().view_stop ? "waiting at the lane edge" :
      "waiting before the obstacle", r.waiting_s, params_.borrow.wait_limit_s);
    next_wait_note_s_ = r.waiting_s + 30.0;
  } else if (!r.waiting_held) {
    next_wait_note_s_ = 10.0;
  }
  if (r.wait_limit_reached) {
    const Trajectory & held = core_.trajectory();
    char why[512];
    if (held.view_stop) {
      std::snprintf(why, sizeof(why), "FollowLane: the lane is blocked and the rover has waited "
        "%.0f s at the lane edge (borrow_wait_limit_s %.0f s) for the oncoming lane beside the "
        "obstacle to be seen; the goal ends here, the rover stands at %.2f m along the path",
        r.waiting_s, params_.borrow.wait_limit_s, r.s);
    } else {
      std::snprintf(why, sizeof(why), "FollowLane: the lane has been blocked for %.0f s: the rover "
        "has waited %.0f s (borrow_wait_limit_s %.0f s) before the obstacle, %.2f m between its "
        "footprint and it, with no pass through the oncoming lane possible and its own lane not "
        "free; the goal ends here, the rover stands at %.2f m along the path",
        std::isnan(r.blocked_total_s) ? r.waiting_s : r.blocked_total_s, r.waiting_s,
        params_.borrow.wait_limit_s,
        std::max(0.0, (std::isnan(r.wait_contact_s) ? held.s_collision : r.wait_contact_s) - r.s),
        r.s);
    }
    // The controller server logs the message (ERROR) and ends the goal with it.
    FPC_THROW_TIMED_OUT(why);
  }
  if (r.back_in_lane) {
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 2000, "%s: back in the own lane at %.2f m along the "
      "path", plugin_name_.c_str(), r.s);
  }
  if (r.stopping_for_obstacle && core_.trajectory().road_stop) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "%s: the trajectory would leave the lane "
      "corridor, stopping before its edge", plugin_name_.c_str());
  } else if (r.stopping_for_obstacle) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "%s: obstacle on the trajectory, stopping before it",
      plugin_name_.c_str());
  }

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = costmap_ros_->getBaseFrameID();
  cmd.header.stamp = now;
  cmd.twist.linear.x = r.v;
  cmd.twist.angular.z = r.angular;
  return cmd;
}

void FrenetPursuitController::publishTrajectory(const StepResult & r, const rclcpp::Time & stamp)
{
  if (trajectory_pub_ && trajectory_pub_->is_activated()) {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = path_frame_;
    msg.header.stamp = stamp;
    for (const Pose2 & q : core_.trajectoryPoses(r.s, 0.05, 1.0, 100)) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = q.x;
      ps.pose.position.y = q.y;
      ps.pose.orientation.z = std::sin(0.5 * q.yaw);
      ps.pose.orientation.w = std::cos(0.5 * q.yaw);
      msg.poses.push_back(ps);
    }
    trajectory_pub_->publish(msg);
  }
  if (lookahead_pub_ && lookahead_pub_->is_activated()) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = path_frame_;
    m.header.stamp = stamp;
    m.ns = plugin_name_ + "/lookahead";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = r.pursuit.target.x;
    m.pose.position.y = r.pursuit.target.y;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 0.06;
    m.color.r = 0.1f;
    m.color.g = 0.9f;
    m.color.b = 0.2f;
    m.color.a = 1.0f;
    m.lifetime = rclcpp::Duration::from_seconds(0.5);
    lookahead_pub_->publish(m);
  }
}

}  // namespace frenet_pursuit_controller

PLUGINLIB_EXPORT_CLASS(frenet_pursuit_controller::FrenetPursuitController, nav2_core::Controller)
