// The controller parameters as the plugin reads them from ackermann_nav2_bringup's parameter
// files, and the simulator's drive as measured at 0.30 m/s, for the closed-loop tests at the
// simulator's speed profile (test_sim_speed, test_lane_borrow). Needs NAV2_CONFIG_DIR and the
// plugin library.
#ifndef FRENET_PURSUIT_CONTROLLER__TEST__SIM_SPEED_PARAMS_HPP_
#define FRENET_PURSUIT_CONTROLLER__TEST__SIM_SPEED_PARAMS_HPP_

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "closed_loop.hpp"
#include "frenet_pursuit_controller/frenet_pursuit_controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/parameter_map.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace closed_loop
{

inline const std::string kConfigDir = NAV2_CONFIG_DIR;

// FollowLane.* and controller_frequency of /controller_server, later files overriding earlier.
inline std::vector<rclcpp::Parameter> controllerParameters(const std::vector<std::string> & files)
{
  std::map<std::string, rclcpp::Parameter> merged;
  for (const auto & f : files) {
    const auto map = rclcpp::parameter_map_from_yaml_file(kConfigDir + "/" + f);
    const auto it = map.find("/controller_server");
    if (it == map.end()) {
      continue;
    }
    for (const auto & p : it->second) {
      if (p.get_name().rfind("FollowLane.", 0) == 0 || p.get_name() == "controller_frequency") {
        merged[p.get_name()] = p;
      }
    }
  }
  std::vector<rclcpp::Parameter> out;
  for (const auto & kv : merged) {
    out.push_back(kv.second);
  }
  return out;
}

// The parameters the plugin reads from these files.
inline FrenetPursuitParams pluginParams(
  const std::vector<std::string> & files, const std::string & tag)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "controller_server_" + tag,
    rclcpp::NodeOptions().parameter_overrides(controllerParameters(files)));
  node->declare_parameter("controller_frequency", 10.0);
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("sim_speed_costmap_" + tag);
  costmap->set_parameter(rclcpp::Parameter("global_frame", "odom"));
  costmap->set_parameter(rclcpp::Parameter("robot_base_frame", "base_link"));
  costmap->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  // The footprint does not change the parameters read here (the stack's: nav2_params.yaml).
  costmap->set_parameter(rclcpp::Parameter("footprint",
    "[[0.237, 0.087], [0.237, -0.087], [-0.066, -0.087], [-0.066, 0.087]]"));
  costmap->set_parameter(rclcpp::Parameter("footprint_padding", 0.05));
  costmap->on_configure(rclcpp_lifecycle::State());
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  frenet_pursuit_controller::FrenetPursuitController plugin;
  plugin.configure(node, "FollowLane", tf, costmap);
  const FrenetPursuitParams p = plugin.params();
  plugin.cleanup();
  costmap->on_cleanup(rclcpp_lifecycle::State());
  return p;
}

inline const std::vector<std::string> kSimFiles = {
  "nav2_params.yaml", "nav2_params_follow_lane.yaml", "nav2_params_sim_speed.yaml"};
inline const std::vector<std::string> kRoverFiles = {
  "nav2_params.yaml", "nav2_params_follow_lane.yaml"};

// The simulator's drive since 2026-12-12 (add-sim-speed-rate-drive D8 / D9 / D10): PX4's Rover
// Speed Rate (the session's default drive mode) on the motor drive. It closes the yaw rate at its
// own speed (yaw_rate_closed); the speed follows the command after 0.05 s with a lag of 0.16 s
// (speed loop t90 0.37 s, ramps followed 0.15-0.18 s late, measured), after a zero command PX4
// brakes to standstill (RA_STOP_BRAKE 1: time constant 0.16-0.17 s from 0.30 and 1 m/s, 0.21-0.23 s
// from 2 m/s, measured 2026-12-12, px4brake; 0.485 s before, the motor braking alone); the
// steering follows after 0.05 s (smoother and monitor hop 0.03-0.04 s, PX4 0.01-0.02 s,
// measured) with a lag of 0.03 s (yaw-rate steps t90 0.03-0.10 s).
// Not modelled: PX4's feed-forward with the throttle's speed, which over-steers while braking
// (the reason the simulator brakes for curves at 1.5 m/s^2, D10). The controller sends a yaw rate
// (the launch file's angular_output for drive_mode speed_rate): use simController().
// Before 2026-12-12 this was RoverManual on the velocity-mode drive: a fixed steering angle per
// unit (0.38 left, 0.33 right), steering 0.08 + 0.14 s, speed 0.05 + 0.05 s.
inline VehicleModelParams simPlant()
{
  VehicleModelParams v;
  v.wheel_base_m = 0.174;
  v.max_steer_rad = 0.5236;
  v.yaw_rate_closed = true;
  v.steer_delay_s = 0.05;
  v.steer_lag_s = 0.03;
  v.speed_delay_s = 0.05;
  v.speed_lag_s = 0.16;
  v.speed_lag_at_zero_s = 0.16;
  return v;
}

// The drive the lane-borrow tests were made on (before 2026-12-12): RoverManual on the earlier
// velocity-mode drive, measured at 1.0 and 1.5 m/s, real-time factor about 0.5: steering dead time
// 0.07-0.09 s, lag 0.14 s, 0.35-0.40 rad per unit left, 0.27-0.39 right; speed dead time 0.03-0.09
// s, lag 0.02-0.07 s. The lane controller sends a steering command (the files' angular_output).
inline VehicleModelParams roverManualSimPlant()
{
  VehicleModelParams v;
  v.wheel_base_m = 0.174;
  v.max_steer_rad = 0.40;
  v.steer_per_yaw_rate = 0.38;
  v.steer_per_yaw_rate_right = 0.33;
  v.steer_delay_s = 0.08;
  v.steer_lag_s = 0.14;
  v.speed_delay_s = 0.05;
  v.speed_lag_s = 0.05;
  return v;
}

// The simulator's RoverManual drive (before 2026-12-12) from /cmd_vel on (not from the
// controller's output), as measured on 2026-12-11 (step 12, lane_keep_lap at 2.0 m/s, real-time
// factors 0.12 and 0.20, 22 laps):
// /cmd_vel -> true curvature dead time 0-10 ms + lag 130-170 ms (fit, median about 145 ms),
// 2.35-2.41 1/m per unit to the left, i.e. 0.41 rad of steering per unit for small angles
// (2.38 x wheel base 0.174 m; the same fit on this model's own lap gives 2.28 1/m at 0.395 rad;
// the controller assumes 0.36); right turns too few for a gain (2.2-3.0 1/m, scattered): the
// left value is used. /cmd_vel -> steering joint dead time 0-20 ms + lag 20-50 ms. For the chain in
// front of it (odometry, smoother, chain, monitor) see delay_chain.hpp. Speed: not measured from
// /cmd_vel; the 0.05 s dead time measured from the controller's output less the chain's ~0.04 s
// (an estimate), lag 0.05 s.
inline VehicleModelParams simDriveFromCmdVel()
{
  VehicleModelParams v = roverManualSimPlant();
  v.steer_per_yaw_rate = 0.41;
  v.steer_per_yaw_rate_right = 0.41;
  v.steer_delay_s = 0.005;
  v.steer_lag_s = 0.145;
  v.speed_delay_s = 0.01;
  v.speed_lag_s = 0.05;
  return v;
}

// The controller as a simulator session runs it: the files' values with the yaw-rate output that
// nav2_bringup.launch.py sets for drive_mode speed_rate.
inline FrenetPursuitParams simController(FrenetPursuitParams p)
{
  p.angular_output = AngularOutput::kYawRate;
  return p;
}

}  // namespace closed_loop

#endif  // FRENET_PURSUIT_CONTROLLER__TEST__SIM_SPEED_PARAMS_HPP_
