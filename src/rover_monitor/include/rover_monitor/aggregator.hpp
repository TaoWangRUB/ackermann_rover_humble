#pragma once

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <rover_monitor/msg/cam_status.hpp>
#include <rover_monitor/msg/px4_status.hpp>
#include <rover_monitor/msg/jetson_status.hpp>
#include <rover_monitor/msg/nav2_status.hpp>
#include <rover_monitor/msg/rover_health.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include "rover_monitor/nav2_reversing.hpp"
#include "rover_monitor/readiness.hpp"

#include <chrono>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace rover_monitor
{

class Aggregator : public rclcpp::Node
{
public:
  explicit Aggregator(const rclcpp::NodeOptions & options);

private:
  void on_cam(rover_monitor::msg::CamStatus::ConstSharedPtr msg);
  void on_px4(rover_monitor::msg::Px4Status::ConstSharedPtr msg);
  void on_jetson(rover_monitor::msg::JetsonStatus::ConstSharedPtr msg);
  void on_nav2(rover_monitor::msg::Nav2Status::ConstSharedPtr msg);
  void on_drive_mode_status(std_msgs::msg::String::ConstSharedPtr msg);
  void on_timer();

  // Age of the latest map -> odom transform in ms; nothing when there is no
  // transform. The age can be a little negative on a healthy rover (the
  // transform is stamped into the future), so the number cannot double as
  // the "no transform" sign.
  std::optional<float> compute_slam_tf_age_ms();
  std::vector<std::string> evaluate_alerts(
    const rover_monitor::msg::RoverHealth & health);
  std::string derive_overall_health(const std::vector<std::string> & alerts);

  // Readiness verdict (rover_monitor/readiness.hpp holds the rules): gather
  // the inputs from the merged health, the drive-mode status and the
  // supervisor's state file, and turn the result into the message.
  // `jetson_fresh`: health.jetson holds real computer data, not the stale
  // placeholder.
  rover_monitor::msg::Readiness evaluate_readiness(
    const rover_monitor::msg::RoverHealth & health,
    const std::optional<float> & slam_tf_age_ms,
    bool jetson_fresh);
  // Number and switch parameters that also accept the neighbouring YAML type
  // (15 for 15.0, "true" for true): a strict type would stop the whole health
  // monitor from starting over a typing detail in a settings file.
  double declare_number(const std::string & name, double default_value);
  bool declare_switch(const std::string & name, bool default_value);

  // Publisher
  rclcpp::Publisher<rover_monitor::msg::RoverHealth>::SharedPtr pub_;

  // Subscribers
  rclcpp::Subscription<rover_monitor::msg::CamStatus>::SharedPtr cam_sub_;
  rclcpp::Subscription<rover_monitor::msg::Px4Status>::SharedPtr px4_sub_;
  rclcpp::Subscription<rover_monitor::msg::JetsonStatus>::SharedPtr jetson_sub_;
  rclcpp::Subscription<rover_monitor::msg::Nav2Status>::SharedPtr nav2_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr drive_mode_sub_;
  // Nav2's velocity commands, for NAV2_REVERSING (one type per topic).
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr nav2_cmd_stamped_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav2_cmd_sub_;

  // Timer
  rclcpp::TimerBase::SharedPtr timer_;

  // Callback group
  rclcpp::CallbackGroup::SharedPtr cb_group_;

  // TF2 for map -> odom transform freshness
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Latest-value caches (cameras keyed by camera_id)
  std::map<std::string, rover_monitor::msg::CamStatus> cam_cache_;
  std::map<std::string, rclcpp::Time> cam_stamps_;
  std::optional<rover_monitor::msg::Px4Status> px4_cache_;
  std::optional<rover_monitor::msg::JetsonStatus> jetson_cache_;
  std::optional<rover_monitor::msg::Nav2Status> nav2_cache_;

  rclcpp::Time px4_stamp_;
  rclcpp::Time jetson_stamp_;
  rclcpp::Time nav2_stamp_;

  // Config
  int cam_stale_timeout_ms_{1000};
  int px4_stale_timeout_ms_{1000};
  int jetson_stale_timeout_ms_{4000};
  int nav2_stale_timeout_ms_{2000};
  std::string slam_frame_id_{"map"};
  std::string slam_child_frame_id_{"odom"};

  // Alert thresholds
  float cam_stutter_delta_ms_{66.0f};
  float cam_depth_quality_warn_{0.5f};
  int px4_heartbeat_error_ms_{1000};
  float px4_battery_warn_pct_{40.0f};
  float px4_battery_error_pct_{20.0f};
  float jetson_cpu_temp_error_c_{80.0f};
  float jetson_gpu_temp_error_c_{83.0f};
  float jetson_ram_warn_pct_{0.90f};
  float jetson_disk_error_gb_{1.0f};
  float slam_latency_warn_ms_{2000.0f};
  float wifi_signal_warn_dbm_{-75.0f};
  // Steady clock: ROS time stands still or jumps under use_sim_time.
  ReverseWatch reverse_watch_{0.05, 3.0};
  static double steady_seconds()
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // Readiness
  readiness::Config readiness_config_;
  std::string drive_mode_name_{"RoverManual"};
  double drive_mode_stale_s_{6.0};
  std::string supervisor_state_file_{"/dev/shm/rover_units/supervisor.state"};
  double supervisor_stale_s_{15.0};
  std::string depth_camera_id_{"d435i"};
  std::string tracking_camera_id_{"t265"};
  // Last status of the rover's own drive mode and when it arrived. A steady
  // clock here and for the startup grace: ROS time stands still or jumps
  // under use_sim_time.
  readiness::DriveModeStatus drive_mode_status_;
  std::chrono::steady_clock::time_point drive_mode_status_time_{};
  std::chrono::steady_clock::time_point start_time_{std::chrono::steady_clock::now()};
  // Parts that have been good once since the monitor started.
  readiness::PartFlags good_once_;
  std::string last_readiness_log_;

  int32_t seq_{0};
};

}  // namespace rover_monitor
