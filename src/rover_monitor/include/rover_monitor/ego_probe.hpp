#pragma once

// EgoProbe: the rover's motion state for the Control Center's ego view.
//
// Collects what the rover is told to do and what it does, and where Nav2
// wants it to go, all in base_link (x forward, y left):
//   - commanded velocity: the last /cmd_vel (TwistStamped), which PX4 executes
//   - measured velocity: the odometry twist in base_link (/t265/odom_base,
//     the same odometry Nav2 uses)
//   - the global plan (/plan, usually in "map") and the controller's chosen
//     trajectory (/optimal_trajectory of MPPI, usually in "odom"), moved into
//     base_link with the latest transforms
//   - the map position (map -> base_link)
//   - the rover's outline from the URDF (/robot_description)
// and publishes it on /monitor/ego (rover_monitor/msg/EgoState): ego.rate_hz
// while the rover is commanded, moving or navigating, ego.idle_rate_hz
// otherwise. telemetry_publisher sends it to the Control Center as
// rover/health/ego.
//
// It also keeps Nav2's local costmap (/local_costmap/costmap, and the patches
// Nav2 sends on /local_costmap/costmap_updates while the rolling window does
// not move) and publishes it on /monitor/ego_costmap (EgoCostmap): one class
// per cell, zlib-compressed, ego.costmap_rate_hz while active and every
// ego.costmap_idle_period_s otherwise. Sent as rover/health/ego_costmap.

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <map_msgs/msg/occupancy_grid_update.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <rover_monitor/msg/ego_costmap.hpp>
#include <rover_monitor/msg/ego_path.hpp>
#include <rover_monitor/msg/ego_state.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rover_monitor
{

class EgoProbe : public rclcpp::Node
{
public:
  explicit EgoProbe(const rclcpp::NodeOptions & options);

private:
  using Clock = std::chrono::steady_clock;

  // A path as it arrived, thinned out in its own frame.
  struct StoredPath
  {
    bool received{false};
    Clock::time_point received_at{};
    std::string frame_id;
    std::vector<tf2::Vector3> points;  // in frame_id
    tf2::Quaternion last_orientation{0.0, 0.0, 0.0, 1.0};
  };

  // The costmap as Nav2 last sent it: the latest full grid with the patches
  // since applied.
  struct StoredCostmap
  {
    bool received{false};
    Clock::time_point updated_at{};  // the full grid or the latest patch
    std::string frame_id;
    double resolution{0.0};
    uint32_t width{0};
    uint32_t height{0};
    double origin_x{0.0};
    double origin_y{0.0};
    double origin_yaw{0.0};
    std::vector<int8_t> data;
  };

  void on_cmd_vel(geometry_msgs::msg::TwistStamped::ConstSharedPtr msg);
  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void on_robot_description(std_msgs::msg::String::ConstSharedPtr msg);
  void store_path(const nav_msgs::msg::Path & msg, std::size_t max_points, StoredPath & out) const;
  void on_costmap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void on_costmap_update(map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr msg);
  // Publishes the costmap when it is due: every costmap_period_s_ while
  // active, every costmap_idle_period_s_ otherwise, and not when Nav2 has not
  // changed it for costmap_max_age_s_ (its sensor or Nav2 itself stopped).
  void maybe_publish_costmap(bool active, Clock::time_point now);
  void on_timer();

  // A path is recent while younger than max_age_s.
  bool path_recent(const StoredPath & path, double max_age_s, Clock::time_point now) const;
  // Fills `out` with `path` in base_link. Returns the transform used when the
  // path could be placed.
  std::optional<tf2::Transform> fill_path(
    const StoredPath & path, double max_age_s, Clock::time_point now,
    rover_monitor::msg::EgoPath & out);
  // target <- source with the latest data; nothing when unknown or older
  // than ego.tf_max_age_s.
  std::optional<tf2::Transform> lookup(const std::string & target, const std::string & source);

  // Parameters
  std::string base_frame_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string cmd_topic_;
  std::string odom_topic_;
  double cmd_timeout_s_{1.0};
  double odom_timeout_s_{0.5};
  double global_plan_max_age_s_{5.0};
  double local_plan_max_age_s_{1.0};
  double tf_max_age_s_{5.0};
  double moving_speed_mps_{0.02};
  std::size_t global_plan_max_points_{300};
  std::size_t local_plan_max_points_{80};
  double min_point_spacing_m_{0.05};
  int idle_every_{5};  // while idle, publish every n-th tick
  double tick_s_{0.2};
  std::string costmap_topic_;  // empty: no costmap
  double costmap_period_s_{1.0};
  double costmap_idle_period_s_{5.0};  // 0: only while active
  double costmap_max_age_s_{5.0};
  uint32_t costmap_downsample_{1};

  // State. All callbacks run in cb_group_ (mutually exclusive): no locks.
  bool cmd_received_{false};
  Clock::time_point cmd_at_{};
  double cmd_vx_{0.0};
  double cmd_wz_{0.0};
  bool odom_received_{false};
  Clock::time_point odom_at_{};
  double odom_vx_{0.0};
  double odom_vy_{0.0};
  double odom_wz_{0.0};
  std::string odom_frame_warned_;
  StoredPath global_plan_;
  StoredPath local_plan_;
  rover_monitor::msg::EgoGeometry geometry_;
  StoredCostmap costmap_;
  bool costmap_sent_{false};
  Clock::time_point costmap_sent_at_{};
  int32_t costmap_seq_{0};
  int32_t seq_{0};
  uint64_t tick_{0};

  rclcpp::CallbackGroup::SharedPtr cb_group_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_plan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_plan_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::SharedPtr costmap_update_sub_;
  rclcpp::Publisher<rover_monitor::msg::EgoState>::SharedPtr pub_;
  rclcpp::Publisher<rover_monitor::msg::EgoCostmap>::SharedPtr costmap_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_monitor
