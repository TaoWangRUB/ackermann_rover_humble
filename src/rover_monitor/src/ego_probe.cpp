#include "rover_monitor/ego_probe.hpp"
#include "rover_monitor/ego_command.hpp"
#include "rover_monitor/ego_costmap.hpp"
#include "rover_monitor/ego_geometry.hpp"

#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/exceptions.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace rover_monitor
{

namespace
{

double yaw_of(const tf2::Quaternion & q)
{
  return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

int32_t age_ms(bool received, std::chrono::steady_clock::time_point at,
  std::chrono::steady_clock::time_point now)
{
  if (!received) {
    return -1;
  }
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - at).count();
  return static_cast<int32_t>(std::clamp<int64_t>(ms, 0, std::numeric_limits<int32_t>::max()));
}

bool finite(double a, double b, double c)
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

}  // namespace

EgoProbe::EgoProbe(const rclcpp::NodeOptions & options)
: Node("ego_probe", options)
{
  cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  const double rate_hz = this->declare_parameter("ego.rate_hz", 5.0);
  const double idle_rate_hz = this->declare_parameter("ego.idle_rate_hz", 1.0);
  base_frame_ = this->declare_parameter("ego.base_frame", std::string("ackermann/base_link"));
  map_frame_ = this->declare_parameter("ego.map_frame", std::string("map"));
  odom_frame_ = this->declare_parameter("ego.odom_frame", std::string("odom"));
  cmd_topic_ = this->declare_parameter("ego.cmd_vel_topic", std::string("/cmd_vel"));
  odom_topic_ = this->declare_parameter("ego.odom_topic", std::string("/t265/odom_base"));
  const auto global_plan_topic =
    this->declare_parameter("ego.global_plan_topic", std::string("/plan"));
  const auto local_plan_topic =
    this->declare_parameter("ego.local_plan_topic", std::string("/optimal_trajectory"));
  const auto description_topic =
    this->declare_parameter("ego.robot_description_topic", std::string("/robot_description"));
  cmd_timeout_s_ = this->declare_parameter("ego.cmd_timeout_s", 1.0);
  // What the drive does with the command's angular.z (ego_command.hpp).
  cmd_steering_.angular_is_steering =
    this->declare_parameter("ego.cmd_angular_is_steering", false);
  cmd_steering_.steering_per_command =
    this->declare_parameter("ego.cmd_steering_per_command", 0.36);
  cmd_steering_.max_steering_command =
    this->declare_parameter("ego.cmd_max_steering_command", 1.0);
  cmd_steering_.mirror_when_reversing =
    this->declare_parameter("ego.cmd_mirror_when_reversing", true);
  cmd_wheel_base_m_ = this->declare_parameter("ego.cmd_wheel_base_m", 0.174);
  odom_timeout_s_ = this->declare_parameter("ego.odom_timeout_s", 0.5);
  global_plan_max_age_s_ = this->declare_parameter("ego.global_plan_max_age_s", 5.0);
  local_plan_max_age_s_ = this->declare_parameter("ego.local_plan_max_age_s", 1.0);
  tf_max_age_s_ = this->declare_parameter("ego.tf_max_age_s", 5.0);
  moving_speed_mps_ = this->declare_parameter("ego.moving_speed_mps", 0.02);
  global_plan_max_points_ = static_cast<std::size_t>(std::max<int64_t>(2,
    this->declare_parameter("ego.global_plan_max_points", 300)));
  local_plan_max_points_ = static_cast<std::size_t>(std::max<int64_t>(2,
    this->declare_parameter("ego.local_plan_max_points", 80)));
  min_point_spacing_m_ = this->declare_parameter("ego.min_point_spacing_m", 0.05);
  costmap_topic_ =
    this->declare_parameter("ego.costmap_topic", std::string("/local_costmap/costmap"));
  const auto costmap_updates_topic = this->declare_parameter(
    "ego.costmap_updates_topic", std::string("/local_costmap/costmap_updates"));
  const double costmap_rate_hz = this->declare_parameter("ego.costmap_rate_hz", 1.0);
  costmap_idle_period_s_ = this->declare_parameter("ego.costmap_idle_period_s", 5.0);
  costmap_max_age_s_ = this->declare_parameter("ego.costmap_max_age_s", 5.0);
  costmap_downsample_ = static_cast<uint32_t>(std::clamp<int64_t>(
    this->declare_parameter("ego.costmap_downsample", 1), 1, 16));
  semantic_map_topic_ =
    this->declare_parameter("ego.semantic_map_topic", std::string("/semantic_map/markers"));
  semantic_map_period_s_ = this->declare_parameter("ego.semantic_map_period_s", 10.0);
  if (!std::isfinite(semantic_map_period_s_) || semantic_map_period_s_ < 0.0) {
    semantic_map_period_s_ = 0.0;
  }
  semantic_map_max_points_ = static_cast<std::size_t>(std::max<int64_t>(2,
    this->declare_parameter("ego.semantic_map_max_points", 4000)));

  const double safe_rate = (std::isfinite(rate_hz) && rate_hz > 0.0) ? rate_hz : 5.0;
  const double safe_idle = (std::isfinite(idle_rate_hz) && idle_rate_hz > 0.0) ?
    std::min(idle_rate_hz, safe_rate) : 1.0;
  idle_every_ = std::max(1, static_cast<int>(std::lround(safe_rate / safe_idle)));
  tick_s_ = 1.0 / safe_rate;
  // The costmap goes out at most once per tick.
  costmap_period_s_ = (std::isfinite(costmap_rate_hz) && costmap_rate_hz > 0.0) ?
    std::max(1.0 / costmap_rate_hz, tick_s_) : 1.0;
  if (!std::isfinite(costmap_idle_period_s_) || costmap_idle_period_s_ < 0.0) {
    costmap_idle_period_s_ = 0.0;
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;
  // Best effort matches reliable and best-effort publishers alike: the probe
  // only needs the latest value of each.
  const auto sampling_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();

  cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
    cmd_topic_, sampling_qos,
    std::bind(&EgoProbe::on_cmd_vel, this, std::placeholders::_1), sub_opts);
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, sampling_qos,
    std::bind(&EgoProbe::on_odom, this, std::placeholders::_1), sub_opts);
  global_plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    global_plan_topic, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
    [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
      store_path(*msg, global_plan_max_points_, global_plan_);
    }, sub_opts);
  local_plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    local_plan_topic, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
    [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
      store_path(*msg, local_plan_max_points_, local_plan_);
    }, sub_opts);
  // robot_state_publisher latches the URDF (reliable, transient local).
  description_sub_ = this->create_subscription<std_msgs::msg::String>(
    description_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
    std::bind(&EgoProbe::on_robot_description, this, std::placeholders::_1), sub_opts);

  if (!costmap_topic_.empty()) {
    // Nav2 publishes both reliable and transient local, KeepLast(1): the
    // latest full grid comes at once, each patch is delivered.
    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      std::bind(&EgoProbe::on_costmap, this, std::placeholders::_1), sub_opts);
    if (!costmap_updates_topic.empty()) {
      costmap_update_sub_ = this->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
        costmap_updates_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&EgoProbe::on_costmap_update, this, std::placeholders::_1), sub_opts);
    }
    costmap_pub_ = this->create_publisher<rover_monitor::msg::EgoCostmap>(
      "/monitor/ego_costmap", rclcpp::QoS(1));
  }

  if (!semantic_map_topic_.empty()) {
    // The map source publishes once, reliable and transient local: the map
    // arrives whenever the probe starts.
    semantic_map_sub_ = this->create_subscription<visualization_msgs::msg::MarkerArray>(
      semantic_map_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      std::bind(&EgoProbe::on_semantic_markers, this, std::placeholders::_1), sub_opts);
    semantic_map_pub_ = this->create_publisher<rover_monitor::msg::EgoSemanticMap>(
      "/monitor/ego_semantic_map", rclcpp::QoS(1));
  }

  pub_ = this->create_publisher<rover_monitor::msg::EgoState>("/monitor/ego", rclcpp::QoS(1));

  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(1.0 / safe_rate)),
    std::bind(&EgoProbe::on_timer, this), cb_group_);

  RCLCPP_INFO(this->get_logger(),
    "EgoProbe: %.1f Hz (%.1f Hz idle) in %s; command %s, odometry %s, plans %s + %s, "
    "outline from %s", safe_rate, safe_rate / idle_every_, base_frame_.c_str(),
    cmd_topic_.c_str(), odom_topic_.c_str(), global_plan_topic.c_str(),
    local_plan_topic.c_str(), description_topic.c_str());
  if (cmd_steering_.angular_is_steering) {
    RCLCPP_INFO(this->get_logger(),
      "EgoProbe command: angular.z is a steering command, sent as the drive's yaw rate "
      "(%.3f rad per unit, full lock at %.2f, %s while reversing; wheelbase from the URDF, "
      "%.3f m until it arrives)", cmd_steering_.steering_per_command,
      cmd_steering_.max_steering_command,
      cmd_steering_.mirror_when_reversing ? "mirrored" : "not mirrored", cmd_wheel_base_m_);
  } else {
    RCLCPP_INFO(this->get_logger(), "EgoProbe command: angular.z is a yaw rate, sent as it is");
  }
  if (costmap_pub_) {
    RCLCPP_INFO(this->get_logger(),
      "EgoProbe costmap: %s (+ %s) every %.1f s while active%s, cells merged %ux%u",
      costmap_topic_.c_str(), costmap_updates_topic.c_str(), costmap_period_s_,
      costmap_idle_period_s_ > 0.0 ?
      (", every " + std::to_string(costmap_idle_period_s_).substr(0, 4) + " s idle").c_str() :
      ", not while idle",
      costmap_downsample_, costmap_downsample_);
  } else {
    RCLCPP_INFO(this->get_logger(), "EgoProbe costmap: off (ego.costmap_topic is empty)");
  }
  if (semantic_map_pub_) {
    RCLCPP_INFO(this->get_logger(),
      "EgoProbe semantic map: %s, sent when it changes and every %.1f s, at most %zu points",
      semantic_map_topic_.c_str(), semantic_map_period_s_, semantic_map_max_points_);
  } else {
    RCLCPP_INFO(this->get_logger(),
      "EgoProbe semantic map: off (ego.semantic_map_topic is empty)");
  }
}

void EgoProbe::on_cmd_vel(geometry_msgs::msg::TwistStamped::ConstSharedPtr msg)
{
  const auto & twist = msg->twist;
  if (!std::isfinite(twist.linear.x) || !std::isfinite(twist.angular.z)) {
    return;
  }
  cmd_vx_ = twist.linear.x;
  cmd_wz_ = twist.angular.z;
  cmd_at_ = Clock::now();
  cmd_received_ = true;
}

void EgoProbe::on_odom(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  const auto & linear = msg->twist.twist.linear;
  const auto & angular = msg->twist.twist.angular;
  // A tracking camera that lost tracking sends NaN.
  if (!finite(linear.x, linear.y, angular.z)) {
    return;
  }
  // The twist of nav_msgs/Odometry is in child_frame_id.
  if (!msg->child_frame_id.empty() && msg->child_frame_id != base_frame_ &&
    msg->child_frame_id != odom_frame_warned_)
  {
    RCLCPP_WARN(this->get_logger(),
      "%s gives its velocity in '%s', not in %s: the ego view shows it unrotated",
      odom_topic_.c_str(), msg->child_frame_id.c_str(), base_frame_.c_str());
    odom_frame_warned_ = msg->child_frame_id;
  }
  odom_vx_ = linear.x;
  odom_vy_ = linear.y;
  odom_wz_ = angular.z;
  odom_at_ = Clock::now();
  odom_received_ = true;
}

void EgoProbe::on_robot_description(std_msgs::msg::String::ConstSharedPtr msg)
{
  std::string error;
  const auto geometry = ego::geometry_from_urdf(msg->data, base_frame_, &error);
  if (!geometry) {
    RCLCPP_WARN(this->get_logger(), "Rover outline not read from the URDF: %s", error.c_str());
    return;
  }

  rover_monitor::msg::EgoGeometry out;
  out.valid = true;
  out.robot_name = geometry->robot_name;
  for (const auto & wheel : geometry->wheels) {
    rover_monitor::msg::EgoWheel w;
    w.x = static_cast<float>(wheel.x);
    w.y = static_cast<float>(wheel.y);
    w.radius = static_cast<float>(wheel.radius);
    w.width = static_cast<float>(wheel.width);
    w.steerable = wheel.steerable;
    out.wheels.push_back(w);
  }
  out.has_body = geometry->has_body;
  out.body_min_x = static_cast<float>(geometry->body_min_x);
  out.body_max_x = static_cast<float>(geometry->body_max_x);
  out.body_min_y = static_cast<float>(geometry->body_min_y);
  out.body_max_y = static_cast<float>(geometry->body_max_y);
  out.wheelbase_m = static_cast<float>(geometry->wheelbase_m);
  out.max_steer_rad = static_cast<float>(geometry->max_steer_rad);
  geometry_ = out;

  RCLCPP_INFO(this->get_logger(),
    "Rover outline from the URDF '%s': %zu wheels, wheelbase %.3f m, steering limit %.2f rad, "
    "body %s", geometry->robot_name.c_str(), geometry->wheels.size(), geometry->wheelbase_m,
    geometry->max_steer_rad, geometry->has_body ? "from base_link's collision boxes" : "unknown");
}

void EgoProbe::store_path(
  const nav_msgs::msg::Path & msg, std::size_t max_points, StoredPath & out) const
{
  std::vector<ego::Point2> flat;
  flat.reserve(msg.poses.size());
  for (const auto & pose : msg.poses) {
    flat.push_back({pose.pose.position.x, pose.pose.position.y});
  }
  out.points.clear();
  for (const std::size_t index : ego::thin_path(flat, min_point_spacing_m_, max_points)) {
    const auto & position = msg.poses[index].pose.position;
    out.points.emplace_back(position.x, position.y,
      std::isfinite(position.z) ? position.z : 0.0);
  }
  out.last_orientation = tf2::Quaternion(0.0, 0.0, 0.0, 1.0);
  if (!msg.poses.empty()) {
    const auto & q = msg.poses.back().pose.orientation;
    tf2::Quaternion last(q.x, q.y, q.z, q.w);
    if (std::isfinite(last.length2()) && last.length2() > 1e-6) {
      out.last_orientation = last.normalized();
    }
  }
  out.frame_id = msg.header.frame_id;
  out.received_at = Clock::now();
  out.received = true;
}

void EgoProbe::on_costmap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  const auto & info = msg->info;
  if (info.width == 0 || info.height == 0 || !std::isfinite(info.resolution) ||
    info.resolution <= 0.0 ||
    msg->data.size() != static_cast<std::size_t>(info.width) * info.height)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
      "%s: costmap of %ux%u cells with %zu values ignored", costmap_topic_.c_str(),
      info.width, info.height, msg->data.size());
    return;
  }
  const auto & q = info.origin.orientation;
  costmap_.frame_id = msg->header.frame_id;
  costmap_.resolution = info.resolution;
  costmap_.width = info.width;
  costmap_.height = info.height;
  costmap_.origin_x = info.origin.position.x;
  costmap_.origin_y = info.origin.position.y;
  costmap_.origin_yaw = yaw_of(tf2::Quaternion(q.x, q.y, q.z, q.w));
  costmap_.data = msg->data;
  costmap_.updated_at = Clock::now();
  costmap_.received = true;
}

void EgoProbe::on_costmap_update(map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr msg)
{
  // A patch to a grid that has not arrived yet, or to the grid before a size
  // change, has nowhere to go: the next full grid sets things right.
  if (!costmap_.received) {
    return;
  }
  if (!ego::apply_patch(costmap_.data, costmap_.width, costmap_.height,
    msg->x, msg->y, msg->width, msg->height, msg->data))
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
      "costmap patch %ux%u at (%d, %d) does not fit the %ux%u costmap: ignored",
      msg->width, msg->height, msg->x, msg->y, costmap_.width, costmap_.height);
    return;
  }
  costmap_.updated_at = Clock::now();
}

void EgoProbe::maybe_publish_costmap(bool active, Clock::time_point now)
{
  if (!costmap_pub_ || !costmap_.received) {
    return;
  }
  // Nav2 has not touched it for a while: its sensor or Nav2 itself stopped.
  // The page keeps the last one; the EgoState's costmap pose turns invalid.
  if (now - costmap_.updated_at > std::chrono::duration<double>(costmap_max_age_s_)) {
    return;
  }
  if (!active && costmap_idle_period_s_ <= 0.0) {
    return;
  }
  const double period = active ? costmap_period_s_ : costmap_idle_period_s_;
  if (costmap_sent_) {
    // Half a tick early, so a period that is a whole number of ticks is kept.
    if (now - costmap_sent_at_ < std::chrono::duration<double>(period - 0.5 * tick_s_)) {
      return;
    }
    // Nothing changed since the last one went out: the page has it.
    if (costmap_.updated_at <= costmap_sent_at_) {
      return;
    }
  }

  const auto grid = ego::classify_grid(costmap_.data, costmap_.width, costmap_.height,
    costmap_downsample_);
  if (grid.cells.empty()) {
    return;
  }
  rover_monitor::msg::EgoCostmap out;
  out.seq = ++costmap_seq_;
  out.timestamp = this->now().nanoseconds() / 1000000;
  out.source_topic = costmap_topic_;
  out.frame_id = costmap_.frame_id;
  out.resolution = static_cast<float>(costmap_.resolution * costmap_downsample_);
  out.width = grid.width;
  out.height = grid.height;
  out.origin_x = static_cast<float>(costmap_.origin_x);
  out.origin_y = static_cast<float>(costmap_.origin_y);
  out.origin_yaw = static_cast<float>(costmap_.origin_yaw);
  out.age_ms = age_ms(true, costmap_.updated_at, now);
  out.encoding = "zlib-classes-1";
  out.cells = ego::zlib_compress(grid.cells);
  costmap_pub_->publish(out);
  costmap_sent_ = true;
  costmap_sent_at_ = now;
}

void EgoProbe::on_semantic_markers(visualization_msgs::msg::MarkerArray::ConstSharedPtr msg)
{
  auto result = ego::semantic_map_from_markers(*msg, semantic_map_max_points_);
  const auto & ignored = result.ignored;
  auto warn_once = [this](bool & warned, std::size_t count, const char * rule,
      const std::string & example) {
      if (count == 0 || warned) {
        return;
      }
      warned = true;
      RCLCPP_WARN(this->get_logger(),
        "%s: %zu marker(s) left out of the semantic map: %s (first: %s). "
        "This warning is not repeated.", semantic_map_topic_.c_str(), count, rule,
        example.c_str());
    };
  warn_once(semantic_warned_type_, ignored.other_type, "not a LINE_STRIP with action ADD",
    ignored.other_type_example);
  warn_once(semantic_warned_pose_, ignored.not_identity, "pose is not the identity",
    ignored.not_identity_example);
  warn_once(semantic_warned_frame_, ignored.other_frame,
    "in no frame or another frame than the first marker's", ignored.other_frame_example);
  warn_once(semantic_warned_points_, ignored.bad_points,
    "fewer than 2 points or a point that is not a number", ignored.bad_points_example);
  if (result.too_many_points) {
    RCLCPP_WARN(this->get_logger(),
      "%s: semantic map of %zu points refused, more than ego.semantic_map_max_points (%zu): "
      "the rover holds no semantic map", semantic_map_topic_.c_str(), result.points,
      semantic_map_max_points_);
  }

  if (result.map.id == semantic_map_.id) {
    return;  // the same map again: it goes out at the period
  }
  semantic_map_ = std::move(result.map);
  if (semantic_map_.id == 0) {
    RCLCPP_INFO(this->get_logger(), "Semantic map from %s: none", semantic_map_topic_.c_str());
    semantic_map_due_ = false;
    return;
  }
  RCLCPP_INFO(this->get_logger(),
    "Semantic map %08x from %s: %zu outlines, %zu points in '%s'", semantic_map_.id,
    semantic_map_topic_.c_str(), semantic_map_.shapes.size(), semantic_map_.points,
    semantic_map_.frame_id.c_str());
  semantic_map_due_ = true;
  maybe_publish_semantic_map(Clock::now());
}

void EgoProbe::maybe_publish_semantic_map(Clock::time_point now)
{
  if (!semantic_map_pub_ || semantic_map_.id == 0) {
    return;
  }
  if (!semantic_map_due_) {
    // Half a tick early, so a period that is a whole number of ticks is kept.
    if (semantic_map_period_s_ <= 0.0 ||
      now - semantic_map_sent_at_ <
      std::chrono::duration<double>(semantic_map_period_s_ - 0.5 * tick_s_))
    {
      return;
    }
  }
  rover_monitor::msg::EgoSemanticMap out;
  out.id = semantic_map_.id;
  out.timestamp = this->now().nanoseconds() / 1000000;
  out.source_topic = semantic_map_topic_;
  out.frame_id = semantic_map_.frame_id;
  out.shapes.reserve(semantic_map_.shapes.size());
  for (const auto & shape : semantic_map_.shapes) {
    rover_monitor::msg::EgoSemanticShape s;
    s.kind = shape.kind;
    s.label = shape.label;
    s.rgb = shape.rgb;
    s.width = shape.width;
    s.xy = shape.xy;
    out.shapes.push_back(std::move(s));
  }
  semantic_map_pub_->publish(out);
  semantic_map_due_ = false;
  semantic_map_sent_at_ = now;
}

bool EgoProbe::path_recent(const StoredPath & path, double max_age_s, Clock::time_point now) const
{
  return path.received && !path.points.empty() &&
         now - path.received_at <= std::chrono::duration<double>(max_age_s);
}

std::optional<tf2::Transform> EgoProbe::lookup(
  const std::string & target, const std::string & source)
{
  if (target.empty() || source.empty()) {
    return std::nullopt;
  }
  try {
    const auto stamped = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
    // The latest time common to the whole chain: a frozen link (SLAM gone)
    // would place everything where the rover was back then.
    const rclcpp::Time stamp(stamped.header.stamp, this->get_clock()->get_clock_type());
    if (stamp.nanoseconds() > 0 && (this->now() - stamp).seconds() > tf_max_age_s_) {
      return std::nullopt;
    }
    const auto & t = stamped.transform;
    return tf2::Transform(
      tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
      tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

std::optional<tf2::Transform> EgoProbe::fill_path(
  const StoredPath & path, double max_age_s, Clock::time_point now,
  rover_monitor::msg::EgoPath & out)
{
  out.age_ms = age_ms(path.received, path.received_at, now);
  out.frame_id = path.frame_id;
  if (!path_recent(path, max_age_s, now)) {
    out.status = "none";
    return std::nullopt;
  }
  const auto transform = lookup(base_frame_, path.frame_id);
  if (!transform) {
    out.status = "no_transform";
    return std::nullopt;
  }
  out.x.reserve(path.points.size());
  out.y.reserve(path.points.size());
  for (const auto & point : path.points) {
    const tf2::Vector3 in_base = (*transform) * point;
    out.x.push_back(static_cast<float>(in_base.x()));
    out.y.push_back(static_cast<float>(in_base.y()));
  }
  out.status = "ok";
  return transform;
}

void EgoProbe::on_timer()
{
  const auto now = Clock::now();
  ++tick_;
  // The semantic map goes out at its own period, idle or not.
  maybe_publish_semantic_map(now);

  const int32_t cmd_age = age_ms(cmd_received_, cmd_at_, now);
  const bool cmd_valid = cmd_received_ && cmd_age <= cmd_timeout_s_ * 1000.0;
  const int32_t odom_age = age_ms(odom_received_, odom_at_, now);
  const bool odom_valid = odom_received_ && odom_age <= odom_timeout_s_ * 1000.0;
  const bool moving = odom_valid &&
    (std::hypot(odom_vx_, odom_vy_) > moving_speed_mps_ || std::abs(odom_wz_) > 0.05);

  // Full rate while there is something to watch, otherwise one message every
  // idle_every_ ticks: enough for the page to know the rover is there.
  const bool active = cmd_valid || moving ||
    path_recent(global_plan_, global_plan_max_age_s_, now) ||
    path_recent(local_plan_, local_plan_max_age_s_, now);
  if (!active && tick_ % static_cast<uint64_t>(idle_every_) != 0) {
    return;
  }

  rover_monitor::msg::EgoState state;
  state.seq = ++seq_;
  state.timestamp = this->now().nanoseconds() / 1000000;
  state.base_frame = base_frame_;

  state.cmd_valid = cmd_valid;
  state.cmd_vx = static_cast<float>(cmd_vx_);
  // The URDF's wheelbase is the one the page steers with (kinematicSteer), so
  // the page gets the drive's wheel angle back exactly.
  const double wheel_base_m = (geometry_.valid && geometry_.wheelbase_m > 0.0f) ?
    static_cast<double>(geometry_.wheelbase_m) : cmd_wheel_base_m_;
  state.cmd_wz = static_cast<float>(
    ego::commandYawRate(cmd_vx_, cmd_wz_, wheel_base_m, cmd_steering_));
  state.cmd_age_ms = cmd_age;
  state.cmd_topic = cmd_topic_;

  state.odom_valid = odom_valid;
  state.odom_vx = static_cast<float>(odom_vx_);
  state.odom_vy = static_cast<float>(odom_vy_);
  state.odom_wz = static_cast<float>(odom_wz_);
  state.odom_age_ms = odom_age;
  state.odom_topic = odom_topic_;

  if (const auto map_from_base = lookup(map_frame_, base_frame_)) {
    state.map_valid = true;
    state.map_x = static_cast<float>(map_from_base->getOrigin().x());
    state.map_y = static_cast<float>(map_from_base->getOrigin().y());
    state.map_yaw = static_cast<float>(yaw_of(map_from_base->getRotation()));
  }
  state.odom_frame = odom_frame_;
  if (const auto odom_from_base = lookup(odom_frame_, base_frame_)) {
    state.odom_pose_valid = true;
    state.odom_pose_x = static_cast<float>(odom_from_base->getOrigin().x());
    state.odom_pose_y = static_cast<float>(odom_from_base->getOrigin().y());
    state.odom_pose_yaw = static_cast<float>(yaw_of(odom_from_base->getRotation()));
  }

  if (const auto base_from_plan =
    fill_path(global_plan_, global_plan_max_age_s_, now, state.global_plan))
  {
    const tf2::Vector3 goal = (*base_from_plan) * global_plan_.points.back();
    state.goal_valid = true;
    state.goal_x = static_cast<float>(goal.x());
    state.goal_y = static_cast<float>(goal.y());
    state.goal_yaw = static_cast<float>(
      yaw_of(base_from_plan->getRotation() * global_plan_.last_orientation));
  }
  fill_path(local_plan_, local_plan_max_age_s_, now, state.local_plan);

  state.geometry = geometry_;

  if (costmap_.received) {
    state.costmap_frame = costmap_.frame_id;
    const bool fresh =
      now - costmap_.updated_at <= std::chrono::duration<double>(costmap_max_age_s_);
    if (fresh) {
      if (const auto costmap_from_base = lookup(costmap_.frame_id, base_frame_)) {
        state.costmap_pose_valid = true;
        state.costmap_x = static_cast<float>(costmap_from_base->getOrigin().x());
        state.costmap_y = static_cast<float>(costmap_from_base->getOrigin().y());
        state.costmap_yaw = static_cast<float>(yaw_of(costmap_from_base->getRotation()));
      }
    }
  }
  // Frame and id while a map is held, also when its frame cannot be placed
  // yet (on a course: until enough markers were seen).
  state.semantic_map_frame = semantic_map_.frame_id;
  state.semantic_map_id = semantic_map_.id;
  if (semantic_map_.id != 0) {
    if (const auto semantic_from_base = lookup(semantic_map_.frame_id, base_frame_)) {
      state.semantic_map_pose_valid = true;
      state.semantic_map_x = static_cast<float>(semantic_from_base->getOrigin().x());
      state.semantic_map_y = static_cast<float>(semantic_from_base->getOrigin().y());
      state.semantic_map_yaw = static_cast<float>(yaw_of(semantic_from_base->getRotation()));
    }
  }
  pub_->publish(state);
  maybe_publish_costmap(active, now);
}

}  // namespace rover_monitor

RCLCPP_COMPONENTS_REGISTER_NODE(rover_monitor::EgoProbe)
