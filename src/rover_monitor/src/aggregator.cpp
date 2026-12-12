#include "rover_monitor/aggregator.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cctype>
#include <cmath>

namespace rover_monitor
{

Aggregator::Aggregator(const rclcpp::NodeOptions & options)
: Node("monitor_aggregator", options)
{
  cb_group_ = this->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);

  // Parameters
  this->declare_parameter("aggregator.publish_rate_hz", 2.0);
  this->declare_parameter("aggregator.cam_stale_timeout_ms", 1000);
  this->declare_parameter("aggregator.px4_stale_timeout_ms", 1000);
  this->declare_parameter("aggregator.jetson_stale_timeout_ms", 4000);
  this->declare_parameter("aggregator.nav2_stale_timeout_ms", 2000);
  this->declare_parameter("aggregator.slam_frame_id", "map");
  this->declare_parameter("aggregator.slam_child_frame_id", "odom");

  // Alert thresholds
  this->declare_parameter("alerts.cam_stutter_delta_ms", 99.0);
  this->declare_parameter("alerts.cam_depth_quality_warn", 0.5);
  this->declare_parameter("alerts.px4_heartbeat_error_ms", 1000);
  this->declare_parameter("alerts.px4_battery_warn_pct", 40.0);
  this->declare_parameter("alerts.px4_battery_error_pct", 20.0);
  this->declare_parameter("alerts.jetson_cpu_temp_error_c", 80.0);
  this->declare_parameter("alerts.jetson_gpu_temp_error_c", 83.0);
  this->declare_parameter("alerts.jetson_ram_warn_pct", 0.90);
  this->declare_parameter("alerts.jetson_disk_error_gb", 1.0);
  this->declare_parameter("alerts.slam_latency_warn_ms", 2000.0);
  this->declare_parameter("alerts.wifi_signal_warn_dbm", -75.0);

  // Readiness verdict (design D2 of add-appliance-mode)
  readiness_config_.startup_grace_s = declare_number("readiness.startup_grace_s", 360.0);
  readiness_config_.bench_mode = declare_switch("readiness.bench_mode", false);
  readiness_config_.battery_min_pct = declare_number("readiness.battery_min_pct", 20.0);
  readiness_config_.battery_absent_v = declare_number("readiness.battery_absent_v", 5.0);
  readiness_config_.dark_brightness = declare_number("readiness.dark_brightness", 8.0);
  readiness_config_.map_stale_s = declare_number("readiness.map_stale_s", 5.0);
  drive_mode_stale_s_ = declare_number("readiness.drive_mode_stale_s", 6.0);
  supervisor_stale_s_ = declare_number("readiness.supervisor_stale_s", 15.0);
  drive_mode_name_ =
    this->declare_parameter("readiness.drive_mode_name", std::string("RoverManual"));
  supervisor_state_file_ = this->declare_parameter(
    "readiness.supervisor_state_file", std::string("/dev/shm/rover_units/supervisor.state"));
  depth_camera_id_ =
    this->declare_parameter("readiness.depth_camera_id", std::string("d435i"));
  tracking_camera_id_ =
    this->declare_parameter("readiness.tracking_camera_id", std::string("t265"));

  // Nav2 reverse-drive warning (NAV2_REVERSING)
  const double reverse_threshold_mps =
    declare_number("alerts.nav2_reverse_threshold_mps", 0.05);
  const double reverse_hold_s = declare_number("alerts.nav2_reverse_hold_s", 3.0);
  reverse_watch_ = ReverseWatch(reverse_threshold_mps, reverse_hold_s);
  const std::string nav2_cmd_topic =
    this->declare_parameter("aggregator.nav2_cmd_vel_topic", std::string("/cmd_vel_nav"));
  const bool nav2_cmd_stamped = declare_switch("aggregator.nav2_cmd_vel_stamped", true);

  double rate_hz = this->get_parameter("aggregator.publish_rate_hz").as_double();
  cam_stale_timeout_ms_ = this->get_parameter("aggregator.cam_stale_timeout_ms").as_int();
  px4_stale_timeout_ms_ = this->get_parameter("aggregator.px4_stale_timeout_ms").as_int();
  jetson_stale_timeout_ms_ =
    this->get_parameter("aggregator.jetson_stale_timeout_ms").as_int();
  nav2_stale_timeout_ms_ = this->get_parameter("aggregator.nav2_stale_timeout_ms").as_int();
  slam_frame_id_ = this->get_parameter("aggregator.slam_frame_id").as_string();
  slam_child_frame_id_ =
    this->get_parameter("aggregator.slam_child_frame_id").as_string();

  cam_stutter_delta_ms_ =
    this->get_parameter("alerts.cam_stutter_delta_ms").as_double();
  cam_depth_quality_warn_ =
    this->get_parameter("alerts.cam_depth_quality_warn").as_double();
  px4_heartbeat_error_ms_ =
    this->get_parameter("alerts.px4_heartbeat_error_ms").as_int();
  px4_battery_warn_pct_ =
    this->get_parameter("alerts.px4_battery_warn_pct").as_double();
  px4_battery_error_pct_ =
    this->get_parameter("alerts.px4_battery_error_pct").as_double();
  jetson_cpu_temp_error_c_ =
    this->get_parameter("alerts.jetson_cpu_temp_error_c").as_double();
  jetson_gpu_temp_error_c_ =
    this->get_parameter("alerts.jetson_gpu_temp_error_c").as_double();
  jetson_ram_warn_pct_ =
    this->get_parameter("alerts.jetson_ram_warn_pct").as_double();
  jetson_disk_error_gb_ =
    this->get_parameter("alerts.jetson_disk_error_gb").as_double();
  slam_latency_warn_ms_ =
    this->get_parameter("alerts.slam_latency_warn_ms").as_double();
  wifi_signal_warn_dbm_ =
    this->get_parameter("alerts.wifi_signal_warn_dbm").as_double();

  // Publisher
  pub_ = this->create_publisher<rover_monitor::msg::RoverHealth>("/monitor/health", 1);

  // TF2
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Subscribers
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;

  cam_sub_ = this->create_subscription<rover_monitor::msg::CamStatus>(
    "/monitor/cam", 1,
    std::bind(&Aggregator::on_cam, this, std::placeholders::_1), sub_opts);

  px4_sub_ = this->create_subscription<rover_monitor::msg::Px4Status>(
    "/monitor/px4", 1,
    std::bind(&Aggregator::on_px4, this, std::placeholders::_1), sub_opts);

  jetson_sub_ = this->create_subscription<rover_monitor::msg::JetsonStatus>(
    "/monitor/jetson", 1,
    std::bind(&Aggregator::on_jetson, this, std::placeholders::_1), sub_opts);

  nav2_sub_ = this->create_subscription<rover_monitor::msg::Nav2Status>(
    "/monitor/nav2", 1,
    std::bind(&Aggregator::on_nav2, this, std::placeholders::_1), sub_opts);

  // Drive-mode status of the mode node (design D1). Latched, so a monitor that
  // starts late still gets the last word. The queue is deeper than the
  // publisher's one message because every running mode node reports here, and
  // the one this verdict follows must not be pushed out by the others.
  rclcpp::QoS drive_mode_qos(rclcpp::KeepLast(8));
  drive_mode_qos.reliable().transient_local();
  drive_mode_sub_ = this->create_subscription<std_msgs::msg::String>(
    "/px4_modes/drive_mode_status", drive_mode_qos,
    std::bind(&Aggregator::on_drive_mode_status, this, std::placeholders::_1), sub_opts);

  // Nav2's own velocity commands (controller and behaviours, before the
  // smoother and the collision monitor; the Control Center's drive commands
  // go to /cmd_vel and never count). Best effort matches any publisher, and
  // only the latest command matters.
  if (!nav2_cmd_topic.empty()) {
    const auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    if (nav2_cmd_stamped) {
      nav2_cmd_stamped_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
        nav2_cmd_topic, cmd_qos,
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
          reverse_watch_.on_command(msg->twist.linear.x, steady_seconds());
        }, sub_opts);
    } else {
      nav2_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        nav2_cmd_topic, cmd_qos,
        [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
          reverse_watch_.on_command(msg->linear.x, steady_seconds());
        }, sub_opts);
    }
    RCLCPP_INFO(
      this->get_logger(),
      "NAV2_REVERSING: %s commands at or below -%.2f m/s, held %.1f s",
      nav2_cmd_topic.c_str(), std::fabs(reverse_threshold_mps), reverse_hold_s);
  }

  // Initialize stamps
  auto now = this->now();
  px4_stamp_ = now;
  jetson_stamp_ = now;
  nav2_stamp_ = now;

  // 2 Hz merge timer
  auto period = std::chrono::duration<double>(1.0 / rate_hz);
  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(period),
    std::bind(&Aggregator::on_timer, this), cb_group_);

  RCLCPP_INFO(this->get_logger(), "Aggregator initialized (%.1f Hz)", rate_hz);
  RCLCPP_INFO(
    this->get_logger(),
    "Readiness: startup grace %.0f s, battery min %.0f%% / absent below %.1f V, "
    "dark below %.1f, drive mode '%s', supervisor file '%s'%s",
    readiness_config_.startup_grace_s, readiness_config_.battery_min_pct,
    readiness_config_.battery_absent_v, readiness_config_.dark_brightness,
    drive_mode_name_.c_str(), supervisor_state_file_.c_str(),
    readiness_config_.bench_mode ? ", BENCH MODE: battery and darkness do not block" : "");
}

double Aggregator::declare_number(const std::string & name, double default_value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  const rclcpp::ParameterValue value =
    this->declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
    return value.get<double>();
  }
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    return static_cast<double>(value.get<int64_t>());
  }
  RCLCPP_ERROR(
    this->get_logger(), "Parameter %s is not a number: using %.1f",
    name.c_str(), default_value);
  return default_value;
}

bool Aggregator::declare_switch(const std::string & name, bool default_value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  const rclcpp::ParameterValue value =
    this->declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
    return value.get<bool>();
  }
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
    std::string text = value.get<std::string>();
    std::transform(
      text.begin(), text.end(), text.begin(),
      [](unsigned char c) {return static_cast<char>(std::tolower(c));});
    if (text == "true") {
      return true;
    }
    if (text == "false") {
      return false;
    }
  }
  RCLCPP_ERROR(
    this->get_logger(), "Parameter %s is neither true nor false: using %s",
    name.c_str(), default_value ? "true" : "false");
  return default_value;
}

void Aggregator::on_cam(rover_monitor::msg::CamStatus::ConstSharedPtr msg)
{
  cam_cache_[msg->camera_id] = *msg;
  cam_stamps_[msg->camera_id] = this->now();
}

void Aggregator::on_px4(rover_monitor::msg::Px4Status::ConstSharedPtr msg)
{
  px4_cache_ = *msg;
  px4_stamp_ = this->now();
}

void Aggregator::on_jetson(rover_monitor::msg::JetsonStatus::ConstSharedPtr msg)
{
  jetson_cache_ = *msg;
  jetson_stamp_ = this->now();
}

void Aggregator::on_nav2(rover_monitor::msg::Nav2Status::ConstSharedPtr msg)
{
  nav2_cache_ = *msg;
  nav2_stamp_ = this->now();
}

void Aggregator::on_drive_mode_status(std_msgs::msg::String::ConstSharedPtr msg)
{
  const auto status = readiness::parse_drive_mode_status(msg->data);
  if (!status) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 10000,
      "Drive-mode status not understood: '%.80s'", msg->data.c_str());
    return;
  }
  // Every running mode node reports on this topic. The verdict follows the
  // mode the rover selects by itself.
  if (!drive_mode_name_.empty() && status->mode != drive_mode_name_) {
    return;
  }
  drive_mode_status_ = *status;
  drive_mode_status_time_ = std::chrono::steady_clock::now();
}

void Aggregator::on_timer()
{
  auto health = std::make_unique<rover_monitor::msg::RoverHealth>();
  health->seq = seq_++;
  health->timestamp = this->now().nanoseconds() / 1000000;

  auto now = this->now();

  // Populate cameras array from cache
  for (auto & [cam_id, cam_status] : cam_cache_) {
    auto it = cam_stamps_.find(cam_id);
    double age_ms = (it != cam_stamps_.end())
      ? (now - it->second).seconds() * 1000.0 : 9999.0;
    if (age_ms < cam_stale_timeout_ms_) {
      health->cameras.push_back(cam_status);
    } else {
      rover_monitor::msg::CamStatus stale;
      stale.camera_id = cam_id;
      stale.connected = false;
      stale.error_code = 1;
      stale.error_msg = "Camera data stale";
      health->cameras.push_back(stale);
    }
  }

  auto px4_age_ms = (now - px4_stamp_).seconds() * 1000.0;
  if (px4_cache_.has_value() && px4_age_ms < px4_stale_timeout_ms_) {
    health->px4 = px4_cache_.value();
  } else {
    health->px4.connected = false;
    health->px4.error_code = 1;
    health->px4.error_msg = "PX4 data stale";
  }

  auto jetson_age_ms = (now - jetson_stamp_).seconds() * 1000.0;
  const bool jetson_fresh =
    jetson_cache_.has_value() && jetson_age_ms < jetson_stale_timeout_ms_;
  if (jetson_fresh) {
    health->jetson = jetson_cache_.value();
  } else {
    health->jetson.error_code = 7;
    health->jetson.error_msg = "Jetson data stale";
  }

  auto nav2_age_ms = (now - nav2_stamp_).seconds() * 1000.0;
  if (nav2_cache_.has_value() && nav2_age_ms < nav2_stale_timeout_ms_) {
    health->nav2 = nav2_cache_.value();
  } else {
    health->nav2.available = false;
    health->nav2.navigating = false;
    health->nav2.localization_active = false;
    health->nav2.goal_status_label = "STALE";
    health->nav2.feedback_status = "stale";
    health->nav2.error_code = 8;
    health->nav2.error_msg = "Nav2 status stale";
  }

  // Legacy field name retained for wire compatibility.
  // The value represents the age/freshness of the latest map -> odom TF;
  // -1 when there is no transform, as before.
  const std::optional<float> slam_tf_age_ms = compute_slam_tf_age_ms();
  health->slam_latency_ms = slam_tf_age_ms.value_or(-1.0f);

  // Alert engine
  health->active_alerts = evaluate_alerts(*health);
  health->overall_health = derive_overall_health(health->active_alerts);

  // Readiness verdict, from the merged data above
  health->readiness = evaluate_readiness(*health, slam_tf_age_ms, jetson_fresh);

  pub_->publish(std::move(health));
}

std::optional<float> Aggregator::compute_slam_tf_age_ms()
{
  try {
    auto tf = tf_buffer_->lookupTransform(
      slam_frame_id_, slam_child_frame_id_, tf2::TimePointZero);
    auto stamp = rclcpp::Time(tf.header.stamp);
    auto age = (this->now() - stamp).seconds() * 1000.0;
    return static_cast<float>(age);
  } catch (const tf2::TransformException &) {
    return std::nullopt;  // map -> odom TF not available
  }
}

rover_monitor::msg::Readiness Aggregator::evaluate_readiness(
  const rover_monitor::msg::RoverHealth & health,
  const std::optional<float> & slam_tf_age_ms,
  bool jetson_fresh)
{
  const auto steady_now = std::chrono::steady_clock::now();

  readiness::Input input;
  input.config = readiness_config_;
  input.seconds_since_start = std::chrono::duration<double>(steady_now - start_time_).count();
  input.good_once = good_once_;

  // health.px4 is already the stale default (connected false) when the probe
  // went quiet, so old values cannot reach the verdict from here.
  input.px4.connected = health.px4.connected;
  input.px4.status_valid = health.px4.status_valid;
  input.px4.armed = health.px4.armed;
  input.px4.armable = health.px4.armable;
  input.px4.nav_state = health.px4.nav_state;
  input.px4.battery_valid = health.px4.battery_valid;
  input.px4.battery_voltage_v = health.px4.battery_voltage_v;
  input.px4.battery_remaining_pct = health.px4.battery_remaining_pct;
  input.px4.rc_connected = health.px4.rc_connected;
  input.px4.preflight_codes = health.px4.preflight_codes;

  input.tracking_camera.expected = !tracking_camera_id_.empty();
  for (const auto & cam : health.cameras) {
    if (cam.camera_id == depth_camera_id_) {
      input.depth_camera.connected = cam.connected;
      // "Delivering" is at least one frame in the probe's one-second window,
      // never a rate: under load the probe sees 7 of the camera's 30 frames
      // per second, and the stutter alert flaps on a healthy rover.
      input.depth_camera.colour_frames = cam.stream_fps > 0.0f;
      input.depth_camera.depth_frames = cam.depth_fps > 0.0f;
      input.depth_camera.brightness = cam.brightness;
    } else if (input.tracking_camera.expected && cam.camera_id == tracking_camera_id_) {
      // The tracking camera's picture stream is off by design; its motion
      // data and its odometry are what counts.
      input.tracking_camera.answering = cam.imu_active;
      input.tracking_camera.has_pose = cam.odom_active;
    }
  }

  input.map.tf_valid = slam_tf_age_ms.has_value();
  input.map.tf_age_ms = slam_tf_age_ms.value_or(0.0f);
  input.navigation_available = health.nav2.available;

  // "Existing alert conditions" (design D2): reuse the alerts decided above
  // instead of a second set of thresholds. Only on fresh computer data: the
  // stale placeholder reads 0 GB free, which raises JETSON_DISK_LOW, and the
  // operator must not be told the storage is full when it is not known.
  const auto has_alert = [&health](const char * alert) {
      return std::find(health.active_alerts.begin(), health.active_alerts.end(), alert) !=
             health.active_alerts.end();
    };
  input.computer_hot =
    jetson_fresh && (has_alert("JETSON_CPU_HOT") || has_alert("HW_THROTTLE_THERMAL"));
  input.disk_low = jetson_fresh && has_alert("JETSON_DISK_LOW");

  // The mode node repeats its status every 2 s; silence means it is gone.
  if (drive_mode_status_.valid &&
    std::chrono::duration<double>(steady_now - drive_mode_status_time_).count() <=
    drive_mode_stale_s_)
  {
    input.drive_mode = drive_mode_status_;
  }

  // The supervisor runs on the host and stamps its file with the wall clock.
  const int64_t now_epoch_s = std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  input.supervisor = readiness::load_supervisor_state(
    supervisor_state_file_, now_epoch_s, supervisor_stale_s_);

  const readiness::Result result = readiness::evaluate(input);
  good_once_.latch(result.good_now);

  rover_monitor::msg::Readiness msg;
  msg.state = readiness::to_string(result.state);
  msg.ready_to_arm = result.ready_to_arm;
  msg.items.reserve(result.items.size());
  for (const auto & item : result.items) {
    rover_monitor::msg::ReadinessItem out;
    out.code = item.code;
    out.severity = readiness::to_string(item.severity);
    out.part = item.part;
    out.message = item.message;
    out.action = item.action;
    out.healing = item.healing;
    msg.items.push_back(std::move(out));
  }
  msg.drive_mode = result.drive_mode;
  msg.drive_mode_state = result.drive_mode_state;
  msg.drive_mode_detail = result.drive_mode_detail;
  msg.supervisor_state = result.supervisor_state;
  msg.bench_mode = result.bench_mode;

  // One journal line per change of the verdict or of the reason an Arm would
  // be refused with (the first blocker); warnings may come and go unlogged.
  std::string summary = msg.state;
  if (!msg.items.empty() && msg.items.front().severity != "warning") {
    summary += " (" + msg.items.front().severity + " " + msg.items.front().code + ")";
  }
  if (summary != last_readiness_log_) {
    RCLCPP_INFO(this->get_logger(), "Readiness: %s", summary.c_str());
    last_readiness_log_ = summary;
  }

  return msg;
}

std::vector<std::string> Aggregator::evaluate_alerts(
  const rover_monitor::msg::RoverHealth & health)
{
  std::vector<std::string> alerts;

  // Camera alerts (check all cameras)
  for (const auto & cam : health.cameras) {
    std::string prefix = cam.camera_id.empty() ? "CAM" : cam.camera_id;
    if (!cam.connected) {
      alerts.push_back(prefix + "_DISCONNECTED");
    }
    // Same rule as CamProbe's error_code 2: only a required stream that is
    // flowing can stutter (stream_available is false for optional streams).
    // An optional stream such as the T265 fisheye (tracking_expect_stream
    // false) must not raise STUTTER just because its frames arrive slowly.
    if (cam.connected && cam.stream_available &&
      cam.frame_delta_ms > cam_stutter_delta_ms_)
    {
      alerts.push_back(prefix + "_STUTTER");
    }
    if (cam.connected &&
      cam.depth_quality_sampled < cam_depth_quality_warn_ &&
      cam.depth_quality_sampled >= 0.0f)
    {
      alerts.push_back(prefix + "_DEPTH_QUALITY");
    }
  }

  // PX4 alerts
  if (health.px4.heartbeat_age_ms > px4_heartbeat_error_ms_) {
    alerts.push_back("PX4_HEARTBEAT_LOST");
  }
  if (health.px4.battery_remaining_pct < px4_battery_error_pct_) {
    alerts.push_back("PX4_BATTERY_CRITICAL");
  } else if (health.px4.battery_remaining_pct < px4_battery_warn_pct_) {
    alerts.push_back("PX4_BATTERY_LOW");
  }

  // Jetson alerts
  if (health.jetson.temp_cpu_c > jetson_cpu_temp_error_c_) {
    alerts.push_back("JETSON_CPU_HOT");
  }
  if (health.jetson.is_thermal_throttled) {
    alerts.push_back("HW_THROTTLE_THERMAL");
  }
  if (health.jetson.is_power_throttled) {
    alerts.push_back("HW_THROTTLE_POWER");
  }
  if (health.jetson.ram_total_mb > 0 &&
    static_cast<float>(health.jetson.ram_used_mb) /
    static_cast<float>(health.jetson.ram_total_mb) > jetson_ram_warn_pct_)
  {
    alerts.push_back("JETSON_RAM_HIGH");
  }
  if (health.jetson.disk_free_gb >= 0.0f &&
    health.jetson.disk_free_gb < jetson_disk_error_gb_)
  {
    alerts.push_back("JETSON_DISK_LOW");
  }

  // SLAM alert
  if (health.slam_latency_ms > slam_latency_warn_ms_ && health.slam_latency_ms >= 0.0f) {
    alerts.push_back("SLAM_LATE");
  }

  // WiFi alert
  if (health.jetson.wifi_signal_dbm < wifi_signal_warn_dbm_ &&
    health.jetson.wifi_signal_dbm != 0.0f)
  {
    alerts.push_back("NET_DROP");
  }

  if (health.nav2.navigating && health.nav2.error_code != 0) {
    alerts.push_back("NAV2_GOAL_ERROR");
  }

  // Reverse driving is allowed with a reversible ESC, but forward is
  // preferred: a warning, not an error.
  if (reverse_watch_.active(steady_seconds())) {
    alerts.push_back("NAV2_REVERSING");
  }

  return alerts;
}

std::string Aggregator::derive_overall_health(const std::vector<std::string> & alerts)
{
  if (alerts.empty()) { return "OK"; }

  // ERROR-level alerts (suffix-matched for camera alerts with dynamic prefix)
  static const std::vector<std::string> error_suffixes = {
    "_DISCONNECTED", "_HEARTBEAT_LOST", "_BATTERY_CRITICAL",
    "_CPU_HOT", "_THROTTLE_THERMAL", "_THROTTLE_POWER",
    "_DISK_LOW"
  };

  for (const auto & alert : alerts) {
    for (const auto & suffix : error_suffixes) {
      if (alert.size() >= suffix.size() &&
        alert.compare(alert.size() - suffix.size(), suffix.size(), suffix) == 0)
      {
        return "ERROR";
      }
    }
  }
  return "WARN";
}

}  // namespace rover_monitor

RCLCPP_COMPONENTS_REGISTER_NODE(rover_monitor::Aggregator)
