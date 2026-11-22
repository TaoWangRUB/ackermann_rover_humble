#include "rover_monitor/px4_probe.hpp"
#include <rclcpp_components/register_node_macro.hpp>

#include <type_traits>
#include <vector>

namespace rover_monitor
{

namespace
{

// MESSAGE_VERSION of a PX4 message, 0 for a message that has none. Not every
// PX4 message is versioned (FailsafeFlags is not in this px4_msgs), and a
// message that gains a version later then gets its "_vN" name without a
// change here.
template<typename MessageT, typename = void>
struct Px4MessageVersion
{
  static constexpr uint32_t value = 0;
};

template<typename MessageT>
struct Px4MessageVersion<MessageT, std::void_t<decltype(MessageT::MESSAGE_VERSION)>>
{
  static constexpr uint32_t value = MessageT::MESSAGE_VERSION;
};

template<typename MessageT>
std::string versioned_px4_topic(const std::string & base_topic)
{
  if constexpr (Px4MessageVersion<MessageT>::value == 0) {
    return base_topic;
  }
  return base_topic + "_v" + std::to_string(Px4MessageVersion<MessageT>::value);
}

// Milliseconds since `then` on the steady clock.
double age_ms(std::chrono::steady_clock::time_point then)
{
  return std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - then).count();
}

}  // namespace

Px4Probe::Px4Probe(const rclcpp::NodeOptions & options)
: Node("px4_probe", options)
{
  cb_group_ = this->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);

  // Parameters
  this->declare_parameter(
    "probes.px4.vehicle_status_topic",
    versioned_px4_topic<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status"));
  this->declare_parameter(
    "probes.px4.battery_status_topic",
    versioned_px4_topic<px4_msgs::msg::BatteryStatus>("/fmu/out/battery_status"));
  this->declare_parameter(
    "probes.px4.heartbeat_topic",
    versioned_px4_topic<px4_msgs::msg::VehicleOdometry>("/fmu/out/vehicle_odometry"));
  this->declare_parameter(
    "probes.px4.failsafe_flags_topic",
    versioned_px4_topic<px4_msgs::msg::FailsafeFlags>("/fmu/out/failsafe_flags"));
  this->declare_parameter("probes.px4.heartbeat_timeout_ms", 1000);
  this->declare_parameter("probes.px4.xrce_disconnect_timeout_ms", 2000);
  // PX4 sends vehicle_status and failsafe_flags at least every 0.5 s and
  // battery_status once a second; these allow for several lost messages.
  this->declare_parameter("probes.px4.vehicle_status_timeout_ms", 3000);
  this->declare_parameter("probes.px4.battery_timeout_ms", 5000);
  this->declare_parameter("probes.px4.failsafe_flags_timeout_ms", 3000);

  heartbeat_timeout_ms_ = this->get_parameter("probes.px4.heartbeat_timeout_ms").as_int();
  xrce_disconnect_timeout_ms_ =
    this->get_parameter("probes.px4.xrce_disconnect_timeout_ms").as_int();
  vehicle_status_timeout_ms_ =
    this->get_parameter("probes.px4.vehicle_status_timeout_ms").as_int();
  battery_timeout_ms_ = this->get_parameter("probes.px4.battery_timeout_ms").as_int();
  failsafe_flags_timeout_ms_ =
    this->get_parameter("probes.px4.failsafe_flags_timeout_ms").as_int();

  auto vehicle_status_topic =
    this->get_parameter("probes.px4.vehicle_status_topic").as_string();
  auto battery_topic =
    this->get_parameter("probes.px4.battery_status_topic").as_string();
  auto heartbeat_topic =
    this->get_parameter("probes.px4.heartbeat_topic").as_string();
  auto failsafe_flags_topic =
    this->get_parameter("probes.px4.failsafe_flags_topic").as_string();

  // Publisher
  pub_ = this->create_publisher<rover_monitor::msg::Px4Status>("/monitor/px4", 1);

  // QoS for PX4 topics: best-effort, keep last
  rclcpp::QoS px4_qos(10);
  px4_qos.best_effort();

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;

  auto bind_vehicle_status = std::bind(&Px4Probe::on_vehicle_status, this, std::placeholders::_1);
  for (const auto & topic : std::vector<std::string>{
      vehicle_status_topic,
      "/fmu/out/vehicle_status",
      versioned_px4_topic<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status")}) {
    if (topic.empty()) {
      continue;
    }
    bool already_added = false;
    for (const auto & sub : vehicle_status_subs_) {
      if (sub->get_topic_name() == topic) {
        already_added = true;
        break;
      }
    }
    if (!already_added) {
      vehicle_status_subs_.push_back(this->create_subscription<px4_msgs::msg::VehicleStatus>(
        topic, px4_qos, bind_vehicle_status, sub_opts));
    }
  }

  auto bind_battery = std::bind(&Px4Probe::on_battery_status, this, std::placeholders::_1);
  for (const auto & topic : std::vector<std::string>{
      battery_topic,
      "/fmu/out/battery_status",
      versioned_px4_topic<px4_msgs::msg::BatteryStatus>("/fmu/out/battery_status")}) {
    if (topic.empty()) {
      continue;
    }
    bool already_added = false;
    for (const auto & sub : battery_subs_) {
      if (sub->get_topic_name() == topic) {
        already_added = true;
        break;
      }
    }
    if (!already_added) {
      battery_subs_.push_back(this->create_subscription<px4_msgs::msg::BatteryStatus>(
        topic, px4_qos, bind_battery, sub_opts));
    }
  }

  auto bind_heartbeat = std::bind(&Px4Probe::on_heartbeat, this, std::placeholders::_1);
  for (const auto & topic : std::vector<std::string>{
      heartbeat_topic,
      "/fmu/out/vehicle_odometry",
      versioned_px4_topic<px4_msgs::msg::VehicleOdometry>("/fmu/out/vehicle_odometry")}) {
    if (topic.empty()) {
      continue;
    }
    bool already_added = false;
    for (const auto & sub : heartbeat_subs_) {
      if (sub->get_topic_name() == topic) {
        already_added = true;
        break;
      }
    }
    if (!already_added) {
      heartbeat_subs_.push_back(this->create_subscription<px4_msgs::msg::VehicleOdometry>(
        topic, px4_qos, bind_heartbeat, sub_opts));
    }
  }

  // Failsafe flags: remote control state and the reasons behind a failed
  // pre-arm check. Same pattern as above: the configured name, the plain one
  // and the versioned one, each once.
  auto bind_failsafe_flags =
    std::bind(&Px4Probe::on_failsafe_flags, this, std::placeholders::_1);
  for (const auto & topic : std::vector<std::string>{
      failsafe_flags_topic,
      "/fmu/out/failsafe_flags",
      versioned_px4_topic<px4_msgs::msg::FailsafeFlags>("/fmu/out/failsafe_flags")}) {
    if (topic.empty()) {
      continue;
    }
    bool already_added = false;
    for (const auto & sub : failsafe_flags_subs_) {
      if (sub->get_topic_name() == topic) {
        already_added = true;
        break;
      }
    }
    if (!already_added) {
      failsafe_flags_subs_.push_back(this->create_subscription<px4_msgs::msg::FailsafeFlags>(
        topic, px4_qos, bind_failsafe_flags, sub_opts));
    }
  }

  last_heartbeat_stamp_ = this->now();
  last_any_msg_stamp_ = this->now();

  RCLCPP_INFO(this->get_logger(), "Px4Probe initialized");
}

void Px4Probe::on_vehicle_status(px4_msgs::msg::VehicleStatus::ConstSharedPtr msg)
{
  armed_ = (msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED);
  armable_ = msg->pre_flight_checks_pass;
  nav_state_ = msg->nav_state;
  nav_state_display_ = msg->nav_state_display;
  vehicle_status_time_ = std::chrono::steady_clock::now();
  has_vehicle_status_ = true;
  last_any_msg_stamp_ = this->now();
  has_any_msg_ = true;
  publish_status();
}

void Px4Probe::on_battery_status(px4_msgs::msg::BatteryStatus::ConstSharedPtr msg)
{
  battery_voltage_v_ = msg->voltage_v;
  battery_current_a_ = msg->current_a;
  battery_remaining_pct_ = msg->remaining * 100.0f;  // PX4 reports 0.0-1.0
  battery_time_ = std::chrono::steady_clock::now();
  has_battery_ = true;
  last_any_msg_stamp_ = this->now();
  has_any_msg_ = true;
  publish_status();
}

void Px4Probe::on_heartbeat(px4_msgs::msg::VehicleOdometry::ConstSharedPtr /*msg*/)
{
  last_heartbeat_stamp_ = this->now();
  last_any_msg_stamp_ = this->now();
  has_heartbeat_ = true;
  has_any_msg_ = true;
  publish_status();
}

void Px4Probe::on_failsafe_flags(px4_msgs::msg::FailsafeFlags::ConstSharedPtr msg)
{
  failsafe_flags_.mode_req_angular_velocity = msg->mode_req_angular_velocity;
  failsafe_flags_.mode_req_attitude = msg->mode_req_attitude;
  failsafe_flags_.mode_req_local_alt = msg->mode_req_local_alt;
  failsafe_flags_.mode_req_local_position = msg->mode_req_local_position;
  failsafe_flags_.mode_req_local_position_relaxed = msg->mode_req_local_position_relaxed;
  failsafe_flags_.mode_req_global_position = msg->mode_req_global_position;
  failsafe_flags_.mode_req_global_position_relaxed = msg->mode_req_global_position_relaxed;
  failsafe_flags_.mode_req_manual_control = msg->mode_req_manual_control;
  failsafe_flags_.mode_req_other = msg->mode_req_other;
  failsafe_flags_.angular_velocity_invalid = msg->angular_velocity_invalid;
  failsafe_flags_.attitude_invalid = msg->attitude_invalid;
  failsafe_flags_.local_altitude_invalid = msg->local_altitude_invalid;
  failsafe_flags_.local_position_invalid = msg->local_position_invalid;
  failsafe_flags_.local_position_invalid_relaxed = msg->local_position_invalid_relaxed;
  failsafe_flags_.global_position_invalid = msg->global_position_invalid;
  failsafe_flags_.global_position_invalid_relaxed = msg->global_position_invalid_relaxed;
  failsafe_flags_.manual_control_signal_lost = msg->manual_control_signal_lost;
  failsafe_flags_.battery_warning = msg->battery_warning;
  failsafe_flags_.battery_unhealthy = msg->battery_unhealthy;
  failsafe_flags_.fd_esc_arming_failure = msg->fd_esc_arming_failure;
  failsafe_flags_.fd_motor_failure = msg->fd_motor_failure;
  failsafe_flags_time_ = std::chrono::steady_clock::now();
  has_failsafe_flags_ = true;
  last_any_msg_stamp_ = this->now();
  has_any_msg_ = true;
  publish_status();
}

std::string Px4Probe::nav_state_to_label(uint8_t nav_state)
{
  switch (nav_state) {
    case 0: return "MANUAL";
    case 1: return "ALTCTL";
    case 2: return "POSCTL";
    case 3: return "AUTO_MISSION";
    case 4: return "AUTO_LOITER";
    case 5: return "AUTO_RTL";
    case 14: return "OFFBOARD";
    case 17: return "AUTO_TAKEOFF";
    case 18: return "AUTO_LAND";
    case 19: return "AUTO_FOLLOW_TARGET";
    case 20: return "AUTO_PRECLAND";
    case 21: return "ORBIT";
    case 22: return "AUTO_VTOL_TAKEOFF";
    case 23: return "EXTERNAL1";
    case 24: return "EXTERNAL2";
    case 25: return "EXTERNAL3";
    case 26: return "EXTERNAL4";
    case 27: return "EXTERNAL5";
    case 28: return "EXTERNAL6";
    case 29: return "EXTERNAL7";
    case 30: return "EXTERNAL8";
    default: return "UNKNOWN(" + std::to_string(nav_state) + ")";
  }
}

void Px4Probe::publish_status()
{
  auto status = std::make_unique<rover_monitor::msg::Px4Status>();

  auto heartbeat_age_ms = static_cast<int32_t>(
    (this->now() - last_heartbeat_stamp_).seconds() * 1000.0);
  auto any_msg_age_ms = static_cast<int32_t>(
    (this->now() - last_any_msg_stamp_).seconds() * 1000.0);

  bool connected = has_any_msg_ && (any_msg_age_ms < xrce_disconnect_timeout_ms_);

  status->connected = connected;
  status->armed = armed_;
  status->armable = armable_;
  // nav_state_display is the user-visible active mode in PX4. This is the
  // field that reflects custom/external modes instead of the internal fallback.
  status->nav_state = nav_state_display_;
  status->nav_state_label = nav_state_to_label(nav_state_display_);
  status->battery_voltage_v = battery_voltage_v_;
  status->battery_current_a = battery_current_a_;
  status->battery_remaining_pct = battery_remaining_pct_;
  status->heartbeat_age_ms = heartbeat_age_ms;

  // Inputs of the readiness verdict. Each one counts only while it is fresh.
  const bool status_fresh = has_vehicle_status_ &&
    age_ms(vehicle_status_time_) < vehicle_status_timeout_ms_;
  const bool flags_fresh = has_failsafe_flags_ &&
    age_ms(failsafe_flags_time_) < failsafe_flags_timeout_ms_;
  status->status_valid = status_fresh;
  status->battery_valid = has_battery_ && age_ms(battery_time_) < battery_timeout_ms_;
  // Without a remote control switched on, PX4 always reports the signal as
  // lost; that alone is no fault. Unknown (no flags) reads as not connected.
  status->rc_connected = flags_fresh && !failsafe_flags_.manual_control_signal_lost;
  // The mode_req_* masks are indexed with PX4's internal nav_state, the same
  // one its "pre-arm checks pass" bit refers to, not the displayed one.
  if (flags_fresh && status_fresh) {
    status->preflight_codes = preflight::select_preflight_codes(failsafe_flags_, nav_state_);
  }

  // Error code priority: heartbeat lost > XRCE disconnect > battery critical > battery low
  if (!has_any_msg_ || any_msg_age_ms >= xrce_disconnect_timeout_ms_) {
    status->error_code = 1;
    status->error_msg = "No recent PX4 DDS traffic";
  } else if (!has_heartbeat_ || heartbeat_age_ms >= heartbeat_timeout_ms_) {
    status->error_code = 1;
    status->error_msg = "PX4 uORB heartbeat lost";
  } else if (battery_remaining_pct_ < 20.0f) {
    status->error_code = 2;
    status->error_msg = "Battery critical — return to base";
  } else if (battery_remaining_pct_ < 40.0f) {
    status->error_code = 3;
    status->error_msg = "Battery low";
  } else {
    status->error_code = 0;
    status->error_msg = "";
  }

  status->timestamp = this->now().nanoseconds() / 1000000;
  pub_->publish(std::move(status));
}

}  // namespace rover_monitor

RCLCPP_COMPONENTS_REGISTER_NODE(rover_monitor::Px4Probe)
