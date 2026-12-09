#include "rover_monitor/telemetry_publisher.hpp"
#include <rclcpp_components/register_node_macro.hpp>

#include "rover_health.pb.h"

#include <cmath>
#include <chrono>
#include <csignal>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

namespace rover_monitor
{

// Map mode display name → ros2 run executable name (package: px4_bringup)
const std::unordered_map<std::string, std::string>
  TelemetryPublisher::kModeExecutableMap = {
    {"Rover Speed Steering", "rover_speed_steering_mode"},
    {"Rover Speed Attitude", "rover_speed_attitude_mode"},
    {"Rover Speed Rate", "rover_speed_rate_mode"},
    {"RoverManual", "rover_manual_mode"},
  };

namespace
{

template<typename MessageT>
std::string versioned_px4_topic(const std::string & base_topic)
{
  if constexpr (MessageT::MESSAGE_VERSION == 0) {
    return base_topic;
  }
  return base_topic + "_v" + std::to_string(MessageT::MESSAGE_VERSION);
}

double duration_to_seconds(const builtin_interfaces::msg::Duration & duration)
{
  return static_cast<double>(duration.sec) +
    static_cast<double>(duration.nanosec) / 1e9;
}

geometry_msgs::msg::Quaternion quaternion_from_yaw_deg(double yaw_deg)
{
  geometry_msgs::msg::Quaternion quaternion;
  const double yaw_rad = yaw_deg * M_PI / 180.0;
  quaternion.z = static_cast<double>(std::sin(yaw_rad * 0.5));
  quaternion.w = static_cast<double>(std::cos(yaw_rad * 0.5));
  return quaternion;
}

// The rover's host services stamp their files with the wall clock.
int64_t epoch_now_s()
{
  return std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

// A number that the YAML file may write as 15 or as 15.0.
double declare_number(rclcpp::Node & node, const std::string & name, double default_value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  const rclcpp::ParameterValue value =
    node.declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
    return value.get<double>();
  }
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    return static_cast<double>(value.get<int64_t>());
  }
  RCLCPP_ERROR(node.get_logger(), "Parameter %s is not a number: using %.1f",
    name.c_str(), default_value);
  return default_value;
}

}  // namespace

TelemetryPublisher::TelemetryPublisher(const rclcpp::NodeOptions & options)
: Node("telemetry_publisher", options)
{
  cb_group_ = this->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);

  // Parameters
  this->declare_parameter("publisher.broker_host", "192.168.1.100");
  this->declare_parameter("publisher.broker_port", 1883);
  this->declare_parameter("publisher.reconnect_delay_s", 5);
  this->declare_parameter("publisher.telemetry_qos", 0);
  this->declare_parameter("publisher.alert_qos", 1);
  this->declare_parameter("publisher.cmd_qos", 2);
  this->declare_parameter("publisher.client_id", "xavier_rover_01");
  this->declare_parameter("publisher.dedup_eviction_s", 30);
  this->declare_parameter("publisher.keep_alive_s", 15);
  this->declare_parameter("publisher.connect_timeout_s", 5);
  this->declare_parameter("publisher.heartbeat_interval_s", 1.0);
  this->declare_parameter("publisher.disarm_retry_period_s", 0.1);
  this->declare_parameter("publisher.disarm_timeout_s", 3.0);
  // EKF global origin, sent to PX4 because the rover has no GPS (see
  // send_ekf_origin). The default is the same point the SITL setup uses.
  this->declare_parameter("publisher.ekf_origin.auto_set", true);
  this->declare_parameter("publisher.ekf_origin.latitude_deg", 51.4934);
  this->declare_parameter("publisher.ekf_origin.longitude_deg", 7.4120);
  this->declare_parameter("publisher.ekf_origin.altitude_m", 100.0);
  this->declare_parameter("publisher.ekf_origin.retry_period_s", 2.0);
  this->declare_parameter("publisher.ekf_origin.timeout_s", 5.0);

  broker_host_ = this->get_parameter("publisher.broker_host").as_string();
  broker_port_ = this->get_parameter("publisher.broker_port").as_int();
  reconnect_delay_s_ = this->get_parameter("publisher.reconnect_delay_s").as_int();
  telemetry_qos_ = this->get_parameter("publisher.telemetry_qos").as_int();
  alert_qos_ = this->get_parameter("publisher.alert_qos").as_int();
  cmd_qos_ = this->get_parameter("publisher.cmd_qos").as_int();
  client_id_ = this->get_parameter("publisher.client_id").as_string();
  dedup_eviction_s_ = this->get_parameter("publisher.dedup_eviction_s").as_int();
  keep_alive_s_ = this->get_parameter("publisher.keep_alive_s").as_int();
  connect_timeout_s_ = this->get_parameter("publisher.connect_timeout_s").as_int();
  heartbeat_interval_s_ = this->get_parameter("publisher.heartbeat_interval_s").as_double();
  disarm_retry_period_s_ = this->get_parameter("publisher.disarm_retry_period_s").as_double();
  disarm_timeout_s_ = this->get_parameter("publisher.disarm_timeout_s").as_double();
  ekf_origin_auto_set_ = this->get_parameter("publisher.ekf_origin.auto_set").as_bool();
  ekf_origin_lat_deg_ = this->get_parameter("publisher.ekf_origin.latitude_deg").as_double();
  ekf_origin_lon_deg_ = this->get_parameter("publisher.ekf_origin.longitude_deg").as_double();
  ekf_origin_alt_m_ = static_cast<float>(
    this->get_parameter("publisher.ekf_origin.altitude_m").as_double());
  ekf_origin_retry_period_s_ =
    this->get_parameter("publisher.ekf_origin.retry_period_s").as_double();
  ekf_origin_timeout_s_ = this->get_parameter("publisher.ekf_origin.timeout_s").as_double();

  // Rover network (design D6): files shared with rover-network.service on the
  // host through /dev/shm. An empty path turns that part off.
  network_request_file_ = this->declare_parameter(
    "publisher.network.request_file", std::string("/dev/shm/rover_units/network.request"));
  network_state_file_ = this->declare_parameter(
    "publisher.network.state_file", std::string("/dev/shm/rover_units/network.state"));
  vehicle_state_file_ = this->declare_parameter(
    "publisher.network.vehicle_state_file", std::string("/dev/shm/rover_units/vehicle.state"));
  network_state_stale_s_ = declare_number(*this, "publisher.network.state_stale_s", 15.0);
  if (!std::isfinite(network_state_stale_s_) || network_state_stale_s_ <= 0.0) {
    RCLCPP_ERROR(this->get_logger(),
      "publisher.network.state_stale_s must be a number above 0: using 15");
    network_state_stale_s_ = 15.0;
  }
  RCLCPP_INFO(this->get_logger(),
    "Rover network: request file '%s', state file '%s' (stale after %.0f s), "
    "vehicle file '%s'", network_request_file_.c_str(), network_state_file_.c_str(),
    network_state_stale_s_, vehicle_state_file_.c_str());
  // The service treats the vehicle file as stale after 5 s (design D6); one
  // missed write must not get there.
  if (!vehicle_state_file_.empty() && heartbeat_interval_s_ > 2.5) {
    RCLCPP_WARN(this->get_logger(),
      "The vehicle file is rewritten only every %.1f s (publisher.heartbeat_interval_s): "
      "rover-network.service treats it as stale after 5 s", heartbeat_interval_s_);
  }
  start_time_ = std::chrono::steady_clock::now();

  // The ego view goes under rover/health/ so that every Control Center
  // subscription (rover/health/#) and the rover-hosted Control Center's
  // mirror bridge take it without a change. An empty topic turns it off.
  ego_topic_ = this->declare_parameter("publisher.ego_topic", std::string("rover/health/ego"));
  ego_costmap_topic_ = this->declare_parameter("publisher.ego_costmap_topic",
    std::string("rover/health/ego_costmap"));
  ego_semantic_map_topic_ = this->declare_parameter("publisher.ego_semantic_map_topic",
    std::string("rover/health/ego_semantic_map"));

  // ROS subscriber for health telemetry
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;

  health_sub_ = this->create_subscription<rover_monitor::msg::RoverHealth>(
    "/monitor/health", 1,
    std::bind(&TelemetryPublisher::on_health, this, std::placeholders::_1), sub_opts);

  if (!ego_topic_.empty()) {
    ego_sub_ = this->create_subscription<rover_monitor::msg::EgoState>(
      "/monitor/ego", 1,
      std::bind(&TelemetryPublisher::on_ego, this, std::placeholders::_1), sub_opts);
  }
  if (!ego_costmap_topic_.empty()) {
    ego_costmap_sub_ = this->create_subscription<rover_monitor::msg::EgoCostmap>(
      "/monitor/ego_costmap", 1,
      std::bind(&TelemetryPublisher::on_ego_costmap, this, std::placeholders::_1), sub_opts);
  }
  if (!ego_semantic_map_topic_.empty()) {
    ego_semantic_map_sub_ = this->create_subscription<rover_monitor::msg::EgoSemanticMap>(
      "/monitor/ego_semantic_map", 1,
      std::bind(&TelemetryPublisher::on_ego_semantic_map, this, std::placeholders::_1),
      sub_opts);
  }

  // PX4 vehicle command publisher
  vehicle_cmd_pub_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
    versioned_px4_topic<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command"), 10);

  // PX4 arming state, to confirm Disarm and E-STOP. Same topics and QoS as
  // px4_probe: the versioned name on current PX4, the plain one on older builds.
  rclcpp::QoS px4_status_qos(10);
  px4_status_qos.best_effort();
  std::vector<std::string> status_topics{
    versioned_px4_topic<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status")};
  if (status_topics.front() != "/fmu/out/vehicle_status") {
    status_topics.emplace_back("/fmu/out/vehicle_status");
  }
  for (const auto & topic : status_topics) {
    vehicle_status_subs_.push_back(
      this->create_subscription<px4_msgs::msg::VehicleStatus>(
        topic, px4_status_qos,
        std::bind(&TelemetryPublisher::on_vehicle_status, this, std::placeholders::_1),
        sub_opts));
  }

  // EKF2's answer to the EKF origin command (see send_ekf_origin).
  std::vector<std::string> ack_topics{
    versioned_px4_topic<px4_msgs::msg::VehicleCommandAck>("/fmu/out/vehicle_command_ack")};
  if (ack_topics.front() != "/fmu/out/vehicle_command_ack") {
    ack_topics.emplace_back("/fmu/out/vehicle_command_ack");
  }
  for (const auto & topic : ack_topics) {
    vehicle_command_ack_subs_.push_back(
      this->create_subscription<px4_msgs::msg::VehicleCommandAck>(
        topic, px4_status_qos,
        std::bind(&TelemetryPublisher::on_vehicle_command_ack, this, std::placeholders::_1),
        sub_opts));
  }

  // PX4 ext-component-registration snoop. The QoS matches the px4_ros2 lib's
  // own subscription so we co-exist with the rover_*_mode nodes.
  // Match PX4's publisher QoS: BEST_EFFORT + TRANSIENT_LOCAL with a deeper
  // history so we (a) catch concurrent registration replies even if there's
  // a brief DDS handshake gap and (b) inherit the last cached reply per
  // mode on subscription match (late-joiner safety). Depth 16 = 8 ext-mode
  // slots × 2 retries.
  //
  // Note: this is a best-effort fallback. The reliable path is the
  // /px4_modes/announce subscription below, populated by rover_*_mode_main
  // after their own registration succeeds.
  rclcpp::QoS register_reply_qos(rclcpp::KeepLast(16));
  register_reply_qos.best_effort().transient_local();
  register_reply_sub_ =
    this->create_subscription<px4_msgs::msg::RegisterExtComponentReply>(
      versioned_px4_topic<px4_msgs::msg::RegisterExtComponentReply>(
        "/fmu/out/register_ext_component_reply"),
      register_reply_qos,
      std::bind(&TelemetryPublisher::on_register_ext_component_reply, this,
        std::placeholders::_1),
      sub_opts);

  // Reliable secondary path. RELIABLE + TRANSIENT_LOCAL with depth 16 means
  // (a) every announcement is delivered (no best-effort drops), and
  // (b) a late-joining telemetry_publisher (e.g. monitor pane restart) sees
  // every cached announcement on subscription match. This is the path that
  // makes the snooper robust to PX4-reply timing edge cases.
  rclcpp::QoS announce_qos(rclcpp::KeepLast(16));
  announce_qos.reliable().transient_local();
  mode_announce_sub_ = this->create_subscription<std_msgs::msg::String>(
    "/px4_modes/announce", announce_qos,
    std::bind(&TelemetryPublisher::on_mode_announce, this,
      std::placeholders::_1),
    sub_opts);

  // E-stop twist publisher (zero velocity)
  twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    "/cmd_vel", 10);

  // Record-control bridge: MQTT rover/cmd/record -> /record/cmd (std_msgs/String).
  // Latched so a recorder pane that starts after the command still sees it.
  record_cmd_pub_ = this->create_publisher<std_msgs::msg::String>(
    "/record/cmd",
    rclcpp::QoS(1).transient_local().reliable());

  nav2_status_pub_ = this->create_publisher<rover_monitor::msg::Nav2Status>(
    "/monitor/nav2", 1);
  nav2_client_ = rclcpp_action::create_client<NavigateToPose>(
    this, "/navigate_to_pose", cb_group_);

  nav2_status_.goal_status_label = "IDLE";
  nav2_status_.feedback_status = "idle";

  nav2_status_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&TelemetryPublisher::on_nav2_status_timer, this), cb_group_);

  // Shadow subscribers — surface Nav2 goals initiated by RViz or the CLI
  // (when rover_monitor isn't the action client) so the RCC panel can still
  // render distance_remaining / ETA / terminal state.
  nav2_feedback_sub_ = this->create_subscription<NavigateToPoseFeedbackMsg>(
    "/navigate_to_pose/_action/feedback", rclcpp::QoS(10),
    std::bind(&TelemetryPublisher::on_nav2_action_feedback, this,
      std::placeholders::_1), sub_opts);
  nav2_status_sub_ = this->create_subscription<action_msgs::msg::GoalStatusArray>(
    "/navigate_to_pose/_action/status", rclcpp::QoS(10),
    std::bind(&TelemetryPublisher::on_nav2_action_status, this,
      std::placeholders::_1), sub_opts);

  // Dedup eviction timer (every 10s, clean entries older than dedup_eviction_s_)
  dedup_timer_ = this->create_wall_timer(
    std::chrono::seconds(10),
    [this]() {
      std::lock_guard<std::mutex> lock(dedup_mutex_);
      auto now = std::chrono::steady_clock::now();
      for (auto it = seen_cmds_.begin(); it != seen_cmds_.end(); ) {
        auto age = std::chrono::duration_cast<std::chrono::seconds>(
          now - it->second).count();
        if (age > dedup_eviction_s_) {
          it = seen_cmds_.erase(it);
        } else {
          ++it;
        }
      }
    }, cb_group_);

  // Command drain timer — moves commands from Paho thread queue to executor thread
  cmd_drain_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),
    [this]() {
      std::queue<PendingAck> acks;
      std::queue<PendingCmd> cmds;
      {
        std::lock_guard<std::mutex> lock(cmd_queue_mutex_);
        std::swap(acks, ack_queue_);
        std::swap(cmds, cmd_queue_);
      }
      // Send queued ACKs first (ACK_RECEIVED before dispatch)
      while (!acks.empty()) {
        auto & a = acks.front();
        send_ack(a.cmd_id, a.cmd_type, a.status, a.message);
        acks.pop();
      }
      // Then dispatch commands
      while (!cmds.empty()) {
        auto & c = cmds.front();
        dispatch_command(c.cmd_id, c.cmd_type, c.payload);
        cmds.pop();
      }
    }, cb_group_);

  // Disarm confirmation timer: re-sends the forced disarm while one is pending.
  disarm_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(disarm_retry_period_s_)),
    std::bind(&TelemetryPublisher::on_disarm_timer, this), cb_group_);

  // EKF origin: sends the origin while PX4 lacks it, times out CC requests.
  ekf_origin_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&TelemetryPublisher::on_ekf_origin_timer, this), cb_group_);
  RCLCPP_INFO(this->get_logger(),
    "EKF origin: %s, %.7f, %.7f, %.1f m (Control Center can change it)",
    ekf_origin_auto_set_ ? "auto-set" : "manual only",
    ekf_origin_lat_deg_, ekf_origin_lon_deg_, static_cast<double>(ekf_origin_alt_m_));

  // Periodic heartbeat timer — publishes cached health at a low rate for dashboards
  heartbeat_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(heartbeat_interval_s_)),
    std::bind(&TelemetryPublisher::on_heartbeat_timer, this), cb_group_);

  // MQTT client
  std::string broker_uri = "tcp://" + broker_host_ + ":" + std::to_string(broker_port_);
  mqtt_client_ = std::make_shared<mqtt::async_client>(broker_uri, client_id_);

  // Set MQTT message callback for inbound commands
  mqtt_client_->set_message_callback(
    [this](mqtt::const_message_ptr msg) {
      on_mqtt_message(msg);
    });

  // Set connected callback to subscribe to command topics on (re)connect
  mqtt_client_->set_connected_handler(
    [this](const std::string & /*cause*/) {
      mqtt_connected_ = true;
      RCLCPP_INFO(this->get_logger(), "MQTT (re)connected — subscribing to command topics");
      try {
        mqtt_client_->subscribe("rover/cmd/goal", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/arm", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/mode", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/estop", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/disarm", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/cancel_goal", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/drive", 0);  // QoS 0 for high-freq drive
        mqtt_client_->subscribe("rover/cmd/record", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/register_mode", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/unregister_mode", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/ekf_origin", cmd_qos_);
        mqtt_client_->subscribe("rover/cmd/network", cmd_qos_);
      } catch (const mqtt::exception & e) {
        RCLCPP_WARN(this->get_logger(), "MQTT subscribe failed: %s", e.what());
      }
    });

  mqtt_client_->set_connection_lost_handler(
    [this](const std::string & cause) {
      mqtt_connected_ = false;
      if (cause.empty()) {
        RCLCPP_WARN(this->get_logger(), "MQTT connection lost");
      } else {
        RCLCPP_WARN(this->get_logger(), "MQTT connection lost: %s", cause.c_str());
      }
    });

  // Initial connection
  connect_mqtt();

  RCLCPP_INFO(this->get_logger(), "TelemetryPublisher initialized (broker=%s)",
    broker_uri.c_str());
}

TelemetryPublisher::~TelemetryPublisher()
{
  try {
    if (mqtt_client_ && mqtt_client_->is_connected()) {
      mqtt_client_->disconnect()->wait();
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(this->get_logger(), "MQTT disconnect error: %s", e.what());
  }
}

void TelemetryPublisher::connect_mqtt()
{
  try {
    auto conn_opts = mqtt::connect_options_builder()
      .clean_session(true)
      .keep_alive_interval(std::chrono::seconds(keep_alive_s_))
      .connect_timeout(std::chrono::seconds(connect_timeout_s_))
      .automatic_reconnect(
        std::chrono::seconds(1),
        std::chrono::seconds(reconnect_delay_s_))
      .finalize();

    mqtt_client_->connect(conn_opts)->wait();
    mqtt_connected_ = true;
    RCLCPP_INFO(this->get_logger(), "MQTT connected");

    // Subscribe to command topics
    try {
      mqtt_client_->subscribe("rover/cmd/goal", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/arm", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/mode", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/estop", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/disarm", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/cancel_goal", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/drive", 0);  // QoS 0 for high-freq drive
      mqtt_client_->subscribe("rover/cmd/record", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/register_mode", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/unregister_mode", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/ekf_origin", cmd_qos_);
      mqtt_client_->subscribe("rover/cmd/network", cmd_qos_);
      RCLCPP_INFO(this->get_logger(), "Subscribed to rover/cmd/* topics (QoS %d)",
        cmd_qos_);
    } catch (const mqtt::exception & e) {
      RCLCPP_WARN(this->get_logger(), "MQTT command subscribe failed: %s", e.what());
    }

    // Cancel reconnect timer if active
    if (reconnect_timer_) {
      reconnect_timer_->cancel();
      reconnect_timer_.reset();
    }
  } catch (const mqtt::exception & e) {
    mqtt_connected_ = false;
    RCLCPP_WARN(this->get_logger(),
      "MQTT connection failed: %s — retrying in %ds", e.what(), reconnect_delay_s_);

    // Schedule reconnect
    if (!reconnect_timer_) {
      reconnect_timer_ = this->create_wall_timer(
        std::chrono::seconds(reconnect_delay_s_),
        [this]() { connect_mqtt(); }, cb_group_);
    }
  }
}

// --- Inbound command handling ---

void TelemetryPublisher::on_mqtt_message(mqtt::const_message_ptr mqtt_msg)
{
  const auto & topic = mqtt_msg->get_topic();
  const auto & payload = mqtt_msg->get_payload_str();

  // Deserialize Protobuf RoverCommand
  rover_monitor_proto::RoverCommand cmd;
  if (!cmd.ParseFromString(payload)) {
    RCLCPP_WARN(this->get_logger(), "Malformed RoverCommand on %s — dropped",
      topic.c_str());
    return;
  }

  const auto & cmd_id = cmd.cmd_id();
  if (cmd_id.empty()) {
    RCLCPP_WARN(this->get_logger(), "RoverCommand missing cmd_id — dropped");
    return;
  }

  // Dedup check
  if (is_duplicate(cmd_id)) {
    RCLCPP_DEBUG(this->get_logger(), "Duplicate cmd_id=%s — skipped", cmd_id.c_str());
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Received command: cmd_id=%s type=%d from=%s",
    cmd_id.c_str(), static_cast<int>(cmd.cmd_type()), cmd.issued_by().c_str());

  // Queue both ACK_RECEIVED and dispatch for the ROS executor thread.
  // Publishing MQTT from within the Paho message callback causes a deadlock
  // in the Paho C++ async client (the network thread blocks on itself).
  {
    std::lock_guard<std::mutex> lock(cmd_queue_mutex_);
    ack_queue_.push({cmd_id, static_cast<int>(cmd.cmd_type()),
      rover_monitor_proto::ACK_RECEIVED, "Command received"});
    cmd_queue_.push({cmd_id, static_cast<int>(cmd.cmd_type()), payload});
  }
}

bool TelemetryPublisher::is_duplicate(const std::string & cmd_id)
{
  std::lock_guard<std::mutex> lock(dedup_mutex_);
  auto it = seen_cmds_.find(cmd_id);
  if (it != seen_cmds_.end()) {
    return true;
  }
  seen_cmds_[cmd_id] = std::chrono::steady_clock::now();
  return false;
}

void TelemetryPublisher::dispatch_command(const std::string & cmd_id, int cmd_type,
  const std::string & payload)
{
  rover_monitor_proto::RoverCommand cmd;
  cmd.ParseFromString(payload);

  switch (cmd_type) {
    case rover_monitor_proto::CMD_NAV_GOAL:
      handle_nav_goal(cmd_id, payload);
      break;
    case rover_monitor_proto::CMD_ARM:
      handle_arm(cmd_id);
      break;
    case rover_monitor_proto::CMD_DISARM:
      handle_disarm(cmd_id);
      break;
    case rover_monitor_proto::CMD_SET_MODE:
      handle_set_mode(cmd_id, payload);
      break;
    case rover_monitor_proto::CMD_ESTOP:
      handle_estop(cmd_id);
      break;
    case rover_monitor_proto::CMD_CANCEL_GOAL:
      handle_cancel_goal(cmd_id);
      break;
    case rover_monitor_proto::CMD_DRIVE:
      handle_drive(cmd_id, payload);
      break;
    case rover_monitor_proto::CMD_RECORD:
      handle_record(cmd_id, payload);
      break;
    case rover_monitor_proto::CMD_REGISTER_MODE:
      handle_register_mode(cmd_id, payload);
      break;
    case rover_monitor_proto::CMD_UNREGISTER_MODE:
      handle_unregister_mode(cmd_id, payload);
      break;
    case rover_monitor_proto::CMD_SET_EKF_ORIGIN:
      handle_set_ekf_origin(cmd_id, payload);
      break;
    case rover_monitor_proto::CMD_SET_NETWORK_MODE:
      handle_set_network_mode(cmd_id, payload);
      break;
    default:
      RCLCPP_WARN(this->get_logger(), "Unknown command type %d for cmd_id=%s",
        cmd_type, cmd_id.c_str());
      send_ack(cmd_id, cmd_type, rover_monitor_proto::ACK_REJECTED,
        "Unknown command type");
      break;
  }
}

// PX4 refuses a plain disarm while it believes the vehicle is not landed (the
// rover logs "Takeoff detected" on arming). param2 = 21196 forces the disarm,
// which is what a ground rover's Disarm and E-STOP must always do.
static constexpr float kForceDisarmMagic = 21196.0f;
// vehicle_status arrives at ~2 Hz or faster; a longer gap means PX4 rebooted
// or the XRCE link dropped.
static constexpr auto kPx4StatusGap = std::chrono::seconds(3);

void TelemetryPublisher::handle_arm(const std::string & cmd_id)
{
  RCLCPP_INFO(this->get_logger(), "ARM command: cmd_id=%s", cmd_id.c_str());
  if (pending_disarm_) {
    send_ack(cmd_id, rover_monitor_proto::CMD_ARM, rover_monitor_proto::ACK_REJECTED,
      "Disarm in progress: arm again once PX4 has confirmed it");
    return;
  }
  estop_latched_ = false;
  publish_vehicle_command(
    px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
    1.0f);  // param1=1 -> arm
  send_ack(cmd_id, rover_monitor_proto::CMD_ARM,
    rover_monitor_proto::ACK_ACCEPTED, "Arm command sent to PX4");
}

void TelemetryPublisher::handle_disarm(const std::string & cmd_id)
{
  RCLCPP_INFO(this->get_logger(), "DISARM command: cmd_id=%s", cmd_id.c_str());
  start_disarm(cmd_id, rover_monitor_proto::CMD_DISARM);
}

void TelemetryPublisher::handle_estop(const std::string & cmd_id)
{
  RCLCPP_WARN(this->get_logger(), "E-STOP command: cmd_id=%s", cmd_id.c_str());
  estop_latched_ = true;
  start_disarm(cmd_id, rover_monitor_proto::CMD_ESTOP);
}

void TelemetryPublisher::start_disarm(const std::string & cmd_id, int cmd_type)
{
  // A request while one is pending joins it and gets the same answer. The
  // window is not restarted, so every request is answered within
  // disarm_timeout_s of the first, inside the Control Center's ACK timeout.
  if (!pending_disarm_) {
    pending_disarm_.emplace();
    pending_disarm_->started = std::chrono::steady_clock::now();
  }
  pending_disarm_->cmds.emplace_back(cmd_id, cmd_type);
  send_disarm_attempt();
}

void TelemetryPublisher::send_disarm_attempt()
{
  // Hold /cmd_vel at zero too, so RoverManual sends stop throttle even before
  // PX4 disarms.
  publish_zero_twist();
  publish_vehicle_command(
    px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
    0.0f, kForceDisarmMagic);  // param1=0 -> disarm, forced (see kForceDisarmMagic)
  ++pending_disarm_->sends;
}

void TelemetryPublisher::on_disarm_timer()
{
  if (!pending_disarm_) {
    return;
  }
  const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - pending_disarm_->started).count();
  // Only a status message received after the latest request counts.
  const bool fresh_status = px4_status_time_ > pending_disarm_->started;
  const std::string sent = std::to_string(pending_disarm_->sends) +
    (pending_disarm_->sends == 1 ? " disarm command sent" : " disarm commands sent");

  if (fresh_status && !px4_armed_) {
    finish_disarm(rover_monitor_proto::ACK_COMPLETED,
      "PX4 confirmed disarmed (" + sent + ", " + std::to_string(elapsed_ms) + " ms)");
    return;
  }
  const auto timeout_ms = static_cast<int64_t>(disarm_timeout_s_ * 1000.0);
  if (elapsed_ms >= timeout_ms) {
    finish_disarm(rover_monitor_proto::ACK_FAILED, fresh_status ?
      "PX4 still armed after " + std::to_string(timeout_ms) + " ms (" + sent + ")" :
      "No status from PX4 for " + std::to_string(timeout_ms) + " ms (" + sent +
      "): arming state unknown");
    return;
  }
  send_disarm_attempt();
}

void TelemetryPublisher::finish_disarm(int status, const std::string & message)
{
  if (status == rover_monitor_proto::ACK_COMPLETED) {
    RCLCPP_INFO(this->get_logger(), "Disarm confirmed: %s", message.c_str());
  } else {
    RCLCPP_ERROR(this->get_logger(), "Disarm NOT confirmed: %s", message.c_str());
  }
  for (const auto & [cmd_id, cmd_type] : pending_disarm_->cmds) {
    send_ack(cmd_id, cmd_type, status, message);
  }
  pending_disarm_.reset();
}

void TelemetryPublisher::on_vehicle_status(
  px4_msgs::msg::VehicleStatus::ConstSharedPtr msg)
{
  const auto now = std::chrono::steady_clock::now();
  // PX4 keeps the EKF origin until it reboots. A reboot (or a lost XRCE link)
  // shows up as a gap in vehicle_status; assume the origin is gone after one.
  if (ekf_origin_set_ && px4_status_time_.time_since_epoch().count() != 0 &&
    now - px4_status_time_ > kPx4StatusGap)
  {
    ekf_origin_set_ = false;
    RCLCPP_WARN(this->get_logger(),
      "PX4 vehicle_status resumed after a gap: re-sending the EKF origin");
  }
  px4_armed_ = msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
  px4_status_time_ = now;
}

void TelemetryPublisher::publish_zero_twist()
{
  auto twist = geometry_msgs::msg::TwistStamped();  // all velocities 0
  twist.header.stamp = this->now();
  twist.header.frame_id = "base_link";
  twist_pub_->publish(twist);
}

void TelemetryPublisher::handle_nav_goal(const std::string & cmd_id,
  const std::string & payload)
{
  rover_monitor_proto::RoverCommand cmd;
  cmd.ParseFromString(payload);

  if (!cmd.has_nav_goal()) {
    send_ack(cmd_id, rover_monitor_proto::CMD_NAV_GOAL,
      rover_monitor_proto::ACK_REJECTED, "Missing nav_goal field");
    return;
  }

  const auto & goal = cmd.nav_goal();
  // The ego view sends the frame it placed the goal in; the Navigation card
  // sends none and means "map".
  const std::string goal_frame = goal.frame_id().empty() ? std::string("map") : goal.frame_id();
  RCLCPP_INFO(this->get_logger(),
    "NAV_GOAL command: cmd_id=%s x=%.3f y=%.3f z=%.3f yaw=%.1f in %s",
    cmd_id.c_str(), goal.latitude(), goal.longitude(),
    goal.altitude(), goal.yaw_deg(), goal_frame.c_str());

  if (!nav2_client_->wait_for_action_server(std::chrono::seconds(1))) {
    {
      std::lock_guard<std::mutex> lock(nav2_mutex_);
      nav2_status_.available = false;
      nav2_status_.goal_status_label = "UNAVAILABLE";
      nav2_status_.feedback_status = "server_unavailable";
      nav2_status_.error_code = 1;
      nav2_status_.error_msg = "NavigateToPose action server unavailable";
    }
    publish_nav2_status();
    send_ack(cmd_id, rover_monitor_proto::CMD_NAV_GOAL,
      rover_monitor_proto::ACK_REJECTED,
      "Nav2 action server unavailable");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(nav2_mutex_);
    if (active_nav2_goal_handle_) {
      send_ack(cmd_id, rover_monitor_proto::CMD_NAV_GOAL,
        rover_monitor_proto::ACK_REJECTED,
        "Nav2 goal already active — cancel it first");
      return;
    }
  }

  NavigateToPose::Goal nav_goal;
  nav_goal.pose.header.stamp = this->now();
  nav_goal.pose.header.frame_id = goal_frame;
  nav_goal.pose.pose.position.x = goal.latitude();
  nav_goal.pose.pose.position.y = goal.longitude();
  nav_goal.pose.pose.position.z = goal.altitude();
  nav_goal.pose.pose.orientation = quaternion_from_yaw_deg(goal.yaw_deg());

  {
    std::lock_guard<std::mutex> lock(nav2_mutex_);
    nav2_status_.available = true;
    nav2_status_.navigating = false;
    nav2_status_.goal_status_label = "PENDING";
    nav2_status_.feedback_status = "pending";
    nav2_status_.distance_remaining_m = 0.0f;
    nav2_status_.eta_seconds = 0.0f;
    nav2_status_.navigation_time_s = 0.0f;
    nav2_status_.number_of_recoveries = 0;
    nav2_status_.number_of_poses_remaining = 0;
    nav2_status_.error_code = 0;
    nav2_status_.error_msg.clear();
  }
  publish_nav2_status();

  auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_goal_options.goal_response_callback =
    [this, cmd_id](NavigateToPoseGoalHandle::SharedPtr goal_handle) {
      if (!goal_handle) {
        {
          std::lock_guard<std::mutex> lock(nav2_mutex_);
          nav2_status_.navigating = false;
          nav2_status_.goal_status_label = "REJECTED";
          nav2_status_.feedback_status = "rejected";
          nav2_status_.error_code = 2;
          nav2_status_.error_msg = "Nav2 goal rejected";
        }
        publish_nav2_status();
        send_ack(cmd_id, rover_monitor_proto::CMD_NAV_GOAL,
          rover_monitor_proto::ACK_REJECTED, "Nav2 goal rejected");
        return;
      }

      {
        std::lock_guard<std::mutex> lock(nav2_mutex_);
        active_nav2_goal_handle_ = goal_handle;
        active_nav_goal_cmd_id_ = cmd_id;
        nav2_status_.navigating = true;
        nav2_status_.goal_status_label = "ACCEPTED";
        nav2_status_.feedback_status = "waiting_for_feedback";
        nav2_status_.error_code = 0;
        nav2_status_.error_msg.clear();
      }
      publish_nav2_status();
      send_ack(cmd_id, rover_monitor_proto::CMD_NAV_GOAL,
        rover_monitor_proto::ACK_ACCEPTED, "Nav2 goal accepted");
    };
  send_goal_options.feedback_callback =
    [this](NavigateToPoseGoalHandle::SharedPtr,
      const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
      {
        std::lock_guard<std::mutex> lock(nav2_mutex_);
        nav2_status_.available = true;
        nav2_status_.navigating = true;
        nav2_status_.goal_status_label = "EXECUTING";
        nav2_status_.feedback_status = "active";
        nav2_status_.distance_remaining_m = feedback->distance_remaining;
        nav2_status_.eta_seconds = static_cast<float>(
          duration_to_seconds(feedback->estimated_time_remaining));
        nav2_status_.navigation_time_s = static_cast<float>(
          duration_to_seconds(feedback->navigation_time));
        nav2_status_.number_of_recoveries = feedback->number_of_recoveries;
        nav2_status_.number_of_poses_remaining = 0;
        nav2_status_.error_code = 0;
        nav2_status_.error_msg.clear();
      }
      publish_nav2_status();
    };
  send_goal_options.result_callback =
    [this, cmd_id](const NavigateToPoseGoalHandle::WrappedResult & result) {
      int ack_status = rover_monitor_proto::ACK_FAILED;
      std::string ack_message = "Nav2 goal failed";
      std::string goal_status_label = "UNKNOWN";
      std::string feedback_status = "unknown";
      int error_code = 3;

      switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          ack_status = rover_monitor_proto::ACK_COMPLETED;
          ack_message = "Nav2 goal completed";
          goal_status_label = "SUCCEEDED";
          feedback_status = "succeeded";
          error_code = 0;
          break;
        case rclcpp_action::ResultCode::ABORTED:
          ack_status = rover_monitor_proto::ACK_FAILED;
          ack_message = "Nav2 goal aborted";
          goal_status_label = "ABORTED";
          feedback_status = "aborted";
          error_code = 4;
          break;
        case rclcpp_action::ResultCode::CANCELED:
          ack_status = rover_monitor_proto::ACK_COMPLETED;
          ack_message = "Nav2 goal canceled";
          goal_status_label = "CANCELED";
          feedback_status = "canceled";
          error_code = 0;
          break;
        default:
          break;
      }

      {
        std::lock_guard<std::mutex> lock(nav2_mutex_);
        active_nav2_goal_handle_.reset();
        active_nav_goal_cmd_id_.clear();
        nav2_status_.available = nav2_client_->action_server_is_ready();
        nav2_status_.navigating = false;
        nav2_status_.goal_status_label = goal_status_label;
        nav2_status_.feedback_status = feedback_status;
        nav2_status_.number_of_poses_remaining = 0;
        nav2_status_.error_code = error_code;
        nav2_status_.error_msg = error_code == 0 ? std::string() : ack_message;
      }
      publish_nav2_status();
      send_ack(cmd_id, rover_monitor_proto::CMD_NAV_GOAL,
        ack_status, ack_message);
    };

  nav2_client_->async_send_goal(nav_goal, send_goal_options);
}

void TelemetryPublisher::on_mode_announce(
  std_msgs::msg::String::ConstSharedPtr msg)
{
  // Format: "<mode name>:<nav_state>". Splits on the LAST colon so mode names
  // containing a colon (none today, but future-proof) still parse correctly.
  const auto & data = msg->data;
  auto sep = data.rfind(':');
  if (sep == std::string::npos || sep == 0 || sep + 1 >= data.size()) {
    RCLCPP_WARN(this->get_logger(),
      "Malformed /px4_modes/announce message: '%s'", data.c_str());
    return;
  }
  const std::string name = data.substr(0, sep);
  int nav_state = -1;
  try {
    nav_state = std::stoi(data.substr(sep + 1));
  } catch (const std::exception &) {
    RCLCPP_WARN(this->get_logger(),
      "Non-numeric nav_state in /px4_modes/announce: '%s'", data.c_str());
    return;
  }
  if (nav_state < 0 || nav_state > 255) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(mode_id_mutex_);
    mode_id_by_name_[name] = static_cast<int8_t>(nav_state);
  }
  RCLCPP_INFO(this->get_logger(),
    "PX4 mode announced: name='%s' nav_state=%d", name.c_str(), nav_state);
}

void TelemetryPublisher::on_register_ext_component_reply(
  px4_msgs::msg::RegisterExtComponentReply::ConstSharedPtr msg)
{
  if (!msg->success || msg->mode_id < 0) {
    return;  // failed registration or non-mode component (arming-check only)
  }

  // The name field is a fixed-size char array; the registering side null-
  // terminates the last byte. Build a std::string up to the first NUL.
  const char * raw = reinterpret_cast<const char *>(msg->name.data());
  const size_t max_len = msg->name.size();
  size_t len = 0;
  while (len < max_len && raw[len] != '\0') { ++len; }
  std::string name(raw, len);

  {
    std::lock_guard<std::mutex> lock(mode_id_mutex_);
    mode_id_by_name_[name] = msg->mode_id;
  }
  RCLCPP_INFO(this->get_logger(),
    "PX4 mode registered: name='%s' nav_state=%d",
    name.c_str(), static_cast<int>(msg->mode_id));
}

void TelemetryPublisher::handle_set_mode(const std::string & cmd_id,
  const std::string & payload)
{
  rover_monitor_proto::RoverCommand cmd;
  cmd.ParseFromString(payload);

  if (!cmd.has_set_mode()) {
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_MODE,
      rover_monitor_proto::ACK_REJECTED, "Missing set_mode field");
    return;
  }

  const auto & mode = cmd.set_mode().mode_name();
  RCLCPP_INFO(this->get_logger(), "SET_MODE command: cmd_id=%s mode=%s",
    cmd_id.c_str(), mode.c_str());

  // Poll briefly for nav_state — the mode process may still be registering
  // with PX4 after a recent (re)spawn. Up to 4 s (8 × 500 ms), staying
  // under the CC ACK timeout of 5 s.
  int8_t nav_state = -1;
  for (int attempt = 0; attempt < 8; ++attempt) {
    {
      std::lock_guard<std::mutex> lock(mode_id_mutex_);
      auto it = mode_id_by_name_.find(mode);
      if (it != mode_id_by_name_.end()) {
        nav_state = it->second;
        break;
      }
    }
    if (attempt == 0) {
      RCLCPP_INFO(this->get_logger(),
        "nav_state not yet cached for '%s', waiting...", mode.c_str());
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  if (nav_state < 0) {
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_MODE,
      rover_monitor_proto::ACK_REJECTED,
      "Mode '" + mode + "' not registered with PX4 (no nav_state cached)");
    return;
  }

  // VEHICLE_CMD_SET_NAV_STATE is the canonical path the px4_ros2 lib uses
  // to switch into a registered custom mode. param1 = nav_state ID.
  publish_vehicle_command(
    px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE,
    static_cast<float>(nav_state));

  send_ack(cmd_id, rover_monitor_proto::CMD_SET_MODE,
    rover_monitor_proto::ACK_ACCEPTED,
    "Mode change sent to PX4: " + mode + " (nav_state=" +
      std::to_string(static_cast<int>(nav_state)) + ")");
}

void TelemetryPublisher::handle_register_mode(const std::string & cmd_id,
  const std::string & payload)
{
  rover_monitor_proto::RoverCommand cmd;
  cmd.ParseFromString(payload);

  if (!cmd.has_register_mode()) {
    send_ack(cmd_id, rover_monitor_proto::CMD_REGISTER_MODE,
      rover_monitor_proto::ACK_REJECTED, "Missing register_mode field");
    return;
  }

  const auto & mode = cmd.register_mode().mode_name();
  RCLCPP_INFO(this->get_logger(), "REGISTER_MODE command: cmd_id=%s mode=%s",
    cmd_id.c_str(), mode.c_str());

  // Look up executable
  auto exe_it = kModeExecutableMap.find(mode);
  if (exe_it == kModeExecutableMap.end()) {
    send_ack(cmd_id, rover_monitor_proto::CMD_REGISTER_MODE,
      rover_monitor_proto::ACK_REJECTED,
      "Unknown mode name: '" + mode + "'");
    return;
  }

  // Check if already running (tracked PID or discoverable by exe name)
  const std::string & exe_name = exe_it->second;
  {
    std::lock_guard<std::mutex> lock(mode_proc_mutex_);
    auto it = mode_procs_.find(mode);
    if (it != mode_procs_.end() && ::kill(it->second, 0) == 0) {
      send_ack(cmd_id, rover_monitor_proto::CMD_REGISTER_MODE,
        rover_monitor_proto::ACK_REJECTED,
        "Mode '" + mode + "' already registered (pid=" +
          std::to_string(it->second) + ")");
      return;
    }
    // Clean stale entry
    mode_procs_.erase(mode);
  }

  // Check if a process with this exe name is already running (launched externally).
  // If found AND alive, adopt it. Otherwise fall through to fork/exec.
  {
    std::string pgrep_cmd = "pgrep -f 'px4_bringup.*" + exe_name + "' 2>/dev/null";
    FILE * fp = ::popen(pgrep_cmd.c_str(), "r");
    if (fp) {
      char buf[32];
      pid_t existing_pid = 0;
      if (::fgets(buf, sizeof(buf), fp) != nullptr) {
        existing_pid = std::atoi(buf);
      }
      ::pclose(fp);
      if (existing_pid > 0 && ::kill(existing_pid, 0) == 0) {
        // Process alive — adopt it
        {
          std::lock_guard<std::mutex> lock(mode_proc_mutex_);
          mode_procs_[mode] = existing_pid;
        }
        std::string detail = "Mode '" + mode + "' adopted (pid=" +
          std::to_string(existing_pid) + ")";
        {
          std::lock_guard<std::mutex> lock(mode_id_mutex_);
          auto nit = mode_id_by_name_.find(mode);
          if (nit != mode_id_by_name_.end()) {
            detail += ", nav_state=" +
              std::to_string(static_cast<int>(nit->second));
          }
        }
        send_ack(cmd_id, rover_monitor_proto::CMD_REGISTER_MODE,
          rover_monitor_proto::ACK_ACCEPTED, detail);
        return;
      }
    }
  }

  // Fork and exec: ros2 run px4_bringup <executable>
  pid_t pid = ::fork();
  if (pid < 0) {
    send_ack(cmd_id, rover_monitor_proto::CMD_REGISTER_MODE,
      rover_monitor_proto::ACK_FAILED,
      "fork() failed: " + std::string(strerror(errno)));
    return;
  }

  if (pid == 0) {
    // Child process — exec ros2 run
    // Detach from parent's process group so SIGTERM to parent doesn't cascade
    ::setsid();
    ::execlp("ros2", "ros2", "run", "px4_bringup", exe_name.c_str(), nullptr);
    // If execlp returns, it failed
    _exit(127);
  }

  // Parent process
  {
    std::lock_guard<std::mutex> lock(mode_proc_mutex_);
    mode_procs_[mode] = pid;
  }

  RCLCPP_INFO(this->get_logger(),
    "Spawned mode node: %s (exe=%s, pid=%d)",
    mode.c_str(), exe_name.c_str(), pid);

  send_ack(cmd_id, rover_monitor_proto::CMD_REGISTER_MODE,
    rover_monitor_proto::ACK_ACCEPTED,
    "Mode node spawned: " + mode + " (pid=" + std::to_string(pid) + ")");
}

void TelemetryPublisher::handle_unregister_mode(const std::string & cmd_id,
  const std::string & payload)
{
  rover_monitor_proto::RoverCommand cmd;
  cmd.ParseFromString(payload);

  if (!cmd.has_unregister_mode()) {
    send_ack(cmd_id, rover_monitor_proto::CMD_UNREGISTER_MODE,
      rover_monitor_proto::ACK_REJECTED, "Missing unregister_mode field");
    return;
  }

  const auto & mode = cmd.unregister_mode().mode_name();
  RCLCPP_INFO(this->get_logger(), "UNREGISTER_MODE command: cmd_id=%s mode=%s",
    cmd_id.c_str(), mode.c_str());

  pid_t pid = -1;
  {
    std::lock_guard<std::mutex> lock(mode_proc_mutex_);
    auto it = mode_procs_.find(mode);
    if (it != mode_procs_.end()) {
      pid = it->second;
      mode_procs_.erase(it);
    }
  }

  // If no tracked PID, try to discover by executable name
  if (pid <= 0) {
    auto exe_it = kModeExecutableMap.find(mode);
    if (exe_it != kModeExecutableMap.end()) {
      std::string pgrep_cmd = "pgrep -f 'px4_bringup.*" + exe_it->second + "' 2>/dev/null";
      FILE * fp = ::popen(pgrep_cmd.c_str(), "r");
      if (fp) {
        char buf[32];
        if (::fgets(buf, sizeof(buf), fp) != nullptr) {
          pid = std::atoi(buf);
        }
        ::pclose(fp);
      }
    }
  }

  if (pid <= 0) {
    send_ack(cmd_id, rover_monitor_proto::CMD_UNREGISTER_MODE,
      rover_monitor_proto::ACK_REJECTED,
      "Mode '" + mode + "' is not running (no process found)");
    return;
  }

  // Remove cached nav_state
  {
    std::lock_guard<std::mutex> lock(mode_id_mutex_);
    mode_id_by_name_.erase(mode);
  }

  // Send SIGTERM then wait briefly
  if (::kill(pid, SIGTERM) == 0) {
    RCLCPP_INFO(this->get_logger(),
      "Sent SIGTERM to mode node: %s (pid=%d)", mode.c_str(), pid);
    // Non-blocking waitpid to reap zombie (best effort)
    int status = 0;
    ::waitpid(pid, &status, WNOHANG);
  } else {
    RCLCPP_WARN(this->get_logger(),
      "kill(%d, SIGTERM) failed: %s", pid, strerror(errno));
  }

  send_ack(cmd_id, rover_monitor_proto::CMD_UNREGISTER_MODE,
    rover_monitor_proto::ACK_ACCEPTED,
    "Mode node terminated: " + mode + " (pid=" + std::to_string(pid) + ")");
}

void TelemetryPublisher::handle_cancel_goal(const std::string & cmd_id)
{
  RCLCPP_INFO(this->get_logger(), "CANCEL_GOAL command: cmd_id=%s", cmd_id.c_str());

  NavigateToPoseGoalHandle::SharedPtr goal_handle;
  {
    std::lock_guard<std::mutex> lock(nav2_mutex_);
    goal_handle = active_nav2_goal_handle_;
  }

  if (!goal_handle) {
    send_ack(cmd_id, rover_monitor_proto::CMD_CANCEL_GOAL,
      rover_monitor_proto::ACK_REJECTED,
      "No active Nav2 goal to cancel");
    return;
  }

  send_ack(cmd_id, rover_monitor_proto::CMD_CANCEL_GOAL,
    rover_monitor_proto::ACK_ACCEPTED,
    "Nav2 goal cancel requested");

  nav2_client_->async_cancel_goal(goal_handle,
    [this, cmd_id](auto cancel_response) {
      if (!cancel_response || cancel_response->goals_canceling.empty()) {
        send_ack(cmd_id, rover_monitor_proto::CMD_CANCEL_GOAL,
          rover_monitor_proto::ACK_FAILED,
          "Nav2 goal cancel rejected");
        return;
      }

      {
        std::lock_guard<std::mutex> lock(nav2_mutex_);
        nav2_status_.goal_status_label = "CANCELING";
        nav2_status_.feedback_status = "canceling";
      }
      publish_nav2_status();
      send_ack(cmd_id, rover_monitor_proto::CMD_CANCEL_GOAL,
        rover_monitor_proto::ACK_COMPLETED,
        "Nav2 goal cancel accepted");
    });
}

void TelemetryPublisher::handle_drive(const std::string & cmd_id,
  const std::string & payload)
{
  rover_monitor_proto::RoverCommand cmd;
  cmd.ParseFromString(payload);

  if (!cmd.has_drive()) {
    send_ack(cmd_id, rover_monitor_proto::CMD_DRIVE,
      rover_monitor_proto::ACK_REJECTED, "Missing drive field");
    return;
  }

  if (estop_latched_ || pending_disarm_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "Drive command ignored: %s", estop_latched_ ?
      "E-STOP is active (arm from the Control Center to drive again)" :
      "disarm in progress");
    return;
  }

  float speed = cmd.drive().speed_ms();
  float steering = cmd.drive().steering();

  auto twist = geometry_msgs::msg::TwistStamped();
  twist.header.stamp = this->now();
  twist.header.frame_id = "base_link";
  twist.twist.linear.x = speed;
  // The slider means wheel direction (positive = wheels left). RoverManual
  // reads angular.z as a turn rate and, with a reversible ESC, mirrors the
  // wheels when reversing; mirror here too so the slider keeps its meaning.
  twist.twist.angular.z = speed < 0.0f ? -steering : steering;
  twist_pub_->publish(twist);

  // No ACK for drive — high-frequency, fire-and-forget
}

void TelemetryPublisher::handle_record(const std::string & cmd_id,
  const std::string & payload)
{
  rover_monitor_proto::RoverCommand cmd;
  cmd.ParseFromString(payload);

  if (!cmd.has_record()) {
    send_ack(cmd_id, rover_monitor_proto::CMD_RECORD,
      rover_monitor_proto::ACK_REJECTED, "Missing record field");
    return;
  }

  const std::string & action = cmd.record().action();
  if (action != "start" && action != "stop" && action != "toggle") {
    send_ack(cmd_id, rover_monitor_proto::CMD_RECORD,
      rover_monitor_proto::ACK_REJECTED,
      "Record action must be start|stop|toggle");
    return;
  }

  std_msgs::msg::String out;
  out.data = action;
  record_cmd_pub_->publish(out);

  RCLCPP_INFO(this->get_logger(), "RECORD command: cmd_id=%s action=%s",
    cmd_id.c_str(), action.c_str());
  send_ack(cmd_id, rover_monitor_proto::CMD_RECORD,
    rover_monitor_proto::ACK_ACCEPTED,
    "Record action forwarded to /record/cmd");
}

void TelemetryPublisher::handle_set_ekf_origin(const std::string & cmd_id,
  const std::string & payload)
{
  rover_monitor_proto::RoverCommand cmd;
  cmd.ParseFromString(payload);
  if (!cmd.has_set_ekf_origin()) {
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_EKF_ORIGIN,
      rover_monitor_proto::ACK_REJECTED, "Missing set_ekf_origin field");
    return;
  }

  const auto & origin = cmd.set_ekf_origin();
  const double lat = origin.latitude_deg();
  const double lon = origin.longitude_deg();
  const float alt = origin.altitude_m();
  if (!std::isfinite(lat) || !std::isfinite(lon) || !std::isfinite(alt) ||
    lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0 ||
    alt < -500.0f || alt > 9000.0f)
  {
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_EKF_ORIGIN,
      rover_monitor_proto::ACK_REJECTED,
      "Origin out of range (lat -90..90, lon -180..180, alt -500..9000 m)");
    return;
  }

  // Moving the origin re-references PX4's global position; never while it drives.
  if (px4_armed_) {
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_EKF_ORIGIN,
      rover_monitor_proto::ACK_REJECTED, "Disarm before changing the EKF origin");
    return;
  }
  if (std::chrono::steady_clock::now() - px4_status_time_ > kPx4StatusGap) {
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_EKF_ORIGIN,
      rover_monitor_proto::ACK_REJECTED, "PX4 not connected");
    return;
  }

  if (!ekf_origin_cmd_id_.empty()) {
    send_ack(ekf_origin_cmd_id_, rover_monitor_proto::CMD_SET_EKF_ORIGIN,
      rover_monitor_proto::ACK_FAILED, "Replaced by a newer origin request");
  }

  RCLCPP_INFO(this->get_logger(),
    "SET_EKF_ORIGIN command: cmd_id=%s lat=%.7f lon=%.7f alt=%.1f m",
    cmd_id.c_str(), lat, lon, static_cast<double>(alt));
  ekf_origin_lat_deg_ = lat;
  ekf_origin_lon_deg_ = lon;
  ekf_origin_alt_m_ = alt;
  ekf_origin_set_ = false;
  ekf_origin_cmd_id_ = cmd_id;
  ekf_origin_cmd_started_ = std::chrono::steady_clock::now();
  send_ekf_origin();
  send_ack(cmd_id, rover_monitor_proto::CMD_SET_EKF_ORIGIN,
    rover_monitor_proto::ACK_ACCEPTED, "Origin sent to PX4, waiting for EKF2");
}

void TelemetryPublisher::send_ekf_origin()
{
  publish_vehicle_command(
    px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN,
    0.0f, 0.0f, ekf_origin_lat_deg_, ekf_origin_lon_deg_, ekf_origin_alt_m_);
  ekf_origin_last_send_ = std::chrono::steady_clock::now();
  RCLCPP_INFO(this->get_logger(), "Sent EKF origin to PX4: %.7f, %.7f, %.1f m",
    ekf_origin_lat_deg_, ekf_origin_lon_deg_, static_cast<double>(ekf_origin_alt_m_));
}

void TelemetryPublisher::on_ekf_origin_timer()
{
  const auto now = std::chrono::steady_clock::now();

  if (!ekf_origin_cmd_id_.empty() &&
    now - ekf_origin_cmd_started_ > std::chrono::duration<double>(ekf_origin_timeout_s_))
  {
    finish_ekf_origin_request(rover_monitor_proto::ACK_FAILED,
      "PX4 did not acknowledge the EKF origin");
  }

  const bool px4_connected = px4_status_time_.time_since_epoch().count() != 0 &&
    now - px4_status_time_ <= kPx4StatusGap;
  const bool wanted = ekf_origin_auto_set_ || !ekf_origin_cmd_id_.empty();
  if (ekf_origin_set_ || !wanted || !px4_connected || px4_armed_) {
    return;
  }
  if (now - ekf_origin_last_send_ >= std::chrono::duration<double>(ekf_origin_retry_period_s_)) {
    send_ekf_origin();
  }
}

void TelemetryPublisher::on_vehicle_command_ack(
  px4_msgs::msg::VehicleCommandAck::ConstSharedPtr msg)
{
  if (msg->command != px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN) {
    return;
  }
  if (msg->result == px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED) {
    if (!ekf_origin_set_) {
      RCLCPP_INFO(this->get_logger(), "PX4 accepted the EKF origin %.7f, %.7f, %.1f m",
        ekf_origin_lat_deg_, ekf_origin_lon_deg_, static_cast<double>(ekf_origin_alt_m_));
    }
    ekf_origin_set_ = true;
    finish_ekf_origin_request(rover_monitor_proto::ACK_COMPLETED,
      "PX4 accepted the EKF origin");
    return;
  }
  RCLCPP_WARN(this->get_logger(), "PX4 refused the EKF origin (result %u)",
    static_cast<unsigned>(msg->result));
  finish_ekf_origin_request(rover_monitor_proto::ACK_FAILED,
    "PX4 refused the EKF origin (result " + std::to_string(msg->result) + ")");
}

void TelemetryPublisher::finish_ekf_origin_request(int status, const std::string & message)
{
  if (ekf_origin_cmd_id_.empty()) {
    return;
  }
  send_ack(ekf_origin_cmd_id_, rover_monitor_proto::CMD_SET_EKF_ORIGIN, status, message);
  ekf_origin_cmd_id_.clear();
}

void TelemetryPublisher::handle_set_network_mode(const std::string & cmd_id,
  const std::string & payload)
{
  rover_monitor_proto::RoverCommand cmd;
  cmd.ParseFromString(payload);
  if (!cmd.has_set_network_mode()) {
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_NETWORK_MODE,
      rover_monitor_proto::ACK_REJECTED, "Missing set_network_mode field");
    return;
  }

  const std::string & mode = cmd.set_network_mode().mode();
  if (!network::is_valid_mode(mode)) {
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_NETWORK_MODE,
      rover_monitor_proto::ACK_REJECTED, network::unknown_mode_message(mode));
    return;
  }

  // A switch drops the page's connection, Disarm and E-STOP included, so never
  // while armed. What PX4 last reported counts: armed and then silent is still
  // armed. rover-network.service checks the vehicle file again (rule 8).
  if (px4_armed_) {
    const bool heard = px4_status_fresh(std::chrono::steady_clock::now());
    RCLCPP_WARN(this->get_logger(), "SET_NETWORK_MODE refused: cmd_id=%s mode=%s, PX4 %s",
      cmd_id.c_str(), mode.c_str(), heard ? "armed" : "armed when last heard, silent now");
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_NETWORK_MODE,
      rover_monitor_proto::ACK_REJECTED,
      heard ? network::kRefusedArmed : network::kRefusedArmedNoStatus);
    return;
  }

  // Without the service nobody picks the request up, and "accepted" would
  // promise a switch that never comes.
  const int64_t now_epoch_s = epoch_now_s();
  const std::optional<network::NetworkState> state =
    network::load_network_state(network_state_file_, now_epoch_s, network_state_stale_s_);
  if (!state) {
    RCLCPP_WARN(this->get_logger(),
      "SET_NETWORK_MODE refused: cmd_id=%s mode=%s, no fresh state in '%s'",
      cmd_id.c_str(), mode.c_str(), network_state_file_.c_str());
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_NETWORK_MODE,
      rover_monitor_proto::ACK_REJECTED, network::kRefusedNoService);
    return;
  }

  const std::string error = network::write_file_atomically(
    network_request_file_, network::format_request(cmd_id, mode, now_epoch_s));
  if (!error.empty()) {
    RCLCPP_ERROR(this->get_logger(), "SET_NETWORK_MODE failed: cmd_id=%s mode=%s: %s",
      cmd_id.c_str(), mode.c_str(), error.c_str());
    send_ack(cmd_id, rover_monitor_proto::CMD_SET_NETWORK_MODE,
      rover_monitor_proto::ACK_FAILED,
      "The request could not be handed to the rover's network service: " + error);
    return;
  }

  RCLCPP_INFO(this->get_logger(),
    "SET_NETWORK_MODE command: cmd_id=%s mode=%s (was mode=%s, active=%s): request in %s",
    cmd_id.c_str(), mode.c_str(), state->mode.c_str(), state->active.c_str(),
    network_request_file_.c_str());
  // The only answer: the page loses its connection during a switch and
  // follows the outcome in RoverHealth.network.
  send_ack(cmd_id, rover_monitor_proto::CMD_SET_NETWORK_MODE,
    rover_monitor_proto::ACK_ACCEPTED, network::accepted_message(mode, state));
}

bool TelemetryPublisher::px4_status_fresh(std::chrono::steady_clock::time_point now) const
{
  return px4_status_time_.time_since_epoch().count() != 0 &&
         now - px4_status_time_ <= kPx4StatusGap;
}

void TelemetryPublisher::write_vehicle_state()
{
  if (vehicle_state_file_.empty()) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  // Just after a start PX4 has not reported yet, and "armed=0" would be a
  // guess. The previous file stays until PX4 has had the time to report.
  if (px4_status_time_.time_since_epoch().count() == 0 && now - start_time_ < kPx4StatusGap) {
    return;
  }
  const std::string error = network::write_file_atomically(vehicle_state_file_,
    network::format_vehicle_state(epoch_now_s(), px4_armed_, px4_status_fresh(now)));
  if (error != vehicle_state_error_) {
    if (error.empty()) {
      RCLCPP_INFO(this->get_logger(), "Vehicle file %s is written again",
        vehicle_state_file_.c_str());
    } else {
      RCLCPP_WARN(this->get_logger(),
        "Vehicle file not written (%s): rover-network.service cannot tell whether the "
        "rover is armed", error.c_str());
    }
    vehicle_state_error_ = error;
  }
}

void TelemetryPublisher::read_network_state()
{
  network_state_ =
    network::load_network_state(network_state_file_, epoch_now_s(), network_state_stale_s_);
  std::string summary = "no fresh state, the page shows no network";
  if (network_state_) {
    summary = "mode=" + network_state_->mode + " active=" + network_state_->active +
      " ssid='" + network_state_->ssid + "' clients=" +
      std::to_string(network_state_->clients) + " last_result=" + network_state_->last_result;
  }
  if (summary != network_state_summary_) {
    RCLCPP_INFO(this->get_logger(), "Rover network (%s): %s",
      network_state_file_.c_str(), summary.c_str());
    network_state_summary_ = summary;
  }
}

void TelemetryPublisher::publish_vehicle_command(uint32_t command, float param1,
  float param2, double param5, double param6, float param7)
{
  auto msg = px4_msgs::msg::VehicleCommand();
  msg.timestamp = this->now().nanoseconds() / 1000;  // PX4 uses microseconds
  msg.command = command;
  msg.param1 = param1;
  msg.param2 = param2;
  msg.param5 = param5;
  msg.param6 = param6;
  msg.param7 = param7;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  vehicle_cmd_pub_->publish(msg);
}

void TelemetryPublisher::send_ack(const std::string & cmd_id, int cmd_type,
  int status, const std::string & message)
{
  if (!mqtt_connected_ || !mqtt_client_->is_connected()) {
    return;
  }

  rover_monitor_proto::CommandAck ack;
  ack.set_cmd_id(cmd_id);
  ack.set_cmd_type(static_cast<rover_monitor_proto::CommandType>(cmd_type));
  ack.set_status(static_cast<rover_monitor_proto::AckStatus>(status));
  ack.set_message(message);
  ack.set_timestamp(this->now().nanoseconds() / 1000000);

  std::string payload;
  ack.SerializeToString(&payload);

  try {
    mqtt_client_->publish("rover/cmd/ack", payload.data(), payload.size(),
      1, false);  // QoS 1 for ACKs
  } catch (const mqtt::exception & e) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "MQTT ACK publish failed: %s", e.what());
  }
}

// --- Outbound telemetry ---

std::string TelemetryPublisher::serialise_health(
  const rover_monitor::msg::RoverHealth & msg) const
{
  rover_monitor_proto::RoverHealth pb;
  pb.set_seq(msg.seq);
  pb.set_timestamp(msg.timestamp);
  pb.set_slam_latency_ms(msg.slam_latency_ms);
  pb.set_overall_health(msg.overall_health);
  for (const auto & alert : msg.active_alerts) {
    pb.add_active_alerts(alert);
  }

  // Cameras (repeated)
  for (const auto & cam_msg : msg.cameras) {
    auto * cam = pb.add_cameras();
    cam->set_camera_id(cam_msg.camera_id);
    cam->set_connected(cam_msg.connected);
    cam->set_frame_delta_ms(cam_msg.frame_delta_ms);
    cam->set_stream_fps(cam_msg.stream_fps);
    cam->set_stream_available(cam_msg.stream_available);
    cam->set_depth_fps(cam_msg.depth_fps);
    cam->set_depth_quality_sampled(cam_msg.depth_quality_sampled);
    cam->set_imu_active(cam_msg.imu_active);
    cam->set_odom_active(cam_msg.odom_active);
    cam->set_error_code(cam_msg.error_code);
    cam->set_error_msg(cam_msg.error_msg);
    cam->set_timestamp(cam_msg.timestamp);
    cam->set_brightness(cam_msg.brightness);
  }

  // PX4
  auto * px4 = pb.mutable_px4();
  px4->set_connected(msg.px4.connected);
  px4->set_armed(msg.px4.armed);
  px4->set_armable(msg.px4.armable);
  px4->set_nav_state(msg.px4.nav_state);
  px4->set_nav_state_label(msg.px4.nav_state_label);
  px4->set_battery_voltage_v(msg.px4.battery_voltage_v);
  px4->set_battery_current_a(msg.px4.battery_current_a);
  px4->set_battery_remaining_pct(msg.px4.battery_remaining_pct);
  px4->set_heartbeat_age_ms(msg.px4.heartbeat_age_ms);
  px4->set_error_code(msg.px4.error_code);
  px4->set_error_msg(msg.px4.error_msg);
  px4->set_timestamp(msg.px4.timestamp);
  px4->set_ekf_origin_set(ekf_origin_set_);
  px4->set_ekf_origin_lat_deg(ekf_origin_lat_deg_);
  px4->set_ekf_origin_lon_deg(ekf_origin_lon_deg_);
  px4->set_ekf_origin_alt_m(ekf_origin_alt_m_);
  px4->set_rc_connected(msg.px4.rc_connected);

  // Jetson
  auto * jetson = pb.mutable_jetson();
  for (const auto & cpu : msg.jetson.cpu_usage_pct) {
    jetson->add_cpu_usage_pct(cpu);
  }
  jetson->set_gpu_usage_pct(msg.jetson.gpu_usage_pct);
  jetson->set_ram_used_mb(msg.jetson.ram_used_mb);
  jetson->set_ram_total_mb(msg.jetson.ram_total_mb);
  jetson->set_swap_used_mb(msg.jetson.swap_used_mb);
  jetson->set_disk_free_gb(msg.jetson.disk_free_gb);
  jetson->set_temp_cpu_c(msg.jetson.temp_cpu_c);
  jetson->set_temp_gpu_c(msg.jetson.temp_gpu_c);
  jetson->set_temp_board_c(msg.jetson.temp_board_c);
  jetson->set_is_thermal_throttled(msg.jetson.is_thermal_throttled);
  jetson->set_is_power_throttled(msg.jetson.is_power_throttled);
  jetson->set_power_mode(msg.jetson.power_mode);
  jetson->set_wifi_signal_dbm(msg.jetson.wifi_signal_dbm);
  jetson->set_uptime_s(msg.jetson.uptime_s);
  jetson->set_error_code(msg.jetson.error_code);
  jetson->set_error_msg(msg.jetson.error_msg);
  jetson->set_timestamp(msg.jetson.timestamp);

  auto * nav2 = pb.mutable_nav2();
  nav2->set_available(msg.nav2.available);
  nav2->set_navigating(msg.nav2.navigating);
  nav2->set_localization_active(msg.nav2.localization_active);
  nav2->set_goal_status_label(msg.nav2.goal_status_label);
  nav2->set_feedback_status(msg.nav2.feedback_status);
  nav2->set_distance_remaining_m(msg.nav2.distance_remaining_m);
  nav2->set_eta_seconds(msg.nav2.eta_seconds);
  nav2->set_navigation_time_s(msg.nav2.navigation_time_s);
  nav2->set_number_of_recoveries(msg.nav2.number_of_recoveries);
  nav2->set_number_of_poses_remaining(msg.nav2.number_of_poses_remaining);
  nav2->set_error_code(msg.nav2.error_code);
  nav2->set_error_msg(msg.nav2.error_msg);
  nav2->set_timestamp(msg.nav2.timestamp);

  // Readiness verdict. A health message without one (empty state: it does not
  // come from this aggregator) is sent without the field, so that the Control
  // Center treats it like an older rover instead of as "never ready".
  if (!msg.readiness.state.empty()) {
    auto * readiness = pb.mutable_readiness();
    readiness->set_state(msg.readiness.state);
    readiness->set_ready_to_arm(msg.readiness.ready_to_arm);
    for (const auto & item_msg : msg.readiness.items) {
      auto * item = readiness->add_items();
      item->set_code(item_msg.code);
      item->set_severity(item_msg.severity);
      item->set_part(item_msg.part);
      item->set_message(item_msg.message);
      item->set_action(item_msg.action);
      item->set_healing(item_msg.healing);
    }
    readiness->set_drive_mode(msg.readiness.drive_mode);
    readiness->set_drive_mode_state(msg.readiness.drive_mode_state);
    readiness->set_drive_mode_detail(msg.readiness.drive_mode_detail);
    readiness->set_supervisor_state(msg.readiness.supervisor_state);
    readiness->set_bench_mode(msg.readiness.bench_mode);
  }

  // Rover network (design D6). Left out without a fresh state from
  // rover-network.service, so the Control Center can tell "no network
  // service" from a real state.
  if (network_state_) {
    const int32_t revert_in_s = network::revert_in_s(network_state_->revert_at, epoch_now_s());
    auto * network_status = pb.mutable_network();
    network_status->set_mode(network_state_->mode);
    network_status->set_active(network_state_->active);
    network_status->set_ssid(network_state_->ssid);
    network_status->set_address(network_state_->address);
    network_status->set_clients(network_state_->clients);
    network_status->set_detail(network_state_->detail);
    network_status->set_revert_in_s(revert_in_s);
    network_status->set_last_result(network_state_->last_result);
  }

  std::string payload;
  pb.SerializeToString(&payload);
  return payload;
}

void TelemetryPublisher::on_health(rover_monitor::msg::RoverHealth::ConstSharedPtr msg)
{
  // Always cache the latest health for the heartbeat timer
  latest_health_ = msg;
  update_nav2_localization_flag();

  // Alert edge detection: publish immediately when alerts change
  std::vector<std::string> current_alerts(msg->active_alerts.begin(),
    msg->active_alerts.end());

  if (current_alerts != prev_alerts_) {
    prev_alerts_ = current_alerts;

    mqtt_connected_ = mqtt_client_ && mqtt_client_->is_connected();
    if (!mqtt_connected_) { return; }

    std::string payload = serialise_health(*msg);
    try {
      // Alert state changed — publish with QoS 1 for reliable delivery
      mqtt_client_->publish("rover/alerts", payload.data(), payload.size(),
        alert_qos_, false);

      RCLCPP_INFO(this->get_logger(), "Alert state changed: %zu active alert(s)",
        current_alerts.size());
    } catch (const mqtt::exception & e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "MQTT alert publish failed: %s", e.what());
      mqtt_connected_ = false;
    }
  }
}

std::string TelemetryPublisher::serialise_ego(const rover_monitor::msg::EgoState & msg) const
{
  rover_monitor_proto::EgoState pb;
  pb.set_seq(msg.seq);
  pb.set_timestamp(msg.timestamp);
  pb.set_base_frame(msg.base_frame);

  pb.set_cmd_valid(msg.cmd_valid);
  pb.set_cmd_vx(msg.cmd_vx);
  pb.set_cmd_wz(msg.cmd_wz);
  pb.set_cmd_age_ms(msg.cmd_age_ms);
  pb.set_cmd_topic(msg.cmd_topic);

  pb.set_odom_valid(msg.odom_valid);
  pb.set_odom_vx(msg.odom_vx);
  pb.set_odom_vy(msg.odom_vy);
  pb.set_odom_wz(msg.odom_wz);
  pb.set_odom_age_ms(msg.odom_age_ms);
  pb.set_odom_topic(msg.odom_topic);

  pb.set_map_valid(msg.map_valid);
  pb.set_map_x(msg.map_x);
  pb.set_map_y(msg.map_y);
  pb.set_map_yaw(msg.map_yaw);

  auto copy_path = [](const rover_monitor::msg::EgoPath & in, rover_monitor_proto::EgoPath * out) {
      out->mutable_x()->Reserve(static_cast<int>(in.x.size()));
      out->mutable_y()->Reserve(static_cast<int>(in.y.size()));
      for (const float x : in.x) {out->add_x(x);}
      for (const float y : in.y) {out->add_y(y);}
      out->set_status(in.status);
      out->set_age_ms(in.age_ms);
      out->set_frame_id(in.frame_id);
    };
  copy_path(msg.global_plan, pb.mutable_global_plan());
  copy_path(msg.local_plan, pb.mutable_local_plan());

  pb.set_goal_valid(msg.goal_valid);
  pb.set_goal_x(msg.goal_x);
  pb.set_goal_y(msg.goal_y);
  pb.set_goal_yaw(msg.goal_yaw);

  // Left out until the probe has read the URDF: the page then draws a
  // placeholder instead of an outline it would have to guess.
  if (msg.geometry.valid) {
    auto * geometry = pb.mutable_geometry();
    geometry->set_robot_name(msg.geometry.robot_name);
    for (const auto & wheel_msg : msg.geometry.wheels) {
      auto * wheel = geometry->add_wheels();
      wheel->set_x(wheel_msg.x);
      wheel->set_y(wheel_msg.y);
      wheel->set_radius(wheel_msg.radius);
      wheel->set_width(wheel_msg.width);
      wheel->set_steerable(wheel_msg.steerable);
    }
    geometry->set_has_body(msg.geometry.has_body);
    geometry->set_body_min_x(msg.geometry.body_min_x);
    geometry->set_body_max_x(msg.geometry.body_max_x);
    geometry->set_body_min_y(msg.geometry.body_min_y);
    geometry->set_body_max_y(msg.geometry.body_max_y);
    geometry->set_wheelbase_m(msg.geometry.wheelbase_m);
    geometry->set_max_steer_rad(msg.geometry.max_steer_rad);
  }

  pb.set_costmap_pose_valid(msg.costmap_pose_valid);
  pb.set_costmap_frame(msg.costmap_frame);
  pb.set_costmap_x(msg.costmap_x);
  pb.set_costmap_y(msg.costmap_y);
  pb.set_costmap_yaw(msg.costmap_yaw);
  pb.set_odom_pose_valid(msg.odom_pose_valid);
  pb.set_odom_frame(msg.odom_frame);
  pb.set_odom_pose_x(msg.odom_pose_x);
  pb.set_odom_pose_y(msg.odom_pose_y);
  pb.set_odom_pose_yaw(msg.odom_pose_yaw);
  pb.set_semantic_map_pose_valid(msg.semantic_map_pose_valid);
  pb.set_semantic_map_frame(msg.semantic_map_frame);
  pb.set_semantic_map_id(msg.semantic_map_id);
  pb.set_semantic_map_x(msg.semantic_map_x);
  pb.set_semantic_map_y(msg.semantic_map_y);
  pb.set_semantic_map_yaw(msg.semantic_map_yaw);

  std::string payload;
  pb.SerializeToString(&payload);
  return payload;
}

std::string TelemetryPublisher::serialise_ego_semantic_map(
  const rover_monitor::msg::EgoSemanticMap & msg) const
{
  rover_monitor_proto::EgoSemanticMap pb;
  pb.set_id(msg.id);
  pb.set_timestamp(msg.timestamp);
  pb.set_source_topic(msg.source_topic);
  pb.set_frame_id(msg.frame_id);
  pb.mutable_shapes()->Reserve(static_cast<int>(msg.shapes.size()));
  for (const auto & shape_msg : msg.shapes) {
    auto * shape = pb.add_shapes();
    shape->set_kind(shape_msg.kind);
    shape->set_label(shape_msg.label);
    shape->set_rgb(shape_msg.rgb);
    shape->set_width(shape_msg.width);
    shape->mutable_xy()->Reserve(static_cast<int>(shape_msg.xy.size()));
    for (const float v : shape_msg.xy) {shape->add_xy(v);}
  }

  std::string payload;
  pb.SerializeToString(&payload);
  return payload;
}

void TelemetryPublisher::on_ego_semantic_map(
  rover_monitor::msg::EgoSemanticMap::ConstSharedPtr msg)
{
  mqtt_connected_ = mqtt_client_ && mqtt_client_->is_connected();
  if (!mqtt_connected_) { return; }

  const std::string payload = serialise_ego_semantic_map(*msg);
  try {
    mqtt_client_->publish(ego_semantic_map_topic_, payload.data(), payload.size(),
      telemetry_qos_, false);
  } catch (const mqtt::exception & e) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "MQTT ego semantic map publish failed: %s", e.what());
    mqtt_connected_ = false;
    return;
  }
  if (msg->id != ego_semantic_map_logged_id_) {
    ego_semantic_map_logged_id_ = msg->id;
    RCLCPP_INFO(this->get_logger(), "Semantic map %08x sent on %s: %zu outlines, %zu bytes",
      msg->id, ego_semantic_map_topic_.c_str(), msg->shapes.size(), payload.size());
  }
}

std::string TelemetryPublisher::serialise_ego_costmap(
  const rover_monitor::msg::EgoCostmap & msg) const
{
  rover_monitor_proto::EgoCostmap pb;
  pb.set_seq(msg.seq);
  pb.set_timestamp(msg.timestamp);
  pb.set_source_topic(msg.source_topic);
  pb.set_frame_id(msg.frame_id);
  pb.set_resolution(msg.resolution);
  pb.set_width(msg.width);
  pb.set_height(msg.height);
  pb.set_origin_x(msg.origin_x);
  pb.set_origin_y(msg.origin_y);
  pb.set_origin_yaw(msg.origin_yaw);
  pb.set_age_ms(msg.age_ms);
  pb.set_encoding(msg.encoding);
  pb.set_cells(msg.cells.data(), msg.cells.size());

  std::string payload;
  pb.SerializeToString(&payload);
  return payload;
}

void TelemetryPublisher::on_ego_costmap(rover_monitor::msg::EgoCostmap::ConstSharedPtr msg)
{
  mqtt_connected_ = mqtt_client_ && mqtt_client_->is_connected();
  if (!mqtt_connected_) { return; }

  const std::string payload = serialise_ego_costmap(*msg);
  try {
    mqtt_client_->publish(ego_costmap_topic_, payload.data(), payload.size(), telemetry_qos_,
      false);
  } catch (const mqtt::exception & e) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "MQTT ego costmap publish failed: %s", e.what());
    mqtt_connected_ = false;
  }
}

void TelemetryPublisher::on_ego(rover_monitor::msg::EgoState::ConstSharedPtr msg)
{
  mqtt_connected_ = mqtt_client_ && mqtt_client_->is_connected();
  if (!mqtt_connected_) { return; }

  const std::string payload = serialise_ego(*msg);
  try {
    mqtt_client_->publish(ego_topic_, payload.data(), payload.size(), telemetry_qos_, false);
  } catch (const mqtt::exception & e) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "MQTT ego publish failed: %s", e.what());
    mqtt_connected_ = false;
  }
}

void TelemetryPublisher::on_heartbeat_timer()
{
  // The rover network files wait neither for the broker nor for health data:
  // rover-network.service needs the armed state also while no page can reach
  // the rover, which is when the rover's own network matters most.
  write_vehicle_state();
  read_network_state();

  if (!latest_health_) { return; }

  mqtt_connected_ = mqtt_client_ && mqtt_client_->is_connected();
  if (!mqtt_connected_) { return; }

  std::string payload = serialise_health(*latest_health_);
  try {
    mqtt_client_->publish("rover/health/overall", payload.data(), payload.size(),
      telemetry_qos_, false);
  } catch (const mqtt::exception & e) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "MQTT heartbeat publish failed: %s", e.what());
    mqtt_connected_ = false;
  }
}

void TelemetryPublisher::update_nav2_localization_flag()
{
  std::lock_guard<std::mutex> lock(nav2_mutex_);
  nav2_status_.localization_active = latest_health_ && latest_health_->slam_latency_ms >= 0.0f;
}

void TelemetryPublisher::publish_nav2_status()
{
  rover_monitor::msg::Nav2Status nav2_status_msg;
  {
    std::lock_guard<std::mutex> lock(nav2_mutex_);
    nav2_status_.timestamp = this->now().nanoseconds() / 1000000;
    nav2_status_msg = nav2_status_;
  }
  nav2_status_pub_->publish(nav2_status_msg);
}

void TelemetryPublisher::on_nav2_status_timer()
{
  {
    std::lock_guard<std::mutex> lock(nav2_mutex_);
    nav2_status_.available = nav2_client_->action_server_is_ready();
    if (!nav2_status_.available && !nav2_status_.navigating) {
      nav2_status_.goal_status_label = "UNAVAILABLE";
      nav2_status_.feedback_status = "server_unavailable";
    } else if (nav2_status_.available && !nav2_status_.navigating &&
      (nav2_status_.goal_status_label.empty() || nav2_status_.goal_status_label == "UNAVAILABLE"))
    {
      nav2_status_.goal_status_label = "IDLE";
      nav2_status_.feedback_status = "idle";
      nav2_status_.error_code = 0;
      nav2_status_.error_msg.clear();
    }
    nav2_status_.localization_active = latest_health_ && latest_health_->slam_latency_ms >= 0.0f;
  }
  publish_nav2_status();
}

void TelemetryPublisher::on_nav2_action_feedback(
  NavigateToPoseFeedbackMsg::ConstSharedPtr msg)
{
  // Skip when the RCC path owns this goal — its callbacks already track it.
  {
    std::lock_guard<std::mutex> lock(nav2_mutex_);
    if (active_nav2_goal_handle_) {
      return;
    }
    external_goal_uuid_ = msg->goal_id.uuid;
    external_goal_active_ = true;

    nav2_status_.available = true;
    nav2_status_.navigating = true;
    nav2_status_.goal_status_label = "EXECUTING";
    nav2_status_.feedback_status = "external_goal";
    nav2_status_.distance_remaining_m = msg->feedback.distance_remaining;
    nav2_status_.eta_seconds = static_cast<float>(
      duration_to_seconds(msg->feedback.estimated_time_remaining));
    nav2_status_.navigation_time_s = static_cast<float>(
      duration_to_seconds(msg->feedback.navigation_time));
    nav2_status_.number_of_recoveries = msg->feedback.number_of_recoveries;
    nav2_status_.number_of_poses_remaining = 0;
    nav2_status_.error_code = 0;
    nav2_status_.error_msg.clear();
  }
  publish_nav2_status();
}

void TelemetryPublisher::on_nav2_action_status(
  action_msgs::msg::GoalStatusArray::ConstSharedPtr msg)
{
  using action_msgs::msg::GoalStatus;

  // publish_nav2_status() takes nav2_mutex_ itself, and std::mutex is not
  // recursive: update under the lock, publish after releasing it. Publishing
  // with the lock held deadlocked the whole monitor container as soon as a
  // goal sent from the CLI or RViz finished.
  {
    std::lock_guard<std::mutex> lock(nav2_mutex_);
    // RCC path owns its goal; don't interfere.
    if (active_nav2_goal_handle_ || !external_goal_active_) {
      return;
    }

    for (const auto & status : msg->status_list) {
      if (status.goal_info.goal_id.uuid != external_goal_uuid_) {
        continue;
      }
      const auto s = status.status;
      if (s == GoalStatus::STATUS_EXECUTING || s == GoalStatus::STATUS_ACCEPTED) {
        // Feedback callback handles the progressive updates.
        return;
      }
      if (s == GoalStatus::STATUS_CANCELING) {
        // Still active — don't clear external_goal_active_.
        nav2_status_.goal_status_label = "CANCELING";
        nav2_status_.feedback_status = "canceling";
        break;
      }

      std::string label;
      std::string feedback;
      int32_t error_code = 0;
      switch (s) {
        case GoalStatus::STATUS_SUCCEEDED:
          label = "SUCCEEDED"; feedback = "succeeded"; break;
        case GoalStatus::STATUS_CANCELED:
          label = "CANCELED";  feedback = "canceled";  break;
        case GoalStatus::STATUS_ABORTED:
          label = "ABORTED"; feedback = "aborted"; error_code = 4; break;
        default:
          label = "UNKNOWN"; feedback = "unknown"; error_code = 5; break;
      }

      nav2_status_.navigating = false;
      nav2_status_.goal_status_label = std::move(label);
      nav2_status_.feedback_status = std::move(feedback);
      nav2_status_.distance_remaining_m = 0.0f;
      nav2_status_.eta_seconds = 0.0f;
      nav2_status_.number_of_poses_remaining = 0;
      nav2_status_.error_code = error_code;
      nav2_status_.error_msg.clear();
      external_goal_active_ = false;
      external_goal_uuid_.fill(0);
      break;
    }
  }
  publish_nav2_status();
}

}  // namespace rover_monitor

RCLCPP_COMPONENTS_REGISTER_NODE(rover_monitor::TelemetryPublisher)
