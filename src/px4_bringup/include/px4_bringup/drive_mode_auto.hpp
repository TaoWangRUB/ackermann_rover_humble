// Copyright 2026, Tao Wang. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <px4_bringup/drive_mode_selector.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <utility>

namespace px4_bringup
{

// drive_mode_selector.hpp carries its own copies of these PX4 numbers so that
// it needs no ROS headers. They must be the numbers px4_msgs has.
static_assert(
  DriveModeSelector::kNavStateHold ==
  px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER, "Hold is not nav_state 4");
static_assert(
  DriveModeSelector::kNavStateExternalFirst ==
  px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL1, "External 1 is not nav_state 23");
static_assert(
  DriveModeSelector::kNavStateExternalLast ==
  px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL8, "External 8 is not nav_state 30");
static_assert(
  DriveModeSelector::kAckAccepted ==
  px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED, "ack result mismatch");
static_assert(
  DriveModeSelector::kAckTemporarilyRejected ==
  px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED,
  "ack result mismatch");
static_assert(
  DriveModeSelector::kAckDenied ==
  px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED, "ack result mismatch");
static_assert(
  DriveModeSelector::kAckUnsupported ==
  px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_UNSUPPORTED, "ack result mismatch");
static_assert(
  DriveModeSelector::kAckFailed ==
  px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_FAILED, "ack result mismatch");
static_assert(
  DriveModeSelector::kAckInProgress ==
  px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS, "ack result mismatch");
static_assert(
  DriveModeSelector::kAckCancelled ==
  px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_CANCELLED, "ack result mismatch");

// Everything here has a default that fits the rover. Tests change the topic
// names, so that nothing they publish can reach a real PX4 or the monitor,
// and the clock, so that they do not have to wait.
struct DriveModeAutoOptions
{
  // Put in front of the PX4 topic names, as in the px4_ros2 library:
  // "" gives "fmu/in/vehicle_command".
  std::string topic_namespace_prefix;
  // rover_monitor reads the state under this name.
  std::string status_topic{"/px4_modes/drive_mode_status"};
  // No vehicle_status for this long: PX4 is taken as gone and the session
  // starts over. The remote control state is forgotten after the same time
  // without failsafe_flags.
  double status_timeout_s{2.0};
  // How often to check that vehicle_status still arrives.
  std::chrono::milliseconds watch_period{500};
  // The status is published on change and at this period.
  std::chrono::milliseconds status_period{2000};
  // Monotonic time in seconds. Empty: the steady clock.
  std::function<double()> clock;
  // Called after every evaluation of the rules, with the decision and whether
  // it was made for a vehicle_status that just arrived. Tests watch this.
  std::function<void(const DriveModeDecision &, bool)> on_evaluated;
};

// Lets a registered mode select itself in PX4 (design D1 of
// openspec/changes/add-appliance-mode). While PX4 is disarmed and in Hold it
// sends VEHICLE_CMD_SET_NAV_STATE with the mode's own id: the command the
// Control Center's Activate button sends through rover_monitor. It never
// arms, and it sends nothing while PX4 is armed. The rules are in
// drive_mode_selector.hpp.
//
// The rules run for every vehicle_status, which PX4 sends at least every
// 0.5 s, so a command always answers the newest message. A timer every 0.5 s
// notices when vehicle_status stops.
//
// Parameters, read from the node:
//   auto_activate                      (bool,   default false)
//   auto_activate_retry_period_s       (double, default 2.0)
//   auto_activate_max_attempts         (int,    default 10)
//   auto_activate_slow_retry_period_s  (double, default 10.0)
//
// With auto_activate false it only publishes the state "off": no
// subscription and no command publisher are created.
//
// What it is doing goes out on /px4_modes/drive_mode_status as
//   mode=RoverManual;nav_state=23;state=selecting;detail=attempt 2
// RELIABLE + TRANSIENT_LOCAL, depth 1, on change and every 2 s.
//
// It needs a mode id and a name, not a px4_ros2::ModeBase, so it can be
// tested against fake PX4 topics. Like the px4_ros2 library it expects a
// single-threaded executor.
class DriveModeAuto
{
public:
  DriveModeAuto(
    rclcpp::Node & node, const std::string & mode_name, uint8_t mode_id,
    DriveModeAutoOptions options = DriveModeAutoOptions())
  : logger_(node.get_logger()),
    node_clock_(node.get_clock()),
    mode_name_(mode_name),
    mode_id_(mode_id),
    options_(std::move(options)),
    requested_config_(readConfig(node, mode_id)),
    selector_(requested_config_)
  {
    if (!options_.clock) {
      options_.clock = [] {
          return std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        };
    }

    status_pub_ = node.create_publisher<std_msgs::msg::String>(
      options_.status_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());

    const DriveModeSelectorConfig & config = selector_.config();
    if (!config.enabled) {
      // One latched "off" tells rover_monitor that this mode will not select
      // itself. Nothing else is created, so the node behaves as it did before
      // this class existed.
      report(selector_.update(DriveModeInputs(), options_.clock()));
      // Repeated like every other state: rover_monitor drops a status it has
      // not heard for a few seconds, so that a mode node that died does not
      // leave its last word behind.
      status_timer_ = node.create_wall_timer(
        options_.status_period, [this] {guarded("status timer", [this] {publishStatus();});});
      return;
    }

    if (config.retry_period_s != requested_config_.retry_period_s ||
      config.max_attempts != requested_config_.max_attempts ||
      config.slow_retry_period_s != requested_config_.slow_retry_period_s)
    {
      RCLCPP_WARN(
        logger_,
        "auto_activate parameters out of range, using retry period %.1f s, %d attempts, "
        "slow retry period %.1f s",
        config.retry_period_s, config.max_attempts, config.slow_retry_period_s);
    }

    const std::string & prefix = options_.topic_namespace_prefix;
    command_pub_ = node.create_publisher<px4_msgs::msg::VehicleCommand>(
      px4TopicName<px4_msgs::msg::VehicleCommand>(prefix, "fmu/in/vehicle_command"), 10);

    // Depth 1: a decision is only ever made on the newest vehicle_status,
    // never on one that waited in a queue while PX4 was armed in between.
    const rclcpp::QoS latest_only = rclcpp::QoS(1).best_effort();
    vehicle_status_sub_ = node.create_subscription<px4_msgs::msg::VehicleStatus>(
      px4TopicName<px4_msgs::msg::VehicleStatus>(prefix, "fmu/out/vehicle_status"), latest_only,
      [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr msg) {
        guarded("vehicle_status", [this, &msg] {onVehicleStatus(*msg);});
      });
    failsafe_flags_sub_ = node.create_subscription<px4_msgs::msg::FailsafeFlags>(
      px4TopicName<px4_msgs::msg::FailsafeFlags>(prefix, "fmu/out/failsafe_flags"), latest_only,
      [this](px4_msgs::msg::FailsafeFlags::ConstSharedPtr msg) {
        guarded("failsafe_flags", [this, &msg] {onFailsafeFlags(*msg);});
      });
    command_ack_sub_ = node.create_subscription<px4_msgs::msg::VehicleCommandAck>(
      px4TopicName<px4_msgs::msg::VehicleCommandAck>(prefix, "fmu/out/vehicle_command_ack"),
      rclcpp::QoS(10).best_effort(),
      [this](px4_msgs::msg::VehicleCommandAck::ConstSharedPtr msg) {
        guarded("vehicle_command_ack", [this, &msg] {onCommandAck(*msg);});
      });

    watch_timer_ = node.create_wall_timer(
      options_.watch_period, [this] {guarded("watch timer", [this] {onWatchTimer();});});
    status_timer_ = node.create_wall_timer(
      options_.status_period, [this] {guarded("status timer", [this] {publishStatus();});});

    RCLCPP_INFO(
      logger_,
      "Automatic selection of mode '%s' (nav_state %d) is on: a request every %.1f s while "
      "PX4 is disarmed and in Hold, every %.1f s after %d requests without effect",
      mode_name_.c_str(), static_cast<int>(mode_id_), config.retry_period_s,
      config.slow_retry_period_s, config.max_attempts);

    // "waiting" until the first vehicle_status arrives.
    evaluate(false);
  }

  // The callbacks hold a pointer to this object.
  DriveModeAuto(const DriveModeAuto &) = delete;
  DriveModeAuto & operator=(const DriveModeAuto &) = delete;

  // The last status string that was published.
  const std::string & statusText() const {return status_text_;}

private:
  // The system and component ids rover_monitor's telemetry_publisher uses
  // for its commands to PX4. PX4 addresses its ack to the source ids.
  static constexpr uint8_t kSystemId = 1;
  static constexpr uint8_t kComponentId = 1;

  static DriveModeSelectorConfig readConfig(rclcpp::Node & node, uint8_t mode_id)
  {
    DriveModeSelectorConfig config;
    config.own_mode_id = mode_id;

    if (!node.has_parameter("auto_activate")) {
      node.declare_parameter("auto_activate", config.enabled);
    }
    config.enabled = node.get_parameter("auto_activate").as_bool();

    if (!node.has_parameter("auto_activate_retry_period_s")) {
      node.declare_parameter("auto_activate_retry_period_s", config.retry_period_s);
    }
    config.retry_period_s = node.get_parameter("auto_activate_retry_period_s").as_double();

    if (!node.has_parameter("auto_activate_max_attempts")) {
      node.declare_parameter("auto_activate_max_attempts", config.max_attempts);
    }
    config.max_attempts = static_cast<int>(std::clamp<int64_t>(
        node.get_parameter("auto_activate_max_attempts").as_int(), 0, 1000000));

    if (!node.has_parameter("auto_activate_slow_retry_period_s")) {
      node.declare_parameter("auto_activate_slow_retry_period_s", config.slow_retry_period_s);
    }
    config.slow_retry_period_s =
      node.get_parameter("auto_activate_slow_retry_period_s").as_double();

    return config;
  }

  // The versioned name ("fmu/out/vehicle_status_v2"), built like the px4_ros2
  // library builds it for the mode itself. Only the versioned name: PX4 adds
  // the version whenever it is not 0, so a message under the plain name comes
  // from a PX4 whose message differs from this px4_msgs, and reading
  // arming_state out of it could go wrong. Such a PX4 cannot register the
  // mode anyway.
  template<typename MessageT>
  static std::string px4TopicName(const std::string & prefix, const std::string & base)
  {
    return prefix + base + px4_ros2::getMessageNameVersion<MessageT>();
  }

  // An error in here must not end the node: it is the node that drives the
  // rover.
  template<typename BodyT>
  void guarded(const char * what, BodyT && body)
  {
    try {
      body();
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        logger_, steady_clock_, 10000, "Automatic drive mode: %s failed: %s", what, e.what());
    }
  }

  void onVehicleStatus(const px4_msgs::msg::VehicleStatus & msg)
  {
    // The watch timer looks only every watch_period, so a gap can end before
    // it has noticed it. A gap is a gap all the same: PX4 or the link to it
    // may have restarted, and the session starts over before this message is
    // looked at.
    if (have_status_ && options_.clock() - last_status_s_ > options_.status_timeout_s) {
      evaluate(false);
    }

    // Anything but an explicit "disarmed" counts as armed, so a value this
    // code does not know can never lead to a command.
    armed_ = msg.arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    nav_state_ = msg.nav_state;
    have_status_ = true;
    last_status_s_ = options_.clock();
    evaluate(true);
  }

  void onFailsafeFlags(const px4_msgs::msg::FailsafeFlags & msg)
  {
    rc_connected_ = !msg.manual_control_signal_lost;
    have_rc_state_ = true;
    last_rc_state_s_ = options_.clock();
  }

  void onCommandAck(const px4_msgs::msg::VehicleCommandAck & msg)
  {
    if (msg.command != px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE ||
      msg.target_system != kSystemId || msg.target_component != kComponentId)
    {
      return;
    }
    selector_.onCommandAck(msg.result, options_.clock());
  }

  void onWatchTimer()
  {
    // The rules run when a vehicle_status arrives, which PX4 sends at least
    // every 0.5 s. Here only its absence is noticed, which never leads to a
    // command.
    if (!have_status_ || options_.clock() - last_status_s_ > options_.status_timeout_s) {
      evaluate(false);
    }
  }

  // on_new_status: called for a vehicle_status message that just arrived.
  // Only then can a command be sent, so every command answers a message
  // that says "disarmed and in Hold" and not an older picture of PX4.
  void evaluate(bool on_new_status)
  {
    const double now_s = options_.clock();

    DriveModeInputs in;
    in.px4_data_fresh = on_new_status;
    in.armed = armed_;
    in.nav_state = nav_state_;
    in.rc_state_known =
      have_rc_state_ && now_s - last_rc_state_s_ <= options_.status_timeout_s;
    in.rc_connected = rc_connected_;

    const DriveModeDecision decision = selector_.update(in, now_s);
    if (decision.send) {
      requestOwnMode(on_new_status);
    }
    report(decision);
    if (options_.on_evaluated) {
      options_.on_evaluated(decision, on_new_status);
    }
  }

  // The one place where a command leaves this node.
  void requestOwnMode(bool on_new_status)
  {
    // The selector has decided already. This repeats, against the message
    // being handled, what must hold before anything is sent to a real rover.
    const bool safe = on_new_status && have_status_ && !armed_ &&
      nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER &&
      mode_id_ >= px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL1 &&
      mode_id_ <= px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL8;
    if (!safe || !command_pub_) {
      RCLCPP_ERROR_THROTTLE(
        logger_, steady_clock_, 10000,
        "Automatic drive mode: request for mode '%s' held back by the last check "
        "(new status %d, armed %d, nav_state %d, mode id %d)",
        mode_name_.c_str(), on_new_status ? 1 : 0, armed_ ? 1 : 0,
        static_cast<int>(nav_state_), static_cast<int>(mode_id_));
      return;
    }

    px4_msgs::msg::VehicleCommand cmd;
    cmd.timestamp = node_clock_->now().nanoseconds() / 1000;  // PX4 uses microseconds
    cmd.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE;
    cmd.param1 = static_cast<float>(mode_id_);
    cmd.target_system = kSystemId;
    cmd.target_component = kComponentId;
    cmd.source_system = kSystemId;
    cmd.source_component = kComponentId;
    cmd.from_external = true;
    command_pub_->publish(cmd);

    const int attempt = selector_.attempts();
    if (attempt <= selector_.config().max_attempts) {
      RCLCPP_INFO(
        logger_, "Requested PX4 mode '%s' (nav_state %d), attempt %d",
        mode_name_.c_str(), static_cast<int>(mode_id_), attempt);
    } else {
      // The slow retries go on for as long as PX4 stays in Hold; do not fill
      // the journal with them.
      RCLCPP_WARN_THROTTLE(
        logger_, steady_clock_, 60000,
        "Requested PX4 mode '%s' (nav_state %d) again without effect so far, attempt %d",
        mode_name_.c_str(), static_cast<int>(mode_id_), attempt);
    }
  }

  void report(const DriveModeDecision & decision)
  {
    if (!state_reported_ || decision.state != state_) {
      if (decision.state == DriveModeState::Failed) {
        RCLCPP_WARN(
          logger_, "Drive mode '%s': %s (%s)", mode_name_.c_str(),
          drive_mode_state_name(decision.state), decision.detail.c_str());
      } else {
        RCLCPP_INFO(
          logger_, "Drive mode '%s': %s (%s)", mode_name_.c_str(),
          drive_mode_state_name(decision.state), decision.detail.c_str());
      }
      state_ = decision.state;
      state_reported_ = true;
    }

    const std::string text = format_drive_mode_status(mode_name_, mode_id_, decision);
    if (text != status_text_) {
      status_text_ = text;
      publishStatus();
    }
  }

  void publishStatus()
  {
    if (status_text_.empty()) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = status_text_;
    status_pub_->publish(msg);
  }

  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr node_clock_;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};  // for log throttling
  const std::string mode_name_;
  const uint8_t mode_id_;
  DriveModeAutoOptions options_;
  const DriveModeSelectorConfig requested_config_;  // the parameters as given
  DriveModeSelector selector_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::FailsafeFlags>::SharedPtr failsafe_flags_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr command_ack_sub_;
  rclcpp::TimerBase::SharedPtr watch_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  // The newest vehicle_status. "armed" until one has arrived.
  bool have_status_{false};
  bool armed_{true};
  uint8_t nav_state_{0};
  double last_status_s_{0.0};

  // The newest failsafe_flags.
  bool have_rc_state_{false};
  bool rc_connected_{false};
  double last_rc_state_s_{0.0};

  bool state_reported_{false};
  DriveModeState state_{DriveModeState::Off};
  std::string status_text_;
};

// Starts the automatic selection for a registered mode, next to
// announce_mode() in the mode mains. Keep the returned object for as long as
// the node spins.
//
// Returns nullptr when it could not be set up (a parameter of the wrong
// type, for example). The mode is registered with PX4 by then, so ending the
// node over this would only leave a dead mode behind in PX4; the mode keeps
// working and can still be selected by hand.
template<typename ModeT>
std::shared_ptr<DriveModeAuto>
start_drive_mode_auto(
  const std::shared_ptr<rclcpp::Node> & node,
  const std::string & mode_name,
  ModeT & mode,
  const DriveModeAutoOptions & options = DriveModeAutoOptions())
{
  try {
    return std::make_shared<DriveModeAuto>(
      *node, mode_name, static_cast<uint8_t>(mode.id()), options);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      node->get_logger(),
      "Automatic selection of mode '%s' not started: %s", mode_name.c_str(), e.what());
    return nullptr;
  }
}

}  // namespace px4_bringup
