// Copyright 2026, Tao Wang. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/rover/throttle_steering.hpp>
#include <rclcpp/rclcpp.hpp>

#include "px4_bringup/rover_manual_mapping.hpp"

/**
 * @brief Rover Manual mode — maps cmd_vel directly to throttle and steering.
 *
 * This is the lowest-level mode: it bypasses all PX4 closed-loop controllers
 * (speed, attitude, rate) and sends normalized throttle + steering directly
 * to the actuator allocation layer (AckermannActControl).
 *
 * Subscribes to a configurable cmd_vel topic (default: "/cmd_vel").
 * Accepts both geometry_msgs/Twist and geometry_msgs/TwistStamped.
 *
 * Extracts:
 *   - linear.x  → throttle (range depends on bidirectional_esc)
 *   - angular.z → normalized steering [-1 (left), 1 (right)]
 *
 * linear.x is divided by max_speed to normalize throttle.
 * If bidirectional_esc=true:  throttle ∈ [-1, 1] (supports reverse).
 * If bidirectional_esc=false: throttle ∈ [ 0, 1] (unidirectional ESC, negative clamped to 0).
 * angular.z is divided by max_steering_rate and negated (ROS CCW+ → PX4 right+).
 * With a bidirectional ESC the steering is mirrored while reversing, so a turn
 * rate turns the heading the same way in both directions, and the
 * reversible_esc.* parameters give a minimum throttle (the ESC's start point),
 * a cap per direction and a speed dead band. The mapping itself lives in
 * rover_manual_mapping.hpp (unit-tested).
 *
 * Safety features:
 *   - Before any cmd_vel is received: sends zero setpoint (vehicle stays still).
 *   - After first cmd_vel received: if no message arrives within cmd_vel_timeout
 *     seconds, the setpoint is zeroed (vehicle stops).
 *   - On deactivation (mode switch / node shutdown), a zero setpoint is sent.
 *
 * Parameters:
 *   - cmd_vel_topic      (string, default: "/cmd_vel")  — topic name
 *   - use_stamped        (bool,   default: false)       — true = TwistStamped, false = Twist
 *   - max_speed           (double, default: 2.0)        — normalization [m/s]
 *   - max_steering_rate   (double, default: 1.0)        — normalization [rad/s]
 *   - cmd_vel_timeout     (double, default: 2.0)        — watchdog timeout [s]
 *   - bidirectional_esc   (bool,   default: false)      — true = [-1,1], false = [0,1]
 *   - reversible_esc.min_throttle         (double, 0.0) — |throttle| the ESC needs to move
 *   - reversible_esc.max_throttle_forward (double, 1.0) — forward cap
 *   - reversible_esc.max_throttle_reverse (double, 1.0) — reverse cap (magnitude)
 *   - reversible_esc.speed_deadband       (double, 0.0) — |linear.x| below this = stop [m/s]
 *     (the reversible_esc.* values only apply with bidirectional_esc=true)
 *
 * Use this mode for quick open-loop testing without tuning speed/heading PIDs.
 */
class RoverManualMode : public px4_ros2::ModeBase
{
public:
  explicit RoverManualMode(rclcpp::Node & node)
  : ModeBase(node, Settings{"RoverManual"}.preventArming(false)),
    node_(node)
  {
    // Disable the 4-second arming-check watchdog. With 4 modes registered,
    // PX4's ORB_QUEUE_LENGTH=4 on ArmingCheckReply can occasionally drop a
    // request across all modes simultaneously (PX4/PX4-Autopilot#27271);
    // the watchdog then throws and kills the node. The new lib behavior
    // ("keeping reply loop alive" in health_and_arming_checks.cpp) plus
    // disabling the watchdog lets modes survive the brief gap and PX4
    // re-includes them once fresh replies arrive.
    disableWatchdogTimer();

    throttle_steering_setpoint_ =
      std::make_shared<px4_ros2::RoverThrottleSteeringSetpointType>(*this);

    // ── Parameters ────────────────────────────────────────────────
    if (!node_.has_parameter("cmd_vel_topic")) {
      node_.declare_parameter("cmd_vel_topic", std::string("/cmd_vel"));
    }
    const auto topic =
      node_.get_parameter("cmd_vel_topic").as_string();

    if (!node_.has_parameter("max_speed")) {
      node_.declare_parameter("max_speed", 2.0);
    }
    max_speed_ =
      static_cast<float>(node_.get_parameter("max_speed").as_double());

    if (!node_.has_parameter("max_steering_rate")) {
      node_.declare_parameter("max_steering_rate", 1.0);
    }
    max_steering_rate_ =
      static_cast<float>(node_.get_parameter("max_steering_rate").as_double());

    if (!node_.has_parameter("cmd_vel_timeout")) {
      node_.declare_parameter("cmd_vel_timeout", 2.0);
    }
    cmd_vel_timeout_s_ =
      node_.get_parameter("cmd_vel_timeout").as_double();

    if (!node_.has_parameter("use_stamped")) {
      node_.declare_parameter("use_stamped", false);
    }
    const bool use_stamped =
      node_.get_parameter("use_stamped").as_bool();

    if (!node_.has_parameter("bidirectional_esc")) {
      node_.declare_parameter("bidirectional_esc", false);
    }
    bidirectional_esc_ =
      node_.get_parameter("bidirectional_esc").as_bool();
    // PX4 "Throttle" output maps [-1,1] → [PWM_MIN,PWM_MAX].
    // Bidirectional: 0 = center = stop.  Unidirectional: -1 = PWM_MIN = stop.
    stop_throttle_ = bidirectional_esc_ ? 0.0f : -1.0f;

    auto declare_double = [this](const std::string & name, double value) {
        if (!node_.has_parameter(name)) {
          node_.declare_parameter(name, value);
        }
        return static_cast<float>(node_.get_parameter(name).as_double());
      };
    mapping_.max_speed = max_speed_;
    mapping_.max_steering_rate = max_steering_rate_;
    mapping_.bidirectional_esc = bidirectional_esc_;
    mapping_.min_throttle = declare_double("reversible_esc.min_throttle", 0.0);
    mapping_.max_throttle_forward = declare_double("reversible_esc.max_throttle_forward", 1.0);
    mapping_.max_throttle_reverse = declare_double("reversible_esc.max_throttle_reverse", 1.0);
    mapping_.speed_deadband = declare_double("reversible_esc.speed_deadband", 0.0);

    // ── Subscriber (one type per topic — DDS constraint) ─────────
    if (use_stamped) {
      cmd_vel_stamped_sub_ = node_.create_subscription<geometry_msgs::msg::TwistStamped>(
        topic, 10,
        [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
          handleTwist(msg->twist);
        });
    } else {
      cmd_vel_sub_ = node_.create_subscription<geometry_msgs::msg::Twist>(
        topic, 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          handleTwist(*msg);
        });
    }

    RCLCPP_INFO(
      node_.get_logger(),
      "RoverManualMode: subscribing to '%s' (%s), "
      "timeout=%.2f s, max_speed=%.2f m/s, max_steering_rate=%.2f rad/s, "
      "bidirectional_esc=%s (throttle range %s)",
      topic.c_str(), use_stamped ? "TwistStamped" : "Twist",
      cmd_vel_timeout_s_,
      static_cast<double>(max_speed_), static_cast<double>(max_steering_rate_),
      bidirectional_esc_ ? "true" : "false",
      bidirectional_esc_ ? "[-1, 1]" : "[-1, 1] (remapped from [0, 1])");
    if (bidirectional_esc_) {
      RCLCPP_INFO(
        node_.get_logger(),
        "RoverManualMode: reversible ESC: min throttle %.2f, cap forward %.2f / reverse %.2f, "
        "speed dead band %.2f m/s, steering mirrored when reversing",
        static_cast<double>(mapping_.min_throttle),
        static_cast<double>(mapping_.max_throttle_forward),
        static_cast<double>(mapping_.max_throttle_reverse),
        static_cast<double>(mapping_.speed_deadband));
    }
  }

  void onActivate() override
  {
    RCLCPP_INFO(node_.get_logger(), "RoverManualMode activated (open-loop throttle+steering)");
    {
      std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
      last_cmd_vel_ = geometry_msgs::msg::Twist{};
      cmd_vel_received_ = false;
      cmd_vel_timed_out_ = false;
    }
  }

  void onDeactivate() override
  {
    RCLCPP_INFO(node_.get_logger(), "RoverManualMode deactivated — sending stop setpoint");
    throttle_steering_setpoint_->update(stop_throttle_, 0.0f);
  }

  void updateSetpoint(float /*dt_s*/) override
  {
    geometry_msgs::msg::Twist cmd;
    bool received = false;
    bool timed_out = false;
    {
      std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
      received = cmd_vel_received_;
      if (received) {
        const double age = (node_.now() - last_cmd_vel_time_).seconds();
        timed_out = (age > cmd_vel_timeout_s_);
      }
      cmd = last_cmd_vel_;
    }

    // Before first cmd_vel: send stop throttle, wait quietly
    if (!received) {
      throttle_steering_setpoint_->update(stop_throttle_, 0.0f);
      return;
    }

    // After first cmd_vel: apply timeout watchdog
    if (timed_out) {
      if (!cmd_vel_timed_out_) {
        RCLCPP_WARN(
          node_.get_logger(),
          "cmd_vel timeout (>%.2f s) — sending stop setpoint (vehicle will stop)",
          cmd_vel_timeout_s_);
        cmd_vel_timed_out_ = true;
      }
      throttle_steering_setpoint_->update(stop_throttle_, 0.0f);
      return;
    }

    if (cmd_vel_timed_out_) {
      RCLCPP_INFO(node_.get_logger(), "cmd_vel resumed — restoring setpoint");
      cmd_vel_timed_out_ = false;
    }

    // PX4 "Throttle" output function maps [-1, 1] → [PWM_MIN, PWM_MAX];
    // see rover_manual_mapping.hpp for the mapping.
    const auto out = px4_bringup::map_cmd_vel(cmd.linear.x, cmd.angular.z, mapping_);
    throttle_steering_setpoint_->update(out.throttle, out.steering);
  }

private:
  /// Common handler for both Twist and TwistStamped messages
  void handleTwist(const geometry_msgs::msg::Twist & twist)
  {
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    last_cmd_vel_ = twist;
    last_cmd_vel_time_ = node_.now();
    cmd_vel_received_ = true;
  }

  rclcpp::Node & node_;
  std::shared_ptr<px4_ros2::RoverThrottleSteeringSetpointType> throttle_steering_setpoint_;

  // Subscriptions — both active on the same topic; ROS2 DDS type-matches automatically
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_sub_;

  geometry_msgs::msg::Twist last_cmd_vel_;
  rclcpp::Time last_cmd_vel_time_{0, 0, RCL_ROS_TIME};
  std::mutex cmd_vel_mutex_;

  float max_speed_{2.0f};
  float max_steering_rate_{1.0f};
  double cmd_vel_timeout_s_{2.0};
  bool bidirectional_esc_{false};
  px4_bringup::RoverManualMapping mapping_;
  float stop_throttle_{0.0f};   // PX4 throttle value for "stop": 0 bidir, -1 unidir
  bool cmd_vel_received_{false};
  bool cmd_vel_timed_out_{false};
};
