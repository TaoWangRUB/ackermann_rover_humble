// Copyright 2026, Tao Wang. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause

#include <px4_bringup/drive_mode_auto.hpp>
#include <px4_bringup/mode_announce.hpp>
#include <px4_bringup/rover_manual_mode.hpp>
#include <px4_ros2/common/exception.hpp>
#include <px4_ros2/components/node_with_mode.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <thread>

static constexpr std::chrono::seconds kRetryDelay{5};
static constexpr char kModeName[] = "RoverManual";

int main(int argc, char * argv[])
{
  while (true) {
    rclcpp::init(argc, argv);
    try {
      auto node =
        std::make_shared<px4_ros2::NodeWithMode<RoverManualMode>>(
          "rover_manual_mode", true);
      auto announce_handle = px4_bringup::announce_mode(
        node, kModeName, node->getMode());
      // With the auto_activate parameter (off by default) the mode selects
      // itself while PX4 is disarmed and in Hold. It never arms.
      auto drive_mode_auto = px4_bringup::start_drive_mode_auto(
        node, kModeName, node->getMode());
      rclcpp::spin(node);
      // Normal shutdown (SIGINT / rclcpp::shutdown from elsewhere)
      rclcpp::shutdown();
      break;
    } catch (const px4_ros2::Exception & e) {
      RCLCPP_WARN(
        rclcpp::get_logger("rover_manual_main"),
        "FMU unavailable: %s — retrying in %lds...",
        e.what(), kRetryDelay.count());
      rclcpp::shutdown();  // safe no-op if watchdog already called it
      std::this_thread::sleep_for(kRetryDelay);
    }
  }
  return 0;
}
