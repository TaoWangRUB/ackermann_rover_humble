#pragma once

// PX4-side reasons for a failed pre-arm check, read from PX4's failsafe flags.
//
// PX4 reports "pre-arm checks pass" as one bit for the mode it is in. The
// failsafe flags say which inputs are invalid, and the mode_req_* bit masks
// (bit n = nav_state n) say which of them the current mode needs. A flag only
// counts as a reason when the current mode needs it: without a remote control
// switched on, manual_control_signal_lost is always set, and it only stops
// arming in a mode that is driven by the sticks.
//
// No ROS dependencies, so the selection runs in a plain unit test.

#include <cstdint>
#include <string>
#include <vector>

namespace rover_monitor
{
namespace preflight
{

// Reason codes, in the order they are reported. Everything PX4 checks that is
// not listed here stays unexplained and is reported under the generic code of
// the readiness verdict (PX4_PREFLIGHT).
inline constexpr char kRcSignal[] = "RC_SIGNAL";                   // mode needs the sticks, no remote control
inline constexpr char kPosition[] = "POSITION";                    // mode needs a position estimate
inline constexpr char kAttitude[] = "ATTITUDE";                    // mode needs attitude / angular rate
inline constexpr char kBattery[] = "PX4_BATTERY";                  // PX4's own battery check
inline constexpr char kEsc[] = "ESC";                              // ESC or motor failure detected
inline constexpr char kModeNotResponding[] = "MODE_NOT_RESPONDING";  // external mode not answering PX4

// BatteryStatus.WARNING_CRITICAL: from this level PX4 refuses to arm (below it
// only when COM_ARM_BAT_MIN is set, which the flags do not show).
inline constexpr uint8_t kBatteryWarningCritical = 2;

// The fields of px4_msgs/FailsafeFlags that the selection reads.
struct FailsafeFacts
{
  // Per-mode requirements: bit n set = nav_state n needs this input.
  uint32_t mode_req_angular_velocity{0};
  uint32_t mode_req_attitude{0};
  uint32_t mode_req_local_alt{0};
  uint32_t mode_req_local_position{0};
  uint32_t mode_req_local_position_relaxed{0};
  uint32_t mode_req_global_position{0};
  uint32_t mode_req_global_position_relaxed{0};
  uint32_t mode_req_manual_control{0};
  // Set for an external mode that is not registered, does not answer PX4's
  // arming check requests, or reports that it cannot run.
  uint32_t mode_req_other{0};

  bool angular_velocity_invalid{false};
  bool attitude_invalid{false};
  bool local_altitude_invalid{false};
  bool local_position_invalid{false};
  bool local_position_invalid_relaxed{false};
  bool global_position_invalid{false};
  bool global_position_invalid_relaxed{false};
  bool manual_control_signal_lost{false};

  // Not tied to a mode: PX4 refuses to arm in every mode.
  uint8_t battery_warning{0};
  bool battery_unhealthy{false};
  bool fd_esc_arming_failure{false};
  bool fd_motor_failure{false};
};

// True when the mode with this nav_state has its bit set in the mask.
inline bool mode_requires(uint32_t mode_req_mask, uint8_t nav_state)
{
  return nav_state < 32 && (mode_req_mask & (uint32_t{1} << nav_state)) != 0;
}

// The reasons that can explain "pre-arm checks fail" in the mode `nav_state`
// (PX4's internal nav_state, the one its masks are indexed with).
inline std::vector<std::string> select_preflight_codes(
  const FailsafeFacts & flags, uint8_t nav_state)
{
  std::vector<std::string> codes;

  if (flags.manual_control_signal_lost &&
    mode_requires(flags.mode_req_manual_control, nav_state))
  {
    codes.emplace_back(kRcSignal);
  }

  if ((flags.local_position_invalid &&
    mode_requires(flags.mode_req_local_position, nav_state)) ||
    (flags.local_position_invalid_relaxed &&
    mode_requires(flags.mode_req_local_position_relaxed, nav_state)) ||
    (flags.global_position_invalid &&
    mode_requires(flags.mode_req_global_position, nav_state)) ||
    (flags.global_position_invalid_relaxed &&
    mode_requires(flags.mode_req_global_position_relaxed, nav_state)) ||
    (flags.local_altitude_invalid &&
    mode_requires(flags.mode_req_local_alt, nav_state)))
  {
    codes.emplace_back(kPosition);
  }

  if ((flags.attitude_invalid && mode_requires(flags.mode_req_attitude, nav_state)) ||
    (flags.angular_velocity_invalid &&
    mode_requires(flags.mode_req_angular_velocity, nav_state)))
  {
    codes.emplace_back(kAttitude);
  }

  if (flags.battery_unhealthy || flags.battery_warning >= kBatteryWarningCritical) {
    codes.emplace_back(kBattery);
  }

  if (flags.fd_esc_arming_failure || flags.fd_motor_failure) {
    codes.emplace_back(kEsc);
  }

  if (mode_requires(flags.mode_req_other, nav_state)) {
    codes.emplace_back(kModeNotResponding);
  }

  return codes;
}

}  // namespace preflight
}  // namespace rover_monitor
