#include <algorithm>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "rover_monitor/px4_preflight.hpp"

using rover_monitor::preflight::FailsafeFacts;
using rover_monitor::preflight::mode_requires;
using rover_monitor::preflight::select_preflight_codes;
namespace preflight = rover_monitor::preflight;

namespace
{

// PX4 nav_state values used below.
constexpr uint8_t kManual = 0;
constexpr uint8_t kHold = 4;
constexpr uint8_t kRoverManual = 23;  // External Mode 1

constexpr uint32_t bit(uint8_t nav_state) {return uint32_t{1} << nav_state;}

bool has(const std::vector<std::string> & codes, const char * code)
{
  return std::find(codes.begin(), codes.end(), code) != codes.end();
}

// The flags PX4 sent on the bench on 2026-11-22: healthy, disarmed, in Hold,
// no drive battery, no remote control switched on. Manual needs the sticks,
// Hold needs attitude and position, RoverManual needs nothing of these.
FailsafeFacts bench_flags()
{
  FailsafeFacts flags;
  flags.mode_req_manual_control = bit(kManual);
  flags.mode_req_attitude = bit(kHold);
  flags.mode_req_angular_velocity = bit(kHold);
  flags.mode_req_local_position = bit(kHold);
  flags.mode_req_global_position = bit(kHold);
  flags.mode_req_local_alt = bit(kHold);
  flags.manual_control_signal_lost = true;
  return flags;
}

}  // namespace

TEST(ModeRequires, ReadsTheBitOfTheMode)
{
  EXPECT_TRUE(mode_requires(bit(kHold), kHold));
  EXPECT_FALSE(mode_requires(bit(kHold), kManual));
  EXPECT_TRUE(mode_requires(0xFFFFFFFFu, 31));
  EXPECT_FALSE(mode_requires(0u, kRoverManual));
}

TEST(ModeRequires, NavStateBeyondTheMaskIsNeverRequired)
{
  // A shift by 32 or more is undefined; such a nav_state has no bit.
  EXPECT_FALSE(mode_requires(0xFFFFFFFFu, 32));
  EXPECT_FALSE(mode_requires(0xFFFFFFFFu, 255));
}

TEST(PreflightCodes, HealthyBenchRoverHasNoReasonInHoldOrDriveMode)
{
  // No remote control is the normal state; it must not count by itself.
  EXPECT_TRUE(select_preflight_codes(bench_flags(), kHold).empty());
  EXPECT_TRUE(select_preflight_codes(bench_flags(), kRoverManual).empty());
}

TEST(PreflightCodes, RcSignalOnlyInAModeThatNeedsTheSticks)
{
  const auto in_manual = select_preflight_codes(bench_flags(), kManual);
  ASSERT_EQ(in_manual.size(), 1u);
  EXPECT_EQ(in_manual[0], preflight::kRcSignal);

  // Same flags, a mode that does not need the sticks: no reason.
  EXPECT_FALSE(has(select_preflight_codes(bench_flags(), kRoverManual), preflight::kRcSignal));
  EXPECT_FALSE(has(select_preflight_codes(bench_flags(), kHold), preflight::kRcSignal));
}

TEST(PreflightCodes, RcSignalNotReportedWhileTheRemoteControlIsReceived)
{
  auto flags = bench_flags();
  flags.manual_control_signal_lost = false;
  EXPECT_TRUE(select_preflight_codes(flags, kManual).empty());
}

TEST(PreflightCodes, PositionOnlyInAModeThatNeedsIt)
{
  auto flags = bench_flags();
  flags.global_position_invalid = true;  // no EKF origin yet
  EXPECT_TRUE(has(select_preflight_codes(flags, kHold), preflight::kPosition));
  EXPECT_FALSE(has(select_preflight_codes(flags, kRoverManual), preflight::kPosition));
  EXPECT_FALSE(has(select_preflight_codes(flags, kManual), preflight::kPosition));
}

TEST(PreflightCodes, EveryPositionFlagMapsToPosition)
{
  struct Case
  {
    bool FailsafeFacts::* invalid;
    uint32_t FailsafeFacts::* mask;
  };
  const Case cases[] = {
    {&FailsafeFacts::local_position_invalid, &FailsafeFacts::mode_req_local_position},
    {&FailsafeFacts::local_position_invalid_relaxed,
      &FailsafeFacts::mode_req_local_position_relaxed},
    {&FailsafeFacts::global_position_invalid, &FailsafeFacts::mode_req_global_position},
    {&FailsafeFacts::global_position_invalid_relaxed,
      &FailsafeFacts::mode_req_global_position_relaxed},
    {&FailsafeFacts::local_altitude_invalid, &FailsafeFacts::mode_req_local_alt},
  };
  for (const auto & c : cases) {
    FailsafeFacts flags;
    flags.*(c.invalid) = true;
    // Invalid, but no mode needs it: no reason.
    EXPECT_TRUE(select_preflight_codes(flags, kRoverManual).empty());
    flags.*(c.mask) = bit(kRoverManual);
    const auto codes = select_preflight_codes(flags, kRoverManual);
    ASSERT_EQ(codes.size(), 1u);
    EXPECT_EQ(codes[0], preflight::kPosition);
    // Another mode still does not need it.
    EXPECT_TRUE(select_preflight_codes(flags, kHold).empty());
  }
}

TEST(PreflightCodes, AttitudeAndAngularVelocityMapToAttitude)
{
  FailsafeFacts flags;
  flags.mode_req_attitude = bit(kHold);
  flags.attitude_invalid = true;
  EXPECT_TRUE(has(select_preflight_codes(flags, kHold), preflight::kAttitude));
  EXPECT_TRUE(select_preflight_codes(flags, kManual).empty());

  FailsafeFacts rate;
  rate.mode_req_angular_velocity = bit(kRoverManual);
  rate.angular_velocity_invalid = true;
  EXPECT_TRUE(has(select_preflight_codes(rate, kRoverManual), preflight::kAttitude));
  EXPECT_TRUE(select_preflight_codes(rate, kHold).empty());
}

TEST(PreflightCodes, BatteryIsNotTiedToAMode)
{
  FailsafeFacts unhealthy;
  unhealthy.battery_unhealthy = true;
  for (const uint8_t nav_state : {kManual, kHold, kRoverManual}) {
    EXPECT_TRUE(has(select_preflight_codes(unhealthy, nav_state), preflight::kBattery));
  }

  FailsafeFacts warning;
  warning.battery_warning = 1;  // low: PX4 still arms
  EXPECT_TRUE(select_preflight_codes(warning, kRoverManual).empty());
  warning.battery_warning = preflight::kBatteryWarningCritical;
  EXPECT_TRUE(has(select_preflight_codes(warning, kRoverManual), preflight::kBattery));
  warning.battery_warning = 4;  // failed
  EXPECT_TRUE(has(select_preflight_codes(warning, kRoverManual), preflight::kBattery));
}

TEST(PreflightCodes, EscAndMotorFailureMapToEsc)
{
  FailsafeFacts esc;
  esc.fd_esc_arming_failure = true;
  EXPECT_TRUE(has(select_preflight_codes(esc, kRoverManual), preflight::kEsc));

  FailsafeFacts motor;
  motor.fd_motor_failure = true;
  EXPECT_TRUE(has(select_preflight_codes(motor, kHold), preflight::kEsc));
}

TEST(PreflightCodes, ModeNotRespondingOnlyForTheModeItConcerns)
{
  FailsafeFacts flags;
  // PX4 sets the bit of every external mode that is not registered or does
  // not answer; here External Mode 2 while the rover is in External Mode 1.
  flags.mode_req_other = bit(24);
  EXPECT_TRUE(select_preflight_codes(flags, kRoverManual).empty());
  flags.mode_req_other |= bit(kRoverManual);
  const auto codes = select_preflight_codes(flags, kRoverManual);
  ASSERT_EQ(codes.size(), 1u);
  EXPECT_EQ(codes[0], preflight::kModeNotResponding);
  EXPECT_TRUE(select_preflight_codes(flags, kHold).empty());
}

TEST(PreflightCodes, SeveralReasonsComeInAFixedOrder)
{
  FailsafeFacts flags;
  flags.mode_req_manual_control = bit(kManual);
  flags.mode_req_local_position = bit(kManual);
  flags.mode_req_attitude = bit(kManual);
  flags.mode_req_other = bit(kManual);
  flags.manual_control_signal_lost = true;
  flags.local_position_invalid = true;
  flags.attitude_invalid = true;
  flags.battery_unhealthy = true;
  flags.fd_motor_failure = true;
  const std::vector<std::string> expected = {
    preflight::kRcSignal, preflight::kPosition, preflight::kAttitude,
    preflight::kBattery, preflight::kEsc, preflight::kModeNotResponding};
  EXPECT_EQ(select_preflight_codes(flags, kManual), expected);
}

TEST(PreflightCodes, FlagsWithoutACodeStayUnexplained)
{
  // Nothing here maps to a code: the readiness verdict then reports the
  // generic PX4_PREFLIGHT item when PX4 says the checks fail.
  FailsafeFacts flags;
  EXPECT_TRUE(select_preflight_codes(flags, kHold).empty());
  EXPECT_TRUE(select_preflight_codes(flags, 255).empty());
}
