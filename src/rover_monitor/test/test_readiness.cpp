// Tests of the readiness verdict (design D2 of add-appliance-mode).
//
// The verdict decides whether an operator may arm the rover from a web page,
// so every row of the item table, every state rule and their order are pinned
// here, and a sweep over many inputs checks what must never happen: READY
// without the facts PX4 itself needs.

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "rover_monitor/px4_preflight.hpp"
#include "rover_monitor/readiness.hpp"

namespace readiness = rover_monitor::readiness;
namespace preflight = rover_monitor::preflight;

using readiness::Input;
using readiness::Item;
using readiness::Result;
using readiness::Severity;
using readiness::State;
using readiness::SupervisorState;

namespace
{

constexpr int kManual = 0;
constexpr int kHold = 4;
constexpr int kOffboard = 14;
constexpr int kRoverManual = 23;

const char kPowerCycle[] = "Switch the rover off, wait 10 seconds and switch it on again.";
const char kIfThisStays[] =
  "If this stays, switch the rover off, wait 10 seconds and switch it on again.";

// A rover an operator may arm: long after power-on, disarmed in its drive
// mode, PX4's checks pass, battery charged, room lit, everything delivering.
// The map age is the -92 ms measured on the healthy rover on 2026-11-22.
Input ready_input()
{
  Input in;
  in.seconds_since_start = 1000.0;
  in.px4.connected = true;
  in.px4.status_valid = true;
  in.px4.armed = false;
  in.px4.armable = true;
  in.px4.nav_state = kRoverManual;
  in.px4.battery_valid = true;
  in.px4.battery_voltage_v = 12.3f;
  in.px4.battery_remaining_pct = 80.0f;
  in.px4.rc_connected = false;
  in.depth_camera.connected = true;
  in.depth_camera.colour_frames = true;
  in.depth_camera.depth_frames = true;
  in.depth_camera.brightness = 26.0f;
  in.tracking_camera.expected = true;
  in.tracking_camera.answering = true;
  in.tracking_camera.has_pose = true;
  in.map.tf_valid = true;
  in.map.tf_age_ms = -92.0f;
  in.navigation_available = true;
  in.drive_mode.valid = true;
  in.drive_mode.mode = "RoverManual";
  in.drive_mode.nav_state = kRoverManual;
  in.drive_mode.state = "active";
  return in;
}

// The same rover right after power-on: nothing has come up yet.
Input power_on_input(double seconds_since_start = 10.0)
{
  Input in;
  in.seconds_since_start = seconds_since_start;
  in.tracking_camera.expected = true;
  return in;
}

void drive_mode_state(Input & in, const std::string & state, int nav_state)
{
  in.px4.nav_state = nav_state;
  in.drive_mode.valid = true;
  in.drive_mode.mode = "RoverManual";
  in.drive_mode.nav_state = kRoverManual;
  in.drive_mode.state = state;
}

SupervisorState supervisor(const std::string & state)
{
  SupervisorState s;
  s.updated = 1795000000;
  s.mode = "active";
  s.state = state;
  return s;
}

const Item * find(const Result & result, const std::string & code)
{
  for (const auto & item : result.items) {
    if (item.code == code) {
      return &item;
    }
  }
  return nullptr;
}

// A pointer into a result that is gone at the end of the statement would
// dangle: find() only takes a result that has a name.
const Item * find(Result && result, const std::string & code) = delete;

std::vector<std::string> codes(const Result & result)
{
  std::vector<std::string> out;
  for (const auto & item : result.items) {
    out.push_back(item.code);
  }
  return out;
}

bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

bool starts_with(const std::string & text, const std::string & head)
{
  return text.compare(0, head.size(), head) == 0;
}

// The item with this code; a failed expectation and an empty item when it is
// missing, so that a test can go on reading its fields.
// Returned by value: the result may be a temporary.
Item need(const Result & result, const std::string & code)
{
  const Item * item = find(result, code);
  EXPECT_NE(item, nullptr) << "no item " << code;
  return item != nullptr ? *item : Item();
}

// True when the result holds an item with this code.
bool has(const Result & result, const std::string & code)
{
  return find(result, code) != nullptr;
}

// Expect exactly one item, with this code and severity; returns it.
Item only_item(const Result & result, const std::string & code, Severity severity)
{
  EXPECT_EQ(codes(result), std::vector<std::string>{code});
  const Item * item = find(result, code);
  if (item == nullptr) {
    return Item();
  }
  EXPECT_EQ(item->severity, severity) << code;
  return *item;
}

}  // namespace

// --- Baseline ----------------------------------------------------------------------

TEST(Readiness, HealthyRoverInItsDriveModeIsReady)
{
  const Result result = readiness::evaluate(ready_input());
  EXPECT_EQ(result.state, State::Ready);
  EXPECT_TRUE(result.ready_to_arm);
  EXPECT_TRUE(result.items.empty());
  EXPECT_EQ(result.drive_mode, "RoverManual");
  EXPECT_EQ(result.drive_mode_state, "active");
  EXPECT_EQ(result.drive_mode_detail, "");
  EXPECT_EQ(result.supervisor_state, "off");
  EXPECT_FALSE(result.bench_mode);
}

// Seen on the rover on 2026-11-22: after a restart of the mode node during a
// link outage RoverManual registered as External 3, and the mode switch put
// PX4 into External 1, a slot nobody serves any more.
TEST(ItemDriveMode, AnotherExternalModeIsNotTheDriveMode)
{
  Input in = ready_input();
  in.px4.nav_state = 23;
  in.drive_mode.nav_state = 25;
  in.drive_mode.state = "operator";
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Check);
  EXPECT_FALSE(result.ready_to_arm);
  const Item * item = find(result, "DRIVE_MODE");
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->severity, Severity::Blocker);
  EXPECT_EQ(item->message, "The flight controller is set to a different mode, not the drive mode.");
  EXPECT_EQ(item->action, kPowerCycle);
}

TEST(ItemDriveMode, TheReportedOwnSlotIsTheDriveMode)
{
  Input in = ready_input();
  in.px4.nav_state = 25;
  in.drive_mode.nav_state = 25;
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Ready);
  EXPECT_EQ(find(result, "DRIVE_MODE"), nullptr);
}

TEST(ItemDriveMode, WithoutAReportedSlotAnyExternalModeCounts)
{
  // An older mode node sends no status: the old rule (23..30) applies.
  Input in = ready_input();
  in.px4.nav_state = 24;
  in.drive_mode = readiness::DriveModeStatus();
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(find(result, "DRIVE_MODE"), nullptr);
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(Readiness, WireNames)
{
  EXPECT_STREQ(readiness::to_string(State::Starting), "STARTING");
  EXPECT_STREQ(readiness::to_string(State::Ready), "READY");
  EXPECT_STREQ(readiness::to_string(State::Armed), "ARMED");
  EXPECT_STREQ(readiness::to_string(State::Check), "CHECK");
  EXPECT_STREQ(readiness::to_string(State::Recovering), "RECOVERING");
  EXPECT_STREQ(readiness::to_string(Severity::Blocker), "blocker");
  EXPECT_STREQ(readiness::to_string(Severity::Warning), "warning");
  EXPECT_STREQ(readiness::to_string(Severity::Starting), "starting");
}

// The rover as measured on the bench on 2026-11-22: healthy, disarmed, PX4 in
// Hold with its checks passing, no drive battery (0.07 V), no remote control.
// PX4 itself would arm; the rover must not call this ready.
TEST(Readiness, BenchRoverWithoutBatteryInHoldIsNotReady)
{
  Input in = ready_input();
  in.px4.battery_voltage_v = 0.07f;
  in.px4.battery_remaining_pct = 0.0f;
  drive_mode_state(in, "selecting", kHold);
  in.good_once.drive_mode = true;

  const Result result = readiness::evaluate(in);
  EXPECT_FALSE(result.ready_to_arm);
  EXPECT_EQ(result.state, State::Check);
  ASSERT_GE(result.items.size(), 2u);
  // The Control Center answers a refused Arm with the first item.
  EXPECT_EQ(result.items[0].code, readiness::kCodeBattery);
  EXPECT_EQ(result.items[0].part, "Battery");
  EXPECT_EQ(result.items[0].message, "The drive battery is empty or not connected.");
  EXPECT_EQ(result.items[0].action, "Connect a charged battery.");
  EXPECT_NE(find(result, readiness::kCodeDriveMode), nullptr);
  // No remote control is normal and no reason by itself.
  EXPECT_EQ(find(result, preflight::kRcSignal), nullptr);
}

// --- Item table: PX4 -------------------------------------------------------------------

TEST(ItemPx4Link, RaisedWhenPx4IsNotConnected)
{
  Input in = ready_input();
  in.px4.connected = false;
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodePx4Link, Severity::Blocker);
  EXPECT_EQ(item.part, "Flight controller");
  EXPECT_FALSE(item.healing);
  EXPECT_TRUE(contains(item.action, "Check the cables"));
  EXPECT_EQ(result.state, State::Check);
  EXPECT_FALSE(result.ready_to_arm);
}

TEST(ItemPx4Link, RaisedWhenPx4StatusIsNotFresh)
{
  // Battery data still flows, but armed / armable / nav_state are old.
  Input in = ready_input();
  in.px4.status_valid = false;
  const Result result = readiness::evaluate(in);
  only_item(result, readiness::kCodePx4Link, Severity::Blocker);
  EXPECT_FALSE(result.ready_to_arm);
}

TEST(ItemPx4Link, IsTheOnlyPx4ReasonWhileTheLinkIsDown)
{
  // Stale defaults of a lost link: not armable, nav_state 0, no battery.
  Input in = ready_input();
  in.px4 = readiness::Px4Facts();
  in.px4.preflight_codes = {preflight::kRcSignal};
  const Result result = readiness::evaluate(in);
  only_item(result, readiness::kCodePx4Link, Severity::Blocker);
}

TEST(ItemPx4Preflight, RaisedWhenNotArmableAndNothingExplainsIt)
{
  Input in = ready_input();
  in.px4.armable = false;
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodePx4Preflight, Severity::Blocker);
  EXPECT_EQ(item.part, "Flight controller");
  EXPECT_TRUE(contains(item.action, "Wait one minute."));
  EXPECT_EQ(result.state, State::Check);
}

TEST(ItemPx4Preflight, NamesTheKillSwitchWhenARemoteControlIsOn)
{
  Input in = ready_input();
  in.px4.armable = false;
  in.px4.rc_connected = true;
  const Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodePx4Preflight);
  ASSERT_NE(item, nullptr);
  EXPECT_TRUE(contains(item->action, "kill switch"));
}

TEST(ItemPx4Preflight, UnknownCodeCountsAsUnexplained)
{
  Input in = ready_input();
  in.px4.armable = false;
  in.px4.preflight_codes = {"SOMETHING_NEW"};
  only_item(readiness::evaluate(in), readiness::kCodePx4Preflight, Severity::Blocker);
}

TEST(ItemPx4Codes, EachCodeIsABlockerWithItsOwnPart)
{
  const std::map<std::string, std::string> parts = {
    {preflight::kRcSignal, "Remote control"},
    {preflight::kPosition, "Position"},
    {preflight::kAttitude, "Flight controller"},
    {preflight::kBattery, "Battery"},
    {preflight::kEsc, "Motor controller"},
    {preflight::kModeNotResponding, "Drive mode"},
  };
  for (const auto & [code, part] : parts) {
    Input in = ready_input();
    in.px4.armable = false;
    in.px4.preflight_codes = {code};
    const Result result = readiness::evaluate(in);
    // The code explains the failed checks: no generic item next to it.
    const Item item = only_item(result, code, Severity::Blocker);
    EXPECT_EQ(item.part, part) << code;
    EXPECT_FALSE(item.message.empty()) << code;
    EXPECT_FALSE(item.action.empty()) << code;
    EXPECT_EQ(result.state, State::Check) << code;
  }
}

TEST(ItemPx4Codes, NotRaisedWhilePx4SaysArmable)
{
  // The flags can be set while PX4's checks pass (no remote control in a
  // mode that does not need one): only "not armable" makes them reasons.
  Input in = ready_input();
  in.px4.armable = true;
  in.px4.preflight_codes = {
    preflight::kRcSignal, preflight::kPosition, preflight::kAttitude,
    preflight::kBattery, preflight::kEsc, preflight::kModeNotResponding};
  const Result result = readiness::evaluate(in);
  EXPECT_TRUE(result.items.empty());
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(ItemPx4Codes, KnownCodeNextToAnUnknownOneExplains)
{
  Input in = ready_input();
  in.px4.armable = false;
  in.px4.preflight_codes = {"SOMETHING_NEW", preflight::kPosition, preflight::kPosition};
  only_item(readiness::evaluate(in), preflight::kPosition, Severity::Blocker);
}

TEST(ItemPx4Codes, RcSignalInManualComesWithTheDriveModeItem)
{
  // Mode switch down, remote control then switched off.
  Input in = ready_input();
  in.px4.armable = false;
  in.px4.preflight_codes = {preflight::kRcSignal};
  drive_mode_state(in, "operator", kManual);
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(
    codes(result), (std::vector<std::string>{readiness::kCodeDriveMode, preflight::kRcSignal}));
  EXPECT_TRUE(contains(result.items[0].action, "Switch on the remote control"));
  EXPECT_TRUE(contains(result.items[1].action, "Switch on the remote control"));
}

// --- Item table: drive mode -------------------------------------------------------------

TEST(ItemDriveMode, RaisedOutsideTheExternalModes)
{
  for (const int nav_state : {0, 1, 3, 4, 5, 14, 18, 22, 31, 255, -1}) {
    Input in = ready_input();
    drive_mode_state(in, "operator", nav_state);
    const Result result = readiness::evaluate(in);
    const Item * item = find(result, readiness::kCodeDriveMode);
    ASSERT_NE(item, nullptr) << nav_state;
    EXPECT_EQ(item->severity, Severity::Blocker) << nav_state;
    EXPECT_EQ(item->part, "Drive mode") << nav_state;
    EXPECT_FALSE(result.ready_to_arm) << nav_state;
  }
}

TEST(ItemDriveMode, NotRaisedInItsOwnSlotWhicheverItIs)
{
  // PX4 hands out External 1..8 in registration order, so the drive mode can
  // sit in any of them.
  for (int nav_state = 23; nav_state <= 30; ++nav_state) {
    Input in = ready_input();
    in.px4.nav_state = nav_state;
    in.drive_mode.nav_state = nav_state;
    const Result result = readiness::evaluate(in);
    EXPECT_EQ(find(result, readiness::kCodeDriveMode), nullptr) << nav_state;
    EXPECT_TRUE(result.ready_to_arm) << nav_state;
  }
}

TEST(ItemDriveMode, ReadyWithoutAStatusWhenPx4IsInADriveMode)
{
  // A session without the automatic selection (mode activated by hand): the
  // status topic never appears, PX4 is in the mode all the same.
  Input in = ready_input();
  in.drive_mode = readiness::DriveModeStatus();
  const Result result = readiness::evaluate(in);
  EXPECT_TRUE(result.ready_to_arm);
  EXPECT_EQ(result.drive_mode, "");
  EXPECT_EQ(result.drive_mode_state, "");
}

// Arming in Manual hands the throttle to a stick that does not centre itself.
// Whatever the mode node reports, Manual is never ready, and the text sends
// the operator to the mode switch.
TEST(ItemDriveMode, ManualIsNeverReadyAndPointsAtTheModeSwitch)
{
  for (const char * state :
    {"", "off", "waiting", "selecting", "active", "rc", "operator", "failed"})
  {
    for (const bool rc_connected : {false, true}) {
      Input in = ready_input();
      in.px4.rc_connected = rc_connected;
      if (std::string(state).empty()) {
        in.drive_mode = readiness::DriveModeStatus();
        in.px4.nav_state = kManual;
      } else {
        drive_mode_state(in, state, kManual);
      }
      const Result result = readiness::evaluate(in);
      EXPECT_FALSE(result.ready_to_arm) << state;
      EXPECT_EQ(result.state, State::Check) << state;
      const Item item = only_item(result, readiness::kCodeDriveMode, Severity::Blocker);
      EXPECT_FALSE(item.healing) << state;
      EXPECT_TRUE(contains(item.message, "remote control sticks")) << state;
      EXPECT_TRUE(contains(item.action, "middle position")) << state;
      EXPECT_EQ(contains(item.action, "Switch on the remote control"), !rc_connected) << state;
    }
  }
}

TEST(ItemDriveMode, ManualIsABlockerEvenDuringStartup)
{
  // The mode switch does not move by waiting: no "starting" here.
  Input in = ready_input();
  in.seconds_since_start = 5.0;
  drive_mode_state(in, "operator", kManual);
  const Result result = readiness::evaluate(in);
  only_item(result, readiness::kCodeDriveMode, Severity::Blocker);
  EXPECT_EQ(result.state, State::Check);
}

TEST(ItemDriveMode, SelectingIsTheRoverWorkingOnIt)
{
  Input in = ready_input();
  drive_mode_state(in, "selecting", kHold);
  in.drive_mode.detail = "attempt 2";
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodeDriveMode, Severity::Blocker);
  EXPECT_TRUE(item.healing);
  EXPECT_EQ(item.message, "The rover is selecting its drive mode.");
  EXPECT_TRUE(contains(item.action, "No action is needed."));
  // No operator needed: RECOVERING, not CHECK.
  EXPECT_EQ(result.state, State::Recovering);
  EXPECT_FALSE(result.ready_to_arm);
  EXPECT_EQ(result.drive_mode_state, "selecting");
  EXPECT_EQ(result.drive_mode_detail, "attempt 2");
}

TEST(ItemDriveMode, HoldByTheRemoteControl)
{
  Input in = ready_input();
  drive_mode_state(in, "rc", kHold);
  in.px4.rc_connected = true;
  Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_FALSE(item->healing);
  EXPECT_TRUE(contains(item->action, "middle position"));
  // PX4 reads the switch when it moves.
  EXPECT_TRUE(contains(item->action, "move it away and back"));
  EXPECT_EQ(result.state, State::Check);

  // The mode node could not tell whether a remote control is on, and PX4
  // says there is none: the page is the way out.
  in.px4.rc_connected = false;
  result = readiness::evaluate(in);
  item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->action, "Press Activate in the Control Center.");
}

TEST(ItemDriveMode, AnotherModeChosenByTheOperator)
{
  Input in = ready_input();
  drive_mode_state(in, "operator", kOffboard);
  in.px4.rc_connected = true;
  Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_TRUE(contains(item->action, "middle position"));

  in.px4.rc_connected = false;
  result = readiness::evaluate(in);
  item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->action, kPowerCycle);
  EXPECT_EQ(result.state, State::Check);
}

TEST(ItemDriveMode, AutomaticSelectionSwitchedOff)
{
  Input in = ready_input();
  drive_mode_state(in, "off", kHold);
  const Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->action, "Press Activate in the Control Center.");
  EXPECT_FALSE(item->healing);
}

TEST(ItemDriveMode, SelectionFailed)
{
  Input in = ready_input();
  drive_mode_state(in, "failed", kHold);
  const Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->message, "The rover could not select its drive mode.");
  EXPECT_EQ(item->action, std::string("Press Activate in the Control Center. ") + kIfThisStays);
  EXPECT_FALSE(item->healing);
  EXPECT_EQ(result.state, State::Check);
}

TEST(ItemDriveMode, ModeNodeWaitingForPx4)
{
  Input in = ready_input();
  drive_mode_state(in, "waiting", kHold);
  const Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->message, "The drive program is waiting for the flight controller.");
  EXPECT_TRUE(contains(item->action, "Wait one minute."));
}

TEST(ItemDriveMode, NothingReported)
{
  // No status topic at all, or the mode node went silent.
  Input in = ready_input();
  in.drive_mode = readiness::DriveModeStatus();
  in.px4.nav_state = kHold;
  const Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->message, "The rover is not in its drive mode.");
  EXPECT_TRUE(contains(item->action, "Press Activate in the Control Center."));
  EXPECT_EQ(result.state, State::Check);
  EXPECT_EQ(result.drive_mode_state, "");
}

TEST(ItemDriveMode, StatusSaysActiveButPx4DoesNot)
{
  // The status lags PX4 by up to 2 s; PX4's own mode decides.
  Input in = ready_input();
  drive_mode_state(in, "active", kHold);
  const Result result = readiness::evaluate(in);
  EXPECT_NE(find(result, readiness::kCodeDriveMode), nullptr);
  EXPECT_FALSE(result.ready_to_arm);
}

TEST(ItemDriveMode, ArmedInAnotherMode)
{
  // Armed with the remote control's arm switch in Manual.
  Input in = ready_input();
  drive_mode_state(in, "armed", kManual);
  in.px4.armed = true;
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Armed);
  EXPECT_FALSE(result.ready_to_arm);
  const Item * item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->message, "The rover is armed, but not in its drive mode.");
  EXPECT_TRUE(contains(item->action, "Disarm"));
}

TEST(ItemDriveMode, StatusStillSaysArmedJustAfterADisarm)
{
  // The status lags PX4 by up to 2 s. PX4 says disarmed: do not tell the
  // operator the rover is armed.
  Input in = ready_input();
  drive_mode_state(in, "armed", kHold);
  in.px4.armed = false;
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Check);
  const Item * item = find(result, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_FALSE(contains(item->message, "armed"));

  // The same in Manual: the mode switch text.
  drive_mode_state(in, "armed", kManual);
  const Result manual = readiness::evaluate(in);
  item = find(manual, readiness::kCodeDriveMode);
  ASSERT_NE(item, nullptr);
  EXPECT_TRUE(contains(item->action, "middle position"));
}

// --- Item table: battery -----------------------------------------------------------------

TEST(ItemBattery, BelowTheMinimum)
{
  Input in = ready_input();
  in.px4.battery_remaining_pct = 17.4f;
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodeBattery, Severity::Blocker);
  EXPECT_EQ(item.part, "Battery");
  EXPECT_EQ(item.message, "The drive battery is almost empty (17%).");
  EXPECT_EQ(item.action, "Charge the battery or connect a charged one.");
  EXPECT_EQ(result.state, State::Check);
}

TEST(ItemBattery, NoBatteryVoltage)
{
  Input in = ready_input();
  in.px4.battery_voltage_v = 0.07f;  // flight controller on USB power
  in.px4.battery_remaining_pct = 0.0f;
  const Item item =
    only_item(readiness::evaluate(in), readiness::kCodeBattery, Severity::Blocker);
  EXPECT_EQ(item.message, "The drive battery is empty or not connected.");
  EXPECT_EQ(item.action, "Connect a charged battery.");
}

TEST(ItemBattery, ThresholdsAreInclusive)
{
  Input in = ready_input();
  in.px4.battery_remaining_pct = 20.0f;
  in.px4.battery_voltage_v = 5.0f;
  EXPECT_TRUE(readiness::evaluate(in).ready_to_arm);
  in.px4.battery_remaining_pct = 19.9f;
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);
  in.px4.battery_remaining_pct = 20.0f;
  in.px4.battery_voltage_v = 4.99f;
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);
}

TEST(ItemBattery, ThresholdsComeFromTheConfig)
{
  Input in = ready_input();
  in.px4.battery_remaining_pct = 30.0f;
  in.config.battery_min_pct = 35.0;
  EXPECT_TRUE(has(readiness::evaluate(in), readiness::kCodeBattery));
  in.config.battery_min_pct = 20.0;
  in.config.battery_absent_v = 13.0;
  EXPECT_TRUE(has(readiness::evaluate(in), readiness::kCodeBattery));
}

TEST(ItemBattery, NumbersThatAreNoNumbersBlock)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  Input in = ready_input();
  in.px4.battery_voltage_v = nan;
  Result result = readiness::evaluate(in);
  EXPECT_FALSE(result.ready_to_arm);
  only_item(result, readiness::kCodeBattery, Severity::Blocker);

  // An unknown charge blocks, but is not called "almost empty": the battery
  // may be full and the flight controller unable to say so.
  in = ready_input();
  in.px4.battery_remaining_pct = nan;
  result = readiness::evaluate(in);
  EXPECT_FALSE(result.ready_to_arm);
  Item item = only_item(result, readiness::kCodeBattery, Severity::Blocker);
  EXPECT_EQ(item.message, "The flight controller cannot tell how full the drive battery is.");
  EXPECT_EQ(
    item.action,
    "Connect a charged battery. If this stays, ask the person who looks after the rover.");

  // PX4's "remaining unknown" (-1, sent as -100 %).
  in = ready_input();
  in.px4.battery_remaining_pct = -100.0f;
  result = readiness::evaluate(in);
  EXPECT_FALSE(result.ready_to_arm);
  EXPECT_EQ(
    only_item(result, readiness::kCodeBattery, Severity::Blocker).message,
    "The flight controller cannot tell how full the drive battery is.");
}

TEST(ItemBattery, NoReadingBlocks)
{
  // PX4 talks, but has not (or no longer) sent a battery status: the default
  // values in the message must not pass as a charged battery.
  Input in = ready_input();
  in.px4.battery_valid = false;
  in.px4.battery_voltage_v = 16.0f;
  in.px4.battery_remaining_pct = 100.0f;
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodeBattery, Severity::Blocker);
  EXPECT_EQ(item.message, "The flight controller has not reported the battery yet.");
  EXPECT_EQ(result.state, State::Check);
}

// --- Item table: lighting ------------------------------------------------------------------

TEST(ItemTooDark, DarkRoom)
{
  Input in = ready_input();
  in.depth_camera.brightness = 0.3f;  // measured in the dark room
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodeTooDark, Severity::Blocker);
  EXPECT_EQ(item.part, "Lighting");
  EXPECT_EQ(item.message, "It is too dark for the cameras.");
  EXPECT_EQ(item.action, "Switch on a light or move the rover into the light.");
  EXPECT_EQ(result.state, State::Check);
}

TEST(ItemTooDark, ThresholdIsExclusiveAndConfigurable)
{
  Input in = ready_input();
  in.depth_camera.brightness = 8.0f;
  EXPECT_TRUE(readiness::evaluate(in).ready_to_arm);
  in.depth_camera.brightness = 7.9f;
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);
  in.depth_camera.brightness = 0.0f;
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);
  in.depth_camera.brightness = 26.0f;
  in.config.dark_brightness = 30.0;
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);
}

TEST(ItemTooDark, NotRaisedWithoutAMeasurement)
{
  // Design D2: the item needs a connected camera and a measured brightness.
  // What is left then is the depth camera warning.
  Input in = ready_input();
  in.depth_camera.brightness = -1.0f;
  EXPECT_FALSE(has(readiness::evaluate(in), readiness::kCodeTooDark));
  in.depth_camera.brightness = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(has(readiness::evaluate(in), readiness::kCodeTooDark));

  in = ready_input();
  in.depth_camera.connected = false;
  in.depth_camera.brightness = 0.0f;  // default of a camera status gone stale
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(find(result, readiness::kCodeTooDark), nullptr);
  EXPECT_NE(find(result, readiness::kCodeDepthCamera), nullptr);
}

TEST(ItemTooDark, IsABlockerEvenDuringStartup)
{
  Input in = ready_input();
  in.seconds_since_start = 5.0;
  in.depth_camera.brightness = 0.3f;
  const Result result = readiness::evaluate(in);
  only_item(result, readiness::kCodeTooDark, Severity::Blocker);
  EXPECT_EQ(result.state, State::Check);
}

// --- Item table: warnings -------------------------------------------------------------------

TEST(ItemTrackingCamera, NoPoseIsAWarning)
{
  Input in = ready_input();
  in.tracking_camera.has_pose = false;
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodeTrackingCamera, Severity::Warning);
  EXPECT_EQ(item.part, "Tracking camera");
  // Running but without a pose: the dark, or covered lenses.
  EXPECT_TRUE(contains(item.message, "lost track"));
  EXPECT_TRUE(contains(item.action, "enough light"));
  EXPECT_EQ(result.state, State::Ready);
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(ItemTrackingCamera, NotAnsweringPointsAtTheCable)
{
  Input in = ready_input();
  in.tracking_camera.answering = false;
  in.tracking_camera.has_pose = false;
  const Item item =
    only_item(readiness::evaluate(in), readiness::kCodeTrackingCamera, Severity::Warning);
  EXPECT_EQ(item.message, "The tracking camera does not answer.");
  EXPECT_TRUE(contains(item.action, "Check the cable of the tracking camera."));
}

TEST(ItemTrackingCamera, JudgedByPoseOnly)
{
  // Its picture stream is off by design; a pose without motion data flowing
  // through the probe is still a pose.
  Input in = ready_input();
  in.tracking_camera.answering = false;
  in.tracking_camera.has_pose = true;
  EXPECT_TRUE(readiness::evaluate(in).items.empty());
}

TEST(ItemTrackingCamera, NotRaisedOnARoverWithoutOne)
{
  Input in = ready_input();
  in.tracking_camera = readiness::TrackingCameraFacts();  // expected = false
  const Result result = readiness::evaluate(in);
  EXPECT_TRUE(result.items.empty());
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(ItemDepthCamera, NotDeliveringIsAWarning)
{
  for (int broken = 0; broken < 3; ++broken) {
    Input in = ready_input();
    in.depth_camera.connected = broken != 0;
    in.depth_camera.colour_frames = broken != 1;
    in.depth_camera.depth_frames = broken != 2;
    in.map.tf_valid = true;
    const Result result = readiness::evaluate(in);
    const Item item = only_item(result, readiness::kCodeDepthCamera, Severity::Warning);
    EXPECT_EQ(item.part, "Depth camera") << broken;
    EXPECT_EQ(item.message, "The depth camera sends no pictures.") << broken;
    EXPECT_TRUE(contains(item.action, "Check the cable of the depth camera.")) << broken;
    EXPECT_TRUE(result.ready_to_arm) << broken;
  }
}

TEST(ItemMap, NoTransformIsAWarning)
{
  Input in = ready_input();
  in.map.tf_valid = false;
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodeMap, Severity::Warning);
  EXPECT_EQ(item.part, "Map");
  EXPECT_TRUE(contains(item.action, "Wait a few minutes."));
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(ItemMap, FreshnessCountsTheDistanceFromNow)
{
  Input in = ready_input();
  // Future-dated a little: normal on the healthy rover, not "missing".
  for (const float age_ms : {-92.0f, -1.0f, 0.0f, 50.0f, 4999.0f, 5000.0f, -5000.0f}) {
    in.map.tf_age_ms = age_ms;
    EXPECT_FALSE(has(readiness::evaluate(in), readiness::kCodeMap)) << age_ms;
  }
  for (const float age_ms : {5001.0f, 60000.0f, -5001.0f, 1e12f,
      std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()})
  {
    in.map.tf_age_ms = age_ms;
    EXPECT_TRUE(has(readiness::evaluate(in), readiness::kCodeMap)) << age_ms;
  }
  in.map.tf_age_ms = 3000.0f;
  in.config.map_stale_s = 2.0;
  EXPECT_TRUE(has(readiness::evaluate(in), readiness::kCodeMap));
}

TEST(ItemMap, SaysThatItNeedsTheCamerasWhenOneIsDown)
{
  Input in = ready_input();
  in.map.tf_valid = false;
  in.depth_camera.depth_frames = false;
  const Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodeMap);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->action, "The map needs both cameras. It starts by itself when they work.");
}

TEST(ItemNavigation, NotAvailableIsAWarning)
{
  Input in = ready_input();
  in.navigation_available = false;
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodeNavigation, Severity::Warning);
  EXPECT_EQ(item.part, "Navigation");
  EXPECT_EQ(item.message, "The rover cannot drive to a goal by itself.");
  EXPECT_TRUE(contains(item.action, "Wait a few minutes."));
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(ItemNavigation, SaysThatItNeedsTheMapWhenThatIsMissing)
{
  Input in = ready_input();
  in.navigation_available = false;
  in.map.tf_valid = false;
  const Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodeNavigation);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->action, "Navigation needs the map. It starts by itself when the map works.");
}

TEST(ItemComputer, HotAndDiskLowAreWarnings)
{
  Input in = ready_input();
  in.computer_hot = true;
  in.disk_low = true;
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(
    codes(result),
    (std::vector<std::string>{readiness::kCodeComputerHot, readiness::kCodeDiskLow}));
  for (const auto & item : result.items) {
    EXPECT_EQ(item.severity, Severity::Warning);
    EXPECT_EQ(item.part, "Computer");
  }
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(ItemComputer, WarnAtOnceEvenDuringStartup)
{
  Input in = ready_input();
  in.seconds_since_start = 5.0;
  in.computer_hot = true;
  only_item(readiness::evaluate(in), readiness::kCodeComputerHot, Severity::Warning);
}

TEST(Warnings, AllOfThemTogetherStillLeaveTheRoverReady)
{
  Input in = ready_input();
  in.tracking_camera.has_pose = false;
  in.depth_camera.connected = false;
  in.map.tf_valid = false;
  in.navigation_available = false;
  in.computer_hot = true;
  in.disk_low = true;
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(
    codes(result),
    (std::vector<std::string>{
      readiness::kCodeTrackingCamera, readiness::kCodeDepthCamera, readiness::kCodeMap,
      readiness::kCodeNavigation, readiness::kCodeComputerHot, readiness::kCodeDiskLow}));
  EXPECT_EQ(result.state, State::Ready);
  EXPECT_TRUE(result.ready_to_arm);
}

// --- State rules and their order -----------------------------------------------------------

TEST(StateRules, ArmedComesFirst)
{
  // Armed in the drive mode with a low battery, in the dark, while the
  // supervisor is busy and a part is still starting: ARMED, items listed.
  Input in = ready_input();
  in.seconds_since_start = 5.0;
  in.px4.armed = true;
  in.px4.battery_remaining_pct = 10.0f;
  in.depth_camera.brightness = 1.0f;
  in.navigation_available = false;
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "slam";
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Armed);
  EXPECT_FALSE(result.ready_to_arm);
  EXPECT_NE(find(result, readiness::kCodeBattery), nullptr);
  EXPECT_NE(find(result, readiness::kCodeTooDark), nullptr);
  EXPECT_NE(find(result, "RECOVERING_SLAM"), nullptr);
  EXPECT_NE(find(result, readiness::kCodeNavigation), nullptr);
}

TEST(StateRules, ArmedWithNothingWrong)
{
  Input in = ready_input();
  in.px4.armed = true;
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Armed);
  EXPECT_FALSE(result.ready_to_arm);
  EXPECT_TRUE(result.items.empty());
}

TEST(StateRules, ArmedNeedsPx4sOwnFreshWord)
{
  // The last message said "armed", then the link went quiet: unknown.
  Input in = ready_input();
  in.px4.armed = true;
  in.px4.status_valid = false;
  Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Check);
  in.px4.status_valid = true;
  in.px4.connected = false;
  result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Check);
  EXPECT_FALSE(result.ready_to_arm);
}

TEST(StateRules, CheckBeforeRecovering)
{
  // The rover restarts its map, and the battery is empty: the operator is
  // needed, and the first item says for what.
  Input in = ready_input();
  in.px4.battery_voltage_v = 0.1f;
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "slam";
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Check);
  ASSERT_EQ(result.items.size(), 2u);
  EXPECT_EQ(result.items[0].code, readiness::kCodeBattery);
  EXPECT_EQ(result.items[1].code, "RECOVERING_SLAM");
}

TEST(StateRules, RecoveringBeforeStarting)
{
  Input in = power_on_input();
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "depth_camera";
  const Result result = readiness::evaluate(in);
  // PX4 link still starting (would block) and a restart in progress.
  ASSERT_NE(find(result, readiness::kCodePx4Link), nullptr);
  EXPECT_EQ(need(result, readiness::kCodePx4Link).severity, Severity::Starting);
  EXPECT_EQ(result.state, State::Recovering);
}

TEST(StateRules, CheckBeforeStarting)
{
  // Power-on without a drive battery: say so at once, do not hide it behind
  // "starting" for six minutes.
  Input in = ready_input();
  in.seconds_since_start = 30.0;
  in.px4.battery_voltage_v = 0.07f;
  in.navigation_available = false;
  in.map.tf_valid = false;
  drive_mode_state(in, "selecting", kHold);
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Check);
  EXPECT_EQ(result.items[0].code, readiness::kCodeBattery);
  EXPECT_EQ(result.items[0].severity, Severity::Blocker);
}

TEST(StateRules, StartingBeforeReady)
{
  Input in = ready_input();
  in.seconds_since_start = 30.0;
  drive_mode_state(in, "selecting", kHold);  // never in the drive mode yet
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, readiness::kCodeDriveMode, Severity::Starting);
  EXPECT_TRUE(item.would_block);
  EXPECT_EQ(result.state, State::Starting);
  EXPECT_FALSE(result.ready_to_arm);
}

TEST(StateRules, StartingPartsThatWouldOnlyWarnDoNotHoldUpReady)
{
  // Navigation comes up minutes after everything else; driving by hand from
  // the page does not need it.
  Input in = ready_input();
  in.seconds_since_start = 120.0;
  in.navigation_available = false;
  in.map.tf_valid = false;
  const Result result = readiness::evaluate(in);
  ASSERT_EQ(result.items.size(), 2u);
  for (const auto & item : result.items) {
    EXPECT_EQ(item.severity, Severity::Starting);
    EXPECT_FALSE(item.would_block);
  }
  EXPECT_EQ(result.state, State::Ready);
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(StateRules, ReadyToArmIsExactlyReady)
{
  Input in = ready_input();
  EXPECT_TRUE(readiness::evaluate(in).ready_to_arm);
  in.px4.armed = true;
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);  // ARMED
  in = ready_input();
  in.px4.armable = false;
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);  // CHECK
  in = ready_input();
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "navigation";
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);  // RECOVERING
  in = power_on_input();
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);  // STARTING
}

TEST(StateRules, ItemsComeInTheOrderTheOperatorNeeds)
{
  Input in = ready_input();
  in.seconds_since_start = 30.0;
  in.good_once.px4_link = true;
  in.good_once.px4_checks = true;
  in.good_once.battery = true;
  in.good_once.drive_mode = true;
  in.good_once.depth_camera = true;
  in.px4.armable = false;                     // blocker, generic
  in.px4.battery_remaining_pct = 5.0f;        // blocker
  in.depth_camera.brightness = 1.0f;          // blocker
  drive_mode_state(in, "selecting", kHold);   // blocker the rover is fixing
  in.depth_camera.depth_frames = false;       // warning (was good once)
  in.navigation_available = false;            // starting, would only warn
  in.computer_hot = true;                     // warning
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "slam";           // blocker the rover is fixing
  in.map.tf_valid = false;                    // replaced by RECOVERING_SLAM
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(
    codes(result),
    (std::vector<std::string>{
      readiness::kCodeBattery, readiness::kCodeTooDark, readiness::kCodePx4Preflight,
      "RECOVERING_SLAM", readiness::kCodeDriveMode,
      readiness::kCodeNavigation,
      readiness::kCodeDepthCamera, readiness::kCodeComputerHot}));
  EXPECT_EQ(result.state, State::Check);
}

TEST(StateRules, DriveModeComesBeforePx4sReasonsForTheModeItIsIn)
{
  // In Hold without a position: getting into the drive mode is the fix, the
  // position only matters for Hold.
  Input in = ready_input();
  in.px4.armable = false;
  in.px4.preflight_codes = {preflight::kPosition};
  drive_mode_state(in, "rc", kHold);
  EXPECT_EQ(
    codes(readiness::evaluate(in)),
    (std::vector<std::string>{readiness::kCodeDriveMode, preflight::kPosition}));
}

// --- Startup grace ---------------------------------------------------------------------------

TEST(StartupGrace, NothingUpYetIsStartingNotAFault)
{
  const Result result = readiness::evaluate(power_on_input(10.0));
  EXPECT_EQ(result.state, State::Starting);
  EXPECT_FALSE(result.ready_to_arm);
  // PX4 is not there, so nothing that needs it is judged yet.
  EXPECT_EQ(
    codes(result),
    (std::vector<std::string>{
      readiness::kCodePx4Link, readiness::kCodeTrackingCamera, readiness::kCodeDepthCamera,
      readiness::kCodeMap, readiness::kCodeNavigation}));
  for (const auto & item : result.items) {
    EXPECT_EQ(item.severity, Severity::Starting) << item.code;
    EXPECT_FALSE(item.healing) << item.code;
    EXPECT_TRUE(contains(item.message, "still starting")) << item.code;
    EXPECT_TRUE(contains(item.action, "No action is needed.")) << item.code;
    EXPECT_EQ(item.would_block, item.code == readiness::kCodePx4Link) << item.code;
  }
}

TEST(StartupGrace, SameRoverAfterTheGraceNeedsTheOperator)
{
  const Result result = readiness::evaluate(power_on_input(360.0));
  EXPECT_EQ(result.state, State::Check);
  ASSERT_FALSE(result.items.empty());
  EXPECT_EQ(result.items[0].code, readiness::kCodePx4Link);
  EXPECT_EQ(result.items[0].severity, Severity::Blocker);
  for (const auto & item : result.items) {
    EXPECT_NE(item.severity, Severity::Starting) << item.code;
    EXPECT_FALSE(item.would_block) << item.code;
  }
}

TEST(StartupGrace, EndsExactlyAtTheConfiguredTime)
{
  EXPECT_EQ(readiness::evaluate(power_on_input(0.0)).state, State::Starting);
  EXPECT_EQ(readiness::evaluate(power_on_input(359.9)).state, State::Starting);
  EXPECT_EQ(readiness::evaluate(power_on_input(360.0)).state, State::Check);

  Input in = power_on_input(100.0);
  in.config.startup_grace_s = 60.0;
  EXPECT_EQ(readiness::evaluate(in).state, State::Check);
  in.config.startup_grace_s = 0.0;
  in.seconds_since_start = 0.0;
  EXPECT_EQ(readiness::evaluate(in).state, State::Check);
}

TEST(StartupGrace, ATimeThatIsNoTimeGivesNoGrace)
{
  EXPECT_EQ(readiness::evaluate(power_on_input(-1.0)).state, State::Check);
  EXPECT_EQ(
    readiness::evaluate(power_on_input(std::numeric_limits<double>::quiet_NaN())).state,
    State::Check);
}

TEST(StartupGrace, APartThatWasGoodOnceIsNeverStartingAgain)
{
  // Each part alone: lost during the grace after it had been good.
  struct Case
  {
    const char * code;
    bool readiness::PartFlags::* flag;
    void (* break_it)(Input &);
    Severity severity;
  };
  const Case cases[] = {
    {readiness::kCodePx4Link, &readiness::PartFlags::px4_link,
      [](Input & in) {in.px4.connected = false;}, Severity::Blocker},
    {readiness::kCodePx4Preflight, &readiness::PartFlags::px4_checks,
      [](Input & in) {in.px4.armable = false;}, Severity::Blocker},
    {readiness::kCodeBattery, &readiness::PartFlags::battery,
      [](Input & in) {in.px4.battery_valid = false;}, Severity::Blocker},
    {readiness::kCodeDriveMode, &readiness::PartFlags::drive_mode,
      [](Input & in) {drive_mode_state(in, "waiting", kHold);}, Severity::Blocker},
    {readiness::kCodeTrackingCamera, &readiness::PartFlags::tracking_camera,
      [](Input & in) {in.tracking_camera.has_pose = false;}, Severity::Warning},
    {readiness::kCodeDepthCamera, &readiness::PartFlags::depth_camera,
      [](Input & in) {in.depth_camera.colour_frames = false;}, Severity::Warning},
    {readiness::kCodeMap, &readiness::PartFlags::map,
      [](Input & in) {in.map.tf_valid = false;}, Severity::Warning},
    {readiness::kCodeNavigation, &readiness::PartFlags::navigation,
      [](Input & in) {in.navigation_available = false;}, Severity::Warning},
  };
  for (const auto & c : cases) {
    Input in = ready_input();
    in.seconds_since_start = 60.0;
    c.break_it(in);

    // Never good so far: starting.
    Result result = readiness::evaluate(in);
    const Item * item = find(result, c.code);
    ASSERT_NE(item, nullptr) << c.code;
    EXPECT_EQ(item->severity, Severity::Starting) << c.code;
    EXPECT_EQ(item->would_block, c.severity == Severity::Blocker) << c.code;

    // Good once: the real severity, still inside the grace.
    in.good_once.*(c.flag) = true;
    result = readiness::evaluate(in);
    item = find(result, c.code);
    ASSERT_NE(item, nullptr) << c.code;
    EXPECT_EQ(item->severity, c.severity) << c.code;
    EXPECT_FALSE(item->would_block) << c.code;
    EXPECT_FALSE(contains(item->message, "starting")) << c.code;
  }
}

TEST(StartupGrace, GoodNowReportsEachPart)
{
  const Result ready = readiness::evaluate(ready_input());
  EXPECT_TRUE(ready.good_now.px4_link);
  EXPECT_TRUE(ready.good_now.px4_checks);
  EXPECT_TRUE(ready.good_now.battery);
  EXPECT_TRUE(ready.good_now.drive_mode);
  EXPECT_TRUE(ready.good_now.tracking_camera);
  EXPECT_TRUE(ready.good_now.depth_camera);
  EXPECT_TRUE(ready.good_now.map);
  EXPECT_TRUE(ready.good_now.navigation);

  const Result nothing = readiness::evaluate(power_on_input());
  EXPECT_FALSE(nothing.good_now.px4_link);
  EXPECT_FALSE(nothing.good_now.px4_checks);
  EXPECT_FALSE(nothing.good_now.battery);
  EXPECT_FALSE(nothing.good_now.drive_mode);
  EXPECT_FALSE(nothing.good_now.tracking_camera);
  EXPECT_FALSE(nothing.good_now.depth_camera);
  EXPECT_FALSE(nothing.good_now.map);
  EXPECT_FALSE(nothing.good_now.navigation);

  // "Battery" means a reading arrived, not that the battery is full: an
  // empty one is reported at once, not as "starting".
  Input in = ready_input();
  in.px4.battery_voltage_v = 0.07f;
  EXPECT_TRUE(readiness::evaluate(in).good_now.battery);

  // PX4's checks only count as good when they pass in a drive mode.
  in = ready_input();
  drive_mode_state(in, "selecting", kHold);
  EXPECT_FALSE(readiness::evaluate(in).good_now.px4_checks);
}

// Right after power-on PX4 sits in Hold, where its checks pass without a
// position. The drive mode then waits for the tracking camera's position: a
// normal start, which must read "starting" and not send the operator to
// check anything.
TEST(StartupGrace, ChecksThatPassedInHoldDoNotEndStartingForTheDriveMode)
{
  readiness::PartFlags good_once;
  const auto step = [&good_once](Input in) {
      in.good_once = good_once;
      const Result result = readiness::evaluate(in);
      good_once.latch(result.good_now);
      return result;
    };

  Input in = ready_input();
  in.seconds_since_start = 30.0;
  drive_mode_state(in, "selecting", kHold);
  EXPECT_EQ(step(in).state, State::Starting);
  EXPECT_FALSE(good_once.px4_checks);

  drive_mode_state(in, "active", kRoverManual);
  in.seconds_since_start = 32.0;
  in.px4.armable = false;
  in.px4.preflight_codes = {preflight::kPosition};
  Result result = step(in);
  EXPECT_EQ(result.state, State::Starting);
  EXPECT_EQ(need(result, preflight::kPosition).severity, Severity::Starting);

  // Once they passed in the drive mode, losing the position is a blocker.
  in.px4.armable = true;
  in.px4.preflight_codes.clear();
  in.seconds_since_start = 60.0;
  EXPECT_EQ(step(in).state, State::Ready);
  EXPECT_TRUE(good_once.px4_checks);
  in.px4.armable = false;
  in.px4.preflight_codes = {preflight::kPosition};
  in.seconds_since_start = 90.0;
  result = step(in);
  EXPECT_EQ(result.state, State::Check);
  EXPECT_EQ(need(result, preflight::kPosition).severity, Severity::Blocker);
}

TEST(StartupGrace, LatchKeepsWhatWasGood)
{
  readiness::PartFlags once;
  readiness::PartFlags now;
  now.px4_link = true;
  now.map = true;
  once.latch(now);
  EXPECT_TRUE(once.px4_link);
  EXPECT_TRUE(once.map);
  EXPECT_FALSE(once.navigation);
  once.latch(readiness::PartFlags());  // everything bad now
  EXPECT_TRUE(once.px4_link);
  EXPECT_TRUE(once.map);
  now = readiness::PartFlags();
  now.navigation = true;
  once.latch(now);
  EXPECT_TRUE(once.px4_link);
  EXPECT_TRUE(once.navigation);
}

// The way the aggregator uses it: evaluate, latch, evaluate again.
TEST(StartupGrace, PowerOnSequence)
{
  readiness::PartFlags good_once;
  const auto step = [&good_once](Input in) {
      in.good_once = good_once;
      const Result result = readiness::evaluate(in);
      good_once.latch(result.good_now);
      return result;
    };

  // 10 s: nothing yet.
  EXPECT_EQ(step(power_on_input(10.0)).state, State::Starting);

  // 40 s: PX4 is up in Hold, the rover selects its mode; cameras not yet.
  Input in = ready_input();
  in.seconds_since_start = 40.0;
  drive_mode_state(in, "selecting", kHold);
  in.depth_camera = readiness::DepthCameraFacts();
  in.tracking_camera.answering = false;
  in.tracking_camera.has_pose = false;
  in.map.tf_valid = false;
  in.navigation_available = false;
  Result result = step(in);
  EXPECT_EQ(result.state, State::Starting);
  ASSERT_NE(find(result, readiness::kCodeDriveMode), nullptr);
  EXPECT_EQ(need(result, readiness::kCodeDriveMode).severity, Severity::Starting);

  // 45 s: drive mode active, the rest still coming: ready to arm already.
  drive_mode_state(in, "active", kRoverManual);
  in.seconds_since_start = 45.0;
  result = step(in);
  EXPECT_EQ(result.state, State::Ready);
  EXPECT_EQ(result.items.size(), 4u);

  // 300 s: everything up.
  in = ready_input();
  in.seconds_since_start = 300.0;
  result = step(in);
  EXPECT_EQ(result.state, State::Ready);
  EXPECT_TRUE(result.items.empty());

  // 320 s, still inside the grace: PX4 falls back to Hold and the depth
  // camera stops. Both were good, so neither is "starting".
  drive_mode_state(in, "selecting", kHold);
  in.depth_camera.colour_frames = false;
  in.seconds_since_start = 320.0;
  result = step(in);
  EXPECT_EQ(result.state, State::Recovering);
  ASSERT_NE(find(result, readiness::kCodeDriveMode), nullptr);
  EXPECT_EQ(need(result, readiness::kCodeDriveMode).severity, Severity::Blocker);
  ASSERT_NE(find(result, readiness::kCodeDepthCamera), nullptr);
  EXPECT_EQ(need(result, readiness::kCodeDepthCamera).severity, Severity::Warning);
}

TEST(StartupGrace, OnlyWhatCanStillComeUpIsStarting)
{
  // Inside the grace and never good, but waiting does not help: say it now.
  Input in = ready_input();
  in.seconds_since_start = 20.0;
  in.px4.battery_voltage_v = 0.07f;                 // no battery
  EXPECT_EQ(need(readiness::evaluate(in), readiness::kCodeBattery).severity, Severity::Blocker);

  in = ready_input();
  in.seconds_since_start = 20.0;
  in.px4.battery_remaining_pct = 3.0f;              // empty battery
  EXPECT_EQ(need(readiness::evaluate(in), readiness::kCodeBattery).severity, Severity::Blocker);

  for (const char * state : {"rc", "operator", "off", "failed"}) {
    in = ready_input();
    in.seconds_since_start = 20.0;
    drive_mode_state(in, state, std::string(state) == "operator" ? kOffboard : kHold);
    const Result result = readiness::evaluate(in);
    const Item * item = find(result, readiness::kCodeDriveMode);
    ASSERT_NE(item, nullptr) << state;
    EXPECT_EQ(item->severity, Severity::Blocker) << state;
  }

  for (const char * code : {preflight::kRcSignal, preflight::kBattery, preflight::kEsc}) {
    in = ready_input();
    in.seconds_since_start = 20.0;
    in.px4.armable = false;
    in.px4.preflight_codes = {code};
    const Result result = readiness::evaluate(in);
    const Item * item = find(result, code);
    ASSERT_NE(item, nullptr) << code;
    EXPECT_EQ(item->severity, Severity::Blocker) << code;
  }
}

TEST(StartupGrace, WhatComesUpByItselfIsStarting)
{
  Input in = ready_input();
  in.seconds_since_start = 20.0;
  in.px4.battery_valid = false;  // PX4 has not sent a battery status yet
  const Result battery = readiness::evaluate(in);
  const Item * item = find(battery, readiness::kCodeBattery);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->severity, Severity::Starting);
  EXPECT_TRUE(item->would_block);

  for (const char * state : {"", "waiting", "selecting"}) {
    in = ready_input();
    in.seconds_since_start = 20.0;
    if (std::string(state).empty()) {
      in.drive_mode = readiness::DriveModeStatus();
      in.px4.nav_state = kHold;
    } else {
      drive_mode_state(in, state, kHold);
    }
    const Result result = readiness::evaluate(in);
    item = find(result, readiness::kCodeDriveMode);
    ASSERT_NE(item, nullptr) << state;
    EXPECT_EQ(item->severity, Severity::Starting) << state;
    EXPECT_FALSE(item->healing) << state;
    EXPECT_EQ(result.state, State::Starting) << state;
  }

  for (const char * code :
    {preflight::kPosition, preflight::kAttitude, preflight::kModeNotResponding})
  {
    in = ready_input();
    in.seconds_since_start = 20.0;
    in.px4.armable = false;
    in.px4.preflight_codes = {code};
    const Result result = readiness::evaluate(in);
    item = find(result, code);
    ASSERT_NE(item, nullptr) << code;
    EXPECT_EQ(item->severity, Severity::Starting) << code;
    EXPECT_TRUE(item->would_block) << code;
  }
}

// --- Bench mode --------------------------------------------------------------------------------

TEST(BenchMode, MissingBatteryAndDarkRoomOnlyWarn)
{
  Input in = ready_input();
  in.config.bench_mode = true;
  in.px4.battery_voltage_v = 0.07f;
  in.px4.battery_remaining_pct = 0.0f;
  in.depth_camera.brightness = 0.3f;
  const Result result = readiness::evaluate(in);
  EXPECT_TRUE(result.bench_mode);
  EXPECT_EQ(
    codes(result),
    (std::vector<std::string>{readiness::kCodeBattery, readiness::kCodeTooDark}));
  for (const auto & item : result.items) {
    EXPECT_EQ(item.severity, Severity::Warning) << item.code;
  }
  EXPECT_EQ(result.state, State::Ready);
  EXPECT_TRUE(result.ready_to_arm);

  // The same rover outside bench mode.
  in.config.bench_mode = false;
  const Result strict = readiness::evaluate(in);
  EXPECT_FALSE(strict.bench_mode);
  EXPECT_EQ(strict.state, State::Check);
  for (const auto & item : strict.items) {
    EXPECT_EQ(item.severity, Severity::Blocker) << item.code;
  }
}

TEST(BenchMode, DoesNotOverridePx4)
{
  // PX4 itself refuses to arm: bench mode changes nothing about that.
  Input in = ready_input();
  in.config.bench_mode = true;
  in.px4.armable = false;
  Result result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Check);
  only_item(result, readiness::kCodePx4Preflight, Severity::Blocker);

  in.px4.preflight_codes = {preflight::kBattery};
  in.px4.battery_remaining_pct = 3.0f;
  result = readiness::evaluate(in);
  EXPECT_EQ(result.state, State::Check);
  // PX4's battery reason stays a blocker next to the rover's warning.
  ASSERT_NE(find(result, preflight::kBattery), nullptr);
  EXPECT_EQ(need(result, preflight::kBattery).severity, Severity::Blocker);
  ASSERT_NE(find(result, readiness::kCodeBattery), nullptr);
  EXPECT_EQ(need(result, readiness::kCodeBattery).severity, Severity::Warning);
  EXPECT_EQ(result.items[0].code, preflight::kBattery);
}

TEST(BenchMode, DoesNotTouchTheOtherBlockers)
{
  Input in = ready_input();
  in.config.bench_mode = true;
  drive_mode_state(in, "rc", kHold);
  EXPECT_EQ(readiness::evaluate(in).state, State::Check);

  in = ready_input();
  in.config.bench_mode = true;
  in.px4.connected = false;
  EXPECT_EQ(readiness::evaluate(in).state, State::Check);

  in = ready_input();
  in.config.bench_mode = true;
  drive_mode_state(in, "operator", kManual);
  EXPECT_FALSE(readiness::evaluate(in).ready_to_arm);
}

TEST(Battery, RoverAndPx4BatteryReasonsBecomeOneItem)
{
  Input in = ready_input();
  in.px4.battery_remaining_pct = 3.0f;
  in.px4.armable = false;
  in.px4.preflight_codes = {preflight::kBattery};
  const Result result = readiness::evaluate(in);
  // One battery item, and the failed checks count as explained.
  only_item(result, readiness::kCodeBattery, Severity::Blocker);

  // PX4 reports a battery fault the rover-side numbers do not show.
  in.px4.battery_remaining_pct = 80.0f;
  only_item(readiness::evaluate(in), preflight::kBattery, Severity::Blocker);
}

// --- Supervisor ----------------------------------------------------------------------------------

TEST(Supervisor, StateIsPassedOn)
{
  Input in = ready_input();
  EXPECT_EQ(readiness::evaluate(in).supervisor_state, "off");
  for (const char * state : {"watching", "acting", "gave_up", "paused", "dry-run"}) {
    in.supervisor = supervisor(state);
    EXPECT_EQ(readiness::evaluate(in).supervisor_state, state);
  }
  in.supervisor.state.clear();
  EXPECT_EQ(readiness::evaluate(in).supervisor_state, "off");
}

TEST(Supervisor, WatchingChangesNothing)
{
  Input in = ready_input();
  in.supervisor = supervisor("watching");
  const Result result = readiness::evaluate(in);
  EXPECT_TRUE(result.ready_to_arm);
  EXPECT_TRUE(result.items.empty());
}

TEST(Supervisor, ActingOnAPartBlocksAndSaysTheRoverIsRestartingIt)
{
  const std::map<std::string, std::pair<std::string, std::string>> parts = {
    {"monitor", {"Health monitor", "The rover is restarting its health monitor."}},
    {"px4_link", {"Flight controller",
        "The rover is restarting the link to the flight controller."}},
    {"drive_mode", {"Drive mode", "The rover is restarting the drive program."}},
    {"depth_camera", {"Depth camera", "The rover is restarting the depth camera."}},
    {"tracking_camera", {"Tracking camera",
        "The rover is restarting the tracking camera. The depth camera restarts with it."}},
    {"slam", {"Map", "The rover is restarting the map."}},
    {"navigation", {"Navigation", "The rover is restarting navigation."}},
  };
  for (const auto & [part, text] : parts) {
    Input in = ready_input();
    in.supervisor = supervisor("acting");
    in.supervisor.acting_on = part;
    in.supervisor.action = "restarting rover-whatever.service (try 1 of 2)";
    const Result result = readiness::evaluate(in);
    std::string code = "RECOVERING_" + part;
    std::transform(
      code.begin(), code.end(), code.begin(),
      [](unsigned char c) {return static_cast<char>(std::toupper(c));});
    const Item item = only_item(result, code, Severity::Blocker);
    EXPECT_TRUE(item.healing) << part;
    EXPECT_EQ(item.part, text.first) << part;
    // The rover's own words, never the supervisor's log line.
    EXPECT_EQ(item.message, text.second) << part;
    EXPECT_EQ(item.action, "No action is needed. Wait until it is ready.") << part;
    EXPECT_EQ(result.state, State::Recovering) << part;
    EXPECT_FALSE(result.ready_to_arm) << part;
  }
}

TEST(Supervisor, ActingOnAnUnknownPartStillBlocks)
{
  Input in = ready_input();
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "recorder";
  const Result result = readiness::evaluate(in);
  const Item item = only_item(result, "RECOVERING_RECORDER", Severity::Blocker);
  EXPECT_EQ(item.part, "Rover");
  EXPECT_EQ(item.message, "The rover is restarting one of its parts.");
  EXPECT_EQ(result.state, State::Recovering);
}

TEST(Supervisor, ActingCountsWheneverAPartIsNamed)
{
  // The example file of design D4 names a part while the state reads
  // "watching": a named part means a restart is running.
  Input in = ready_input();
  in.supervisor = supervisor("watching");
  in.supervisor.acting_on = "depth_camera";
  const Result result = readiness::evaluate(in);
  EXPECT_NE(find(result, "RECOVERING_DEPTH_CAMERA"), nullptr);
  EXPECT_EQ(result.state, State::Recovering);

  // "acting" without a part: nothing to say, nothing to block on.
  in.supervisor = supervisor("acting");
  EXPECT_TRUE(readiness::evaluate(in).ready_to_arm);
}

TEST(Supervisor, TheRestartedPartsOwnItemIsReplaced)
{
  // Depth camera down and being restarted: one item, and it does not send
  // the operator to the cable.
  Input in = ready_input();
  in.depth_camera = readiness::DepthCameraFacts();
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "depth_camera";
  Result result = readiness::evaluate(in);
  only_item(result, "RECOVERING_DEPTH_CAMERA", Severity::Blocker);
  EXPECT_EQ(result.state, State::Recovering);

  // PX4 link down and being restarted: RECOVERING, not CHECK.
  in = ready_input();
  in.px4.connected = false;
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "px4_link";
  result = readiness::evaluate(in);
  only_item(result, "RECOVERING_PX4_LINK", Severity::Blocker);
  EXPECT_EQ(result.state, State::Recovering);

  // Drive program being restarted while PX4 sits in Hold.
  in = ready_input();
  in.drive_mode = readiness::DriveModeStatus();
  in.px4.nav_state = kHold;
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "drive_mode";
  result = readiness::evaluate(in);
  only_item(result, "RECOVERING_DRIVE_MODE", Severity::Blocker);
  EXPECT_EQ(result.state, State::Recovering);

  // Map and navigation.
  in = ready_input();
  in.map.tf_valid = false;
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "slam";
  only_item(readiness::evaluate(in), "RECOVERING_SLAM", Severity::Blocker);
  in = ready_input();
  in.navigation_available = false;
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "navigation";
  only_item(readiness::evaluate(in), "RECOVERING_NAVIGATION", Severity::Blocker);
}

TEST(Supervisor, TrackingCameraRestartCoversTheDepthCamera)
{
  // The two cameras share a USB hub and restart together.
  Input in = ready_input();
  in.tracking_camera.answering = false;
  in.tracking_camera.has_pose = false;
  in.depth_camera = readiness::DepthCameraFacts();
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "tracking_camera";
  const Result result = readiness::evaluate(in);
  only_item(result, "RECOVERING_TRACKING_CAMERA", Severity::Blocker);

  // Not the other way round.
  in.supervisor.acting_on = "depth_camera";
  const Result other = readiness::evaluate(in);
  EXPECT_NE(find(other, readiness::kCodeTrackingCamera), nullptr);
  EXPECT_EQ(find(other, readiness::kCodeDepthCamera), nullptr);
}

TEST(Supervisor, AModeChosenByTheOperatorIsNotReplaced)
{
  // The supervisor restarts the drive program while the mode switch is on
  // Manual: the switch is still the operator's to move.
  Input in = ready_input();
  drive_mode_state(in, "operator", kManual);
  in.supervisor = supervisor("acting");
  in.supervisor.acting_on = "drive_mode";
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(
    codes(result),
    (std::vector<std::string>{readiness::kCodeDriveMode, "RECOVERING_DRIVE_MODE"}));
  EXPECT_EQ(result.state, State::Check);
}

TEST(Supervisor, GaveUpLeavesOnlyThePowerCycle)
{
  Input in = ready_input();
  in.supervisor = supervisor("gave_up");
  in.supervisor.gave_up = {"slam", "navigation"};
  in.map.tf_valid = false;
  in.navigation_available = false;
  const Result result = readiness::evaluate(in);
  for (const char * code : {readiness::kCodeMap, readiness::kCodeNavigation}) {
    const Item * item = find(result, code);
    ASSERT_NE(item, nullptr) << code;
    EXPECT_EQ(item->action, kPowerCycle) << code;
    EXPECT_FALSE(item->healing) << code;
    EXPECT_EQ(item->severity, Severity::Warning) << code;
  }
  EXPECT_TRUE(result.ready_to_arm);  // warnings still do not block
}

// Design D2 gives a part the supervisor gave up on the power cycle as its
// action. A part with a physical check keeps it, after the power cycle, for
// when that does not help.
TEST(Supervisor, GaveUpPutsThePowerCycleFirstAndKeepsThePhysicalCheck)
{
  Input in = ready_input();
  in.supervisor = supervisor("gave_up");
  in.supervisor.gave_up = {"depth_camera", "tracking_camera", "px4_link"};
  in.depth_camera.colour_frames = false;
  in.tracking_camera.answering = false;
  in.tracking_camera.has_pose = false;
  Result result = readiness::evaluate(in);
  EXPECT_EQ(
    need(result, readiness::kCodeDepthCamera).action,
    std::string(kPowerCycle) + " If that fails, check the cable of the depth camera.");
  EXPECT_EQ(
    need(result, readiness::kCodeTrackingCamera).action,
    std::string(kPowerCycle) + " If that fails, check the cable of the tracking camera.");

  // Running without a pose: the check is about cover and light.
  in.tracking_camera.answering = true;
  result = readiness::evaluate(in);
  EXPECT_EQ(
    need(result, readiness::kCodeTrackingCamera).action,
    std::string(kPowerCycle) +
    " If that fails, check that nothing covers the tracking camera and that there is enough light.");

  in.px4.connected = false;
  result = readiness::evaluate(in);
  const Item * link = find(result, readiness::kCodePx4Link);
  ASSERT_NE(link, nullptr);
  EXPECT_EQ(link->severity, Severity::Blocker);
  EXPECT_FALSE(link->healing);
  EXPECT_EQ(
    link->action,
    std::string(kPowerCycle) +
    " If that fails, check the cables between the flight controller and the rover's computer.");
  EXPECT_EQ(result.state, State::Check);
}

TEST(Supervisor, GaveUpEndsTheStartupGraceForThatPart)
{
  // The rover tried and stopped trying: that is no longer "starting".
  Input in = power_on_input(30.0);
  in.supervisor = supervisor("gave_up");
  in.supervisor.gave_up = {"depth_camera"};
  const Result result = readiness::evaluate(in);
  const Item * item = find(result, readiness::kCodeDepthCamera);
  ASSERT_NE(item, nullptr);
  EXPECT_EQ(item->severity, Severity::Warning);
  EXPECT_TRUE(starts_with(item->action, kPowerCycle));
  // The others keep starting.
  EXPECT_EQ(need(result, readiness::kCodeMap).severity, Severity::Starting);
}

TEST(Supervisor, GaveUpOnAPartThatWorksAgainSaysNothing)
{
  Input in = ready_input();
  in.supervisor = supervisor("gave_up");
  in.supervisor.gave_up = {"depth_camera", "monitor"};
  const Result result = readiness::evaluate(in);
  EXPECT_TRUE(result.items.empty());
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(Supervisor, WaitingMarksThePartAsLookedAfter)
{
  // PX4 link down, and the supervisor has it on its list: the rover is on
  // it, the operator is not needed yet.
  Input in = ready_input();
  in.px4.connected = false;
  in.supervisor = supervisor("watching");
  in.supervisor.waiting = {"px4_link"};
  Result result = readiness::evaluate(in);
  const Item link = only_item(result, readiness::kCodePx4Link, Severity::Blocker);
  EXPECT_TRUE(link.healing);
  // The physical check stays: a loose cable does not fix itself.
  EXPECT_TRUE(contains(link.action, "Check the cables"));
  EXPECT_TRUE(contains(link.action, "also trying to fix this by itself"));
  EXPECT_EQ(result.state, State::Recovering);

  // A warning stays a warning.
  in = ready_input();
  in.map.tf_valid = false;
  in.supervisor = supervisor("watching");
  in.supervisor.waiting = {"slam", "navigation"};
  result = readiness::evaluate(in);
  const Item map = only_item(result, readiness::kCodeMap, Severity::Warning);
  EXPECT_TRUE(map.healing);
  EXPECT_EQ(map.action, "No action is needed. The rover is fixing this by itself.");
  EXPECT_TRUE(result.ready_to_arm);
}

TEST(Supervisor, StartingWinsOverWaiting)
{
  Input in = power_on_input(30.0);
  in.supervisor = supervisor("watching");
  in.supervisor.waiting = {"px4_link", "slam"};
  const Result result = readiness::evaluate(in);
  EXPECT_EQ(need(result, readiness::kCodePx4Link).severity, Severity::Starting);
  EXPECT_FALSE(need(result, readiness::kCodePx4Link).healing);
  EXPECT_EQ(result.state, State::Starting);
}

// A supervisor that only logs, is paused or is gone repairs nothing, so the
// verdict may not promise a repair or hide the part's own item.
TEST(Supervisor, DryRunPausedAndOffDoNotCountAsRepairing)
{
  for (const char * state : {"dry-run", "paused", "off"}) {
    Input in = ready_input();
    in.depth_camera = readiness::DepthCameraFacts();
    in.map.tf_valid = false;
    in.supervisor = supervisor(state);
    in.supervisor.acting_on = "depth_camera";
    in.supervisor.gave_up = {"slam"};
    in.supervisor.waiting = {"depth_camera"};
    const Result result = readiness::evaluate(in);
    EXPECT_EQ(find(result, "RECOVERING_DEPTH_CAMERA"), nullptr) << state;
    const Item * camera = find(result, readiness::kCodeDepthCamera);
    ASSERT_NE(camera, nullptr) << state;
    EXPECT_FALSE(camera->healing) << state;
    EXPECT_TRUE(contains(camera->action, "If this stays")) << state;
    const Item * map = find(result, readiness::kCodeMap);
    ASSERT_NE(map, nullptr) << state;
    EXPECT_NE(map->action, kPowerCycle) << state;
    EXPECT_TRUE(result.ready_to_arm) << state;
  }

  // mode=dry-run with a state that reads like acting.
  Input in = ready_input();
  in.supervisor = supervisor("acting");
  in.supervisor.mode = "dry-run";
  in.supervisor.acting_on = "slam";
  EXPECT_TRUE(readiness::evaluate(in).ready_to_arm);
}

TEST(Supervisor, StaleStateFileIsNoSupervisor)
{
  // A supervisor that died in the middle of a restart: 100 s later its file
  // still says "acting". Through the same path the aggregator uses.
  const auto parsed = readiness::parse_supervisor_state(
    "updated=1795000000\nmode=active\nstate=acting\nacting_on=depth_camera\n"
    "gave_up=slam\nwaiting=navigation\n");
  ASSERT_TRUE(parsed.has_value());

  Input in = ready_input();
  in.depth_camera = readiness::DepthCameraFacts();
  in.map.tf_valid = false;

  in.supervisor = readiness::effective_supervisor_state(parsed, 1795000000 + 5, 15.0);
  Result result = readiness::evaluate(in);
  EXPECT_EQ(result.supervisor_state, "acting");
  EXPECT_NE(find(result, "RECOVERING_DEPTH_CAMERA"), nullptr);
  EXPECT_EQ(result.state, State::Recovering);

  in.supervisor = readiness::effective_supervisor_state(parsed, 1795000000 + 100, 15.0);
  result = readiness::evaluate(in);
  EXPECT_EQ(result.supervisor_state, "off");
  EXPECT_EQ(find(result, "RECOVERING_DEPTH_CAMERA"), nullptr);
  ASSERT_NE(find(result, readiness::kCodeDepthCamera), nullptr);
  EXPECT_TRUE(contains(need(result, readiness::kCodeDepthCamera).action, "Check the cable"));
  ASSERT_NE(find(result, readiness::kCodeMap), nullptr);
  EXPECT_NE(need(result, readiness::kCodeMap).action, kPowerCycle);
  // Warnings only: the dead supervisor must not keep arming blocked either.
  EXPECT_EQ(result.state, State::Ready);
}

// --- What must never happen ------------------------------------------------------------------------

namespace
{

// One input, every dimension drawn independently.
Input random_input(std::mt19937 & rng)
{
  const auto pick = [&rng](int n) {
      return std::uniform_int_distribution<int>(0, n - 1)(rng);
    };
  const auto coin = [&pick]() {return pick(2) == 1;};
  const float nan = std::numeric_limits<float>::quiet_NaN();

  Input in;
  const double times[] = {-1.0, 0.0, 30.0, 359.0, 360.0, 5000.0};
  in.seconds_since_start = times[pick(6)];
  in.config.bench_mode = coin();
  in.good_once.px4_link = coin();
  in.good_once.px4_checks = coin();
  in.good_once.battery = coin();
  in.good_once.drive_mode = coin();
  in.good_once.tracking_camera = coin();
  in.good_once.depth_camera = coin();
  in.good_once.map = coin();
  in.good_once.navigation = coin();

  in.px4.connected = pick(4) != 0;
  in.px4.status_valid = pick(4) != 0;
  in.px4.armed = pick(4) == 0;
  in.px4.armable = coin();
  const int nav_states[] = {-1, 0, 4, 14, 18, 22, 23, 24, 30, 31};
  in.px4.nav_state = nav_states[pick(10)];
  in.px4.battery_valid = pick(4) != 0;
  const float voltages[] = {0.07f, 4.99f, 5.0f, 12.3f, nan};
  in.px4.battery_voltage_v = voltages[pick(5)];
  const float charges[] = {-100.0f, 0.0f, 17.0f, 20.0f, 80.0f, nan};
  in.px4.battery_remaining_pct = charges[pick(6)];
  in.px4.rc_connected = coin();
  const char * const all_codes[] = {
    preflight::kRcSignal, preflight::kPosition, preflight::kAttitude, preflight::kBattery,
    preflight::kEsc, preflight::kModeNotResponding, "SOMETHING_NEW"};
  for (const char * code : all_codes) {
    if (pick(4) == 0) {
      in.px4.preflight_codes.push_back(code);
    }
  }

  in.depth_camera.connected = pick(4) != 0;
  in.depth_camera.colour_frames = pick(4) != 0;
  in.depth_camera.depth_frames = pick(4) != 0;
  const float brightness[] = {-1.0f, 0.0f, 0.3f, 7.9f, 8.0f, 26.0f, nan};
  in.depth_camera.brightness = brightness[pick(7)];
  in.tracking_camera.expected = pick(4) != 0;
  in.tracking_camera.answering = coin();
  in.tracking_camera.has_pose = coin();
  in.map.tf_valid = pick(4) != 0;
  const float ages[] = {-92.0f, 100.0f, 6000.0f, nan};
  in.map.tf_age_ms = ages[pick(4)];
  in.navigation_available = coin();
  in.computer_hot = pick(4) == 0;
  in.disk_low = pick(4) == 0;

  const char * const drive_states[] = {
    "", "off", "waiting", "selecting", "active", "rc", "operator", "armed", "failed"};
  const std::string drive_state = drive_states[pick(9)];
  if (!drive_state.empty()) {
    in.drive_mode.valid = true;
    in.drive_mode.mode = "RoverManual";
    in.drive_mode.nav_state = kRoverManual;
    in.drive_mode.state = drive_state;
  }

  const char * const supervisor_states[] = {
    "off", "watching", "acting", "gave_up", "paused", "dry-run"};
  const char * const part_ids[] = {
    "monitor", "px4_link", "drive_mode", "depth_camera", "tracking_camera", "slam",
    "navigation", "recorder"};
  in.supervisor = supervisor(supervisor_states[pick(6)]);
  if (pick(8) == 0) {
    in.supervisor.mode = "dry-run";
  }
  if (pick(3) == 0) {
    in.supervisor.acting_on = part_ids[pick(8)];
  }
  for (const char * part : part_ids) {
    if (pick(6) == 0) {
      in.supervisor.gave_up.push_back(part);
    }
    if (pick(6) == 0) {
      in.supervisor.waiting.push_back(part);
    }
  }
  return in;
}

bool in_external_mode(int nav_state)
{
  return nav_state >= 23 && nav_state <= 30;
}

// Lower-case words of a text, for the wording checks.
std::vector<std::string> words_of(const std::string & text)
{
  std::vector<std::string> words;
  std::string word;
  for (const char c : text) {
    const auto u = static_cast<unsigned char>(c);
    if (std::isalnum(u) || c == '_') {
      word.push_back(static_cast<char>(std::tolower(u)));
    } else if (!word.empty()) {
      words.push_back(word);
      word.clear();
    }
  }
  if (!word.empty()) {
    words.push_back(word);
  }
  return words;
}

using CatalogueRow = std::tuple<std::string, std::string, bool, std::string, std::string,
    std::string>;  // code, severity, healing, part, message, action

// Every distinct item the sweep below produces.
std::set<CatalogueRow> & catalogue()
{
  static std::set<CatalogueRow> rows;
  return rows;
}

constexpr int kSweepSize = 400000;

}  // namespace

TEST(Invariants, ReadyNeedsEveryFactPx4AndTheRoverRequire)
{
  std::mt19937 rng(20261122);
  int ready = 0;
  int states[5] = {0, 0, 0, 0, 0};
  for (int i = 0; i < kSweepSize; ++i) {
    const Input in = random_input(rng);
    const Result result = readiness::evaluate(in);
    ++states[static_cast<int>(result.state)];

    // ready_to_arm is the READY state, nothing else.
    ASSERT_EQ(result.ready_to_arm, result.state == State::Ready);

    const bool px4_ok = in.px4.connected && in.px4.status_valid;
    ASSERT_EQ(result.state == State::Armed, px4_ok && in.px4.armed);

    bool blocker = false;
    bool starting_blocker = false;
    for (const auto & item : result.items) {
      blocker = blocker || item.severity == Severity::Blocker;
      starting_blocker = starting_blocker ||
        (item.severity == Severity::Starting && item.would_block);

      // Every item names a part, says what is wrong and what to do.
      ASSERT_FALSE(item.code.empty());
      ASSERT_FALSE(item.part.empty()) << item.code;
      ASSERT_FALSE(item.message.empty()) << item.code;
      ASSERT_FALSE(item.action.empty()) << item.code;
      // would_block belongs to "starting" items, and those are not healing.
      ASSERT_TRUE(item.severity == Severity::Starting || !item.would_block) << item.code;
      ASSERT_TRUE(item.severity != Severity::Starting || !item.healing) << item.code;
      catalogue().emplace(
        item.code, readiness::to_string(item.severity), item.healing, item.part,
        item.message, item.action);
    }

    if (result.ready_to_arm) {
      ++ready;
      // PX4 is there, says disarmed and armable, and is in a drive mode.
      ASSERT_TRUE(px4_ok);
      ASSERT_FALSE(in.px4.armed);
      ASSERT_TRUE(in.px4.armable);
      ASSERT_TRUE(in_external_mode(in.px4.nav_state));
      ASSERT_NE(in.px4.nav_state, kManual);
      // Nothing blocks and nothing that would block is still starting.
      ASSERT_FALSE(blocker);
      ASSERT_FALSE(starting_blocker);
      // The supervisor is not in the middle of a restart.
      const bool live = (in.supervisor.state == "watching" ||
        in.supervisor.state == "acting" || in.supervisor.state == "gave_up") &&
        in.supervisor.mode != "dry-run";
      ASSERT_FALSE(live && !in.supervisor.acting_on.empty());
      if (!in.config.bench_mode) {
        // A battery with a fresh reading above both thresholds ...
        ASSERT_TRUE(in.px4.battery_valid);
        ASSERT_GE(in.px4.battery_voltage_v, 5.0f);
        ASSERT_GE(in.px4.battery_remaining_pct, 20.0f);
        // ... and no measured darkness.
        const bool dark = in.depth_camera.connected && in.depth_camera.brightness >= 0.0f &&
          in.depth_camera.brightness < 8.0f;
        ASSERT_FALSE(dark);
      }
    }
    // The other direction: a blocker never comes with READY.
    if (blocker) {
      ASSERT_NE(result.state, State::Ready);
    }
  }
  // The sweep is only worth something if it reaches every state.
  EXPECT_GT(ready, 100);
  for (const int count : states) {
    EXPECT_GT(count, 100);
  }
}

TEST(Invariants, SameInputSameResult)
{
  std::mt19937 rng(7);
  for (int i = 0; i < 2000; ++i) {
    const Input in = random_input(rng);
    const Result a = readiness::evaluate(in);
    const Result b = readiness::evaluate(in);
    ASSERT_EQ(a.state, b.state);
    ASSERT_EQ(codes(a), codes(b));
  }
}

// The texts are read by someone who does not know how the rover is built.
TEST(Wording, PlainWordsShortSentencesNoComponentNames)
{
  if (catalogue().empty()) {
    std::mt19937 rng(20261122);
    for (int i = 0; i < kSweepSize; ++i) {
      for (const auto & item : readiness::evaluate(random_input(rng)).items) {
        catalogue().emplace(
          item.code, readiness::to_string(item.severity), item.healing, item.part,
          item.message, item.action);
      }
    }
  }
  ASSERT_GT(catalogue().size(), 40u);

  // Names of components and of the software stack.
  const std::set<std::string> banned = {
    "px4", "xrce", "dds", "ekf", "ekf2", "nav_state", "uorb", "topic", "topics", "node",
    "nodes", "slam", "nav2", "t265", "d435i", "realsense", "esc", "imu", "mqtt", "ros",
    "ros2", "tf", "rtabmap", "systemd", "supervisor", "container", "docker", "unit",
    "service", "failsafe", "preflight", "vio", "odometry", "odom", "usb", "uart",
    "transform", "jetson", "xavier", "rovermanual", "external", "offboard", "mavlink",
    "agent", "daemon", "process", "driver", "firmware", "kernel"};

  for (const auto & [code, severity, healing, part, message, action] : catalogue()) {
    (void)severity;
    (void)healing;
    for (const std::string & text : {part, message, action}) {
      for (const auto & word : words_of(text)) {
        EXPECT_EQ(banned.count(word), 0u) << code << ": '" << word << "' in: " << text;
      }
    }
    for (const std::string & text : {message, action}) {
      // Whole sentences, each short enough to read at a glance.
      EXPECT_TRUE(std::isupper(static_cast<unsigned char>(text.front()))) << code << ": " << text;
      EXPECT_EQ(text.back(), '.') << code << ": " << text;
      EXPECT_EQ(text.find("  "), std::string::npos) << code << ": " << text;
      size_t start = 0;
      while (start < text.size()) {
        size_t end = text.find(". ", start);
        end = end == std::string::npos ? text.size() : end + 1;
        const std::string sentence = text.substr(start, end - start);
        EXPECT_LE(words_of(sentence).size(), 16u) << code << ": " << sentence;
        start = end + 1;
      }
    }
    // A part is a short label, not a sentence.
    EXPECT_LE(words_of(part).size(), 2u) << code << ": " << part;
    EXPECT_EQ(part.find('.'), std::string::npos) << code << ": " << part;
  }
}

// Not a check: prints every distinct item the rules can produce, for the
// people who review the wording. Run with --gtest_filter=Wording.*
TEST(Wording, PrintCatalogue)
{
  if (catalogue().empty()) {
    std::mt19937 rng(20261122);
    for (int i = 0; i < kSweepSize; ++i) {
      for (const auto & item : readiness::evaluate(random_input(rng)).items) {
        catalogue().emplace(
          item.code, readiness::to_string(item.severity), item.healing, item.part,
          item.message, item.action);
      }
    }
  }
  std::printf("CATALOGUE: %zu distinct items\n", catalogue().size());
  for (const auto & [code, severity, healing, part, message, action] : catalogue()) {
    std::printf(
      "CATALOGUE | %s | %s%s | %s | %s | %s\n", code.c_str(), severity.c_str(),
      healing ? ", healing" : "", part.c_str(), message.c_str(), action.c_str());
  }
  SUCCEED();
}
