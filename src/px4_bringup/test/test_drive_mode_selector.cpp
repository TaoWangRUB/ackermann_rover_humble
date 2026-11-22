// Copyright 2026, Tao Wang. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <ostream>
#include <string>
#include <vector>

#include "px4_bringup/drive_mode_selector.hpp"

namespace px4_bringup
{
// Lets gtest print a state by name when an expectation fails.
void PrintTo(DriveModeState state, std::ostream * os)
{
  *os << drive_mode_state_name(state);
}
}  // namespace px4_bringup

using px4_bringup::DriveModeDecision;
using px4_bringup::DriveModeInputs;
using px4_bringup::DriveModeSelector;
using px4_bringup::DriveModeSelectorConfig;
using px4_bringup::DriveModeState;
using px4_bringup::format_drive_mode_status;

namespace
{

constexpr uint8_t kOwn = 23;  // RoverManual on the rover: External 1
constexpr uint8_t kHold = 4;
constexpr uint8_t kManual = 0;
constexpr uint8_t kOffboard = 14;
constexpr uint8_t kOtherExternal = 24;

// The remote control as PX4's failsafe_flags describe it.
enum class Rc {Unknown, Connected, Lost};

DriveModeSelectorConfig enabled_config()
{
  DriveModeSelectorConfig config;
  config.enabled = true;
  config.own_mode_id = kOwn;
  return config;
}

// PX4 is sending vehicle_status with this content.
DriveModeInputs px4(uint8_t nav_state, bool armed = false, Rc rc = Rc::Unknown)
{
  DriveModeInputs in;
  in.px4_data_fresh = true;
  in.armed = armed;
  in.nav_state = nav_state;
  in.rc_state_known = rc != Rc::Unknown;
  in.rc_connected = rc == Rc::Connected;
  return in;
}

// No vehicle_status for 2 s.
DriveModeInputs no_px4()
{
  return DriveModeInputs();
}

// A selector whose session reached its own mode at t = 0, so "startup done".
DriveModeSelector started_selector()
{
  DriveModeSelector selector(enabled_config());
  EXPECT_EQ(selector.update(px4(kOwn), 0.0).state, DriveModeState::Active);
  EXPECT_TRUE(selector.startupDone());
  return selector;
}

// Selectors in every internal situation the rules distinguish, each with the
// time at which it was left.
struct Prepared
{
  std::string name;
  DriveModeSelector selector;
  double now_s;
};

std::vector<Prepared> prepared_selectors()
{
  std::vector<Prepared> list;

  list.push_back({"new", DriveModeSelector(enabled_config()), 0.0});

  {
    DriveModeSelector selector(enabled_config());
    selector.update(no_px4(), 0.0);
    list.push_back({"waiting", selector, 0.0});
  }
  {
    DriveModeSelector selector(enabled_config());
    selector.update(px4(kHold), 0.0);
    list.push_back({"selecting, one request made", selector, 0.0});
  }
  {
    DriveModeSelector selector(enabled_config());
    selector.update(px4(kOwn), 0.0);
    list.push_back({"startup done by the own mode", selector, 0.0});
  }
  {
    DriveModeSelector selector(enabled_config());
    selector.update(px4(kManual), 0.0);
    list.push_back({"startup done by a foreign mode", selector, 0.0});
  }
  {
    DriveModeSelector selector(enabled_config());
    double t = 0.0;
    for (; t < 60.0; t += 0.5) {
      selector.update(px4(kHold), t);
    }
    EXPECT_GT(selector.attempts(), selector.config().max_attempts);
    list.push_back({"failed", selector, t});
  }
  {
    DriveModeSelector selector(enabled_config());
    selector.update(px4(kHold, true), 0.0);
    list.push_back({"armed in Hold", selector, 0.0});
  }
  return list;
}

// Every input the glue can hand to the rules.
std::vector<DriveModeInputs> all_inputs()
{
  std::vector<DriveModeInputs> list;
  for (int fresh = 0; fresh < 2; ++fresh) {
    for (int armed = 0; armed < 2; ++armed) {
      for (int nav_state = 0; nav_state < 256; ++nav_state) {
        for (Rc rc : {Rc::Unknown, Rc::Connected, Rc::Lost}) {
          DriveModeInputs in = px4(static_cast<uint8_t>(nav_state), armed == 1, rc);
          in.px4_data_fresh = fresh == 1;
          list.push_back(in);
        }
      }
    }
  }
  return list;
}

}  // namespace

// ---------------------------------------------------------------------------
// The rules table of design D1, one row after the other.

TEST(DriveModeSelector, Rule1DisabledReportsOffAndNeverSends)
{
  DriveModeSelectorConfig config;  // enabled is false unless asked for
  config.own_mode_id = kOwn;
  DriveModeSelector selector(config);

  for (double t = 0.0; t < 60.0; t += 0.5) {
    const DriveModeDecision decision = selector.update(px4(kHold, false, Rc::Lost), t);
    EXPECT_EQ(decision.state, DriveModeState::Off);
    EXPECT_FALSE(decision.send);
  }
  EXPECT_EQ(selector.update(no_px4(), 61.0).state, DriveModeState::Off);
  EXPECT_EQ(selector.update(px4(kOwn), 62.0).state, DriveModeState::Off);
  EXPECT_EQ(selector.update(px4(kManual, true), 63.0).state, DriveModeState::Off);
}

TEST(DriveModeSelector, Rule2NoVehicleStatusIsWaitingAndSendsNothing)
{
  DriveModeSelector selector(enabled_config());

  for (double t = 0.0; t < 30.0; t += 0.5) {
    const DriveModeDecision decision = selector.update(no_px4(), t);
    EXPECT_EQ(decision.state, DriveModeState::Waiting);
    EXPECT_FALSE(decision.send);
    EXPECT_EQ(decision.detail, "no vehicle_status from PX4 yet");
  }

  // The content of a stale message is not looked at, even if it says Hold.
  DriveModeInputs stale = px4(kHold, false, Rc::Lost);
  stale.px4_data_fresh = false;
  const DriveModeDecision decision = selector.update(stale, 30.0);
  EXPECT_EQ(decision.state, DriveModeState::Waiting);
  EXPECT_FALSE(decision.send);
}

TEST(DriveModeSelector, Rule2SaysWhenPx4WasThereBefore)
{
  DriveModeSelector selector(enabled_config());
  selector.update(px4(kOwn), 0.0);
  EXPECT_EQ(selector.update(no_px4(), 3.0).detail, "PX4 stopped sending vehicle_status");
}

TEST(DriveModeSelector, Rule3OwnModeIsActiveAndStartupDone)
{
  DriveModeSelector selector(enabled_config());
  EXPECT_FALSE(selector.startupDone());

  const DriveModeDecision decision = selector.update(px4(kOwn), 0.0);
  EXPECT_EQ(decision.state, DriveModeState::Active);
  EXPECT_FALSE(decision.send);
  EXPECT_EQ(decision.detail, "selected elsewhere");
  EXPECT_TRUE(selector.startupDone());
}

TEST(DriveModeSelector, Rule3ComesBeforeArmed)
{
  DriveModeSelector selector(enabled_config());
  const DriveModeDecision decision = selector.update(px4(kOwn, true), 0.0);
  EXPECT_EQ(decision.state, DriveModeState::Active);
  EXPECT_FALSE(decision.send);
}

TEST(DriveModeSelector, Rule4ArmedSendsNothingAndIsNotStartup)
{
  DriveModeSelector selector(enabled_config());

  for (double t = 0.0; t < 30.0; t += 0.5) {
    const DriveModeDecision decision = selector.update(px4(kHold, true, Rc::Lost), t);
    EXPECT_EQ(decision.state, DriveModeState::Armed);
    EXPECT_FALSE(decision.send);
    EXPECT_EQ(decision.detail, "armed in Hold (nav_state 4), nothing is sent while armed");
  }
  // Armed in a foreign mode is "armed" as well, and not yet rule 5.
  EXPECT_EQ(selector.update(px4(kManual, true), 30.0).state, DriveModeState::Armed);
  EXPECT_FALSE(selector.startupDone());
}

TEST(DriveModeSelector, Rule5ForeignModeIsOperatorAndStartupDone)
{
  for (uint8_t nav_state : {kManual, kOffboard, kOtherExternal, uint8_t{3}, uint8_t{15}}) {
    DriveModeSelector selector(enabled_config());
    const DriveModeDecision decision = selector.update(px4(nav_state, false, Rc::Lost), 0.0);
    EXPECT_EQ(decision.state, DriveModeState::Operator) << static_cast<int>(nav_state);
    EXPECT_FALSE(decision.send);
    EXPECT_TRUE(selector.startupDone());
  }

  DriveModeSelector selector(enabled_config());
  EXPECT_EQ(
    selector.update(px4(kManual), 0.0).detail,
    "PX4 is in Manual (nav_state 0), chosen elsewhere");
  EXPECT_EQ(
    selector.update(px4(kOtherExternal), 1.0).detail,
    "PX4 is in External 2 (nav_state 24), chosen elsewhere");
}

TEST(DriveModeSelector, Rule6HoldAfterStartupWithRemoteControlIsLeftAlone)
{
  DriveModeSelector selector = started_selector();

  for (double t = 1.0; t < 60.0; t += 0.5) {
    const DriveModeDecision decision = selector.update(px4(kHold, false, Rc::Connected), t);
    EXPECT_EQ(decision.state, DriveModeState::Rc);
    EXPECT_FALSE(decision.send);
    EXPECT_EQ(decision.detail, "Hold, left to the remote control's mode switch");
  }
}

TEST(DriveModeSelector, Rule6UnknownRemoteControlStateCountsAsConnected)
{
  DriveModeSelector selector = started_selector();

  for (double t = 1.0; t < 60.0; t += 0.5) {
    const DriveModeDecision decision = selector.update(px4(kHold, false, Rc::Unknown), t);
    EXPECT_EQ(decision.state, DriveModeState::Rc);
    EXPECT_FALSE(decision.send);
    EXPECT_EQ(decision.detail, "Hold, left alone while the remote control state is unknown");
  }
}

TEST(DriveModeSelector, Rule7HoldAtStartupRequestsTheModeWhateverTheRemoteControl)
{
  for (Rc rc : {Rc::Unknown, Rc::Connected, Rc::Lost}) {
    DriveModeSelector selector(enabled_config());
    const DriveModeDecision decision = selector.update(px4(kHold, false, rc), 0.0);
    EXPECT_EQ(decision.state, DriveModeState::Selecting);
    EXPECT_TRUE(decision.send);
    EXPECT_EQ(decision.detail, "attempt 1");
  }
}

TEST(DriveModeSelector, Rule7HoldAfterStartupWithoutRemoteControlRequestsTheMode)
{
  DriveModeSelector selector = started_selector();

  const DriveModeDecision decision = selector.update(px4(kHold, false, Rc::Lost), 5.0);
  EXPECT_EQ(decision.state, DriveModeState::Selecting);
  EXPECT_TRUE(decision.send);
  EXPECT_EQ(decision.detail, "attempt 1");
}

TEST(DriveModeSelector, Rule7RepeatsEveryRetryPeriod)
{
  DriveModeSelector selector(enabled_config());

  // Evaluated eight times a second; the requests still keep their period.
  std::vector<double> sent_at;
  for (int step = 0; step <= 80; ++step) {  // 10 s in steps of 0.125 s
    const double t = step * 0.125;
    const DriveModeDecision decision = selector.update(px4(kHold), t);
    EXPECT_EQ(decision.state, DriveModeState::Selecting);
    if (decision.send) {
      sent_at.push_back(t);
      EXPECT_EQ(decision.detail, "attempt " + std::to_string(sent_at.size()));
    }
  }
  ASSERT_EQ(sent_at.size(), 6u);
  for (size_t i = 0; i < sent_at.size(); ++i) {
    EXPECT_NEAR(sent_at[i], 2.0 * static_cast<double>(i), 1e-9);
  }
}

TEST(DriveModeSelector, RulesTableFirstMatchWins)
{
  // The table of design D1 as data. Most rows are written so that a later
  // row would match as well, which shows that the earlier one wins.
  struct Row
  {
    const char * what;
    bool enabled;
    bool startup_done;  // the session reached its own mode before
    DriveModeInputs in;
    DriveModeState state;
    bool send;
  };
  DriveModeInputs stale_hold = px4(kHold, false, Rc::Lost);
  stale_hold.px4_data_fresh = false;
  DriveModeInputs stale_own = px4(kOwn);
  stale_own.px4_data_fresh = false;

  const std::vector<Row> table{
    {"1 disabled, otherwise rule 7", false, false, px4(kHold, false, Rc::Lost),
      DriveModeState::Off, false},
    {"1 disabled, otherwise rule 2", false, false, no_px4(), DriveModeState::Off, false},
    {"1 disabled, otherwise rule 3", false, true, px4(kOwn), DriveModeState::Off, false},
    {"2 stale data that says Hold", true, false, stale_hold, DriveModeState::Waiting, false},
    {"2 stale data that says own mode", true, true, stale_own, DriveModeState::Waiting, false},
    {"3 own mode and armed", true, false, px4(kOwn, true, Rc::Lost), DriveModeState::Active,
      false},
    {"3 own mode, disarmed", true, false, px4(kOwn, false, Rc::Connected),
      DriveModeState::Active, false},
    {"4 armed in Hold, otherwise rule 7", true, false, px4(kHold, true, Rc::Lost),
      DriveModeState::Armed, false},
    {"4 armed in Manual, otherwise rule 5", true, false, px4(kManual, true, Rc::Lost),
      DriveModeState::Armed, false},
    {"4 armed in Hold after startup, otherwise rule 6", true, true,
      px4(kHold, true, Rc::Connected), DriveModeState::Armed, false},
    {"5 Manual", true, false, px4(kManual, false, Rc::Lost), DriveModeState::Operator, false},
    {"5 Offboard", true, true, px4(kOffboard, false, Rc::Connected), DriveModeState::Operator,
      false},
    {"5 another external mode", true, false, px4(kOtherExternal, false, Rc::Unknown),
      DriveModeState::Operator, false},
    {"6 Hold after startup, remote control connected", true, true,
      px4(kHold, false, Rc::Connected), DriveModeState::Rc, false},
    {"6 Hold after startup, remote control unknown", true, true,
      px4(kHold, false, Rc::Unknown), DriveModeState::Rc, false},
    {"7 Hold after startup, remote control lost", true, true, px4(kHold, false, Rc::Lost),
      DriveModeState::Selecting, true},
    {"7 Hold at startup, remote control connected", true, false,
      px4(kHold, false, Rc::Connected), DriveModeState::Selecting, true},
    {"7 Hold at startup, remote control unknown", true, false, px4(kHold, false, Rc::Unknown),
      DriveModeState::Selecting, true},
    {"7 Hold at startup, remote control lost", true, false, px4(kHold, false, Rc::Lost),
      DriveModeState::Selecting, true},
  };

  for (const Row & row : table) {
    DriveModeSelectorConfig config = enabled_config();
    config.enabled = row.enabled;
    DriveModeSelector selector(config);
    if (row.startup_done) {
      selector.update(px4(kOwn), 0.0);
    }
    const DriveModeDecision decision = selector.update(row.in, 10.0);
    EXPECT_EQ(decision.state, row.state) << row.what;
    EXPECT_EQ(decision.send, row.send) << row.what;
  }
}

// ---------------------------------------------------------------------------
// Sequences across the rules.

TEST(DriveModeSelector, ReachesActiveAfterItsOwnRequest)
{
  DriveModeSelector selector(enabled_config());

  EXPECT_TRUE(selector.update(px4(kHold), 0.0).send);
  EXPECT_FALSE(selector.update(px4(kHold), 0.2).send);

  const DriveModeDecision active = selector.update(px4(kOwn), 0.4);
  EXPECT_EQ(active.state, DriveModeState::Active);
  EXPECT_FALSE(active.send);
  EXPECT_EQ(active.detail, "selected after 1 attempt");
  EXPECT_EQ(selector.attempts(), 0);

  // The text stays while the mode stays active.
  EXPECT_EQ(selector.update(px4(kOwn), 5.0).detail, "selected after 1 attempt");
}

TEST(DriveModeSelector, ForeignNonHoldModeMarksStartupDone)
{
  // Without it: Hold with a remote control on is still taken at startup.
  {
    DriveModeSelector selector(enabled_config());
    EXPECT_TRUE(selector.update(px4(kHold, false, Rc::Connected), 0.0).send);
  }
  // With a foreign mode first, the later Hold is the operator's and is left.
  {
    DriveModeSelector selector(enabled_config());
    EXPECT_EQ(
      selector.update(px4(kManual, false, Rc::Connected), 0.0).state,
      DriveModeState::Operator);
    for (double t = 1.0; t < 30.0; t += 0.5) {
      const DriveModeDecision decision = selector.update(px4(kHold, false, Rc::Connected), t);
      EXPECT_EQ(decision.state, DriveModeState::Rc);
      EXPECT_FALSE(decision.send);
    }
  }
}

TEST(DriveModeSelector, SessionStartsOverAfterVehicleStatusGap)
{
  DriveModeSelector selector = started_selector();

  // Startup is done, so Hold with a remote control on is left alone.
  EXPECT_EQ(selector.update(px4(kHold, false, Rc::Connected), 1.0).state, DriveModeState::Rc);

  // vehicle_status stops: PX4 may have restarted.
  const DriveModeDecision waiting = selector.update(no_px4(), 4.0);
  EXPECT_EQ(waiting.state, DriveModeState::Waiting);
  EXPECT_FALSE(waiting.send);
  EXPECT_FALSE(selector.startupDone());

  // It is back in Hold: the new session gets its mode once, remote control or
  // not.
  const DriveModeDecision selecting = selector.update(px4(kHold, false, Rc::Connected), 6.0);
  EXPECT_EQ(selecting.state, DriveModeState::Selecting);
  EXPECT_TRUE(selecting.send);
  EXPECT_EQ(selecting.detail, "attempt 1");
}

TEST(DriveModeSelector, SessionRestartForgetsEarlierAttempts)
{
  DriveModeSelector selector(enabled_config());

  for (double t = 0.0; t < 9.0; t += 0.5) {
    selector.update(px4(kHold), t);
  }
  EXPECT_EQ(selector.attempts(), 5);

  selector.update(no_px4(), 12.0);
  EXPECT_EQ(selector.attempts(), 0);
  EXPECT_EQ(selector.update(px4(kHold), 13.0).detail, "attempt 1");
}

TEST(DriveModeSelector, FailedAfterMaxAttemptsThenSlowRetry)
{
  DriveModeSelector selector(enabled_config());  // 2 s, 10 attempts, then 10 s

  std::vector<double> sent_at;
  for (int step = 0; step <= 100; ++step) {  // 50 s in steps of 0.5 s
    const double t = step * 0.5;
    const DriveModeDecision decision = selector.update(px4(kHold), t);
    if (decision.send) {
      sent_at.push_back(t);
    }
    // Ten requests at 0, 2, .. 18 s. The tenth gets its 2 s as well.
    EXPECT_EQ(decision.state, t < 20.0 ? DriveModeState::Selecting : DriveModeState::Failed)
      << "t = " << t;
  }

  const std::vector<double> expected{
    0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0,  // retry period
    28.0, 38.0, 48.0};                                      // slow retry period
  ASSERT_EQ(sent_at.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(sent_at[i], expected[i], 1e-9) << "request " << i + 1;
  }

  EXPECT_EQ(
    selector.update(px4(kHold), 50.5).detail,
    "attempt 13, no effect, retrying every 10 s");
}

TEST(DriveModeSelector, FailedEndsWhenTheModeBecomesActive)
{
  DriveModeSelector selector(enabled_config());
  double t = 0.0;
  for (; t < 30.0; t += 0.5) {
    selector.update(px4(kHold), t);
  }
  ASSERT_EQ(selector.update(px4(kHold), t).state, DriveModeState::Failed);

  const DriveModeDecision active = selector.update(px4(kOwn), t + 0.5);
  EXPECT_EQ(active.state, DriveModeState::Active);
  EXPECT_EQ(active.detail, "selected after 11 attempts");

  // Later, without a remote control, a fall back to Hold starts a new count.
  const DriveModeDecision again = selector.update(px4(kHold, false, Rc::Lost), t + 60.0);
  EXPECT_EQ(again.state, DriveModeState::Selecting);
  EXPECT_TRUE(again.send);
  EXPECT_EQ(again.detail, "attempt 1");
}

TEST(DriveModeSelector, FailedStaysWhileAForeignModeComesAndGoes)
{
  DriveModeSelector selector(enabled_config());
  double t = 0.0;
  for (; t < 30.0; t += 0.5) {
    selector.update(px4(kHold, false, Rc::Lost), t);
  }
  ASSERT_EQ(selector.update(px4(kHold, false, Rc::Lost), t).state, DriveModeState::Failed);

  const DriveModeInputs manual = px4(kManual, false, Rc::Lost);
  const DriveModeInputs hold = px4(kHold, false, Rc::Lost);
  EXPECT_EQ(selector.update(manual, t + 1.0).state, DriveModeState::Operator);
  EXPECT_EQ(selector.update(hold, t + 2.0).state, DriveModeState::Failed);
}

TEST(DriveModeSelector, RequestsAreNeverCloserThanTheRetryPeriod)
{
  DriveModeSelector selector(enabled_config());

  // PX4 takes the mode and drops back to Hold at once, again and again, with
  // no remote control: the worst case for the number of requests.
  int sent = 0;
  double last_sent_at = -1.0;
  for (int step = 0; step <= 160; ++step) {  // 20 s in steps of 0.125 s
    const double t = step * 0.125;
    const DriveModeDecision decision =
      selector.update(px4(step % 2 == 0 ? kHold : kOwn, false, Rc::Lost), t);
    if (decision.send) {
      if (last_sent_at >= 0.0) {
        EXPECT_GE(t - last_sent_at, 2.0 - 1e-9);
      }
      last_sent_at = t;
      ++sent;
    }
  }
  EXPECT_EQ(sent, 11);  // 0, 2, .. 20 s
}

TEST(DriveModeSelector, HoldRightAfterActiveWaitsForTheRetryPeriod)
{
  DriveModeSelector selector(enabled_config());
  EXPECT_TRUE(selector.update(px4(kHold, false, Rc::Lost), 0.0).send);
  EXPECT_EQ(selector.update(px4(kOwn, false, Rc::Lost), 0.5).state, DriveModeState::Active);

  const DriveModeDecision held_back = selector.update(px4(kHold, false, Rc::Lost), 1.0);
  EXPECT_EQ(held_back.state, DriveModeState::Selecting);
  EXPECT_FALSE(held_back.send);
  EXPECT_EQ(held_back.detail, "next request 2 s after the previous one");

  const DriveModeDecision sent = selector.update(px4(kHold, false, Rc::Lost), 2.0);
  EXPECT_TRUE(sent.send);
  EXPECT_EQ(sent.detail, "attempt 1");
}

TEST(DriveModeSelector, RemoteControlLostAfterStartupReturnsToTheDriveMode)
{
  DriveModeSelector selector = started_selector();

  EXPECT_EQ(selector.update(px4(kHold, false, Rc::Connected), 10.0).state, DriveModeState::Rc);
  const DriveModeDecision decision = selector.update(px4(kHold, false, Rc::Lost), 10.5);
  EXPECT_EQ(decision.state, DriveModeState::Selecting);
  EXPECT_TRUE(decision.send);

  // The remote control comes back while PX4 is still in Hold: hands off again.
  const DriveModeDecision rc = selector.update(px4(kHold, false, Rc::Connected), 11.0);
  EXPECT_EQ(rc.state, DriveModeState::Rc);
  EXPECT_FALSE(rc.send);
}

TEST(DriveModeSelector, DisarmedInHoldAfterArmedAtStartupRequestsTheMode)
{
  DriveModeSelector selector(enabled_config());

  for (double t = 0.0; t < 10.0; t += 0.5) {
    EXPECT_FALSE(selector.update(px4(kHold, true, Rc::Connected), t).send);
  }
  const DriveModeDecision decision = selector.update(px4(kHold, false, Rc::Connected), 10.0);
  EXPECT_EQ(decision.state, DriveModeState::Selecting);
  EXPECT_TRUE(decision.send);
}

TEST(DriveModeSelector, ArmingWhileSelectingStopsTheRequests)
{
  DriveModeSelector selector(enabled_config());
  EXPECT_TRUE(selector.update(px4(kHold), 0.0).send);

  for (double t = 0.5; t < 30.0; t += 0.5) {
    const DriveModeDecision decision = selector.update(px4(kHold, true), t);
    EXPECT_EQ(decision.state, DriveModeState::Armed);
    EXPECT_FALSE(decision.send);
  }
  EXPECT_EQ(selector.attempts(), 1);
}

// ---------------------------------------------------------------------------
// What must hold whatever happens.

TEST(DriveModeSelector, NeverSendsWhileArmedInAnyCombination)
{
  int checked = 0;
  for (const Prepared & prepared : prepared_selectors()) {
    for (const DriveModeInputs & in : all_inputs()) {
      if (!in.armed) {
        continue;
      }
      for (double later : {0.0, 0.5, 2.0, 10.0, 1000.0}) {
        DriveModeSelector selector = prepared.selector;
        const DriveModeDecision decision = selector.update(in, prepared.now_s + later);
        EXPECT_FALSE(decision.send)
          << prepared.name << ", nav_state " << static_cast<int>(in.nav_state)
          << ", fresh " << in.px4_data_fresh << ", +" << later << " s";
        ++checked;
      }
    }
  }
  EXPECT_GT(checked, 10000);
}

TEST(DriveModeSelector, SendsOnlyWhenDisarmedInHoldWithFreshData)
{
  int sends = 0;
  for (const Prepared & prepared : prepared_selectors()) {
    for (const DriveModeInputs & in : all_inputs()) {
      for (double later : {0.0, 0.5, 2.0, 10.0, 1000.0}) {
        DriveModeSelector selector = prepared.selector;
        const DriveModeDecision decision = selector.update(in, prepared.now_s + later);
        if (!decision.send) {
          continue;
        }
        ++sends;
        EXPECT_TRUE(in.px4_data_fresh) << prepared.name;
        EXPECT_FALSE(in.armed) << prepared.name;
        EXPECT_EQ(in.nav_state, kHold) << prepared.name;
        EXPECT_TRUE(
          decision.state == DriveModeState::Selecting ||
          decision.state == DriveModeState::Failed) << prepared.name;
      }
    }
  }
  EXPECT_GT(sends, 0);  // the sweep does reach the sending rule
}

TEST(DriveModeSelector, RandomSequencesKeepTheInvariants)
{
  // A fixed pseudo-random walk through inputs and time, so that states are
  // reached that nobody thought of. Same numbers on every run.
  uint32_t seed = 12345u;
  auto next = [&seed](uint32_t below) {
      seed = seed * 1664525u + 1013904223u;
      return (seed >> 8) % below;
    };
  const uint8_t nav_states[] = {kHold, kHold, kHold, kOwn, kManual, kOffboard, kOtherExternal};

  DriveModeSelector selector(enabled_config());
  double t = 0.0;
  double last_sent_at = -1.0;
  int sends = 0;
  for (int step = 0; step < 300000; ++step) {
    t += 0.05 * static_cast<double>(1 + next(40));  // 0.05 .. 2 s

    DriveModeInputs in;
    in.px4_data_fresh = next(20) != 0;
    in.armed = next(5) == 0;
    in.nav_state = nav_states[next(7)];
    in.rc_state_known = next(3) != 0;
    in.rc_connected = next(2) == 0;
    if (next(50) == 0) {
      selector.onCommandAck(static_cast<uint8_t>(next(8)), t);
    }

    const DriveModeDecision decision = selector.update(in, t);
    if (!in.px4_data_fresh) {
      ASSERT_EQ(decision.state, DriveModeState::Waiting);
    }
    if (decision.send) {
      ASSERT_TRUE(in.px4_data_fresh);
      ASSERT_FALSE(in.armed);
      ASSERT_EQ(in.nav_state, kHold);
      if (last_sent_at >= 0.0) {
        ASSERT_GE(t - last_sent_at, 2.0 - 1e-9);
      }
      last_sent_at = t;
      ++sends;
    }
  }
  EXPECT_GT(sends, 1000);
}

TEST(DriveModeSelector, ModeIdOutsideTheExternalRangeIsNeverRequested)
{
  for (int mode_id : {0, 1, 4, 14, 22, 31, 255}) {
    DriveModeSelectorConfig config = enabled_config();
    config.own_mode_id = static_cast<uint8_t>(mode_id);
    DriveModeSelector selector(config);
    EXPECT_FALSE(selector.ownModeIdValid());

    for (const DriveModeInputs & in : all_inputs()) {
      const DriveModeDecision decision = selector.update(in, 100.0);
      EXPECT_EQ(decision.state, DriveModeState::Failed) << mode_id;
      EXPECT_FALSE(decision.send) << mode_id;
    }
  }

  DriveModeSelectorConfig config = enabled_config();
  config.own_mode_id = 0;  // would be PX4 Manual
  DriveModeSelector selector(config);
  EXPECT_EQ(
    selector.update(px4(kHold), 0.0).detail,
    "mode id 0 is not an external mode (23..30), nothing is sent");

  for (int mode_id = 23; mode_id <= 30; ++mode_id) {
    config.own_mode_id = static_cast<uint8_t>(mode_id);
    EXPECT_TRUE(DriveModeSelector(config).ownModeIdValid());
  }
}

// ---------------------------------------------------------------------------
// Command acks, parameters, texts.

TEST(DriveModeSelector, RejectingAckGoesIntoTheDetail)
{
  DriveModeSelector selector(enabled_config());
  EXPECT_TRUE(selector.update(px4(kHold), 0.0).send);

  selector.onCommandAck(DriveModeSelector::kAckTemporarilyRejected, 0.1);
  EXPECT_EQ(
    selector.update(px4(kHold), 0.5).detail,
    "attempt 1, PX4 answered: temporarily rejected");

  // The next request has no answer yet.
  const DriveModeDecision second = selector.update(px4(kHold), 2.0);
  EXPECT_TRUE(second.send);
  EXPECT_EQ(second.detail, "attempt 2");

  selector.onCommandAck(DriveModeSelector::kAckDenied, 2.1);
  EXPECT_EQ(selector.update(px4(kHold), 2.5).detail, "attempt 2, PX4 answered: denied");

  selector.onCommandAck(99, 2.2);
  EXPECT_EQ(selector.update(px4(kHold), 2.6).detail, "attempt 2, PX4 answered: result 99");
}

TEST(DriveModeSelector, AcceptingAckAddsNothing)
{
  DriveModeSelector selector(enabled_config());
  selector.update(px4(kHold), 0.0);
  selector.onCommandAck(DriveModeSelector::kAckAccepted, 0.1);
  EXPECT_EQ(selector.update(px4(kHold), 0.5).detail, "attempt 1");
}

TEST(DriveModeSelector, AckThatCannotBeOursIsIgnored)
{
  // Before any request: it answers somebody else's command.
  {
    DriveModeSelector selector(enabled_config());
    selector.onCommandAck(DriveModeSelector::kAckDenied, 0.0);
    EXPECT_EQ(selector.update(px4(kHold), 0.1).detail, "attempt 1");
  }
  // Longer after the request than PX4 takes to answer.
  {
    DriveModeSelector selector(enabled_config());
    selector.update(px4(kHold), 0.0);
    selector.onCommandAck(DriveModeSelector::kAckDenied, 1.5);
    EXPECT_EQ(selector.update(px4(kHold), 1.6).detail, "attempt 1");
  }
}

TEST(DriveModeSelector, AckDoesNotChangeTheRules)
{
  DriveModeSelector with_ack(enabled_config());
  DriveModeSelector without_ack(enabled_config());

  for (int step = 0; step <= 120; ++step) {  // 60 s in steps of 0.5 s
    const double t = step * 0.5;
    const DriveModeDecision a = with_ack.update(px4(kHold), t);
    const DriveModeDecision b = without_ack.update(px4(kHold), t);
    EXPECT_EQ(a.state, b.state);
    EXPECT_EQ(a.send, b.send);
    if (a.send) {
      with_ack.onCommandAck(DriveModeSelector::kAckTemporarilyRejected, t + 0.01);
    }
  }
}

TEST(DriveModeSelector, UnusableParametersFallBackToTheDefaults)
{
  DriveModeSelectorConfig config = enabled_config();
  config.retry_period_s = 0.0;
  config.max_attempts = 0;
  config.slow_retry_period_s = -3.0;
  config.ack_window_s = std::numeric_limits<double>::quiet_NaN();

  const DriveModeSelectorConfig used = DriveModeSelector(config).config();
  EXPECT_DOUBLE_EQ(used.retry_period_s, 2.0);
  EXPECT_EQ(used.max_attempts, 10);
  EXPECT_DOUBLE_EQ(used.slow_retry_period_s, 10.0);
  EXPECT_DOUBLE_EQ(used.ack_window_s, 1.0);

  config.retry_period_s = std::numeric_limits<double>::infinity();
  EXPECT_DOUBLE_EQ(DriveModeSelector(config).config().retry_period_s, 2.0);
  config.retry_period_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(DriveModeSelector(config).config().retry_period_s, 2.0);
}

TEST(DriveModeSelector, SlowRetryPeriodIsNeverTheFasterOne)
{
  DriveModeSelectorConfig config = enabled_config();
  config.retry_period_s = 5.0;
  config.slow_retry_period_s = 1.0;
  EXPECT_DOUBLE_EQ(DriveModeSelector(config).config().slow_retry_period_s, 5.0);
}

TEST(DriveModeSelector, CustomPeriodsAndAttemptsAreUsed)
{
  DriveModeSelectorConfig config = enabled_config();
  config.retry_period_s = 1.0;
  config.max_attempts = 3;
  config.slow_retry_period_s = 4.0;
  DriveModeSelector selector(config);

  std::vector<double> sent_at;
  for (int step = 0; step <= 60; ++step) {  // 15 s in steps of 0.25 s
    const double t = step * 0.25;
    const DriveModeDecision decision = selector.update(px4(kHold), t);
    if (decision.send) {
      sent_at.push_back(t);
    }
    EXPECT_EQ(decision.state, t < 3.0 ? DriveModeState::Selecting : DriveModeState::Failed)
      << "t = " << t;
  }
  const std::vector<double> expected{0.0, 1.0, 2.0, 6.0, 10.0, 14.0};
  ASSERT_EQ(sent_at.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(sent_at[i], expected[i], 1e-9);
  }
}

TEST(DriveModeSelector, StateNamesAreTheOnesOfTheDesign)
{
  EXPECT_STREQ(drive_mode_state_name(DriveModeState::Off), "off");
  EXPECT_STREQ(drive_mode_state_name(DriveModeState::Waiting), "waiting");
  EXPECT_STREQ(drive_mode_state_name(DriveModeState::Selecting), "selecting");
  EXPECT_STREQ(drive_mode_state_name(DriveModeState::Active), "active");
  EXPECT_STREQ(drive_mode_state_name(DriveModeState::Rc), "rc");
  EXPECT_STREQ(drive_mode_state_name(DriveModeState::Operator), "operator");
  EXPECT_STREQ(drive_mode_state_name(DriveModeState::Armed), "armed");
  EXPECT_STREQ(drive_mode_state_name(DriveModeState::Failed), "failed");
}

TEST(DriveModeSelector, StatusStringHasTheFormatOfTheDesign)
{
  DriveModeSelector selector(enabled_config());
  selector.update(px4(kHold), 0.0);
  const DriveModeDecision decision = selector.update(px4(kHold), 2.0);

  // The example of design D1, character for character.
  EXPECT_EQ(
    format_drive_mode_status("RoverManual", kOwn, decision),
    "mode=RoverManual;nav_state=23;state=selecting;detail=attempt 2");

  // nav_state is the mode's own id, not the state PX4 is in.
  EXPECT_EQ(
    format_drive_mode_status("Rover Speed Rate", 25, selector.update(px4(kManual), 3.0)),
    "mode=Rover Speed Rate;nav_state=25;state=operator;"
    "detail=PX4 is in Manual (nav_state 0), chosen elsewhere");
}

TEST(DriveModeSelector, StatusStringKeepsSeparatorsOutOfTheModeName)
{
  DriveModeDecision decision;
  decision.state = DriveModeState::Active;
  decision.detail = "a=b; two\nlines";

  // detail is the last key and runs to the end, so it may hold ';' and '='.
  EXPECT_EQ(
    format_drive_mode_status("My;Mode=1\n", 24, decision),
    "mode=My Mode 1 ;nav_state=24;state=active;detail=a=b; two lines");
}

TEST(DriveModeSelector, NavStateAndAckTexts)
{
  EXPECT_EQ(DriveModeSelector::navStateText(4), "Hold (nav_state 4)");
  EXPECT_EQ(DriveModeSelector::navStateText(0), "Manual (nav_state 0)");
  EXPECT_EQ(DriveModeSelector::navStateText(14), "Offboard (nav_state 14)");
  EXPECT_EQ(DriveModeSelector::navStateText(23), "External 1 (nav_state 23)");
  EXPECT_EQ(DriveModeSelector::navStateText(30), "External 8 (nav_state 30)");
  EXPECT_EQ(DriveModeSelector::navStateText(31), "nav_state 31");
  EXPECT_EQ(DriveModeSelector::navStateText(7), "nav_state 7");

  EXPECT_EQ(DriveModeSelector::ackResultText(1), "temporarily rejected");
  EXPECT_EQ(DriveModeSelector::ackResultText(2), "denied");
  EXPECT_EQ(DriveModeSelector::ackResultText(3), "unsupported");
  EXPECT_EQ(DriveModeSelector::ackResultText(4), "failed");
}
