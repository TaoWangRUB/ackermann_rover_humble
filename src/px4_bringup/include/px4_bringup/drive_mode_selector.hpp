// Copyright 2026, Tao Wang. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>

namespace px4_bringup
{

// What a mode node does about its own PX4 mode. The rules are design D1 of
// openspec/changes/add-appliance-mode. This header needs nothing from ROS, so
// the rules can be tested with plain numbers and a made-up clock.

enum class DriveModeState
{
  Off,        // automatic selection is switched off
  Waiting,    // PX4 sends no vehicle_status
  Selecting,  // disarmed and in Hold: the mode is being requested
  Active,     // PX4 is in this mode
  Rc,         // Hold is left to the remote control's mode switch
  Operator,   // PX4 is in another mode that somebody chose
  Armed,      // armed and not in this mode: nothing is sent
  Failed,     // requested without effect; retried at the slow period
};

// The names are part of the status string that rover_monitor reads.
inline const char * drive_mode_state_name(DriveModeState state)
{
  switch (state) {
    case DriveModeState::Off: return "off";
    case DriveModeState::Waiting: return "waiting";
    case DriveModeState::Selecting: return "selecting";
    case DriveModeState::Active: return "active";
    case DriveModeState::Rc: return "rc";
    case DriveModeState::Operator: return "operator";
    case DriveModeState::Armed: return "armed";
    case DriveModeState::Failed: return "failed";
  }
  return "unknown";
}

struct DriveModeSelectorConfig
{
  // Off unless asked for. When false the selector only ever reports "off".
  bool enabled{false};
  // The nav_state PX4 gave this mode when it registered (23..30).
  uint8_t own_mode_id{0xff};
  // Time between two requests while PX4 stays in Hold.
  double retry_period_s{2.0};
  // After this many requests without effect the state is "failed".
  int max_attempts{10};
  // Time between two requests once the state is "failed".
  double slow_retry_period_s{10.0};
  // A command ack that arrives within this time after a request is taken as
  // PX4's answer to it. Other nodes send the same command (the Control
  // Center's Activate button), so later acks are not ours.
  double ack_window_s{1.0};
};

// What is known about PX4 at the moment the rules are evaluated.
struct DriveModeInputs
{
  // vehicle_status keeps arriving. When false, nothing below is used.
  bool px4_data_fresh{false};
  // Starts as armed: inputs that were never filled in must not lead to a
  // command.
  bool armed{true};
  uint8_t nav_state{0};
  // False until PX4 has reported whether a remote control is connected.
  bool rc_state_known{false};
  bool rc_connected{false};
};

struct DriveModeDecision
{
  DriveModeState state{DriveModeState::Off};
  // Send VEHICLE_CMD_SET_NAV_STATE for the own mode now. The selector has
  // counted the request already.
  bool send{false};
  // Plain text for the status string.
  std::string detail;
};

class DriveModeSelector
{
public:
  // PX4 numbers this class works with. They are repeated here to keep the
  // header free of ROS; drive_mode_auto.hpp checks them against px4_msgs at
  // compile time.
  static constexpr uint8_t kNavStateHold = 4;
  static constexpr uint8_t kNavStateExternalFirst = 23;
  static constexpr uint8_t kNavStateExternalLast = 30;
  static constexpr uint8_t kAckAccepted = 0;
  static constexpr uint8_t kAckTemporarilyRejected = 1;
  static constexpr uint8_t kAckDenied = 2;
  static constexpr uint8_t kAckUnsupported = 3;
  static constexpr uint8_t kAckFailed = 4;
  static constexpr uint8_t kAckInProgress = 5;
  static constexpr uint8_t kAckCancelled = 6;

  explicit DriveModeSelector(const DriveModeSelectorConfig & config)
  : config_(sanitized(config))
  {
  }

  // Values that make no sense (zero, negative, not a number) are replaced by
  // the defaults, so a wrong parameter cannot turn the retries into a flood.
  static DriveModeSelectorConfig sanitized(DriveModeSelectorConfig config)
  {
    const DriveModeSelectorConfig defaults;
    if (!usablePeriod(config.retry_period_s)) {
      config.retry_period_s = defaults.retry_period_s;
    }
    if (config.max_attempts < 1) {
      config.max_attempts = defaults.max_attempts;
    }
    if (!usablePeriod(config.slow_retry_period_s)) {
      config.slow_retry_period_s = defaults.slow_retry_period_s;
    }
    // The slow period is never the faster one.
    if (config.slow_retry_period_s < config.retry_period_s) {
      config.slow_retry_period_s = config.retry_period_s;
    }
    if (!usablePeriod(config.ack_window_s)) {
      config.ack_window_s = defaults.ack_window_s;
    }
    return config;
  }

  // Only an external mode may ever be requested. Any other number would ask
  // PX4 for one of its own modes, for example Manual (0).
  bool ownModeIdValid() const
  {
    return config_.own_mode_id >= kNavStateExternalFirst &&
           config_.own_mode_id <= kNavStateExternalLast;
  }

  // Evaluates the rules, first match wins. now_s is a monotonic time in
  // seconds; only differences are used.
  DriveModeDecision update(const DriveModeInputs & in, double now_s)
  {
    const bool was_active = active_;
    active_ = false;

    // Rule 1: disabled.
    if (!config_.enabled) {
      return {DriveModeState::Off, false, "auto_activate is false"};
    }

    // Not a row of the table: without a valid mode id there is nothing that
    // may be requested, whatever PX4 reports.
    if (!ownModeIdValid()) {
      return {DriveModeState::Failed, false,
        "mode id " + std::to_string(config_.own_mode_id) +
        " is not an external mode (23..30), nothing is sent"};
    }

    // Rule 2: no vehicle_status. PX4 or the link to it may have restarted, so
    // the session starts over.
    if (!in.px4_data_fresh) {
      startSession();
      return {DriveModeState::Waiting, false,
        seen_px4_ ? "PX4 stopped sending vehicle_status" : "no vehicle_status from PX4 yet"};
    }
    seen_px4_ = true;

    // Rule 3: PX4 is in this mode, armed or not.
    if (in.nav_state == config_.own_mode_id) {
      if (!was_active) {
        active_detail_ = attempts_ > 0 ?
          "selected after " + std::to_string(attempts_) +
          (attempts_ == 1 ? " attempt" : " attempts") :
          "selected elsewhere";
      }
      active_ = true;
      startup_done_ = true;
      attempts_ = 0;
      has_ack_ = false;
      return {DriveModeState::Active, false, active_detail_};
    }

    // Rule 4: armed. Nothing is ever sent to an armed vehicle.
    if (in.armed) {
      return {DriveModeState::Armed, false,
        "armed in " + navStateText(in.nav_state) + ", nothing is sent while armed"};
    }

    // Rule 5: any mode but Hold was chosen by somebody (Manual by the remote
    // control's mode switch, Offboard, another external mode) and is left
    // alone.
    if (in.nav_state != kNavStateHold) {
      startup_done_ = true;
      return {DriveModeState::Operator, false,
        "PX4 is in " + navStateText(in.nav_state) + ", chosen elsewhere"};
    }

    // Rule 6: Hold after this session already had a mode. With a remote
    // control on, Hold may be the operator's choice on the mode switch. An
    // unknown remote control state is treated like a connected one.
    if (startup_done_ && (!in.rc_state_known || in.rc_connected)) {
      return {DriveModeState::Rc, false,
        in.rc_state_known ?
        "Hold, left to the remote control's mode switch" :
        "Hold, left alone while the remote control state is unknown"};
    }

    // Rule 7: disarmed and in Hold because nobody chose anything.
    const bool exhausted = attempts_ >= config_.max_attempts;
    const double period = exhausted ? config_.slow_retry_period_s : config_.retry_period_s;
    const double since_last_send = now_s - last_send_s_;

    // The period also holds across sessions and after the mode was active:
    // whatever PX4 does, two requests are never closer together than that.
    DriveModeDecision decision;
    if (!has_sent_ || since_last_send >= period) {
      decision.send = true;
      if (attempts_ < std::numeric_limits<int>::max()) {
        ++attempts_;
      }
      has_sent_ = true;
      last_send_s_ = now_s;
      has_ack_ = false;
    }

    // "failed" once the last of the max_attempts requests has had a normal
    // retry period to take effect, and from then on.
    const bool failed = attempts_ > config_.max_attempts ||
      (attempts_ == config_.max_attempts && !decision.send &&
      since_last_send >= config_.retry_period_s);

    decision.state = failed ? DriveModeState::Failed : DriveModeState::Selecting;
    decision.detail = attempts_ > 0 ?
      "attempt " + std::to_string(attempts_) :
      "next request " + secondsText(config_.retry_period_s) + " after the previous one";
    if (failed) {
      decision.detail += ", no effect, retrying every " +
        secondsText(config_.slow_retry_period_s);
    }
    if (has_ack_ && last_ack_ != kAckAccepted) {
      decision.detail += ", PX4 answered: " + ackResultText(last_ack_);
    }
    return decision;
  }

  // A VehicleCommandAck for VEHICLE_CMD_SET_NAV_STATE arrived. It only feeds
  // the detail text; the rules look at nav_state alone.
  void onCommandAck(uint8_t result, double now_s)
  {
    if (attempts_ == 0) {
      return;  // nothing was requested, so this answers somebody else
    }
    const double age_s = now_s - last_send_s_;
    if (age_s < 0.0 || age_s > config_.ack_window_s) {
      return;
    }
    has_ack_ = true;
    last_ack_ = result;
  }

  const DriveModeSelectorConfig & config() const {return config_;}
  // This session reached its own mode or a mode chosen elsewhere.
  bool startupDone() const {return startup_done_;}
  // Requests since the session started or since the mode was last active.
  int attempts() const {return attempts_;}

  // "Hold (nav_state 4)". Names only for the modes a rover can be in.
  static std::string navStateText(uint8_t nav_state)
  {
    std::string name;
    switch (nav_state) {
      case 0: name = "Manual"; break;
      case 3: name = "Mission"; break;
      case 4: name = "Hold"; break;
      case 5: name = "Return"; break;
      case 10: name = "Acro"; break;
      case 12: name = "Descend"; break;
      case 13: name = "Termination"; break;
      case 14: name = "Offboard"; break;
      case 15: name = "Stabilized"; break;
      case 18: name = "Land"; break;
      default:
        if (nav_state >= kNavStateExternalFirst && nav_state <= kNavStateExternalLast) {
          name = "External " + std::to_string(nav_state - kNavStateExternalFirst + 1);
        }
        break;
    }
    const std::string number = "nav_state " + std::to_string(nav_state);
    return name.empty() ? number : name + " (" + number + ")";
  }

  static std::string ackResultText(uint8_t result)
  {
    switch (result) {
      case kAckAccepted: return "accepted";
      case kAckTemporarilyRejected: return "temporarily rejected";
      case kAckDenied: return "denied";
      case kAckUnsupported: return "unsupported";
      case kAckFailed: return "failed";
      case kAckInProgress: return "in progress";
      case kAckCancelled: return "cancelled";
      default: return "result " + std::to_string(result);
    }
  }

private:
  static bool usablePeriod(double seconds)
  {
    return std::isfinite(seconds) && seconds > 0.0;
  }

  // "10 s", "2.5 s"
  static std::string secondsText(double seconds)
  {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%g s", seconds);
    return buffer;
  }

  void startSession()
  {
    startup_done_ = false;
    attempts_ = 0;
    has_ack_ = false;
  }

  DriveModeSelectorConfig config_;
  bool seen_px4_{false};       // vehicle_status has arrived at least once
  bool startup_done_{false};   // rule 3 or rule 5 matched in this session
  bool active_{false};         // rule 3 matched in the previous evaluation
  int attempts_{0};
  bool has_sent_{false};       // a request was made at some time, see last_send_s_
  double last_send_s_{0.0};
  bool has_ack_{false};        // PX4 answered the latest request
  uint8_t last_ack_{kAckAccepted};
  std::string active_detail_;  // how the mode became active, kept while it is
};

// The status string of design D1:
//   mode=RoverManual;nav_state=23;state=selecting;detail=attempt 2
// nav_state is the mode's own id. detail is the last key and runs to the end
// of the string, so only the mode name has to be kept free of separators.
inline std::string format_drive_mode_status(
  const std::string & mode_name, uint8_t mode_id, const DriveModeDecision & decision)
{
  std::string name = mode_name;
  for (char & c : name) {
    if (c == ';' || c == '=' || c == '\n' || c == '\r') {
      c = ' ';
    }
  }
  std::string detail = decision.detail;
  for (char & c : detail) {
    if (c == '\n' || c == '\r') {
      c = ' ';
    }
  }
  return "mode=" + name + ";nav_state=" + std::to_string(mode_id) +
         ";state=" + drive_mode_state_name(decision.state) + ";detail=" + detail;
}

}  // namespace px4_bringup
