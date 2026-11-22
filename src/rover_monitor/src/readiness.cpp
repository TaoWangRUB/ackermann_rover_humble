#include "rover_monitor/readiness.hpp"

#include "rover_monitor/px4_preflight.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <fstream>
#include <string>
#include <string_view>
#include <utility>

namespace rover_monitor
{
namespace readiness
{

namespace
{

// --- Supervisor part ids (design D4) ----------------------------------------

constexpr char kPartMonitor[] = "monitor";
constexpr char kPartPx4Link[] = "px4_link";
constexpr char kPartDriveMode[] = "drive_mode";
constexpr char kPartDepthCamera[] = "depth_camera";
constexpr char kPartTrackingCamera[] = "tracking_camera";
constexpr char kPartSlam[] = "slam";
constexpr char kPartNavigation[] = "navigation";

// --- Parts as the operator reads them (design D2) ---------------------------

constexpr char kLabelFlightController[] = "Flight controller";
constexpr char kLabelDriveMode[] = "Drive mode";
constexpr char kLabelBattery[] = "Battery";
constexpr char kLabelLighting[] = "Lighting";
constexpr char kLabelRemoteControl[] = "Remote control";
constexpr char kLabelPosition[] = "Position";
constexpr char kLabelMotorController[] = "Motor controller";
constexpr char kLabelTrackingCamera[] = "Tracking camera";
constexpr char kLabelDepthCamera[] = "Depth camera";
constexpr char kLabelMap[] = "Map";
constexpr char kLabelNavigation[] = "Navigation";
constexpr char kLabelComputer[] = "Computer";
constexpr char kLabelHealthMonitor[] = "Health monitor";
constexpr char kLabelRover[] = "Rover";

// --- Sentences shared by several items --------------------------------------

// Last resort when nobody else is fixing the part.
const std::string kIfThisStays =
  "If this stays, switch the rover off, wait 10 seconds and switch it on again.";
const std::string kActionStarting =
  "No action is needed. Starting takes a few minutes after power-on.";
const std::string kActionRecovering = "No action is needed. Wait until it is ready.";
const std::string kActionRoverFixes = "No action is needed. The rover is fixing this by itself.";
const std::string kActionRoverAlsoTries = "The rover is also trying to fix this by itself.";
const std::string kActionActivate = "Press Activate in the Control Center.";
const std::string kActionModeSwitch =
  "Put the mode switch of the remote control in the middle position.";
// PX4 reads the mode switch when it moves, so a switch that already sits in
// the middle has to be moved once.
const std::string kActionModeSwitchAgain =
  "Put the mode switch of the remote control in the middle position. "
  "If it is already there, move it away and back.";

bool contains(const std::vector<std::string> & list, std::string_view value)
{
  return std::find(list.begin(), list.end(), value) != list.end();
}

// The action for a part the supervisor gave up on: the power cycle of design
// D2 first, then the physical check for when that does not help.
std::string power_cycle_then(const std::string & check)
{
  std::string action = kActionPowerCycle;
  if (!check.empty()) {
    std::string fallback = check;
    fallback.front() = static_cast<char>(std::tolower(static_cast<unsigned char>(fallback.front())));
    action += " If that fails, " + fallback;
  }
  return action;
}

std::string to_upper(std::string text)
{
  std::transform(
    text.begin(), text.end(), text.begin(),
    [](unsigned char c) {return static_cast<char>(std::toupper(c));});
  return text;
}

// What the supervisor is doing, reduced to the three questions the items ask.
// Only a supervisor that really acts counts: in dry-run it only logs what it
// would do, and paused it does nothing, so neither may promise a repair.
class SupervisorView
{
public:
  explicit SupervisorView(const SupervisorState & state)
  : state_(state),
    live_((state.state == "watching" || state.state == "acting" || state.state == "gave_up") &&
      state.mode != "dry-run" && state.mode != "off")
  {}

  bool acting() const {return live_ && !state_.acting_on.empty();}

  // True when the part is being restarted right now.
  bool acting_on(std::string_view part) const
  {
    if (!acting() || part.empty()) {
      return false;
    }
    if (state_.acting_on == part) {
      return true;
    }
    // Starting the tracking camera re-enumerates the USB hub it shares with
    // the depth camera, so the supervisor restarts the depth camera with it.
    return state_.acting_on == kPartTrackingCamera && part == kPartDepthCamera;
  }

  bool waiting_for(std::string_view part) const
  {
    return live_ && !part.empty() && contains(state_.waiting, part);
  }

  bool gave_up_on(std::string_view part) const
  {
    return live_ && !part.empty() && contains(state_.gave_up, part);
  }

private:
  const SupervisorState & state_;
  bool live_;
};

// Label and wording for a supervisor part id.
struct PartText
{
  const char * label;   // the item's part
  const char * phrase;  // fits "The rover is restarting <phrase>."
};

PartText part_text(std::string_view part)
{
  if (part == kPartPx4Link) {return {kLabelFlightController, "the link to the flight controller"};}
  if (part == kPartDriveMode) {return {kLabelDriveMode, "the drive program"};}
  if (part == kPartDepthCamera) {return {kLabelDepthCamera, "the depth camera"};}
  if (part == kPartTrackingCamera) {return {kLabelTrackingCamera, "the tracking camera"};}
  if (part == kPartSlam) {return {kLabelMap, "the map"};}
  if (part == kPartNavigation) {return {kLabelNavigation, "navigation"};}
  if (part == kPartMonitor) {return {kLabelHealthMonitor, "its health monitor"};}
  return {kLabelRover, "one of its parts"};
}

// One candidate item before the supervisor and the startup grace are applied.
struct Draft
{
  const char * code{""};
  Severity base{Severity::Warning};
  const char * part{""};
  // Supervisor part id this item belongs to; empty when the supervisor does
  // not look after it (battery, light, a mode chosen by the operator, ...).
  const char * supervised{""};
  std::string message;
  std::string action;  // what to do while nobody else is fixing it
  std::string check;   // the physical check, when there is one
  // The rover is already fixing this itself, without the supervisor.
  bool self_healing{false};
  // The condition can still clear by itself while the rover starts up. Only
  // such items become "starting": a missing battery or a dark room does not
  // get better by waiting, and the operator should hear about it at once.
  bool can_start{false};
  bool good_once{false};
  const char * starting_message{""};
};

bool is_known_drive_mode_state(std::string_view state)
{
  static constexpr std::string_view kStates[] = {
    "off", "waiting", "selecting", "active", "rc", "operator", "armed", "failed"};
  return std::find(std::begin(kStates), std::end(kStates), state) != std::end(kStates);
}

bool is_known_supervisor_state(std::string_view state)
{
  static constexpr std::string_view kStates[] = {
    "watching", "acting", "gave_up", "paused", "dry-run"};
  return std::find(std::begin(kStates), std::end(kStates), state) != std::end(kStates);
}

// --- Item texts ---------------------------------------------------------------

Draft draft_px4_link(const PartFlags & good_once)
{
  Draft d;
  d.code = kCodePx4Link;
  d.base = Severity::Blocker;
  d.part = kLabelFlightController;
  d.supervised = kPartPx4Link;
  d.message = "The rover's computer gets no status from the flight controller.";
  d.check = "Check the cables between the flight controller and the rover's computer.";
  d.action = d.check + " " + kIfThisStays;
  d.can_start = true;
  d.good_once = good_once.px4_link;
  d.starting_message = "The flight controller is still starting.";
  return d;
}

Draft draft_battery(const Px4Facts & px4, const Config & config, const PartFlags & good_once)
{
  Draft d;
  d.code = kCodeBattery;
  // Bench work without a drive battery: warn, do not block (design D2).
  d.base = config.bench_mode ? Severity::Warning : Severity::Blocker;
  d.part = kLabelBattery;
  if (!px4.battery_valid) {
    d.message = "The flight controller has not reported the battery yet.";
    d.action = "Wait a few seconds. " + kIfThisStays;
    d.can_start = true;
    d.good_once = good_once.battery;
    d.starting_message = "The battery reading is not there yet.";
  } else if (!(px4.battery_voltage_v >= config.battery_absent_v)) {
    // A flight controller powered over USB reads a fraction of a volt here.
    d.message = "The drive battery is empty or not connected.";
    d.action = "Connect a charged battery.";
  } else {
    const float pct = px4.battery_remaining_pct;
    if (std::isfinite(pct) && pct >= 0.0f && pct <= 100.0f) {
      d.message = "The drive battery is almost empty (" +
        std::to_string(std::lround(pct)) + "%).";
      d.action = "Charge the battery or connect a charged one.";
    } else {
      // PX4 sends -1 when it cannot estimate the charge, for example with
      // battery settings that do not fit the battery. Blocking is right, but
      // "almost empty" would be wrong next to a full battery.
      d.message = "The flight controller cannot tell how full the drive battery is.";
      d.action =
        "Connect a charged battery. If this stays, ask the person who looks after the rover.";
    }
  }
  return d;
}

Draft draft_too_dark(const Config & config)
{
  Draft d;
  d.code = kCodeTooDark;
  d.base = config.bench_mode ? Severity::Warning : Severity::Blocker;
  d.part = kLabelLighting;
  d.message = "It is too dark for the cameras.";
  d.action = "Switch on a light or move the rover into the light.";
  return d;
}

// PX4 is not in a drive mode. What to say depends on who chose the mode it is
// in: the remote control's mode switch, the operator, or nobody yet.
Draft draft_drive_mode(
  const Px4Facts & px4, const DriveModeStatus & status, const PartFlags & good_once)
{
  Draft d;
  d.code = kCodeDriveMode;
  d.base = Severity::Blocker;
  d.part = kLabelDriveMode;
  const std::string state = status.valid ? status.state : std::string();

  // PX4's own word, not the status, which lags by up to 2 s: just after a
  // disarm the status may still read "armed".
  if (px4.armed) {
    d.message = "The rover is armed, but not in its drive mode.";
    d.action = "Disarm before driving from the Control Center.";
    return d;
  }
  if (px4.nav_state == kNavStateManual) {
    // Mode switch down. Arming here hands the throttle to the remote control's
    // stick, which does not centre itself: never let this look ready.
    d.message = "The flight controller is set to driving with the remote control sticks.";
    d.action = px4.rc_connected ?
      kActionModeSwitch :
      "Switch on the remote control and put its mode switch in the middle position.";
    return d;
  }
  if (state == "selecting") {
    d.message = "The rover is selecting its drive mode.";
    d.action = "No action is needed. This takes a few seconds.";
    d.self_healing = true;
    d.can_start = true;
    d.good_once = good_once.drive_mode;
    d.starting_message = "The drive mode is not selected yet.";
    return d;
  }
  if (state == "rc") {
    d.message = "The rover is on hold and leaves the choice of mode to the remote control.";
    d.action = px4.rc_connected ? kActionModeSwitchAgain : kActionActivate;
    return d;
  }
  if (state == "operator") {
    d.message = "The flight controller is set to a different mode, not the drive mode.";
    d.action = px4.rc_connected ? kActionModeSwitchAgain : std::string(kActionPowerCycle);
    return d;
  }
  if (state == "off") {
    d.message = "This rover does not select its drive mode by itself.";
    d.action = kActionActivate;
    return d;
  }
  if (state == "failed") {
    d.message = "The rover could not select its drive mode.";
    d.action = kActionActivate + " " + kIfThisStays;
    return d;
  }

  // From here on the drive program itself is the open question, which is what
  // the supervisor looks after.
  d.supervised = kPartDriveMode;
  d.can_start = true;
  d.good_once = good_once.drive_mode;
  d.starting_message = "The drive mode is not selected yet.";
  if (state == "waiting") {
    d.message = "The drive program is waiting for the flight controller.";
    d.action = "Wait one minute. " + kIfThisStays;
    return d;
  }
  // Nothing reported (or "active" while PX4 says otherwise).
  d.message = "The rover is not in its drive mode.";
  d.action = kActionActivate + " " + kIfThisStays;
  return d;
}

// A PX4-side reason from the failsafe flags. Returns false for a code this
// version does not know: it then counts as unexplained (PX4_PREFLIGHT).
bool draft_preflight_code(const std::string & code, const PartFlags & good_once, Draft & d)
{
  d = Draft();
  d.base = Severity::Blocker;
  if (code == preflight::kRcSignal) {
    d.code = preflight::kRcSignal;
    d.part = kLabelRemoteControl;
    d.message = "The flight controller does not receive the remote control.";
    d.action = "Switch on the remote control and keep it near the rover.";
    return true;
  }
  if (code == preflight::kPosition) {
    d.code = preflight::kPosition;
    d.part = kLabelPosition;
    d.message = "The flight controller does not know where the rover is.";
    d.action =
      "Check that the tracking camera is not covered and that there is enough light. "
      "Then wait one minute.";
    d.can_start = true;
    d.good_once = good_once.px4_checks;
    d.starting_message = "The flight controller is still finding the rover's position.";
    return true;
  }
  if (code == preflight::kAttitude) {
    d.code = preflight::kAttitude;
    d.part = kLabelFlightController;
    d.message = "The motion sensors of the flight controller are not ready.";
    d.action = "Keep the rover still on level ground for one minute.";
    d.can_start = true;
    d.good_once = good_once.px4_checks;
    d.starting_message = "The motion sensors of the flight controller are still starting.";
    return true;
  }
  if (code == preflight::kBattery) {
    d.code = preflight::kBattery;
    d.part = kLabelBattery;
    d.message = "The flight controller reports a battery that is too low or faulty.";
    d.action = "Connect a charged battery.";
    return true;
  }
  if (code == preflight::kEsc) {
    d.code = preflight::kEsc;
    d.part = kLabelMotorController;
    d.message = "The flight controller reports a fault of the drive motor or its controller.";
    d.action = "Switch the rover off and check the cables of the motor. Then switch it on again.";
    return true;
  }
  if (code == preflight::kModeNotResponding) {
    d.code = preflight::kModeNotResponding;
    d.part = kLabelDriveMode;
    d.supervised = kPartDriveMode;
    d.message = "The drive program is not ready for the flight controller.";
    d.action = "Wait one minute. " + kIfThisStays;
    d.can_start = true;
    d.good_once = good_once.px4_checks;
    d.starting_message = "The drive program is still starting.";
    return true;
  }
  return false;
}

Draft draft_px4_preflight(const Px4Facts & px4, const PartFlags & good_once)
{
  Draft d;
  d.code = kCodePx4Preflight;
  d.base = Severity::Blocker;
  d.part = kLabelFlightController;
  d.message = "The flight controller's own safety checks do not pass.";
  // The one cause an operator can clear by hand that the flags do not show.
  d.action = px4.rc_connected ?
    "Check that the kill switch of the remote control is off. " + kIfThisStays :
    "Wait one minute. " + kIfThisStays;
  d.can_start = true;
  d.good_once = good_once.px4_checks;
  d.starting_message = "The flight controller is still running its start checks.";
  return d;
}

Draft draft_tracking_camera(const TrackingCameraFacts & camera, const PartFlags & good_once)
{
  Draft d;
  d.code = kCodeTrackingCamera;
  d.base = Severity::Warning;
  d.part = kLabelTrackingCamera;
  d.supervised = kPartTrackingCamera;
  if (!camera.answering) {
    d.message = "The tracking camera does not answer.";
    d.check = "Check the cable of the tracking camera.";
  } else {
    // It runs but has no pose: in the dark, or with the lenses covered.
    d.message = "The tracking camera has lost track of the rover's position.";
    d.check = "Check that nothing covers the tracking camera and that there is enough light.";
  }
  d.action = d.check + " " + kIfThisStays;
  d.can_start = true;
  d.good_once = good_once.tracking_camera;
  d.starting_message = "The tracking camera is still starting.";
  return d;
}

Draft draft_depth_camera(const PartFlags & good_once)
{
  Draft d;
  d.code = kCodeDepthCamera;
  d.base = Severity::Warning;
  d.part = kLabelDepthCamera;
  d.supervised = kPartDepthCamera;
  d.message = "The depth camera sends no pictures.";
  d.check = "Check the cable of the depth camera.";
  d.action = d.check + " " + kIfThisStays;
  d.can_start = true;
  d.good_once = good_once.depth_camera;
  d.starting_message = "The depth camera is still starting.";
  return d;
}

Draft draft_map(bool camera_problem, const PartFlags & good_once)
{
  Draft d;
  d.code = kCodeMap;
  d.base = Severity::Warning;
  d.part = kLabelMap;
  d.supervised = kPartSlam;
  d.message = "The rover has no position on its map.";
  d.action = camera_problem ?
    "The map needs both cameras. It starts by itself when they work." :
    "Wait a few minutes. " + kIfThisStays;
  d.can_start = true;
  d.good_once = good_once.map;
  d.starting_message = "The map is still starting.";
  return d;
}

Draft draft_navigation(bool map_problem, const PartFlags & good_once)
{
  Draft d;
  d.code = kCodeNavigation;
  d.base = Severity::Warning;
  d.part = kLabelNavigation;
  d.supervised = kPartNavigation;
  d.message = "The rover cannot drive to a goal by itself.";
  d.action = map_problem ?
    "Navigation needs the map. It starts by itself when the map works." :
    "Wait a few minutes. " + kIfThisStays;
  d.can_start = true;
  d.good_once = good_once.navigation;
  d.starting_message = "Navigation is still starting.";
  return d;
}

Draft draft_computer_hot()
{
  Draft d;
  d.code = kCodeComputerHot;
  d.base = Severity::Warning;
  d.part = kLabelComputer;
  d.message = "The rover's computer is too hot.";
  d.action = "Let the rover cool down. Keep the air openings of the computer free.";
  return d;
}

Draft draft_disk_low()
{
  Draft d;
  d.code = kCodeDiskLow;
  d.base = Severity::Warning;
  d.part = kLabelComputer;
  d.message = "The storage of the rover's computer is almost full.";
  d.action =
    "Recording may stop. Ask the person who looks after the rover to free storage space.";
  return d;
}

Item recovering_item(const std::string & part)
{
  const PartText text = part_text(part);
  Item item;
  item.code = kCodeRecoveringPrefix + to_upper(part);
  item.severity = Severity::Blocker;
  item.part = text.label;
  item.healing = true;
  item.message = std::string("The rover is restarting ") + text.phrase + ".";
  if (part == kPartTrackingCamera) {
    item.message += " The depth camera restarts with it.";
  }
  item.action = kActionRecovering;
  return item;
}

// Order for the Control Center, which answers a refused Arm with the first
// blocker: what the operator must do first, then what the rover is doing.
int rank(const Item & item)
{
  switch (item.severity) {
    case Severity::Blocker:
      return item.healing ? 1 : 0;
    case Severity::Starting:
      return item.would_block ? 2 : 3;
    case Severity::Warning:
      break;
  }
  return 4;
}

// --- Text helpers for the parsers -------------------------------------------

std::string_view trim(std::string_view text)
{
  const char * const kSpace = " \t\r\n";
  const auto first = text.find_first_not_of(kSpace);
  if (first == std::string_view::npos) {
    return {};
  }
  const auto last = text.find_last_not_of(kSpace);
  return text.substr(first, last - first + 1);
}

// Free text from another program: printable, one line, bounded.
std::string clean_text(std::string_view text, size_t max_length)
{
  std::string out(trim(text).substr(0, max_length));
  for (char & c : out) {
    const auto u = static_cast<unsigned char>(c);
    if (u < 0x20 || u == 0x7f) {
      c = ' ';
    }
  }
  return out;
}

// A part id goes into an item code, so only [a-z0-9_] passes.
std::string clean_id(std::string_view text)
{
  const std::string_view id = trim(text);
  if (id.empty() || id.size() > 32) {
    return {};
  }
  for (const char c : id) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
    if (!ok) {
      return {};
    }
  }
  return std::string(id);
}

std::vector<std::string> clean_id_list(std::string_view text)
{
  std::vector<std::string> ids;
  while (!text.empty()) {
    const auto comma = text.find(',');
    std::string id = clean_id(text.substr(0, comma));
    if (!id.empty() && !contains(ids, id)) {
      ids.push_back(std::move(id));
    }
    if (comma == std::string_view::npos) {
      break;
    }
    text.remove_prefix(comma + 1);
  }
  return ids;
}

// The whole text must be one decimal number.
template<typename IntT>
bool parse_int(std::string_view text, IntT & value)
{
  text = trim(text);
  if (text.empty()) {
    return false;
  }
  const char * const end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  return result.ec == std::errc() && result.ptr == end;
}

// Split "key=value" at the first '='. False when there is no '='.
bool split_key_value(std::string_view token, std::string_view & key, std::string_view & value)
{
  const auto eq = token.find('=');
  if (eq == std::string_view::npos) {
    return false;
  }
  key = trim(token.substr(0, eq));
  value = trim(token.substr(eq + 1));
  return true;
}

}  // namespace

// --- Wire values --------------------------------------------------------------

const char * to_string(Severity severity)
{
  switch (severity) {
    case Severity::Blocker: return "blocker";
    case Severity::Starting: return "starting";
    case Severity::Warning: break;
  }
  return "warning";
}

const char * to_string(State state)
{
  switch (state) {
    case State::Starting: return "STARTING";
    case State::Ready: return "READY";
    case State::Armed: return "ARMED";
    case State::Recovering: return "RECOVERING";
    case State::Check: break;
  }
  // Also the answer for a value that is none of the above: never READY.
  return "CHECK";
}

void PartFlags::latch(const PartFlags & now)
{
  px4_link = px4_link || now.px4_link;
  px4_checks = px4_checks || now.px4_checks;
  battery = battery || now.battery;
  drive_mode = drive_mode || now.drive_mode;
  tracking_camera = tracking_camera || now.tracking_camera;
  depth_camera = depth_camera || now.depth_camera;
  map = map || now.map;
  navigation = navigation || now.navigation;
}

// --- The verdict ----------------------------------------------------------------

Result evaluate(const Input & input)
{
  const Config & config = input.config;
  const Px4Facts & px4 = input.px4;
  const SupervisorView supervisor(input.supervisor);

  Result out;
  out.bench_mode = config.bench_mode;
  out.supervisor_state = input.supervisor.state.empty() ? "off" : input.supervisor.state;
  if (input.drive_mode.valid) {
    out.drive_mode = input.drive_mode.mode;
    out.drive_mode_state = input.drive_mode.state;
    out.drive_mode_detail = input.drive_mode.detail;
  }

  // The facts everything else hangs on. Written so that a NaN or a missing
  // input falls on the "not good" side.
  const bool px4_ok = px4.connected && px4.status_valid;
  const bool in_external_mode = px4_ok &&
    px4.nav_state >= kFirstExternalNavState && px4.nav_state <= kLastExternalNavState;
  // When the drive mode reports its own slot, only that slot is the drive
  // mode. Another external mode is a mode somebody else runs, or a slot PX4
  // still keeps for a mode node that ended while the link was down: on
  // 2026-11-22 RoverManual registered as External 3 after such a restart, and
  // the remote control's mode switch then put PX4 into the dead External 1.
  // A mode node that reports no slot (older software) keeps the old rule.
  const bool own_slot_known = input.drive_mode.valid &&
    input.drive_mode.nav_state >= kFirstExternalNavState &&
    input.drive_mode.nav_state <= kLastExternalNavState;
  const bool in_drive_mode = in_external_mode &&
    (!own_slot_known || px4.nav_state == input.drive_mode.nav_state);
  const bool depth_delivering = input.depth_camera.connected &&
    input.depth_camera.colour_frames && input.depth_camera.depth_frames;
  const bool tracking_problem =
    input.tracking_camera.expected && !input.tracking_camera.has_pose;
  // The transform is stamped a little into the future on a healthy rover, so
  // a small negative age is fresh; only the distance from now counts.
  const bool map_fresh = input.map.tf_valid &&
    std::fabs(static_cast<double>(input.map.tf_age_ms)) <= config.map_stale_s * 1000.0;

  out.good_now.px4_link = px4_ok;
  // PX4 checks each mode on its own. Passing in Hold, where the rover sits
  // right after power-on, says nothing about the drive mode, which also
  // needs a position: only a pass in a drive mode ends "starting" for them.
  out.good_now.px4_checks = px4_ok && px4.armable && in_drive_mode;
  out.good_now.battery = px4_ok && px4.battery_valid;
  out.good_now.drive_mode = in_drive_mode;
  out.good_now.tracking_camera = input.tracking_camera.expected && input.tracking_camera.has_pose;
  out.good_now.depth_camera = depth_delivering;
  out.good_now.map = map_fresh;
  out.good_now.navigation = input.navigation_available;

  const bool in_grace = input.seconds_since_start >= 0.0 &&
    input.seconds_since_start < config.startup_grace_s;

  // Turn a draft into an item: the supervisor first, then the startup grace.
  auto add = [&](const Draft & draft) {
      const std::string_view part = draft.supervised;
      if (supervisor.acting_on(part)) {
        // The RECOVERING item below says that the rover is restarting it;
        // "check the cable" next to it would send the operator the wrong way.
        return;
      }
      Item item;
      item.code = draft.code;
      item.severity = draft.base;
      item.part = draft.part;
      item.message = draft.message;
      item.action = draft.action;
      item.healing = draft.self_healing;

      if (supervisor.gave_up_on(part)) {
        // The rover tried and stopped trying: the power cycle is what is
        // left, and the physical check if the part has one and that fails.
        item.healing = false;
        item.action = power_cycle_then(draft.check);
      } else if (in_grace && draft.can_start && !draft.good_once) {
        item.severity = Severity::Starting;
        item.would_block = draft.base == Severity::Blocker;
        item.healing = false;
        item.message = draft.starting_message;
        item.action = kActionStarting;
      } else if (supervisor.waiting_for(part)) {
        item.healing = true;
        item.action = draft.check.empty() ?
          kActionRoverFixes : draft.check + " " + kActionRoverAlsoTries;
      }
      out.items.push_back(std::move(item));
    };

  if (!px4_ok) {
    add(draft_px4_link(input.good_once));
  }

  if (supervisor.acting()) {
    out.items.push_back(recovering_item(input.supervisor.acting_on));
  }

  // Everything below needs PX4's own word. Without it the link item above is
  // the one reason, and guesses from stale values would only add noise.
  bool battery_blocks = false;
  if (px4_ok) {
    const bool battery_ok = px4.battery_valid &&
      px4.battery_voltage_v >= config.battery_absent_v &&
      px4.battery_remaining_pct >= config.battery_min_pct;
    if (!battery_ok) {
      const Draft battery = draft_battery(px4, config, input.good_once);
      battery_blocks = battery.base == Severity::Blocker;
      add(battery);
    }
  }

  const float brightness = input.depth_camera.brightness;
  if (input.depth_camera.connected && brightness >= 0.0f &&
    brightness < config.dark_brightness)
  {
    add(draft_too_dark(config));
  }

  if (px4_ok && !in_drive_mode) {
    add(draft_drive_mode(px4, input.drive_mode, input.good_once));
  }

  if (px4_ok && !px4.armable) {
    bool explained = false;
    std::vector<std::string> seen;
    for (const auto & code : px4.preflight_codes) {
      if (contains(seen, code)) {
        continue;
      }
      seen.push_back(code);
      Draft draft;
      if (!draft_preflight_code(code, input.good_once, draft)) {
        continue;
      }
      explained = true;
      if (code == preflight::kBattery && battery_blocks) {
        continue;  // the battery item above already says it, with a clearer text
      }
      add(draft);
    }
    if (!explained) {
      add(draft_px4_preflight(px4, input.good_once));
    }
  }

  if (tracking_problem) {
    add(draft_tracking_camera(input.tracking_camera, input.good_once));
  }
  if (!depth_delivering) {
    add(draft_depth_camera(input.good_once));
  }
  if (!map_fresh) {
    add(draft_map(tracking_problem || !depth_delivering, input.good_once));
  }
  if (!input.navigation_available) {
    add(draft_navigation(!map_fresh, input.good_once));
  }
  if (input.computer_hot) {
    add(draft_computer_hot());
  }
  if (input.disk_low) {
    add(draft_disk_low());
  }

  std::stable_sort(
    out.items.begin(), out.items.end(),
    [](const Item & a, const Item & b) {return rank(a) < rank(b);});

  bool blocker = false;
  bool healing_blocker = false;
  bool starting_blocker = false;
  for (const auto & item : out.items) {
    if (item.severity == Severity::Blocker && item.healing) {
      healing_blocker = true;
    } else if (item.severity == Severity::Blocker) {
      blocker = true;
    } else if (item.severity == Severity::Starting && item.would_block) {
      starting_blocker = true;
    }
  }

  // First match wins (design D2).
  if (px4_ok && px4.armed) {
    out.state = State::Armed;
  } else if (blocker) {
    out.state = State::Check;
  } else if (healing_blocker) {
    out.state = State::Recovering;
  } else if (starting_blocker) {
    out.state = State::Starting;
  } else if (px4_ok && px4.armable && in_drive_mode) {
    out.state = State::Ready;
  } else {
    // Not reachable: each of the three facts raises an item above when it is
    // missing. READY still names them, so that a later change to the items
    // cannot open the gate by accident.
    out.state = State::Check;
  }
  out.ready_to_arm = out.state == State::Ready;
  return out;
}

// --- Parsers --------------------------------------------------------------------

std::optional<DriveModeStatus> parse_drive_mode_status(const std::string & text)
{
  // A status line is a few dozen characters; anything huge is not one.
  if (text.empty() || text.size() > 1024) {
    return std::nullopt;
  }
  std::string_view head(text);
  std::string_view detail;
  // `detail` is the last key and runs to the end, so it may hold ';' and '='.
  constexpr std::string_view kDetailKey = "detail=";
  size_t detail_pos = std::string_view::npos;
  if (head.substr(0, kDetailKey.size()) == kDetailKey) {
    detail_pos = 0;
  } else {
    const auto separator = head.find(";detail=");
    if (separator != std::string_view::npos) {
      detail_pos = separator + 1;
    }
  }
  if (detail_pos != std::string_view::npos) {
    detail = head.substr(detail_pos + kDetailKey.size());
    head = head.substr(0, detail_pos);
  }

  DriveModeStatus status;
  while (!head.empty()) {
    const auto end = head.find(';');
    const std::string_view token = head.substr(0, end);
    head = end == std::string_view::npos ? std::string_view() : head.substr(end + 1);
    std::string_view key;
    std::string_view value;
    if (!split_key_value(token, key, value)) {
      continue;
    }
    if (key == "mode") {
      status.mode = clean_text(value, 64);
    } else if (key == "nav_state") {
      int nav_state = -1;
      status.nav_state =
        parse_int(value, nav_state) && nav_state >= 0 && nav_state <= 255 ? nav_state : -1;
    } else if (key == "state") {
      status.state = std::string(value);
    }
  }
  if (!is_known_drive_mode_state(status.state)) {
    return std::nullopt;
  }
  status.detail = clean_text(detail, 200);
  status.valid = true;
  return status;
}

std::optional<SupervisorState> parse_supervisor_state(const std::string & text)
{
  SupervisorState state;
  state.state.clear();
  bool have_updated = false;
  std::string_view rest(text);
  while (!rest.empty()) {
    const auto end = rest.find('\n');
    const std::string_view line = trim(rest.substr(0, end));
    rest = end == std::string_view::npos ? std::string_view() : rest.substr(end + 1);
    std::string_view key;
    std::string_view value;
    if (line.empty() || line.front() == '#' || !split_key_value(line, key, value)) {
      continue;
    }
    if (key == "updated") {
      have_updated = parse_int(value, state.updated) && state.updated > 0;
    } else if (key == "mode") {
      state.mode = std::string(value);
    } else if (key == "state") {
      state.state = std::string(value);
    } else if (key == "acting_on") {
      state.acting_on = clean_id(value);
    } else if (key == "action") {
      state.action = clean_text(value, 160);
    } else if (key == "gave_up") {
      state.gave_up = clean_id_list(value);
    } else if (key == "waiting") {
      state.waiting = clean_id_list(value);
    }
  }
  if (!have_updated || !is_known_supervisor_state(state.state)) {
    return std::nullopt;
  }
  return state;
}

SupervisorState effective_supervisor_state(
  const std::optional<SupervisorState> & parsed, int64_t now_epoch_s, double stale_s)
{
  const SupervisorState off;
  if (!parsed) {
    return off;
  }
  // The file is rewritten every 2 s. One that is older than the limit comes
  // from a supervisor that has stopped; one dated far in the future means the
  // clock was set back, and it cannot be trusted either.
  const double age_s = static_cast<double>(now_epoch_s - parsed->updated);
  if (!(std::fabs(age_s) <= stale_s)) {
    return off;
  }
  if (parsed->mode == "off") {
    return off;
  }
  return *parsed;
}

SupervisorState load_supervisor_state(
  const std::string & path, int64_t now_epoch_s, double stale_s)
{
  if (path.empty()) {
    return SupervisorState();
  }
  std::ifstream file(path, std::ios::in | std::ios::binary);
  if (!file) {
    return SupervisorState();
  }
  // The file is a handful of short lines; never read more than this.
  char buffer[4096];
  file.read(buffer, sizeof(buffer));
  const std::streamsize size = file.gcount();
  if (size <= 0) {
    return SupervisorState();
  }
  return effective_supervisor_state(
    parse_supervisor_state(std::string(buffer, static_cast<size_t>(size))),
    now_epoch_s, stale_s);
}

}  // namespace readiness
}  // namespace rover_monitor
