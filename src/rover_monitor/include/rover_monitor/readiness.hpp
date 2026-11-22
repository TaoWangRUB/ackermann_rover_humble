#pragma once

// The rover's readiness verdict: can it be armed from the Control Center for
// computer-driven operation, and if not, which part should the operator check
// and what should they do.
//
// The verdict decides whether a person may arm a real rover from a web page,
// so the rules live here without ROS dependencies and are covered by unit
// tests (test/test_readiness.cpp). The aggregator only gathers the inputs.
//
// Contract: openspec/changes/add-appliance-mode/design.md, section D2.
// Every message and action is written for an operator who does not know how
// the rover is built: plain words, a part to check and something to do.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace rover_monitor
{
namespace readiness
{

// --- Wire values -----------------------------------------------------------

enum class Severity
{
  Blocker,   // arming from the Control Center is refused
  Warning,   // arming is allowed, something is limited
  Starting,  // the part has not come up yet since power-on
};

enum class State
{
  Starting,    // power-on, parts still coming up
  Ready,       // disarmed, no blocker
  Armed,
  Check,       // a blocker needs the operator
  Recovering,  // a blocker the rover is fixing itself
};

const char * to_string(Severity severity);  // "blocker" | "warning" | "starting"
const char * to_string(State state);        // "STARTING" | "READY" | "ARMED" | "CHECK" | "RECOVERING"

// Item codes (stable ids for the Control Center). The PX4-side codes are in
// rover_monitor/px4_preflight.hpp; RECOVERING_<PART> is built from the
// supervisor's part id.
inline constexpr char kCodePx4Link[] = "PX4_LINK";
inline constexpr char kCodePx4Preflight[] = "PX4_PREFLIGHT";
inline constexpr char kCodeDriveMode[] = "DRIVE_MODE";
inline constexpr char kCodeBattery[] = "BATTERY";
inline constexpr char kCodeTooDark[] = "TOO_DARK";
inline constexpr char kCodeTrackingCamera[] = "TRACKING_CAMERA";
inline constexpr char kCodeDepthCamera[] = "DEPTH_CAMERA";
inline constexpr char kCodeMap[] = "MAP";
inline constexpr char kCodeNavigation[] = "NAVIGATION";
inline constexpr char kCodeComputerHot[] = "COMPUTER_HOT";
inline constexpr char kCodeDiskLow[] = "DISK_LOW";
inline constexpr char kCodeRecoveringPrefix[] = "RECOVERING_";

// The action for a part the supervisor gave up on (design D2).
inline constexpr char kActionPowerCycle[] =
  "Switch the rover off, wait 10 seconds and switch it on again.";

// PX4 nav_state range of the external modes: the rover's drive modes.
inline constexpr int kFirstExternalNavState = 23;
inline constexpr int kLastExternalNavState = 30;
inline constexpr int kNavStateManual = 0;

struct Item
{
  std::string code;
  Severity severity{Severity::Warning};
  std::string part;
  std::string message;
  std::string action;
  bool healing{false};
  // Not sent to the Control Center: a "starting" item that turns into a
  // blocker when the startup grace ends. It decides STARTING against READY.
  bool would_block{false};
};

// --- Inputs ----------------------------------------------------------------

struct Config
{
  double startup_grace_s{360.0};  // how long a part may still be "starting"
  bool bench_mode{false};         // battery and darkness warn instead of block
  double battery_min_pct{20.0};
  double battery_absent_v{5.0};   // below this the battery counts as not connected
  double dark_brightness{8.0};    // mean of the colour image, 0..255
  double map_stale_s{5.0};        // older map -> odom transform: no map position
};

struct Px4Facts
{
  bool connected{false};      // the monitor receives PX4 data
  bool status_valid{false};   // armed, armable and nav_state are fresh
  bool armed{false};
  bool armable{false};        // PX4 pre-arm checks pass in the current mode
  int nav_state{-1};
  bool battery_valid{false};  // the battery fields are fresh
  float battery_voltage_v{0.0f};
  float battery_remaining_pct{0.0f};
  bool rc_connected{false};
  // PX4-side reasons that can explain armable == false (px4_preflight.hpp).
  std::vector<std::string> preflight_codes;
};

struct DepthCameraFacts
{
  bool connected{false};
  bool colour_frames{false};  // at least one colour frame in the last second
  bool depth_frames{false};   // at least one depth frame in the last second
  float brightness{-1.0f};    // -1: not measured
};

struct TrackingCameraFacts
{
  bool expected{false};  // false: the rover runs without a tracking camera
  bool answering{false};  // its motion data flows
  bool has_pose{false};   // its odometry flows
};

struct MapFacts
{
  bool tf_valid{false};    // a map -> odom transform exists
  float tf_age_ms{0.0f};   // may be a little negative: the transform is future-dated
};

// Drive-mode status of design D1 (/px4_modes/drive_mode_status).
struct DriveModeStatus
{
  bool valid{false};  // false: nothing recent was reported
  std::string mode;   // e.g. "RoverManual"
  int nav_state{-1};  // the mode's own nav_state, -1 when not given
  std::string state;  // off, waiting, selecting, active, rc, operator, armed, failed
  std::string detail;
};

// Supervisor state file of design D4. `state` is "off" when there is no
// supervisor: no file, an unreadable one or one that is too old.
struct SupervisorState
{
  int64_t updated{0};  // epoch seconds
  std::string mode;    // active, dry-run, off
  std::string state{"off"};  // off, watching, acting, gave_up, paused, dry-run
  std::string acting_on;     // part id, empty when none
  std::string action;        // the supervisor's own words, not shown to the operator
  std::vector<std::string> gave_up;
  std::vector<std::string> waiting;
};

// One flag per part that comes up by itself after power-on.
struct PartFlags
{
  bool px4_link{false};
  bool px4_checks{false};  // PX4's checks passed in a drive mode (not in Hold)
  bool battery{false};  // a battery reading has arrived (not: the battery is full)
  bool drive_mode{false};
  bool tracking_camera{false};
  bool depth_camera{false};
  bool map{false};
  bool navigation{false};

  // Remember every part that is good now. A part that was good once is never
  // reported as "starting" again.
  void latch(const PartFlags & now);
};

struct Input
{
  Config config;
  double seconds_since_start{0.0};  // since the monitor started
  PartFlags good_once;              // parts that have been good since then

  Px4Facts px4;
  DepthCameraFacts depth_camera;
  TrackingCameraFacts tracking_camera;
  MapFacts map;
  bool navigation_available{false};
  bool computer_hot{false};  // existing alerts JETSON_CPU_HOT / HW_THROTTLE_THERMAL
  bool disk_low{false};      // existing alert JETSON_DISK_LOW

  DriveModeStatus drive_mode;
  SupervisorState supervisor;
};

struct Result
{
  State state{State::Check};
  bool ready_to_arm{false};
  // Blockers the operator must clear first, then blockers the rover is fixing,
  // then starting parts, then warnings.
  std::vector<Item> items;
  std::string drive_mode;
  std::string drive_mode_state;
  std::string drive_mode_detail;
  std::string supervisor_state{"off"};
  bool bench_mode{false};
  // Parts that are good in this evaluation; the caller latches them into
  // Input::good_once for the next one.
  PartFlags good_now;
};

// The verdict. A pure function: same input, same result.
Result evaluate(const Input & input);

// --- Parsers for the two text contracts --------------------------------------

// "mode=RoverManual;nav_state=23;state=selecting;detail=attempt 2". `detail`
// is the last key and runs to the end of the string. Returns nothing for text
// without a known state.
std::optional<DriveModeStatus> parse_drive_mode_status(const std::string & text);

// key=value lines of the supervisor state file. Returns nothing when
// `updated` or `state` is missing or not understood.
std::optional<SupervisorState> parse_supervisor_state(const std::string & text);

// The state to act on: "off" when nothing was parsed, when the file is older
// than `stale_s` (or dated that far in the future), or when the supervisor
// says it is off.
SupervisorState effective_supervisor_state(
  const std::optional<SupervisorState> & parsed, int64_t now_epoch_s, double stale_s);

// Read and judge the state file. A missing or unreadable file is "off".
SupervisorState load_supervisor_state(
  const std::string & path, int64_t now_epoch_s, double stale_s);

}  // namespace readiness
}  // namespace rover_monitor
