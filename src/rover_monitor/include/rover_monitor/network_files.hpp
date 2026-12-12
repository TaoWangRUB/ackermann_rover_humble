#pragma once

// The three files rover_monitor shares with rover-network.service, the host
// service that owns the rover's Wi-Fi: home Wi-Fi or the rover's own network.
//
//   network.request  written here when the operator picks a mode on the page,
//                    consumed (removed) by the service within a second
//   network.state    written by the service every 2 s, reported to the page
//   vehicle.state    written here every heartbeat: the service must not switch
//                    while the rover is armed
//
// A switch drops the page's connection, Disarm and E-STOP included, so these
// rules live here without ROS dependencies and are covered by unit tests
// (test/test_network_files.cpp). telemetry_publisher only calls them.
//
// Contract: openspec/changes/add-appliance-mode/design.md, section D6.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace rover_monitor
{
namespace network
{

// --- Wire values -----------------------------------------------------------

// The rover's own network when its state file does not name it (design D6).
inline constexpr char kDefaultRoverSsid[] = "rover";
inline constexpr char kDefaultRoverAddress[] = "10.43.0.1";

// Answers to the operator, for the Control Center's command acknowledgement.
inline constexpr char kRefusedArmed[] =
  "Disarm before changing the Wi-Fi: the page loses its connection while the rover "
  "switches, Disarm and E-STOP included.";
inline constexpr char kRefusedArmedNoStatus[] =
  "The rover was armed when the flight controller last answered, and it does not answer "
  "now: the Wi-Fi stays as it is until the flight controller reports disarmed.";
inline constexpr char kRefusedNoService[] =
  "The rover's network service is not running, so the Wi-Fi cannot be changed from "
  "the page.";
inline constexpr char kAcceptedHome[] = "The rover goes back to its known Wi-Fi.";
inline constexpr char kAcceptedAuto[] = "The rover chooses its Wi-Fi by itself.";

// "auto", "rover" or "home", exactly.
bool is_valid_mode(const std::string & mode);

// The refusal for any other mode. The mode is quoted cleaned and shortened.
std::string unknown_mode_message(const std::string & mode);

// --- Files written here ------------------------------------------------------

// "id=<cmd_id>\nmode=<mode>\nrequested=<epoch s>\n". The id comes from the
// page, so it is made one line of valid UTF-8 first: it cannot add a key.
std::string format_request(
  const std::string & cmd_id, const std::string & mode, int64_t requested_epoch_s);

// "updated=<epoch s>\narmed=0|1\npx4_connected=0|1\n". `armed` is the last
// state PX4 reported; it stays 1 while PX4 is silent after being armed.
std::string format_vehicle_state(int64_t updated_epoch_s, bool armed, bool px4_connected);

// --- The service's state file -------------------------------------------------

struct NetworkState
{
  int64_t updated{0};        // epoch seconds
  std::string mode;          // auto | rover | home
  std::string active;        // home | rover | switching | none
  std::string ssid;          // network the rover is on, or offers
  std::string address;       // the rover's address on it
  int32_t clients{0};        // devices joined to the rover's own network
  std::string detail;        // plain words for the operator; may be empty
  int64_t revert_at{0};      // epoch seconds, 0 = no revert pending
  std::string last_id;       // cmd_id of the last request
  std::string last_result;   // "" | ok | reverted | failed | refused
};

// key=value lines. Returns nothing when `updated`, `mode` or `active` is
// missing or not understood: the page then shows no network state rather
// than a guess. Other keys fall back to their defaults when they are missing
// or not understood. Every text is one line of valid UTF-8, bounded, because
// the Control Center drops a whole telemetry message that carries invalid
// UTF-8 in a string field.
std::optional<NetworkState> parse_network_state(const std::string & text);

// True when `updated` is at most `stale_s` from now, in either direction: a
// file dated further in the future comes from a clock that was set back.
bool is_fresh(int64_t updated_epoch_s, int64_t now_epoch_s, double stale_s);

// Seconds until the service switches back: max(0, revert_at - now), 0 when no
// revert is pending, never more than fits the telemetry field.
int32_t revert_in_s(int64_t revert_at_epoch_s, int64_t now_epoch_s);

// What the page tells the operator once the request is handed over. For
// "rover" it names the network to join and the page to open: from the state
// when the rover is already on its own network, else the defaults above.
std::string accepted_message(const std::string & mode, const std::optional<NetworkState> & state);

// --- File access ---------------------------------------------------------------

// The state file is a handful of short lines; never more than this is read.
inline constexpr std::size_t kMaxStateFileBytes = 4096;

// Read and judge the state file. Nothing when the path is empty, the file is
// missing, not a regular file (a FIFO would block the heartbeat), unreadable,
// not understood or not fresh. Of a file larger than kMaxStateFileBytes only
// the complete lines within the limit count.
std::optional<NetworkState> load_network_state(
  const std::string & path, int64_t now_epoch_s, double stale_s);

// Replace `path` with `text` so that readers see the old file or the new one,
// never half of one: a temporary file in the same directory, then a rename.
// Creates the directory when it is missing. The file is readable by all
// (mode 0644): the service on the host may run as another user. Returns an
// empty string on success, else the reason in plain words.
std::string write_file_atomically(const std::string & path, const std::string & text);

}  // namespace network
}  // namespace rover_monitor
