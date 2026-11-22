#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <future>
#include <iterator>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "rover_monitor/network_files.hpp"

namespace net = rover_monitor::network;

#ifndef TEST_TMP_DIR
#define TEST_TMP_DIR "test_tmp_network"
#endif

namespace
{

constexpr int64_t kNow = 1795000000;  // an epoch second in November 2026
constexpr int64_t kInt64Max = std::numeric_limits<int64_t>::max();
constexpr int64_t kInt64Min = std::numeric_limits<int64_t>::min();
constexpr int32_t kInt32Max = std::numeric_limits<int32_t>::max();

// The example of design D6, without the comments the design adds to explain
// the keys.
const char kStateFile[] =
  "updated=1795000000\n"
  "mode=auto\n"
  "active=rover\n"
  "ssid=rover\n"
  "address=10.43.0.1\n"
  "clients=1\n"
  "detail=One device is joined to the rover's Wi-Fi.\n"
  "revert_at=0\n"
  "last_id=cmd-42\n"
  "last_result=ok\n";

const char kMinimalStateFile[] = "updated=1795000000\nmode=home\nactive=home\n";

// A fresh directory per test, so that runs do not see each other's files.
std::string test_dir(const std::string & name)
{
  const std::filesystem::path dir = std::filesystem::path(TEST_TMP_DIR) / name;
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  return dir.string();
}

std::string write_file(const std::string & dir, const std::string & name, const std::string & text)
{
  const std::string path = dir + "/" + name;
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file << text;
  return path;
}

std::string read_file(const std::string & path)
{
  std::ifstream file(path, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

std::vector<std::string> names_in(const std::string & dir)
{
  std::vector<std::string> names;
  for (const auto & entry : std::filesystem::directory_iterator(dir)) {
    names.push_back(entry.path().filename().string());
  }
  return names;
}

// The key=value lines of a file this code writes; a key that appears twice
// fails the test, because a reader could take either.
std::map<std::string, std::string> keys_of(const std::string & text)
{
  std::map<std::string, std::string> keys;
  size_t start = 0;
  while (start < text.size()) {
    size_t end = text.find('\n', start);
    if (end == std::string::npos) {
      end = text.size();
    }
    const std::string line = text.substr(start, end - start);
    start = end + 1;
    const size_t eq = line.find('=');
    if (eq == std::string::npos) {
      ADD_FAILURE() << "line without '=': '" << line << "'";
      continue;
    }
    if (!keys.emplace(line.substr(0, eq), line.substr(eq + 1)).second) {
      ADD_FAILURE() << "key twice: '" << line.substr(0, eq) << "'";
    }
  }
  return keys;
}

// Strict UTF-8 check, written independently of the code under test: decode
// each code point, then insist on the shortest form, no surrogates and at
// most U+10FFFF.
bool is_valid_utf8(const std::string & text)
{
  static const uint32_t kSmallest[] = {0, 0, 0x80, 0x800, 0x10000};
  size_t i = 0;
  while (i < text.size()) {
    const auto lead = static_cast<unsigned char>(text[i]);
    uint32_t code = 0;
    size_t length = 0;
    if (lead < 0x80) {
      code = lead;
      length = 1;
    } else if ((lead & 0xE0) == 0xC0) {
      code = lead & 0x1Fu;
      length = 2;
    } else if ((lead & 0xF0) == 0xE0) {
      code = lead & 0x0Fu;
      length = 3;
    } else if ((lead & 0xF8) == 0xF0) {
      code = lead & 0x07u;
      length = 4;
    } else {
      return false;
    }
    if (i + length > text.size()) {
      return false;
    }
    for (size_t k = 1; k < length; ++k) {
      const auto next = static_cast<unsigned char>(text[i + k]);
      if ((next & 0xC0) != 0x80) {
        return false;
      }
      code = (code << 6) | (next & 0x3Fu);
    }
    if (code < kSmallest[length] || (code >= 0xD800 && code <= 0xDFFF) || code > 0x10FFFF) {
      return false;
    }
    i += length;
  }
  return true;
}

bool has_control_characters(const std::string & text)
{
  for (const char c : text) {
    const auto u = static_cast<unsigned char>(c);
    if (u < 0x20 || u == 0x7f) {
      return true;
    }
  }
  return false;
}

// A text field of the parsed state must be safe for the telemetry message.
void expect_clean(const std::string & text, size_t max_bytes, const std::string & what)
{
  EXPECT_TRUE(is_valid_utf8(text)) << what;
  EXPECT_FALSE(has_control_characters(text)) << what;
  EXPECT_LE(text.size(), max_bytes) << what;
}

std::string all_byte_values()
{
  std::string bytes;
  for (int i = 0; i < 256; ++i) {
    bytes.push_back(static_cast<char>(i));
  }
  return bytes;
}

}  // namespace

// --- Modes -------------------------------------------------------------------------

TEST(NetworkMode, AcceptsTheThreeModesOfTheDesign)
{
  for (const char * mode : {"auto", "rover", "home"}) {
    EXPECT_TRUE(net::is_valid_mode(mode)) << mode;
  }
}

TEST(NetworkMode, RejectsEverythingElse)
{
  for (const std::string & mode : std::vector<std::string>{
      "", "AUTO", "Rover", " rover", "rover ", "rover\n", "ap", "station", "none",
      "switching", "auto;rover", "rover=home", std::string("rover\0", 6),
      std::string(1000, 'a')})
  {
    EXPECT_FALSE(net::is_valid_mode(mode)) << "'" << mode << "'";
  }
}

TEST(NetworkMode, UnknownModeMessageQuotesTheModeCleanedAndShort)
{
  EXPECT_EQ(net::unknown_mode_message("ap"),
    "Unknown Wi-Fi mode \"ap\": use auto, rover or home.");
  const std::string message = net::unknown_mode_message("x\ny\xff" + std::string(500, 'z'));
  EXPECT_TRUE(is_valid_utf8(message));
  EXPECT_FALSE(has_control_characters(message));
  EXPECT_EQ(message.rfind("Unknown Wi-Fi mode \"x y?zz", 0), 0u) << message;
  EXPECT_LT(message.size(), 100u);
}

// --- Request file (written here) -----------------------------------------------------

TEST(RequestFile, HasTheThreeKeysOfTheDesign)
{
  EXPECT_EQ(net::format_request("c0ffee-1", "rover", kNow),
    "id=c0ffee-1\nmode=rover\nrequested=1795000000\n");
  EXPECT_EQ(net::format_request("x", "auto", kNow), "id=x\nmode=auto\nrequested=1795000000\n");
  EXPECT_EQ(net::format_request("y", "home", kNow), "id=y\nmode=home\nrequested=1795000000\n");
}

TEST(RequestFile, CommandIdCannotAddAKey)
{
  // The id comes from the page; a line break in it must not become a line.
  const auto keys = keys_of(net::format_request("abc\nmode=home\r\nrequested=1", "rover", kNow));
  ASSERT_EQ(keys.size(), 3u);
  EXPECT_EQ(keys.at("id"), "abc mode=home  requested=1");
  EXPECT_EQ(keys.at("mode"), "rover");
  EXPECT_EQ(keys.at("requested"), "1795000000");
}

TEST(RequestFile, CommandIdIsBoundedValidText)
{
  const std::string text =
    net::format_request(std::string(1000, 'x') + "\xc3\xa9\xff\x01", "auto", kNow);
  EXPECT_TRUE(is_valid_utf8(text));
  const auto keys = keys_of(text);
  ASSERT_EQ(keys.size(), 3u);
  EXPECT_EQ(keys.at("id"), std::string(128, 'x'));

  // A character that does not fit whole is left out, not cut in two.
  EXPECT_EQ(keys_of(net::format_request(std::string(127, 'x') + "\xc3\xa9", "auto", kNow)).at("id"),
    std::string(127, 'x'));
  EXPECT_EQ(keys_of(net::format_request("caf\xc3\xa9", "auto", kNow)).at("id"), "caf\xc3\xa9");
}

// --- Vehicle file (written here) -------------------------------------------------------

TEST(VehicleFile, HasTheThreeKeysOfTheDesign)
{
  EXPECT_EQ(net::format_vehicle_state(kNow, false, true),
    "updated=1795000000\narmed=0\npx4_connected=1\n");
  EXPECT_EQ(net::format_vehicle_state(kNow, true, true),
    "updated=1795000000\narmed=1\npx4_connected=1\n");
  // Armed when PX4 last reported, silent now: still armed for the reader.
  EXPECT_EQ(net::format_vehicle_state(kNow, true, false),
    "updated=1795000000\narmed=1\npx4_connected=0\n");
  EXPECT_EQ(net::format_vehicle_state(kNow, false, false),
    "updated=1795000000\narmed=0\npx4_connected=0\n");
}

// --- State file (written by the service) ------------------------------------------------

TEST(NetworkStateFile, ParsesTheExampleOfTheDesign)
{
  const auto state = net::parse_network_state(kStateFile);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->updated, 1795000000);
  EXPECT_EQ(state->mode, "auto");
  EXPECT_EQ(state->active, "rover");
  EXPECT_EQ(state->ssid, "rover");
  EXPECT_EQ(state->address, "10.43.0.1");
  EXPECT_EQ(state->clients, 1);
  EXPECT_EQ(state->detail, "One device is joined to the rover's Wi-Fi.");
  EXPECT_EQ(state->revert_at, 0);
  EXPECT_EQ(state->last_id, "cmd-42");
  EXPECT_EQ(state->last_result, "ok");
}

TEST(NetworkStateFile, AcceptsEveryValueOfTheDesign)
{
  for (const char * mode : {"auto", "rover", "home"}) {
    for (const char * active : {"home", "rover", "switching", "none"}) {
      for (const char * result : {"", "ok", "reverted", "failed", "refused"}) {
        const auto state = net::parse_network_state(
          std::string("updated=1795000000\nmode=") + mode + "\nactive=" + active +
          "\nlast_result=" + result + "\n");
        ASSERT_TRUE(state.has_value()) << mode << " " << active << " " << result;
        EXPECT_EQ(state->mode, mode);
        EXPECT_EQ(state->active, active);
        EXPECT_EQ(state->last_result, result);
      }
    }
  }
}

TEST(NetworkStateFile, MissingOptionalKeysTakeTheirDefaults)
{
  const auto state = net::parse_network_state(kMinimalStateFile);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->mode, "home");
  EXPECT_EQ(state->active, "home");
  EXPECT_TRUE(state->ssid.empty());
  EXPECT_TRUE(state->address.empty());
  EXPECT_EQ(state->clients, 0);
  EXPECT_TRUE(state->detail.empty());
  EXPECT_EQ(state->revert_at, 0);
  EXPECT_TRUE(state->last_id.empty());
  EXPECT_TRUE(state->last_result.empty());
}

TEST(NetworkStateFile, RejectsFilesWithoutAUsableTimeModeOrActive)
{
  for (const std::string & text : std::vector<std::string>{
      "",
      "\n\n",
      "mode=auto\nactive=home\n",                          // no time: freshness unknown
      "updated=1795000000\nactive=home\n",                 // no mode
      "updated=1795000000\nmode=auto\n",                   // nothing about what runs
      "updated=\nmode=auto\nactive=home\n",
      "updated=yesterday\nmode=auto\nactive=home\n",
      "updated=1795000000.5\nmode=auto\nactive=home\n",
      "updated=0\nmode=auto\nactive=home\n",
      "updated=-1795000000\nmode=auto\nactive=home\n",
      "updated=99999999999999999999999\nmode=auto\nactive=home\n",
      "updated=1795000000\nmode=\nactive=home\n",
      "updated=1795000000\nmode=Auto\nactive=home\n",
      "updated=1795000000\nmode=station\nactive=home\n",
      "updated=1795000000\nmode=auto\nactive=\n",
      "updated=1795000000\nmode=auto\nactive=station\n",
      "updated=1795000000\nmode=auto\nactive=rover # its own network\n",
      "updated=1795000000 mode=auto active=home\n",        // one line: only `updated`
      "updated=1795000000\nmode=auto\nactive=home\nupdated=later\n",  // the last line counts
      "binary\x01\x02garbage"})
  {
    EXPECT_FALSE(net::parse_network_state(text).has_value()) << "'" << text << "'";
  }
}

TEST(NetworkStateFile, ToleratesSpacingCommentsLineEndsAndUnknownKeys)
{
  const auto state = net::parse_network_state(
    "# written by rover-network.service\r\n"
    "\r\n"
    "  updated = 1795000000 \r\n"
    "mode= rover\r\n"
    "active =rover\r\n"
    "future_key=whatever=else\r\n"
    "a line without the sign\r\n"
    "ssid=\r\n"
    "clients= 3 \r\n"
    "detail=Two = signs; and # are text here\r\n"
    "last_result=reverted");  // no line end at the end
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->updated, 1795000000);
  EXPECT_EQ(state->mode, "rover");
  EXPECT_EQ(state->active, "rover");
  EXPECT_TRUE(state->ssid.empty());
  EXPECT_EQ(state->clients, 3);
  EXPECT_EQ(state->detail, "Two = signs; and # are text here");
  EXPECT_EQ(state->last_result, "reverted");
}

TEST(NetworkStateFile, TheLastLineOfAKeyCounts)
{
  const auto state = net::parse_network_state(
    std::string(kStateFile) + "active=switching\nclients=2\n");
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->active, "switching");
  EXPECT_EQ(state->clients, 2);
}

TEST(NetworkStateFile, AnUnknownResultIsNoResult)
{
  for (const char * result : {"timeout", "OK", "ok!", "ok ok"}) {
    const auto state =
      net::parse_network_state(std::string(kMinimalStateFile) + "last_result=" + result + "\n");
    ASSERT_TRUE(state.has_value()) << result;
    EXPECT_EQ(state->last_result, "") << result;
  }
}

TEST(NetworkStateFile, NumbersThatAreNotUnderstoodTakeTheirDefaults)
{
  for (const char * clients : {"-1", "256", "2147483648", "99999999999999999999", "1.5",
      "two", "", "0x10", "+3", "3 devices"})
  {
    const auto state =
      net::parse_network_state(std::string(kMinimalStateFile) + "clients=" + clients + "\n");
    ASSERT_TRUE(state.has_value()) << clients;
    EXPECT_EQ(state->clients, 0) << clients;
  }
  for (const char * revert_at : {"-1", "-1795000180", "99999999999999999999", "1795000180.5",
      "soon", "", "0"})
  {
    const auto state =
      net::parse_network_state(std::string(kMinimalStateFile) + "revert_at=" + revert_at + "\n");
    ASSERT_TRUE(state.has_value()) << revert_at;
    EXPECT_EQ(state->revert_at, 0) << revert_at;
  }
  const auto state = net::parse_network_state(
    std::string(kMinimalStateFile) + "clients=255\nrevert_at=9223372036854775807\n");
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->clients, 255);
  EXPECT_EQ(state->revert_at, kInt64Max);
}

TEST(NetworkStateFile, TextsAreOneLineOfValidUtf8AndBounded)
{
  const auto state = net::parse_network_state(
    std::string(kMinimalStateFile) +
    "ssid=Wohnung M\xc3\xbcller\n" +                                       // kept as it is
    "detail=bad \xff byte, cut \xe2\x82 sequence, \xed\xa0\x80 surrogate, "
    "\xc0\xaf overlong, tab\there, bell\x07 " + std::string(400, 'd') + "\n" +
    "last_id=" + std::string(300, 'i') + "\n");
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->ssid, "Wohnung M\xc3\xbcller");
  expect_clean(state->detail, 200, "detail");
  EXPECT_EQ(state->detail.rfind("bad ? byte, cut ?? sequence, ??? surrogate, ?? overlong, "
    "tab here, bell  d", 0), 0u) << state->detail;
  expect_clean(state->last_id, 128, "last_id");
  EXPECT_EQ(state->last_id, std::string(128, 'i'));

  // A long SSID is cut between characters, never inside one.
  const auto long_ssid = net::parse_network_state(
    std::string(kMinimalStateFile) + "ssid=" + std::string(63, 's') + "\xc3\xbc\n");
  ASSERT_TRUE(long_ssid.has_value());
  EXPECT_EQ(long_ssid->ssid, std::string(63, 's'));
}

TEST(NetworkStateFile, BinaryInValuesNeverReachesTheTelemetry)
{
  const std::string bytes = all_byte_values();
  const auto state = net::parse_network_state(
    std::string(kMinimalStateFile) + "ssid=" + bytes + "\ndetail=" + bytes + "\n");
  // The line break inside the bytes ends the ssid line; whatever follows is
  // not a key. The texts that were read are clean either way.
  ASSERT_TRUE(state.has_value());
  expect_clean(state->ssid, 64, "ssid");
  expect_clean(state->detail, 200, "detail");
  expect_clean(state->address, 45, "address");
  expect_clean(state->last_id, 128, "last_id");
}

TEST(NetworkStateFile, AddressTakesOnlyTheCharactersOfAnIpAddress)
{
  const std::vector<std::pair<std::string, std::string>> cases{
    {"10.43.0.1", "10.43.0.1"},
    {" 192.168.0.168 ", "192.168.0.168"},
    {"fe80::1", "fe80::1"},
    {"10.43.0.1/24", ""},
    {"10.43.0.1; reboot", ""},
    {"rover.local", ""},
    {"http://10.43.0.1", ""},
    {std::string(46, '1'), ""},
    {"", ""},
  };
  for (const auto & [given, expected] : cases) {
    const auto state =
      net::parse_network_state(std::string(kMinimalStateFile) + "address=" + given + "\n");
    ASSERT_TRUE(state.has_value()) << given;
    EXPECT_EQ(state->address, expected) << given;
  }
}

TEST(NetworkStateFile, GarbageAndBinaryAreRejected)
{
  for (const std::string & text : std::vector<std::string>{
      "garbage",
      "=",
      "===\n=\n",
      std::string(8192, '\0'),
      all_byte_values(),
      "\xef\xbb\xbfupdated=1795000000\nmode=auto\nactive=home\n" + all_byte_values()})
  {
    // The last one has a byte-order mark glued to its first key, and ends in
    // binary that holds "\n" but no valid "updated=" line of its own.
    EXPECT_FALSE(net::parse_network_state(text).has_value());
  }
}

TEST(NetworkStateFile, AHugeTextDoesNotBreakTheParser)
{
  // The loader reads at most kMaxStateFileBytes; the parser alone copes too.
  std::string text(kStateFile);
  for (int i = 0; i < 20000; ++i) {
    text += "noise=" + std::to_string(i) + "\n";
  }
  const auto state = net::parse_network_state(text);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->active, "rover");
}

// --- Fresh or stale ------------------------------------------------------------------

TEST(NetworkStateFreshness, WithinTheLimitInEitherDirection)
{
  for (const int64_t age : {0, 2, 15, -1, -15}) {
    EXPECT_TRUE(net::is_fresh(kNow, kNow + age, 15.0)) << age;
  }
  for (const int64_t age : {16, 60, 86400, -16, -3600}) {
    EXPECT_FALSE(net::is_fresh(kNow, kNow + age, 15.0)) << age;
  }
}

TEST(NetworkStateFreshness, ExtremeTimesAreStaleWithoutOverflow)
{
  EXPECT_FALSE(net::is_fresh(kInt64Max, kNow, 15.0));
  EXPECT_FALSE(net::is_fresh(1, kNow, 15.0));
  EXPECT_FALSE(net::is_fresh(kInt64Max, kInt64Min, 15.0));
  EXPECT_FALSE(net::is_fresh(1, kInt64Max, 15.0));
  // A limit that is not a number, or below zero, lets nothing through.
  EXPECT_FALSE(net::is_fresh(kNow, kNow, std::nan("")));
  EXPECT_FALSE(net::is_fresh(kNow, kNow, -1.0));
}

// --- Seconds until the switch back -----------------------------------------------------

TEST(RevertIn, NothingPending)
{
  EXPECT_EQ(net::revert_in_s(0, kNow), 0);
  EXPECT_EQ(net::revert_in_s(-5, kNow), 0);
  EXPECT_EQ(net::revert_in_s(kInt64Min, kNow), 0);
}

TEST(RevertIn, CountsDownToZero)
{
  EXPECT_EQ(net::revert_in_s(kNow + 180, kNow), 180);
  EXPECT_EQ(net::revert_in_s(kNow + 180, kNow + 179), 1);
  EXPECT_EQ(net::revert_in_s(kNow + 180, kNow + 180), 0);
  EXPECT_EQ(net::revert_in_s(kNow + 180, kNow + 500), 0);
}

TEST(RevertIn, NeverMoreThanTheTelemetryFieldHolds)
{
  EXPECT_EQ(net::revert_in_s(kNow + kInt32Max, kNow), kInt32Max);
  EXPECT_EQ(net::revert_in_s(kNow + int64_t{kInt32Max} + 1, kNow), kInt32Max);
  EXPECT_EQ(net::revert_in_s(kInt64Max, kNow), kInt32Max);
  EXPECT_EQ(net::revert_in_s(kInt64Max, kInt64Min), kInt32Max);
  EXPECT_EQ(net::revert_in_s(5, -5), 10);
}

TEST(RevertIn, FromTheStateFile)
{
  const auto state = net::parse_network_state(
    "updated=1795000000\nmode=auto\nactive=rover\nrevert_at=1795000180\n");
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(net::revert_in_s(state->revert_at, kNow + 30), 150);
}

// --- What the operator is told ------------------------------------------------------------

TEST(AcceptedMessage, RoverNamesTheNetworkAndThePage)
{
  EXPECT_EQ(net::accepted_message("rover", std::nullopt),
    "The rover switches to its own Wi-Fi \"rover\": join it and open http://10.43.0.1:8080.");
}

TEST(AcceptedMessage, RoverTakesTheNameFromTheStateOnlyOnItsOwnNetwork)
{
  net::NetworkState state;
  state.mode = "auto";
  state.active = "rover";
  state.ssid = "rover-7";
  state.address = "10.43.7.1";
  EXPECT_EQ(net::accepted_message("rover", state),
    "The rover switches to its own Wi-Fi \"rover-7\": join it and open http://10.43.7.1:8080.");

  // On home Wi-Fi the state names the home network: not the one to join.
  state.active = "home";
  state.ssid = "HomeNet";
  state.address = "192.168.0.50";
  EXPECT_EQ(net::accepted_message("rover", state),
    "The rover switches to its own Wi-Fi \"rover\": join it and open http://10.43.0.1:8080.");

  state.active = "rover";
  state.ssid.clear();
  state.address.clear();
  EXPECT_EQ(net::accepted_message("rover", state),
    "The rover switches to its own Wi-Fi \"rover\": join it and open http://10.43.0.1:8080.");
}

TEST(AcceptedMessage, HomeAndAuto)
{
  EXPECT_EQ(net::accepted_message("home", std::nullopt), "The rover goes back to its known Wi-Fi.");
  EXPECT_EQ(net::accepted_message("auto", std::nullopt), "The rover chooses its Wi-Fi by itself.");
  EXPECT_EQ(net::accepted_message("ap", std::nullopt), "");
}

// --- Reading the state file ----------------------------------------------------------------

TEST(LoadNetworkState, NoPathOrMissingFileIsNothing)
{
  const std::string dir = test_dir("load_missing");
  EXPECT_FALSE(net::load_network_state("", kNow, 15.0).has_value());
  EXPECT_FALSE(net::load_network_state(dir + "/does_not_exist.state", kNow, 15.0).has_value());
  EXPECT_FALSE(net::load_network_state("/proc/does/not/exist", kNow, 15.0).has_value());
}

TEST(LoadNetworkState, DirectoryIsNothing)
{
  EXPECT_FALSE(net::load_network_state(test_dir("load_directory"), kNow, 15.0).has_value());
}

TEST(LoadNetworkState, FifoIsNothingAndDoesNotWait)
{
  const std::string dir = test_dir("load_fifo");
  const std::string path = dir + "/network.state";
  ASSERT_EQ(::mkfifo(path.c_str(), 0600), 0);
  auto result = std::async(std::launch::async, [&path]() {
      return net::load_network_state(path, kNow, 15.0).has_value();
    });
  if (result.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
    // Free the blocked reader so the test ends instead of hanging.
    const int fd = ::open(path.c_str(), O_WRONLY | O_NONBLOCK);
    if (fd >= 0) {
      ::close(fd);
    }
    ADD_FAILURE() << "reading a FIFO waited for a writer";
  }
  EXPECT_FALSE(result.get());
}

TEST(LoadNetworkState, ReadsAFreshFile)
{
  const std::string path = write_file(test_dir("load_fresh"), "network.state", kStateFile);
  const auto state = net::load_network_state(path, kNow + 3, 15.0);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->active, "rover");
  EXPECT_EQ(state->clients, 1);
}

TEST(LoadNetworkState, StaleOrFutureFileIsNothing)
{
  const std::string path = write_file(test_dir("load_stale"), "network.state", kStateFile);
  EXPECT_TRUE(net::load_network_state(path, kNow + 15, 15.0).has_value());
  EXPECT_FALSE(net::load_network_state(path, kNow + 16, 15.0).has_value());
  EXPECT_TRUE(net::load_network_state(path, kNow - 15, 15.0).has_value());
  EXPECT_FALSE(net::load_network_state(path, kNow - 16, 15.0).has_value());
}

TEST(LoadNetworkState, EmptyGarbagePartialAndBinaryFilesAreNothing)
{
  const std::string dir = test_dir("load_garbage");
  for (const auto & [name, text] : std::vector<std::pair<std::string, std::string>>{
      {"empty", ""},
      {"garbage", "not a state file\n"},
      {"partial", "updated=1795000000\nmode=au"},  // cut short, as a careless writer leaves it
      {"zeros", std::string(8192, '\0')},
      {"bytes", all_byte_values()}})
  {
    EXPECT_FALSE(net::load_network_state(write_file(dir, name, text), kNow, 15.0).has_value())
      << name;
  }
}

TEST(LoadNetworkState, OfAnOversizedFileOnlyCompleteLinesWithinTheLimitCount)
{
  const std::string dir = test_dir("load_oversized");

  // The keys first, then the file grew by mistake: still read, never whole.
  const auto grown = net::load_network_state(
    write_file(dir, "grown", std::string(kStateFile) + std::string(100000, '#') + "\n"),
    kNow, 15.0);
  ASSERT_TRUE(grown.has_value());
  EXPECT_EQ(grown->active, "rover");

  // A line cut by the limit is dropped: "clients=12" must not count as 1.
  const std::string head = "updated=1795000000\nmode=auto\nactive=rover\n";
  const std::string padding =
    "#" + std::string(net::kMaxStateFileBytes - head.size() - 2 - 9, 'x') + "\n";
  const std::string text = head + padding + "clients=12\nlast_result=ok\n";
  ASSERT_EQ(head.size() + padding.size() + 9, net::kMaxStateFileBytes);
  const auto cut = net::load_network_state(write_file(dir, "cut", text), kNow, 15.0);
  ASSERT_TRUE(cut.has_value());
  EXPECT_EQ(cut->clients, 0);
  EXPECT_EQ(cut->last_result, "");

  // Keys that only come after the limit are never seen.
  const auto late = net::load_network_state(
    write_file(dir, "late", std::string(8000, '#') + "\n" + kStateFile), kNow, 15.0);
  EXPECT_FALSE(late.has_value());
}

// --- Writing a file ------------------------------------------------------------------------

TEST(WriteFileAtomically, WritesTheTextReadableByAll)
{
  const std::string path = test_dir("write_plain") + "/vehicle.state";
  const std::string text = net::format_vehicle_state(kNow, false, true);
  EXPECT_EQ(net::write_file_atomically(path, text), "");
  EXPECT_EQ(read_file(path), text);
  struct stat info {};
  ASSERT_EQ(::stat(path.c_str(), &info), 0);
  EXPECT_EQ(info.st_mode & 0777, 0644u);
}

TEST(WriteFileAtomically, ReplacesTheFileAndLeavesNoTemporaryFile)
{
  const std::string dir = test_dir("write_replace");
  const std::string path = dir + "/network.request";
  for (int i = 0; i < 20; ++i) {
    const std::string text = net::format_request("id-" + std::to_string(i), "rover", kNow + i);
    ASSERT_EQ(net::write_file_atomically(path, text), "");
    EXPECT_EQ(read_file(path), text);
  }
  EXPECT_EQ(names_in(dir), std::vector<std::string>{"network.request"});
}

TEST(WriteFileAtomically, CreatesTheDirectory)
{
  const std::string path = test_dir("write_mkdir") + "/rover_units/deeper/network.request";
  EXPECT_EQ(net::write_file_atomically(path, "id=a\n"), "");
  EXPECT_EQ(read_file(path), "id=a\n");
}

TEST(WriteFileAtomically, ReplacesALinkInsteadOfWritingThroughIt)
{
  const std::string dir = test_dir("write_link");
  const std::string other = write_file(dir, "other", "keep me\n");
  const std::string path = dir + "/vehicle.state";
  std::filesystem::create_symlink(other, path);
  EXPECT_EQ(net::write_file_atomically(path, "updated=1\n"), "");
  EXPECT_EQ(read_file(other), "keep me\n");
  EXPECT_FALSE(std::filesystem::is_symlink(path));
  EXPECT_EQ(read_file(path), "updated=1\n");
}

TEST(WriteFileAtomically, SaysWhyItCouldNotWrite)
{
  const std::string dir = test_dir("write_errors");
  EXPECT_NE(net::write_file_atomically("", "x"), "");
  EXPECT_NE(net::write_file_atomically(dir + "/", "x"), "");

  // The directory cannot be created: a file is in its place.
  const std::string blocker = write_file(dir, "blocker", "");
  const std::string under_file = net::write_file_atomically(blocker + "/network.request", "x");
  EXPECT_NE(under_file.find(blocker), std::string::npos) << under_file;

  // The name is taken by a directory: the rename fails, nothing is left behind.
  std::filesystem::create_directories(dir + "/taken/network.request");
  const std::string taken = net::write_file_atomically(dir + "/taken/network.request", "x");
  EXPECT_NE(taken.find("network.request"), std::string::npos) << taken;
  EXPECT_EQ(names_in(dir + "/taken"), std::vector<std::string>{"network.request"});
}

TEST(WriteFileAtomically, SaysWhenTheDirectoryIsNotWritable)
{
  if (::geteuid() == 0) {
    GTEST_SKIP() << "root may write anywhere";
  }
  const std::string dir = test_dir("write_readonly");
  ASSERT_EQ(::chmod(dir.c_str(), 0555), 0);
  const std::string error = net::write_file_atomically(dir + "/network.request", "x");
  ::chmod(dir.c_str(), 0755);
  EXPECT_NE(error.find("Permission denied"), std::string::npos) << error;
  EXPECT_TRUE(names_in(dir).empty());
}
