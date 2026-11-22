#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "rover_monitor/readiness.hpp"

using rover_monitor::readiness::effective_supervisor_state;
using rover_monitor::readiness::load_supervisor_state;
using rover_monitor::readiness::parse_drive_mode_status;
using rover_monitor::readiness::parse_supervisor_state;
using rover_monitor::readiness::SupervisorState;

#ifndef TEST_TMP_DIR
#define TEST_TMP_DIR "test_tmp"
#endif

namespace
{

constexpr int64_t kNow = 1795000000;  // an epoch second in November 2026

// The example of design D4.
const char kStateFile[] =
  "updated=1795000000\n"
  "mode=active\n"
  "state=acting\n"
  "acting_on=depth_camera\n"
  "action=restarting the depth camera (try 1 of 2)\n"
  "gave_up=tracking_camera\n"
  "waiting=slam,navigation\n";

std::string write_file(const std::string & name, const std::string & content)
{
  std::filesystem::create_directories(TEST_TMP_DIR);
  const std::string path = std::string(TEST_TMP_DIR) + "/" + name;
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file << content;
  return path;
}

}  // namespace

// --- Drive-mode status (design D1) --------------------------------------------

TEST(DriveModeStatus, ParsesTheExampleOfTheDesign)
{
  const auto status =
    parse_drive_mode_status("mode=RoverManual;nav_state=23;state=selecting;detail=attempt 2");
  ASSERT_TRUE(status.has_value());
  EXPECT_TRUE(status->valid);
  EXPECT_EQ(status->mode, "RoverManual");
  EXPECT_EQ(status->nav_state, 23);
  EXPECT_EQ(status->state, "selecting");
  EXPECT_EQ(status->detail, "attempt 2");
}

TEST(DriveModeStatus, AcceptsEveryStateOfTheDesign)
{
  for (const char * state :
    {"off", "waiting", "selecting", "active", "rc", "operator", "armed", "failed"})
  {
    const auto status = parse_drive_mode_status(
      std::string("mode=RoverManual;nav_state=23;state=") + state + ";detail=");
    ASSERT_TRUE(status.has_value()) << state;
    EXPECT_EQ(status->state, state);
    EXPECT_EQ(status->detail, "");
  }
}

TEST(DriveModeStatus, DetailRunsToTheEndOfTheString)
{
  const auto status = parse_drive_mode_status(
    "mode=RoverManual;nav_state=23;state=failed;detail=PX4 said no; state=active; a=b");
  ASSERT_TRUE(status.has_value());
  // Whatever follows "detail=" is detail, not another key.
  EXPECT_EQ(status->state, "failed");
  EXPECT_EQ(status->detail, "PX4 said no; state=active; a=b");
}

TEST(DriveModeStatus, DetailIsOptional)
{
  const auto status = parse_drive_mode_status("mode=RoverManual;nav_state=23;state=active");
  ASSERT_TRUE(status.has_value());
  EXPECT_EQ(status->state, "active");
  EXPECT_EQ(status->detail, "");
}

TEST(DriveModeStatus, ModeNameMayHoldSpaces)
{
  const auto status =
    parse_drive_mode_status("mode=Rover Speed Steering;nav_state=24;state=off;detail=");
  ASSERT_TRUE(status.has_value());
  EXPECT_EQ(status->mode, "Rover Speed Steering");
  EXPECT_EQ(status->nav_state, 24);
}

TEST(DriveModeStatus, KeyOrderAndUnknownKeysDoNotMatter)
{
  const auto status =
    parse_drive_mode_status("state=rc; future_key=1 ;nav_state=23;mode=RoverManual;detail=x");
  ASSERT_TRUE(status.has_value());
  EXPECT_EQ(status->state, "rc");
  EXPECT_EQ(status->mode, "RoverManual");
  EXPECT_EQ(status->nav_state, 23);
}

TEST(DriveModeStatus, MissingOrBrokenNavStateIsUnknown)
{
  for (const char * text : {
      "mode=RoverManual;state=waiting;detail=",
      "mode=RoverManual;nav_state=;state=waiting;detail=",
      "mode=RoverManual;nav_state=abc;state=waiting;detail=",
      "mode=RoverManual;nav_state=23x;state=waiting;detail=",
      "mode=RoverManual;nav_state=-1;state=waiting;detail=",
      "mode=RoverManual;nav_state=256;state=waiting;detail=",
      "mode=RoverManual;nav_state=99999999999999999999;state=waiting;detail="})
  {
    const auto status = parse_drive_mode_status(text);
    ASSERT_TRUE(status.has_value()) << text;
    EXPECT_EQ(status->nav_state, -1) << text;
    EXPECT_EQ(status->state, "waiting") << text;
  }
}

TEST(DriveModeStatus, RejectsTextWithoutAKnownState)
{
  for (const char * text : {
      "",
      "garbage",
      ";;;",
      "=",
      "mode=RoverManual;nav_state=23",
      "mode=RoverManual;nav_state=23;state=",
      "mode=RoverManual;nav_state=23;state=ready",
      "mode=RoverManual;nav_state=23;state=ACTIVE",
      "mode=RoverManual;nav_state=23;state=active extra",
      "mode=RoverManual;nav_state=23;detail=state=active",
      "detail=state=active",
      "RoverManual:23"})
  {
    EXPECT_FALSE(parse_drive_mode_status(text).has_value()) << "'" << text << "'";
  }
}

TEST(DriveModeStatus, RejectsOversizedText)
{
  const std::string text =
    "mode=RoverManual;nav_state=23;state=active;detail=" + std::string(5000, 'x');
  EXPECT_FALSE(parse_drive_mode_status(text).has_value());
}

TEST(DriveModeStatus, CleansAndBoundsFreeText)
{
  const auto status = parse_drive_mode_status(
    "mode=RoverManual;nav_state=23;state=failed;detail= line one\nline\ttwo " +
    std::string(400, 'y'));
  ASSERT_TRUE(status.has_value());
  EXPECT_EQ(status->detail.size(), 200u);
  EXPECT_EQ(status->detail.substr(0, 18), "line one line two ");
  EXPECT_EQ(status->detail.find('\n'), std::string::npos);
}

// --- Supervisor state file (design D4) ------------------------------------------

TEST(SupervisorStateFile, ParsesTheExampleOfTheDesign)
{
  const auto state = parse_supervisor_state(kStateFile);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->updated, 1795000000);
  EXPECT_EQ(state->mode, "active");
  EXPECT_EQ(state->state, "acting");
  EXPECT_EQ(state->acting_on, "depth_camera");
  EXPECT_EQ(state->action, "restarting the depth camera (try 1 of 2)");
  EXPECT_EQ(state->gave_up, std::vector<std::string>{"tracking_camera"});
  EXPECT_EQ(state->waiting, (std::vector<std::string>{"slam", "navigation"}));
}

TEST(SupervisorStateFile, MinimalFile)
{
  const auto state = parse_supervisor_state("updated=1795000000\nstate=watching\n");
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->state, "watching");
  EXPECT_TRUE(state->mode.empty());
  EXPECT_TRUE(state->acting_on.empty());
  EXPECT_TRUE(state->gave_up.empty());
  EXPECT_TRUE(state->waiting.empty());
}

TEST(SupervisorStateFile, AcceptsEveryStateOfTheDesign)
{
  for (const char * name : {"watching", "acting", "gave_up", "paused", "dry-run"}) {
    const auto state =
      parse_supervisor_state(std::string("updated=1795000000\nstate=") + name + "\n");
    ASSERT_TRUE(state.has_value()) << name;
    EXPECT_EQ(state->state, name);
  }
}

TEST(SupervisorStateFile, ToleratesSpacingCommentsEmptyValuesAndUnknownKeys)
{
  const auto state = parse_supervisor_state(
    "# written by the supervisor\r\n"
    "\r\n"
    "  updated = 1795000000 \r\n"
    "state=gave_up\r\n"
    "acting_on=\r\n"
    "gave_up= depth_camera , ,slam,depth_camera\r\n"
    "waiting=\r\n"
    "future_key=whatever=else\r\n"
    "a line without the sign\r\n"
    "action=\r\n");
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->updated, 1795000000);
  EXPECT_EQ(state->state, "gave_up");
  EXPECT_TRUE(state->acting_on.empty());
  // Trimmed, empty entries dropped, each part once.
  EXPECT_EQ(state->gave_up, (std::vector<std::string>{"depth_camera", "slam"}));
  EXPECT_TRUE(state->waiting.empty());
}

TEST(SupervisorStateFile, NoTrailingNewline)
{
  const auto state = parse_supervisor_state("updated=1795000000\nstate=paused");
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->state, "paused");
}

TEST(SupervisorStateFile, RejectsFilesWithoutAUsableTimeOrState)
{
  for (const char * text : {
      "",
      "\n\n",
      "state=watching\n",                           // no time: freshness unknown
      "updated=1795000000\n",                       // no state
      "updated=\nstate=watching\n",
      "updated=yesterday\nstate=watching\n",
      "updated=1795000000.5\nstate=watching\n",
      "updated=0\nstate=watching\n",
      "updated=-5\nstate=watching\n",
      "updated=99999999999999999999999\nstate=watching\n",
      "updated=1795000000\nstate=\n",
      "updated=1795000000\nstate=sleeping\n",
      "updated=1795000000\nstate=Watching\n",
      "updated=1795000000 state=watching\n",        // one line: state is not a key
      "binary\x01\x02garbage"})
  {
    EXPECT_FALSE(parse_supervisor_state(text).has_value()) << "'" << text << "'";
  }
}

TEST(SupervisorStateFile, PartIdsThatCouldNotBeAnItemCodeAreDropped)
{
  const auto state = parse_supervisor_state(
    "updated=1795000000\n"
    "state=acting\n"
    "acting_on=Depth Camera; rm -rf\n"
    "gave_up=slam,BAD ID,navigation,way_too_long_part_id_that_is_not_a_part_id_at_all\n");
  ASSERT_TRUE(state.has_value());
  EXPECT_TRUE(state->acting_on.empty());
  EXPECT_EQ(state->gave_up, (std::vector<std::string>{"slam", "navigation"}));
}

TEST(SupervisorStateFile, ActionTextIsCleanedAndBounded)
{
  const auto state = parse_supervisor_state(
    "updated=1795000000\nstate=acting\naction=restarting\tthe camera " +
    std::string(300, 'z') + "\n");
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->action.size(), 160u);
  EXPECT_EQ(state->action.substr(0, 22), "restarting the camera ");
}

// --- Fresh, stale, off ---------------------------------------------------------------

TEST(EffectiveSupervisorState, NothingParsedIsOff)
{
  const SupervisorState state = effective_supervisor_state(std::nullopt, kNow, 15.0);
  EXPECT_EQ(state.state, "off");
  EXPECT_TRUE(state.acting_on.empty());
  EXPECT_TRUE(state.gave_up.empty());
}

TEST(EffectiveSupervisorState, FreshFilePassesThrough)
{
  const auto parsed = parse_supervisor_state(kStateFile);
  for (const int64_t age : {0, 2, 15}) {
    const SupervisorState state = effective_supervisor_state(parsed, kNow + age, 15.0);
    EXPECT_EQ(state.state, "acting") << age;
    EXPECT_EQ(state.acting_on, "depth_camera") << age;
    EXPECT_EQ(state.gave_up, std::vector<std::string>{"tracking_camera"}) << age;
  }
}

TEST(EffectiveSupervisorState, FileOlderThanTheLimitIsOff)
{
  const auto parsed = parse_supervisor_state(kStateFile);
  for (const int64_t age : {16, 60, 86400}) {
    const SupervisorState state = effective_supervisor_state(parsed, kNow + age, 15.0);
    EXPECT_EQ(state.state, "off") << age;
    // Nothing of a dead supervisor's last words may reach the verdict.
    EXPECT_TRUE(state.acting_on.empty()) << age;
    EXPECT_TRUE(state.gave_up.empty()) << age;
    EXPECT_TRUE(state.waiting.empty()) << age;
  }
}

TEST(EffectiveSupervisorState, FileFromTheFutureIsOff)
{
  // The clock was set back after the file was written: a little is tolerated
  // (the next write fixes it), an hour means the file cannot be judged.
  const auto parsed = parse_supervisor_state(kStateFile);
  EXPECT_EQ(effective_supervisor_state(parsed, kNow - 5, 15.0).state, "acting");
  EXPECT_EQ(effective_supervisor_state(parsed, kNow - 3600, 15.0).state, "off");
}

TEST(EffectiveSupervisorState, SupervisorSwitchedOffIsOff)
{
  const auto parsed =
    parse_supervisor_state("updated=1795000000\nmode=off\nstate=watching\n");
  ASSERT_TRUE(parsed.has_value());
  EXPECT_EQ(effective_supervisor_state(parsed, kNow, 15.0).state, "off");
}

TEST(EffectiveSupervisorState, PausedAndDryRunKeepTheirName)
{
  // Both are shown to the operator's page as they are; the verdict treats
  // neither as a supervisor that repairs (test_readiness.cpp).
  auto parsed = parse_supervisor_state("updated=1795000000\nmode=active\nstate=paused\n");
  EXPECT_EQ(effective_supervisor_state(parsed, kNow, 15.0).state, "paused");
  parsed = parse_supervisor_state("updated=1795000000\nmode=dry-run\nstate=dry-run\n");
  EXPECT_EQ(effective_supervisor_state(parsed, kNow, 15.0).state, "dry-run");
}

// --- The file itself -----------------------------------------------------------------

TEST(LoadSupervisorState, MissingFileIsOff)
{
  EXPECT_EQ(
    load_supervisor_state(std::string(TEST_TMP_DIR) + "/does_not_exist.state", kNow, 15.0).state,
    "off");
  EXPECT_EQ(load_supervisor_state("", kNow, 15.0).state, "off");
  EXPECT_EQ(load_supervisor_state("/proc/does/not/exist", kNow, 15.0).state, "off");
}

TEST(LoadSupervisorState, DirectoryInsteadOfFileIsOff)
{
  std::filesystem::create_directories(TEST_TMP_DIR);
  EXPECT_EQ(load_supervisor_state(TEST_TMP_DIR, kNow, 15.0).state, "off");
}

TEST(LoadSupervisorState, ReadsAFreshFile)
{
  const std::string path = write_file("fresh.state", kStateFile);
  const SupervisorState state = load_supervisor_state(path, kNow + 3, 15.0);
  EXPECT_EQ(state.state, "acting");
  EXPECT_EQ(state.acting_on, "depth_camera");
  EXPECT_EQ(state.waiting, (std::vector<std::string>{"slam", "navigation"}));
}

TEST(LoadSupervisorState, StaleFileIsOff)
{
  const std::string path = write_file("stale.state", kStateFile);
  EXPECT_EQ(load_supervisor_state(path, kNow + 16, 15.0).state, "off");
}

TEST(LoadSupervisorState, EmptyAndMalformedFilesAreOff)
{
  EXPECT_EQ(load_supervisor_state(write_file("empty.state", ""), kNow, 15.0).state, "off");
  EXPECT_EQ(
    load_supervisor_state(write_file("garbage.state", "not a state file\n"), kNow, 15.0).state,
    "off");
  EXPECT_EQ(
    load_supervisor_state(
      write_file("binary.state", std::string(8192, '\0')), kNow, 15.0).state,
    "off");
}

TEST(LoadSupervisorState, OversizedFileIsReadOnlyAtItsStart)
{
  // The keys that matter come first; a file that grew by mistake must neither
  // be read whole nor break the reader.
  const std::string path = write_file(
    "big.state",
    "updated=1795000000\nstate=watching\n" + std::string(100000, '#') + "\nstate=acting\n");
  EXPECT_EQ(load_supervisor_state(path, kNow, 15.0).state, "watching");
}
