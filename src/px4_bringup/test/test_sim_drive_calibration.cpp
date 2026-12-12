// RoverManual's cmd_vel -> throttle mapping with the parameter files the launch file loads:
// px4_bridge.yaml alone (the rover) and px4_bridge.yaml + sim_drive_calibration.yaml (the
// simulator with start_px4_sitl.sh --fast-wheels, 3.85 m/s at full throttle). The mode is open
// loop, so the speed the drive makes is throttle x the full-throttle speed.
#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/parameter_map.hpp>

#include "px4_bringup/rover_manual_mapping.hpp"

using px4_bringup::RoverManualMapping;
using px4_bringup::map_cmd_vel;

namespace
{
const std::string kConfig = PX4_BRINGUP_CONFIG_DIR;

// The mapping rover_manual_mode builds from its parameters: the code's defaults, then the files
// in order (a later file wins), with bidirectional_esc from the launch argument reversible_drive,
// true on the rover (boot units) and in the simulator session.
RoverManualMapping fromFiles(const std::vector<std::string> & files)
{
  RoverManualMapping m;
  m.bidirectional_esc = true;
  for (const auto & file : files) {
    const auto map = rclcpp::parameter_map_from_yaml_file(kConfig + "/" + file);
    const auto it = map.find("/rover_manual_mode");
    if (it == map.end()) {
      continue;
    }
    for (const auto & p : it->second) {
      const auto & n = p.get_name();
      if (n == "max_speed") {
        m.max_speed = static_cast<float>(p.as_double());
      } else if (n == "reversible_esc.min_throttle") {
        m.min_throttle = static_cast<float>(p.as_double());
      } else if (n == "reversible_esc.max_throttle_forward") {
        m.max_throttle_forward = static_cast<float>(p.as_double());
      } else if (n == "reversible_esc.max_throttle_reverse") {
        m.max_throttle_reverse = static_cast<float>(p.as_double());
      } else if (n == "reversible_esc.speed_deadband") {
        m.speed_deadband = static_cast<float>(p.as_double());
      }
    }
  }
  return m;
}

RoverManualMapping rover() {return fromFiles({"px4_bridge.yaml"});}
RoverManualMapping sim() {return fromFiles({"px4_bridge.yaml", "sim_drive_calibration.yaml"});}

// Speed the simulated drive settles at for a command: throttle x 3.85 m/s (100 rad/s x 0.0385 m).
double simDriven(double cmd) {return map_cmd_vel(cmd, 0.0, sim()).throttle * 3.85;}
}  // namespace

TEST(SimDriveCalibration, RoverKeepsItsValues)
{
  const RoverManualMapping m = rover();
  EXPECT_FLOAT_EQ(m.max_speed, 2.0f);
  EXPECT_FLOAT_EQ(m.min_throttle, 0.25f);
  EXPECT_FLOAT_EQ(m.max_throttle_forward, 0.4f);
  EXPECT_FLOAT_EQ(m.max_throttle_reverse, 0.3f);
  EXPECT_FLOAT_EQ(m.speed_deadband, 0.05f);
}

TEST(SimDriveCalibration, SimulatorValues)
{
  const RoverManualMapping m = sim();
  EXPECT_FLOAT_EQ(m.max_speed, 3.85f);
  EXPECT_FLOAT_EQ(m.min_throttle, 0.0779f);
  EXPECT_FLOAT_EQ(m.max_throttle_forward, 1.0f);
  EXPECT_FLOAT_EQ(m.max_throttle_reverse, 0.0779f);
  EXPECT_FLOAT_EQ(m.speed_deadband, 0.05f);
}

TEST(SimDriveCalibration, DrivesTheCommandedSpeedFrom030To385)
{
  for (double v = 0.30; v <= 3.85 + 1e-9; v += 0.01) {
    EXPECT_NEAR(simDriven(v), v, 0.002) << v;
  }
  EXPECT_NEAR(simDriven(2.0), 2.0, 0.002);
}

TEST(SimDriveCalibration, SlowCommandsDriveTheLowestSpeed)
{
  // Between the dead band and 0.30 m/s the drive makes 0.30 m/s, as the stack's lowest speed.
  for (double v : {0.05, 0.10, 0.20, 0.29}) {
    EXPECT_NEAR(simDriven(v), 0.30, 0.002) << v;
  }
  EXPECT_FLOAT_EQ(map_cmd_vel(0.049, 0.0, sim()).throttle, 0.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(0.0, 0.0, sim()).throttle, 0.0f);
}

TEST(SimDriveCalibration, FullThrottleAboveTheTopSpeed)
{
  EXPECT_FLOAT_EQ(map_cmd_vel(3.85, 0.0, sim()).throttle, 1.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(4.5, 0.0, sim()).throttle, 1.0f);
}

TEST(SimDriveCalibration, ReverseStaysAtTheStacksReverseLimit)
{
  // Nav2 reverses at up to 0.3 m/s; the reverse cap holds the drive there whatever comes.
  for (double v : {-0.06, -0.15, -0.30, -1.0, -3.0}) {
    EXPECT_NEAR(simDriven(v), -0.30, 0.002) << v;
  }
}
