// The collision monitor adapter's two mappings (monitor_steering.hpp), no ROS graph.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "ackermann_nav2_bringup/monitor_steering.hpp"

#ifdef HAVE_ROVER_MANUAL_MAPPING
#include "px4_bringup/rover_manual_mapping.hpp"
#endif

using ackermann_nav2_bringup::SteeringGeometry;
using ackermann_nav2_bringup::steeringToDrive;
using ackermann_nav2_bringup::wheelAngle;
using ackermann_nav2_bringup::yawRateOf;

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

SteeringGeometry rover()
{
  SteeringGeometry g;
  g.wheel_base_m = 0.174;
  g.steering_per_command = 0.36;
  g.max_steering_command = 1.0;
  g.mirror_when_reversing = true;
  return g;
}

}  // namespace

TEST(MonitorSteering, ForwardIsTheBicycleModel)
{
  const auto g = rover();
  // Measured on the 2.2 m arc at 1.48 m/s: commands 0.36-0.44.
  for (double u : {-0.44, -0.2, 0.0, 0.2, 0.36, 0.44}) {
    const double expected = 1.48 * std::tan(0.36 * u) / 0.174;
    EXPECT_DOUBLE_EQ(yawRateOf(1.48, u, g), expected) << u;
  }
  // A positive command turns to the left (CCW, positive yaw rate).
  EXPECT_GT(yawRateOf(1.0, 0.3, g), 0.0);
  EXPECT_LT(yawRateOf(1.0, -0.3, g), 0.0);
  // The radius follows the steering, not the speed: the same command at 0.30 and 1.48 m/s
  // gives the same curvature (the monitor projected r 4 m at 1.48 m/s for a 2.2 m arc).
  const double k_slow = yawRateOf(0.30, 0.4, g) / 0.30;
  const double k_fast = yawRateOf(1.48, 0.4, g) / 1.48;
  EXPECT_NEAR(k_slow, k_fast, 1e-12);
  EXPECT_NEAR(1.0 / k_fast, 0.174 / std::tan(0.36 * 0.4), 1e-12);
}

TEST(MonitorSteering, ReversingWithTheMirrorTurnsTheSameWay)
{
  const auto g = rover();
  // The drive mirrors the wheels while reversing, so a positive command still turns CCW:
  // w = |v| * tan(k u) / L.
  for (double u : {-0.5, -0.1, 0.1, 0.5}) {
    EXPECT_DOUBLE_EQ(wheelAngle(-0.3, u, g), -0.36 * u) << u;
    EXPECT_DOUBLE_EQ(yawRateOf(-0.3, u, g), 0.3 * std::tan(0.36 * u) / 0.174) << u;
    EXPECT_DOUBLE_EQ(yawRateOf(-0.3, u, g), yawRateOf(0.3, u, g)) << u;
  }
}

TEST(MonitorSteering, ReversingWithoutTheMirrorKeepsTheWheelAngle)
{
  auto g = rover();
  g.mirror_when_reversing = false;
  EXPECT_DOUBLE_EQ(wheelAngle(-0.3, 0.5, g), 0.18);
  EXPECT_DOUBLE_EQ(yawRateOf(-0.3, 0.5, g), -0.3 * std::tan(0.18) / 0.174);
}

TEST(MonitorSteering, ZeroSpeedIsZeroYawRate)
{
  const auto g = rover();
  EXPECT_EQ(yawRateOf(0.0, 0.8, g), 0.0);
  EXPECT_EQ(yawRateOf(-0.0, -0.8, g), 0.0);
  EXPECT_EQ(yawRateOf(kNaN, 0.8, g), 0.0);
  EXPECT_EQ(yawRateOf(kInf, 0.8, g), 0.0);
  // Straight wheels for a non-finite command, as the drive does.
  EXPECT_EQ(yawRateOf(1.0, kNaN, g), 0.0);
  EXPECT_EQ(yawRateOf(1.0, kInf, g), 0.0);
}

TEST(MonitorSteering, SaturatesAtTheDrivesFullLock)
{
  auto g = rover();
  const double full = 1.0 * std::tan(0.36) / 0.174;
  EXPECT_DOUBLE_EQ(yawRateOf(1.0, 1.0, g), full);
  EXPECT_DOUBLE_EQ(yawRateOf(1.0, 3.0, g), full);
  EXPECT_DOUBLE_EQ(yawRateOf(1.0, -3.0, g), -full);
  EXPECT_DOUBLE_EQ(yawRateOf(-1.0, 3.0, g), full);
  g.max_steering_command = 0.5;
  EXPECT_DOUBLE_EQ(yawRateOf(1.0, 0.9, g), std::tan(0.18) / 0.174);
  // No steering scale or no wheel base: nothing to turn with.
  g.max_steering_command = 0.0;
  EXPECT_EQ(yawRateOf(1.0, 0.5, g), 0.0);
  g = rover();
  g.wheel_base_m = 0.0;
  EXPECT_EQ(yawRateOf(1.0, 0.5, g), 0.0);
}

TEST(MonitorSteering, TheDriveGetsTheNewestSteeringUnchanged)
{
  for (double u : {-0.44, -1e-9, 0.0, 0.2183, 0.44, 2.5}) {
    EXPECT_EQ(steeringToDrive(true, u, 0.0, 0.5), u);
    EXPECT_EQ(steeringToDrive(true, u, 0.5, 0.5), u);   // at the timeout still valid
  }
}

TEST(MonitorSteering, StaleOrMissingSteeringIsStraight)
{
  EXPECT_EQ(steeringToDrive(true, 0.4, 0.5001, 0.5), 0.0);
  EXPECT_EQ(steeringToDrive(true, 0.4, 10.0, 0.5), 0.0);
  EXPECT_EQ(steeringToDrive(false, 0.4, 0.0, 0.5), 0.0);
  EXPECT_EQ(steeringToDrive(true, kNaN, 0.0, 0.5), 0.0);
  EXPECT_EQ(steeringToDrive(true, 0.4, kNaN, 0.5), 0.0);
}

TEST(MonitorSteering, AScaledSpeedKeepsTheSteeringExactly)
{
  // The measured fault: the monitor scaled 1.48 m/s to 0.62-0.74 and the command 0.36-0.44 to
  // 0.15-0.22. Through the adapter the drive's steering does not depend on what the monitor
  // sends back (any ratio, a stop included): it is the input's command, bit for bit.
  for (double u : {0.36, 0.40, 0.44, 0.2183}) {
    for (double age : {0.0, 0.05, 0.3}) {
      EXPECT_EQ(steeringToDrive(true, u, age, 0.5), u);
    }
  }
  // The node test (test_monitor_steering_adapter) runs it through a stand-in monitor.
}

#ifdef HAVE_ROVER_MANUAL_MAPPING
// The yaw rate given to the monitor is the one of the wheel angle px4_bringup's RoverManual
// mapping really sets: PX4 steering s (+1 = full right) is a wheel angle of -s * full lock angle,
// and the full lock angle is steering_per_command * max_steering_rate.
TEST(MonitorSteering, MatchesTheDrivesMapping)
{
  const auto g = rover();
  for (bool bidirectional : {true, false}) {
    px4_bringup::RoverManualMapping m;
    m.max_speed = 2.0f;
    m.max_steering_rate = static_cast<float>(g.max_steering_command);
    m.bidirectional_esc = bidirectional;
    auto geometry = g;
    geometry.mirror_when_reversing = bidirectional;
    for (double v : {-0.6, -0.3, 0.3, 1.0, 2.0}) {
      if (!bidirectional && v < 0.0) {
        continue;   // the forward-only drive stops for v < 0
      }
      for (double u : {-2.0, -1.0, -0.44, -0.1, 0.0, 0.1, 0.36, 1.0, 2.0}) {
        const auto out = px4_bringup::map_cmd_vel(v, u, m);
        const double delta = -static_cast<double>(out.steering) *
          g.steering_per_command * g.max_steering_command;
        EXPECT_NEAR(wheelAngle(v, u, geometry), delta, 1e-6) << v << " " << u;
        EXPECT_NEAR(yawRateOf(v, u, geometry), v * std::tan(delta) / g.wheel_base_m, 1e-5)
          << v << " " << u;
      }
    }
  }
}
#endif
