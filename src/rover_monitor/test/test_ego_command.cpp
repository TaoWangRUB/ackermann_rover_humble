// The ego view's command as the drive executes it (ego_command.hpp), no ROS graph.
//
// Reference values: ackermann_nav2_bringup/include/ackermann_nav2_bringup/monitor_steering.hpp
// (wheelAngle, yawRateOf) with wheel_base_m 0.174, steering_per_command 0.36,
// max_steering_command 1.0, mirror_when_reversing true: printed with %.17g by a program that
// included monitor_steering.hpp (2026-12-10) and copied here (the two packages are not linked
// for this).

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "rover_monitor/ego_command.hpp"

using rover_monitor::ego::CommandSteering;
using rover_monitor::ego::commandWheelAngle;
using rover_monitor::ego::commandYawRate;

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kWheelBase = 0.174;

CommandSteering rover()
{
  CommandSteering s;
  s.angular_is_steering = true;
  s.steering_per_command = 0.36;
  s.max_steering_command = 1.0;
  s.mirror_when_reversing = true;
  return s;
}

struct Row
{
  double v;
  double u;
  double wheel_angle;  // monitor_steering.hpp wheelAngle(v, u, g)
  double yaw_rate;     // monitor_steering.hpp yawRateOf(v, u, g)
};

// monitor_steering.hpp, rover geometry above.
const Row kTable[] = {
  // forward
  {0.30, 0.22, 0.079199999999999993, 0.13683795559911915},
  {1.48, 0.22, 0.079199999999999993, 0.67506724762232118},
  {2.00, 0.22, 0.079199999999999993, 0.9122530373274611},
  {1.48, -0.44, -0.15839999999999999, -1.3586928529077256},
  {0.50, 1.00, 0.35999999999999999, 1.0816173897759396},
  // clamped at the full-lock command
  {0.50, 3.00, 0.35999999999999999, 1.0816173897759396},
  {0.50, -3.00, -0.35999999999999999, -1.0816173897759396},
  // reversing, mirrored: the same turn direction as forward
  {-0.30, 0.22, -0.079199999999999993, 0.13683795559911915},
  {-0.30, -0.50, 0.17999999999999999, -0.31374056731068706},
  {-0.50, 3.00, -0.35999999999999999, 1.0816173897759396},
  // standing
  {0.00, 0.80, 0.28799999999999998, 0.0},
};

}  // namespace

TEST(EgoCommand, MatchesTheSteeringAdaptersTable)
{
  const auto s = rover();
  for (const auto & row : kTable) {
    EXPECT_NEAR(commandWheelAngle(row.v, row.u, s), row.wheel_angle, 1e-12)
      << "v " << row.v << " u " << row.u;
    EXPECT_NEAR(commandYawRate(row.v, row.u, kWheelBase, s), row.yaw_rate, 1e-12)
      << "v " << row.v << " u " << row.u;
  }
}

TEST(EgoCommand, ForwardIsTheBicycleModel)
{
  const auto s = rover();
  for (double u : {-0.44, -0.2, 0.0, 0.2, 0.22, 0.44}) {
    EXPECT_DOUBLE_EQ(commandYawRate(1.48, u, kWheelBase, s),
      1.48 * std::tan(0.36 * u) / kWheelBase) << u;
  }
  // A positive command turns left (CCW).
  EXPECT_GT(commandYawRate(1.0, 0.3, kWheelBase, s), 0.0);
  EXPECT_LT(commandYawRate(1.0, -0.3, kWheelBase, s), 0.0);
}

TEST(EgoCommand, TheRadiusFollowsTheSteeringNotTheSpeed)
{
  // The user's 2.2 m curve: u about 0.22. The page draws the radius v / wz.
  const auto s = rover();
  const double radius = kWheelBase / std::tan(0.36 * 0.22);
  EXPECT_NEAR(radius, 2.19, 0.01);
  for (double v : {0.05, 0.30, 0.48, 1.48, 2.0}) {
    EXPECT_NEAR(v / commandYawRate(v, 0.22, kWheelBase, s), radius, 1e-9) << v;
  }
  // The page's wheel angle atan(wheelbase * wz / v) is the drive's, at every speed.
  for (double v : {0.03, 0.30, 2.0, -0.30}) {
    const double wz = commandYawRate(v, 0.22, kWheelBase, s);
    EXPECT_NEAR(std::atan(kWheelBase * wz / v), commandWheelAngle(v, 0.22, s), 1e-12) << v;
  }
}

TEST(EgoCommand, ReversingWithTheMirrorTurnsTheSameWay)
{
  const auto s = rover();
  for (double u : {-0.5, -0.1, 0.1, 0.5}) {
    EXPECT_DOUBLE_EQ(commandWheelAngle(-0.3, u, s), -0.36 * u) << u;
    EXPECT_DOUBLE_EQ(commandYawRate(-0.3, u, kWheelBase, s),
      commandYawRate(0.3, u, kWheelBase, s)) << u;
  }
}

TEST(EgoCommand, ReversingWithoutTheMirrorKeepsTheWheelAngle)
{
  auto s = rover();
  s.mirror_when_reversing = false;
  // monitor_steering.hpp: wheelAngle(-0.3, 0.5) = 0.18, yawRateOf = -0.3 tan(0.18) / 0.174.
  EXPECT_DOUBLE_EQ(commandWheelAngle(-0.3, 0.5, s), 0.18);
  EXPECT_DOUBLE_EQ(commandYawRate(-0.3, 0.5, kWheelBase, s),
    -0.3 * std::tan(0.18) / kWheelBase);
}

TEST(EgoCommand, ClampsAtTheDrivesFullLock)
{
  auto s = rover();
  const double full = std::tan(0.36) / kWheelBase;
  EXPECT_DOUBLE_EQ(commandYawRate(1.0, 1.0, kWheelBase, s), full);
  EXPECT_DOUBLE_EQ(commandYawRate(1.0, 3.0, kWheelBase, s), full);
  EXPECT_DOUBLE_EQ(commandYawRate(1.0, -3.0, kWheelBase, s), -full);
  s.max_steering_command = 0.5;
  EXPECT_DOUBLE_EQ(commandYawRate(1.0, 0.9, kWheelBase, s), std::tan(0.18) / kWheelBase);
  // No steering scale: the drive keeps the wheels straight.
  s.max_steering_command = 0.0;
  EXPECT_EQ(commandYawRate(1.0, 0.5, kWheelBase, s), 0.0);
}

TEST(EgoCommand, StandingOrUnknownIsNoTurn)
{
  const auto s = rover();
  EXPECT_EQ(commandYawRate(0.0, 0.8, kWheelBase, s), 0.0);
  EXPECT_EQ(commandYawRate(-0.0, -0.8, kWheelBase, s), 0.0);
  EXPECT_EQ(commandYawRate(kNaN, 0.8, kWheelBase, s), 0.0);
  EXPECT_EQ(commandYawRate(kInf, 0.8, kWheelBase, s), 0.0);
  EXPECT_EQ(commandYawRate(1.0, kNaN, kWheelBase, s), 0.0);
  EXPECT_EQ(commandYawRate(1.0, kInf, kWheelBase, s), 0.0);
  EXPECT_EQ(commandYawRate(1.0, 0.5, 0.0, s), 0.0);
  EXPECT_EQ(commandYawRate(1.0, 0.5, kNaN, s), 0.0);
}

TEST(EgoCommand, OffSendsTheRawValue)
{
  auto s = rover();
  s.angular_is_steering = false;
  for (double v : {-0.3, 0.0, 0.3, 2.0}) {
    for (double u : {-3.0, -0.22, 0.0, 0.22, 3.0}) {
      EXPECT_EQ(commandYawRate(v, u, kWheelBase, s), u) << v << " " << u;
    }
  }
  // Also without a wheelbase: nothing is converted.
  EXPECT_EQ(commandYawRate(1.0, 0.4, 0.0, s), 0.4);
  // The default is off.
  EXPECT_FALSE(CommandSteering{}.angular_is_steering);
}
