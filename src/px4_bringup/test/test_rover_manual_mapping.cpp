#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "px4_bringup/rover_manual_mapping.hpp"

using px4_bringup::RoverManualMapping;
using px4_bringup::map_cmd_vel;

namespace
{
// PWM on the rover: 1500 + 400 * throttle (PWM_MAIN_MIN1/MAX1 1100/1900).
float pwm(float throttle) {return 1500.0f + 400.0f * throttle;}

RoverManualMapping rover()
{
  RoverManualMapping m;
  m.bidirectional_esc = true;
  m.min_throttle = 0.25f;          // 1600 / 1400 us, measured on the floor
  m.max_throttle_forward = 0.4f;   // 1660 us
  m.max_throttle_reverse = 0.3f;   // 1380 us
  m.speed_deadband = 0.05f;
  return m;
}
}  // namespace

TEST(RoverManualMapping, DefaultsKeepLinearBidirectionalMapping)
{
  RoverManualMapping m;
  m.bidirectional_esc = true;
  EXPECT_FLOAT_EQ(map_cmd_vel(0.5, 0.0, m).throttle, 0.25f);
  EXPECT_FLOAT_EQ(map_cmd_vel(-1.0, 0.0, m).throttle, -0.5f);
  EXPECT_FLOAT_EQ(map_cmd_vel(5.0, 0.0, m).throttle, 1.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(0.0, 0.0, m).throttle, 0.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(0.01, 0.0, m).throttle, 0.005f);
}

TEST(RoverManualMapping, UnidirectionalUnchanged)
{
  RoverManualMapping m;  // bidirectional_esc false
  m.min_throttle = 0.25f;  // ignored without a bidirectional ESC
  m.speed_deadband = 0.05f;
  EXPECT_FLOAT_EQ(map_cmd_vel(0.0, 0.0, m).throttle, -1.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(-0.5, 0.0, m).throttle, -1.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(1.0, 0.0, m).throttle, 0.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(0.01, 0.0, m).throttle, -0.99f);
  EXPECT_FLOAT_EQ(map_cmd_vel(-0.5, 0.5, m).steering, -0.5f);  // no mirroring
}

TEST(RoverManualMapping, SmallCommandsStartAtTheEscStartPoint)
{
  const auto m = rover();
  // What Nav2 sends from standstill (<= 0.3 m/s) used to be 1500-1560 us.
  EXPECT_FLOAT_EQ(pwm(map_cmd_vel(0.05, 0.0, m).throttle), 1600.0f);
  EXPECT_FLOAT_EQ(pwm(map_cmd_vel(0.3, 0.0, m).throttle), 1600.0f);
  EXPECT_FLOAT_EQ(pwm(map_cmd_vel(0.5, 0.0, m).throttle), 1600.0f);
  EXPECT_FLOAT_EQ(pwm(map_cmd_vel(-0.15, 0.0, m).throttle), 1400.0f);  // Nav2 BackUp
}

TEST(RoverManualMapping, AboveTheStartPointTheSlopeIsUnchanged)
{
  const auto m = rover();
  EXPECT_FLOAT_EQ(pwm(map_cmd_vel(0.6, 0.0, m).throttle), 1620.0f);
  EXPECT_FLOAT_EQ(pwm(map_cmd_vel(-0.55, 0.0, m).throttle), 1390.0f);
}

TEST(RoverManualMapping, CapsPerDirection)
{
  const auto m = rover();
  EXPECT_FLOAT_EQ(pwm(map_cmd_vel(2.0, 0.0, m).throttle), 1660.0f);
  EXPECT_FLOAT_EQ(pwm(map_cmd_vel(-2.0, 0.0, m).throttle), 1380.0f);
}

TEST(RoverManualMapping, DeadbandIsAnExactStop)
{
  const auto m = rover();
  EXPECT_FLOAT_EQ(map_cmd_vel(0.0, 0.0, m).throttle, 0.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(0.049, 0.0, m).throttle, 0.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(-0.049, 0.0, m).throttle, 0.0f);
  EXPECT_FLOAT_EQ(map_cmd_vel(-0.0, 0.0, m).throttle, 0.0f);
}

TEST(RoverManualMapping, SteeringFollowsTurnRateForwardAndMirrorsInReverse)
{
  const auto m = rover();
  // Left turn (CCW, +angular.z) forward: PX4 steering negative = wheels left.
  EXPECT_FLOAT_EQ(map_cmd_vel(0.3, 0.5, m).steering, -0.5f);
  // The same left turn of the heading while reversing needs wheels right.
  EXPECT_FLOAT_EQ(map_cmd_vel(-0.3, 0.5, m).steering, 0.5f);
  // Standing still (e.g. Nav2 Spin): unchanged mapping, clamped.
  EXPECT_FLOAT_EQ(map_cmd_vel(0.0, 2.0, m).steering, -1.0f);
}

TEST(RoverManualMapping, NonFiniteInputsAreZeroed)
{
  const auto m = rover();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto a = map_cmd_vel(nan, 0.5, m);
  EXPECT_FLOAT_EQ(a.throttle, 0.0f);
  EXPECT_FLOAT_EQ(a.steering, -0.5f);
  const auto b = map_cmd_vel(0.3, std::numeric_limits<double>::infinity(), m);
  EXPECT_FLOAT_EQ(b.throttle, 0.25f);
  EXPECT_FLOAT_EQ(b.steering, 0.0f);
}
