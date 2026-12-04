#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "rover_monitor/nav2_reversing.hpp"

using rover_monitor::ReverseWatch;

TEST(ReverseWatch, QuietUntilAReverseCommand)
{
  ReverseWatch w(0.05, 3.0);
  EXPECT_FALSE(w.active(0.0));
  w.on_command(0.4, 1.0);
  w.on_command(0.0, 1.1);
  EXPECT_FALSE(w.active(1.2));
}

TEST(ReverseWatch, BackUpCommandRaisesTheWarning)
{
  ReverseWatch w(0.05, 3.0);
  w.on_command(-0.15, 10.0);  // Nav2 BackUp speed
  EXPECT_TRUE(w.active(10.0));
  EXPECT_TRUE(w.active(12.9));
}

TEST(ReverseWatch, WarningHoldsThenClears)
{
  ReverseWatch w(0.05, 3.0);
  w.on_command(-0.3, 10.0);
  w.on_command(0.3, 10.5);  // forward again: the hold still runs
  EXPECT_TRUE(w.active(13.0));
  EXPECT_FALSE(w.active(13.01));
}

TEST(ReverseWatch, CommandsInsideTheDeadBandDoNotCount)
{
  ReverseWatch w(0.05, 3.0);
  w.on_command(-0.049, 1.0);
  w.on_command(-0.0, 1.1);
  EXPECT_FALSE(w.active(1.2));
  w.on_command(-0.05, 2.0);
  EXPECT_TRUE(w.active(2.0));
}

TEST(ReverseWatch, ThresholdSignDoesNotMatter)
{
  ReverseWatch w(-0.05, 3.0);
  w.on_command(-0.1, 1.0);
  EXPECT_TRUE(w.active(1.0));
  ReverseWatch zero(0.0, 3.0);
  zero.on_command(0.0, 1.0);
  EXPECT_FALSE(zero.active(1.0));
  zero.on_command(-0.001, 2.0);
  EXPECT_TRUE(zero.active(2.0));
}

TEST(ReverseWatch, NonFiniteCommandsAreIgnored)
{
  ReverseWatch w(0.05, 3.0);
  w.on_command(std::numeric_limits<double>::quiet_NaN(), 1.0);
  w.on_command(-std::numeric_limits<double>::infinity(), 1.0);
  EXPECT_FALSE(w.active(1.0));
}
