// The control period estimate (control_period.hpp) for the two ways the controller server's loop
// can be clocked: on wall time (Nav2 Jazzy's rclcpp::WallRate) in a simulation at a real-time
// factor of 0.25 to 1, where a cycle lasts 0.1 s times the factor in sim time, and on sim time,
// where it lasts 0.1 s. Call times are given in the node clock's time (sim time).
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "frenet_pursuit_controller/control_period.hpp"

using frenet_pursuit_controller::ControlPeriodEstimator;

namespace
{

// Calls of a loop of nominal period `wall_period` on wall time, seen on a sim clock running at
// `rtf` times wall time that advances in steps of `clock_step` (0 = continuous), from sim time t0.
std::vector<double> wallLoopCalls(
  int n, double wall_period, double rtf, double clock_step = 0.0, double t0 = 100.0)
{
  std::vector<double> t;
  for (int k = 0; k < n; ++k) {
    double s = t0 + k * wall_period * rtf;
    if (clock_step > 0.0) {
      s = std::floor(s / clock_step + 1e-9) * clock_step;
    }
    t.push_back(s);
  }
  return t;
}

double feed(ControlPeriodEstimator & e, const std::vector<double> & times)
{
  for (double t : times) {
    e.update(t);
  }
  return e.period();
}

}  // namespace

TEST(ControlPeriod, StartsAtTheNominalPeriod)
{
  ControlPeriodEstimator e(0.1);
  EXPECT_DOUBLE_EQ(e.period(), 0.1);
  EXPECT_FALSE(e.update(5.0));   // one call is no interval
  EXPECT_DOUBLE_EQ(e.period(), 0.1);
}

TEST(ControlPeriod, WallTimeLoopInASimulationSlowerThanRealTime)
{
  // 10 Hz of wall time: in sim time a cycle is 0.1 s times the real-time factor. The former
  // filter dropped every interval below half the nominal period, so below a factor of 0.5 it
  // kept 0.1 s, four times the real period at 0.25.
  for (const double rtf : {0.25, 0.37, 0.5, 0.75, 1.0}) {
    ControlPeriodEstimator e(0.1);
    const double p = feed(e, wallLoopCalls(30, 0.1, rtf));
    EXPECT_NEAR(p, 0.1 * rtf, 1e-9) << "real-time factor " << rtf;
  }
}

TEST(ControlPeriod, SimTimeLoop)
{
  ControlPeriodEstimator e(0.1);
  EXPECT_NEAR(feed(e, wallLoopCalls(30, 0.1, 1.0, 0.0, 12.3)), 0.1, 1e-9);
}

TEST(ControlPeriod, CoarseSimClockAveragesOut)
{
  // The sim clock as ROS sees it advances in steps (/clock messages): 4 ms, 10 ms, and 50 ms,
  // the last longer than the cycle itself (intervals of 0 and 50 ms alternate at 0.025 s).
  struct Case
  {
    double rtf;
    double step;
    double tolerance;
  };
  for (const Case c : {Case{0.25, 0.004, 0.003}, Case{0.37, 0.010, 0.003},
      Case{0.25, 0.050, 0.006}, Case{1.0, 0.010, 0.002}})
  {
    ControlPeriodEstimator e(0.1);
    const auto calls = wallLoopCalls(200, 0.1, c.rtf, c.step);
    // After every call once the window is full, not only at the end.
    for (std::size_t i = 0; i < calls.size(); ++i) {
      e.update(calls[i]);
      if (i >= 20) {
        EXPECT_NEAR(e.period(), 0.1 * c.rtf, c.tolerance)
          << "rtf " << c.rtf << ", clock step " << c.step << ", call " << i;
      }
    }
  }
}

TEST(ControlPeriod, FollowsAChangeOfTheRealTimeFactor)
{
  ControlPeriodEstimator e(0.1);
  auto calls = wallLoopCalls(30, 0.1, 0.25);
  feed(e, calls);
  EXPECT_NEAR(e.period(), 0.025, 1e-9);
  // The simulation speeds up to a factor of 0.5: after one window the estimate is the new one.
  const auto more = wallLoopCalls(11, 0.1, 0.5, 0.0, calls.back() + 0.05);
  EXPECT_NEAR(feed(e, more), 0.05, 1e-9);
}

TEST(ControlPeriod, LoopOverrun)
{
  // A loop that takes 0.25 s of wall time per cycle instead of 0.1 (real time).
  ControlPeriodEstimator e(0.1);
  EXPECT_NEAR(feed(e, wallLoopCalls(30, 0.25, 1.0)), 0.25, 1e-9);
}

TEST(ControlPeriod, PauseBetweenGoalsIsNotACycle)
{
  ControlPeriodEstimator e(0.1);
  auto calls = wallLoopCalls(30, 0.1, 0.3);
  feed(e, calls);
  EXPECT_NEAR(e.period(), 0.03, 1e-9);
  // No calls for 5 s (no goal), then the next goal: the gap is ignored, the estimate stays.
  const double t1 = calls.back() + 5.0;
  EXPECT_FALSE(e.update(t1));
  EXPECT_NEAR(e.period(), 0.03, 1e-9);
  EXPECT_NEAR(feed(e, wallLoopCalls(10, 0.1, 0.3, 0.0, t1 + 0.03)), 0.03, 1e-9);
}

TEST(ControlPeriod, ClockRunningBackwardsRestarts)
{
  // A simulation reset: sim time starts again near 0.
  ControlPeriodEstimator e(0.1);
  feed(e, wallLoopCalls(30, 0.1, 0.4, 0.0, 500.0));
  EXPECT_NEAR(e.period(), 0.04, 1e-9);
  EXPECT_FALSE(e.update(0.2));
  EXPECT_NEAR(e.period(), 0.04, 1e-9);
  EXPECT_NEAR(feed(e, wallLoopCalls(20, 0.1, 0.6, 0.0, 0.3)), 0.06, 1e-9);
}

TEST(ControlPeriod, StandingClockKeepsTheEstimate)
{
  // A paused simulation: the loop keeps calling, sim time does not move; the estimate neither
  // drifts toward 0 while it stands nor after it moves again.
  ControlPeriodEstimator e(0.1);
  const auto calls = wallLoopCalls(30, 0.1, 0.3);
  feed(e, calls);
  for (int i = 0; i < 50; ++i) {
    e.update(calls.back());
    EXPECT_NEAR(e.period(), 0.03, 1e-9);
  }
  const auto more = wallLoopCalls(5, 0.1, 0.3, 0.0, calls.back() + 0.03);
  for (double t : more) {
    e.update(t);
    EXPECT_NEAR(e.period(), 0.03, 1e-9);
  }
}
