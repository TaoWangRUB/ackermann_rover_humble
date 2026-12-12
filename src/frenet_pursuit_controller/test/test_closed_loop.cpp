// Closed loop in an ideal model: kinematic bicycle at the rear axle, speed and
// steering each with a 0.10 s delay and a 0.15 s first-order lag (assumed;
// phase B measures the real ones), pose noise of 2 mm and 0.003 rad, speed and
// yaw-rate noise, and a 3 cm sideways step of the vehicle in mid-straight
// (to the controller the same input as a 3 cm localisation correction).
//
// Targets: |sideways error| 95 % <= 2 cm on straights, <= 4 cm in turns,
// max <= 6 cm; curvature never beyond the limit; stop within 3 cm of the
// path end; never backwards; commanded speed never between 0 and v_min.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "closed_loop.hpp"

using namespace closed_loop;  // NOLINT

namespace
{

Scenario lap()
{
  Scenario s;
  s.name = "lap";
  // Forward loop lane once around (F0 again at the end), 26.4 m.
  s.route = hall::route({"loop/F0", "loop/F1", "loop/F2", "loop/F3", "loop/F4", "loop/F0"});
  // Step in the middle of the straight F3 (2.6 + 1.8 + 8.11 + 0.9).
  s.step_at_s = 13.41;
  return s;
}

Scenario junctionsA()
{
  Scenario s;
  s.name = "junctions A (left 1.10, right 0.70)";
  s.route = hall::route({"loop/F0", "J1/through_left", "cross/F0", "J2/side_right", "loop/B2",
      "loop/B1"});
  return s;
}

Scenario junctionsB()
{
  Scenario s;
  s.name = "junctions B (right 0.70, left 1.10)";
  s.route = hall::route({"loop/B2", "J1/through_right", "cross/F0", "J2/side_left", "loop/F4",
      "loop/F0"});
  return s;
}

Scenario straightOffset(double heading_deg)
{
  Scenario s;
  s.name = "straight 0.10 m " + std::to_string(static_cast<int>(heading_deg)) + " deg";
  s.route = {hall::straight(0.0, 0.0, 0.0, 10.0)};
  s.start_lateral = 0.10;
  s.start_heading = heading_deg * M_PI / 180.0;
  s.step_at_s = 6.0;   // after the capture, mid-straight
  return s;
}

SimConfig defaults(unsigned seed = 1)
{
  SimConfig c;
  c.seed = seed;
  return c;
}

void expectTargets(const Scenario & sc, const Result & r)
{
  SCOPED_TRACE(sc.name);
  EXPECT_TRUE(r.finished);
  EXPECT_LE(r.straight.p95, 0.02);
  if (r.turn.n > 0) {
    EXPECT_LE(r.turn.p95, 0.04);
  }
  EXPECT_LE(r.all.max, 0.06);
  EXPECT_EQ(r.cmd_over_curvature, 0);
  EXPECT_EQ(r.cmd_negative, 0);
  EXPECT_EQ(r.cmd_between_zero_and_min, 0);
  EXPECT_LE(std::fabs(r.stop_along), 0.03);
  EXPECT_LE(std::fabs(r.stop_lateral), 0.03);
  if (sc.step_at_s > 0.0) {
    // The 3 cm localisation step is driven out: back within 1 cm within 0.6 m.
    EXPECT_GT(r.step_settle, 0.0);
    EXPECT_LE(r.step_settle, 0.6);
  }
}

std::vector<Scenario> allScenarios()
{
  return {straightOffset(10.0), straightOffset(-10.0), lap(), junctionsA(), junctionsB()};
}

}  // namespace

TEST(ClosedLoop, TargetsInTheIdealModel)
{
  for (const auto & sc : allScenarios()) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Result r = run(sc, defaults(seed));
      print(sc.name + " seed " + std::to_string(seed), r);
      if (sc.start_lateral != 0.0) {
        std::printf("    capture: |e| < 2 cm after %.2f m, overshoot %.1f cm\n",
          r.capture_distance, 100 * r.overshoot);
      }
      if (sc.step_at_s >= 0.0) {
        std::printf("    3 cm step: peak %.1f cm, back within 1 cm after %.2f m\n",
          100 * r.step_peak, r.step_settle);
      }
      expectTargets(sc, r);
    }
  }
}

TEST(ClosedLoop, TimePerCycle)
{
  std::vector<double> plan, track;
  for (const auto & sc : allScenarios()) {
    const Result r = run(sc, defaults());
    plan.insert(plan.end(), r.plan_us.begin(), r.plan_us.end());
    track.insert(track.end(), r.track_us.begin(), r.track_us.end());
  }
  const Stats p = summarise(plan);
  const Stats t = summarise(track);
  std::printf("[time] planning cycles: %d, mean %.1f us, p95 %.1f us, max %.1f us\n",
    p.n, p.mean, p.p95, p.max);
  std::printf("[time] tracking cycles: %d, mean %.1f us, p95 %.1f us, max %.1f us\n",
    t.n, t.mean, t.p95, t.max);
  EXPECT_GT(p.n, 0);
  EXPECT_GT(t.n, 0);
}

// Item 4 of the brief: the same closed-loop model with one thing changed.
TEST(ClosedLoop, Comparisons)
{
  struct Variant
  {
    std::string label;
    double rate_hz;
    int every;
    bool always_measured;
    double latency;
  };
  const std::vector<Variant> variants = {
    {"default: 10 Hz, every 5, latency 0.25", 10.0, 5, false, 0.25},
    {"re-plan every cycle", 10.0, 1, false, 0.25},
    {"every cycle, from measured", 10.0, 1, true, 0.25},
    {"every 5, from measured", 10.0, 5, true, 0.25},
    {"latency comp. off (0)", 10.0, 5, false, 0.0},
    {"latency half (0.125)", 10.0, 5, false, 0.125},
    {"latency double (0.5)", 10.0, 5, false, 0.5},
    {"steering 0.125, speed 0.25", 10.0, 5, false, -0.125},
    {"20 Hz, every 5 (0.25 s)", 20.0, 5, false, 0.25},
    {"20 Hz, every 10 (0.5 s)", 20.0, 10, false, 0.25},
  };
  for (const auto & sc : allScenarios()) {
    std::printf("--- %s\n", sc.name.c_str());
    for (const auto & v : variants) {
      SimConfig c = defaults();
      c.control_rate_hz = v.rate_hz;
      c.controller.replan_every_n_cycles = v.every;
      // Negative: steering latency |v.latency| with the speed (stop) latency left at 0.25.
      c.controller.pursuit.latency_s = std::fabs(v.latency);
      if (v.latency < 0.0) {
        c.controller.pursuit.speed_latency_s = 0.25;
      }
      if (v.always_measured) {
        c.controller.start_from_held_max_lateral_error_m = -1.0;
        c.controller.start_from_held_max_heading_error_rad = -1.0;
      }
      const Result r = run(sc, c);
      print(v.label, r);
      EXPECT_EQ(r.cmd_negative, 0);
      EXPECT_EQ(r.cmd_between_zero_and_min, 0);
    }
  }
}

// The drive's real delay and lag are measured in phase B; how the defaults
// fare if they differ (speed latency set to the plant's delay + lag, so the
// stop is right; the steering latency is the variable).
TEST(ClosedLoop, PlantMismatch)
{
  const std::vector<std::pair<double, double>> plants = {
    {0.05, 0.10}, {0.05, 0.15}, {0.10, 0.15}, {0.20, 0.15}, {0.10, 0.30}, {0.20, 0.30}};
  for (const auto & [delay, lag] : plants) {
    for (const double lat : {0.10, 0.25}) {
      for (const auto & sc : {junctionsA(), junctionsB()}) {
        SimConfig c = defaults();
        c.vehicle.speed_delay_s = c.vehicle.steer_delay_s = delay;
        c.vehicle.speed_lag_s = c.vehicle.steer_lag_s = lag;
        c.controller.pursuit.latency_s = lat;
        c.controller.pursuit.speed_latency_s = delay + lag;
        char label[96];
        std::snprintf(label, sizeof(label), "plant %.2f+%.2f, latency_s %.2f, %s", delay, lag, lat,
          sc.name.substr(0, 11).c_str());
        const Result r = run(sc, c);
        print(label, r);
        EXPECT_EQ(r.cmd_negative, 0);
        EXPECT_EQ(r.cmd_between_zero_and_min, 0);
      }
    }
  }
}

// Not a target check: what happens when the drive maps a yaw-rate command to a fixed
// steering angle per rad/s whatever the speed (PX4 RoverManual as px4_bringup drives it,
// 0.4 rad per 1 rad/s per the comment in nav2_params.yaml), instead of realising the
// commanded curvature. Informs phase B.
TEST(ClosedLoop, YawRateToFixedSteeringDrive)
{
  for (const double v_max : {0.5, 0.3}) {
    for (const auto & sc : allScenarios()) {
      SimConfig c = defaults();
      c.vehicle.steer_per_yaw_rate = 0.4;
      c.controller.planner.speed.v_max = v_max;
      char label[128];
      std::snprintf(label, sizeof(label), "fixed steering/yaw rate, %.1f m/s, %s", v_max,
        sc.name.substr(0, 23).c_str());
      const Result r = run(sc, c);
      print(label, r);
      EXPECT_EQ(r.cmd_negative, 0);
      EXPECT_EQ(r.cmd_between_zero_and_min, 0);
      EXPECT_EQ(r.cmd_over_curvature, 0);
    }
  }
}

// The same drive with the controller's steering output (angular command = steering for the
// curvature / steering per unit): the targets hold again, also with the plant's gain 8 % off the
// controller's value either way (the simulator's left and right turns differ by about that).
TEST(ClosedLoop, SteeringOutputForAFixedSteeringDrive)
{
  for (const double plant_gain : {0.345, 0.32, 0.37}) {
    for (const auto & sc : allScenarios()) {
      SimConfig c = defaults();
      c.vehicle.steer_per_yaw_rate = plant_gain;
      c.controller.angular_output = AngularOutput::kSteering;
      c.controller.steering_per_angular_command = 0.345;
      c.controller.wheel_base_m = 0.174;
      char label[128];
      std::snprintf(label, sizeof(label), "steering output 0.345, plant %.3f, %s", plant_gain,
        sc.name.substr(0, 23).c_str());
      const Result r = run(sc, c);
      print(label, r);
      expectTargets(sc, r);
    }
  }
}

TEST(ClosedLoop, StopsBeforeAnObstacleOnTheLane)
{
  Scenario sc;
  sc.name = "obstacle";
  sc.route = {hall::straight(0.0, 0.0, 0.0, 8.0)};
  // A box across the lane from x = 4.0 to 4.3; the vehicle is a 0.22 m circle
  // around the rear axle (like the costmap's robot_radius).
  sc.collides = [](double x, double y, double) {
      const double cx = std::clamp(x, 4.0, 4.3);
      const double cy = std::clamp(y, -0.3, 0.3);
      return std::hypot(x - cx, y - cy) < 0.22;
    };
  sc.t_max = 40.0;
  Pose2 final_pose;
  const Result r = run(sc, defaults(), &final_pose);
  std::printf("[obstacle] stopped at x %.3f m (contact at x %.3f m), clearance proxy %s\n",
    final_pose.x, 4.0 - 0.22, r.min_obstacle_clearance > 0.0 ? "never touched" : "TOUCHED");
  EXPECT_GT(r.min_obstacle_clearance, 0.0);
  EXPECT_LT(final_pose.x, 4.0 - 0.22);
  EXPECT_GT(final_pose.x, 4.0 - 0.22 - 0.3);  // stops near it, not far away
  EXPECT_EQ(r.cmd_negative, 0);
  EXPECT_EQ(r.cmd_between_zero_and_min, 0);
}

TEST(ClosedLoop, ReversingIsRefused)
{
  FrenetPursuit ctrl;
  // A path that turns back on itself.
  std::vector<Point2> pts;
  for (int i = 0; i <= 40; ++i) {
    pts.push_back({0.05 * i, 0.0});
  }
  for (int i = 39; i >= 0; --i) {
    pts.push_back({0.05 * i, 0.0});
  }
  EXPECT_NE(ctrl.setPath(pts), "");
  EXPECT_FALSE(ctrl.hasPath());
  // A forward path, the rover facing the other way.
  pts.resize(41);
  ASSERT_EQ(ctrl.setPath(pts), "");
  const StepResult r = ctrl.step({0.5, 0.0, M_PI}, 0.0, 0.0, CollisionFn{});
  EXPECT_EQ(r.status, StepStatus::kNeedsReversing);
  EXPECT_DOUBLE_EQ(r.v, 0.0);
}

// A lane goal inside a curve: the lane trees cut the route path where the goal projects onto it
// (ackermann_nav2_bringup EndPathAtGoal), so the path ends on a chord between two route nodes,
// with the chord's heading. The reference line then bends from the arc at the last node onto
// the chord within the last few centimetres (curvature up to about 4 1/m there at radius 0.70 m),
// but the commands stay within the curvature limit and the rover stops at the cut. The goal
// checker compares the rover's heading with the chord's: up to about 12 deg apart (inside the
// lane goal checker's 0.35 rad). Bounds: the stop spread of this controller (about 3 cm short
// also where a straight is cut), not tuned to the cut.
TEST(ClosedLoop, StopsWhereAPathCutInsideACurveEnds)
{
  const auto conn = hall::route({"J2/side_right"});   // right turn, radius 0.70 m
  const auto & c0 = conn.front().segments.front();
  Scenario sc;
  sc.route.push_back(hall::straight(c0.x - 2.0 * std::cos(c0.yaw), c0.y - 2.0 * std::sin(c0.yaw),
    c0.yaw, 2.0));
  sc.route.insert(sc.route.end(), conn.begin(), conn.end());
  const auto end = hall::pieceAt(conn.back(), conn.back().length());
  sc.route.push_back(hall::straight(end.x, end.y, end.theta, 2.0));
  const auto full = hall::routePath(sc.route);

  // Cut 1 cm after a node, mid-chord, near the next node and late in the arc.
  for (const double s_cut : {2.23, 2.33, 2.45, 2.55, 2.75, 3.05}) {
    sc.path.clear();
    double s = 0.0;
    sc.path.push_back(full.front());
    for (std::size_t i = 1; i < full.size(); ++i) {
      const double l = std::hypot(full[i].x - full[i - 1].x, full[i].y - full[i - 1].y);
      if (s + l >= s_cut) {
        const double t = (s_cut - s) / l;
        sc.path.push_back({full[i - 1].x + t * (full[i].x - full[i - 1].x),
            full[i - 1].y + t * (full[i].y - full[i - 1].y)});
        break;
      }
      s += l;
      sc.path.push_back(full[i]);
    }
    Pose2 p;
    const Result r = run(sc, defaults(), &p);
    const Point2 a = sc.path[sc.path.size() - 2];
    const Point2 b = sc.path.back();
    const double th = std::atan2(b.y - a.y, b.x - a.x);
    const double along = std::cos(th) * (p.x - b.x) + std::sin(th) * (p.y - b.y);
    const double across = -std::sin(th) * (p.x - b.x) + std::cos(th) * (p.y - b.y);
    const double dyaw = normalizeAngle(p.yaw - th);
    std::printf("[cut] at s %.2f m: stop %+.1f cm along, %+.1f cm across the chord, heading %+.1f "
      "deg from it, |k| commanded max %.2f\n", s_cut, 100 * along, 100 * across,
      dyaw * 180.0 / M_PI, r.max_cmd_curvature);
    SCOPED_TRACE(s_cut);
    EXPECT_TRUE(r.finished);
    EXPECT_LE(std::fabs(along), 0.035);
    EXPECT_LE(std::fabs(across), 0.02);
    EXPECT_LT(std::fabs(dyaw), 0.35);
    EXPECT_EQ(r.cmd_over_curvature, 0);
    EXPECT_EQ(r.cmd_negative, 0);
  }
}

namespace
{

// plan1 (2026-12-12): a drive like PX4's Rover Speed Rate on the simulator's motor drive: it closes
// the yaw rate at its own speed (VehicleModelParams::yaw_rate_closed), the speed follows after
// 0.05 s with a lag of 0.16 s (speed loop t90 0.37 s measured), the steering 0.05 s + 0.03 s, and
// after a zero speed command the motor brakes alone (0.485 s): PX4 without RA_STOP_BRAKE (the
// simulator before add-sim-speed-rate-drive D14, a firmware without the option; the simulator's
// drive with it is simPlant() in sim_speed_params.hpp). The 2 m/s profile of the simulator.
// Not modelled: PX4's feed-forward with the throttle's speed (over-steer while braking).
SimConfig speedRateDrive()
{
  SimConfig c = defaults();
  c.vehicle.yaw_rate_closed = true;
  c.vehicle.max_steer_rad = 0.5236;
  c.vehicle.speed_delay_s = 0.05;
  c.vehicle.speed_lag_s = 0.16;
  c.vehicle.speed_lag_at_zero_s = 0.485;
  c.vehicle.steer_delay_s = 0.05;
  c.vehicle.steer_lag_s = 0.03;
  auto & sp = c.controller.planner.speed;
  sp.v_max = 2.0;
  sp.v_min = 0.30;
  sp.accel_max = 3.0;
  sp.decel_max = 3.0;
  sp.lateral_accel_max = 1.0;
  sp.stop_approach_m = 0.5;
  c.controller.planner.lateral_length_speed_mps = 0.30;
  c.controller.pursuit.lookahead_time_s = 0.8;
  c.controller.pursuit.lookahead_max_m = 0.6;
  c.controller.pursuit.latency_s = 0.10;
  c.controller.pursuit.speed_latency_s = 0.10;
  c.controller.pursuit.speed_hold_periods = 1.0;
  return c;
}

}  // namespace

TEST(ClosedLoop, SpeedRateDriveStopRunOn)
{
  // H4: after the zero command the motor brakes alone (0.485 s, PX4 without RA_STOP_BRAKE): from the
  // approach speed 0.30 m/s the drive runs on about 0.15 m; stop_run_on_s commands the zero that
  // much earlier (0.45 there; 0.21 with RA_STOP_BRAKE, the simulator's file).
  Scenario sc;
  sc.name = "stop on a straight";
  sc.route = {hall::straight(0.0, 0.0, 0.0, 6.0)};
  sc.t_max = 40.0;
  SimConfig c0 = speedRateDrive();
  SimConfig c1 = speedRateDrive();
  c1.controller.pursuit.stop_run_on_s = 0.45;
  sc.on_result = [](double t, const StepResult & r) {
      static double last_v = 1.0;
      if (r.v <= 0.0 && last_v > 0.0) {
        std::printf("[speed rate drive stop] zero at t %.2f s %.3f s_speed %.3f remaining %.3f\n",
          t, r.s, r.s_speed, r.remaining);
      }
      last_v = r.v;
    };
  const Result r0 = run(sc, c0);
  const Result r1 = run(sc, c1);
  std::printf("[speed rate drive stop] along: run-on 0 %+.3f m, run-on 0.45 s %+.3f m\n",
    r0.stop_along, r1.stop_along);
  EXPECT_GT(r0.stop_along, 0.08);
  EXPECT_LE(std::fabs(r1.stop_along), 0.04);
}

TEST(ClosedLoop, SpeedRateDriveBrakesGentlyForCurvesAndHardForObstacles)
{
  // plan1: the simulator brakes for curves and path ends at 1.5 m/s^2 (PX4's Rover Speed Rate
  // steers badly while braking) and for obstacles at 3.0 (max_obstacle_decel_mps2): a box that the
  // controller sees only within collision_check_length_m (2.2 m) ahead is stopped for from 2 m/s.
  SpeedProfileParams sp;
  sp.decel_max = 1.5;
  EXPECT_DOUBLE_EQ(sp.forObstacle().decel_max, 1.5);
  sp.obstacle_decel_max = 3.0;
  EXPECT_DOUBLE_EQ(sp.forObstacle().decel_max, 3.0);
  EXPECT_DOUBLE_EQ(sp.forObstacle().accel_max, sp.accel_max);

  Scenario sc;
  sc.name = "box ahead at 2 m/s";
  sc.route = {hall::straight(0.0, 0.0, 0.0, 14.0)};
  sc.t_max = 40.0;
  const auto box = [](double x, double y, double) {
      const double cx = std::clamp(x, 9.0, 9.3);
      const double cy = std::clamp(y, -0.3, 0.3);
      return std::hypot(x - cx, y - cy) < 0.22;
    };
  sc.collides = box;
  for (const double obstacle_decel : {0.0, 3.0}) {
    SimConfig c = speedRateDrive();
    c.controller.planner.speed.decel_max = 1.5;
    c.controller.planner.speed.obstacle_decel_max = obstacle_decel;
    c.controller.planner.collision_check_length_m = 2.2;
    c.controller.planner.obstacle_stop_margin_m = 0.15;
    Pose2 final_pose;
    const Result r = run(sc, c, &final_pose);
    std::printf("[speed rate drive box] decel 1.5, obstacle decel %.1f: top speed %.2f m/s, stopped "
      "at x %.3f (contact at %.3f), %s\n", obstacle_decel, r.top_speed_straight, final_pose.x,
      9.0 - 0.22, r.min_obstacle_clearance > 0.0 ? "never touched" : "TOUCHED");
    if (obstacle_decel > 0.0) {
      EXPECT_GT(r.top_speed_straight, 1.9);
      EXPECT_GT(r.min_obstacle_clearance, 0.0);
      EXPECT_LT(final_pose.x, 9.0 - 0.22);
    }
  }
}
