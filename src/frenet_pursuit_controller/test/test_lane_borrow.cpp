// Passing a blocked lane through the oncoming lane, in the closed-loop model of the measured
// plant. The controller runs every 0.025, 0.037, 0.05 and 0.1 s of plant time: the controller
// server's loop runs at 10 Hz on wall time, which is 0.025 to 0.037 s of sim time per cycle at
// the simulator's real-time factor, and 0.1 s on the rover. Plant: steering dead time 0.125 s +
// lag 0.105 s with 0.32 rad per unit to the left and 0.39 to the right, speed dead time 0.10 s +
// lag 0.04 s, 0.30 m/s; the controller as the stack's overlay sets it (steering output 0.36 rad
// per unit, latencies 0.15 s). Boxes become lethal cells of 0.05 m and collisions are the
// costmaps' 0.22 m circle (obstacles.hpp); the band is that circle grown by pass_clearance_m.
// Offsets are true, at base_link across the own lane's true centre, left positive; the body is
// the rover's outline. With ackermann_nav2_bringup's parameter files beside this package the
// LaneBorrowSimSpeed cases also run at the simulator's speed profile, the controller as the
// plugin reads it from those files (sim_speed_params.hpp), on the simulator's drive.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <functional>
#include <map>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "closed_loop.hpp"
#include "obstacles.hpp"
#ifdef NAV2_CONFIG_DIR
#include "rclcpp/rclcpp.hpp"
#include "sim_speed_params.hpp"
#endif

using namespace closed_loop;  // NOLINT

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
// Course geometry (lane width 0.40 m, lines 0.02 m), from the own lane's centre.
constexpr double kCentreLineFace = 0.19;      // inner face of the centre line
constexpr double kOncomingEdgeFace = 0.59;    // inner face of the oncoming lane's edge line
// base_link offset with the body inside its own lane on a straight (0.17 - 0.087).
constexpr double kOwnLaneBase = 0.083;

SimConfig measuredPlant(unsigned seed, double period_s)
{
  SimConfig c;
  c.seed = seed;
  c.control_rate_hz = 1.0 / period_s;
  c.sample_at_cycle = true;
  c.vehicle.steer_delay_s = 0.125;
  c.vehicle.steer_lag_s = 0.105;
  c.vehicle.steer_per_yaw_rate = 0.32;
  c.vehicle.steer_per_yaw_rate_right = 0.39;
  c.vehicle.speed_delay_s = 0.10;
  c.vehicle.speed_lag_s = 0.04;
  FrenetPursuitParams & k = c.controller;
  k.planner.speed.v_max = 0.30;
  k.planner.speed.v_min = 0.30;
  k.planner.speed.max_length_m = 0.30 * k.planner.horizon_max_s + 1.0;
  k.angular_output = AngularOutput::kSteering;
  k.steering_per_angular_command = 0.36;
  k.wheel_base_m = 0.174;
  k.pursuit.latency_s = 0.15;
  k.pursuit.speed_latency_s = 0.15;
  return c;
}

/// Lane borrowing as the stack's overlay and launch file set it for the hall.
SimConfig withBorrow(
  SimConfig c, const std::vector<std::vector<Point2>> & zones = hall::noBorrowZones())
{
  LaneBorrowParams & b = c.controller.borrow;
  b.enabled = true;
  b.lane_width_m = 0.40;
  b.line_width_m = 0.02;
  b.no_borrow_zones = zones;
  return c;
}

const double kPeriods[] = {0.025, 0.037, 0.05, 0.1};

/// The clearance the band keeps: the parameter's default.
const double kClearance = LaneBorrowParams{}.pass_clearance_m;

/// Largest true distance of base_link from the held trajectory during a pass, per settings
/// (the rover's, the simulator's at 2 m/s) and control period, over the pass tests run so far
/// (for the check of the default clearance at the end).
std::map<std::pair<std::string, double>, double> & passTrackingError()
{
  static std::map<std::pair<std::string, double>, double> m;
  return m;
}

/// A box in the costmap only from t_on to t_off (sim time), like a phantom of the scan.
struct TimedBox
{
  obstacles::Rect box;
  double t_on{0.0};
  double t_off{0.0};
};

struct World
{
  std::vector<obstacles::Rect> boxes;
  obstacles::Grid grid{-6.0, -6.0, 18.0, 6.0};
  /// A box that appears when the rover's true s passes appear_at_s (< 0: none).
  obstacles::Rect late_box;
  double appear_at_s{-1.0};
  std::vector<TimedBox> timed;
  /// Boxes of which one at a time is in the costmap, the next one after every plan (a cell
  /// that jumps between stations), from the time jump_from on.
  std::vector<obstacles::Rect> jumping;
  double jump_from{0.0};
  double jump_until{1e9};
};

struct Pass
{
  Result r;
  Pose2 end;
  double end_s{0.0};
  double max_d{-1e9};
  double s_at_max_d{0.0};
  double min_d{1e9};
  double max_corner{-1e9};            // left-most body corner, from the own lane's centre
  double min_corner{1e9};
  double min_body_clearance{1e9};     // rover outline to the boxes
  double min_circle_clearance{1e9};   // costmap circle to the lethal cells (< 0: overlap)
  int circle_hits{0};
  double back_from_box{kNaN};         // true s after the box's far face where |d| <= 0.02
  double max_d_end{-1e9};
  int replans{0};
  int nonzero_d_end{0};
  int own_offsets_only{0};
  int borrow_starts{0};
  int backs{0};
  double max_blocked_for{0.0};       // longest time the own lane was found blocked before a borrow
  int band_counted{0};               // plans that counted the band poses of every valid candidate
  int held_kept{0};                  // plans during a borrow that kept the held trajectory
  int held_stops{0};                 // plans during a borrow that stopped on the held trajectory
  int way_back_refusals{0};          // ways back refused because they had a pose in the band
  // Standing still (true speed below 0.01 m/s) during a borrow: for how long, where it first
  // stood, and the smallest clearances to the boxes while it stood.
  double stood_in_borrow_s{0.0};
  double stand_x{kNaN};
  double stand_y{kNaN};
  double stand_body{1e9};
  double stand_circle{1e9};
  double max_cmd_v{0.0};
  // Largest true distance of base_link from the held trajectory (across it), during the pass
  // (from the first plan off the lane centre until back within 2 cm after the box) and over the
  // whole run.
  double max_track_pass{0.0};
  double max_track_all{0.0};
  std::vector<double> plan_us;
};

Pass drive(Scenario sc, const SimConfig & cfg, World world, double s_box_far = 1e9)
{
  Pass out;
  for (const auto & b : world.boxes) {
    world.grid.add(b);
  }
  std::vector<obstacles::Rect> present = world.boxes;
  const auto truth = hall::trueCentre(sc.route);
  std::size_t hint = 0;
  bool appeared = false;
  std::vector<bool> timed_on(world.timed.size(), false);
  int jump_index = -1;
  // The costmap from the boxes present now.
  const auto rebuild = [&]() {
      world.grid.clear();
      for (const auto & b : present) {
        world.grid.add(b);
      }
      for (std::size_t i = 0; i < world.timed.size(); ++i) {
        if (timed_on[i]) {
          world.grid.add(world.timed[i].box);
        }
      }
      if (jump_index >= 0) {
        world.grid.add(world.jumping[static_cast<std::size_t>(jump_index)]);
      }
    };
  sc.collides = [&world](double x, double y, double) {return world.grid.circleHits(x, y);};
  const LaneBorrowParams & lb = cfg.controller.borrow;
  if (lb.enabled && lb.pass_clearance_m > 0.0) {
    const double band = obstacles::kRobotRadius + lb.pass_clearance_m;
    sc.in_band = [&world, band](double x, double y, double) {
        return world.grid.circleHits(x, y, band);
      };
  }
  bool in_pass = false;
  double s_ref = -1.0;
  bool borrowing_now = false;
  Pose2 prev_pose;
  double prev_ts = -1.0;
  sc.on_result = [&out, &world, &jump_index, &rebuild, &in_pass, &borrowing_now](double t,
      const StepResult & r) {
      borrowing_now = r.borrowing;
      if (!world.jumping.empty() && t >= world.jump_until) {
        if (jump_index >= 0) {
          jump_index = -1;
          rebuild();
        }
      } else if (!world.jumping.empty() && t >= world.jump_from &&
        (jump_index < 0 || r.replan != ReplanReason::kNone))
      {
        jump_index = (jump_index + 1) % static_cast<int>(world.jumping.size());
        rebuild();
      }
      if (r.own_lane_blocked) {
        out.max_blocked_for = std::max(out.max_blocked_for, r.blocked_for_s);
      }
      if (r.replan != ReplanReason::kNone) {
        ++out.replans;
        out.plan_us.push_back(r.plan_time_us);
        if (std::fabs(r.d_end) > 1e-9) {
          ++out.nonzero_d_end;
        }
        out.max_d_end = std::max(out.max_d_end, r.d_end);
        if (r.plan_stats.own_offsets_only) {
          ++out.own_offsets_only;
        }
        out.band_counted += r.plan_stats.band_counted ? 1 : 0;
        if ((r.borrowing || std::fabs(r.d_end) > 1e-9) && std::isnan(out.back_from_box)) {
          in_pass = true;
        }
      }
      out.held_kept += r.held_kept ? 1 : 0;
      out.held_stops += r.held_stop ? 1 : 0;
      out.way_back_refusals += r.plan_stats.way_back_band_refusals;
      out.max_cmd_v = std::max(out.max_cmd_v, r.v);
      out.borrow_starts += r.borrow_started ? 1 : 0;
      out.backs += r.back_in_lane ? 1 : 0;
    };
  sc.on_sample = [&](double ts, const Pose2 & p, const FrenetPursuit & ctrl) {
      bool changed = false;
      for (std::size_t i = 0; i < world.timed.size(); ++i) {
        const bool on = ts >= world.timed[i].t_on && ts < world.timed[i].t_off;
        changed = changed || on != timed_on[i];
        timed_on[i] = on;
      }
      if (changed) {
        rebuild();
      }
      hint = nearestTrue(truth, p.x, p.y, hint);
      const auto & tc = truth[hint];
      const double d = signedOffset(tc, p.x, p.y);
      if (d > out.max_d) {
        out.max_d = d;
        out.s_at_max_d = tc.s;
      }
      out.min_d = std::min(out.min_d, d);
      for (const auto & c : obstacles::body(p).corners()) {
        const double dc = signedOffset(truth[nearestTrue(truth, c.x, c.y, hint)], c.x, c.y);
        out.max_corner = std::max(out.max_corner, dc);
        out.min_corner = std::min(out.min_corner, dc);
      }
      double body_now = 1e9;
      for (const auto & b : present) {
        body_now = std::min(body_now, obstacles::distance(obstacles::body(p), b));
      }
      out.min_body_clearance = std::min(out.min_body_clearance, body_now);
      const double cc = world.grid.distanceToLethal(p.x, p.y, 1.0) - obstacles::kRobotRadius;
      out.min_circle_clearance = std::min(out.min_circle_clearance, cc);
      out.circle_hits += cc < 0.0 ? 1 : 0;
      if (prev_ts >= 0.0 && ts > prev_ts + 1e-9) {
        const double v = std::hypot(p.x - prev_pose.x, p.y - prev_pose.y) / (ts - prev_ts);
        if (borrowing_now && v < 0.01) {
          if (out.stood_in_borrow_s == 0.0) {
            out.stand_x = p.x;
            out.stand_y = p.y;
          }
          out.stood_in_borrow_s += ts - prev_ts;
          out.stand_body = std::min(out.stand_body, body_now);
          out.stand_circle = std::min(out.stand_circle, cc);
        }
      }
      prev_pose = p;
      prev_ts = ts;
      if (ctrl.hasTrajectory()) {
        const ReferenceLine & ref = ctrl.reference();
        const auto pr = s_ref < 0.0 ? ref.project(p.x, p.y, ref.sMin(), ref.sMax()) :
          ref.project(p.x, p.y, s_ref - 0.3, s_ref + 0.6);
        s_ref = pr.s;
        const double e = std::fabs(pr.d - ctrl.trajectory().d(pr.s));
        out.max_track_all = std::max(out.max_track_all, e);
        if (in_pass) {
          out.max_track_pass = std::max(out.max_track_pass, e);
        }
      }
      if (std::isnan(out.back_from_box) && tc.s > s_box_far && std::fabs(d) <= 0.02) {
        out.back_from_box = tc.s - s_box_far;
        in_pass = false;
      }
      if (!appeared && world.appear_at_s >= 0.0 && tc.s >= world.appear_at_s) {
        world.grid.add(world.late_box);
        present.push_back(world.late_box);
        appeared = true;
      }
      out.end_s = tc.s;
    };
  out.r = run(sc, cfg, &out.end);
  return out;
}

/// Smallest k * 0.05 m beside the box at which a circle of this radius (the costmap's, or the
/// band's) clears its cells all along (true geometry, every 5 mm over the box's stretch +-0.6 m).
double firstFreeOffset(
  const std::vector<hall::Piece> & route, const World & world, double s_box,
  double radius = obstacles::kRobotRadius)
{
  World w = world;
  for (const auto & b : w.boxes) {
    w.grid.add(b);
  }
  const auto truth = hall::trueCentre(route);
  for (int k = 0; k <= 12; ++k) {
    const double d = 0.05 * k;
    bool free = true;
    for (const auto & t : truth) {
      if (t.s < s_box - 0.6 || t.s > s_box + 0.6) {
        continue;
      }
      if (w.grid.circleHits(t.x - d * std::sin(t.theta), t.y + d * std::cos(t.theta), radius)) {
        free = false;
        break;
      }
    }
    if (free) {
      return d;
    }
  }
  return kNaN;
}

/// A clearance for the log; "none" when no box stayed for the whole run (short-lived cells).
std::string clearanceText(double v)
{
  if (v > 1e8) {
    return "none";
  }
  char b[32];
  std::snprintf(b, sizeof(b), "%+.3f m", v);
  return b;
}

void printPass(const std::string & label, const Pass & p)
{
  std::printf("%-30s %s | d max %+.3f (at s %.2f) min %+.3f m | corners %+.3f .. %+.3f m | body "
    "clearance %s | circle clearance %s (%d hits) | back within 2 cm %.2f m after the "
    "box | d_end max %.2f, %d plans (%d own offsets only, %d band counts), borrows %d/%d | "
    "tracking error pass %.1f mm, run %.1f mm | stop %+.1f/%+.1f cm, end s %.2f | |k| max %.2f "
    "(%d over)\n",
    label.c_str(), p.r.finished ? "goal" : "STOP", p.max_d, p.s_at_max_d, p.min_d, p.min_corner,
    p.max_corner, clearanceText(p.min_body_clearance).c_str(),
    clearanceText(p.min_circle_clearance).c_str(), p.circle_hits, p.back_from_box,
    p.max_d_end, p.replans, p.own_offsets_only, p.band_counted, p.borrow_starts, p.backs,
    1000 * p.max_track_pass, 1000 * p.max_track_all, 100 * p.r.stop_along,
    100 * p.r.stop_lateral, p.end_s, p.r.max_cmd_curvature, p.r.cmd_over_curvature);
  if (p.way_back_refusals > 0) {
    std::printf("      ways back refused for a pose in the band: %d\n", p.way_back_refusals);
  }
}

std::string periodLabel(double period_s, unsigned seed)
{
  char b[48];
  std::snprintf(b, sizeof(b), "%.3f s seed %u", period_s, seed);
  return b;
}

void expectSafeCommands(const Pass & p)
{
  EXPECT_EQ(p.r.cmd_negative, 0);
  EXPECT_EQ(p.r.cmd_between_zero_and_min, 0);
  EXPECT_EQ(p.r.cmd_over_curvature, 0);
}

// The scenarios of test_closed_loop.cpp: straights from an offset start, the lap, the junctions.
std::vector<Scenario> freeLaneScenarios()
{
  std::vector<Scenario> out;
  for (const double heading : {10.0, -10.0}) {
    Scenario s;
    s.name = "straight 0.10 m " + std::to_string(static_cast<int>(heading)) + " deg";
    s.route = {hall::straight(0.0, 0.0, 0.0, 10.0)};
    s.start_lateral = 0.10;
    s.start_heading = heading * M_PI / 180.0;
    s.step_at_s = 6.0;
    out.push_back(s);
  }
  Scenario lap;
  lap.name = "lap";
  lap.route = hall::route({"loop/F0", "loop/F1", "loop/F2", "loop/F3", "loop/F4", "loop/F0"});
  lap.step_at_s = 13.41;
  out.push_back(lap);
  Scenario a;
  a.name = "junctions A";
  a.route = hall::route({"loop/F0", "J1/through_left", "cross/F0", "J2/side_right", "loop/B2",
      "loop/B1"});
  out.push_back(a);
  Scenario b;
  b.name = "junctions B";
  b.route = hall::route({"loop/B2", "J1/through_right", "cross/F0", "J2/side_left", "loop/F4",
      "loop/F0"});
  out.push_back(b);
  return out;
}

// The east half circle of the loop (F1 from J1, then F2): the box on the forward lane's centre
// at the middle of the arc (radius 2.2 m, centre (2.5, 0)).
const double kArcBoxS = 1.8 + 0.6 + 0.5 * 6.9115;

Scenario halfCircle()
{
  Scenario sc;
  sc.name = "half circle";
  sc.route = hall::route({"loop/F1", "loop/F2"});
  sc.t_max = 80.0;
  return sc;
}

/// A straight lane along x with its centre at y (the costmap's cells lie on multiples of
/// 0.05 m, so y places the lane against them).
Scenario straight(double length, double y = 0.0)
{
  Scenario sc;
  sc.name = "straight";
  sc.route = {hall::straight(0.0, y, 0.0, length)};
  sc.t_max = 80.0;
  return sc;
}

/// Version 1's stop error bound: 3 cm (test_closed_loop's target at 0.1 s; a shorter period
/// quantises the stop more finely).
constexpr double kStopBound = 0.03;

/// Records the largest tracking error during the pass for the clearance check.
void notePass(const Pass & p, double period_s, const std::string & settings = "rover")
{
  double & m = passTrackingError()[{settings, period_s}];
  m = std::max(m, p.max_track_pass);
}

/// Checks of a pass past a box: reached the goal within version 1's stop error, never
/// touched, out only as far as the band needs, inside the road, back in the lane.
void expectPass(const Pass & p, double first_band_free)
{
  EXPECT_TRUE(p.r.finished);
  EXPECT_GT(p.min_body_clearance, 0.0);
  EXPECT_EQ(p.circle_hits, 0);
  EXPECT_LE(p.max_d, first_band_free + 0.05);
  EXPECT_LE(p.max_corner, kOncomingEdgeFace);
  EXPECT_FALSE(std::isnan(p.back_from_box));
  EXPECT_GE(p.borrow_starts, 1);
  EXPECT_EQ(p.borrow_starts, p.backs);
  EXPECT_LE(std::fabs(p.r.stop_along), kStopBound);
  EXPECT_LE(std::fabs(p.r.stop_lateral), 0.03);
  expectSafeCommands(p);
}

}  // namespace

// No obstacle, borrowing on (the hall's zones): every plan ends on the lane centre and the
// lane deviation equals version 1's.
TEST(LaneBorrow, FreeLanesDriveAsVersionOne)
{
  struct Config
  {
    std::string label;
    SimConfig cfg;
  };
  std::vector<Config> configs;
  for (unsigned seed : {1u, 2u, 3u}) {
    SimConfig ideal;
    ideal.seed = seed;
    configs.push_back({"ideal model seed " + std::to_string(seed), ideal});
  }
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u}) {
      configs.push_back({"measured plant " + periodLabel(period, seed),
          measuredPlant(seed, period)});
    }
  }
  for (const auto & sc : freeLaneScenarios()) {
    for (const auto & c : configs) {
      const Pass v1 = drive(sc, c.cfg, World{});
      const Pass b = drive(sc, withBorrow(c.cfg), World{});
      const double diff = std::max({std::fabs(b.r.straight.p95 - v1.r.straight.p95),
          std::fabs(b.r.straight.max - v1.r.straight.max),
          std::fabs(b.r.turn.p95 - v1.r.turn.p95), std::fabs(b.r.all.max - v1.r.all.max),
          std::fabs(b.r.stop_along - v1.r.stop_along),
          std::fabs(b.r.stop_lateral - v1.r.stop_lateral)});
      std::printf("[free] %-18s %-32s all max %.1f / %.1f cm, largest difference %.3f mm, %d "
        "plans, d_end != 0 in %d, borrows %d\n", sc.name.c_str(), c.label.c_str(),
        100 * v1.r.all.max, 100 * b.r.all.max, 1000 * diff, b.replans, b.nonzero_d_end,
        b.borrow_starts);
      SCOPED_TRACE(sc.name + ", " + c.label);
      EXPECT_TRUE(b.r.finished);
      EXPECT_EQ(b.nonzero_d_end, 0);
      EXPECT_EQ(b.borrow_starts, 0);
      EXPECT_LE(diff, 0.001);
    }
  }
}

// A 0.20 m box centred in the own lane on a half circle.
TEST(LaneBorrow, PassesABoxOnAHalfCircle)
{
  const Scenario sc = halfCircle();
  World world;
  world.boxes.push_back(obstacles::box(2.5 + 2.2, 0.0, M_PI / 2.0, 0.2, 0.2));
  const double first_free = firstFreeOffset(sc.route, world, kArcBoxS);
  const double first_band_free = firstFreeOffset(sc.route, world, kArcBoxS,
      obstacles::kRobotRadius + kClearance);
  std::printf("[arc] first free offset beside the box: %.2f m, with the band %.2f m\n",
    first_free, first_band_free);
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass v1 = drive(sc, measuredPlant(seed, period), World{});
      const Pass p = drive(sc, withBorrow(measuredPlant(seed, period)), world, kArcBoxS + 0.1);
      printPass("[arc] " + periodLabel(period, seed), p);
      std::printf("      version 1 without the box: stop %+.1f/%+.1f cm\n", 100 * v1.r.stop_along,
        100 * v1.r.stop_lateral);
      SCOPED_TRACE(periodLabel(period, seed));
      notePass(p, period);
      expectPass(p, first_band_free);
    }
  }
}

// The same on a long synthetic straight.
TEST(LaneBorrow, PassesABoxOnAStraight)
{
  const Scenario sc = straight(10.0);
  World world;
  world.boxes.push_back(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
  const double first_free = firstFreeOffset(sc.route, world, 5.0);
  const double first_band_free = firstFreeOffset(sc.route, world, 5.0,
      obstacles::kRobotRadius + kClearance);
  std::printf("[straight] first free offset beside the box: %.2f m, with the band %.2f m\n",
    first_free, first_band_free);
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass v1 = drive(sc, measuredPlant(seed, period), World{});
      const Pass p = drive(sc, withBorrow(measuredPlant(seed, period), {}), world, 5.1);
      printPass("[straight] " + periodLabel(period, seed), p);
      std::printf("      version 1 without the box: stop %+.1f/%+.1f cm\n", 100 * v1.r.stop_along,
        100 * v1.r.stop_lateral);
      SCOPED_TRACE(periodLabel(period, seed));
      notePass(p, period);
      expectPass(p, first_band_free);
    }
  }
}

namespace
{

/// A box beside the lane's right edge on a straight with its centre at lane_y; the box's left
/// face at face_y. Prints the first offsets free of the circle and of the band.
struct BesideCase
{
  Scenario sc;
  World world;
  double first_free{0.0};
  double first_band_free{0.0};
};

BesideCase besideTheLane(const std::string & label, double lane_y, double face_y)
{
  BesideCase c;
  c.sc = straight(10.0, lane_y);
  c.world.boxes.push_back(obstacles::box(5.0, face_y - 0.1, 0.0, 0.2, 0.2));
  c.first_free = firstFreeOffset(c.sc.route, c.world, 5.0);
  c.first_band_free = firstFreeOffset(c.sc.route, c.world, 5.0,
      obstacles::kRobotRadius + kClearance);
  std::printf("[%s] lane centre y %+.2f m, box face %.2f m right of it: first free offset "
    "%.2f m, with the band %.2f m\n", label.c_str(), lane_y, lane_y - face_y, c.first_free,
    c.first_band_free);
  return c;
}

}  // namespace

// A box beside the own lane's right edge line that the circle reaches on the lane centre, where
// an offset inside the own lane keeps the band free: passed in the lane, no borrow.
TEST(LaneBorrow, PassesABoxBesideTheLaneWithinTheLane)
{
  // The lethal cells 0.21 m right of the lane centre: the circle touches them from the centre,
  // the band is free 0.05 m left of it.
  const BesideCase c = besideTheLane("beside", 0.01, -0.21);
  ASSERT_DOUBLE_EQ(c.first_free, 0.05);
  ASSERT_DOUBLE_EQ(c.first_band_free, 0.05);
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass p = drive(c.sc, withBorrow(measuredPlant(seed, period), {}), c.world, 5.1);
      printPass("[beside] " + periodLabel(period, seed), p);
      SCOPED_TRACE(periodLabel(period, seed));
      notePass(p, period);
      EXPECT_TRUE(p.r.finished);
      EXPECT_GT(p.max_d, 0.02);   // it did move away from the box
      EXPECT_LE(p.max_d, kOwnLaneBase);
      EXPECT_LE(p.max_corner, kCentreLineFace);
      EXPECT_EQ(p.borrow_starts, 0);
      EXPECT_EQ(p.circle_hits, 0);
      EXPECT_GT(p.min_body_clearance, 0.0);
      expectSafeCommands(p);
    }
  }
}

// The same box further into the lane: every offset inside the own lane touches it, so the lane
// is blocked; after the confirmation the rover passes just outside its lane, where the band is
// free.
TEST(LaneBorrow, BorrowsWhenTheLaneLeavesNoRoomBesideABox)
{
  // The lethal cells 0.16 m right of the lane centre.
  const BesideCase c = besideTheLane("beside, borrow", 0.01, -0.16);
  ASSERT_GT(c.first_free, kOwnLaneBase);
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass p = drive(c.sc, withBorrow(measuredPlant(seed, period), {}), c.world, 5.1);
      printPass("[beside, borrow] " + periodLabel(period, seed), p);
      std::printf("      blocked for %.2f s before the borrow\n", p.max_blocked_for);
      SCOPED_TRACE(periodLabel(period, seed));
      notePass(p, period);
      EXPECT_GE(p.max_blocked_for, LaneBorrowParams{}.confirm_s - 1e-6);
      expectPass(p, c.first_band_free);
    }
  }
}

// Between the two: an offset inside the own lane is free of contact but only inside the band,
// and none is free of the band. The lane is not blocked (no own-lane candidate in contact), so
// there is no borrow: the rover passes in its lane on the offset with the fewest poses in the
// band, closer to the box than the clearance. Documents what happens.
TEST(LaneBorrow, PassesInItsLaneInsideTheBandWhenTheLaneIsNotBlocked)
{
  // The lethal cells 0.18 m right of the lane centre: the circle is free 0.05 m left of the
  // centre, by 0.01 m.
  const BesideCase c = besideTheLane("inside the band", 0.03, -0.18);
  ASSERT_DOUBLE_EQ(c.first_free, 0.05);
  ASSERT_GT(c.first_band_free, kOwnLaneBase);
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass p = drive(c.sc, withBorrow(measuredPlant(seed, period), {}), c.world, 5.1);
      printPass("[inside the band] " + periodLabel(period, seed), p);
      SCOPED_TRACE(periodLabel(period, seed));
      notePass(p, period);
      EXPECT_TRUE(p.r.finished);
      EXPECT_EQ(p.borrow_starts, 0);
      EXPECT_LE(p.max_corner, kCentreLineFace);
      EXPECT_GT(p.min_body_clearance, 0.0);
      expectSafeCommands(p);
    }
  }
}

/// Checks of a stop before a box against version 1 on the same box: neither touches the box
/// (costmap circle and body), the body never left the own lane, no borrow, and the stop is
/// where version 1 stops, within the travel of one control cycle at the lowest speed plus 1 cm
/// (the stop is quantised by the cycle). That comparison stays because lane borrowing changes
/// the approach (the speed cap while the lane is blocked, the road check of the fallback plan)
/// and must not move the stop. grid: more room where the two runs plan from different stations
/// (the first contact is found on the check grid from the plan's start station).
void expectStop(
  const Pass & p, const Pass & v1, double period_s, double v_min = 0.30, double grid = 0.0)
{
  EXPECT_FALSE(p.r.finished);
  EXPECT_EQ(p.circle_hits, 0);
  EXPECT_GT(p.min_body_clearance, 0.0);
  EXPECT_EQ(v1.circle_hits, 0);
  EXPECT_GT(v1.min_body_clearance, 0.0);
  EXPECT_LE(p.max_d, kOwnLaneBase);
  EXPECT_LE(p.max_corner, kCentreLineFace);
  EXPECT_EQ(p.borrow_starts, 0);
  EXPECT_NEAR(p.end_s, v1.end_s, grid + v_min * period_s + 0.01);
  expectSafeCommands(p);
}

/// Off the road: a body corner beyond the inner face of the oncoming lane's edge line or of
/// the own lane's edge line.
bool offRoad(const Pass & p)
{
  return p.max_corner > kOncomingEdgeFace || p.min_corner < -kCentreLineFace;
}

/// The costmap circle or the body touched a box.
bool touches(const Pass & p)
{
  return p.circle_hits > 0 || p.min_body_clearance <= 0.0;
}

/// A 0.20 m box on the lane centre of a 10 m straight (near face at x 4.9) that appears when
/// base_link is gap metres before its near face, for every gap from gap_from to gap_to (0.05 m
/// apart), control period and seed; each with lane borrowing and with version 1 alone (the
/// plain stop in the lane). Checks: no run leaves the road, none touches the box where version
/// 1 alone does not, no command reverses, crawls or exceeds the curvature limit.
void lateBoxSweep(
  const std::string & label, const std::function<SimConfig(unsigned, double)> & config,
  double gap_from, double gap_to, const std::vector<unsigned> & seeds)
{
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  int gaps = static_cast<int>(std::round((gap_to - gap_from) / 0.05));
  for (int g = 0; g <= gaps; ++g) {
    const double gap = gap_from + 0.05 * g;
    int pass = 0;
    int stop = 0;
    int borrow_stop = 0;
    int off = 0;
    int touch = 0;
    int touch_v1 = 0;
    double corner_max = -1e9;
    double body_min = 1e9;
    double k_max = 0.0;
    int held_kept = 0;
    int held_stops = 0;
    for (const double period : kPeriods) {
      for (const unsigned seed : seeds) {
        World world;
        world.late_box = obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2);
        world.appear_at_s = 4.9 - gap;
        const SimConfig base = config(seed, period);
        const Pass v1 = drive(sc, base, world);
        const Pass p = drive(sc, withBorrow(base, {}), world, 5.1);
        if (p.r.finished) {
          ++pass;
        } else if (p.borrow_starts > 0) {
          ++borrow_stop;
        } else {
          ++stop;
        }
        off += offRoad(p) ? 1 : 0;
        touch += touches(p) ? 1 : 0;
        touch_v1 += touches(v1) ? 1 : 0;
        corner_max = std::max(corner_max, p.max_corner);
        body_min = std::min(body_min, p.min_body_clearance);
        k_max = std::max(k_max, p.r.max_cmd_curvature);
        held_kept += p.held_kept;
        held_stops += p.held_stops;
        char trace[96];
        std::snprintf(trace, sizeof(trace), "%s late box gap %.2f m, %s", label.c_str(), gap,
          periodLabel(period, seed).c_str());
        // One line per run, to compare runs between versions of the planner.
        std::printf("[late run] %s: %s, end s %.3f, d max %+.3f, corners %+.3f .. %+.3f, body "
          "%s, circle %s (%d hits), borrows %d/%d, band counts %d, held %d/%d, ways back "
          "refused %d\n", trace, p.r.finished ? "goal" : "STOP", p.end_s, p.max_d, p.min_corner,
          p.max_corner, clearanceText(p.min_body_clearance).c_str(),
          clearanceText(p.min_circle_clearance).c_str(), p.circle_hits, p.borrow_starts, p.backs,
          p.band_counted, p.held_kept, p.held_stops, p.way_back_refusals);
        SCOPED_TRACE(trace);
        if (offRoad(p) || (touches(p) && !touches(v1))) {
          printPass(std::string("[late] ") + trace, p);
        }
        EXPECT_FALSE(offRoad(p));
        if (!touches(v1)) {
          EXPECT_FALSE(touches(p));
        }
        expectSafeCommands(p);
      }
    }
    std::printf("[late] %s gap %.2f m: pass %d, stop %d, stop after a borrow start %d | off the "
      "road %d | touching %d (version 1 alone %d) | corners up to %+.3f m, body clearance "
      "%s, |k| max %.2f | held trajectory kept in %d plans, stopped on in %d\n", label.c_str(),
      gap, pass, stop, borrow_stop, off, touch, touch_v1, corner_max,
      clearanceText(body_min).c_str(), k_max, held_kept, held_stops);
  }
}

/// Version 1's stop for the log.
void printVersionOneStop(const Pass & v1)
{
  std::printf("      version 1: end s %.3f, body clearance %.3f m, circle clearance %+.3f m (%d "
    "hits)\n", v1.end_s, v1.min_body_clearance, v1.min_circle_clearance, v1.circle_hits);
}

// Both lanes blocked: stops before the boxes as version 1, never moves out.
TEST(LaneBorrow, BothLanesBlockedStopsAsVersionOne)
{
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  World world;
  world.boxes.push_back(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
  world.boxes.push_back(obstacles::box(5.0, 0.4, 0.0, 0.2, 0.2));
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass v1 = drive(sc, measuredPlant(seed, period), world);
      const Pass p = drive(sc, withBorrow(measuredPlant(seed, period), {}), world);
      printPass("[blocked] " + periodLabel(period, seed), p);
      printVersionOneStop(v1);
      SCOPED_TRACE(periodLabel(period, seed));
      expectStop(p, v1, period);
    }
  }
}

// A box inside a junction zone (J1 on the loop): no borrowing there, stops before it.
TEST(LaneBorrow, NoPassInsideAJunctionZone)
{
  Scenario sc;
  sc.name = "J1";
  sc.route = hall::route({"loop/F0", "loop/F1", "loop/F2"});
  sc.t_max = 50.0;
  World world;
  world.boxes.push_back(obstacles::box(1.0, -2.2, 0.0, 0.2, 0.2));
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass v1 = drive(sc, measuredPlant(seed, period), world);
      const Pass p = drive(sc, withBorrow(measuredPlant(seed, period)), world);
      printPass("[junction] " + periodLabel(period, seed), p);
      printVersionOneStop(v1);
      SCOPED_TRACE(periodLabel(period, seed));
      expectStop(p, v1, period);
    }
  }
}

// A box within the last 1.0 m before the path end: stops.
TEST(LaneBorrow, NoPassNearThePathEnd)
{
  Scenario sc = straight(8.0);
  sc.t_max = 50.0;
  World world;
  world.boxes.push_back(obstacles::box(7.5, 0.0, 0.0, 0.2, 0.2));
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass v1 = drive(sc, measuredPlant(seed, period), world);
      const Pass p = drive(sc, withBorrow(measuredPlant(seed, period), {}), world);
      printPass("[end] " + periodLabel(period, seed), p);
      printVersionOneStop(v1);
      SCOPED_TRACE(periodLabel(period, seed));
      expectStop(p, v1, period);
    }
  }
}

// A box that appears closer than a pass needs (base_link 0.6 m before its near face):
// stops, no command beyond the curvature limit.
TEST(LaneBorrow, BoxAppearingTooCloseStops)
{
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  World world;
  world.late_box = obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2);
  world.appear_at_s = 4.9 - 0.6;
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass v1 = drive(sc, measuredPlant(seed, period), world);
      const Pass p = drive(sc, withBorrow(measuredPlant(seed, period), {}), world);
      printPass("[appears] " + periodLabel(period, seed), p);
      printVersionOneStop(v1);
      SCOPED_TRACE(periodLabel(period, seed));
      expectStop(p, v1, period);
    }
  }
}

// Boxes that appear late, from 0.5 m to 2.0 m before base_link, at the rover's settings: a
// pass, or a stop in the lane, never off the road and never touching where the plain stop in
// the lane does not. Where a box appears, a borrow is confirmed 1.0 s later (0.3 m on); from
// there a move out within move_out_curvature_share of the curvature limit fits, or the rover
// stops in its lane. Moves out at the full limit, and the plan on the own end offsets after
// them, took the rover off the road here (see the design's findings).
TEST(LaneBorrow, LateBoxesNeverLeaveTheRoad)
{
  lateBoxSweep("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    0.50, 2.00, {1u, 2u});
}

// Boxes longer than the checked length (2.0 m), and boxes before a junction zone. A move out
// needs room to come back before a zone, as far beyond the checked length as the move out
// takes; what lies beyond the checked length is not known. The 0.2 m box ending 0.8 m before
// the zone leaves no room to come back: the rover stops before it in its lane, as version 1.
// The other two document what happens (the 2.8 m box reaches beyond the checked length when the
// move out starts, so the rover ends beside it in the oncoming lane, before the zone); their
// checks are only that nothing is touched, the body stays on the road and no command reverses
// or exceeds the curvature limit.
TEST(LaneBorrow, LongBoxesAndBoxesBeforeAZone)
{
  // A zone across both lanes like a junction's, x 9.0 to 10.8.
  const std::vector<std::vector<Point2>> zone = {{{9.0, -0.4}, {10.8, -0.4}, {10.8, 0.4},
    {9.0, 0.4}}};
  struct Case
  {
    std::string label;
    obstacles::Rect box;
    double far_x;
    bool with_zone;
    bool stops_as_version_one;
  };
  const std::vector<Case> cases = {
    {"3.0 m box, free road", obstacles::box(6.5, 0.0, 0.0, 3.0, 0.2), 8.0, false, false},
    {"2.8 m box ending 0.2 m before a zone", obstacles::box(7.4, 0.0, 0.0, 2.8, 0.2), 8.8, true,
      false},
    {"0.2 m box ending 0.8 m before a zone", obstacles::box(8.1, 0.0, 0.0, 0.2, 0.2), 8.2, true,
      true},
  };
  Scenario sc = straight(16.0);
  sc.t_max = 80.0;
  for (const auto & c : cases) {
    for (const double period : kPeriods) {
      World world;
      world.boxes.push_back(c.box);
      const Pass p = drive(sc, withBorrow(measuredPlant(1, period), c.with_zone ? zone :
        std::vector<std::vector<Point2>>{}), world, c.far_x);
      printPass("[long] " + c.label + ", " + periodLabel(period, 1), p);
      std::printf("       stopped at x %.2f m, %.3f m left of the lane centre (body corners up "
        "to %.3f m)\n", p.end.x, p.end.y, p.max_corner);
      SCOPED_TRACE(c.label + ", " + periodLabel(period, 1));
      if (c.stops_as_version_one) {
        const Pass v1 = drive(sc, measuredPlant(1, period), world);
        printVersionOneStop(v1);
        expectStop(p, v1, period);
      } else {
        EXPECT_GT(p.min_body_clearance, 0.0);
      }
      EXPECT_LE(p.max_corner, kOncomingEdgeFace);
      expectSafeCommands(p);
    }
  }
}

// A second box appears in the oncoming lane while the rover moves out around a box in its lane,
// its near face 0.3 m or 0.8 m beyond the first box's far face. Whenever no candidate is valid
// the held trajectory runs into the second box, and the rover stops on it before that box.
// (1) 0.3 m: no way back ever fits between the boxes; the rover stands in the oncoming lane past
// the first box, before the second, and with no reverse it stays there. (2) 0.8 m: a way back
// that fits within the curvature limit but only inside the band is refused; the rover slows
// on the held trajectory until, further on and slower, a way back that keeps the band free
// fits, and takes it. In both, neither box is touched (costmap circle and body) and the body
// stays on the road.
TEST(LaneBorrow, BoxAheadInTheOncomingLaneDuringABorrow)
{
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  for (const double gap : {0.3, 0.8}) {
    for (const double period : kPeriods) {
      for (const unsigned seed : {1u, 2u}) {
        World world;
        world.boxes.push_back(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
        world.late_box = obstacles::box(5.2 + gap, 0.4, 0.0, 0.2, 0.2);
        world.appear_at_s = 4.3;
        const Pass p = drive(sc, withBorrow(measuredPlant(seed, period), {}), world);
        char label[64];
        std::snprintf(label, sizeof(label), "[both during] %.1f m, %s", gap,
          periodLabel(period, seed).c_str());
        printPass(label, p);
        std::printf("      held trajectory kept in %d plans, stopped on in %d; ways back refused "
          "for the band %d; ", p.held_kept, p.held_stops, p.way_back_refusals);
        if (p.stood_in_borrow_s > 0.0) {
          std::printf("stood %.2f s during the borrow, first at x %.2f m, %.3f m left of the lane "
            "centre (body %s, circle %s from the boxes while standing)\n", p.stood_in_borrow_s,
            p.stand_x, p.stand_y, clearanceText(p.stand_body).c_str(),
            clearanceText(p.stand_circle).c_str());
        } else {
          std::printf("never stood still during the borrow\n");
        }
        SCOPED_TRACE(label);
        EXPECT_EQ(p.borrow_starts, 1);
        EXPECT_GT(p.held_stops, 0);
        EXPECT_EQ(p.circle_hits, 0);
        EXPECT_GT(p.min_body_clearance, 0.0);
        EXPECT_FALSE(offRoad(p));
        expectSafeCommands(p);
        if (gap < 0.5) {
          EXPECT_FALSE(p.r.finished);
          EXPECT_GT(p.end.y, kOwnLaneBase);
          EXPECT_GT(p.stood_in_borrow_s, 0.0);
        } else {
          EXPECT_GT(p.way_back_refusals, 0);
          EXPECT_TRUE(p.r.finished);
        }
      }
    }
  }
}

// A rover whose footprint already touches a lethal cell (one beside it, inside the costmap
// circle but clear of the body) is held by version 1's obstacle stop: every candidate starts in
// contact, none is free, and the stop is where the rover stands, also once a borrow is allowed.
// No special rule: Nav2's progress checker ends the attempt and the lane tree's recovery takes
// over (not part of this model). Documents what happens.
TEST(LaneBorrow, FootprintAlreadyInContactStaysStopped)
{
  Scenario sc = straight(8.0);
  sc.t_max = 15.0;
  World world;
  // The cell x 0.00..0.05, y -0.20..-0.15: 0.15 m from base_link at the start.
  world.boxes.push_back(obstacles::box(0.025, -0.175, 0.0, 0.04, 0.04));
  for (const double period : kPeriods) {
    const Pass p = drive(sc, withBorrow(measuredPlant(1, period), {}), world);
    printPass("[in contact] " + periodLabel(period, 1), p);
    std::printf("      largest speed command %.2f m/s, own lane blocked for up to %.2f s\n",
      p.max_cmd_v, p.max_blocked_for);
    SCOPED_TRACE(periodLabel(period, 1));
    EXPECT_FALSE(p.r.finished);
    EXPECT_DOUBLE_EQ(p.max_cmd_v, 0.0);
    EXPECT_LT(p.end_s, 0.01);
    EXPECT_EQ(p.borrow_starts, 0);
    EXPECT_GT(p.min_body_clearance, 0.0);
    expectSafeCommands(p);
  }
}

/// CPU time of this thread in microseconds (wall time on a loaded machine includes waiting).
double threadCpuUs()
{
  timespec ts{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return 1e6 * static_cast<double>(ts.tv_sec) + 1e-3 * static_cast<double>(ts.tv_nsec);
}

// A cell in the costmap for less than borrow_confirm_s (a phantom of the scan) never moves the
// rover out of its lane: at most it brakes as version 1 would, and drives on once it is gone.
TEST(LaneBorrow, ShortLivedCellNeverMovesTheRoverOut)
{
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u}) {
      for (const double life : {0.3, 0.6, 0.95}) {
        World world;
        // On the lane centre about 1.8 m ahead of the rover when it appears.
        world.timed.push_back({obstacles::box(3.0, 0.0, 0.0, 0.2, 0.2), 4.0, 4.0 + life});
        const Pass p = drive(straight(8.0), withBorrow(measuredPlant(seed, period), {}), world);
        char label[64];
        std::snprintf(label, sizeof(label), "[phantom %.2f s] %s", life,
          periodLabel(period, seed).c_str());
        printPass(label, p);
        SCOPED_TRACE(label);
        EXPECT_TRUE(p.r.finished);
        EXPECT_EQ(p.borrow_starts, 0);
        EXPECT_LE(p.max_d, kOwnLaneBase);
        EXPECT_LE(p.max_corner, kCentreLineFace);
        EXPECT_LT(p.max_blocked_for, 1.0);
        expectSafeCommands(p);
      }
    }
  }
}

// A cell that jumps between two stations from one plan to the next by more than
// borrow_confirm_station_tolerance_m never starts a borrow (it is gone after 12 s, then the
// rover drives on); one that jumps by less does, after borrow_confirm_s.
TEST(LaneBorrow, JumpingCellNeverStartsABorrow)
{
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u}) {
      for (const double jump : {0.30, 0.10}) {
        World world;
        world.jumping = {obstacles::box(3.0, 0.0, 0.0, 0.2, 0.2),
          obstacles::box(3.0 + jump, 0.0, 0.0, 0.2, 0.2)};
        world.jump_until = 12.0;
        const Pass p = drive(straight(8.0), withBorrow(measuredPlant(seed, period), {}), world,
            3.1 + jump);
        char label[64];
        std::snprintf(label, sizeof(label), "[jumping %.2f m] %s", jump,
          periodLabel(period, seed).c_str());
        printPass(label, p);
        SCOPED_TRACE(label);
        if (jump > 0.15) {
          EXPECT_EQ(p.borrow_starts, 0);
          EXPECT_LE(p.max_d, kOwnLaneBase);
          EXPECT_LE(p.max_corner, kCentreLineFace);
        } else {
          EXPECT_GE(p.borrow_starts, 1);
        }
        EXPECT_TRUE(p.r.finished);
        expectSafeCommands(p);
      }
    }
  }
}

namespace
{

/// The simulator's limits after its speed calibration: up to 2.0 m/s,
/// acceleration and deceleration 3.0 m/s^2, lateral 1.0 m/s^2.
SimConfig simulatorLimits(SimConfig c)
{
  SpeedProfileParams & sp = c.controller.planner.speed;
  sp.v_max = 2.0;
  sp.v_min = 0.30;
  sp.accel_max = 3.0;
  sp.decel_max = 3.0;
  sp.lateral_accel_max = 1.0;
  sp.max_length_m = sp.v_max * c.controller.planner.horizon_max_s + 1.0;
  return c;
}

/// A straight reference line of 12 m along x, the hall's lane corridor on it (no zones) and a
/// planner with these parameters.
struct PlannerBench
{
  ReferenceLine ref;
  LaneCorridor corridor;
  FrenetPlanner planner;
  obstacles::Grid grid{-1.0, -2.0, 13.0, 2.0};
  CollisionFn circle;
  CollisionFn band;

  explicit PlannerBench(const SimConfig & cfg, double lane_y = 0.0)
  : planner(cfg.controller.planner)
  {
    std::vector<Point2> pts;
    for (int i = 0; i <= 240; ++i) {
      pts.push_back({0.05 * i, lane_y});
    }
    EXPECT_EQ(ref.build(pts, ReferenceLineParams{}), "");
    corridor.build(ref, cfg.controller.borrow, true);
    const double band_radius = obstacles::kRobotRadius + cfg.controller.borrow.pass_clearance_m;
    circle = [this](double x, double y, double) {return grid.circleHits(x, y);};
    band = [this, band_radius](double x, double y, double) {
        return grid.circleHits(x, y, band_radius);
      };
  }
};

}  // namespace

// While the own lane is blocked, the stop's speed profile comes down to borrow_max_speed_mps at
// the deceleration limit from the first blocked plan on (here from the simulator's 2.0 m/s), so
// a pass can start at that speed once the block is confirmed. The stop itself stays version 1's.
TEST(LaneBorrow, BlockedLaneSlowsToTheBorrowSpeed)
{
  const SimConfig cfg = withBorrow(simulatorLimits(measuredPlant(1, 0.1)), {});
  PlannerBench b(cfg);
  FrenetState start;
  start.s = 1.0;
  start.v = 2.0;
  // The box's near face 2.0 m ahead of base_link: first contact 1.78 m ahead, in the window.
  b.grid.add(obstacles::box(start.s + 2.1, 0.0, 0.0, 0.2, 0.2));
  PlanStats st;
  const Trajectory t = b.planner.plan(b.ref, start, 2.0, b.ref.length(), b.circle, &st,
      &b.corridor, false, b.band);
  const Trajectory v1 = b.planner.plan(b.ref, start, 2.0, b.ref.length(), b.circle);
  ASSERT_TRUE(st.own_lane_blocked);
  ASSERT_TRUE(t.obstacle_stop);
  ASSERT_TRUE(v1.obstacle_stop);
  EXPECT_NEAR(t.profile.sStop(), v1.profile.sStop(), 1e-9);
  // On the profile's grid (0.05 m from the start here; between its points v^2 is linear).
  const double dec = cfg.controller.planner.speed.decel_max;
  double worst = -1e9;
  for (int k = 0; start.s + 0.05 * k < t.profile.sStop() - 1e-9; ++k) {
    const double x = 0.05 * k;
    const double bound = std::max(0.30, std::sqrt(std::max(0.0,
        start.v * start.v - 2.0 * dec * x)));
    worst = std::max(worst, t.profile.speedAt(start.s + x) - bound);
  }
  std::printf("[slow early] at 0.5 m: %.2f m/s, version 1 %.2f m/s; at 1.0 m: %.2f / %.2f m/s; "
    "stop at %.2f m ahead; largest excess over the braking curve %.4f m/s\n",
    t.profile.speedAt(start.s + 0.5), v1.profile.speedAt(start.s + 0.5),
    t.profile.speedAt(start.s + 1.0), v1.profile.speedAt(start.s + 1.0),
    t.profile.sStop() - start.s, worst);
  EXPECT_LE(worst, 1e-6);
  EXPECT_NEAR(t.profile.speedAt(start.s + 1.0), 0.30, 1e-6);
  EXPECT_GT(v1.profile.speedAt(start.s + 1.0), 1.0);
}

// The band ranks the candidates free of contact: lethal cells beside the lane that the 0.22 m
// circle clears on the lane centre (by 0.01 m) but the band does not move the plan to the next
// end offset that keeps the band free, +0.05 m inside the own lane; without the band the lane
// centre wins (the smallest end offset).
TEST(LaneBorrow, BandRanksTheCandidatesFreeOfContact)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  // Lane centre at y 0.03, the cells' left edge at y -0.20.
  PlannerBench b(cfg, 0.03);
  b.grid.add(obstacles::box(5.0, -0.31, 0.0, 0.2, 0.2));
  FrenetState start;
  start.s = 3.0;
  start.v = 0.30;
  PlanStats with_band;
  PlanStats without;
  const Trajectory t = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.circle, &with_band,
      &b.corridor, false, b.band);
  const Trajectory u = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.circle, &without,
      &b.corridor, false);
  std::printf("[band] with the band: d_end %+.2f m (%d band checks, counted %d); without: "
    "d_end %+.2f m\n", t.d_end, with_band.band_checks, with_band.band_counted, u.d_end);
  EXPECT_NEAR(t.d_end, 0.05, 1e-9);
  EXPECT_FALSE(with_band.band_counted);
  EXPECT_GT(with_band.band_checks, 0);
  EXPECT_NEAR(u.d_end, 0.0, 1e-9);
  EXPECT_FALSE(t.obstacle_stop);
  EXPECT_FALSE(u.obstacle_stop);
}

// During a borrow the way back into the own lane keeps the band free. A rover in the oncoming
// lane (base_link 0.35 m left of its lane centre, borrowing, nothing in contact anywhere), with
// a band given as a function of the pose: where every way back reaches the band (any pose less
// than 0.18 m left of the lane centre counts as inside it) every way back is refused and the
// plan stays outside the own lane, on the first offset clear of the band; where only the lane
// centre and the offset away from the oncoming lane reach it (less than 0.03 m left), the way
// back to +0.05 m is taken; without a band, the way back to the lane centre. The same band with
// the rover in its own lane and no borrow refuses nothing: every candidate has band poses, and
// the one with the fewest is taken, as for every candidate but the way back.
TEST(LaneBorrow, WayBackDuringABorrowKeepsTheBandFree)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  PlannerBench b(cfg);
  const auto band_below = [](double y_max) {
      return CollisionFn([y_max](double, double y, double) {return y < y_max;});
    };
  FrenetState out_lane;
  out_lane.s = 1.0;
  out_lane.d = 0.35;
  out_lane.v = 0.30;
  FrenetState own;
  own.s = 1.0;
  own.v = 0.30;
  PlanStats all_in;
  PlanStats centre_in;
  PlanStats no_band;
  PlanStats in_lane;
  const Trajectory t_all = b.planner.plan(b.ref, out_lane, 0.30, b.ref.length(), b.circle,
      &all_in, &b.corridor, true, band_below(0.18));
  const Trajectory t_centre = b.planner.plan(b.ref, out_lane, 0.30, b.ref.length(), b.circle,
      &centre_in, &b.corridor, true, band_below(0.03));
  const Trajectory t_none = b.planner.plan(b.ref, out_lane, 0.30, b.ref.length(), b.circle,
      &no_band, &b.corridor, true);
  const Trajectory t_own = b.planner.plan(b.ref, own, 0.30, b.ref.length(), b.circle, &in_lane,
      &b.corridor, false, band_below(0.18));
  std::printf("[way back] band below 0.18 m: d_end %+.2f m (%d refused); below 0.03 m: d_end "
    "%+.2f m (%d refused); no band: d_end %+.2f m; in its own lane, band below 0.18 m: d_end "
    "%+.2f m (%d refused, band counted %d)\n", t_all.d_end, all_in.way_back_band_refusals,
    t_centre.d_end, centre_in.way_back_band_refusals, t_none.d_end, t_own.d_end,
    in_lane.way_back_band_refusals, in_lane.band_counted);
  EXPECT_GT(all_in.way_back_band_refusals, 0);
  EXPECT_NEAR(t_all.d_end, 0.20, 1e-9);
  EXPECT_FALSE(t_all.obstacle_stop);
  EXPECT_FALSE(all_in.own_offsets_only);
  EXPECT_GT(centre_in.way_back_band_refusals, 0);
  EXPECT_NEAR(t_centre.d_end, 0.05, 1e-9);
  EXPECT_FALSE(centre_in.band_counted);
  EXPECT_EQ(no_band.way_back_band_refusals, 0);
  EXPECT_NEAR(t_none.d_end, 0.0, 1e-9);
  EXPECT_EQ(in_lane.way_back_band_refusals, 0);
  EXPECT_TRUE(in_lane.band_counted);
  EXPECT_NEAR(t_own.d_end, 0.0, 1e-9);
}

// The road check of the plan on the own end offsets: a rover outside its lane without
// a borrow (pushed towards the own lane's edge line, heading out of the road, its front corner
// already 0.03 m beyond the corridor) is planned on the own end offsets with the corridor as
// the road. Every candidate first goes further out, so none is taken as it is: the rover stops
// where it stands, as before an obstacle within the margin, and the stop is one for the road's
// edge, which does not count as a blocked own lane. Version 1's plan from the same state (no
// corridor) goes further out and has no stop.
TEST(LaneBorrow, FallbackStopsBeforeTheRoadsEdge)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  PlannerBench b(cfg);
  FrenetState start;
  start.s = 1.0;
  start.d = -0.06;
  start.dd = -0.25;
  start.v = 0.30;
  const double at_start = b.corridor.excess(b.ref, start.s, start.d, start.dd, true);
  ASSERT_GT(at_start, 0.02);
  ASSERT_LT(at_start, 0.05);
  PlanStats st;
  const Trajectory t = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.circle, &st,
      &b.corridor, false, b.band);
  const Trajectory v1 = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.circle);
  const double check_to = start.s + cfg.controller.planner.collision_check_length_m;
  double v1_out = 0.0;
  for (double s = start.s; s <= check_to + 1e-9; s += 0.05) {
    v1_out = std::max(v1_out, b.corridor.excess(b.ref, s, v1.d(s), v1.dd(s), true));
  }
  std::printf("[road] start %.3f m out of the corridor: road stop %d at s %.2f (stop at %.2f, "
    "own lane blocked %d); version 1: obstacle stop %d, up to %.3f m out\n", at_start,
    t.road_stop, t.s_collision, t.profile.sStop(), st.own_lane_blocked, v1.obstacle_stop, v1_out);
  EXPECT_TRUE(st.own_offsets_only);
  EXPECT_TRUE(t.obstacle_stop);
  EXPECT_TRUE(t.road_stop);
  EXPECT_FALSE(st.own_lane_blocked);
  EXPECT_NEAR(t.profile.sStop(), start.s, 1e-9);
  EXPECT_FALSE(v1.obstacle_stop);
  EXPECT_GT(v1_out, at_start + 0.01);
}

// From standstill (the rover held at its obstacle stop, or after the lane tree's back-up), how
// far before the box's near face base_link must be for a move out within the share of the
// curvature limit, at the rover's settings, with the borrow allowed. At the obstacle stop
// (obstacle_stop_margin_m before the costmap circle's contact) none fits, so a held rover never
// gets a pass plan there; after back-ups of 0.30 m the result is printed.
TEST(LaneBorrow, MoveOutNeedsRoomBeforeTheBox)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  const double kmax = cfg.controller.planner.max_curvature;
  const auto fits = [&cfg](double gap, double share, double * k) {
      SimConfig c = cfg;
      c.controller.borrow.move_out_curvature_share = share;
      PlannerBench b(c);
      FrenetState start;
      start.s = 1.0;
      start.v = 0.0;
      b.grid.add(obstacles::box(start.s + gap + 0.1, 0.0, 0.0, 0.2, 0.2));
      const Trajectory t = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.circle, nullptr,
          &b.corridor, true, b.band);
      *k = t.max_abs_kappa;
      return !t.obstacle_stop && !b.corridor.contains(b.ref, start.s, t.d_end, 0.0, false);
    };
  for (const double share : {0.8, 1.0}) {
    double needed = kNaN;
    double k = 0.0;
    for (int i = 0; i <= 40; ++i) {
      const double gap = 0.20 + 0.05 * i;
      if (fits(gap, share, &k)) {
        needed = gap;
        break;
      }
    }
    std::printf("[room] move out within %.0f %% of the curvature limit from standstill: from "
      "%.2f m before the near face (|k| %.2f = %.0f %% of the limit)\n", 100 * share, needed, k,
      100 * k / kmax);
  }
  const double stop_gap = obstacles::kRobotRadius + cfg.controller.planner.obstacle_stop_margin_m;
  for (int backups = 0; backups <= 3; ++backups) {
    double k = 0.0;
    const double gap = stop_gap + 0.30 * backups;
    const bool ok = fits(gap, cfg.controller.borrow.move_out_curvature_share, &k);
    std::printf("[room] held at the obstacle stop (%.2f m before the near face) after %d "
      "back-ups of 0.30 m: %s\n", gap, backups, ok ? "a move out fits" : "no move out");
    if (backups == 0) {
      EXPECT_FALSE(ok);
    }
  }
}

// Planning time of one re-plan with 143 candidates and both footprints (the circle and the
// band), worst cases. (1) Both lanes blocked after a borrow was confirmed: the own lane is
// planned, then all candidates and the version-1 fallback; the wall, one cell deep across both
// lanes, where these two plans need the most collision checks within the checked length.
// (2) The full band count while a borrow goes on: every candidate is free of contact and has a
// pose in the band, so the band poses of every one are counted; (a) the same wall just beyond
// the circle's reach at the end of the checked length but within the band's, (b) a cell beside
// the rover inside the band but clear of the circle. Collision checks on the cell model of
// obstacles.hpp (it scans every cell within the radius, slower than the costmap's outline check
// of test_plugin). Wall time and the thread's CPU time. The full count is reported, not held
// to a limit.
TEST(LaneBorrow, PlanningTimeWorstCase)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  PlannerBench bench(cfg);
  const ReferenceLine & ref = bench.ref;
  const LaneCorridor & corridor = bench.corridor;
  const FrenetPlanner & planner = bench.planner;
  obstacles::Grid & grid = bench.grid;
  const CollisionFn & circle = bench.circle;
  const CollisionFn & band = bench.band;
  const auto wall = [&grid](double x) {
      grid.clear();
      grid.add(obstacles::box(x + 0.025, 0.2, 0.0, 0.05, 2.0));
    };
  const auto both = [&](const FrenetState & start, PlanStats * a, PlanStats * b) {
      planner.plan(ref, start, 0.30, ref.length(), circle, a, &corridor, false, band);
      return planner.plan(ref, start, 0.30, ref.length(), circle, b, &corridor, true, band);
    };
  FrenetState start;
  start.s = 1.0;
  start.v = 0.30;
  // (1): the wall's near face up to 2.15 m ahead, so the circle reaches it within the checked
  // length (2.0 m) from every start below.
  double worst_ahead = 0.0;
  int worst_checks = -1;
  for (double ahead = 0.25; ahead <= 2.15 + 1e-9; ahead += 0.01) {
    wall(start.s + ahead);
    PlanStats a, b;
    both(start, &a, &b);
    if (a.collision_checks + b.collision_checks > worst_checks) {
      worst_checks = a.collision_checks + b.collision_checks;
      worst_ahead = ahead;
    }
  }
  // (2a): the wall's near face on a cell edge 2.23 m ahead: 0.23 m from the last checked pose,
  // clear of the circle, inside the band.
  const double band_wall = 2.23;
  std::vector<double> blocked_us, blocked_cpu_us, free_us, v1_us;
  std::vector<double> wall_band_cpu_us, beside_cpu_us;
  int checks = 0;
  int band_checks = 0;
  int wall_band_checks = 0;
  int beside_checks = 0;
  for (int i = 0; i < 200; ++i) {
    start.s = 1.0 + 0.01 * i;
    start.d = 0.002 * (i % 7);
    wall(start.s + worst_ahead);
    const CollisionFn none = [](double, double, double) {return false;};
    PlanStats a, b;
    double c0 = threadCpuUs();
    auto t0 = std::chrono::steady_clock::now();
    const Trajectory t = both(start, &a, &b);
    auto t1 = std::chrono::steady_clock::now();
    blocked_cpu_us.push_back(threadCpuUs() - c0);
    blocked_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    EXPECT_TRUE(t.obstacle_stop);
    EXPECT_TRUE(a.own_lane_blocked);
    EXPECT_TRUE(b.own_offsets_only);
    EXPECT_EQ(b.candidates, 143);
    checks = a.collision_checks + b.collision_checks;
    band_checks = a.band_checks + b.band_checks;
    t0 = std::chrono::steady_clock::now();
    planner.plan(ref, start, 0.30, ref.length(), none, nullptr, &corridor, false);
    t1 = std::chrono::steady_clock::now();
    free_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    t0 = std::chrono::steady_clock::now();
    planner.plan(ref, start, 0.30, ref.length(), circle);
    t1 = std::chrono::steady_clock::now();
    v1_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());

    // (2a) A borrow goes on (the oncoming lane allowed), the wall in the band only.
    FrenetState on_grid = start;
    on_grid.s = 1.02 + 0.05 * (i % 20);
    wall(on_grid.s + band_wall);
    PlanStats w;
    c0 = threadCpuUs();
    planner.plan(ref, on_grid, 0.30, ref.length(), circle, &w, &corridor, true, band);
    wall_band_cpu_us.push_back(threadCpuUs() - c0);
    EXPECT_TRUE(w.band_counted);
    EXPECT_FALSE(w.own_offsets_only);
    wall_band_checks = w.collision_checks + w.band_checks;

    // (2b) A cell 0.23 m right of base_link, a borrow going on.
    FrenetState beside = start;
    beside.d = 0.03;
    grid.clear();
    grid.add(obstacles::box(beside.s, -0.225, 0.0, 0.01, 0.01));
    PlanStats c;
    c0 = threadCpuUs();
    planner.plan(ref, beside, 0.30, ref.length(), circle, &c, &corridor, true, band);
    beside_cpu_us.push_back(threadCpuUs() - c0);
    EXPECT_TRUE(c.band_counted);
    EXPECT_EQ(c.candidates, 143);
    beside_checks = c.collision_checks + c.band_checks;
  }
  const Stats b = summarise(blocked_us);
  const Stats bc = summarise(blocked_cpu_us);
  const Stats f = summarise(free_us);
  const Stats v = summarise(v1_us);
  const Stats wb = summarise(wall_band_cpu_us);
  const Stats bs = summarise(beside_cpu_us);
  std::printf("[time] (1) worst wall %.2f m ahead (%d collision checks in the two plans)\n",
    worst_ahead, worst_checks);
  std::printf("[time] (1) confirmed re-plan, all blocked (own lane + 143 candidates, %d checks, "
    "%d band checks): wall mean %.0f us, p95 %.0f us, max %.0f us; CPU mean %.0f us, p95 %.0f "
    "us, max %.0f us\n", checks, band_checks, b.mean, b.p95, b.max, bc.mean, bc.p95, bc.max);
  std::printf("[time] (2a) borrowing, wall in the band only at the end of the checked length "
    "(143 candidates, %d checks of both footprints): CPU mean %.0f us, p95 %.0f us, max %.0f "
    "us\n", wall_band_checks, wb.mean, wb.p95, wb.max);
  std::printf("[time] (2b) borrowing, cell in the band beside the rover (143 candidates, %d checks "
    "of both footprints): CPU mean %.0f us, p95 %.0f us, max %.0f us\n", beside_checks, bs.mean,
    bs.p95, bs.max);
  std::printf("[time] free lane: mean %.0f us, p95 %.0f us, max %.0f us\n", f.mean, f.p95, f.max);
  std::printf("[time] version 1 (13 candidates), all blocked: mean %.0f us, p95 %.0f us, max "
    "%.0f us\n", v.mean, v.p95, v.max);
  EXPECT_LT(bc.max, 10000.0);
}

#ifdef NAV2_CONFIG_DIR
namespace
{

/// The controller as the plugin reads it from the files a simulator session loads
/// (nav2_params.yaml, nav2_params_follow_lane.yaml, nav2_params_sim_speed.yaml: 2.0 m/s,
/// 3.0 m/s^2, stop approach 0.5 m, obstacle stop margin 0.15 m, checked length 2.2 m, lateral
/// lengths of 0.30 m/s); lane borrowing is off in them, withBorrow sets it as the launch
/// argument and the lane map do. On the simulator's drive as measured at 0.30 m/s.
const FrenetPursuitParams & simFileParams()
{
  static const FrenetPursuitParams p = pluginParams(kSimFiles, "lane_borrow");
  return p;
}

SimConfig simSpeed(unsigned seed, double period_s)
{
  SimConfig c;
  c.seed = seed;
  c.control_rate_hz = 1.0 / period_s;
  c.sample_at_cycle = true;
  c.vehicle = simPlant();
  c.controller = simFileParams();
  return c;
}

class LaneBorrowSimSpeed : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

struct BoxCase
{
  std::string name;
  Scenario sc;
  obstacles::Rect box;
  double s_far;
  std::vector<std::vector<Point2>> zones;
};

std::vector<BoxCase> passCases()
{
  return {
    {"half circle", halfCircle(), obstacles::box(2.5 + 2.2, 0.0, M_PI / 2.0, 0.2, 0.2),
      kArcBoxS + 0.1, hall::noBorrowZones()},
    {"straight", straight(10.0), obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2), 5.1, {}},
  };
}

}  // namespace

// At the simulator's speed profile with lane borrowing on and no obstacle: the lanes are driven
// as by version 1 (the corridor plan takes the same trajectory).
TEST_F(LaneBorrowSimSpeed, FreeLanesDriveAsVersionOne)
{
  for (const auto & sc : freeLaneScenarios()) {
    for (const double period : kPeriods) {
      const SimConfig cfg = simSpeed(1, period);
      const Pass v1 = drive(sc, cfg, World{});
      const Pass b = drive(sc, withBorrow(cfg), World{});
      const double diff = std::max({std::fabs(b.r.all.max - v1.r.all.max),
          std::fabs(b.r.all.p95 - v1.r.all.p95), std::fabs(b.r.stop_along - v1.r.stop_along),
          std::fabs(b.r.stop_lateral - v1.r.stop_lateral)});
      std::printf("[sim free] %-18s %s: all max %.1f / %.1f cm, largest difference %.3f mm, %d "
        "plans (%d own offsets only), borrows %d\n", sc.name.c_str(),
        periodLabel(period, 1).c_str(), 100 * v1.r.all.max, 100 * b.r.all.max, 1000 * diff,
        b.replans, b.own_offsets_only, b.borrow_starts);
      SCOPED_TRACE(sc.name + ", " + periodLabel(period, 1));
      EXPECT_TRUE(b.r.finished);
      EXPECT_EQ(b.borrow_starts, 0);
      EXPECT_EQ(b.nonzero_d_end, 0);
      EXPECT_LE(diff, 0.001);
    }
  }
}

// A box in the own lane on the half circle and on a straight, at the simulator's speed profile:
// the rover slows to borrow_max_speed_mps, passes through the oncoming lane and comes back;
// nothing touched, never off the road, the path end reached within the lane goal checker's
// 0.10 m.
TEST_F(LaneBorrowSimSpeed, PassesABox)
{
  for (const auto & c : passCases()) {
    for (const double period : kPeriods) {
      for (unsigned seed : {1u, 2u, 3u}) {
        World world;
        world.boxes.push_back(c.box);
        const Pass p = drive(c.sc, withBorrow(simSpeed(seed, period), c.zones), world, c.s_far);
        printPass("[sim pass] " + c.name + " " + periodLabel(period, seed), p);
        SCOPED_TRACE(c.name + " " + periodLabel(period, seed));
        notePass(p, period, "simulator 2 m/s");
        EXPECT_TRUE(p.r.finished);
        EXPECT_FALSE(touches(p));
        EXPECT_FALSE(offRoad(p));
        EXPECT_GE(p.borrow_starts, 1);
        EXPECT_EQ(p.borrow_starts, p.backs);
        EXPECT_FALSE(std::isnan(p.back_from_box));
        EXPECT_LE(std::fabs(p.r.stop_along), 0.10);
        expectSafeCommands(p);
      }
    }
  }
}

// Both lanes blocked at the simulator's speed profile: the stop of version 1 (with the sim
// file's approach and margin), no move out, nothing touched. Lane borrowing slows the rover from
// the first blocked plan on, so its plans start at other stations than version 1's and the
// first contact falls on another point of the 0.05 m check grid: the stops may differ by one
// check step more than at the rover's speed.
TEST_F(LaneBorrowSimSpeed, BothLanesBlockedStops)
{
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  World world;
  world.boxes.push_back(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
  world.boxes.push_back(obstacles::box(5.0, 0.4, 0.0, 0.2, 0.2));
  for (const double period : kPeriods) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const Pass v1 = drive(sc, simSpeed(seed, period), world);
      const Pass p = drive(sc, withBorrow(simSpeed(seed, period), {}), world);
      printPass("[sim blocked] " + periodLabel(period, seed), p);
      printVersionOneStop(v1);
      SCOPED_TRACE(periodLabel(period, seed));
      expectStop(p, v1, period, 0.30, simFileParams().planner.check_step_m);
    }
  }
}

// Boxes that appear late at the simulator's speed profile, from 0.5 m to 2.5 m before
// base_link: never off the road, never touching where version 1 alone does not (a box that
// appears within version 1's own stopping distance at 2.0 m/s is reached by both).
TEST_F(LaneBorrowSimSpeed, LateBoxesNeverLeaveTheRoad)
{
  lateBoxSweep("simulator 2 m/s", simSpeed, 0.50, 2.50, {1u, 2u});
}

// The checked length the pass needs at the simulator's speed profile: the pass cases for
// several collision_check_length_m, 8 seeds and the four periods (run by hand with
// --gtest_also_run_disabled_tests).
TEST_F(LaneBorrowSimSpeed, DISABLED_CheckLengthSweep)
{
  for (const double length : {1.4, 1.5, 1.6, 1.8, 2.0, 2.2, 2.4}) {
    for (const auto & c : passCases()) {
      for (const double period : kPeriods) {
        int pass = 0;
        int stop = 0;
        int off = 0;
        int touch = 0;
        double k_rel = 0.0;
        for (unsigned seed = 1; seed <= 8; ++seed) {
          World world;
          world.boxes.push_back(c.box);
          SimConfig cfg = withBorrow(simSpeed(seed, period), c.zones);
          cfg.controller.planner.collision_check_length_m = length;
          const Pass p = drive(c.sc, cfg, world, c.s_far);
          pass += p.r.finished ? 1 : 0;
          stop += p.r.finished ? 0 : 1;
          off += offRoad(p) ? 1 : 0;
          touch += touches(p) ? 1 : 0;
          k_rel = std::max(k_rel, p.r.max_cmd_curvature / cfg.controller.planner.max_curvature);
        }
        std::printf("[sim length] %.2f m %-11s %.3f s: pass %d, stop %d, off the road %d, "
          "touching %d, commanded |k| up to %.0f %% of the limit\n", length, c.name.c_str(),
          period, pass, stop, off, touch, 100 * k_rel);
      }
    }
  }
}
#endif  // NAV2_CONFIG_DIR

// The default pass_clearance_m covers the largest tracking error measured during the passes
// above (both settings), plus the 1.4 mm the circle can cut between two check poses 0.05 m apart,
// rounded up to a full centimetre, and is at least 0.02 m. Its own test suite, defined last, so
// it runs after the pass tests of both suites (skipped alone).
TEST(LaneBorrowClearance, DefaultClearanceCoversTheTrackingError)
{
  if (passTrackingError().empty()) {
    GTEST_SKIP() << "no pass test ran before";
  }
  const double r = obstacles::kRobotRadius;
  const double cut = r - std::sqrt(r * r - 0.025 * 0.025);
  double worst = 0.0;
  for (const auto & [key, err] : passTrackingError()) {
    std::printf("[clearance] %s settings, control period %.3f s: largest tracking error during "
      "a pass %.1f mm\n", key.first.c_str(), key.second, 1000 * err);
    worst = std::max(worst, err);
  }
  const double needed = std::max(0.02, std::ceil(100.0 * (worst + cut) - 1e-9) / 100.0);
  std::printf("[clearance] largest %.1f mm + %.1f mm cut = %.1f mm: needed %.2f m, default "
    "%.2f m\n", 1000 * worst, 1000 * cut, 1000 * (worst + cut), needed, kClearance);
  EXPECT_GE(kClearance + 1e-9, needed);
}
