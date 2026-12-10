// The lane controller at the simulator's speed profile, in the closed-loop model.
//
// The controller parameters are what the plugin reads from the files a simulator session loads
// (ackermann_nav2_bringup/config: nav2_params.yaml, nav2_params_follow_lane.yaml,
// nav2_params_sim_speed.yaml, in that order), through the plugin's own parameter code.
//
// Plant: the simulator's drive as measured at 1.0 and 1.5 m/s (simPlant below): steering a
// fixed angle per unit of command, 0.38 rad to the left and 0.33 to the right, dead time 0.08 s
// and lag 0.14 s from the controller's output; speed dead time 0.05 s and lag 0.05 s; the
// calibrated drive makes the commanded speed (throttle steps: true over commanded speed 1.00). The control period is the sim-time
// one of a 10 Hz wall-time loop at real-time factors 0.25 to 1 (0.025 to 0.1 s).
//
// Targets (the step's goal): base_link within the lane, deviation max <= 0.089 m and 95 % <=
// 0.05 m; a stop at the path end inside the lane goal checker (0.10 m along); before an obstacle
// a clearance of 0.05 to 0.15 m between the footprint and the obstacle; 2.0 m/s reached on the
// straights.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "closed_loop.hpp"
#include "frenet_pursuit_controller/frenet_pursuit_controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/parameter_map.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

using namespace closed_loop;  // NOLINT

namespace
{

const std::string kConfigDir = NAV2_CONFIG_DIR;

// FollowLane.* and controller_frequency of /controller_server, later files overriding earlier.
std::vector<rclcpp::Parameter> controllerParameters(const std::vector<std::string> & files)
{
  std::map<std::string, rclcpp::Parameter> merged;
  for (const auto & f : files) {
    const auto map = rclcpp::parameter_map_from_yaml_file(kConfigDir + "/" + f);
    const auto it = map.find("/controller_server");
    if (it == map.end()) {
      continue;
    }
    for (const auto & p : it->second) {
      if (p.get_name().rfind("FollowLane.", 0) == 0 || p.get_name() == "controller_frequency") {
        merged[p.get_name()] = p;
      }
    }
  }
  std::vector<rclcpp::Parameter> out;
  for (const auto & kv : merged) {
    out.push_back(kv.second);
  }
  return out;
}

// The parameters the plugin reads from these files.
FrenetPursuitParams pluginParams(const std::vector<std::string> & files, const std::string & tag)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "controller_server_" + tag,
    rclcpp::NodeOptions().parameter_overrides(controllerParameters(files)));
  node->declare_parameter("controller_frequency", 10.0);
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("sim_speed_costmap_" + tag);
  costmap->set_parameter(rclcpp::Parameter("global_frame", "odom"));
  costmap->set_parameter(rclcpp::Parameter("robot_base_frame", "base_link"));
  costmap->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  costmap->set_parameter(rclcpp::Parameter("robot_radius", 0.22));
  costmap->on_configure(rclcpp_lifecycle::State());
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  frenet_pursuit_controller::FrenetPursuitController plugin;
  plugin.configure(node, "FollowLane", tf, costmap);
  const FrenetPursuitParams p = plugin.params();
  plugin.cleanup();
  costmap->on_cleanup(rclcpp_lifecycle::State());
  return p;
}

const std::vector<std::string> kSimFiles = {
  "nav2_params.yaml", "nav2_params_follow_lane.yaml", "nav2_params_sim_speed.yaml"};
const std::vector<std::string> kRoverFiles = {"nav2_params.yaml", "nav2_params_follow_lane.yaml"};

// The simulator's drive as measured at 1.0 and 1.5 m/s.
VehicleModelParams simPlant()
{
  VehicleModelParams v;
  v.wheel_base_m = 0.174;
  v.max_steer_rad = 0.40;
  // Measured in the simulator at 1.0 and 1.5 m/s, real-time factor about 0.5 (laps of lane
  // goals, fits of the true steering angle and speed against the controller's output
  // /cmd_vel_nav): steering dead time 0.07-0.09 s, lag 0.14 s, 0.35-0.40 rad per unit left,
  // 0.27-0.39 right (few right turns in a counter-clockwise lap); speed dead time 0.03-0.09 s,
  // lag 0.02-0.07 s. Most of the steering's dead time is the hop through the velocity smoother
  // and the collision monitor (0.07 s; the drive alone 0.00-0.02 s).
  v.steer_per_yaw_rate = 0.38;
  v.steer_per_yaw_rate_right = 0.33;
  v.steer_delay_s = 0.08;
  v.steer_lag_s = 0.14;
  v.speed_delay_s = 0.05;
  v.speed_lag_s = 0.05;
  return v;
}

SimConfig simConfig(const FrenetPursuitParams & params, double period_s, unsigned seed = 1)
{
  SimConfig c;
  c.seed = seed;
  c.control_rate_hz = 1.0 / period_s;
  c.vehicle = simPlant();
  c.controller = params;
  return c;
}

Scenario lap()
{
  Scenario s;
  s.name = "lap (forward lane, r 2.2)";
  s.route = hall::route({"loop/F0", "loop/F1", "loop/F2", "loop/F3", "loop/F4", "loop/F0"});
  s.step_at_s = 13.41;
  return s;
}

Scenario junctionsA()
{
  Scenario s;
  s.name = "junctions A (1.10, 0.70, r 1.8)";
  s.route = hall::route({"loop/F0", "J1/through_left", "cross/F0", "J2/side_right", "loop/B2",
      "loop/B1"});
  return s;
}

Scenario junctionsB()
{
  Scenario s;
  s.name = "junctions B (0.70, 1.10, r 2.2)";
  s.route = hall::route({"loop/B2", "J1/through_right", "cross/F0", "J2/side_left", "loop/F4",
      "loop/F0"});
  return s;
}

Scenario longStraight()
{
  Scenario s;
  s.name = "straight 12 m";
  s.route = {hall::straight(0.0, 0.0, 0.0, 12.0)};
  s.step_at_s = 6.0;
  return s;
}

const std::vector<double> kPeriods = {0.025, 0.037, 0.05, 0.1};

struct Worst
{
  double dev_max{0.0};
  double dev_p95{0.0};
  double stop_along{0.0};   // largest |along|
  double stop_lateral{0.0};
  double top_straight{1e9};  // lowest top speed on the straights over the runs
  bool all_finished{true};
  int bad_cmds{0};
};

Worst runSet(const FrenetPursuitParams & params, const std::vector<Scenario> & scenarios,
  const std::vector<double> & periods, const std::vector<unsigned> & seeds, bool print_each)
{
  Worst w;
  for (const auto & sc : scenarios) {
    for (double period : periods) {
      for (unsigned seed : seeds) {
        const Result r = run(sc, simConfig(params, period, seed));
        w.all_finished = w.all_finished && r.finished;
        w.dev_max = std::max(w.dev_max, r.all.max);
        w.dev_p95 = std::max(w.dev_p95, r.all.p95);
        w.stop_along = std::max(w.stop_along, std::fabs(r.stop_along));
        w.stop_lateral = std::max(w.stop_lateral, std::fabs(r.stop_lateral));
        if (r.top_speed_straight > 0.0) {
          w.top_straight = std::min(w.top_straight, r.top_speed_straight);
        }
        w.bad_cmds += r.cmd_negative + r.cmd_between_zero_and_min + r.cmd_over_curvature;
        if (print_each) {
          char label[96];
          std::snprintf(label, sizeof(label), "%.30s, %.3f s, seed %u", sc.name.c_str(), period,
            seed);
          print(label, r);
          std::printf("    top speed: straight %.2f, curve %.2f, junction %.2f m/s; at >= 1.9 "
            "m/s %.1f s; 95 %% %.1f cm, max %.1f cm\n", r.top_speed_straight, r.top_speed_curve,
            r.top_speed_junction, r.time_fast, 100 * r.all.p95, 100 * r.all.max);
        }
      }
    }
  }
  return w;
}

// An obstacle across a straight lane that the controller sees only once the depth scan reaches
// it (2.5 m from the camera, 0.198 m ahead of base_link) and the next costmap update (every
// update_s of sim time) has put it in. The footprint is the costmap's 0.22 m circle.
// The depth camera's origin ahead of base_link (TF: d435i_depth_frame at 0.198, 0.018, 0.183).
constexpr double kCameraX = 0.198;

struct ObstacleRun
{
  double clearance;   // footprint edge to the obstacle's face, along the lane, at the stop
  bool touched;
  bool finished;
  double v_when_seen;
  // The camera sees nothing closer than 0.30 m (the depth sensor's near clip): from then on the
  // obstacle is in the costmap from memory alone.
  double v_when_blind{0.0};
  double clearance_when_blind{0.0};
  double blind_travel{0.0};
};

ObstacleRun obstacleFrom2(
  const FrenetPursuitParams & params, double period_s, double update_s,
  const VehicleModelParams * plant = nullptr, Result * result_out = nullptr)
{
  const double x0 = 9.0;   // the obstacle's face
  const double camera_x = kCameraX;
  const double reach = camera_x + 2.5;
  const double near_clip = 0.30;
  auto truth = [x0](double x, double y, double) {
      const double cx = std::clamp(x, x0, x0 + 0.2);
      const double cy = std::clamp(y, -0.1, 0.1);
      return std::hypot(x - cx, y - cy) < 0.22;
    };
  auto seen = std::make_shared<bool>(false);
  auto in_reach_since = std::make_shared<double>(-1.0);
  auto v_seen = std::make_shared<double>(0.0);
  auto last_x = std::make_shared<double>(0.0);
  auto last_t = std::make_shared<double>(0.0);
  auto blind_x = std::make_shared<double>(-1.0);
  auto v_blind = std::make_shared<double>(0.0);
  Scenario sc;
  sc.name = "obstacle from 2 m/s";
  sc.route = {hall::straight(0.0, 0.0, 0.0, 14.0)};
  sc.t_max = 40.0;
  sc.truth_collides = truth;
  sc.collides = [truth, seen](double x, double y, double yaw) {
      return *seen && truth(x, y, yaw);
    };
  sc.on_cycle = [=](double t, const Pose2 & p) {
      if (!*seen && *in_reach_since < 0.0 && x0 - p.x <= reach) {
        *in_reach_since = t;
      }
      // The first costmap update after the scan reached it (updates at multiples of update_s).
      if (!*seen && *in_reach_since >= 0.0 &&
        std::floor(t / update_s) > std::floor(*in_reach_since / update_s))
      {
        *seen = true;
        *v_seen = t > *last_t ? (p.x - *last_x) / (t - *last_t) : 0.0;
      }
      if (*blind_x < 0.0 && x0 - (p.x + camera_x) < near_clip) {
        *blind_x = p.x;
        *v_blind = t > *last_t ? (p.x - *last_x) / (t - *last_t) : 0.0;
      }
      *last_x = p.x;
      *last_t = t;
    };
  Pose2 final_pose;
  SimConfig cfg = simConfig(params, period_s);
  if (plant) {
    cfg.vehicle = *plant;
  }
  cfg.record = result_out != nullptr;
  const Result r = run(sc, cfg, &final_pose);
  if (result_out) {
    *result_out = r;
  }
  ObstacleRun o{x0 - 0.22 - final_pose.x, r.min_obstacle_clearance <= 0.0, r.finished, *v_seen};
  if (*blind_x >= 0.0) {
    o.v_when_blind = *v_blind;
    o.clearance_when_blind = x0 - 0.22 - *blind_x;
    o.blind_travel = final_pose.x - *blind_x;
  }
  return o;
}

class SimSpeed : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

}  // namespace

TEST_F(SimSpeed, FilesGiveTheAskedLimits)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "limits");
  EXPECT_DOUBLE_EQ(sim.planner.speed.v_max, 2.0);
  EXPECT_DOUBLE_EQ(sim.planner.speed.v_min, 0.30);
  EXPECT_DOUBLE_EQ(sim.planner.speed.accel_max, 3.0);
  EXPECT_DOUBLE_EQ(sim.planner.speed.decel_max, 3.0);
  EXPECT_DOUBLE_EQ(sim.planner.speed.lateral_accel_max, 1.0);
  EXPECT_EQ(sim.angular_output, AngularOutput::kSteering);
  // The stop distance from 2.0 m/s fits into the collision check (formula in the file):
  // (v^2 - v_min^2) / (2 a) + approach + v (speed latency + control period 0.1 + costmap update
  // 0.2) + margin.
  const double v = sim.planner.speed.v_max;
  const double v_min = sim.planner.speed.v_min;
  const double need = (v * v - v_min * v_min) / (2.0 * sim.planner.speed.decel_max) +
    sim.planner.speed.stop_approach_m + v * (sim.pursuit.speed_latency_s + 0.1 + 0.2) +
    sim.planner.obstacle_stop_margin_m;
  EXPECT_GE(sim.planner.collision_check_length_m, need - 1e-9);
  // A lane change past an obstacle needs about 2.1-2.2 m checked at 2.0 m/s.
  EXPECT_GE(sim.planner.collision_check_length_m, 2.2 - 1e-9);
  // ... and the check (plus the footprint) stays within the depth scan's reach from base_link.
  EXPECT_LE(sim.planner.collision_check_length_m + 0.22, kCameraX + 2.5);

  // The rover's files alone keep the rover's values.
  const FrenetPursuitParams rover = pluginParams(kRoverFiles, "rover");
  EXPECT_DOUBLE_EQ(rover.planner.speed.v_max, 0.30);
  EXPECT_DOUBLE_EQ(rover.planner.speed.v_min, 0.30);
  EXPECT_DOUBLE_EQ(rover.planner.speed.accel_max, 0.5);
  EXPECT_DOUBLE_EQ(rover.planner.speed.decel_max, 0.5);
  EXPECT_DOUBLE_EQ(rover.pursuit.lookahead_max_m, 0.6);
  EXPECT_DOUBLE_EQ(rover.planner.collision_check_length_m, 2.0);
}

TEST_F(SimSpeed, LapsAndJunctionsWithinTheLane)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "laps");
  const Worst w = runSet(sim, {lap(), junctionsA(), junctionsB(), longStraight()}, kPeriods,
      {1u, 2u}, true);
  std::printf("[sim speed] worst over runs: deviation max %.1f cm, 95 %% %.1f cm; stop along "
    "%.1f cm, across %.1f cm; lowest top speed on a straight %.2f m/s\n", 100 * w.dev_max,
    100 * w.dev_p95, 100 * w.stop_along, 100 * w.stop_lateral, w.top_straight);
  EXPECT_TRUE(w.all_finished);
  EXPECT_LE(w.dev_max, 0.089);
  EXPECT_LE(w.dev_p95, 0.05);
  EXPECT_LE(w.stop_along, 0.10);
  EXPECT_LE(w.stop_lateral, 0.05);
  EXPECT_GE(w.top_straight, 1.9);
  EXPECT_EQ(w.bad_cmds, 0);
}

TEST_F(SimSpeed, StopsBeforeAnObstacleFrom2)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "obstacle");
  for (double period : kPeriods) {
    for (double update : {0.05, 0.2}) {
      const ObstacleRun o = obstacleFrom2(sim, period, update);
      std::printf("[obstacle] period %.3f s, costmap update %.2f s: seen at %.2f m/s, clearance "
        "%.1f cm (footprint), %s; out of the camera's sight at %.1f cm clearance and %.2f m/s, "
        "%.1f cm driven blind\n", period, update, o.v_when_seen, 100 * o.clearance,
        o.touched ? "TOUCHED" : "not touched", 100 * o.clearance_when_blind, o.v_when_blind,
        100 * o.blind_travel);
      SCOPED_TRACE(period);
      EXPECT_GE(o.v_when_seen, 1.9);
      EXPECT_FALSE(o.touched);
      EXPECT_GE(o.clearance, 0.05);
      EXPECT_LE(o.clearance, 0.15);
    }
  }
}

// The obstacle stop is held, but only while the obstacle is there: once a plan finds the lane
// free the rover drives on to the path end.
TEST_F(SimSpeed, DrivesOnWhenTheObstacleIsRemoved)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "removed");
  for (double period : kPeriods) {
    const double x0 = 6.0;
    auto now = std::make_shared<double>(0.0);
    auto present = [x0, now](double x, double y, double) {
        if (*now >= 8.0) {
          return false;   // removed at t 8 s, after the stop
        }
        const double cx = std::clamp(x, x0, x0 + 0.2);
        const double cy = std::clamp(y, -0.1, 0.1);
        return std::hypot(x - cx, y - cy) < 0.22;
      };
    auto v_at_7 = std::make_shared<double>(-1.0);
    auto last_x = std::make_shared<double>(0.0);
    auto last_t = std::make_shared<double>(0.0);
    Scenario sc;
    sc.name = "obstacle removed";
    sc.route = {hall::straight(0.0, 0.0, 0.0, 10.0)};
    sc.t_max = 30.0;
    sc.collides = present;
    sc.truth_collides = present;
    sc.on_cycle = [=](double t, const Pose2 & p) {
        *now = t;
        if (*v_at_7 < 0.0 && t >= 7.0) {
          *v_at_7 = t > *last_t ? (p.x - *last_x) / (t - *last_t) : 0.0;
        }
        *last_x = p.x;
        *last_t = t;
      };
    Pose2 final_pose;
    const Result r = run(sc, simConfig(sim, period), &final_pose);
    SCOPED_TRACE(period);
    EXPECT_NEAR(*v_at_7, 0.0, 1e-3);           // standing before the obstacle at t 7 s
    EXPECT_GT(r.min_obstacle_clearance, 0.0);  // never touched it
    EXPECT_TRUE(r.finished);                   // and drove on to the end once it was gone
    EXPECT_NEAR(final_pose.x, 10.0, 0.10);
  }
}

// Not run by default (--gtest_also_run_disabled_tests): the robustness map behind the tracking
// values of nav2_params_sim_speed.yaml. Look-ahead time (or cap) against the steering latency, for
// the drive as measured and for the plant variants; worst value over the scenarios, periods and two
// seeds.
struct PlantVariant
{
  const char * label;
  double steer_delay, steer_lag, speed_delay, speed_lag, steer_rate;
};

const std::vector<PlantVariant> kPlantVariants = {
  {"as measured", 0.08, 0.14, 0.05, 0.05, 0.0},
  // The spread seen in the simulator: no dead time at a real-time factor of 0.12 (the hops run
  // on wall time), a lag up to 0.19 s, and a speed lag up to 0.11 s (throttle steps from
  // standstill to 2.3 m/s); plus 1.6 x the dead times as a margin.
  {"no dead time, lag 0.19", 0.0, 0.19, 0.01, 0.05, 0.0},
  {"dead times x1.6", 0.13, 0.14, 0.08, 0.05, 0.0},
  {"steering lag 0.19", 0.08, 0.19, 0.05, 0.05, 0.0},
  {"speed lag 0.11", 0.08, 0.14, 0.05, 0.11, 0.0},
};

Worst runPlant(const FrenetPursuitParams & params, const PlantVariant & v)
{
  Worst w;
  for (const auto & sc : {lap(), junctionsA(), junctionsB(), longStraight()}) {
    for (double period : kPeriods) {
      for (unsigned seed : {1u, 2u}) {
        SimConfig c = simConfig(params, period, seed);
        c.vehicle.steer_delay_s = v.steer_delay;
        c.vehicle.steer_lag_s = v.steer_lag;
        c.vehicle.speed_delay_s = v.speed_delay;
        c.vehicle.speed_lag_s = v.speed_lag;
        c.vehicle.max_steer_rate_radps = v.steer_rate;
        const Result r = run(sc, c);
        w.all_finished = w.all_finished && r.finished;
        w.dev_max = std::max(w.dev_max, r.all.max);
        w.dev_p95 = std::max(w.dev_p95, r.all.p95);
        w.stop_along = std::max(w.stop_along, std::fabs(r.stop_along));
        w.top_straight = std::min(w.top_straight, r.top_speed_straight);
      }
    }
  }
  return w;
}

TEST_F(SimSpeed, DISABLED_TrackingSweep)
{
  // SIM_SPEED_MAP_AXIS=la_max puts the look-ahead cap across instead of the look-ahead time
  // (with the file's 0.6 m cap the time acts only below 0.75 m/s).
  const char * axis_env = std::getenv("SIM_SPEED_MAP_AXIS");
  const bool by_cap = axis_env != nullptr && std::string(axis_env) == "la_max";
  const FrenetPursuitParams base = pluginParams(kSimFiles, "sweep");
  const std::vector<double> across = by_cap ? std::vector<double>{0.5, 0.6, 0.7, 0.8, 1.0} :
    std::vector<double>{0.6, 0.7, 0.8, 0.9, 1.0};
  for (const auto & v : kPlantVariants) {
    std::printf("[map] %s: deviation max / 95 %% / stop along (cm), %s across, latency down\n%8s",
      v.label, by_cap ? "look-ahead cap (m)" : "look-ahead time (s)", "");
    for (double a : across) {
      std::printf(" %17.2f", a);
    }
    std::printf("\n");
    for (double lat : {0.05, 0.10, 0.15, 0.20, 0.25}) {
      std::printf("%8.2f", lat);
      for (double a : across) {
        FrenetPursuitParams p = base;
        if (by_cap) {
          p.pursuit.lookahead_max_m = a;
        } else {
          p.pursuit.lookahead_time_s = a;
        }
        p.pursuit.latency_s = lat;
        const Worst w = runPlant(p, v);
        std::printf("  %4.1f/%4.1f/%5.1f%s", 100 * w.dev_max, 100 * w.dev_p95, 100 * w.stop_along,
          w.all_finished ? " " : "!");
      }
      std::printf("\n");
    }
  }
}

// Not run by default: the plant variants with the file's values.
TEST_F(SimSpeed, DISABLED_PlantVariants)
{
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "plants");
  for (const auto & v : kPlantVariants) {
    const Worst w = runPlant(sim, v);
    std::printf("[plant] %-24s deviation max %.1f cm, 95 %% %.1f cm, stop %.1f cm%s\n", v.label,
      100 * w.dev_max, 100 * w.dev_p95, 100 * w.stop_along,
      w.all_finished ? "" : ", NOT FINISHED");
  }
}

// Not run by default: one run traced cycle by cycle, for finding causes. Set SIM_SPEED_TRACE to
// key=value pairs separated by commas (all optional): la_time, la_max, lat, slat (tracking
// values), lls (lateral_length_speed_mps), restart (obstacle_restart_distance_m), approach
// (stop_approach_m), margin (obstacle_stop_margin_m), shold (speed_hold_periods),
// dead (factor on both dead times), sdead (factor on the steering dead time only), rate (steering
// rate limit, rad/s), steer_lag, speed_lag, scenario (lap, junA, junB, straight, obstacle),
// period, seed, update (costmap update of the obstacle run), every (print every n-th cycle),
// from_s, to_s (print window of the vehicle's s).
TEST_F(SimSpeed, DISABLED_Trace)
{
  std::map<std::string, std::string> kv;
  if (const char * env = std::getenv("SIM_SPEED_TRACE")) {
    std::string spec(env);
    std::size_t pos = 0;
    while (pos < spec.size()) {
      const std::size_t comma = spec.find(',', pos);
      const std::string item = spec.substr(pos, comma == std::string::npos ? std::string::npos :
          comma - pos);
      const std::size_t eq = item.find('=');
      if (eq != std::string::npos) {
        kv[item.substr(0, eq)] = item.substr(eq + 1);
      }
      if (comma == std::string::npos) {
        break;
      }
      pos = comma + 1;
    }
  }
  auto num = [&kv](const char * key, double def) {
      const auto it = kv.find(key);
      return it == kv.end() ? def : std::stod(it->second);
    };
  FrenetPursuitParams p = pluginParams(kSimFiles, "trace");
  p.pursuit.lookahead_time_s = num("la_time", p.pursuit.lookahead_time_s);
  p.pursuit.lookahead_max_m = num("la_max", p.pursuit.lookahead_max_m);
  p.pursuit.latency_s = num("lat", p.pursuit.latency_s);
  p.pursuit.speed_latency_s = num("slat", p.pursuit.speed_latency_s);
  p.planner.lateral_length_speed_mps = num("lls", p.planner.lateral_length_speed_mps);
  p.obstacle_restart_distance_m = num("restart", p.obstacle_restart_distance_m);
  p.planner.speed.stop_approach_m = num("approach", p.planner.speed.stop_approach_m);
  p.planner.obstacle_stop_margin_m = num("margin", p.planner.obstacle_stop_margin_m);
  p.pursuit.speed_hold_periods = num("shold", p.pursuit.speed_hold_periods);
  const double period = num("period", 0.1);
  VehicleModelParams plant = simPlant();
  plant.steer_delay_s *= num("dead", 1.0);
  plant.speed_delay_s *= num("dead", 1.0);
  plant.steer_delay_s *= num("sdead", 1.0);
  plant.max_steer_rate_radps = num("rate", plant.max_steer_rate_radps);
  plant.steer_lag_s = num("steer_lag", plant.steer_lag_s);
  plant.speed_lag_s = num("speed_lag", plant.speed_lag_s);
  const std::string name = kv.count("scenario") ? kv["scenario"] : "lap";
  Result r;
  if (name == "obstacle") {
    const ObstacleRun o = obstacleFrom2(p, period, num("update", 0.2), &plant, &r);
    std::printf("[trace] obstacle: clearance %.1f cm, %s\n", 100 * o.clearance,
      o.touched ? "TOUCHED" : "not touched");
  } else {
    const Scenario sc = name == "junA" ? junctionsA() : name == "junB" ? junctionsB() :
      name == "straight" ? longStraight() : lap();
    SimConfig c = simConfig(p, period, static_cast<unsigned>(num("seed", 1)));
    c.vehicle = plant;
    c.record = true;
    r = run(sc, c);
    std::printf("[trace] %s: max %.1f cm, 95 %% %.1f cm, stop %.1f cm\n", sc.name.c_str(),
      100 * r.all.max, 100 * r.all.p95, 100 * r.stop_along);
  }
  std::map<std::string, int> reasons;
  int from_measured = 0;
  for (const auto & cy : r.cycles) {
    if (cy.replan != ReplanReason::kNone) {
      ++reasons[toString(cy.replan)];
      from_measured += cy.from_held ? 0 : 1;
    }
  }
  std::printf("[trace] re-plans:");
  for (const auto & [reason, n] : reasons) {
    std::printf(" %s %d", reason.c_str(), n);
  }
  std::printf("; from the measured state %d\n", from_measured);
  const int every = std::max(1, static_cast<int>(num("every", 1)));
  const double from_s = num("from_s", -1e9);
  const double to_s = num("to_s", 1e9);
  std::printf("%7s %7s %7s %7s %7s %6s %6s %7s %7s %7s %6s %6s %s\n", "t", "s", "e_true",
    "d_meas", "d_plan", "v_cmd", "v_true", "remain", "s_stop", "kappa", "lane", "a_lat", "replan");
  for (std::size_t i = 0; i < r.cycles.size(); ++i) {
    const auto & cy = r.cycles[i];
    if (cy.s < from_s || cy.s > to_s) {
      continue;
    }
    if (static_cast<int>(i) % every != 0 && cy.replan == ReplanReason::kNone) {
      continue;
    }
    std::printf("%7.3f %7.3f %7.3f %7.3f %7.3f %6.2f %6.2f %7.3f %7.3f %7.3f %6.3f %6.2f %s%s%s\n",
      cy.t, cy.s, cy.e_true, cy.d_meas, cy.d_plan, cy.v_cmd, cy.v_true, cy.remaining, cy.s_stop,
      cy.kappa_cmd, cy.kappa_lane, cy.a_lat,
      cy.replan == ReplanReason::kNone ? "" : toString(cy.replan),
      cy.replan != ReplanReason::kNone && !cy.from_held ? " (measured)" : "",
      cy.obstacle_stop ? " obstacle" : "");
  }
}
