// The two steering laws (pure pursuit, feed-forward plus feedback: feedforward_feedback.hpp)
// compared in the closed-loop model on the simulator's drive as it is now: PX4's speed and rate
// mode (simPlant(): the yaw rate closed at the true speed, steering 0.05 s + 0.03 s, speed 0.05 s
// + 0.16 s, 0.485 s after a zero command), with the command chain of delay_chain.hpp in front of
// it (simChain()), the files' controller values (pluginParams(kSimFiles), yaw-rate output as the
// session sets it), control periods 0.025 / 0.05 / 0.1 s and three seeds.
//
// Enabled: the selection parameter and its default, and the comparison's main result on the
// junction routes. Not run by default (--gtest_also_run_disabled_tests): the comparison of
// every case (DISABLED_Compare, environment STEER_*, FFFB_*), the reference line's curvature at
// a junction (DISABLED_ReferenceCurvature) and the standing offset in a steady curve with a
// yaw-rate gain error (DISABLED_SteadyCurveOffset).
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
#include "delay_chain.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sim_speed_params.hpp"

using namespace closed_loop;  // NOLINT

namespace
{

// The files' controller with extra parameters (FollowLane.<name>), through the plugin's code.
FrenetPursuitParams pluginParamsWith(
  const std::vector<std::string> & files, const std::string & tag,
  const std::vector<rclcpp::Parameter> & extra)
{
  std::vector<rclcpp::Parameter> params = controllerParameters(files);
  for (const auto & e : extra) {
    params.push_back(e);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "controller_server_" + tag, rclcpp::NodeOptions().parameter_overrides(params));
  node->declare_parameter("controller_frequency", 10.0);
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("steering_law_costmap_" + tag);
  costmap->set_parameter(rclcpp::Parameter("global_frame", "odom"));
  costmap->set_parameter(rclcpp::Parameter("robot_base_frame", "base_link"));
  costmap->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  costmap->on_configure(rclcpp_lifecycle::State());
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  frenet_pursuit_controller::FrenetPursuitController plugin;
  plugin.configure(node, "FollowLane", tf, costmap);
  const FrenetPursuitParams p = plugin.params();
  plugin.cleanup();
  costmap->on_cleanup(rclcpp_lifecycle::State());
  return p;
}

double envNum(const char * key, double def)
{
  const char * e = std::getenv(key);
  return (e != nullptr && *e != '\0') ? std::atof(e) : def;
}

std::vector<std::string> envList(const char * key, const std::vector<std::string> & def)
{
  const char * e = std::getenv(key);
  if (e == nullptr || *e == '\0') {
    return def;
  }
  std::vector<std::string> out;
  std::string s(e);
  std::size_t pos = 0;
  while (pos <= s.size()) {
    const std::size_t comma = s.find(',', pos);
    out.push_back(s.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos));
    if (comma == std::string::npos) {
      break;
    }
    pos = comma + 1;
  }
  return out;
}

// The feed-forward law's values chosen in the model (2026-12-12, fffb_model NOTES): see
// DISABLED_Compare for how each was chosen.
FeedforwardFeedbackParams chosenFfFb()
{
  FeedforwardFeedbackParams f;
  f.lead_s = 0.05;
  f.lead_periods = 1.0;
  f.window_s = 0.30;
  f.length_time_s = 0.5;
  f.length_min_m = 0.25;
  f.length_max_m = 0.6;
  f.damping = 0.8;
  f.max_approach_rad = 0.35;
  return f;
}

// The files' controller as a session runs it (yaw-rate output).
const FrenetPursuitParams & filesController()
{
  static const FrenetPursuitParams p = simController(pluginParams(kSimFiles, "steering_law"));
  return p;
}

// A law by name: pp (the files' pure pursuit), ff (feed-forward plus feedback, chosenFfFb() with
// the FFFB_* overrides); a suffix _pred makes the yaw rate for the predicted speed.
FrenetPursuitParams lawParams(const std::string & name)
{
  FrenetPursuitParams p = filesController();
  const bool pred = name.size() > 5 && name.substr(name.size() - 5) == "_pred";
  const std::string law = pred ? name.substr(0, name.size() - 5) : name;
  if (law == "ff") {
    p.steering_law = SteeringLaw::kFeedforwardFeedback;
    p.fffb = chosenFfFb();
    p.fffb.lead_s = envNum("FFFB_LEAD", p.fffb.lead_s);
    p.fffb.lead_periods = envNum("FFFB_LEADP", p.fffb.lead_periods);
    p.fffb.window_s = envNum("FFFB_WINDOW", p.fffb.window_s);
    p.fffb.length_time_s = envNum("FFFB_LT", p.fffb.length_time_s);
    p.fffb.length_min_m = envNum("FFFB_LMIN", p.fffb.length_min_m);
    p.fffb.length_max_m = envNum("FFFB_LMAX", p.fffb.length_max_m);
    p.fffb.damping = envNum("FFFB_DAMP", p.fffb.damping);
    p.fffb.max_approach_rad = envNum("FFFB_APPROACH", p.fffb.max_approach_rad);
    p.fffb.feedforward_manoeuvre = envNum("FFFB_MANOEUVRE", 1.0) > 0.5;
    p.pursuit.latency_s = envNum("FFFB_LAT", p.pursuit.latency_s);
    // Exploration: the re-plan rules (from the held state within these errors).
    p.start_from_held_max_lateral_error_m =
      envNum("FFFB_HELD_LAT", p.start_from_held_max_lateral_error_m);
    p.start_from_held_max_heading_error_rad =
      envNum("FFFB_HELD_HEAD", p.start_from_held_max_heading_error_rad);
  }
  if (pred) {
    p.yaw_rate_speed = YawRateSpeed::kPredicted;
  }
  return p;
}

// Plant and chain variants (robustness).
struct Variant
{
  const char * name;
  double dead_factor;      // both dead times
  double speed_lag_s;      // < 0: simPlant's
  double smoother_rate;    // angular limit, rad/s^2 per the smoother's nominal 20 Hz tick; 0: none
  double yaw_rate_gain;
};

const std::vector<Variant> kVariants = {
  {"measured", 1.0, -1.0, 3.2, 1.0},
  {"dead_x1.6", 1.6, -1.0, 3.2, 1.0},
  {"speed_lag_0.10", 1.0, 0.10, 3.2, 1.0},
  {"speed_lag_0.25", 1.0, 0.25, 3.2, 1.0},
  {"smoother_off", 1.0, -1.0, 0.0, 1.0},
  {"smoother_1.6", 1.0, -1.0, 1.6, 1.0},
  {"yaw_gain_0.9", 1.0, -1.0, 3.2, 0.9},
  {"yaw_gain_1.1", 1.0, -1.0, 3.2, 1.1},
};

const Variant & variantByName(const std::string & name)
{
  for (const auto & v : kVariants) {
    if (name == v.name) {
      return v;
    }
  }
  return kVariants.front();
}

// The command chain in speed and rate mode, as far as it is sourced (D10 + step 12):
// odometry at 25 Hz of sim time (step 12; the pose age 0-40 ms), the velocity smoother's
// sample-and-hold at its 20 Hz of wall time = half the controller's period in sim time (10 Hz of
// wall time) with its limits per tick (3.2 rad/s^2 and 6.0 m/s^2 times its nominal 0.05 s, as
// Nav2's smoother applies them whatever the sim period: 0.16 rad/s and 0.30 m/s per tick),
// |angular| <= 2.0. No extra chain dead time and no monitor hold: simPlant()'s 0.05 s steering
// dead time is measured from the controller's output and holds the smoother's and the monitor's
// hop. Not sourced for this mode: the monitor's pace (each command passes here), a heading lag
// against the course (0 here; the step-12 value was the earlier drive's).
ChainSettings simChain(double period_s, const Variant & v)
{
  ChainSettings c;
  c.odom_period_s = 0.0401;
  c.odom_phase_s = 0.0103;
  c.smoother_period_s = 0.5 * period_s;
  c.smoother_phase_s = 0.4 * c.smoother_period_s;
  c.smoother_max_du = v.smoother_rate * 0.05;
  c.smoother_max_dv = 6.0 * 0.05;
  c.smoother_max_u = 2.0;
  return c;
}

SimConfig lawConfig(const FrenetPursuitParams & p, double period_s, unsigned seed,
  const Variant & v)
{
  SimConfig c;
  c.seed = seed;
  c.control_rate_hz = 1.0 / period_s;
  c.vehicle = simPlant();
  c.vehicle.steer_delay_s *= v.dead_factor;
  c.vehicle.speed_delay_s *= v.dead_factor;
  if (v.speed_lag_s >= 0.0) {
    c.vehicle.speed_lag_s = v.speed_lag_s;
  }
  c.vehicle.yaw_rate_gain = v.yaw_rate_gain;
  c.controller = p;
  return c;
}

// The cases.
struct Case
{
  std::string name;
  std::vector<std::vector<hall::Piece>> legs;
  LapStart start;
  double v_max{0.0};   // > 0: the profile's top speed instead of the files'
};

std::vector<hall::Piece> lapRoute()
{
  return hall::route({"loop/F0", "loop/F1", "loop/F2", "loop/F3", "loop/F4", "loop/F0"});
}

// loop/F4's arc (r 2.2 m, left) from u metres into it to its end, then 0.6 m straight.
std::vector<hall::Piece> loopArcFrom(double before_m, double inside_m)
{
  const double pi = 3.141593;
  const double k = 0.454545;
  std::vector<hall::Piece> out;
  if (before_m > 0.0) {
    out.push_back(hall::straight(-2.5 + before_m, 2.2, pi, before_m));
  }
  // Arc start pose at inside_m along the arc that starts at (-2.5, 2.2) heading pi.
  const double th = pi + k * inside_m;
  const double x = -2.5 + (std::sin(th) - std::sin(pi)) / k;
  const double y = 2.2 - (std::cos(th) - std::cos(pi)) / k;
  out.push_back(hall::Piece{"loop/F4 arc", false, {{true, x, y, th, 6.9115 - inside_m, k}}});
  out.push_back(hall::straight(-2.5, -2.2, 0.0, 0.6));
  return out;
}

Case makeCase(const std::string & name)
{
  Case c;
  c.name = name;
  if (name == "lap") {
    c.legs = {lapRoute()};
  } else if (name == "junA") {
    c.legs = {hall::route({"loop/F0", "J1/through_left", "cross/F0", "J2/side_right", "loop/B2",
          "loop/B1"})};
  } else if (name == "junB") {
    c.legs = {hall::route({"loop/B2", "J1/through_right", "cross/F0", "J2/side_left", "loop/F4",
          "loop/F0"})};
  } else if (name == "simlap") {
    // The simulator's lane_keep_lap: two legs, every junction turn left (r 1.10 m).
    const double pi = 3.141593;
    std::vector<hall::Piece> leg1 = {hall::straight(-2.38, -2.2, 0.0, 2.48)};
    for (const char * id : {"J1/through_left", "cross/F0", "J2/side_left"}) {
      leg1.push_back(hall::pieces().at(id));
    }
    leg1.push_back(hall::straight(0.1, 2.2, pi, 1.27));
    std::vector<hall::Piece> leg2 = {hall::straight(-1.17, 2.2, pi, 1.33),
      hall::Piece{"loop/F4 arc", false, {{true, -2.5, 2.2, pi, 6.9115, 0.454545}}},
      hall::straight(-2.5, -2.2, 0.0, 0.12)};
    c.legs = {leg1, leg2};
  } else if (name == "straight") {
    c.legs = {{hall::straight(0.0, 0.0, 0.0, 12.0)}};
  } else if (name == "off0.10") {
    c.legs = {{hall::straight(0.0, 0.0, 0.0, 12.0)}};
    c.start.lateral = 0.10;
  } else if (name == "off0.30") {
    c.legs = {{hall::straight(0.0, 0.0, 0.0, 12.0)}};
    c.start.lateral = 0.30;
  } else if (name == "head20") {
    c.legs = {{hall::straight(0.0, 0.0, 0.0, 12.0)}};
    c.start.heading = 20.0 * M_PI / 180.0;
  } else if (name == "off0.10_head20") {
    // Beside the lane and turned further away from it.
    c.legs = {{hall::straight(0.0, 0.0, 0.0, 12.0)}};
    c.start.lateral = 0.10;
    c.start.heading = 20.0 * M_PI / 180.0;
  } else if (name == "off0.30_head20") {
    c.legs = {{hall::straight(0.0, 0.0, 0.0, 12.0)}};
    c.start.lateral = 0.30;
    c.start.heading = 20.0 * M_PI / 180.0;
  } else if (name == "arc_before") {
    c.legs = {loopArcFrom(0.3, 0.0)};
  } else if (name == "arc_inside") {
    c.legs = {loopArcFrom(0.0, 0.6)};
  } else if (name == "stop_straight") {
    c.legs = {{hall::straight(0.0, 0.0, 0.0, 8.0)}};
  } else if (name == "stop_curve") {
    // 2.4 m straight into loop/F2's arc (r 2.2 m, left), ending 3.0 m into it.
    c.legs = {{hall::straight(-0.5, -2.2, 0.0, 3.0),
        hall::Piece{"loop/F2 arc part", false, {{true, 2.5, -2.2, 0.0, 3.0, 0.454545}}}}};
  } else if (name == "lap0.30") {
    c.legs = {lapRoute()};
    c.v_max = 0.30;
  }
  return c;
}

struct Agg
{
  int runs{0};
  bool finished{true};
  double max{0.0}, p95{0.0}, p95_sum{0.0};
  double straight_max{0.0}, curve_max{0.0}, junction_max{0.0};
  double straight_p95{0.0}, curve_p95{0.0}, junction_p95{0.0};
  double worst_e{0.0};
  int worst_leg{0};
  double worst_s{0.0};
  int worst_section{0};
  std::string worst_run;
  double rev{0.0}, rate{0.0}, jrev{0.0}, jrate{0.0};   // means over the runs
  double capture{0.0}, overshoot{0.0};                 // largest
  double stop_along_min{1e9}, stop_along_max{-1e9}, stop_lat{0.0};
};

void add(Agg & a, const LapResult & r, const std::string & run)
{
  ++a.runs;
  a.finished = a.finished && r.finished;
  if (r.all.max > a.max) {
    a.max = r.all.max;
    a.worst_e = r.worst_e;
    a.worst_leg = r.worst_leg;
    a.worst_s = r.worst_s;
    a.worst_section = r.worst_section;
    a.worst_run = run;
  }
  a.p95 = std::max(a.p95, r.all.p95);
  a.p95_sum += r.all.p95;
  a.straight_max = std::max(a.straight_max, r.straight.max);
  a.curve_max = std::max(a.curve_max, r.curve.max);
  a.junction_max = std::max(a.junction_max, r.junction.max);
  a.straight_p95 = std::max(a.straight_p95, r.straight.p95);
  a.curve_p95 = std::max(a.curve_p95, r.curve.p95);
  a.junction_p95 = std::max(a.junction_p95, r.junction.p95);
  a.rev += r.kappa_reversals_per_s;
  a.rate += r.kappa_rate_mean;
  a.jrev += r.junction_kappa_reversals_per_s;
  a.jrate += r.junction_kappa_rate_mean;
  a.capture = std::max(a.capture, r.capture_distance);
  a.overshoot = std::max(a.overshoot, r.overshoot);
  a.stop_along_min = std::min(a.stop_along_min, r.stop_along);
  a.stop_along_max = std::max(a.stop_along_max, r.stop_along);
  a.stop_lat = std::max(a.stop_lat, std::fabs(r.stop_lateral));
}

Agg runCase(const std::string & law, const Case & c, const std::vector<double> & periods,
  int seeds, const Variant & v)
{
  Agg a;
  FrenetPursuitParams p = lawParams(law);
  if (c.v_max > 0.0) {
    p.planner.speed.v_max = c.v_max;
  }
  for (double period : periods) {
    for (int seed = 1; seed <= seeds; ++seed) {
      SimConfig cfg = lawConfig(p, period, static_cast<unsigned>(seed), v);
      // STEER_DUMP=<prefix>: seed 1's samples (t, s, e, v, curvature command, section) as CSV.
      const char * dump = std::getenv("STEER_DUMP");
      cfg.record = dump != nullptr && *dump != '\0' && seed == 1;
      const LapResult r = runLap(c.legs, cfg, simChain(period, v), 150.0, c.start);
      if (cfg.record) {
        char name[256];
        std::snprintf(name, sizeof(name), "%s_%s_%s_%s_%.3f.csv", dump, law.c_str(),
          c.name.c_str(), v.name, period);
        if (FILE * f = std::fopen(name, "w")) {
          for (const auto & sm : r.samples) {
            std::fprintf(f, "%.3f,%.4f,%.5f,%.3f,%.4f,%d\n", sm.t, sm.s, sm.e, sm.v, sm.kappa_cmd,
              sm.section);
          }
          std::fclose(f);
        }
        std::snprintf(name, sizeof(name), "%s_%s_%s_%s_%.3f_cyc.csv", dump, law.c_str(),
          c.name.c_str(), v.name, period);
        if (FILE * f = std::fopen(name, "w")) {
          for (const auto & cy : r.cycle_log) {
            std::fprintf(f, "%.3f,%.4f,%.3f,%.4f,%.4f,%.4f,%.4f,%.0f,%.4f\n", cy[0], cy[1], cy[2],
              cy[3], cy[4], cy[5], cy[6], cy[7], cy[8]);
          }
          std::fclose(f);
        }
      }
      char run[64];
      std::snprintf(run, sizeof(run), "%.3f/%d", period, seed);
      add(a, r, run);
    }
  }
  return a;
}

const char * sectionName(int s)
{
  return s == hall::kStraight ? "straight" : s == hall::kCurve ? "curve" : "junction";
}

void printAgg(const std::string & law, const std::string & label, const Agg & a)
{
  const double n = std::max(1, a.runs);
  std::printf("[law] %-7s %-15s %s | max %.1f p95 %.1f (mean %.1f) | straight %.1f/%.1f curve "
    "%.1f/%.1f junction %.1f/%.1f (max/p95) | worst %+.1f leg %d s %.2f %s (%s) | k rev/s %.1f "
    "|dk|/s %.2f, junction %.1f %.2f | capture %.2f m overshoot %.1f | stop along %+.1f..%+.1f "
    "across %.1f cm\n",
    law.c_str(), label.c_str(), a.finished ? "ok  " : "FAIL", 100 * a.max, 100 * a.p95,
    100 * a.p95_sum / n, 100 * a.straight_max, 100 * a.straight_p95, 100 * a.curve_max,
    100 * a.curve_p95, 100 * a.junction_max, 100 * a.junction_p95, 100 * a.worst_e, a.worst_leg,
    a.worst_s, sectionName(a.worst_section), a.worst_run.c_str(), a.rev / n, a.rate / n,
    a.jrev / n, a.jrate / n, a.capture, 100 * a.overshoot, 100 * a.stop_along_min,
    100 * a.stop_along_max, 100 * a.stop_lat);
  std::fflush(stdout);
}

std::vector<double> envPeriods()
{
  std::vector<double> out;
  for (const auto & s : envList("STEER_PERIODS", {"0.025", "0.05", "0.1"})) {
    out.push_back(std::stod(s));
  }
  return out;
}

class SteeringLawModel : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

}  // namespace

// The selection parameter: pure pursuit unless the file says otherwise (the simulator's and the
// rover's files say nothing); the law's values through the plugin; a wrong name is refused.
TEST_F(SteeringLawModel, SelectionParameterAndDefault)
{
  EXPECT_EQ(FrenetPursuitParams().steering_law,
    frenet_pursuit_controller::SteeringLaw::kPurePursuit);
  EXPECT_EQ(FrenetPursuitParams().yaw_rate_speed, YawRateSpeed::kCommand);
  const FrenetPursuitParams sim = pluginParams(kSimFiles, "law_default_sim");
  EXPECT_EQ(sim.steering_law, frenet_pursuit_controller::SteeringLaw::kPurePursuit);
  EXPECT_EQ(sim.yaw_rate_speed, YawRateSpeed::kCommand);
  const FrenetPursuitParams rover = pluginParams(kRoverFiles, "law_default_rover");
  EXPECT_EQ(rover.steering_law, frenet_pursuit_controller::SteeringLaw::kPurePursuit);

  const FrenetPursuitParams ff = pluginParamsWith(kSimFiles, "law_ff", {
      rclcpp::Parameter("FollowLane.steering_law", "feedforward_feedback"),
      rclcpp::Parameter("FollowLane.ff_lead_s", 0.07),
      rclcpp::Parameter("FollowLane.ff_window_s", 0.3),
      rclcpp::Parameter("FollowLane.fb_length_time_s", 0.4),
      rclcpp::Parameter("FollowLane.fb_length_min_m", 0.2),
      rclcpp::Parameter("FollowLane.fb_length_max_m", 0.7),
      rclcpp::Parameter("FollowLane.fb_damping", 0.9),
      rclcpp::Parameter("FollowLane.fb_max_approach_rad", 0.3),
      rclcpp::Parameter("FollowLane.yaw_rate_speed", "predicted")});
  EXPECT_EQ(ff.steering_law, frenet_pursuit_controller::SteeringLaw::kFeedforwardFeedback);
  EXPECT_DOUBLE_EQ(ff.fffb.lead_s, 0.07);
  EXPECT_DOUBLE_EQ(ff.fffb.window_s, 0.3);
  EXPECT_DOUBLE_EQ(ff.fffb.length_time_s, 0.4);
  EXPECT_DOUBLE_EQ(ff.fffb.length_min_m, 0.2);
  EXPECT_DOUBLE_EQ(ff.fffb.length_max_m, 0.7);
  EXPECT_DOUBLE_EQ(ff.fffb.damping, 0.9);
  EXPECT_DOUBLE_EQ(ff.fffb.max_approach_rad, 0.3);
  EXPECT_EQ(ff.yaw_rate_speed, YawRateSpeed::kPredicted);
  // Everything else as the files give it.
  EXPECT_DOUBLE_EQ(ff.pursuit.latency_s, sim.pursuit.latency_s);
  EXPECT_DOUBLE_EQ(ff.pursuit.lookahead_max_m, sim.pursuit.lookahead_max_m);

  EXPECT_THROW(pluginParamsWith(kSimFiles, "law_bad",
      {rclcpp::Parameter("FollowLane.steering_law", "stanley")}), std::exception);
  EXPECT_THROW(pluginParamsWith(kSimFiles, "law_bad_yaw",
      {rclcpp::Parameter("FollowLane.yaw_rate_speed", "true")}), std::exception);
}

// The comparison's main result (model, 2026-12-12): on the junction routes, over the control
// periods 0.025-0.1 s and two seeds, the feed-forward law's largest lane deviation is at most
// three quarters of pure pursuit's (2.1 against 4.3 cm), no zone of it is worse by more than
// 0.5 cm, and it finishes every run; a start 0.30 m beside the lane converges.
TEST_F(SteeringLawModel, FeedforwardFeedbackCutsTheJunctionDeviation)
{
  const Variant & v = kVariants.front();
  const std::vector<double> periods = {0.025, 0.05, 0.1};
  for (const char * name : {"junA", "junB"}) {
    const Agg pp = runCase("pp", makeCase(name), periods, 2, v);
    const Agg ff = runCase("ff", makeCase(name), periods, 2, v);
    printAgg("pp", name, pp);
    printAgg("ff", name, ff);
    SCOPED_TRACE(name);
    EXPECT_TRUE(pp.finished);
    EXPECT_TRUE(ff.finished);
    EXPECT_LE(ff.max, 0.75 * pp.max);
    EXPECT_LE(ff.max, 0.03);
    EXPECT_LE(ff.straight_max, pp.straight_max + 0.005);
    EXPECT_LE(ff.curve_max, pp.curve_max + 0.005);
    EXPECT_LE(ff.junction_max, pp.junction_max + 0.005);
  }
  const Agg start = runCase("ff", makeCase("off0.30"), periods, 2, v);
  printAgg("ff", "off0.30", start);
  EXPECT_TRUE(start.finished);
  EXPECT_GT(start.capture, 0.0);
  EXPECT_LE(start.overshoot, 0.02);
}

// Not run by default: the comparison. STEER_LAWS (pp, ff, pp_pred, ff_pred; default pp,ff),
// STEER_CASES (makeCase names), STEER_VARIANTS (kVariants names; default measured),
// STEER_PERIODS, STEER_SEEDS (count, default 3); FFFB_LEAD, FFFB_WINDOW, FFFB_LT, FFFB_LMIN,
// FFFB_LMAX, FFFB_DAMP, FFFB_APPROACH, FFFB_LAT override the feed-forward law's values;
// STEER_ROBUST=1 prints, per law and variant, the worst over the cases instead.
TEST_F(SteeringLawModel, DISABLED_Compare)
{
  const auto laws = envList("STEER_LAWS", {"pp", "ff"});
  const auto cases = envList("STEER_CASES", {"lap", "junA", "junB", "simlap"});
  const auto variants = envList("STEER_VARIANTS", {"measured"});
  const auto periods = envPeriods();
  const int seeds = static_cast<int>(envNum("STEER_SEEDS", 3));
  const bool robust = envNum("STEER_ROBUST", 0) > 0.5;
  const FeedforwardFeedbackParams f = lawParams("ff").fffb;
  std::printf("[law] ff values: lead %.3f s + %.2f periods, window %.3f s, length %.2f s in "
    "[%.2f, %.2f] m, damping %.2f, approach %.2f rad, latency %.3f s; pp: look-ahead %.2f s cap "
    "%.2f m, latency %.3f s\n", f.lead_s, f.lead_periods, f.window_s, f.length_time_s,
    f.length_min_m, f.length_max_m, f.damping, f.max_approach_rad,
    lawParams("ff").pursuit.latency_s, filesController().pursuit.lookahead_time_s,
    filesController().pursuit.lookahead_max_m, filesController().pursuit.latency_s);
  for (const auto & vname : variants) {
    const Variant & v = variantByName(vname);
    for (const auto & law : laws) {
      Agg worst;
      for (const auto & cname : cases) {
        const Agg a = runCase(law, makeCase(cname), periods, seeds, v);
        if (!robust) {
          printAgg(law, cname + (variants.size() > 1 ? "@" + vname : ""), a);
        } else {
          worst.finished = worst.finished && a.finished;
          worst.runs += a.runs;
          if (a.max > worst.max) {
            worst.max = a.max;
            worst.worst_e = a.worst_e;
            worst.worst_leg = a.worst_leg;
            worst.worst_s = a.worst_s;
            worst.worst_section = a.worst_section;
            worst.worst_run = cname + " " + a.worst_run;
          }
          worst.p95 = std::max(worst.p95, a.p95);
          worst.p95_sum += a.p95_sum;
          worst.straight_max = std::max(worst.straight_max, a.straight_max);
          worst.curve_max = std::max(worst.curve_max, a.curve_max);
          worst.junction_max = std::max(worst.junction_max, a.junction_max);
          worst.straight_p95 = std::max(worst.straight_p95, a.straight_p95);
          worst.curve_p95 = std::max(worst.curve_p95, a.curve_p95);
          worst.junction_p95 = std::max(worst.junction_p95, a.junction_p95);
          worst.rev += a.rev;
          worst.rate += a.rate;
          worst.jrev += a.jrev;
          worst.jrate += a.jrate;
          worst.capture = std::max(worst.capture, a.capture);
          worst.overshoot = std::max(worst.overshoot, a.overshoot);
          worst.stop_lat = std::max(worst.stop_lat, a.stop_lat);
          worst.stop_along_min = std::min(worst.stop_along_min, a.stop_along_min);
          worst.stop_along_max = std::max(worst.stop_along_max, a.stop_along_max);
        }
      }
      if (robust) {
        printAgg(law, vname, worst);
      }
    }
  }
}

// Not run by default: the reference line's curvature (route path of chords, nodes 0.25 m apart)
// against the true lane's at J1/through_left's entry and exit and loop/F2's arc entry, as the
// point value and as the window mean the law takes (1.0 m/s in the junction, 1.48 m/s in the
// loop: windows 0.20 and 0.30 m).
TEST_F(SteeringLawModel, DISABLED_ReferenceCurvature)
{
  const auto route = hall::route({"loop/F0", "J1/through_left", "cross/F0"});
  const auto truth = hall::trueCentre(route);
  ReferenceLine ref;
  ASSERT_EQ(ref.build(hall::routePath(route), ReferenceLineParams()), "");
  FrenetPlanner planner;
  FrenetState st;
  st.v = 1.0;
  const Trajectory traj = planner.plan(ref, st, 1.0, ref.length(), CollisionFn{});
  std::printf("%7s %8s %8s %8s %8s\n", "s", "true", "point", "mean0.2", "mean0.4");
  for (double s = 2.0; s <= 5.0 + 1e-9; s += 0.02) {
    const auto & tp = truth[std::min(truth.size() - 1, static_cast<std::size_t>(s / 0.005))];
    std::printf("%7.2f %8.3f %8.3f %8.3f %8.3f\n", s, tp.kappa, traj.cartesian(ref, s).kappa,
      meanTrajectoryCurvature(ref, traj, s - 0.1, s + 0.1, 0.02),
      meanTrajectoryCurvature(ref, traj, s - 0.2, s + 0.2, 0.02));
  }
}

// Not run by default: the standing offset in a steady curve (r 2.2 m, two turns, at the curve's
// speed) with the drive's yaw-rate gain 0.9 / 1.0 / 1.1, per law: the mean signed lateral error
// (left = inside positive) over the last turn.
TEST_F(SteeringLawModel, DISABLED_SteadyCurveOffset)
{
  const auto laws = envList("STEER_LAWS", {"pp", "ff"});
  const std::vector<std::vector<hall::Piece>> legs = {{hall::straight(-2.5, -2.2, 0.0, 2.0),
    hall::Piece{"circle", false, {{true, -0.5, -2.2, 0.0, 4.0 * M_PI * 2.2, 0.454545}}},
    hall::straight(-0.5, -2.2, 0.0, 0.6)}};
  for (const auto & law : laws) {
    for (double gain : {0.9, 1.0, 1.1}) {
      for (double period : envPeriods()) {
        Variant v = kVariants.front();
        v.yaw_rate_gain = gain;
        SimConfig cfg = lawConfig(lawParams(law), period, 1, v);
        cfg.record = true;
        const LapResult r = runLap(legs, cfg, simChain(period, v));
        // The second turn: true s from 2.0 + 2 pi r to 2.0 + 4 pi r.
        const double c = 2.0 * M_PI * 2.2;
        double sum = 0.0;
        int n = 0;
        double vsum = 0.0;
        for (const auto & sm : r.samples) {
          if (sm.s > 2.0 + c && sm.s < 2.0 + 2.0 * c) {
            sum += sm.e;
            vsum += sm.v;
            ++n;
          }
        }
        std::printf("[steady] %-7s gain %.1f period %.3f: mean offset %+.2f cm (inside +) at "
          "%.2f m/s, %s\n", law.c_str(), gain, period, n ? 100 * sum / n : 0.0,
          n ? vsum / n : 0.0, r.finished ? "ok" : "NOT FINISHED");
      }
    }
  }
}
