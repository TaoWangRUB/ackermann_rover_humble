// Closed-loop harness for tests: FrenetPursuit drives the VehicleModel along a
// route path made like the route server's; the error is measured from the
// vehicle's true rear-axle position to the true lane centre (arcs, not chords).
#ifndef FRENET_PURSUIT_CONTROLLER__TEST__CLOSED_LOOP_HPP_
#define FRENET_PURSUIT_CONTROLLER__TEST__CLOSED_LOOP_HPP_

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "frenet_pursuit_controller/frenet_pursuit.hpp"
#include "frenet_pursuit_controller/vehicle_model.hpp"
#include "hall_routes.hpp"

namespace closed_loop
{

using namespace frenet_pursuit_controller;  // NOLINT

struct Scenario
{
  std::string name;
  std::vector<hall::Piece> route;
  double start_lateral{0.0};   ///< m, left of the lane positive
  double start_heading{0.0};   ///< rad, relative to the lane
  double step_at_s{-1.0};      ///< sideways jump of the vehicle when its true s passes this
  double step_m{0.03};
  double t_max{150.0};
  CollisionFn collides;        ///< in the path frame (here the course frame)
  /// The true obstacles for the clearance check, when the controller's view (collides) differs
  /// from them (e.g. an obstacle that appears only once a sensor reaches it); empty = collides.
  CollisionFn truth_collides;
  CollisionFn in_band;         ///< the footprint grown by the pass clearance (lane borrowing)
  ViewFn in_view;              ///< the footprint at a pose is in view of the sensor (D15); empty: none
  /// Called at every control cycle before the controller, with the time and the true pose (lets
  /// a scenario change what the controller sees).
  std::function<void(double t, const Pose2 & truth)> on_cycle;
  /// Called at every control cycle after on_cycle and before the controller, with the controller
  /// itself (the controller server around it: a progress check, a reset after a failed goal, a
  /// new path); returning true skips the controller this cycle and commands a stop (speed and
  /// angular command 0, as the server's zero velocity and a recovery's wait).
  std::function<bool(double t, const Pose2 & truth, FrenetPursuit & ctrl)> intervene;
  /// The path the controller gets, if not the route's own (e.g. cut where the goal is);
  /// errors are still measured against the route's true centre.
  std::vector<Point2> path;
  /// Optional observers, without effect on the run: the result of every control cycle, and
  /// the true pose at every plant sample with the controller (its reference line and held
  /// trajectory).
  std::function<void(double t, const StepResult & r)> on_result;
  std::function<void(double t, const Pose2 & true_pose, const FrenetPursuit & ctrl)> on_sample;
};

struct SimConfig
{
  double control_rate_hz{10.0};
  double pose_noise_m{0.002};
  double yaw_noise_rad{0.003};
  double speed_noise_mps{0.01};
  double yaw_rate_noise_radps{0.02};
  unsigned seed{1};
  bool record{false};
  /// Also move the plant to every control time and check the clearance there when the period is
  /// not a multiple of the 0.01 s sample step; otherwise the pose read at a cycle is the last
  /// sample's, up to 0.01 s old. That extra sample is left out of the error statistics.
  bool sample_at_cycle{false};
  VehicleModelParams vehicle;
  FrenetPursuitParams controller;
};

struct Stats
{
  int n{0};
  double mean{0.0};
  double p95{0.0};
  double max{0.0};
  double p50{0.0};
};

inline Stats summarise(std::vector<double> v)
{
  Stats s;
  s.n = static_cast<int>(v.size());
  if (v.empty()) {
    return s;
  }
  std::sort(v.begin(), v.end());
  double sum = 0.0;
  for (double x : v) {
    sum += x;
  }
  s.mean = sum / v.size();
  s.p95 = v[std::min(v.size() - 1, static_cast<std::size_t>(std::ceil(0.95 * v.size())) - 1)];
  s.max = v.back();
  s.p50 = v[(v.size() - 1) / 2];
  return s;
}

struct Result
{
  bool finished{false};
  Stats straight, curve, junction, turn, all;   // |lateral error| after capture, while moving
  double capture_distance{0.0};  // driven until |e| < 0.02 m the first time
  double overshoot{0.0};         // largest error on the other side after the capture
  double step_peak{0.0};         // largest |e| after the step
  double step_settle{0.0};       // driven after the step until |e| < 0.01 m
  double max_cmd_curvature{0.0};
  int cmd_between_zero_and_min{0};
  int cmd_negative{0};
  int cmd_over_curvature{0};
  int cmd_count{0};
  double stop_along{0.0};        // final true s minus the route length (negative: short)
  double stop_lateral{0.0};
  double drive_time{0.0};
  int replans{0};
  int replans_from_measured{0};
  double top_speed_straight{0.0};  // true speed, largest per section
  double top_speed_curve{0.0};
  double top_speed_junction{0.0};
  double fast_speed{1.9};          // time spent at or above this true speed:
  double time_fast{0.0};
  double min_obstacle_clearance{1e9};
  std::vector<double> plan_us;
  std::vector<double> track_us;
  struct Sample
  {
    double t, s, e, v, kappa_cmd;
    int section;
  };
  std::vector<Sample> samples;   ///< filled when SimConfig::record is set
  /// One per control cycle, filled when SimConfig::record is set.
  struct Cycle
  {
    double t;
    double s;           ///< the controller's s of the vehicle
    double e_true;      ///< true offset of base_link from the true lane centre (left positive)
    double d_meas;      ///< the controller's measured offset from its reference line
    double d_plan;      ///< the held trajectory's offset at s (after this cycle's re-plan)
    double v_cmd;
    double v_true;
    double remaining;   ///< from where the speed command takes effect to the planned stop
    double s_stop;      ///< the held profile's stop
    double kappa_cmd;
    double kappa_lane;  ///< the true lane centre's curvature at the vehicle (0 on straights)
    double a_lat;       ///< the vehicle's true lateral acceleration (speed x yaw rate)
    ReplanReason replan;
    bool from_held;
    bool obstacle_stop;
  };
  std::vector<Cycle> cycles;
};

/// Nearest point of the true centre, searched around index hint.
inline std::size_t nearestTrue(
  const std::vector<hall::TruePoint> & c, double x, double y, std::size_t hint,
  std::size_t back = 60, std::size_t fwd = 400)
{
  const std::size_t lo = hint > back ? hint - back : 0;
  const std::size_t hi = std::min(c.size() - 1, hint + fwd);
  std::size_t best = lo;
  double bd = 1e18;
  for (std::size_t i = lo; i <= hi; ++i) {
    const double d = (c[i].x - x) * (c[i].x - x) + (c[i].y - y) * (c[i].y - y);
    if (d < bd) {
      bd = d;
      best = i;
    }
  }
  return best;
}

inline double signedOffset(const hall::TruePoint & p, double x, double y)
{
  return -(x - p.x) * std::sin(p.theta) + (y - p.y) * std::cos(p.theta);
}

inline Result run(const Scenario & sc, const SimConfig & cfg, Pose2 * final_pose = nullptr)
{
  Result res;
  const auto truth = hall::trueCentre(sc.route);
  const double route_len = truth.back().s;
  const auto path = sc.path.empty() ? hall::routePath(sc.route) : sc.path;

  FrenetPursuitParams cp = cfg.controller;
  cp.control_period_s = 1.0 / cfg.control_rate_hz;
  FrenetPursuit ctrl(cp);
  if (!ctrl.setPath(path).empty()) {
    return res;
  }

  const auto & t0 = truth.front();
  Pose2 start{t0.x - sc.start_lateral * std::sin(t0.theta),
    t0.y + sc.start_lateral * std::cos(t0.theta), t0.theta + sc.start_heading};
  VehicleModel veh(cfg.vehicle);
  veh.reset(start);

  std::mt19937 rng(cfg.seed);
  std::normal_distribution<double> n01(0.0, 1.0);
  const double dt = cp.control_period_s;
  const double sample_dt = 0.01;
  const double v_min = cp.planner.speed.v_min;

  std::size_t hint = 0;
  bool captured = false;
  double driven = 0.0;
  double capture_sign = 0.0;
  bool step_done = sc.step_at_s < 0.0;
  double step_driven_at = 0.0;
  bool step_settled = sc.step_at_s < 0.0;
  double stopped_since = -1.0;
  Pose2 last = start;
  std::vector<double> e_straight, e_curve, e_junction, e_all;

  double t = 0.0;
  while (t < sc.t_max) {
    // Control cycle: noisy measurement, command.
    const Pose2 tp = veh.pose();
    if (sc.on_cycle) {
      sc.on_cycle(t, tp);
    }
    Pose2 meas{tp.x + cfg.pose_noise_m * n01(rng), tp.y + cfg.pose_noise_m * n01(rng),
      normalizeAngle(tp.yaw + cfg.yaw_noise_rad * n01(rng))};
    const double v_meas = veh.speed() + cfg.speed_noise_mps * n01(rng);
    const double w_meas = veh.yawRate() + cfg.yaw_rate_noise_radps * n01(rng);
    if (sc.intervene && sc.intervene(t, tp, ctrl)) {
      // The controller is not called: the rover gets a stop (and keeps the plant running).
      veh.command(t, 0.0, 0.0);
      const double t_next = t + dt;
      for (double ts = t + sample_dt; ts <= t_next + 1e-9; ts += sample_dt) {
        veh.advanceTo(std::min(ts, t_next));
        const Pose2 p = veh.pose();
        driven += std::hypot(p.x - last.x, p.y - last.y);
        last = p;
        hint = nearestTrue(truth, p.x, p.y, hint);
        const CollisionFn & truth_fn = sc.truth_collides ? sc.truth_collides : sc.collides;
        if (truth_fn && truth_fn(p.x, p.y, p.yaw)) {
          res.min_obstacle_clearance = 0.0;
        }
        if (sc.on_sample) {
          sc.on_sample(ts, p, ctrl);
        }
      }
      veh.advanceTo(t_next);
      t = t_next;
      stopped_since = -1.0;
      continue;
    }
    const StepResult r = ctrl.step(meas, v_meas, w_meas, sc.collides, t, sc.in_band,
        sc.in_view);
    if (sc.on_result) {
      sc.on_result(t, r);
    }
    if (r.status != StepStatus::kOk) {
      std::printf("[%s] controller status %s at t %.2f\n", sc.name.c_str(), toString(r.status), t);
      break;
    }
    if (cfg.record) {
      hint = nearestTrue(truth, tp.x, tp.y, hint);
      const Trajectory & held = ctrl.trajectory();
      const double d_plan = held.d(r.s);
      res.cycles.push_back({t, r.s, signedOffset(truth[hint], tp.x, tp.y),
          r.lateral_error + d_plan, d_plan, r.v, veh.speed(), r.remaining, held.profile.sStop(),
          r.curvature, truth[hint].kappa, veh.speed() * veh.yawRate(), r.replan,
          r.start_from_held, held.obstacle_stop});
    }
    if (r.replan != ReplanReason::kNone) {
      ++res.replans;
      if (!r.start_from_held) {
        ++res.replans_from_measured;
      }
      res.plan_us.push_back(r.cycle_time_us);
    } else {
      res.track_us.push_back(r.cycle_time_us);
    }
    ++res.cmd_count;
    if (r.v < 0.0) {
      ++res.cmd_negative;
    }
    if (r.v > 1e-9 && r.v < v_min - 1e-9) {
      ++res.cmd_between_zero_and_min;
    }
    if (r.v > 1e-9) {
      const double k = std::fabs(r.curvature);
      res.max_cmd_curvature = std::max(res.max_cmd_curvature, k);
      if (k > cp.planner.max_curvature + 1e-9) {
        ++res.cmd_over_curvature;
      }
    }
    veh.command(t, r.v, r.angular);

    // Plant until the next cycle; sample the true error every sample_dt (and, with
    // sample_at_cycle, check the clearance at the next cycle when the period is not a multiple
    // of sample_dt).
    const double t_next = t + dt;
    std::vector<double> sample_times;
    for (double ts = t + sample_dt; ts <= t_next + 1e-9; ts += sample_dt) {
      sample_times.push_back(ts);
    }
    const std::size_t regular_samples = sample_times.size();
    if (cfg.sample_at_cycle && (sample_times.empty() || sample_times.back() < t_next - 1e-9)) {
      sample_times.push_back(t_next);
    }
    for (std::size_t i = 0; i < sample_times.size(); ++i) {
      const double ts = sample_times[i];
      veh.advanceTo(std::min(ts, t_next));
      const Pose2 p = veh.pose();
      driven += std::hypot(p.x - last.x, p.y - last.y);
      last = p;
      hint = nearestTrue(truth, p.x, p.y, hint);
      const auto & tc = truth[hint];
      const double e = signedOffset(tc, p.x, p.y);
      const CollisionFn & truth_fn = sc.truth_collides ? sc.truth_collides : sc.collides;
      if (truth_fn) {
        // Clearance proxy: the collision function at the true pose must stay false.
        if (truth_fn(p.x, p.y, p.yaw)) {
          res.min_obstacle_clearance = 0.0;
        }
      }
      if (sc.on_sample) {
        sc.on_sample(ts, p, ctrl);
      }
      if (i >= regular_samples) {
        continue;
      }
      if (!step_done && tc.s >= sc.step_at_s) {
        veh.displace(-sc.step_m * std::sin(tc.theta), sc.step_m * std::cos(tc.theta));
        step_done = true;
        step_driven_at = driven;
        step_settled = false;
        last = veh.pose();
        continue;
      }
      if (step_done && sc.step_at_s >= 0.0) {
        res.step_peak = std::max(res.step_peak, std::fabs(e));
        if (!step_settled && std::fabs(e) < 0.01 && driven - step_driven_at > 0.02) {
          step_settled = true;
          res.step_settle = driven - step_driven_at;
        }
      }
      if (!captured) {
        if (capture_sign == 0.0 && std::fabs(e) > 1e-6) {
          capture_sign = e > 0 ? 1.0 : -1.0;
        }
        if (std::fabs(e) < 0.02) {
          captured = true;
          res.capture_distance = driven;
        }
      } else if (capture_sign != 0.0 && sc.start_lateral != 0.0 && e * capture_sign < 0.0 &&
        driven < res.capture_distance + 3.0)
      {
        res.overshoot = std::max(res.overshoot, std::fabs(e));
      }
      if (cfg.record) {
        res.samples.push_back({ts, tc.s, e, veh.speed(), r.v > 0 ? r.curvature : 0.0,
            tc.section});
      }
      if (veh.speed() > 0.05) {
        auto & top = tc.section == hall::kStraight ? res.top_speed_straight :
          (tc.section == hall::kCurve ? res.top_speed_curve : res.top_speed_junction);
        top = std::max(top, veh.speed());
        if (veh.speed() >= res.fast_speed) {
          res.time_fast += sample_dt;
        }
      }
      if (captured && veh.speed() > 0.05) {
        const double a = std::fabs(e);
        e_all.push_back(a);
        if (tc.section == hall::kStraight) {
          e_straight.push_back(a);
        } else if (tc.section == hall::kCurve) {
          e_curve.push_back(a);
        } else {
          e_junction.push_back(a);
        }
      }
    }
    t = t_next;
    if (veh.speed() > 0.01) {
      res.drive_time = t;
    }
    if (r.stopped_at_end && veh.speed() < 0.002) {
      if (stopped_since < 0.0) {
        stopped_since = t;
      } else if (t - stopped_since > 1.0) {
        res.finished = true;
        break;
      }
    } else {
      stopped_since = -1.0;
    }
  }

  const Pose2 p = veh.pose();
  if (final_pose) {
    *final_pose = p;
  }
  hint = nearestTrue(truth, p.x, p.y, hint);
  const auto & tc = truth[hint];
  res.stop_lateral = signedOffset(tc, p.x, p.y);
  // Along-track: past the last true point, use the end heading.
  const auto & te = truth.back();
  res.stop_along = (p.x - te.x) * std::cos(te.theta) + (p.y - te.y) * std::sin(te.theta);
  if (hint + 1 < truth.size()) {
    res.stop_along = tc.s - route_len +
      (p.x - tc.x) * std::cos(tc.theta) + (p.y - tc.y) * std::sin(tc.theta);
  }
  res.straight = summarise(e_straight);
  res.curve = summarise(e_curve);
  res.junction = summarise(e_junction);
  std::vector<double> turn = e_curve;
  turn.insert(turn.end(), e_junction.begin(), e_junction.end());
  res.turn = summarise(turn);
  res.all = summarise(e_all);
  return res;
}

inline void print(const std::string & label, const Result & r)
{
  std::printf("%-34s %s | straight p95 %4.1f max %4.1f | curve p95 %4.1f max %4.1f | "
    "junction p95 %4.1f max %4.1f | all max %4.1f cm | stop %+5.1f/%+5.1f cm | "
    "|k| max %.2f | %3d replans (%d measured) | %.1f s\n",
    label.c_str(), r.finished ? "ok  " : "FAIL",
    100 * r.straight.p95, 100 * r.straight.max, 100 * r.curve.p95, 100 * r.curve.max,
    100 * r.junction.p95, 100 * r.junction.max, 100 * r.all.max,
    100 * r.stop_along, 100 * r.stop_lateral, r.max_cmd_curvature, r.replans,
    r.replans_from_measured, r.drive_time);
}

}  // namespace closed_loop

#endif  // FRENET_PURSUIT_CONTROLLER__TEST__CLOSED_LOOP_HPP_
