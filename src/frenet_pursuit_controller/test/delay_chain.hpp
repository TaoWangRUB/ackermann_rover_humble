// The command chain between the controller and the drive, for the closed-loop model: what lies
// between the controller's output and the drive in a simulator session, as settings on top of
// the closed-loop harness (closed_loop.hpp). With every setting at its default the run is
// closed_loop::run's (test_sim_speed: DelayChain.DefaultsAreTheClosedLoopModel).
//
// The chain as measured in the simulator (step 12, 2026-12-11; lane_keep_lap at 2.0 m/s):
//   odometry  the pose, speed and yaw rate come from an odometry topic at 25 Hz of sim time;
//             the controller uses the latest (age at its command median 20 ms, 95 % 38 ms);
//   smoother  Nav2's velocity smoother takes the latest controller output at its own period
//             (a second sample-and-hold) and limits the change per tick (dt = 1 / its nominal
//             wall frequency, whatever the sim period);
//   chain     controller output -> /cmd_vel, median over the commands that reach /cmd_vel;
//   monitor   the collision monitor passes the latest command on at its own pace (at real-time
//             factors 0.12 and 0.20 about 40 messages per sim second, 57-65 % / 35-50 % of the
//             controller's commands never reach /cmd_vel);
//   drive     /cmd_vel -> steering joint: dead time 0-20 ms + lag 20-50 ms; /cmd_vel ->
//             curvature: dead time 0-10 ms + lag 130-170 ms (the rest of the lag is the yaw
//             response: tyres), 0.39-0.40 rad per unit to the left.
// The plant (VehicleModel) keeps its own dead times and lag; yaw_lag_s puts a second
// first-order lag in front of it, so the drive's lag can be split between the joint (the
// plant's steer_lag_s) and the yaw response.
#ifndef FRENET_PURSUIT_CONTROLLER__TEST__DELAY_CHAIN_HPP_
#define FRENET_PURSUIT_CONTROLLER__TEST__DELAY_CHAIN_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <random>
#include <vector>

#include "closed_loop.hpp"

namespace closed_loop
{

struct ChainSettings
{
  /// Odometry on a grid of this period (sim time), starting at odom_phase_s; the controller
  /// uses the latest sample's pose, speed and yaw rate, with the measurement noise drawn once
  /// per sample. 0: read from the plant at the cycle, noise drawn per cycle (as
  /// closed_loop::run, up to one 0.01 s sample old).
  double odom_period_s{0.0};
  double odom_phase_s{0.0};
  /// With odometry: the heading it reports is the course's less this many seconds of yaw rate
  /// (the simulator's base_link moves about 1 deg to the left of its heading in left turns, as
  /// if the heading lagged the course by 20-27 ms). 0: none.
  double heading_lag_s{0.0};
  /// Velocity smoother: the latest controller output, taken every smoother_period_s from
  /// smoother_phase_s on, published every tick. 0: none.
  double smoother_period_s{0.0};
  double smoother_phase_s{0.0};
  /// Its limits per tick (0: none): speed change, angular change, |angular|.
  double smoother_max_dv{0.0};
  double smoother_max_du{0.0};
  double smoother_max_u{0.0};
  /// Pure dead time from the smoother's output (the controller's without smoother) to the
  /// collision monitor.
  double chain_delay_s{0.0};
  /// Collision monitor: the latest arrived command goes out every monitor_period_s (from
  /// monitor_phase_s on), if a new one arrived since the last tick. 0: each passes at once.
  double monitor_period_s{0.0};
  double monitor_phase_s{0.0};
  /// A first-order lag on the angular command in front of the plant (the yaw response's share
  /// of the drive's lag); evaluated every 1 ms. 0: none.
  double yaw_lag_s{0.0};
  /// With yaw_lag_s: the share of the command that passes the lag at once (a lead-lag
  /// (1 + f T s) / (1 + T s): a yaw response with a fast part, as the front tyres' force acts at
  /// once and the slip builds up). 0: all through the lag.
  double yaw_fast_fraction{0.0};

  bool active() const
  {
    return odom_period_s > 0.0 || smoother_period_s > 0.0 || chain_delay_s > 0.0 ||
           monitor_period_s > 0.0 || yaw_lag_s > 0.0;
  }
};

/// What a lap gives, as the simulator's lap analysis reports it.
struct LapResult
{
  bool finished{false};
  Stats all, straight, curve, junction;
  double junction_mean_signed{0.0};   ///< m, left (= inside of the left turns) positive
  double curve_mean_signed{0.0};
  /// Sign changes of the change of the controller's angular command (|du| > 1e-4) per metre.
  double reversals_per_m{0.0};
  double driven_m{0.0};
  int cycles{0};
  Stats chain_s;                      ///< controller output -> /cmd_vel, delivered commands
  int chain_lost{0};
  Stats pose_age_s;                   ///< age of the pose the controller used, at its command
  double junction_speed_mean{0.0};    ///< true speed in the junction turns
  double junction_speed_min{0.0};
  std::vector<Result::Sample> samples;
  /// With SimConfig::record: every /cmd_vel (time, speed, angular) and, every 5 ms, the plant's
  /// (time, speed, curvature = yaw rate / speed, steering angle).
  std::vector<std::array<double, 3>> cmd_vel_log;
  std::vector<std::array<double, 4>> drive_log;
  /// With SimConfig::record, per control cycle: time, the controller's s, speed command,
  /// curvature command, its feed-forward part (the feed-forward law), the lateral and heading
  /// error against the held trajectory, re-plan (0 none, 1 from the held state, 2 from the
  /// measured state), the true lateral error.
  std::vector<std::array<double, 9>> cycle_log;
  /// The largest |lateral error| (after the capture, while moving): its signed value, the leg,
  /// the true station on that leg and the section there.
  double worst_e{0.0};
  int worst_leg{0};
  double worst_s{0.0};
  int worst_section{0};
  /// The curvature command's activity over the cycles with a speed command > 0: sign changes of
  /// its change (|change| > 1e-4) per second, and the mean |change| per second; the same over the
  /// cycles with the rover in a junction turn.
  double kappa_reversals_per_s{0.0};
  double kappa_rate_mean{0.0};
  double junction_kappa_reversals_per_s{0.0};
  double junction_kappa_rate_mean{0.0};
  /// First leg: driven until |e| < 0.02 m the first time, and the largest error on the other
  /// side within 3 m after that (a start beside the lane).
  double capture_distance{0.0};
  double overshoot{0.0};
  /// The last leg's stop: true s minus the leg's length (negative: short), and across.
  double stop_along{0.0};
  double stop_lateral{0.0};
};

/// Where the first leg starts, against its true centre's first point (left, counter-clockwise
/// positive).
struct LapStart
{
  double lateral{0.0};
  double heading{0.0};
};

/// A lap of one or more legs (lane goals one after the other; the next leg starts once the
/// rover has stood at the previous one's end for 1 s, as closed_loop::run finishes).
inline LapResult runLap(
  const std::vector<std::vector<hall::Piece>> & legs, const SimConfig & cfg,
  const ChainSettings & ch = ChainSettings(), double t_max_per_leg = 150.0,
  const LapStart & start = LapStart())
{
  LapResult out;
  const bool chain = ch.active();
  FrenetPursuitParams cp = cfg.controller;
  cp.control_period_s = 1.0 / cfg.control_rate_hz;
  const double dt = cp.control_period_s;
  const double sample_dt = 0.01;

  const auto & first_truth = hall::trueCentre(legs.front());
  const auto & t0 = first_truth.front();
  VehicleModel veh(cfg.vehicle);
  veh.reset(Pose2{t0.x - start.lateral * std::sin(t0.theta),
      t0.y + start.lateral * std::cos(t0.theta), t0.theta + start.heading});

  std::mt19937 rng(cfg.seed);
  std::normal_distribution<double> n01(0.0, 1.0);

  // Chain state.
  struct Cmd
  {
    double stamp;   // controller's time of the command
    double v;
    double u;
  };
  struct Odom
  {
    double t;
    Pose2 pose;
    double v;
    double w;
  };
  Odom odom{0.0, veh.pose(), 0.0, 0.0};
  bool have_ctrl_out = false;
  Cmd ctrl_out{0.0, 0.0, 0.0};
  Cmd smooth_out{-1.0, 0.0, 0.0};
  bool smooth_started = false;
  std::deque<std::pair<double, Cmd>> in_chain;   // (arrival time at the monitor, command)
  bool monitor_new = false;
  Cmd monitor_latest{-1.0, 0.0, 0.0};
  Cmd cmd_vel{-1.0, 0.0, 0.0};
  double u_filtered = 0.0;
  double next_odom = ch.odom_phase_s;
  double next_smoother = ch.smoother_phase_s;
  double next_monitor = ch.monitor_phase_s;
  double next_filter = 0.0;
  const double filter_h = 0.001;
  std::map<double, double> issued;      // stamp -> 0 (not yet on /cmd_vel)
  std::vector<double> chain_s;
  std::vector<double> ages;

  std::vector<double> e_all, e_straight, e_curve, e_junction, s_junction, s_curve, v_junction;
  std::vector<double> u_seq;
  // Curvature command activity: (change, in a junction) between consecutive moving cycles.
  std::vector<std::pair<double, bool>> dk_seq;
  int moving_cycles = 0;
  int junction_cycles = 0;
  double capture_sign = 0.0;
  bool first_captured = false;
  double worst_abs = -1.0;
  double driven = 0.0;
  Pose2 last = veh.pose();
  bool all_finished = true;
  double t = 0.0;

  const auto to_cmd_vel = [&](double te, const Cmd & c) {
      cmd_vel = c;
      if (cfg.record) {
        out.cmd_vel_log.push_back({te, c.v, c.u});
      }
      auto it = issued.find(c.stamp);
      if (it != issued.end()) {
        chain_s.push_back(te - c.stamp);
        issued.erase(it);
      }
      if (ch.yaw_lag_s <= 0.0) {
        veh.command(te, c.v, c.u);
      }
    };
  const auto monitor_in = [&](double te, const Cmd & c) {
      if (ch.monitor_period_s > 0.0) {
        monitor_latest = c;
        monitor_new = true;
      } else {
        to_cmd_vel(te, c);
      }
    };
  const auto smoother_out = [&](double te, const Cmd & c) {
      if (ch.chain_delay_s > 0.0) {
        in_chain.push_back({te + ch.chain_delay_s, c});
      } else {
        monitor_in(te, c);
      }
    };

  for (std::size_t leg = 0; leg < legs.size(); ++leg) {
    const auto truth = hall::trueCentre(legs[leg]);
    const auto path = hall::routePath(legs[leg]);
    FrenetPursuit ctrl(cp);
    if (!ctrl.setPath(path).empty()) {
      all_finished = false;
      break;
    }
    std::size_t hint = 0;
    bool captured = false;
    bool have_k = false;
    double last_k = 0.0;
    double stopped_since = -1.0;
    bool finished = false;
    const double t_leg_end = t + t_max_per_leg;
    while (t < t_leg_end) {
      // Control cycle.
      Pose2 meas;
      double v_meas = 0.0;
      double w_meas = 0.0;
      if (ch.odom_period_s > 0.0) {
        // The latest odometry sample, its noise drawn when it was taken: the cycles that use
        // the same sample see the same values.
        meas = odom.pose;
        v_meas = odom.v;
        w_meas = odom.w;
        ages.push_back(t - odom.t);
      } else {
        const Pose2 tp = veh.pose();
        ages.push_back(t - veh.time());
        meas = Pose2{tp.x + cfg.pose_noise_m * n01(rng), tp.y + cfg.pose_noise_m * n01(rng),
          normalizeAngle(tp.yaw + cfg.yaw_noise_rad * n01(rng))};
        v_meas = veh.speed() + cfg.speed_noise_mps * n01(rng);
        w_meas = veh.yawRate() + cfg.yaw_rate_noise_radps * n01(rng);
      }
      const StepResult r = ctrl.step(meas, v_meas, w_meas, CollisionFn(), t);
      if (r.status != StepStatus::kOk) {
        all_finished = false;
        break;
      }
      ++out.cycles;
      u_seq.push_back(r.angular);
      if (cfg.record) {
        const Pose2 tp = veh.pose();
        const std::size_t h = nearestTrue(truth, tp.x, tp.y, hint);
        out.cycle_log.push_back({t, r.s, r.v, r.curvature, r.pursuit.feedforward, r.lateral_error,
            r.heading_error,
            r.replan == ReplanReason::kNone ? 0.0 : (r.start_from_held ? 1.0 : 2.0),
            signedOffset(truth[h], tp.x, tp.y)});
      }
      if (r.v > 0.0) {
        const bool in_junction = truth[hint].section == hall::kJunction;
        ++moving_cycles;
        junction_cycles += in_junction ? 1 : 0;
        if (have_k) {
          dk_seq.push_back({r.curvature - last_k, in_junction});
        }
        last_k = r.curvature;
        have_k = true;
      } else {
        have_k = false;
      }
      if (!chain) {
        veh.command(t, r.v, r.angular);
        if (cfg.record) {
          out.cmd_vel_log.push_back({t, r.v, r.angular});
        }
      } else {
        ctrl_out = Cmd{t, r.v, r.angular};
        have_ctrl_out = true;
        issued[t] = 0.0;
        if (ch.smoother_period_s <= 0.0) {
          smoother_out(t, ctrl_out);
        }
      }

      const double t_next = t + dt;
      std::vector<double> sample_times;
      for (double ts = t + sample_dt; ts <= t_next + 1e-9; ts += sample_dt) {
        sample_times.push_back(ts);
      }
      std::size_t si = 0;
      const double inf = std::numeric_limits<double>::infinity();
      while (true) {
        double te = si < sample_times.size() ? std::min(sample_times[si], t_next) : inf;
        if (chain) {
          if (ch.odom_period_s > 0.0) {
            te = std::min(te, next_odom);
          }
          if (ch.smoother_period_s > 0.0) {
            te = std::min(te, next_smoother);
          }
          if (!in_chain.empty()) {
            te = std::min(te, in_chain.front().first);
          }
          if (ch.monitor_period_s > 0.0) {
            te = std::min(te, next_monitor);
          }
          if (ch.yaw_lag_s > 0.0) {
            te = std::min(te, next_filter);
          }
          te = std::min(te, t_next);
        }
        if (te == inf || te > t_next + 1e-9) {
          break;
        }
        veh.advanceTo(te);
        const double eps = 1e-9;
        if (chain) {
          if (ch.odom_period_s > 0.0 && next_odom <= te + eps) {
            const Pose2 tp = veh.pose();
            const double nx = cfg.pose_noise_m * n01(rng);
            const double ny = cfg.pose_noise_m * n01(rng);
            const Pose2 noisy{tp.x + nx, tp.y + ny,
              normalizeAngle(tp.yaw - ch.heading_lag_s * veh.yawRate() +
              cfg.yaw_noise_rad * n01(rng))};
            const double vn = veh.speed() + cfg.speed_noise_mps * n01(rng);
            const double wn = veh.yawRate() + cfg.yaw_rate_noise_radps * n01(rng);
            odom = Odom{te, noisy, vn, wn};
            next_odom += ch.odom_period_s;
          }
          if (ch.smoother_period_s > 0.0 && next_smoother <= te + eps) {
            if (have_ctrl_out) {
              Cmd c = ctrl_out;
              if (smooth_started) {
                if (ch.smoother_max_dv > 0.0) {
                  c.v = std::clamp(c.v, smooth_out.v - ch.smoother_max_dv,
                      smooth_out.v + ch.smoother_max_dv);
                }
                if (ch.smoother_max_du > 0.0) {
                  c.u = std::clamp(c.u, smooth_out.u - ch.smoother_max_du,
                      smooth_out.u + ch.smoother_max_du);
                }
              }
              if (ch.smoother_max_u > 0.0) {
                c.u = std::clamp(c.u, -ch.smoother_max_u, ch.smoother_max_u);
              }
              smooth_out = c;
              smooth_started = true;
              smoother_out(te, c);
            }
            next_smoother += ch.smoother_period_s;
          }
          while (!in_chain.empty() && in_chain.front().first <= te + eps) {
            const Cmd c = in_chain.front().second;
            in_chain.pop_front();
            monitor_in(te, c);
          }
          if (ch.monitor_period_s > 0.0 && next_monitor <= te + eps) {
            if (monitor_new) {
              to_cmd_vel(te, monitor_latest);
              monitor_new = false;
            }
            next_monitor += ch.monitor_period_s;
          }
          if (ch.yaw_lag_s > 0.0 && next_filter <= te + eps) {
            u_filtered += (1.0 - std::exp(-filter_h / ch.yaw_lag_s)) * (cmd_vel.u - u_filtered);
            const double f = ch.yaw_fast_fraction;
            veh.command(te, cmd_vel.v, f * cmd_vel.u + (1.0 - f) * u_filtered);
            next_filter += filter_h;
          }
        }
        if (si < sample_times.size() && std::min(sample_times[si], t_next) <= te + 1e-12) {
          const double ts = sample_times[si];
          ++si;
          const Pose2 p = veh.pose();
          driven += std::hypot(p.x - last.x, p.y - last.y);
          last = p;
          hint = nearestTrue(truth, p.x, p.y, hint);
          const auto & tc = truth[hint];
          const double e = signedOffset(tc, p.x, p.y);
          if (leg == 0 && capture_sign == 0.0 && std::fabs(e) > 1e-6) {
            capture_sign = e > 0.0 ? 1.0 : -1.0;
          }
          if (!captured && std::fabs(e) < 0.02) {
            captured = true;
            if (leg == 0 && !first_captured) {
              first_captured = true;
              out.capture_distance = driven;
            }
          } else if (leg == 0 && first_captured && (start.lateral != 0.0 || start.heading != 0.0) &&
            e * capture_sign < 0.0 && driven < out.capture_distance + 3.0)
          {
            out.overshoot = std::max(out.overshoot, std::fabs(e));
          }
          if (cfg.record) {
            out.samples.push_back({ts, tc.s, e, veh.speed(), r.v > 0 ? r.curvature : 0.0,
                tc.section});
            const double vs = veh.speed();
            out.drive_log.push_back({ts, vs, vs > 1e-3 ? veh.yawRate() / vs : 0.0, veh.steer()});
          }
          if (captured && veh.speed() > 0.05) {
            const double a = std::fabs(e);
            if (a > worst_abs) {
              worst_abs = a;
              out.worst_e = e;
              out.worst_leg = static_cast<int>(leg);
              out.worst_s = tc.s;
              out.worst_section = tc.section;
            }
            e_all.push_back(a);
            if (tc.section == hall::kStraight) {
              e_straight.push_back(a);
            } else if (tc.section == hall::kCurve) {
              e_curve.push_back(a);
              s_curve.push_back(e);
            } else {
              e_junction.push_back(a);
              s_junction.push_back(e);
              v_junction.push_back(veh.speed());
            }
          }
        }
        if (!chain && si >= sample_times.size()) {
          break;
        }
        if (chain && te >= t_next - 1e-12 && si >= sample_times.size()) {
          break;
        }
      }
      t = t_next;
      if (r.stopped_at_end && veh.speed() < 0.002) {
        if (stopped_since < 0.0) {
          stopped_since = t;
        } else if (t - stopped_since > 1.0) {
          finished = true;
          break;
        }
      } else {
        stopped_since = -1.0;
      }
    }
    {
      // The leg's stop, as closed_loop::run measures it.
      const Pose2 p = veh.pose();
      hint = nearestTrue(truth, p.x, p.y, hint);
      const auto & tc = truth[hint];
      const auto & te = truth.back();
      out.stop_lateral = signedOffset(tc, p.x, p.y);
      out.stop_along = (p.x - te.x) * std::cos(te.theta) + (p.y - te.y) * std::sin(te.theta);
      if (hint + 1 < truth.size()) {
        out.stop_along = tc.s - te.s +
          (p.x - tc.x) * std::cos(tc.theta) + (p.y - tc.y) * std::sin(tc.theta);
      }
    }
    all_finished = all_finished && finished;
    if (!finished) {
      break;
    }
  }

  out.finished = all_finished;
  out.all = summarise(e_all);
  out.straight = summarise(e_straight);
  out.curve = summarise(e_curve);
  out.junction = summarise(e_junction);
  const auto mean = [](const std::vector<double> & v) {
      double s = 0.0;
      for (double x : v) {
        s += x;
      }
      return v.empty() ? 0.0 : s / v.size();
    };
  out.junction_mean_signed = mean(s_junction);
  out.curve_mean_signed = mean(s_curve);
  out.junction_speed_mean = mean(v_junction);
  out.junction_speed_min = v_junction.empty() ? 0.0 :
    *std::min_element(v_junction.begin(), v_junction.end());
  std::vector<double> du;
  for (std::size_t i = 1; i < u_seq.size(); ++i) {
    const double d = u_seq[i] - u_seq[i - 1];
    if (std::fabs(d) > 1e-4) {
      du.push_back(d);
    }
  }
  int rev = 0;
  for (std::size_t i = 1; i < du.size(); ++i) {
    rev += du[i] * du[i - 1] < 0.0 ? 1 : 0;
  }
  out.driven_m = driven;
  out.reversals_per_m = driven > 0.0 ? rev / driven : 0.0;
  {
    const double dt_k = dt;
    int krev = 0;
    int jrev = 0;
    double ksum = 0.0;
    double jsum = 0.0;
    double prev = 0.0;
    for (const auto & [d, junction] : dk_seq) {
      ksum += std::fabs(d);
      jsum += junction ? std::fabs(d) : 0.0;
      if (std::fabs(d) > 1e-4) {
        if (prev * d < 0.0) {
          ++krev;
          jrev += junction ? 1 : 0;
        }
        prev = d;
      }
    }
    const double t_moving = moving_cycles * dt_k;
    const double t_junction = junction_cycles * dt_k;
    out.kappa_reversals_per_s = t_moving > 0.0 ? krev / t_moving : 0.0;
    out.kappa_rate_mean = t_moving > 0.0 ? ksum / t_moving : 0.0;
    out.junction_kappa_reversals_per_s = t_junction > 0.0 ? jrev / t_junction : 0.0;
    out.junction_kappa_rate_mean = t_junction > 0.0 ? jsum / t_junction : 0.0;
  }
  out.chain_s = summarise(chain_s);
  out.chain_lost = static_cast<int>(issued.size());
  out.pose_age_s = summarise(ages);
  return out;
}

}  // namespace closed_loop

#endif  // FRENET_PURSUIT_CONTROLLER__TEST__DELAY_CHAIN_HPP_
