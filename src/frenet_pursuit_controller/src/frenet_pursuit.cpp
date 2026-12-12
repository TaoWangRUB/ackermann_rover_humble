#include "frenet_pursuit_controller/frenet_pursuit.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace frenet_pursuit_controller
{

namespace
{
using Clock = std::chrono::steady_clock;

double microsSince(Clock::time_point t0)
{
  return std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
}

bool samePoints(const std::vector<Point2> & a, const std::vector<Point2> & b)
{
  if (a.size() != b.size()) {
    return false;
  }
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (std::fabs(a[i].x - b[i].x) > 1e-4 || std::fabs(a[i].y - b[i].y) > 1e-4) {
      return false;
    }
  }
  return true;
}
}  // namespace

const char * toString(ReplanReason r)
{
  switch (r) {
    case ReplanReason::kNone: return "none";
    case ReplanReason::kNoTrajectory: return "no_trajectory";
    case ReplanReason::kNewPath: return "new_path";
    case ReplanReason::kSpeedLimit: return "speed_limit";
    case ReplanReason::kTrackingError: return "tracking_error";
    case ReplanReason::kCollision: return "collision";
    case ReplanReason::kCycle: return "cycle";
    case ReplanReason::kViewCleared: return "view_cleared";
  }
  return "?";
}

const char * toString(StepStatus s)
{
  switch (s) {
    case StepStatus::kOk: return "ok";
    case StepStatus::kNoPath: return "no_path";
    case StepStatus::kOffPath: return "off_path";
    case StepStatus::kNeedsReversing: return "needs_reversing";
  }
  return "?";
}

FrenetPursuit::FrenetPursuit(const FrenetPursuitParams & params)
: params_(params), planner_(params.planner)
{
}

void FrenetPursuit::setParams(const FrenetPursuitParams & params)
{
  params_ = params;
  planner_.setParams(params.planner);
  if (ref_.valid()) {
    corridor_.build(ref_, params_.borrow, borrow_on_path_);
  }
}

std::string FrenetPursuit::setPath(const std::vector<Point2> & points, bool borrow_on_path)
{
  if (ref_.valid() && samePoints(points, path_points_) && borrow_on_path == borrow_on_path_) {
    return "";
  }
  ReferenceLine ref;
  const std::string err = ref.build(points, params_.reference);
  if (!err.empty()) {
    return err;
  }
  ref_ = std::move(ref);
  path_points_ = points;
  borrow_on_path_ = borrow_on_path;
  corridor_.build(ref_, params_.borrow, borrow_on_path_);
  blocked_ = false;  // its station was on the old path; the known block is taken over below
  view_pending_ = false;
  waiting_ = false;
  capped_ = false;
  hold_since_s_ = std::numeric_limits<double>::quiet_NaN();
  // D19 (A): the first cycle on this path takes over what is known about the blockage, if it lies
  // on it (step() has the time to judge its age).
  apply_known_ = known_.valid;
  held_ = Trajectory{};
  new_path_ = true;
  located_ = false;
  stopped_at_end_ = false;
  obstacle_hold_ = false;
  cycles_since_plan_ = 0;
  return "";
}

void FrenetPursuit::setSpeedLimit(double v)
{
  v = v > 0.0 ? v : 0.0;
  if (std::fabs(v - speed_limit_) > 1e-3) {
    speed_limit_ = v;
    speed_limit_changed_ = true;
  }
}

void FrenetPursuit::setControlPeriod(double period_s)
{
  if (period_s > 1e-3) {
    params_.control_period_s = period_s;
  }
}

void FrenetPursuit::reset()
{
  ref_ = ReferenceLine{};
  path_points_.clear();
  corridor_.clear();
  borrow_on_path_ = true;
  borrowing_ = false;
  blocked_ = false;
  view_pending_ = false;
  waiting_ = false;
  capped_ = false;
  hold_since_s_ = std::numeric_limits<double>::quiet_NaN();
  apply_known_ = false;   // known_ is kept (D19): its place is in the path frame
  clock_s_ = 0.0;
  held_ = Trajectory{};
  new_path_ = false;
  speed_limit_changed_ = false;
  located_ = false;
  stopped_at_end_ = false;
  obstacle_hold_ = false;
  cycles_since_plan_ = 0;
}

double FrenetPursuit::targetSpeed() const
{
  double vt = params_.planner.speed.v_max;
  if (speed_limit_ > 0.0) {
    vt = std::min(vt, speed_limit_);
  }
  // The drive cannot go slower than v_min; a lower limit is driven at v_min.
  return std::max(vt, params_.planner.speed.v_min);
}

double FrenetPursuit::refinedContact(
  double s_from, double s_hit, const CollisionFn & collides) const
{
  double lo = std::max(s_from, s_hit - std::max(0.01, params_.planner.check_step_m));
  double hi = s_hit;
  const auto hits = [&](double s) {
      const CartesianState c = held_.cartesian(ref_, s);
      return collides(c.x, c.y, c.theta);
    };
  if (!collides || lo >= hi || hits(lo)) {
    return hi;
  }
  while (hi - lo > 0.002) {
    const double mid = 0.5 * (lo + hi);
    if (hits(mid)) {
      hi = mid;
    } else {
      lo = mid;
    }
  }
  return hi;
}

bool FrenetPursuit::borrowAllowedOver(double s_from, double s_to) const
{
  if (!corridor_.active() || !corridor_.borrowOnPath()) {
    return false;
  }
  for (double s = s_from; s < s_to; s += 0.05) {
    if (!corridor_.borrowAllowed(s)) {
      return false;
    }
  }
  return corridor_.borrowAllowed(s_to);
}

FrenetState FrenetPursuit::measuredState(const Pose2 & pose, double v, double yaw_rate, double s) const
{
  CartesianState c;
  c.x = pose.x;
  c.y = pose.y;
  c.theta = pose.yaw;
  c.v = std::max(0.0, v);
  if (std::fabs(v) >= params_.min_speed_for_curvature_mps) {
    const double k_max = params_.planner.max_curvature;
    c.kappa = std::clamp(yaw_rate / v, -k_max, k_max);
  }
  FrenetState f = cartesianToFrenet(ref_, c, s - 0.05, s + 0.05);
  f.v = c.v;
  return f;
}

StepResult FrenetPursuit::step(
  const Pose2 & pose, double v, double yaw_rate, const CollisionFn & collides, double t_s,
  const CollisionFn & in_band, const ViewFn & in_view)
{
  const auto t0 = Clock::now();
  StepResult r;
  if (!ref_.valid()) {
    r.status = StepStatus::kNoPath;
    return r;
  }
  const double dt = std::max(1e-3, params_.control_period_s);
  clock_s_ = std::isnan(t_s) ? clock_s_ + dt : t_s;
  const double now = clock_s_;

  // Where the vehicle is on the reference line.
  ReferenceLine::Projection proj;
  if (!located_) {
    proj = ref_.project(pose.x, pose.y, ref_.sMin(),
        std::min(ref_.length(), params_.initial_search_length_m));
    if (proj.distance > params_.max_distance_from_path_m) {
      proj = ref_.project(pose.x, pose.y, ref_.sMin(), ref_.sMax());
    }
  } else {
    const double ahead = std::max(0.5, 3.0 * std::fabs(v) * dt + 0.3);
    proj = ref_.project(pose.x, pose.y, s_vehicle_ - 0.3, s_vehicle_ + ahead);
  }
  if (proj.distance > params_.max_distance_from_path_m) {
    r.status = StepStatus::kOffPath;
    r.s = proj.s;
    r.lateral_error = proj.d;
    return r;
  }
  located_ = true;
  s_vehicle_ = proj.s;
  r.s = proj.s;
  const RefPoint rp = ref_.at(proj.s);
  if (std::fabs(normalizeAngle(pose.yaw - rp.theta)) > params_.max_heading_error_rad) {
    r.status = StepStatus::kNeedsReversing;
    r.heading_error = normalizeAngle(pose.yaw - rp.theta);
    return r;
  }

  // D19 (A): the first cycle on a new path takes over the known block where its place lies on the
  // new reference line (within a quarter lane width, heading the same way, ahead of the rover) and
  // it was last found at most borrow.block_memory_s ago; else it is dropped.
  if (apply_known_) {
    apply_known_ = false;
    if (known_.valid) {
      const double age = now - known_.last_seen_s;
      const double tol = params_.borrow.lane_width_m > 0.0 ?
        0.25 * params_.borrow.lane_width_m : 0.10;
      const auto kp = ref_.project(known_.x, known_.y, ref_.sMin(), ref_.sMax());
      const double dh = std::fabs(normalizeAngle(ref_.at(kp.s).theta - known_.heading));
      r.known_block_age_s = age;
      if (corridor_.active() && !borrowing_ && age <= params_.borrow.block_memory_s &&
        kp.distance <= tol && dh <= 0.5 && kp.s > proj.s)
      {
        blocked_ = true;
        blocked_station_ = kp.s;
        blocked_since_s_ = known_.blocked_since_s;
        waiting_ = known_.waiting;
        capped_ = known_.capped;
        hold_since_s_ = known_.hold_since_s;
        if (known_.held) {
          // Standing held at the wait point: the hold goes on at the same stop point.
          const auto sp = ref_.project(known_.stop_x, known_.stop_y, ref_.sMin(), ref_.sMax());
          if (sp.distance <= tol) {
            obstacle_hold_ = true;
            obstacle_hold_s_ = sp.s;
          }
        }
        r.known_block_applied = true;
        r.known_block_s = kp.s;
      } else {
        r.known_block_dropped = true;
        known_ = KnownBlock{};
      }
    }
  }

  const auto tracking = [&](StepResult & out) {
      const double d_traj = held_.d(proj.s);
      const double th_traj = rp.theta + frenetHeadingOffset(rp, d_traj, held_.dd(proj.s));
      out.lateral_error = proj.d - d_traj;
      out.heading_error = normalizeAngle(pose.yaw - th_traj);
    };

  // Re-plan?
  ++cycles_since_plan_;
  ReplanReason reason = ReplanReason::kNone;
  if (!held_.valid) {
    reason = new_path_ ? ReplanReason::kNewPath : ReplanReason::kNoTrajectory;
  } else {
    tracking(r);
    if (speed_limit_changed_) {
      reason = ReplanReason::kSpeedLimit;
    } else if (std::fabs(r.lateral_error) > params_.replan_max_lateral_error_m ||
      std::fabs(r.heading_error) > params_.replan_max_heading_error_rad)
    {
      reason = ReplanReason::kTrackingError;
    } else if (cycles_since_plan_ >= std::max(1, params_.replan_every_n_cycles)) {
      reason = ReplanReason::kCycle;
    } else if (collides) {
      const double s_to = std::min(proj.s + params_.planner.collision_check_length_m,
          held_.profile.sStop());
      int checks = 0;
      const double sc = planner_.firstCollision(ref_, held_, proj.s, s_to, collides, &checks);
      r.plan_stats.collision_checks = checks;
      if (!std::isinf(sc)) {
        reason = ReplanReason::kCollision;
      }
    }
    // D17: the held move out waits for its stretch to be seen; once it is, re-plan at once.
    if (reason == ReplanReason::kNone && view_pending_ && in_view && corridor_.active() &&
      planner_.inViewOutsideOwnLane(ref_, held_, held_.s0, view_to_s_, corridor_, in_view))
    {
      reason = ReplanReason::kViewCleared;
    }
  }

  if (reason != ReplanReason::kNone) {
    const auto tp = Clock::now();
    const bool from_held = held_.valid &&
      std::fabs(r.lateral_error) <= params_.start_from_held_max_lateral_error_m &&
      std::fabs(r.heading_error) <= params_.start_from_held_max_heading_error_rad;
    FrenetState start;
    if (from_held) {
      start.s = proj.s;
      start.d = held_.d(proj.s);
      start.dd = held_.dd(proj.s);
      start.ddd = held_.ddd(proj.s);
      start.v = held_.profile.speedAt(proj.s);
    } else {
      start = measuredState(pose, v, yaw_rate, proj.s);
    }
    PlanStats stats;
    const LaneCorridor * corridor = corridor_.active() ? &corridor_ : nullptr;
    // A borrow in progress goes on as long as it is needed; a new one needs the confirmation.
    Trajectory planned = planner_.plan(ref_, start, targetSpeed(), ref_.length(), collides,
        &stats, corridor, borrowing_, in_band);
    // No valid candidate during a borrow: the held trajectory stays the plan while it is free
    // and inside the corridor (D13 (b)), whatever the re-plan found, also with the body still in
    // the own lane. Only a held pass that is blocked ends the pass: given up while the body is
    // still inside the own lane (D16), else the rover stops on it before the first pose that is
    // not free.
    if (borrowing_ && corridor != nullptr && stats.own_offsets_only && held_.valid) {
      bool on_road = false;
      int checks = 0;
      const double check_to = std::min(proj.s + params_.planner.collision_check_length_m,
          ref_.length());
      // On the poses the plan was checked on (from its start s0): between two of them the body
      // can reach a few millimetres further out, and the footprint a little further into a cell,
      // than the plan saw; that is no new blocking.
      const double sb = planner_.firstBlocked(ref_, held_, proj.s, check_to, collides,
          corridor, 0.0, &on_road, &checks, held_.s0);
      stats.collision_checks += checks;
      bool give_up = false;
      if (!std::isinf(sb)) {
        r.pass_blocked_s = sb;
        r.pass_blocked_on_road = on_road;
        if (params_.borrow.give_up_blocked_move_out) {
          const double dd_measured =
            (1.0 - rp.kappa * proj.d) * std::tan(normalizeAngle(pose.yaw - rp.theta));
          give_up = corridor_.contains(ref_, proj.s, proj.d, dd_measured, false);
        }
      }
      if (give_up) {
        // The body has not left the own lane yet: the pass is given up (D16). The plan is the
        // own lane's (planned above: its obstacle stop at the borrow speed); a new pass needs a
        // new confirmation, counted from this plan on below.
        borrowing_ = false;
        blocked_ = false;
        view_pending_ = false;
        r.pass_given_up = true;
      } else if (std::isinf(sb)) {
        planned = held_;
        r.held_kept = true;
      } else {
        planned = held_;
        double s_stop = std::max(proj.s,
            std::min(ref_.length(), sb - params_.planner.obstacle_stop_margin_m));
        if (held_.view_stop) {
          // Still waiting for the view (D17): not beyond the commit point.
          s_stop = std::min(s_stop, held_.profile.sStop());
        }
        planned.view_stop = false;
        planned.profile.build(ref_, proj.s, start.v, targetSpeed(), s_stop,
            params_.planner.speed.forObstacle());
        planned.profile.capFromStart(std::min(targetSpeed(), params_.borrow.max_speed_mps),
            params_.planner.speed.forObstacle().decel_max);
        planned.obstacle_stop = true;
        planned.s_collision = sb;
        planned.road_stop = on_road;
        r.held_stop = true;
      }
    }
    held_ = planned;
    if (corridor != nullptr && !borrowing_) {
      if (stats.own_lane_blocked) {
        const auto & b = params_.borrow;
        if (!blocked_ ||
          std::fabs(stats.first_contact_s - blocked_station_) > b.confirm_station_tolerance_m)
        {
          blocked_ = true;
          blocked_since_s_ = now;
          blocked_station_ = stats.first_contact_s;
        } else if (now - blocked_since_s_ >= b.confirm_s - 1e-6) {
          // Blocked at the same station in every plan for long enough: the oncoming lane may
          // be used from this plan on.
          PlanStats again;
          held_ = planner_.plan(ref_, start, targetSpeed(), ref_.length(), collides, &again,
              corridor, true, in_band);
          again.collision_checks += stats.collision_checks;
          again.band_checks += stats.band_checks;
          again.own_lane_blocked = true;
          again.first_contact_s = stats.first_contact_s;
          stats = again;
          r.borrow_confirmed = true;
        }
        r.own_lane_blocked = true;
        r.blocked_for_s = now - blocked_since_s_;
        // D18: no pass possible now (the confirming plan found none, or before the confirmation
        // the plan with the oncoming lane allowed finds none): stop at the wait point. D19 (A):
        // before the confirmation the approach stops there as well when a pass looks possible.
        const bool pass_now = r.borrow_confirmed && !stats.own_offsets_only;
        bool wait = false;
        if (!pass_now && params_.borrow.wait_gap_m > 0.0 && held_.obstacle_stop &&
          !held_.road_stop)
        {
          // Once taken, the wait lasts until a pass starts (the confirming plan finds one) or the
          // lane is free: no extra plan then, so a pass that looks possible before the
          // confirmation does not move the rover on towards the blockage.
          bool pass_possible = false;
          if (!r.borrow_confirmed && !waiting_) {
            // From the pass speed: D11 brings the rover down to it while the block is confirmed,
            // so a pass that needs it is possible (a faster start would refuse every move out).
            FrenetState from = start;
            from.v = std::min(start.v, std::min(targetSpeed(), params_.borrow.max_speed_mps));
            PlanStats probe;
            planner_.plan(ref_, from, targetSpeed(), ref_.length(), collides, &probe, corridor,
              true, in_band);
            pass_possible = !probe.own_offsets_only;
            stats.collision_checks += probe.collision_checks;
            stats.band_checks += probe.band_checks;
            r.wait_probe = true;
          }
          // A pass looks possible before the confirmation: the approach is capped at the wait
          // point all the same (D19 (A)), so that an unconfirmed block never costs the room a
          // pass needs; the confirming plan then starts the pass from where the rover is.
          const bool cap = pass_possible && params_.borrow.cap_unconfirmed_approach;
          if (!pass_possible || cap) {
            const double s_contact = refinedContact(start.s, held_.s_collision, collides);
            const double s_wait = s_contact - params_.borrow.wait_gap_m;
            const auto sp = params_.planner.speed.forObstacle();
            // The nearest station the profile can stop at from the start speed within decel_max
            // (down to v_min, then the stop approach at v_min; at v_min or slower: here).
            const double s_earliest = start.s + (start.v <= sp.v_min + 1e-6 ? 0.0 :
              sp.stop_approach_m + (start.v * start.v - sp.v_min * sp.v_min) /
              (2.0 * std::max(1e-3, sp.decel_max)));
            const bool allowed = borrowAllowedOver(s_wait,
                std::min(ref_.length(), s_wait + params_.planner.collision_check_length_m));
            // Taken only where the rover can still stop at the wait point (else the stop of
            // before, version 1's, nothing new); once taken it stays until a pass or a free lane.
            if (allowed && (waiting_ || capped_ || s_wait >= s_earliest)) {
              wait = true;
              if (pass_possible) {
                capped_ = true;
                r.approach_capped = true;
              } else {
                r.wait_taken = !waiting_;
                waiting_ = true;
                capped_ = false;
                r.wait_point = true;
              }
              // At the wait point; one that moved back (the obstacle's picture grew) and that the
              // rover can no longer stop at: as early as it can, never beyond the stop of version 1.
              const double s_stop = std::min(held_.profile.sStop(), std::max(s_wait, s_earliest));
              held_.profile.build(ref_, start.s, start.v, targetSpeed(),
                std::max(start.s, std::min(ref_.length(), s_stop)), sp);
              held_.profile.capFromStart(std::min(targetSpeed(), params_.borrow.max_speed_mps),
                sp.decel_max);
              held_.wait_stop = true;
              held_.wait_cap = pass_possible;
              r.s_wait = s_stop;
              r.wait_contact_s = s_contact;
              wait_contact_s_ = s_contact;
            }
          }
        }
        if (!wait) {
          if (waiting_) {
            waiting_ = false;
            r.wait_ended = true;
            r.wait_ended_by_pass = pass_now;
          }
          capped_ = false;
        }
        // D19 (A): what is known about the block, in the path frame (its place, the reference
        // line's heading there), outlives the path.
        if (blocked_) {
          const RefPoint c = ref_.at(blocked_station_);
          known_.valid = true;
          known_.x = c.x;
          known_.y = c.y;
          known_.heading = c.theta;
          known_.blocked_since_s = blocked_since_s_;
          known_.last_seen_s = now;
          known_.waiting = waiting_;
          known_.capped = capped_;
          known_.hold_since_s = hold_since_s_;
        }
      } else {
        blocked_ = false;
        capped_ = false;
        known_ = KnownBlock{};
        if (waiting_) {
          waiting_ = false;
          r.wait_ended = true;
        }
      }
    }
    stats.collision_checks += r.plan_stats.collision_checks;
    r.plan_stats = stats;
    cycles_since_plan_ = 0;
    new_path_ = false;
    speed_limit_changed_ = false;
    r.replan = reason;
    r.start_from_held = from_held;
    tracking(r);
    if (corridor_.active()) {
      const auto bounds = corridor_.baseBounds(ref_, proj.s);
      r.corridor_min = bounds.first;
      r.corridor_max = bounds.second;
      // A plan that ends outside the own lane starts a borrow.
      if (!borrowing_ && !corridor_.contains(ref_, proj.s, held_.d_end, 0.0, false)) {
        borrowing_ = true;
        blocked_ = false;
        capped_ = false;
        known_ = KnownBlock{};   // the block is being passed
        r.borrow_started = true;
        // D17: its move out must have been seen up to the obstacle (the own lane's first contact
        // in the confirming plan) plus view_beyond_contact_m.
        view_pending_ = static_cast<bool>(in_view);
        view_to_s_ = (std::isnan(r.plan_stats.first_contact_s) ?
          start.s + params_.planner.collision_check_length_m : r.plan_stats.first_contact_s) +
          params_.borrow.view_beyond_contact_m;
      }
      if (!in_view) {
        view_pending_ = false;
      }
      // D17: every move out planned while the view is pending is checked; seen, the pass goes on
      // as planned, else the same trajectory stops at the commit point.
      if (view_pending_ && borrowing_ && !stats.own_offsets_only &&
        !corridor_.contains(ref_, proj.s, held_.d_end, 0.0, false))
      {
        if (planner_.inViewOutsideOwnLane(ref_, held_, held_.s0, view_to_s_, corridor_, in_view)) {
          view_pending_ = false;
          r.view_cleared = !r.borrow_started;
        } else {
          const double s_edge = planner_.ownLaneEnd(ref_, held_, held_.s0, view_to_s_, corridor_);
          const double s_commit = std::max(start.s,
              std::min(ref_.length(), s_edge - params_.borrow.view_stop_margin_m));
          held_.profile.build(ref_, start.s, start.v, targetSpeed(), s_commit,
            params_.planner.speed.forObstacle());
          held_.profile.capFromStart(std::min(targetSpeed(), params_.borrow.max_speed_mps),
            params_.planner.speed.forObstacle().decel_max);
          held_.view_stop = true;
        }
      }
    }
    r.plan_time_us = microsSince(tp);
  }

  // Back in the own lane: the plan ends in it and the body is in it.
  if (borrowing_) {
    if (!corridor_.active()) {
      borrowing_ = false;
    } else {
      const double dd_measured =
        (1.0 - rp.kappa * proj.d) * std::tan(normalizeAngle(pose.yaw - rp.theta));
      if (corridor_.contains(ref_, proj.s, held_.d_end, 0.0, false) &&
        corridor_.contains(ref_, proj.s, proj.d, dd_measured, false))
      {
        borrowing_ = false;
        r.back_in_lane = true;
      }
    }
  }
  if (!borrowing_) {
    view_pending_ = false;
  }
  r.borrowing = borrowing_;
  r.d_end = held_.d_end;
  r.view_pending = view_pending_ && held_.view_stop;
  // D18: every cycle, whether the held plan stops at the wait point (and where); D19: a wait, or
  // the approach capped there before the confirmation.
  r.wait_point = held_.wait_stop && !held_.wait_cap;
  r.approach_capped = held_.wait_stop && held_.wait_cap;
  if (held_.wait_stop && std::isnan(r.s_wait)) {
    r.s_wait = held_.profile.sStop();
    r.wait_contact_s = wait_contact_s_;
  }
  if (held_.view_stop) {
    r.s_commit = held_.profile.sStop();
  }

  // Track the held trajectory.
  r.pursuit = params_.steering_law == SteeringLaw::kFeedforwardFeedback ?
    feedforwardFeedback(ref_, held_, pose, v, yaw_rate, proj.s, params_.pursuit, params_.fffb,
      dt) :
    purePursuit(ref_, held_, pose, v, yaw_rate, proj.s, params_.pursuit);
  const double v_min = params_.planner.speed.v_min;
  const double s_stop = held_.profile.sStop();
  // Where the vehicle is when a speed command takes effect.
  double s_speed = r.pursuit.s_predicted;
  if (params_.pursuit.speed_latency_s >= 0.0) {
    const double lat = params_.pursuit.speed_latency_s;
    const Pose2 ps = predictPose(pose, std::max(0.0, v), yaw_rate, lat);
    s_speed = ref_.project(ps.x, ps.y, proj.s - 0.3, proj.s + std::max(0.0, v) * lat + 0.5).s;
  }
  r.s_speed = s_speed;
  r.remaining = s_stop - s_speed;
  double v_cmd = 0.0;
  // The predicted pose already includes the travel during the latency; stop
  // when it is within half a cycle's travel of the stop, plus the drive's run-on after a zero
  // command (stop_run_on_s; 0 by default) at the speed it stops from, at most v_min: the profile
  // approaches every stop at v_min, and a rover still faster than that near the stop is braking
  // toward it (a run-on from there would stop it short, far from where it should stand).
  const double half_cycle = 0.5 * std::max(std::max(0.0, v), v_min) * dt +
    std::min(std::max(0.0, v), v_min) * std::max(0.0, params_.pursuit.stop_run_on_s);
  // Stopped for an obstacle (see the top of frenet_pursuit.hpp), or at the commit point for the
  // view (D17, held the same way): the hold ends when the way is free (a plan without such a
  // stop) or the stop point has moved on.
  const bool held_stop_point = held_.obstacle_stop || held_.view_stop;
  // D18: a wait point that moves on by a cell of the obstacle's picture is followed.
  const double restart = held_.wait_stop ?
    std::min(params_.obstacle_restart_distance_m, params_.borrow.wait_follow_m) :
    params_.obstacle_restart_distance_m;
  if (obstacle_hold_ && (!held_stop_point || s_stop > obstacle_hold_s_ + restart))
  {
    obstacle_hold_ = false;
  }
  if (stopped_at_end_) {
    v_cmd = 0.0;
  } else if (obstacle_hold_) {
    v_cmd = 0.0;
    r.stopping_for_obstacle = held_.obstacle_stop;
    r.stopped_for_view = held_.view_stop;
  } else if (r.remaining <= half_cycle) {
    v_cmd = 0.0;
    if (held_stop_point) {
      r.stopping_for_obstacle = held_.obstacle_stop;
      r.stopped_for_view = held_.view_stop;
      obstacle_hold_ = true;
      obstacle_hold_s_ = s_stop;
    } else {
      stopped_at_end_ = true;
    }
  } else {
    // The command is held until the next cycle: with speed_hold_periods it is the profile's
    // lowest speed over the stretch driven meanwhile (short of the stop, which the half-cycle
    // rule above decides), so a lower limit ahead holds already at the end of the hold.
    double v_profile = held_.profile.speedAt(s_speed);
    const double hold = std::max(0.0, params_.pursuit.speed_hold_periods) * dt * std::max(0.0, v);
    if (hold > 0.0) {
      const double s_end = std::min(s_speed + hold, s_stop - 1e-6);
      const int n = static_cast<int>(std::ceil((s_end - s_speed) / 0.025));
      for (int i = 1; i <= n; ++i) {
        v_profile = std::min(v_profile, held_.profile.speedAt(s_speed + (s_end - s_speed) * i / n));
      }
    }
    v_cmd = std::max(v_profile, v_min);
  }
  r.v = v_cmd;
  // D19 (B): standing held at the wait point or at the lane edge for the view: how long so far
  // (over new paths through the known block), and whether that still counts as progress.
  const bool holding = v_cmd <= 0.0 && !stopped_at_end_ && (held_.wait_stop || held_.view_stop);
  if (!holding) {
    hold_since_s_ = std::numeric_limits<double>::quiet_NaN();
  } else if (std::isnan(hold_since_s_)) {
    hold_since_s_ = now;
  }
  if (known_.valid) {
    known_.hold_since_s = hold_since_s_;
    known_.held = obstacle_hold_ && held_.wait_stop;
    if (known_.held) {
      const RefPoint q = ref_.at(obstacle_hold_s_);
      known_.stop_x = q.x;
      known_.stop_y = q.y;
    }
  }
  r.waiting_held = holding;
  r.waiting_s = holding ? now - hold_since_s_ : 0.0;
  const double limit = params_.borrow.wait_limit_s;
  r.wait_counts_as_progress = holding && limit > 0.0 && r.waiting_s <= limit;
  r.wait_limit_reached = holding && limit > 0.0 && r.waiting_s > limit;
  if (blocked_ && !borrowing_) {
    r.blocked_total_s = now - blocked_since_s_;
  }
  r.curvature = r.pursuit.curvature;
  double v_yaw = v_cmd;
  if (params_.yaw_rate_speed == YawRateSpeed::kPredicted && v_cmd > 0.0) {
    // The speed when the command acts: the measured one moved toward the command by the drive's
    // speed response (speed_latency_s as its time constant; latency_s when it is not set).
    const double lat = std::max(0.0, params_.pursuit.latency_s);
    const double tau = params_.pursuit.speed_latency_s >= 0.0 ?
      params_.pursuit.speed_latency_s : lat;
    const double f = tau > 1e-6 ? 1.0 - std::exp(-lat / tau) : 1.0;
    v_yaw = std::max(0.0, v) + (v_cmd - std::max(0.0, v)) * f;
  }
  r.yaw_rate = v_yaw * r.curvature;
  if (params_.angular_output == AngularOutput::kSteering &&
    params_.steering_per_angular_command > 0.0)
  {
    // The drive sets a steering angle per unit of command whatever the speed: send the
    // command for the steering angle of this curvature (also when stopping, the wheels
    // keep their angle).
    r.angular = std::atan(params_.wheel_base_m * r.curvature) / params_.steering_per_angular_command;
  } else {
    r.angular = r.yaw_rate;
  }
  r.stopped_at_end = stopped_at_end_;
  r.stopping_for_obstacle = r.stopping_for_obstacle || held_.obstacle_stop;
  r.status = StepStatus::kOk;
  r.cycle_time_us = microsSince(t0);
  return r;
}

std::vector<Pose2> FrenetPursuit::trajectoryPoses(
  double s_from, double step, double min_length, std::size_t max_points) const
{
  std::vector<Pose2> out;
  if (!held_.valid || !ref_.valid() || max_points == 0) {
    return out;
  }
  step = std::max(0.01, step);
  double s_to = std::max(held_.s_horizon, s_from + min_length);
  s_to = std::min(s_to, held_.profile.sStop());
  if (s_to < s_from) {
    s_to = s_from;
  }
  const std::size_t n = std::min(max_points - 1,
      static_cast<std::size_t>(std::ceil((s_to - s_from) / step)));
  out.reserve(n + 1);
  for (std::size_t i = 0; i <= n; ++i) {
    const double s = (n == 0) ? s_from : s_from + (s_to - s_from) * static_cast<double>(i) / n;
    const CartesianState c = held_.cartesian(ref_, s);
    out.push_back({c.x, c.y, c.theta});
  }
  return out;
}

}  // namespace frenet_pursuit_controller
