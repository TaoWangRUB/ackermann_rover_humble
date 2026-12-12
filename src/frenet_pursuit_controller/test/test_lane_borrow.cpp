// Passing a blocked lane through the oncoming lane, in the closed-loop model of the measured
// plant. The controller runs every 0.025, 0.037, 0.05 and 0.1 s of plant time: the controller
// server's loop runs at 10 Hz on wall time, which is 0.025 to 0.037 s of sim time per cycle at
// the simulator's real-time factor, and 0.1 s on the rover. Plant: steering dead time 0.125 s +
// lag 0.105 s with 0.32 rad per unit to the left and 0.39 to the right, speed dead time 0.10 s +
// lag 0.04 s, 0.30 m/s; the controller as the stack's overlay sets it (steering output 0.36 rad
// per unit, latencies 0.15 s). Boxes become lethal cells of 0.05 m and collisions are the
// costmaps' footprint, the body outline grown by footprint_padding, checked on the cells as Nav2
// checks it (obstacles.hpp); the band is that footprint grown by pass_clearance_m.
// Offsets are true, at base_link across the own lane's true centre, left positive; the body is
// the rover's outline. With ackermann_nav2_bringup's parameter files beside this package the
// LaneBorrowSimSpeed cases also run at the simulator's speed profile, the controller as the
// plugin reads it from those files (sim_speed_params.hpp), on the simulator's drive.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <functional>
#include <map>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "camera_model.hpp"
#include "closed_loop.hpp"
#include "obstacles.hpp"
#ifdef NAV2_CONFIG_DIR
#include "rclcpp/rclcpp.hpp"
#include "sim_speed_params.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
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

/// The same for the footprint's vertices: the largest distance, across the held trajectory's
/// heading, between a vertex where the rover is and where the held trajectory puts it at the
/// same station (base_link's offset and the heading error together).
std::map<std::pair<std::string, double>, double> & passFootprintTrackingError()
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

struct Pass;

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
  /// The costmap the controller reads holds only what the camera has seen (camera_model.hpp;
  /// the boxes present are the camera's world); otherwise every box is in it from the start.
  bool camera{false};
  camera::CameraParams camera_params;
  /// With the camera: the controller gets the view check of the camera's seen space (D17).
  bool view_rule{false};
  /// The view comes late: once the rover has stood at the commit point for this long (> 0), the
  /// camera becomes camera_late.
  double late_after_stood_s{-1.0};
  camera::CameraParams camera_late;
  /// The late box appears as soon as a borrow starts (instead of at appear_at_s), or this long
  /// (s) after it.
  bool appear_on_borrow_start{false};
  double appear_after_borrow_start_s{0.0};
  /// A view check that says "seen" until a borrow has started and "not seen" after it.
  bool view_lost_after_borrow_start{false};
  /// Diagnostics: called at every plant sample with the controller and the camera (if any).
  std::function<void(double t, const Pose2 & truth, const FrenetPursuit & ctrl,
    const camera::CameraModel * cam)> inspect;
  /// Diagnostics: one line per pass given up (D16): the re-plan's counts, whether the held pass
  /// trajectory was still free and inside the corridor, re-plans from the same start with the
  /// move-out share at 1.0 and without the costmap, and how far the plan taken leaves the own lane.
  bool diagnose_give_up{false};
  std::string label;
  /// The footprint the stack had before 2026-12-11: the 0.22 m circle (contact, the band its
  /// radius plus the pass clearance, the clearance check against it), for comparisons.
  bool circle_footprint{false};
  /// D18: these boxes are taken away once the rover has stood at the wait point for
  /// remove_after_wait_s (> 0) (with the camera their cells leave its costmap at once).
  std::vector<obstacles::Rect> remove_on_wait;
  double remove_after_wait_s{-1.0};
  /// D19: or once this long (> 0) has passed since the first stop at the wait point (whatever the
  /// rover did meanwhile).
  double remove_after_first_stop_s{-1.0};
  /// With the camera: a box taken away leaves the costmap at once (the model's default); false:
  /// only the camera's rays clear its cells (CameraParams::clear_by_rays).
  bool forget_instantly{true};
  /// Diagnostics: called with every cycle's result after the bookkeeping.
  std::function<void(double t, const StepResult & r, const camera::CameraModel * cam,
    const Pass & so_far)> on_result_extra;
  /// A box that moves (B7): boxes[moving_index] is moving(t) at plant time t.
  std::function<obstacles::Rect(double t)> moving;
  int moving_index{-1};
  /// D19: the controller server and the lane tree around the controller. nav2_progress: Nav2's
  /// progress check before every cycle (SimpleProgressChecker: the true pose moved
  /// progress_radius_m within progress_allowance_s); with wait_counts_as_progress the lane trees'
  /// LaneWaitProgressChecker (the controller's report of the previous cycle, a wait within its
  /// limit, counts as progress). A failed check ends the FollowPath goal: the controller is reset
  /// as the server resets it, the lane tree's recovery waits recovery_pause_s (nothing commanded)
  /// and sends the route again from where the rover stands (a new path: the route's points from
  /// restart_behind_m behind the rover on), at most max_retries times. The controller's wait limit
  /// (rule B) ends the goal at once, not retried (FOLLOW_PATH 107).
  bool nav2_progress{false};
  double progress_radius_m{0.5};
  double progress_allowance_s{10.0};
  bool wait_counts_as_progress{true};
  double recovery_pause_s{5.0};
  int max_retries{6};
  double restart_behind_m{0.25};
  /// D19: a new path (the same route from where the rover stands) once it has stood at the wait
  /// point for restart_after_wait_s (> 0): without a reset (an operator who sends the goal again)
  /// or, with restart_with_reset, after the server's reset and restart_pause_s of nothing (as
  /// after any failure). restart_path: the new path from the route's path and the rover's true
  /// pose (empty: the route's points from restart_behind_m behind the rover).
  double restart_after_wait_s{-1.0};
  bool restart_with_reset{false};
  double restart_pause_s{0.0};
  std::function<std::vector<Point2>(const std::vector<Point2> & path, const Pose2 & truth)>
  restart_path;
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
  double min_fp_clearance{1e9};       // costmap footprint to the lethal cells (true geometry)
  // Plant samples where the footprint (the body grown by the margin) at the true pose overlaps a
  // box itself (fp_hits: the margin breached; with the circle: the circle in a lethal cell, as
  // before), where it overlaps a lethal cell (fp_cells; the cells are up to one cell larger than
  // the box), and where Nav2's edge check on the cells finds it in contact there (fp_overlaps:
  // conservative or late by part of a cell at headings off the grid; obstacles.hpp,
  // TheCellModelChecksTheFootprintAsNav2).
  int fp_hits{0};
  int fp_cells{0};
  int fp_overlaps{0};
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
  int move_out_band_refusals{0};     // moves out refused because they had a pose in the band
  // Standing still (true speed below 0.01 m/s) during a borrow: for how long, where it first
  // stood, and the smallest clearances to the boxes while it stood.
  double stood_in_borrow_s{0.0};
  double stand_x{kNaN};
  double stand_y{kNaN};
  double stand_body{1e9};
  double stand_fp{1e9};
  double max_cmd_v{0.0};
  // Control cycles whose held trajectory has an obstacle stop (a stop planned for an obstacle).
  int obstacle_stop_cycles{0};
  // Largest true distance of base_link from the held trajectory (across it), during the pass
  // (from the first plan off the lane centre until back within 2 cm after the box) and over the
  // whole run.
  double max_track_pass{0.0};
  double max_track_all{0.0};
  // The same for the footprint's vertices (across the held trajectory's heading).
  double max_fp_track_pass{0.0};
  std::vector<double> plan_us;
  // The view rule and giving up (D15, D16): the controller's s at the first blocked plan, the
  // first confirming plan and the first borrow start (NaN: none); plans whose confirmed move out
  // waited for the view, moves out refused for the view, borrows given up; the largest true body
  // corner left of the own lane centre before the first give-up.
  double s_first_blocked{kNaN};
  double s_confirmed{kNaN};
  double s_borrow_start{kNaN};
  double v_borrow_start{kNaN};
  int given_up{0};
  double s_given_up{kNaN};
  double max_corner_before_given_up{-1e9};
  // D17: cycles whose held move out waits for the view (stops at the commit point), plans that
  // found the stretch seen after waiting, the time stood at the commit point and where (true
  // pose at the first such cycle, and the largest distance moved from it while still waiting),
  // the commit point of the first wait, the largest body corner left of the own lane centre while
  // the view was missing, the true offset and heading against the lane when the view cleared, and
  // commanded stops (v 0) between the first confirming plan and the first return to the lane.
  int view_pending_cycles{0};
  int view_cleared{0};
  double stood_for_view_s{0.0};
  double t_first_stood{kNaN};
  Pose2 stood_pose{kNaN, kNaN, kNaN};
  double creep_m{0.0};
  double s_commit{kNaN};
  double max_corner_view_missing{-1e9};
  double cleared_d{kNaN};
  double cleared_heading_deg{kNaN};
  double cleared_t{kNaN};
  int zero_v_in_pass{0};
  // After the first give-up: the largest body corner left of the own lane's centre; and at the
  // run's end, the left-most body corner of the final pose.
  double max_corner_after_given_up{-1e9};
  double end_corner{kNaN};
  // Diagnostics of the first give-up (World::diagnose_give_up): the held pass trajectory was free
  // and inside the corridor over the checked length (1), blocked (0), not checked (-1).
  int held_free_at_give_up{-1};
  // The plan that started the first borrow: its poses inside the band when no valid candidate
  // kept the band free (0: band free), and its end offset.
  int band_poses_at_borrow_start{-1};
  double d_end_at_borrow_start{kNaN};
  // D18: cycles whose held plan stops at the wait point, wait points taken and left, the extra
  // plans that asked whether a pass is possible; the first wait point and the contact it keeps
  // the gap from (controller's s); the time stood there (commanded 0), the true pose and station
  // 1 s after the first stop there and the largest distance moved from it while still waiting;
  // the largest body corner left of the own lane's centre while waiting; when the boxes were
  // taken away; the true station at the first borrow start.
  int wait_cycles{0};
  int wait_taken{0};
  int wait_ended{0};
  int wait_probes{0};
  double s_wait{kNaN};
  double wait_contact_s{kNaN};
  double stood_at_wait_s{0.0};
  double t_first_wait_stop{kNaN};
  Pose2 wait_pose{kNaN, kNaN, kNaN};
  double wait_s_true{kNaN};
  double wait_creep_m{0.0};
  double max_corner_waiting{-1e9};
  double t_removed{kNaN};
  double t_borrow_start{kNaN};
  double s_true_borrow_start{kNaN};
  // B7: the smallest distance along the lane from base_link to the moving box's rear (its
  // centre less half its length), and the true station where the rover first stood still.
  double min_follow_gap{1e9};
  // D19: the times Nav2's progress check failed, the new paths given, whether the goal ended (the
  // retries ran out, or the wait limit) and when the wait limit ended it; known blocks taken over
  // and dropped at a new path; cycles whose approach was capped at the wait point (not confirmed
  // yet); the largest true station from the first stand at the wait point until the first borrow
  // start (or the end), and the largest wait time and whether a wait within the limit was ever not
  // counted as progress.
  std::vector<double> progress_failures;
  int new_paths{0};
  bool goal_ended{false};
  double t_wait_limit{kNaN};
  int known_applied{0};
  int known_dropped{0};
  int capped_cycles{0};
  double max_s_before_pass{-1e9};
  double max_waiting_s{0.0};
  int wait_not_counted{0};
  double t_first_cap{kNaN};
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
  sc.collides = [&world](double x, double y, double yaw) {
      return world.grid.footprintHits(x, y, yaw);
    };
  const LaneBorrowParams & lb = cfg.controller.borrow;
  const obstacles::Footprint band = obstacles::footprint(lb.pass_clearance_m);
  if (lb.enabled && lb.pass_clearance_m > 0.0) {
    sc.in_band = [&world, band](double x, double y, double yaw) {
        return world.grid.footprintHits(x, y, yaw, band);
      };
  }
  if (world.circle_footprint) {
    sc.collides = [&world](double x, double y, double) {return world.grid.circleHits(x, y);};
    const double band_r = obstacles::kRobotRadius + lb.pass_clearance_m;
    if (lb.enabled && lb.pass_clearance_m > 0.0) {
      sc.in_band = [&world, band_r](double x, double y, double) {
          return world.grid.circleHits(x, y, band_r);
        };
    }
  }
  // The camera model: the controller's costmap is what the camera has seen; scans at the
  // camera's rate (plant samples), costmap updates every second control cycle (5 Hz of wall time
  // beside the 10 Hz controller loop).
  std::shared_ptr<camera::CameraModel> cam;
  double cycle_t = 0.0;
  int cycles = 0;
  if (world.camera) {
    cam = std::make_shared<camera::CameraModel>(world.camera_params);
    sc.collides = [cam](double x, double y, double yaw) {
        return cam->costmap().footprintHits(x, y, yaw);
      };
    if (lb.enabled && lb.pass_clearance_m > 0.0) {
      sc.in_band = [cam, band](double x, double y, double yaw) {
          return cam->costmap().footprintHits(x, y, yaw, band);
        };
    }
    if (world.view_rule) {
      sc.in_view = [cam, &cycle_t](double x, double y, double yaw) {
          return cam->inView(x, y, cycle_t, yaw);
        };
    }
    sc.on_cycle = [cam, &cycle_t, &cycles, &present](double t, const Pose2 & truth) {
        cycle_t = t;
        if (cam->due(t)) {
          cam->scan(t, truth, present);
        }
        cam->updateSeen();
        if (cycles++ % 2 == 0) {
          cam->updateCostmap();
        }
      };
  }
  // D19: the controller server and the lane tree around the controller (World::nav2_progress,
  // restart_after_wait_s).
  const std::vector<Point2> route_path = sc.path.empty() ? hall::routePath(sc.route) : sc.path;
  const auto pathFrom = [&route_path, &world](const Pose2 & p) {
      std::size_t best = 0;
      double bd = 1e18;
      for (std::size_t i = 0; i < route_path.size(); ++i) {
        const double d = std::hypot(route_path[i].x - p.x, route_path[i].y - p.y);
        if (d < bd) {
          bd = d;
          best = i;
        }
      }
      double back = 0.0;
      while (best > 0 && back < world.restart_behind_m) {
        back += std::hypot(route_path[best].x - route_path[best - 1].x,
            route_path[best].y - route_path[best - 1].y);
        --best;
      }
      return std::vector<Point2>(route_path.begin() + static_cast<long>(best), route_path.end());
    };
  bool last_counts = false;
  bool last_limit = false;
  bool base_set = false;
  Pose2 base_pose{0.0, 0.0, 0.0};
  double base_t = 0.0;
  double pause_until = -1.0;
  bool ended = false;
  int retries = 0;
  bool restarted = false;
  const bool around = world.nav2_progress || world.restart_after_wait_s > 0.0;
  if (around) {
    sc.intervene = [&](double t, const Pose2 & truth, FrenetPursuit & ctrl) {
        if (ended) {
          return true;
        }
        if (pause_until >= 0.0) {
          if (t < pause_until - 1e-9) {
            return true;
          }
          pause_until = -1.0;
          // The route again from where the rover stands: a new goal for the controller server.
          ctrl.setPath(restarted && world.restart_path ? world.restart_path(route_path, truth) :
            pathFrom(truth));
          ++out.new_paths;
          base_set = false;
          last_counts = false;
          last_limit = false;
        }
        if (world.restart_after_wait_s > 0.0 && !restarted &&
          out.stood_at_wait_s >= world.restart_after_wait_s)
        {
          restarted = true;
          if (world.restart_with_reset) {
            ctrl.reset();
            pause_until = t + world.restart_pause_s;
            return true;
          }
          ctrl.setPath(world.restart_path ? world.restart_path(route_path, truth) :
            pathFrom(truth));
          ++out.new_paths;
          base_set = false;
        }
        if (last_limit) {
          // The controller's wait limit: the goal ends (FOLLOW_PATH 107, not retried).
          ended = true;
          out.goal_ended = true;
          out.t_wait_limit = t;
          ctrl.reset();
          return true;
        }
        if (world.nav2_progress) {
          if (!base_set ||
            std::hypot(truth.x - base_pose.x, truth.y - base_pose.y) > world.progress_radius_m ||
            (world.wait_counts_as_progress && last_counts))
          {
            base_pose = truth;
            base_t = t;
            base_set = true;
          } else if (t - base_t > world.progress_allowance_s) {
            // "Failed to make progress": the server resets the controller; the lane tree retries.
            out.progress_failures.push_back(t);
            ctrl.reset();
            if (++retries > world.max_retries) {
              ended = true;
              out.goal_ended = true;
              return true;
            }
            pause_until = t + world.recovery_pause_s;
            return true;
          }
        }
        return false;
      };
  }
  bool borrow_seen = false;
  double borrow_start_t = 0.0;
  // D17 bookkeeping: the true pose and its offset and heading against the lane at the last
  // sample, whether the view is missing now, the time of the previous cycle.
  Pose2 last_true{0.0, 0.0, 0.0};
  double last_d = 0.0;
  double last_dyaw = 0.0;
  bool view_missing_now = false;
  bool waiting_now = false;
  bool removed = false;
  double last_s_true = 0.0;
  double prev_cycle_t = -1.0;
  bool in_confirmed_pass = false;
  bool late_switched = false;
  if (world.view_lost_after_borrow_start) {
    sc.in_view = [&borrow_seen](double, double, double) {return !borrow_seen;};
  }
  bool in_pass = false;
  double s_ref = -1.0;
  bool borrowing_now = false;
  Pose2 prev_pose;
  double prev_ts = -1.0;
  bool appeared = false;
  // For the give-up diagnostics: the controller (known from the first plant sample on) and its
  // held trajectory before this cycle's re-plan.
  const FrenetPursuit * ctrl_seen = nullptr;
  Trajectory prev_held;
  const auto diagnose = [&](double t, const StepResult & r) {
      const FrenetPursuit & ctrl = *ctrl_seen;
      const ReferenceLine & ref = ctrl.reference();
      const LaneCorridor & cor = ctrl.corridor();
      const FrenetPursuitParams & kp = ctrl.params();
      FrenetPlanner planner(kp.planner);
      const double check_to = std::min(r.s + kp.planner.collision_check_length_m, ref.length());
      // (1) The held pass trajectory from base_link's station: what D13 (b) checks.
      bool on_road = false;
      const double sb = planner.firstBlocked(ref, prev_held, r.s, check_to, sc.collides, &cor,
          0.0, &on_road);
      char sb_text[24] = "";
      if (!std::isinf(sb)) {
        std::snprintf(sb_text, sizeof(sb_text), "%.2f", sb);
      }
      // The same on the poses the plan was checked on (s0 + k check_step_m).
      bool on_road_grid = false;
      double sg = std::numeric_limits<double>::infinity();
      {
        const double step = kp.planner.check_step_m;
        for (double s = prev_held.s0 + std::ceil((r.s - prev_held.s0) / step - 1e-9) * step;
          s <= check_to + 1e-9; s += step)
        {
          const CartesianState q = prev_held.cartesian(ref, s);
          if (sc.collides(q.x, q.y, q.theta)) {
            sg = s;
            break;
          }
          if (cor.excess(ref, s, prev_held.d(s), prev_held.dd(s), true) > 0.0) {
            sg = s;
            on_road_grid = true;
            break;
          }
        }
      }
      out.held_free_at_give_up = std::isinf(sg) ? 1 : 0;
      char sg_text[64] = "free";
      if (!std::isinf(sg)) {
        std::snprintf(sg_text, sizeof(sg_text), "%s at %.2f", on_road_grid ? "corridor" : "contact",
          sg);
      }
      // (2) Re-plans from the held trajectory's state at the rover (the start the controller
      // takes while it tracks within its limits), allowed to borrow: as the controller has it,
      // with the move-out share at 1.0, and without the costmap.
      FrenetState st;
      st.s = r.s;
      st.d = prev_held.d(r.s);
      st.dd = prev_held.dd(r.s);
      st.ddd = prev_held.ddd(r.s);
      st.v = prev_held.profile.speedAt(r.s);
      const double vt = kp.planner.speed.v_max;
      const auto replan = [&](double share, bool with_costmap, PlanStats * ps) {
          LaneBorrowParams bp = cor.params();
          bp.move_out_curvature_share = share;
          LaneCorridor c2;
          c2.build(ref, bp, cor.borrowOnPath());
          return planner.plan(ref, st, vt, ref.length(), with_costmap ? sc.collides : CollisionFn(),
              ps, &c2, true, sc.in_band);
        };
      PlanStats a, b, c;
      const Trajectory ta = replan(cor.params().move_out_curvature_share, true, &a);
      const Trajectory tb = replan(1.0, true, &b);
      const Trajectory tc = replan(cor.params().move_out_curvature_share, false, &c);
      // (3) The plan taken (the own lane's stop): how far its body leaves the own lane up to its
      // stop.
      const Trajectory & taken = ctrl.trajectory();
      double own_excess = 0.0;
      for (double s = r.s; s <= std::min(taken.profile.sStop(), ref.length()) + 1e-9; s += 0.05) {
        own_excess = std::max(own_excess, cor.excess(ref, s, taken.d(s), taken.dd(s), false));
      }
      const double kmax = kp.planner.max_curvature;
      std::printf("[give-up diag] %s t %.2f s %.3f: true d %+.3f heading %+.1f deg, cmd v %.2f, "
        "start from %s (%s) | re-plan: %d/%d feasible, %d corridor, %d move-out, %d way back "
        "refused | held: d_end %+.2f S %.2f from s0 %.2f (%.2f m ago), |k| max %.0f %% of the "
        "limit, from s %.2f: %s%s (on the plan's poses: %s) | from the held state (d %+.3f dd %+.3f v %.2f): as is %s "
        "(%d/%d feasible, %d move-out), share 1.0 %s (d_end %+.2f), without the costmap %s "
        "(d_end %+.2f, %d/%d feasible, %d move-out, %d corridor) | plan taken: own lane excess "
        "%.3f m up to its stop %.2f\n",
        world.label.c_str(), t, r.s, last_d, last_dyaw * 180.0 / M_PI, r.v,
        r.start_from_held ? "held" : "measured", toString(r.replan), r.plan_stats.feasible,
        r.plan_stats.evaluated, r.plan_stats.corridor_rejections,
        r.plan_stats.move_out_rejections, r.plan_stats.way_back_band_refusals, prev_held.d_end,
        prev_held.S, prev_held.s0, r.s - prev_held.s0, 100.0 * prev_held.max_abs_kappa / kmax,
        r.s, std::isinf(sb) ? "free and inside the corridor" : (on_road ? "leaves the corridor at "
        : "contact at "), sb_text, sg_text, st.d, st.dd, st.v,
        a.own_offsets_only ? "none valid" : "valid", a.feasible, a.evaluated,
        a.move_out_rejections, b.own_offsets_only ? "none valid" : "valid", tb.d_end,
        c.own_offsets_only ? "none valid" : "valid", tc.d_end, c.feasible, c.evaluated,
        c.move_out_rejections, c.corridor_rejections, own_excess, taken.profile.sStop());
      (void)ta;
    };
  sc.on_result = [&out, &world, &jump_index, &rebuild, &in_pass, &borrowing_now, &borrow_seen,
      &borrow_start_t, &appeared, &present, &last_true, &last_d, &last_dyaw, &view_missing_now, &prev_cycle_t,
      &in_confirmed_pass, &late_switched, cam, &ctrl_seen, &prev_held, &diagnose, &waiting_now,
      &removed, &last_s_true, &last_counts, &last_limit](double t, const StepResult & r) {
      // D19.
      last_counts = r.wait_counts_as_progress;
      last_limit = r.wait_limit_reached;
      out.known_applied += r.known_block_applied ? 1 : 0;
      out.known_dropped += r.known_block_dropped ? 1 : 0;
      out.capped_cycles += r.approach_capped ? 1 : 0;
      if (r.approach_capped && std::isnan(out.t_first_cap)) {
        out.t_first_cap = t;
      }
      out.max_waiting_s = std::max(out.max_waiting_s, r.waiting_s);
      if (r.waiting_held && !r.wait_counts_as_progress && !r.wait_limit_reached) {
        ++out.wait_not_counted;
      }
      if (r.pass_given_up && world.diagnose_give_up && ctrl_seen != nullptr && prev_held.valid) {
        diagnose(t, r);
      }
      if (r.replan != ReplanReason::kNone && ctrl_seen != nullptr) {
        prev_held = ctrl_seen->trajectory();
      }
      borrowing_now = r.borrowing;
      const double dt = prev_cycle_t >= 0.0 ? t - prev_cycle_t : 0.0;
      prev_cycle_t = t;
      view_missing_now = r.view_pending;
      out.view_pending_cycles += r.view_pending ? 1 : 0;
      // D18.
      waiting_now = r.wait_point;
      out.wait_cycles += r.wait_point ? 1 : 0;
      out.wait_taken += r.wait_taken ? 1 : 0;
      out.wait_ended += r.wait_ended ? 1 : 0;
      out.wait_probes += r.wait_probe ? 1 : 0;
      if (r.wait_point && std::isnan(out.s_wait)) {
        out.s_wait = r.s_wait;
        out.wait_contact_s = r.wait_contact_s;
      }
      if (r.wait_point && r.v <= 0.0) {
        if (std::isnan(out.t_first_wait_stop)) {
          out.t_first_wait_stop = t;
        }
        if (std::isnan(out.wait_pose.x) && t - out.t_first_wait_stop >= 1.0 - 1e-9) {
          out.wait_pose = last_true;
          out.wait_s_true = last_s_true;
        }
        out.stood_at_wait_s += dt;
      }
      if (r.wait_point && !std::isnan(out.wait_pose.x)) {
        out.wait_creep_m = std::max(out.wait_creep_m,
            std::hypot(last_true.x - out.wait_pose.x, last_true.y - out.wait_pose.y));
      }
      if (!removed && ((world.remove_after_wait_s > 0.0 &&
        out.stood_at_wait_s >= world.remove_after_wait_s) ||
        (world.remove_after_first_stop_s > 0.0 && !std::isnan(out.t_first_wait_stop) &&
        t - out.t_first_wait_stop >= world.remove_after_first_stop_s)))
      {
        for (const auto & b : world.remove_on_wait) {
          for (auto it = present.begin(); it != present.end(); ++it) {
            if (std::fabs(it->cx - b.cx) < 1e-9 && std::fabs(it->cy - b.cy) < 1e-9) {
              present.erase(it);
              break;
            }
          }
          if (cam && world.forget_instantly) {
            cam->forget(b);
          }
        }
        rebuild();
        removed = true;
        out.t_removed = t;
      }
      if (r.borrow_started && std::isnan(out.t_borrow_start)) {
        out.t_borrow_start = t;
        out.s_true_borrow_start = last_s_true;
      }
      if (r.view_pending && std::isnan(out.s_commit)) {
        out.s_commit = r.s_commit;
      }
      if (r.view_cleared) {
        if (out.view_cleared++ == 0) {
          out.cleared_d = last_d;
          out.cleared_heading_deg = last_dyaw * 180.0 / M_PI;
          out.cleared_t = t;
        }
      }
      if (r.stopped_for_view) {
        if (std::isnan(out.t_first_stood)) {
          out.t_first_stood = t;
        }
        // Where it stands: 1 s after the stop was commanded (the plant has come to rest).
        if (std::isnan(out.stood_pose.x) && t - out.t_first_stood >= 1.0 - 1e-9) {
          out.stood_pose = last_true;
        }
        out.stood_for_view_s += dt;
      }
      if (r.view_pending && !std::isnan(out.stood_pose.x)) {
        out.creep_m = std::max(out.creep_m,
            std::hypot(last_true.x - out.stood_pose.x, last_true.y - out.stood_pose.y));
      }
      if (cam && world.late_after_stood_s > 0.0 && !late_switched &&
        out.stood_for_view_s >= world.late_after_stood_s)
      {
        cam->setParams(world.camera_late);
        late_switched = true;
      }
      if (r.borrow_confirmed && std::isnan(out.s_confirmed)) {
        in_confirmed_pass = true;
      }
      if (r.back_in_lane) {
        in_confirmed_pass = false;
      }
      if (in_confirmed_pass && r.v <= 0.0) {
        ++out.zero_v_in_pass;
      }
      if (r.own_lane_blocked && std::isnan(out.s_first_blocked)) {
        out.s_first_blocked = r.s;
      }
      if (r.borrow_confirmed && std::isnan(out.s_confirmed)) {
        out.s_confirmed = r.s;
      }
      if (r.borrow_started && std::isnan(out.s_borrow_start)) {
        out.s_borrow_start = r.s;
        out.v_borrow_start = r.v;
        out.band_poses_at_borrow_start = r.plan_stats.band_counted ? r.plan_stats.band_poses : 0;
        out.d_end_at_borrow_start = r.d_end;
      }
      if (r.held_stop && out.held_stops == 0 && world.diagnose_give_up && ctrl_seen != nullptr) {
        const Trajectory & h = ctrl_seen->trajectory();
        std::printf("[held stop] %s t %.2f s %.3f: the held trajectory (d_end %+.2f) is blocked "
          "(%s) at %.2f, stop at %.2f; re-plan %d/%d feasible, %d corridor, %d move-out, %d way "
          "back refused, band counted %d\n", world.label.c_str(), t, r.s, h.d_end,
          h.road_stop ? "corridor" : "contact", h.s_collision, h.profile.sStop(),
          r.plan_stats.feasible, r.plan_stats.evaluated, r.plan_stats.corridor_rejections,
          r.plan_stats.move_out_rejections, r.plan_stats.way_back_band_refusals,
          r.plan_stats.band_counted ? 1 : 0);
      }
      if (r.pass_given_up && out.given_up++ == 0) {
        out.s_given_up = r.s;
      }
      if (r.borrow_started && !borrow_seen) {
        borrow_start_t = t;
      }
      if (r.borrow_started) {
        borrow_seen = true;
      }
      if (world.appear_on_borrow_start && borrow_seen && !appeared &&
        t - borrow_start_t >= world.appear_after_borrow_start_s - 1e-9)
      {
        world.grid.add(world.late_box);
        present.push_back(world.late_box);
        appeared = true;
      }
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
      if (ctrl_seen != nullptr && ctrl_seen->hasTrajectory() &&
        ctrl_seen->trajectory().obstacle_stop)
      {
        ++out.obstacle_stop_cycles;
      }
      out.held_kept += r.held_kept ? 1 : 0;
      out.held_stops += r.held_stop ? 1 : 0;
      out.way_back_refusals += r.plan_stats.way_back_band_refusals;
      out.move_out_band_refusals += r.plan_stats.move_out_band_refusals;
      out.max_cmd_v = std::max(out.max_cmd_v, r.v);
      out.borrow_starts += r.borrow_started ? 1 : 0;
      out.backs += r.back_in_lane ? 1 : 0;
      if (world.on_result_extra) {
        world.on_result_extra(t, r, cam.get(), out);
      }
    };
  sc.on_sample = [&](double ts, const Pose2 & p, const FrenetPursuit & ctrl) {
      ctrl_seen = &ctrl;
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
      last_true = p;
      last_s_true = tc.s;
      last_d = d;
      if (world.moving && world.moving_index >= 0 &&
        static_cast<std::size_t>(world.moving_index) < present.size())
      {
        const obstacles::Rect m = world.moving(ts);
        obstacles::Rect & cur = present[static_cast<std::size_t>(world.moving_index)];
        if (std::hypot(m.cx - cur.cx, m.cy - cur.cy) > 1e-3 || std::fabs(m.yaw - cur.yaw) > 1e-3) {
          cur = m;
          rebuild();
        }
        // Along the lane: base_link to the box's rear (the box's own heading).
        const double ahead = std::cos(m.yaw) * (m.cx - p.x) + std::sin(m.yaw) * (m.cy - p.y) -
          m.hl;
        if (out.borrow_starts == 0) {
          out.min_follow_gap = std::min(out.min_follow_gap, ahead);
        }
      }
      last_dyaw = normalizeAngle(p.yaw - tc.theta);
      if (d > out.max_d) {
        out.max_d = d;
        out.s_at_max_d = tc.s;
      }
      out.min_d = std::min(out.min_d, d);
      if (cam && cam->due(ts)) {
        cam->scan(ts, p, present);
      }
      for (const auto & c : obstacles::body(p).corners()) {
        const double dc = signedOffset(truth[nearestTrue(truth, c.x, c.y, hint)], c.x, c.y);
        out.max_corner = std::max(out.max_corner, dc);
        out.min_corner = std::min(out.min_corner, dc);
        if (out.given_up == 0) {
          out.max_corner_before_given_up = std::max(out.max_corner_before_given_up, dc);
        } else {
          out.max_corner_after_given_up = std::max(out.max_corner_after_given_up, dc);
        }
        if (view_missing_now) {
          out.max_corner_view_missing = std::max(out.max_corner_view_missing, dc);
        }
        if (waiting_now) {
          out.max_corner_waiting = std::max(out.max_corner_waiting, dc);
        }
      }
      double body_now = 1e9;
      for (const auto & b : present) {
        body_now = std::min(body_now, obstacles::distance(obstacles::body(p), b));
      }
      out.min_body_clearance = std::min(out.min_body_clearance, body_now);
      const double cc = world.circle_footprint ?
        world.grid.distanceToLethal(p.x, p.y, 1.0) - obstacles::kRobotRadius :
        world.grid.footprintClearance(p.x, p.y, p.yaw, 0.5);
      out.min_fp_clearance = std::min(out.min_fp_clearance, cc);
      bool into_box = false;
      if (!world.circle_footprint) {
        const obstacles::Rect fr = obstacles::footprintRect(p);
        for (const auto & b : present) {
          into_box = into_box || obstacles::overlap(fr, b);
        }
      }
      out.fp_hits += (world.circle_footprint ? cc < 0.0 : into_box) ? 1 : 0;
      out.fp_cells += (world.circle_footprint ? cc < 0.0 :
        world.grid.footprintOverlaps(p.x, p.y, p.yaw)) ? 1 : 0;
      out.fp_overlaps += (world.circle_footprint ? cc < 0.0 :
        world.grid.footprintHits(p.x, p.y, p.yaw)) ? 1 : 0;
      if (prev_ts >= 0.0 && ts > prev_ts + 1e-9) {
        const double v = std::hypot(p.x - prev_pose.x, p.y - prev_pose.y) / (ts - prev_ts);
        if (borrowing_now && v < 0.01) {
          if (out.stood_in_borrow_s == 0.0) {
            out.stand_x = p.x;
            out.stand_y = p.y;
          }
          out.stood_in_borrow_s += ts - prev_ts;
          out.stand_body = std::min(out.stand_body, body_now);
          out.stand_fp = std::min(out.stand_fp, cc);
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
          const CartesianState q = ctrl.trajectory().cartesian(ref, pr.s);
          const auto vt = obstacles::footprintVertices(p.x, p.y, p.yaw);
          const auto vp = obstacles::footprintVertices(q.x, q.y, q.theta);
          for (int k = 0; k < 4; ++k) {
            const double across = -std::sin(q.theta) * (vt[k].x - vp[k].x) +
              std::cos(q.theta) * (vt[k].y - vp[k].y);
            out.max_fp_track_pass = std::max(out.max_fp_track_pass, std::fabs(across));
          }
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
      if (!std::isnan(out.wait_s_true) && out.borrow_starts == 0) {
        out.max_s_before_pass = std::max(out.max_s_before_pass, tc.s);
      }
      if (world.inspect) {
        world.inspect(ts, p, ctrl, cam.get());
      }
    };
  out.r = run(sc, cfg, &out.end);
  {
    const std::size_t h = nearestTrue(truth, out.end.x, out.end.y, 0, 0, truth.size());
    for (const auto & c : obstacles::body(out.end).corners()) {
      const double dc = signedOffset(truth[nearestTrue(truth, c.x, c.y, h)], c.x, c.y);
      out.end_corner = std::isnan(out.end_corner) ? dc : std::max(out.end_corner, dc);
    }
  }
  return out;
}

/// Smallest k * 0.05 m beside the box at which the footprint grown by extra (0: the costmap's,
/// the pass clearance: the band's), parallel to the lane, clears its cells all along (true
/// geometry, every 5 mm over the box's stretch +-0.6 m).
double firstFreeOffset(
  const std::vector<hall::Piece> & route, const World & world, double s_box, double extra = 0.0)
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
      if (w.grid.footprintOverlaps(t.x - d * std::sin(t.theta), t.y + d * std::cos(t.theta),
        t.theta, obstacles::footprint(extra)))
      {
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
    "clearance %s | footprint clearance %s (%d into a box, %d into cells, %d in Nav2's check) | back within 2 cm %.2f m after the "
    "box | d_end max %.2f, %d plans (%d own offsets only, %d band counts), borrows %d/%d | "
    "tracking error pass %.1f mm, run %.1f mm | stop %+.1f/%+.1f cm, end s %.2f | |k| max %.2f "
    "(%d over)\n",
    label.c_str(), p.r.finished ? "goal" : "STOP", p.max_d, p.s_at_max_d, p.min_d, p.min_corner,
    p.max_corner, clearanceText(p.min_body_clearance).c_str(),
    clearanceText(p.min_fp_clearance).c_str(), p.fp_hits, p.fp_cells, p.fp_overlaps,
    p.back_from_box,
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
  double & f = passFootprintTrackingError()[{settings, period_s}];
  f = std::max(f, p.max_fp_track_pass);
}

/// Checks of a pass past a box: reached the goal within version 1's stop error, never
/// touched, out only as far as the band needs, inside the road, back in the lane.
void expectPass(const Pass & p, double first_band_free)
{
  EXPECT_TRUE(p.r.finished);
  EXPECT_GT(p.min_body_clearance, 0.0);
  EXPECT_EQ(p.fp_hits, 0);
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
      kClearance);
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
      kClearance);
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
      kClearance);
  std::printf("[%s] lane centre y %+.2f m, box face %.2f m right of it: first free offset "
    "%.2f m, with the band %.2f m\n", label.c_str(), lane_y, lane_y - face_y, c.first_free,
    c.first_band_free);
  return c;
}

}  // namespace

// A box beside the own lane's right edge line inside the band from the lane centre (the footprint
// clears it there), where an offset inside the own lane keeps the band free: passed in the lane,
// no borrow. (With the 0.22 m circle and its 0.02 m band the cells were 0.21 m right of the
// centre, touched by the circle from the centre and clear of the band 0.05 m left of it; with the
// footprint (side 0.137 m) the cells are clear from the centre and inside the band, 0.10 m.)
TEST(LaneBorrow, PassesABoxBesideTheLaneWithinTheLane)
{
  // The lethal cells 0.21 m right of the lane centre: the footprint (side 0.137 m) clears them
  // from the centre, the band (0.237 m) does not; 0.05 m left of the centre the band is free.
  const BesideCase c = besideTheLane("beside", 0.01, -0.21);
  ASSERT_DOUBLE_EQ(c.first_free, 0.0);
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
      EXPECT_EQ(p.fp_hits, 0);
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
  // The lethal cells 0.06 m right of the lane centre: the footprint (side 0.137 m) touches them
  // from every offset inside the own lane (with the 0.22 m circle: cells 0.16 m right).
  const BesideCase c = besideTheLane("beside, borrow", 0.01, -0.06);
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
  // The lethal cells 0.11 m right of the lane centre: the footprint (side 0.137 m) touches them
  // from the centre and is free 0.05 m left of it, by 0.023 m, inside the band (with the 0.22 m
  // circle: cells 0.15 m right, lane centre at y 0.03).
  const BesideCase c = besideTheLane("inside the band", 0.01, -0.11);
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
  EXPECT_EQ(p.fp_hits, 0);
  EXPECT_GT(p.min_body_clearance, 0.0);
  EXPECT_EQ(v1.fp_hits, 0);
  EXPECT_GT(v1.min_body_clearance, 0.0);
  EXPECT_LE(p.max_d, kOwnLaneBase);
  EXPECT_LE(p.max_corner, kCentreLineFace);
  EXPECT_EQ(p.borrow_starts, 0);
  EXPECT_NEAR(p.end_s, v1.end_s, grid + v_min * period_s + 0.01);
  expectSafeCommands(p);
}

/// Lane borrowing with the wait off (borrow_wait_gap_m 0): the stop of version 1 before a blockage
/// no pass can get round (the tests of "both lanes blocked stops as version 1").
SimConfig withoutWait(SimConfig c)
{
  c.controller.borrow.wait_gap_m = 0.0;
  return c;
}

/// With the wait (D18): the rover stands borrow_wait_gap_m before the first contact instead of
/// obstacle_stop_margin_m, so version 1's stop less the difference, within the stop's scatter; in
/// its lane, nothing touched, no pass.
void expectWait(const Pass & p, const Pass & v1, const SimConfig & cfg)
{
  EXPECT_FALSE(p.r.finished);
  EXPECT_EQ(p.borrow_starts, 0);
  EXPECT_GE(p.wait_taken, 1);
  EXPECT_EQ(p.fp_hits, 0);
  EXPECT_LE(p.max_corner, kCentreLineFace);
  const double shift = cfg.controller.borrow.wait_gap_m - cfg.controller.planner.obstacle_stop_margin_m;
  EXPECT_NEAR(p.end_s, v1.end_s - shift, 0.10);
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
  return p.fp_hits > 0 || p.min_body_clearance <= 0.0;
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
          "%s, footprint %s (%d into a box, %d into cells, %d in Nav2's check), borrows %d/%d, given up %d, band counts %d, held %d/%d, ways "
          "back refused %d\n", trace, p.r.finished ? "goal" : "STOP", p.end_s, p.max_d,
          p.min_corner, p.max_corner, clearanceText(p.min_body_clearance).c_str(),
          clearanceText(p.min_fp_clearance).c_str(), p.fp_hits, p.fp_cells, p.fp_overlaps,
          p.borrow_starts, p.backs,
          p.given_up, p.band_counted, p.held_kept, p.held_stops, p.way_back_refusals);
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
  std::printf("      version 1: end s %.3f, body clearance %.3f m, footprint clearance %+.3f m (%d "
    "hits)\n", v1.end_s, v1.min_body_clearance, v1.min_fp_clearance, v1.fp_hits);
}

// Both lanes blocked: with the wait off (borrow_wait_gap_m 0) stops before the boxes as version 1;
// with it (D18) at the wait point, gap - obstacle_stop_margin_m earlier; never moves out.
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
      const Pass p = drive(sc, withoutWait(withBorrow(measuredPlant(seed, period), {})), world);
      const SimConfig cfg = withBorrow(measuredPlant(seed, period), {});
      const Pass w = drive(sc, cfg, world);
      printPass("[blocked] " + periodLabel(period, seed), p);
      printPass("[blocked, wait] " + periodLabel(period, seed), w);
      printVersionOneStop(v1);
      SCOPED_TRACE(periodLabel(period, seed));
      expectStop(p, v1, period);
      expectWait(w, v1, cfg);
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
// its near face 0.2 m or 0.8 m beyond the first box's far face. Whenever no candidate is valid
// the held trajectory runs into the second box, and the rover stops on it before that box.
// (1) 0.2 m: no way back ever fits between the boxes; the rover stands in the oncoming lane past
// the first box, before the second, and with no reverse it stays there. (2) 0.8 m: ways back
// that fit within the curvature limit but only inside the band are refused, until one that keeps
// the band free fits, and is taken. In both, neither box is touched (costmap footprint and body)
// and the body stays on the road. With the 0.22 m circle the gaps were 0.3 m and 0.8 m, and at
// 0.8 m the rover also stopped on the held trajectory before the band-free way back fitted; with
// the footprint a way back fits between the boxes from 0.3 m on and needs no stop at 0.8 m
// (DISABLED_BoxAheadGapSweep).
TEST(LaneBorrow, BoxAheadInTheOncomingLaneDuringABorrow)
{
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  for (const double gap : {0.2, 0.8}) {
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
            "centre (body %s, footprint %s from the boxes while standing)\n", p.stood_in_borrow_s,
            p.stand_x, p.stand_y, clearanceText(p.stand_body).c_str(),
            clearanceText(p.stand_fp).c_str());
        } else {
          std::printf("never stood still during the borrow\n");
        }
        SCOPED_TRACE(label);
        EXPECT_EQ(p.borrow_starts, 1);
        if (gap < 0.5) {
          EXPECT_GT(p.held_stops, 0);
        }
        EXPECT_EQ(p.fp_hits, 0);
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
// footprint but clear of the body) is held by version 1's obstacle stop: every candidate starts in
// contact, none is free, and the stop is where the rover stands, also once a borrow is allowed.
// No special rule: Nav2's progress checker ends the attempt and the lane tree's recovery takes
// over (not part of this model). Documents what happens.
TEST(LaneBorrow, FootprintAlreadyInContactStaysStopped)
{
  Scenario sc = straight(8.0);
  sc.t_max = 15.0;
  World world;
  // The cell x 0.00..0.05, y -0.15..-0.10: the footprint's right side (0.087 m + the padding)
  // lies in it, the body 0.013 m clear of it (with the 0.22 m circle the cell was y -0.20..-0.15).
  ASSERT_GT(obstacles::footprint().half_width, 0.10);
  ASSERT_LT(obstacles::footprint().half_width, 0.15);
  world.boxes.push_back(obstacles::box(0.025, -0.125, 0.0, 0.04, 0.04));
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
  CollisionFn contact;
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
    const obstacles::Footprint band_fp =
      obstacles::footprint(cfg.controller.borrow.pass_clearance_m);
    contact = [this](double x, double y, double yaw) {return grid.footprintHits(x, y, yaw);};
    band = [this, band_fp](double x, double y, double yaw) {
        return grid.footprintHits(x, y, yaw, band_fp);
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
  // The box's near face 2.0 m ahead of base_link: first contact about 1.7 m ahead (the
  // footprint's front), in the window.
  b.grid.add(obstacles::box(start.s + 2.1, 0.0, 0.0, 0.2, 0.2));
  PlanStats st;
  const Trajectory t = b.planner.plan(b.ref, start, 2.0, b.ref.length(), b.contact, &st,
      &b.corridor, false, b.band);
  const Trajectory v1 = b.planner.plan(b.ref, start, 2.0, b.ref.length(), b.contact);
  ASSERT_TRUE(st.own_lane_blocked);
  ASSERT_TRUE(t.obstacle_stop);
  ASSERT_TRUE(v1.obstacle_stop);
  EXPECT_NEAR(t.profile.sStop(), v1.profile.sStop(), 1e-9);
  // On the profile's grid (0.05 m from the start here; between its points v^2 is linear).
  const double dec = cfg.controller.planner.speed.decel_max;
  const double v_pass = cfg.controller.borrow.max_speed_mps;
  double worst = -1e9;
  for (int k = 0; start.s + 0.05 * k < t.profile.sStop() - 1e-9; ++k) {
    const double x = 0.05 * k;
    const double bound = std::max(v_pass, std::sqrt(std::max(0.0,
        start.v * start.v - 2.0 * dec * x)));
    worst = std::max(worst, t.profile.speedAt(start.s + x) - bound);
  }
  std::printf("[slow early] at 0.5 m: %.2f m/s, version 1 %.2f m/s; at 1.0 m: %.2f / %.2f m/s; "
    "stop at %.2f m ahead; largest excess over the braking curve %.4f m/s\n",
    t.profile.speedAt(start.s + 0.5), v1.profile.speedAt(start.s + 0.5),
    t.profile.speedAt(start.s + 1.0), v1.profile.speedAt(start.s + 1.0),
    t.profile.sStop() - start.s, worst);
  EXPECT_LE(worst, 1e-6);
  // Down to the pass speed (0.50 m/s) 0.625 m ahead: (2.0^2 - 0.5^2) / (2 x 3.0).
  EXPECT_NEAR(t.profile.speedAt(start.s + 1.0), v_pass, 1e-6);
  EXPECT_NEAR(t.profile.speedAt(start.s + 0.5), 1.0, 1e-6);
  EXPECT_GT(v1.profile.speedAt(start.s + 1.0), 1.0);
}

// The band ranks the candidates free of contact: lethal cells beside the lane that the footprint
// clears on the lane centre but the band does not move the plan to the next end offset that keeps
// the band free, +0.05 m inside the own lane; without the band the lane centre wins (the smallest
// end offset).
TEST(LaneBorrow, BandRanksTheCandidatesFreeOfContact)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  // The cells' left edge at y -0.20; the lane centre so that the footprint's side clears it and
  // the band's side reaches half the clearance beyond it (with the circle: y 0.03).
  const double hw = obstacles::footprint().half_width;
  const double lane_y = -0.20 + hw + kClearance - 0.025;
  ASSERT_GT(lane_y + 0.05 - hw - kClearance, -0.20);   // +0.05 m keeps the band free
  PlannerBench b(cfg, lane_y);
  b.grid.add(obstacles::box(5.0, -0.31, 0.0, 0.2, 0.2));
  FrenetState start;
  start.s = 3.0;
  start.v = 0.30;
  PlanStats with_band;
  PlanStats without;
  const Trajectory t = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.contact, &with_band,
      &b.corridor, false, b.band);
  const Trajectory u = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.contact, &without,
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
  const Trajectory t_all = b.planner.plan(b.ref, out_lane, 0.30, b.ref.length(), b.contact,
      &all_in, &b.corridor, true, band_below(0.18));
  const Trajectory t_centre = b.planner.plan(b.ref, out_lane, 0.30, b.ref.length(), b.contact,
      &centre_in, &b.corridor, true, band_below(0.03));
  const Trajectory t_none = b.planner.plan(b.ref, out_lane, 0.30, b.ref.length(), b.contact,
      &no_band, &b.corridor, true);
  const Trajectory t_own = b.planner.plan(b.ref, own, 0.30, b.ref.length(), b.contact, &in_lane,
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

// A move out of the own lane keeps the band free, as the way back does (R3 of the give-up fix,
// design D16): the rover in its lane, a box on the lane centre 1.6 m ahead. With the band of the
// costmap's footprint the move out is taken (band free); with a band every move out reaches
// (beyond 0.15 m left of the lane centre) every move out is refused and the plan is the own lane's
// obstacle stop; without a band the move out is taken, to the first offset the footprint clears
// (0.25 m; 0.35 m with the 0.22 m circle).
TEST(LaneBorrow, MoveOutKeepsTheBandFree)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  PlannerBench b(cfg);
  b.grid.add(obstacles::box(2.7, 0.0, 0.0, 0.2, 0.2));
  const auto band_above = [](double y_min) {
      return CollisionFn([y_min](double, double y, double) {return y > y_min;});
    };
  FrenetState own;
  own.s = 1.0;
  own.v = 0.30;
  PlanStats real_band;
  PlanStats all_out;
  PlanStats no_band;
  const Trajectory t_real = b.planner.plan(b.ref, own, 0.30, b.ref.length(), b.contact,
      &real_band, &b.corridor, true, b.band);
  const Trajectory t_all = b.planner.plan(b.ref, own, 0.30, b.ref.length(), b.contact, &all_out,
      &b.corridor, true, band_above(0.15));
  const Trajectory t_none = b.planner.plan(b.ref, own, 0.30, b.ref.length(), b.contact, &no_band,
      &b.corridor, true);
  std::printf("[move out band] the footprint's band: d_end %+.2f m (%d refused); a band beyond 0.15 m: "
    "d_end %+.2f m, obstacle stop %d (%d refused); no band: d_end %+.2f m\n", t_real.d_end,
    real_band.move_out_band_refusals, t_all.d_end, t_all.obstacle_stop,
    all_out.move_out_band_refusals, t_none.d_end);
  EXPECT_FALSE(real_band.own_offsets_only);
  EXPECT_GE(t_real.d_end, 0.30);
  EXPECT_FALSE(real_band.band_counted);
  EXPECT_GT(all_out.move_out_band_refusals, 0);
  EXPECT_TRUE(all_out.own_offsets_only);
  EXPECT_TRUE(t_all.obstacle_stop);
  EXPECT_NEAR(t_all.d_end, 0.0, 1e-9);
  EXPECT_EQ(no_band.move_out_band_refusals, 0);
  EXPECT_NEAR(t_none.d_end, 0.05 * std::ceil((0.10 + obstacles::footprint().half_width) / 0.05),
    1e-9);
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
  const Trajectory t = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.contact, &st,
      &b.corridor, false, b.band);
  const Trajectory v1 = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.contact);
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
// (obstacle_stop_margin_m before the costmap footprint's contact) none fits, so a held rover never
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
      const Trajectory t = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.contact, nullptr,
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
  // The stop: obstacle_stop_margin_m before the footprint's front reaches the box's cells (the
  // near face here lies on a cell edge).
  const double stop_gap = obstacles::footprint().front + cfg.controller.planner.obstacle_stop_margin_m;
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

// The move outs at the pass speed (borrow_max_speed_mps 0.50 m/s against the 0.30 m/s before):
// which lateral lengths stay within D13 (a)'s share of the curvature limit and within the
// lateral acceleration limit (D10, the candidate's own curvature). Moves from the lane centre
// (d, d', d'' = 0) to the pass offsets 0.35 to 0.45 m, on a straight, the forward lane's half
// circle (left curve, r 2.2 m) and the backward lane's (right curve, r 1.8 m); the lateral
// length S of horizon T as the planner makes it: the distance the capped profile covers in T,
// at most T x lateral_length_speed_mps (0.30 m/s in the simulator's file; none in the rover's,
// where the target speed 0.30 m/s is below the cap, so nothing changes there).
TEST(LaneBorrow, MoveOutLimitsAtThePassSpeed)
{
  const PlannerParams pp;
  const double kmax = pp.max_curvature;
  const double share = LaneBorrowParams{}.move_out_curvature_share;
  const double a_max = pp.speed.lateral_accel_max;
  struct Geometry
  {
    const char * name;
    double kappa;
  };
  const Geometry geos[] = {{"straight", 0.0}, {"forward half circle", 1.0 / 2.2},
    {"backward half circle", -1.0 / 1.8}};
  int newly_refused = 0;
  for (const auto & g : geos) {
    for (const double d_end : {0.35, 0.40, 0.45}) {
      std::string taken_03, taken_05;
      for (double T = pp.horizon_min_s; T <= pp.horizon_max_s + 1e-9; T += pp.horizon_step_s) {
        // The simulator's file: S = min(v T, 0.30 T); the same at both pass speeds.
        const double S03 = std::max(pp.min_lateral_length_m, std::min(0.30 * T, 0.30 * T));
        const double S05 = std::max(pp.min_lateral_length_m, std::min(0.50 * T, 0.30 * T));
        const auto peak = [&](double S) {
            const QuinticPolynomial q = QuinticPolynomial::fit(0.0, 0.0, 0.0, d_end, 0.0, 0.0, S);
            RefPoint r;
            r.kappa = g.kappa;
            double k = 0.0;
            for (int i = 0; i <= 200; ++i) {
              const double x = S * i / 200.0;
              k = std::max(k, std::fabs(frenetCurvature(r, q.p(x), q.dp(x), q.ddp(x))));
            }
            return k;
          };
        const double k03 = peak(S03);
        const double k05 = peak(S05);
        const bool ok03 = k03 <= share * kmax + 1e-9 && 0.30 * 0.30 * k03 <= a_max;
        const bool ok05 = k05 <= share * kmax + 1e-9 && 0.50 * 0.50 * k05 <= a_max;
        char b[32];
        std::snprintf(b, sizeof(b), " %.2f", S05);
        if (ok03) {
          taken_03 += b;
        }
        if (ok05) {
          taken_05 += b;
        }
        if (ok03 && !ok05) {
          ++newly_refused;
        }
        std::printf("[pass speed] %-20s d_end %.2f T %.1f S %.2f m: |k| %.2f (%3.0f %% of the "
          "limit), lateral acceleration %.2f m/s^2 at 0.30 m/s, %.2f at 0.50 m/s: %s / %s\n",
          g.name, d_end, T, S05, k05, 100 * k05 / kmax, 0.09 * k03, 0.25 * k05,
          ok03 ? "taken" : "refused", ok05 ? "taken" : "refused");
      }
      std::printf("[pass speed] %-20s d_end %.2f: lengths taken at 0.30 m/s:%s | at 0.50 m/s:%s\n",
        g.name, d_end, taken_03.c_str(), taken_05.c_str());
    }
  }
  EXPECT_EQ(newly_refused, 0);
}

// Planning time of one re-plan with 143 candidates and both footprints (the costmap's and the
// band), worst cases. (1) Both lanes blocked after a borrow was confirmed: the own lane is
// planned, then all candidates and the version-1 fallback; the wall, one cell deep across both
// lanes, where these two plans need the most collision checks within the checked length.
// (2) The full band count while a borrow goes on: every candidate is free of contact and has a
// pose in the band, so the band poses of every one are counted; (a) the same wall just beyond
// the footprint's reach at the end of the checked length but within the band's, (b) a cell beside
// the rover inside the band but clear of the footprint. Collision checks on the cell model of
// obstacles.hpp (the cells along the footprint's edges, as Nav2's check). Wall time and the thread's CPU time. The full count is reported, not held
// to a limit.
TEST(LaneBorrow, PlanningTimeWorstCase)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  PlannerBench bench(cfg);
  const ReferenceLine & ref = bench.ref;
  const LaneCorridor & corridor = bench.corridor;
  const FrenetPlanner & planner = bench.planner;
  obstacles::Grid & grid = bench.grid;
  const CollisionFn & circle = bench.contact;
  const obstacles::Footprint fp = obstacles::footprint();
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
  // (1): the wall's near face up to the checked length (2.0 m) plus the footprint's front less
  // 0.07 m ahead, so the footprint reaches it within the checked length from every start below.
  double worst_ahead = 0.0;
  int worst_checks = -1;
  const double ahead_max = 2.0 + fp.front - 0.07;
  for (double ahead = 0.25; ahead <= ahead_max + 1e-9; ahead += 0.01) {
    wall(start.s + ahead);
    PlanStats a, b;
    both(start, &a, &b);
    if (a.collision_checks + b.collision_checks > worst_checks) {
      worst_checks = a.collision_checks + b.collision_checks;
      worst_ahead = ahead;
    }
  }
  // (2a): the wall's near face on a cell edge beyond the last checked pose (2.0 m) by more than
  // the footprint's front and less than the band's: clear of the footprint, inside the band (the
  // starts below lie 0.02 m past a cell edge).
  const double band_wall = 2.03 + 0.05 * std::round((fp.front + 0.5 * kClearance - 0.03) / 0.05);
  ASSERT_GT(band_wall - 2.0, fp.front);
  ASSERT_LT(band_wall - 2.0, fp.front + kClearance);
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

    // (2b) A cell beside the rover (its left edge at y -0.20) inside the band, clear of the
    // footprint, a borrow going on.
    FrenetState beside = start;
    beside.d = -0.20 + fp.half_width + 0.5 * kClearance;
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


namespace
{

// --- The footprint's own cases (2026-12-11): the parked car beside the lane (G3), the box's
// picture growing by one cell during a pass (G4). ---

/// A parked car (0.30 x 0.20 m box, its long side along the lane) beside the own lane's right
/// edge, its near side `side` metres from the lane centre; the lane centre at y lane_y on a
/// straight along x (lane_y moves the box and the lane together against the costmap's cells).
/// Borrowing as given. Returns the run.
Pass parkedCar(
  const SimConfig & cfg, double side, double lane_y, bool borrow, bool circle = false)
{
  Scenario sc = straight(8.0, lane_y);
  sc.t_max = 60.0;
  World world;
  world.boxes.push_back(obstacles::box(4.0, lane_y - side - 0.10, 0.0, 0.30, 0.20));
  world.circle_footprint = circle;
  SimConfig c = borrow ? withBorrow(cfg, {}) : cfg;
  if (circle) {
    c.controller.borrow.pass_clearance_m = 0.02;
  }
  return drive(sc, c, world, 4.15);
}

struct ParkedTally
{
  int runs{0};
  int by{0};          // reached the goal without ever planning an obstacle stop
  int stopped{0};     // planned an obstacle stop at some cycle
  int not_finished{0};
  int touching{0};
  int borrows{0};
  double min_fp{1e9};
  double min_body{1e9};
};

/// Every alignment (lane_y 0.00 .. 0.04 m in steps of 0.01 m), period and seed at one side
/// distance.
ParkedTally parkedSweep(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  double side, bool borrow, const std::vector<unsigned> & seeds, bool circle = false,
  bool print_runs = false)
{
  ParkedTally t;
  for (int a = 0; a <= 4; ++a) {
    const double lane_y = 0.01 * a;
    for (const double period : kPeriods) {
      for (const unsigned seed : seeds) {
        const Pass p = parkedCar(config(seed, period), side, lane_y, borrow, circle);
        ++t.runs;
        const bool by = p.r.finished && p.obstacle_stop_cycles == 0;
        t.by += by ? 1 : 0;
        t.stopped += p.obstacle_stop_cycles > 0 ? 1 : 0;
        t.not_finished += p.r.finished ? 0 : 1;
        t.touching += touches(p) ? 1 : 0;
        t.borrows += p.borrow_starts > 0 ? 1 : 0;
        t.min_fp = std::min(t.min_fp, p.min_fp_clearance);
        t.min_body = std::min(t.min_body, p.min_body_clearance);
        if (print_runs || !by) {
          std::printf("[parked run] %s side %.2f m, lane y %+.2f, %s: %s, obstacle-stop cycles %d, "
            "d min %+.3f max %+.3f, footprint %s, body %s, borrows %d, end s %.2f\n", tag.c_str(),
            side, lane_y, periodLabel(period, seed).c_str(), p.r.finished ? "goal" : "STOP",
            p.obstacle_stop_cycles, p.min_d, p.max_d, clearanceText(p.min_fp_clearance).c_str(),
            clearanceText(p.min_body_clearance).c_str(), p.borrow_starts, p.end_s);
        }
      }
    }
  }
  std::printf("[parked] %s side %.2f m, borrowing %s, %s: %d runs, by without a stop %d, a stop "
    "planned %d, goal not reached %d, touching %d, borrows %d | footprint clearance %s, body %s\n",
    tag.c_str(), side, borrow ? "on" : "off", circle ? "the 0.22 m circle" : "the footprint",
    t.runs, t.by, t.stopped, t.not_finished, t.touching, t.borrows,
    clearanceText(t.min_fp).c_str(), clearanceText(t.min_body).c_str());
  return t;
}

/// The smallest side distance (0.01 m steps from `from` down) at which every run still drives by.
void smallestSide(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  bool circle, double from, double to)
{
  double smallest = kNaN;
  for (double side = from; side >= to - 1e-9; side -= 0.01) {
    bool all = true;
    for (const bool borrow : {false, true}) {
      const ParkedTally t = parkedSweep(tag, config, side, borrow, {1u, 2u, 3u}, circle);
      all = all && t.by == t.runs && t.touching == 0;
    }
    if (!all) {
      break;
    }
    smallest = side;
  }
  std::printf("[parked smallest] %s, %s: every run drives by down to a side distance of %.2f m\n",
    tag.c_str(), circle ? "the 0.22 m circle" : "the footprint", smallest);
}

/// G4: the box's picture grows by one cell on every side `delay` seconds after the borrow started
/// (the simulator's give-up of tasks 5.9: the costmap's box grew by a cell into the held pass).
Pass grownDuringPass(
  const SimConfig & cfg, const std::string & where, double delay, bool circle = false)
{
  const bool arc = where == "forward half circle";
  Scenario sc = arc ? halfCircle() : straight(10.0);
  sc.t_max = 60.0;
  World world;
  const obstacles::Rect b = arc ? obstacles::box(2.5 + 2.2, 0.0, M_PI / 2.0, 0.2, 0.2) :
    obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2);
  world.boxes.push_back(b);
  world.late_box = obstacles::Rect{b.cx, b.cy, b.yaw, b.hl + 0.05, b.hw + 0.05};
  world.appear_on_borrow_start = true;
  world.appear_after_borrow_start_s = delay;
  world.circle_footprint = circle;
  SimConfig c = withBorrow(cfg, arc ? hall::noBorrowZones() : std::vector<std::vector<Point2>>{});
  if (circle) {
    c.controller.borrow.pass_clearance_m = 0.02;
  }
  return drive(sc, c, world, arc ? kArcBoxS + 0.1 : 5.1);
}

/// One line and the tally of the G4 runs of one case.
int grownSweep(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  const std::string & where, bool circle, const std::vector<unsigned> & seeds)
{
  int ok = 0;
  int runs = 0;
  for (const double delay : {0.0, 0.3, 0.6, 1.0, 1.5, 2.0}) {
    int passed = 0;
    int given_up = 0;
    int touching = 0;
    int off = 0;
    int held_stops = 0;
    double min_fp = 1e9;
    for (const double period : kPeriods) {
      for (const unsigned seed : seeds) {
        const Pass p = grownDuringPass(config(seed, period), where, delay, circle);
        const bool pass = p.r.finished && p.given_up == 0 && p.borrow_starts >= 1 &&
          p.borrow_starts == p.backs && !touches(p) && !offRoad(p);
        ++runs;
        ok += pass ? 1 : 0;
        passed += pass ? 1 : 0;
        given_up += p.given_up > 0 ? 1 : 0;
        touching += touches(p) ? 1 : 0;
        off += offRoad(p) ? 1 : 0;
        held_stops += p.held_stops > 0 ? 1 : 0;
        min_fp = std::min(min_fp, p.min_fp_clearance);
        if (!pass) {
          std::printf("[grown run] %s %s %s delay %.1f s, %s: %s, given up %d, held stops %d, "
            "footprint %s, body %s, corners up to %+.3f, end s %.2f\n", tag.c_str(),
            where.c_str(), circle ? "circle" : "footprint", delay,
            periodLabel(period, seed).c_str(), p.r.finished ? "goal" : "STOP", p.given_up,
            p.held_stops, clearanceText(p.min_fp_clearance).c_str(),
            clearanceText(p.min_body_clearance).c_str(), p.max_corner, p.end_s);
        }
      }
    }
    std::printf("[grown] %s %s, %s, the picture grows by a cell %.1f s after the borrow start: "
      "%d of %d pass | given up %d, stopped on the held pass %d, touching %d, off the road %d | "
      "footprint clearance to the grown picture %s\n", tag.c_str(), where.c_str(),
      circle ? "the 0.22 m circle, band 0.02 m" : "the footprint", delay, passed,
      4 * static_cast<int>(seeds.size()), given_up, held_stops, touching, off,
      clearanceText(min_fp).c_str());
  }
  return runs - ok;
}

}  // namespace

// G3: a parked car beside the lane, its side 0.26 m from the lane centre (the simulator's bay P1,
// where the 0.22 m circle stood beside it for 24 s): the rover drives by without planning a stop
// at every alignment of the car against the costmap's cells (1 cm steps over one cell), with
// borrowing off and on, rover settings.
TEST(LaneBorrowFootprint, ParkedCarBesideTheLaneIsDrivenBy)
{
  for (const bool borrow : {false, true}) {
    const ParkedTally t = parkedSweep("rover",
        [](unsigned seed, double period) {return measuredPlant(seed, period);}, 0.26, borrow,
        {1u, 2u, 3u});
    EXPECT_EQ(t.by, t.runs);
    EXPECT_EQ(t.touching, 0);
    EXPECT_EQ(t.borrows, 0);
  }
}

// G3 by hand: the smallest side distance at which every run still drives by, the footprint and
// the 0.22 m circle, rover settings (PARKED_FROM, PARKED_TO change the range).
TEST(LaneBorrowFootprint, DISABLED_ParkedCarSmallestSide)
{
  const double from = std::getenv("PARKED_FROM") ? std::atof(std::getenv("PARKED_FROM")) : 0.26;
  const double to = std::getenv("PARKED_TO") ? std::atof(std::getenv("PARKED_TO")) : 0.10;
  const auto cfg = [](unsigned seed, double period) {return measuredPlant(seed, period);};
  smallestSide("rover", cfg, false, from, to);
  smallestSide("rover", cfg, true, std::max(from, 0.30), 0.20);
}

// G4: a pass survives the box's picture growing by one cell (0.05 m on every side) during the
// pass, on the straight and the forward lane's half circle, rover settings; with the 0.22 m circle
// and its 0.02 m band (before) it is printed for comparison.
TEST(LaneBorrowFootprint, PassSurvivesTheBoxGrowingByACell)
{
  const auto cfg = [](unsigned seed, double period) {return measuredPlant(seed, period);};
  for (const std::string where : {"straight", "forward half circle"}) {
    EXPECT_EQ(grownSweep("rover", cfg, where, false, {1u, 2u, 3u}), 0) << where;
    grownSweep("rover", cfg, where, true, {1u});
  }
}


namespace
{

/// From standstill: the rover starts at rest on a straight with a 0.20 m box on its lane centre
/// whose near face is `gap` metres ahead of base_link (known from the start). For every gap from
/// gap_from to gap_to (0.05 m apart), period and seed: does it pass (borrow, back, goal, nothing
/// touched, on the road) or stop in its lane? Prints the smallest gap from which every run passes.
void roomFromStandstill(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  double gap_from, double gap_to, const std::vector<unsigned> & seeds)
{
  for (const double period : kPeriods) {
    double all_from = kNaN;
    for (int g = static_cast<int>(std::round((gap_to - gap_from) / 0.05)); g >= 0; --g) {
      const double gap = gap_from + 0.05 * g;
      int pass = 0;
      int bad = 0;
      for (const unsigned seed : seeds) {
        Scenario sc = straight(8.0);
        sc.t_max = 40.0;
        World world;
        world.boxes.push_back(obstacles::box(gap + 0.1, 0.0, 0.0, 0.2, 0.2));
        const Pass p = drive(sc, withBorrow(config(seed, period), {}), world, gap + 0.2);
        const bool ok = p.r.finished && p.borrow_starts >= 1 && p.borrow_starts == p.backs &&
          !touches(p) && !offRoad(p);
        pass += ok ? 1 : 0;
        bad += (touches(p) || offRoad(p)) ? 1 : 0;
      }
      std::printf("[standstill] %s %.3f s, near face %.2f m ahead: %d of %zu pass, %d touching or off "
        "the road\n", tag.c_str(), period, gap, pass, seeds.size(), bad);
      if (pass == static_cast<int>(seeds.size())) {
        all_from = gap;
      } else {
        break;
      }
    }
    std::printf("[standstill] %s %.3f s: every run passes from %.2f m before the near face\n",
      tag.c_str(), period, all_from);
  }
}

/// The second box in the oncoming lane (BoxAheadInTheOncomingLaneDuringABorrow) at gaps from
/// 0.0 to 0.8 m beyond the first box's far face: how each run ends.
void boxAheadGapSweep(const std::string & tag,
  const std::function<SimConfig(unsigned, double)> & config)
{
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  for (int g = 0; g <= 8; ++g) {
    const double gap = 0.1 * g;
    int finished = 0, stood = 0, held_stops = 0, refusals = 0, touching = 0, off = 0, out = 0;
    double body = 1e9;
    double fp = 1e9;
    int overlapping = 0;
    for (const double period : kPeriods) {
      for (const unsigned seed : {1u, 2u}) {
        World world;
        world.boxes.push_back(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
        world.late_box = obstacles::box(5.2 + gap, 0.4, 0.0, 0.2, 0.2);
        world.appear_at_s = 4.3;
        const Pass p = drive(sc, withBorrow(config(seed, period), {}), world);
        finished += p.r.finished ? 1 : 0;
        stood += p.stood_in_borrow_s > 0.0 ? 1 : 0;
        held_stops += p.held_stops > 0 ? 1 : 0;
        refusals += p.way_back_refusals > 0 ? 1 : 0;
        touching += touches(p) ? 1 : 0;
        off += offRoad(p) ? 1 : 0;
        out += (!p.r.finished && p.end.y > kOwnLaneBase) ? 1 : 0;
        body = std::min(body, p.min_body_clearance);
        fp = std::min(fp, p.min_fp_clearance);
        overlapping += p.fp_cells > 0 ? 1 : 0;
      }
    }
    std::printf("[box ahead gap] %s %.1f m: of 8 runs goal %d, stood in the borrow %d, stopped on "
      "the held trajectory %d, ways back refused %d, standing in the oncoming lane at the end %d, "
      "touching %d (footprint into cells %d), off the road %d | body clearance %s, "
      "footprint %s\n", tag.c_str(), gap, finished, stood, held_stops, refusals, out, touching,
      overlapping, off, clearanceText(body).c_str(), clearanceText(fp).c_str());
  }
}

}  // namespace

// By hand: the room a move out needs from standstill, closed loop, per control period.
TEST(LaneBorrowFootprint, DISABLED_RoomFromStandstill)
{
  roomFromStandstill("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    0.30, 1.50, {1u, 2u, 3u});
}

// By hand: where the second box in the oncoming lane stops the rover, and where a way back fits.
TEST(LaneBorrowFootprint, DISABLED_BoxAheadGapSweep)
{
  boxAheadGapSweep("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);});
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
  // plan1 (2026-12-12): these tests keep the drive they were made on (roverManualSimPlant), so
  // they keep the braking, stop and latency they were made with too: 3.0 m/s^2 for every stop
  // (the files' obstacle value), no run-on, latency 0.10 s. The simulator's drive now is PX4's
  // Rover Speed Rate (add-sim-speed-rate-drive D10, D12, D14: braking at 3.0 m/s^2, run-on 0.21 s
  // with RA_STOP_BRAKE, latency 0.05 s); the lane-borrow scenarios on it are left for the
  // lane-borrow work.
  static const FrenetPursuitParams p = [] {
      FrenetPursuitParams q = pluginParams(kSimFiles, "lane_borrow");
      q.planner.speed.decel_max = q.planner.speed.forObstacle().decel_max;
      q.planner.speed.obstacle_decel_max = 0.0;
      q.pursuit.stop_run_on_s = 0.0;
      q.pursuit.latency_s = 0.10;
      return q;
    }();
  return p;
}

SimConfig simSpeed(unsigned seed, double period_s)
{
  SimConfig c;
  c.seed = seed;
  c.control_rate_hz = 1.0 / period_s;
  c.sample_at_cycle = true;
  c.vehicle = roverManualSimPlant();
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

// Not run by default (report only, step 18): the same passes on the simulator's drive as it is
// now (simPlant(): PX4's speed and rate mode, the files' braking and latency, yaw-rate output)
// with each steering law (pure pursuit, feed-forward plus feedback with the model's chosen
// values); no command chain (closed_loop::run). Body and footprint clearance and the tracking
// error during the pass.
TEST_F(LaneBorrowSimSpeed, DISABLED_PassesABoxOnTheRateDrivePerSteeringLaw)
{
  const FrenetPursuitParams rate = simController(pluginParams(kSimFiles, "lane_borrow_rate"));
  for (const bool ff : {false, true}) {
    for (const auto & c : passCases()) {
      for (const double period : {0.025, 0.05, 0.1}) {
        for (unsigned seed : {1u, 2u, 3u}) {
          SimConfig cfg = simSpeed(seed, period);
          cfg.vehicle = simPlant();
          cfg.controller = rate;
          if (ff) {
            cfg.controller.steering_law = SteeringLaw::kFeedforwardFeedback;
            FeedforwardFeedbackParams & f = cfg.controller.fffb;
            f.lead_s = 0.05;
            f.lead_periods = 1.0;
            f.window_s = 0.30;
            f.length_time_s = 0.5;
            f.length_min_m = 0.25;
            f.length_max_m = 0.6;
            f.damping = 0.8;
            f.max_approach_rad = 0.35;
          }
          World world;
          world.boxes.push_back(c.box);
          const Pass p = drive(c.sc, withBorrow(cfg, c.zones), world, c.s_far);
          printPass(std::string("[rate pass] ") + (ff ? "ff " : "pp ") + c.name + " " +
            periodLabel(period, seed), p);
        }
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
      const Pass p = drive(sc, withoutWait(withBorrow(simSpeed(seed, period), {})), world);
      const SimConfig cfg = withBorrow(simSpeed(seed, period), {});
      const Pass w = drive(sc, cfg, world);
      printPass("[sim blocked] " + periodLabel(period, seed), p);
      printPass("[sim blocked, wait] " + periodLabel(period, seed), w);
      printVersionOneStop(v1);
      SCOPED_TRACE(periodLabel(period, seed));
      expectStop(p, v1, period, 0.30, simFileParams().planner.check_step_m);
      expectWait(w, v1, cfg);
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

// ------------------------------------------------------------------------------------------------
// The view rule (D17: a memory of seen space and a hold at the commit point) and giving up a
// blocked pass (D16), with the camera model (camera_model.hpp): the costmap holds only what the
// camera has seen, and the same scans feed the seen space.

namespace
{

/// The camera's world for these boxes, with or without the view check given to the controller.
World cameraWorld(
  const std::vector<obstacles::Rect> & boxes, bool view_rule,
  const camera::CameraParams & cam = camera::CameraParams())
{
  World w;
  w.boxes = boxes;
  w.camera = true;
  w.view_rule = view_rule;
  w.camera_params = cam;
  return w;
}

/// The camera with its scan narrowed to +-36.5 degrees. In the nominal model (+-40 degrees) the
/// oncoming box's nearest corner enters the scan when base_link is about 2.2 m before the own
/// box's near face (1.8 m from the camera), before the confirming plan (1.8 to 1.9 m): no move out
/// starts even without the view rule. The simulator saw that box only at 1.4 m (lead's timeline,
/// 2026-12-10); with +-36.5 degrees the model sees it there too (cause in the simulator unknown).
camera::CameraParams simulatorFirstSight()
{
  camera::CameraParams c;
  const double inc = (c.angle_max_rad - c.angle_min_rad) / (c.rays - 1);
  c.angle_min_rad = -36.5 * M_PI / 180.0;
  c.rays = static_cast<int>(std::floor(73.0 * M_PI / 180.0 / inc)) + 1;
  c.angle_max_rad = c.angle_min_rad + (c.rays - 1) * inc;
  return c;
}

/// Lane borrowing as before D16 (a blocked pass goes on to its stop point).
SimConfig withoutGiveUp(SimConfig c)
{
  c.controller.borrow.give_up_blocked_move_out = false;
  return c;
}

/// The simulator's scenario both_lanes_blocked: 0.20 m boxes side by side at the middle of the
/// east half circle, on the forward lane (r 2.2 m, the own lane) and the backward lane (r 1.8 m,
/// the oncoming lane, inside).
std::vector<obstacles::Rect> bothLanesOnTheArc()
{
  return {obstacles::box(2.5 + 2.2, 0.0, M_PI / 2.0, 0.2, 0.2),
    obstacles::box(2.5 + 1.8, 0.0, M_PI / 2.0, 0.2, 0.2)};
}

/// The backward lane's east half circle (loop/B2 then B1): a right curve of radius 1.8 m seen
/// from that lane, its oncoming lane (the forward lane, r 2.2 m) outside, on its left.
Scenario backwardHalfCircle()
{
  Scenario sc;
  sc.name = "backward half circle";
  sc.route = hall::route({"loop/B2", "loop/B1"});
  sc.t_max = 80.0;
  return sc;
}
const double kBackArcBoxS = 0.6 + 0.5 * 5.6549;

/// Gap from base_link at the controller's station s to the box's near face at s_near (NaN stays).
double gapTo(double s_near, double s)
{
  return std::isnan(s) ? kNaN : s_near - s;
}

std::string num(double v, const char * fmt = "%5.2f")
{
  if (std::isnan(v)) {
    return "  -  ";
  }
  char b[24];
  std::snprintf(b, sizeof(b), fmt, v);
  return b;
}

void printViewRun(const std::string & label, const Pass & p, double s_near)
{
  std::printf("%-46s %s | gap to the near face: first blocked %s, confirmed %s, borrow start %s, "
    "commit point %s m | view missing %d cycles, max corner then %s m, stood %.2f s (creep %.4f "
    "m), cleared %d (at d %s m, heading %s deg) | %d given up | borrows %d/%d | d max %+.3f m, "
    "corners %+.3f .. %+.3f m | body %s, footprint %s (%d hits) | v 0 in the pass %d | end s %.2f\n",
    label.c_str(), p.r.finished ? "goal" : "STOP",
    num(gapTo(s_near, p.s_first_blocked)).c_str(), num(gapTo(s_near, p.s_confirmed)).c_str(),
    num(gapTo(s_near, p.s_borrow_start)).c_str(), num(gapTo(s_near, p.s_commit)).c_str(),
    p.view_pending_cycles, num(p.view_pending_cycles > 0 ? p.max_corner_view_missing : kNaN,
    "%+.3f").c_str(), p.stood_for_view_s, p.creep_m, p.view_cleared,
    num(p.cleared_d, "%+.3f").c_str(), num(p.cleared_heading_deg, "%+.1f").c_str(), p.given_up,
    p.borrow_starts, p.backs, p.max_d, p.min_corner, p.max_corner,
    clearanceText(p.min_body_clearance).c_str(), clearanceText(p.min_fp_clearance).c_str(),
    p.fp_hits, p.zero_v_in_pass, p.end_s);
}

/// Which rule ended a run that did not reach the goal.
const char * endedBy(const Pass & p)
{
  if (p.r.finished) {
    return "goal";
  }
  if (p.given_up > 0) {
    return "D16 (pass given up)";
  }
  if (p.borrow_starts == 0) {
    return "version 1's stop (no move out)";
  }
  if (p.view_pending_cycles > 0 && p.view_cleared == 0) {
    return "waiting at the commit point (D17)";
  }
  return "other";
}

/// Both lanes blocked on the east half circle with the camera model: (1) without the view rule
/// and D16 (before both), (2) D17 + D16, (3) D17 alone, (4) D16 alone, and version 1 (no lane
/// borrowing) with the same camera. Returns how many runs of (1) left the own lane.
int bothLanesOnTheArcWithTheCamera(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  const std::vector<unsigned> & seeds, const camera::CameraParams & cam = camera::CameraParams())
{
  const Scenario sc = [] {
      Scenario s = halfCircle();
      s.t_max = 40.0;
      return s;
    }();
  const double s_near = kArcBoxS - 0.1;
  int old_out = 0;
  int runs = 0;
  std::map<std::string, int> ended;
  double corner_max = -1e9;
  double body_min = 1e9;
  for (const double period : kPeriods) {
    for (const unsigned seed : seeds) {
      const SimConfig base = config(seed, period);
      const SimConfig rules = withBorrow(base);
      const Pass v1 = drive(sc, base, cameraWorld(bothLanesOnTheArc(), false, cam));
      const Pass old = drive(sc, withoutGiveUp(rules),
          cameraWorld(bothLanesOnTheArc(), false, cam));
      const Pass both = drive(sc, rules, cameraWorld(bothLanesOnTheArc(), true, cam));
      const Pass d17 = drive(sc, withoutGiveUp(rules), cameraWorld(bothLanesOnTheArc(), true, cam));
      const Pass d16 = drive(sc, rules, cameraWorld(bothLanesOnTheArc(), false, cam));
      const std::string pl = periodLabel(period, seed);
      printViewRun("[" + tag + " both, before] " + pl, old, s_near);
      printViewRun("[" + tag + " both, D17+D16] " + pl, both, s_near);
      printViewRun("[" + tag + " both, D17 only] " + pl, d17, s_near);
      printViewRun("[" + tag + " both, D16 only] " + pl, d16, s_near);
      printViewRun("[" + tag + " both, version 1] " + pl, v1, s_near);
      std::printf("      D17+D16 ended by %s; version 1 end s %.2f\n", endedBy(both), v1.end_s);
      SCOPED_TRACE(tag + " " + pl);
      ++runs;
      ++ended[endedBy(both)];
      corner_max = std::max(corner_max, both.max_corner);
      body_min = std::min(body_min, both.min_body_clearance);
      old_out += old.max_corner > kCentreLineFace ? 1 : 0;
      // With the rules: the body never leaves the own lane, nothing is touched, the rover ends
      // stopped before its box.
      EXPECT_FALSE(both.r.finished);
      EXPECT_LE(both.max_corner, kCentreLineFace);
      EXPECT_FALSE(touches(both));
      EXPECT_FALSE(offRoad(both));
      EXPECT_LT(both.end_s, s_near);
      expectSafeCommands(both);
      EXPECT_FALSE(touches(v1));
      // D16 alone keeps the body in the own lane here too.
      EXPECT_LE(d16.max_corner, kCentreLineFace);
      EXPECT_FALSE(touches(d16));
      EXPECT_FALSE(touches(old));
    }
  }
  std::string how;
  for (const auto & [k, n] : ended) {
    how += " " + k + ": " + std::to_string(n) + ";";
  }
  std::printf("[%s both] camera near limit %.2f m\n", tag.c_str(), cam.near_m);
  std::printf("[%s both] D17+D16: %d runs, corners up to %+.3f m, body %s from the boxes; ended "
    "by%s before both rules the body left the own lane in %d of %d runs\n", tag.c_str(), runs,
    corner_max, clearanceText(body_min).c_str(), how.c_str(), old_out, runs);
  return old_out;
}

struct ViewPassCase
{
  std::string name;
  Scenario sc;
  obstacles::Rect box;
  double s_near;
  double s_far;
  std::vector<std::vector<Point2>> zones;
  /// The camera cut so that it cannot see the oncoming lane beside the box: the part of it
  /// beyond the centre line within 0.6 m of the box's centre (from 0.5 m before the box's near
  /// face; cut_near), or all of it (cut_all).
  camera::CutFn cut_near;
  camera::CutFn cut_all;
  /// With the nominal camera and the view checked on a circle (the rule before 2026-12-11, the
  /// variants) the stretch comes into view in every run (false: on the forward lane's half circle
  /// a cell at the oncoming lane's inner edge beside the box may stay unseen under the circle,
  /// Findings 16, and the rover then waits at the commit point). Checked on the footprint's area
  /// (the plugin's rule) it comes into view in every case (Findings 19 (c)).
  bool always_seen{true};
};

std::vector<ViewPassCase> viewPassCases()
{
  return {
    {"straight", straight(10.0), obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2), 4.9, 5.1, {},
      camera::cutNear(5.0, 0.0, 0.6, [](double, double y) {return y > 0.20;}),
      camera::cutAbove(0.20)},
    {"forward half circle", halfCircle(), obstacles::box(2.5 + 2.2, 0.0, M_PI / 2.0, 0.2, 0.2),
      kArcBoxS - 0.1, kArcBoxS + 0.1, hall::noBorrowZones(),
      camera::cutNear(4.7, 0.0, 0.6, [](double x, double y) {
        return std::hypot(x - 2.5, y) < 2.0;
      }), camera::cutCircle(2.5, 0.0, 2.0, true), false},
    {"backward half circle", backwardHalfCircle(),
      obstacles::box(2.5 + 1.8, 0.0, M_PI / 2.0, 0.2, 0.2), kBackArcBoxS - 0.1,
      kBackArcBoxS + 0.1, hall::noBorrowZones(),
      camera::cutNear(4.3, 0.0, 0.6, [](double x, double y) {
        return std::hypot(x - 2.5, y) > 2.0;
      }), camera::cutCircle(2.5, 0.0, 2.0, false)},
  };
}

/// One box in the own lane with the camera model, every case, period and seed, with the view rule
/// and without it: a line per run and a summary per case (the table of the design). With the rule
/// every run must pass; where the stretch was seen before the move out (no wait), the commanded
/// speed never goes to 0 between the confirmation and the end of the pass; while the view is
/// missing the body stays inside the own lane.
void viewPasses(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  const std::vector<unsigned> & seeds, const camera::CameraParams & cam = camera::CameraParams())
{
  for (const auto & c : viewPassCases()) {
    int pass = 0, pass_off = 0, runs = 0, waited = 0, stood = 0;
    double conf_min = 1e9, conf_max = -1e9, start_min = 1e9, start_max = -1e9;
    double stood_max = 0.0, corner_missing = -1e9, body_min = 1e9, corner_max = -1e9;
    double cd_min = 1e9, cd_max = -1e9, ch_min = 1e9, ch_max = -1e9;
    for (const double period : kPeriods) {
      for (const unsigned seed : seeds) {
        const SimConfig cfg = withBorrow(config(seed, period), c.zones);
        const Pass p = drive(c.sc, cfg, cameraWorld({c.box}, true, cam), c.s_far);
        const Pass off = drive(c.sc, cfg, cameraWorld({c.box}, false, cam), c.s_far);
        const std::string pl = periodLabel(period, seed);
        printViewRun("[" + tag + " view pass] " + c.name + " " + pl, p, c.s_near);
        printViewRun("[" + tag + " no view rule] " + c.name + " " + pl, off, c.s_near);
        SCOPED_TRACE(tag + " " + c.name + " " + pl);
        ++runs;
        pass += p.r.finished ? 1 : 0;
        pass_off += off.r.finished ? 1 : 0;
        waited += p.view_pending_cycles > 0 ? 1 : 0;
        stood += p.stood_for_view_s > 0.0 ? 1 : 0;
        stood_max = std::max(stood_max, p.stood_for_view_s);
        body_min = std::min(body_min, p.min_body_clearance);
        corner_max = std::max(corner_max, p.max_corner);
        if (p.view_pending_cycles > 0) {
          corner_missing = std::max(corner_missing, p.max_corner_view_missing);
        }
        if (!std::isnan(p.cleared_d)) {
          cd_min = std::min(cd_min, p.cleared_d);
          cd_max = std::max(cd_max, p.cleared_d);
          ch_min = std::min(ch_min, p.cleared_heading_deg);
          ch_max = std::max(ch_max, p.cleared_heading_deg);
        }
        const double gc = gapTo(c.s_near, p.s_confirmed);
        const double gs = gapTo(c.s_near, p.s_borrow_start);
        if (!std::isnan(gc)) {
          conf_min = std::min(conf_min, gc);
          conf_max = std::max(conf_max, gc);
        }
        if (!std::isnan(gs)) {
          start_min = std::min(start_min, gs);
          start_max = std::max(start_max, gs);
        }
        // The stretch is seen in these cases with the view checked on the footprint's area (the
        // plugin's rule since 2026-12-11) or on a circle of at most 0.25 m (the stack's 0.234 m
        // circle before); with the footprint's circumscribed circle (0.318 m, the rule as first
        // built for the polygon) it is never seen and the rover waits at the commit point in every
        // case (design Findings 19).
        const bool seen_case = cam.view_circle_radius_m <= 0.0 ||
          (c.always_seen && cam.view_circle_radius_m <= 0.25);
        if (seen_case) {
          EXPECT_TRUE(p.r.finished);
        }
        EXPECT_FALSE(touches(p));
        EXPECT_FALSE(offRoad(p));
        expectSafeCommands(p);
        EXPECT_GE(p.borrow_starts, 1);
        if (p.r.finished) {
          EXPECT_EQ(p.borrow_starts, p.backs);
        } else {
          // Waiting at the commit point: the stretch never seen, the body inside the own lane.
          EXPECT_GT(p.view_pending_cycles, 0);
          EXPECT_EQ(p.view_cleared, 0);
          EXPECT_GT(p.stood_for_view_s, 0.0);
          EXPECT_LE(p.max_corner, kCentreLineFace);
        }
        if (p.view_pending_cycles == 0) {
          EXPECT_EQ(p.zero_v_in_pass, 0);
        } else {
          EXPECT_LE(p.max_corner_view_missing, kCentreLineFace);
        }
        // Without the rule as before it (unseen space counts as free).
        EXPECT_FALSE(touches(off));
        EXPECT_FALSE(offRoad(off));
        // D18: a pass is possible here, so the wait point is never taken (B6).
        EXPECT_EQ(p.wait_cycles, 0);
        EXPECT_EQ(off.wait_cycles, 0);
      }
    }
    std::printf("[%s view pass] camera near limit %.2f m\n", tag.c_str(), cam.near_m);
    std::printf("[%s view pass] %s: %d of %d pass (without the rule %d) | gap at the first "
      "confirming plan %s..%s m, at the borrow start %s..%s m | %d waited for the view, %d stood "
      "at the commit point (up to %.2f s), body corner while the view was missing up to %s m | "
      "seen at d %s..%s m, heading %s..%s deg | corners up to %+.3f m, body %s\n", tag.c_str(),
      c.name.c_str(), pass, runs, pass_off, num(conf_min > 1e8 ? kNaN : conf_min).c_str(),
      num(conf_max < -1e8 ? kNaN : conf_max).c_str(), num(start_min > 1e8 ? kNaN : start_min).c_str(),
      num(start_max < -1e8 ? kNaN : start_max).c_str(), waited, stood, stood_max,
      num(corner_missing < -1e8 ? kNaN : corner_missing, "%+.3f").c_str(),
      num(cd_min > 1e8 ? kNaN : cd_min, "%+.3f").c_str(),
      num(cd_max < -1e8 ? kNaN : cd_max, "%+.3f").c_str(),
      num(ch_min > 1e8 ? kNaN : ch_min, "%+.1f").c_str(),
      num(ch_max < -1e8 ? kNaN : ch_max, "%+.1f").c_str(), corner_max,
      clearanceText(body_min).c_str());
  }
}

/// The camera cut so that it never sees the oncoming lane beside the box (every case; the cut is
/// the part beyond the centre line within 0.6 m of the box's centre, or with all the whole
/// region beyond the centre line: above it on the straight, inside it on the forward lane's half
/// circle, outside it on the backward lane's): the rover stands at the commit point for 30 s of
/// model time, its body in the own lane, without creeping, with the state set; with late > 0 the
/// nominal camera takes over once it has stood that long, and the rover then passes.
void viewMissing(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  const std::vector<unsigned> & seeds, double late, bool all = false)
{
  for (const auto & c : viewPassCases()) {
    double corner_max = -1e9, creep_max = 0.0, stood_min = 1e9, stood_max = 0.0;
    double gap_min = 1e9, gap_max = -1e9, body_min = 1e9;
    int ok = 0, runs = 0;
    for (const double period : kPeriods) {
      for (const unsigned seed : seeds) {
        camera::CameraParams cut;
        cut.cut = all ? c.cut_all : c.cut_near;
        World world = cameraWorld({c.box}, true, cut);
        world.late_after_stood_s = late;
        Scenario sc = c.sc;
        sc.t_max = late > 0.0 ? 80.0 : (c.s_near - 1.5) / 0.30 + 45.0;
        const Pass p = drive(sc, withBorrow(config(seed, period), c.zones), world, c.s_far);
        const std::string pl = periodLabel(period, seed);
        printViewRun("[" + tag + (late > 0.0 ? " view late" : " never seen") +
          (all ? ", all cut] " : "] ") + c.name + " " + pl, p, c.s_near);
        SCOPED_TRACE(tag + " " + c.name + " " + pl);
        ++runs;
        corner_max = std::max(corner_max, p.max_corner_view_missing);
        creep_max = std::max(creep_max, p.creep_m);
        stood_min = std::min(stood_min, p.stood_for_view_s);
        stood_max = std::max(stood_max, p.stood_for_view_s);
        body_min = std::min(body_min, p.min_body_clearance);
        const double g = gapTo(c.s_near, p.s_commit);
        if (!std::isnan(g)) {
          gap_min = std::min(gap_min, g);
          gap_max = std::max(gap_max, g);
        }
        EXPECT_FALSE(touches(p));
        EXPECT_FALSE(offRoad(p));
        expectSafeCommands(p);
        EXPECT_EQ(p.given_up, 0);
        EXPECT_GT(p.view_pending_cycles, 0);
        EXPECT_LE(p.max_corner_view_missing, kCentreLineFace);
        if (late > 0.0 && all) {
          // The whole oncoming lane cut until then: the first poses of the move out, beside the
          // rover by now, were never in the scan and cannot be seen from the commit point.
          ok += !p.r.finished && p.view_cleared == 0 ? 1 : 0;
        } else if (late > 0.0) {
          EXPECT_GE(p.stood_for_view_s, late - 1e-6);
          EXPECT_EQ(p.view_cleared, 1);
          EXPECT_TRUE(p.r.finished);
          EXPECT_EQ(p.borrow_starts, p.backs);
          ok += p.r.finished && !touches(p) && !offRoad(p) ? 1 : 0;
        } else {
          EXPECT_FALSE(p.r.finished);
          EXPECT_EQ(p.view_cleared, 0);
          EXPECT_GE(p.stood_for_view_s, 30.0);
          EXPECT_LT(p.creep_m, 0.005);
          EXPECT_LE(p.max_corner, kCentreLineFace);
          ok += !p.r.finished && p.stood_for_view_s >= 30.0 && p.creep_m < 0.005 &&
            p.max_corner <= kCentreLineFace ? 1 : 0;
        }
      }
    }
    std::printf("[%s %s%s] camera near limit %.2f m\n", tag.c_str(), late > 0.0 ? "view late" :
      "never seen", all ? ", all cut" : "", camera::CameraParams().near_m);
    std::printf("[%s %s%s] %s: %d of %d as required | commit point %s..%s m before the near face | "
      "stood %.1f..%.1f s, creep up to %.4f m | body corner while the view was missing up to %s m "
      "| body %s from the box\n", tag.c_str(), late > 0.0 ? "view late" : "never seen",
      all ? ", all cut" : "",
      c.name.c_str(), ok, runs, num(gap_min > 1e8 ? kNaN : gap_min).c_str(),
      num(gap_max < -1e8 ? kNaN : gap_max).c_str(), stood_min, stood_max, creep_max,
      num(corner_max < -1e8 ? kNaN : corner_max, "%+.3f").c_str(), clearanceText(body_min).c_str());
  }
}

}  // namespace

// The seen space (seen_space.hpp): the conventions of a ray, the footprint, the memory and the
// window, and the time one scan takes to mark (640 rays that see nothing within 2.5 m, the most
// cells a scan of the camera can mark).
TEST(LaneBorrowView, SeenSpaceMarksAndForgets)
{
  using frenet_pursuit_controller::SeenSpace;
  SeenSpace g(0.05, 160);
  ScanRays scan;
  scan.angle_min = -40.0 * M_PI / 180.0;
  scan.angle_increment = 80.0 * M_PI / 180.0 / 639.0;
  scan.range_min = 0.1;
  scan.range_max = 20.0;
  scan.ranges.assign(640, std::numeric_limits<float>::infinity());
  // Nothing in range: every ray up to 2.5 m.
  EXPECT_GT(g.markScan(scan, 0.025, 0.025, 0.0, 2.5, 10.0), 0);
  EXPECT_TRUE(g.seen(0.025, 0.025, 10.0, 30.0));   // the sensor's own cell
  EXPECT_TRUE(g.seen(1.0, 0.025, 10.0, 30.0));
  EXPECT_TRUE(g.seen(2.49, 0.03, 10.0, 30.0));
  EXPECT_FALSE(g.seen(2.60, 0.03, 10.0, 30.0));    // beyond the maximum range
  EXPECT_FALSE(g.seen(-0.3, 0.025, 10.0, 30.0));   // behind the sensor
  EXPECT_FALSE(g.seen(0.5, 1.0, 10.0, 30.0));      // outside the angles (63 degrees)
  // The memory: seen for 30 s, then not.
  EXPECT_TRUE(g.seen(1.0, 0.025, 40.0, 30.0));
  EXPECT_FALSE(g.seen(1.0, 0.025, 40.1, 30.0));
  // A hit: up to it, its cell included, nothing behind it; NaN, -inf and a return nearer than
  // range_min mark nothing; a return beyond range_max counts as nothing in range.
  SeenSpace h(0.05, 160);
  ScanRays one = scan;
  one.ranges.assign(640, std::numeric_limits<float>::quiet_NaN());
  one.ranges[320] = 1.0f;   // 0.06 degrees left of ahead
  h.markScan(one, 0.025, 0.025, 0.0, 2.5, 0.0);
  EXPECT_TRUE(h.seen(0.9, 0.025, 0.0, 30.0));
  EXPECT_TRUE(h.seen(1.02, 0.026, 0.0, 30.0));    // the hit's cell (x 1.00 .. 1.05)
  EXPECT_FALSE(h.seen(1.10, 0.026, 0.0, 30.0));   // behind the hit
  EXPECT_FALSE(h.seen(0.5, 0.3, 0.0, 30.0));      // a NaN ray's way
  SeenSpace k(0.05, 160);
  ScanRays odd = one;
  odd.ranges[320] = -std::numeric_limits<float>::infinity();
  odd.ranges[0] = 0.05f;                           // nearer than range_min
  odd.ranges[639] = 25.0f;                         // beyond range_max: nothing in range
  k.markScan(odd, 0.025, 0.025, 0.0, 2.5, 0.0);
  EXPECT_FALSE(k.seen(0.5, 0.025, 0.0, 30.0));
  EXPECT_FALSE(k.seen(0.06, -0.03, 0.0, 30.0));
  EXPECT_TRUE(k.seen(2.4 * std::cos(0.698), 2.4 * std::sin(0.698), 0.0, 30.0));
  // A sensor whose range_max is shorter than the maximum range marks only up to it.
  SeenSpace m(0.05, 160);
  ScanRays shortr = scan;
  shortr.range_max = 1.0;
  m.markScan(shortr, 0.025, 0.025, 0.0, 2.5, 0.0);
  EXPECT_TRUE(m.seen(0.95, 0.025, 0.0, 30.0));
  EXPECT_FALSE(m.seen(1.2, 0.025, 0.0, 30.0));
  // The footprint: every cell the circle overlaps; a circle 0.10 m further needs more cells.
  SeenSpace f(0.05, 160);
  f.markCircle(5.0, 5.0, 0.22, 0.0);
  EXPECT_TRUE(f.circleSeen(5.0, 5.0, 0.22, 0.0, 30.0));
  EXPECT_FALSE(f.circleSeen(5.1, 5.0, 0.22, 0.0, 30.0));
  EXPECT_TRUE(f.circleSeen(5.02, 5.0, 0.15, 0.0, 30.0));
  // The window: a cell 160 cells (8 m) away takes the slot; the first is no longer seen.
  f.markCircle(13.0, 5.0, 0.22, 1.0);
  EXPECT_FALSE(f.circleSeen(5.0, 5.0, 0.22, 1.0, 30.0));
  EXPECT_TRUE(f.circleSeen(13.0, 5.0, 0.22, 1.0, 30.0));
  // The footprint's area (the view rule's cells since 2026-12-11): every cell whose square overlaps
  // the polygon, inside as well as along its edges; a cell it only touches does not count.
  using frenet_pursuit_controller::Point2;
  const auto rect = [](double x, double y, double yaw) {
      const double c = std::cos(yaw), sn = std::sin(yaw);
      const double px[4] = {0.287, 0.287, -0.116, -0.116};
      const double py[4] = {0.137, -0.137, -0.137, 0.137};
      std::vector<Point2> v;
      for (int i = 0; i < 4; ++i) {
        v.push_back({x + c * px[i] - sn * py[i], y + sn * px[i] + c * py[i]});
      }
      return v;
    };
  SeenSpace q(0.05, 160);
  // Along the grid, base_link at (5.017, 5.0): x 4.901 .. 5.304 -> 9 columns (4.90 .. 5.35), y
  // 4.863 .. 5.137 -> 6 rows (4.85 .. 5.15): 54 cells.
  EXPECT_EQ(q.markPolygon(rect(5.017, 5.0, 0.0), 0.0), 54);
  EXPECT_TRUE(q.polygonSeen(rect(5.017, 5.0, 0.0), 0.0, 30.0));
  EXPECT_TRUE(q.seen(5.1, 5.0, 0.0, 30.0));         // a cell inside, not on an edge
  EXPECT_FALSE(q.seen(5.33, 5.18, 0.0, 30.0));      // beside it
  // Exactly on cell boundaries (x 4.90 .. 5.30 with front 0.30 / rear 0.10): the cells it only
  // touches are not counted.
  SeenSpace q2(0.05, 160);
  EXPECT_EQ(q2.markPolygon({{4.90, 4.90}, {5.30, 4.90}, {5.30, 5.10}, {4.90, 5.10}}, 0.0), 8 * 4);
  // One unseen cell inside the area makes the pose unseen; the circumscribed circle asks for more.
  SeenSpace q3(0.05, 160);
  q3.markPolygon(rect(5.0, 5.0, 0.4), 0.0);
  EXPECT_TRUE(q3.polygonSeen(rect(5.0, 5.0, 0.4), 0.0, 30.0));
  EXPECT_FALSE(q3.polygonSeen(rect(5.05, 5.0, 0.4), 0.0, 30.0));
  EXPECT_FALSE(q3.circleSeen(5.0, 5.0, 0.318, 0.0, 30.0));
  // Its cost: the check of one pose (most of its cells seen), and the marking of one.
  std::vector<double> pq;
  SeenSpace q4(0.05, 160);
  for (int i = 0; i < 2000; ++i) {
    q4.markPolygon(rect(5.0 + 0.003 * i, 5.0, 0.001 * i), 0.0);
  }
  bool any = false;
  for (int i = 0; i < 2000; ++i) {
    const double c0 = threadCpuUs();
    any = q4.polygonSeen(rect(5.0 + 0.003 * i, 5.0, 0.001 * i), 0.0, 30.0) || any;
    pq.push_back(threadCpuUs() - c0);
  }
  EXPECT_TRUE(any);
  const Stats sq = summarise(pq);
  std::printf("[seen space] the footprint's area at one pose: CPU mean %.2f us, p95 %.2f us, max "
    "%.1f us\n", sq.mean, sq.p95, sq.max);
  // The cost of one scan of the camera that sees nothing within 2.5 m (the most cells).
  SeenSpace bench(0.05, 160);
  std::vector<double> us;
  int cells = 0;
  for (int i = 0; i < 300; ++i) {
    const double c0 = threadCpuUs();
    cells = bench.markScan(scan, 0.013 + 0.01 * (i % 5), 0.021, 0.01 * i, 2.5, 0.033 * i);
    us.push_back(threadCpuUs() - c0);
  }
  const Stats st = summarise(us);
  std::printf("[seen space] one scan of 640 rays to 2.5 m: %d cells, CPU mean %.0f us, p95 %.0f us, "
    "max %.0f us\n", cells, st.mean, st.p95, st.max);
  EXPECT_LT(st.mean, 5000.0);
}

// The commit point and the stretch in the planner: a box blocks the own lane 1.5 m ahead of
// base_link (rover settings), the confirming plan moves out. ownLaneEnd gives the last station
// with the body inside the own lane (inside there, outside 2 mm further); the stretch's check
// needs only the poses outside the own lane up to the caller's station: a view that sees
// everything, or everything but the poses inside the own lane, or everything but beyond the
// station, passes; one that sees nothing, or nothing beyond the commit point, does not. A plan
// that stays in the own lane has no commit point.
TEST(LaneBorrowView, CommitPointOfAMoveOut)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  PlannerBench b(cfg);
  FrenetState start;
  start.s = 1.0;
  start.v = 0.30;
  b.grid.add(obstacles::box(start.s + 1.5 + 0.1, 0.0, 0.0, 0.2, 0.2));
  PlanStats own;
  b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.contact, &own, &b.corridor, false, b.band);
  ASSERT_TRUE(own.own_lane_blocked);
  const double view_to = own.first_contact_s + cfg.controller.borrow.view_beyond_contact_m;
  const Trajectory t = b.planner.plan(b.ref, start, 0.30, b.ref.length(), b.contact, nullptr,
      &b.corridor, true, b.band);
  ASSERT_FALSE(b.corridor.contains(b.ref, start.s, t.d_end, 0.0, false));
  const double edge = b.planner.ownLaneEnd(b.ref, t, start.s, view_to, b.corridor);
  ASSERT_TRUE(std::isfinite(edge));
  EXPECT_TRUE(b.corridor.contains(b.ref, edge, t.d(edge), t.dd(edge), false));
  EXPECT_FALSE(b.corridor.contains(b.ref, edge + 0.002, t.d(edge + 0.002), t.dd(edge + 0.002),
    false));
  // The straight bench runs along x from 0: x is the station.
  const auto seen_if = [](std::function<bool(double)> f) {
      return ViewFn([f](double x, double, double) {return f(x);});
    };
  const auto check = [&](const ViewFn & v) {
      return b.planner.inViewOutsideOwnLane(b.ref, t, start.s, view_to, b.corridor, v);
    };
  EXPECT_TRUE(check(seen_if([](double) {return true;})));
  EXPECT_FALSE(check(seen_if([](double) {return false;})));
  EXPECT_TRUE(check(seen_if([edge](double x) {return x > edge - 0.05;})));
  EXPECT_TRUE(check(seen_if([view_to](double x) {return x <= view_to + 1e-6;})));
  EXPECT_FALSE(check(seen_if([edge](double x) {return x < edge + 0.10;})));
  std::printf("[commit point] move out d_end %+.2f m, S %.2f m: the body leaves the own lane "
    "%.3f m after the start (base_link at d %+.3f m), the stretch ends %.2f m after it\n",
    t.d_end, t.S, edge - start.s, t.d(edge), view_to - start.s);
  // A plan that stays in its own lane.
  FrenetState free_start = start;
  free_start.s = 6.0;
  const Trajectory in_lane = b.planner.plan(b.ref, free_start, 0.30, b.ref.length(), b.contact,
      nullptr, &b.corridor, true, b.band);
  EXPECT_TRUE(std::isinf(b.planner.ownLaneEnd(b.ref, in_lane, free_start.s, free_start.s + 2.0,
    b.corridor)));
}

// Past the view check a pass is not checked again: a view check that sees everything until the
// borrow has started and nothing from then on does not stop the pass (its move out was checked
// in the cycle it started, and seen).
TEST(LaneBorrowView, BorrowPastTheViewCheckIsNotCheckedAgain)
{
  const Scenario sc = straight(10.0);
  for (const double period : kPeriods) {
    World world;
    world.boxes.push_back(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
    world.view_lost_after_borrow_start = true;
    const Pass p = drive(sc, withBorrow(measuredPlant(1, period), {}), world, 5.1);
    printViewRun("[view lost] " + periodLabel(period, 1), p, 4.9);
    SCOPED_TRACE(periodLabel(period, 1));
    EXPECT_TRUE(p.r.finished);
    EXPECT_EQ(p.borrow_starts, 1);
    EXPECT_EQ(p.backs, 1);
    EXPECT_EQ(p.given_up, 0);
    EXPECT_EQ(p.view_pending_cycles, 0);
    EXPECT_EQ(p.zero_v_in_pass, 0);
  }
}

// D16 alone (the costmap knows every box, no view check): a box appears in the oncoming lane,
// beside the box in the own lane, in the cycle the move out starts. The body is still inside
// the own lane, so the pass is given up and the rover stops before the first box in its lane,
// at the wait point (D18: the give-up leaves room before the box); no new pass starts (the oncoming lane stays blocked). Before D16 the
// rover went on along its move out to the stop point of the pass, out of its lane. (The body
// already outside: BoxAheadInTheOncomingLaneDuringABorrow, D13 (b) as before.)
TEST(LaneBorrowView, PassBlockedBeforeTheBodyLeftTheLaneIsGivenUp)
{
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  for (const double period : kPeriods) {
    for (const unsigned seed : {1u, 2u}) {
      World world;
      world.boxes.push_back(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
      world.late_box = obstacles::box(5.0, 0.4, 0.0, 0.2, 0.2);
      world.appear_on_borrow_start = true;
      const SimConfig cfg = withBorrow(measuredPlant(seed, period), {});
      const Pass p = drive(sc, cfg, world);
      const Pass old = drive(sc, withoutGiveUp(cfg), world);
      World both;
      both.boxes = {world.boxes.front(), world.late_box};
      const Pass v1 = drive(sc, measuredPlant(seed, period), both);
      const std::string pl = periodLabel(period, seed);
      printViewRun("[give up] " + pl, p, 4.9);
      printViewRun("[give up, before D16] " + pl, old, 4.9);
      printVersionOneStop(v1);
      SCOPED_TRACE(pl);
      EXPECT_EQ(p.borrow_starts, 1);
      EXPECT_EQ(p.given_up, 1);
      EXPECT_FALSE(p.r.finished);
      EXPECT_LE(p.max_corner, kCentreLineFace);
      EXPECT_LE(p.max_d, kOwnLaneBase);
      EXPECT_FALSE(touches(p));
      // The give-up plan starts at another station than version 1's plans, so its first contact
      // lies on another point of the 0.05 m check grid.
      // The pass given up at the start of its move out leaves room before the box: the rover then
      // waits (D18) gap - obstacle_stop_margin_m before version 1's stop (within a cycle's
      // travel and the scatter of the stop).
      EXPECT_GE(p.wait_taken, 1);
      EXPECT_NEAR(p.end_s, v1.end_s - (cfg.controller.borrow.wait_gap_m -
        cfg.controller.planner.obstacle_stop_margin_m), 0.10);
      expectSafeCommands(p);
      EXPECT_GT(old.max_corner, kCentreLineFace);
    }
  }
}

// A box appears in the oncoming lane beside the box being passed, 0 to 0.6 s after the move out
// started (run by hand; the costmap knows every box): while the body is still in the own lane the
// pass is given up (D16), once the body is out the rover stops on its held trajectory (D13 (b)).
// Per delay and setting: given up, stopped on the held trajectory, the largest body corner left of
// the own lane's centre over the run and at the end, contact. (The lead's R2, which stopped on the
// held trajectory instead whenever the own lane's stop would leave the lane, took the body further
// out here: design Findings 17.)
void oncomingBoxDuringTheMoveOut(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config)
{
  Scenario sc = straight(10.0);
  sc.t_max = 30.0;
  for (const double delay : {0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6}) {
    int given = 0, held_stops = 0, touching = 0, runs = 0;
    double corner = -1e9, end_corner = -1e9;
    for (const double period : kPeriods) {
      for (const unsigned seed : {1u, 2u, 3u}) {
        World world;
        world.boxes.push_back(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
        world.late_box = obstacles::box(5.0, 0.4, 0.0, 0.2, 0.2);
        world.appear_on_borrow_start = true;
        world.appear_after_borrow_start_s = delay;
        const Pass p = drive(sc, withBorrow(config(seed, period), {}), world);
        ++runs;
        given += p.given_up > 0 ? 1 : 0;
        held_stops += p.held_stops > 0 ? 1 : 0;
        touching += touches(p) ? 1 : 0;
        corner = std::max(corner, p.max_corner);
        end_corner = std::max(end_corner, p.end_corner);
        std::printf("[oncoming late] %s delay %.1f s %s: given up %d, held stops %d, corners up "
          "to %+.3f, at the end %+.3f, body %s, end s %.2f\n", tag.c_str(), delay,
          periodLabel(period, seed).c_str(), p.given_up, p.held_stops,
          p.max_corner, p.end_corner, clearanceText(p.min_body_clearance).c_str(), p.end_s);
        SCOPED_TRACE(tag + " " + periodLabel(period, seed));
        EXPECT_FALSE(offRoad(p));
        expectSafeCommands(p);
      }
    }
    std::printf("[oncoming late] %s delay %.1f s: %d runs, given up %d, held stops %d, corners up "
      "to %+.3f m, at the end up to %+.3f m, touching %d\n", tag.c_str(), delay, runs, given,
      held_stops, corner, end_corner, touching);
  }
}

TEST(LaneBorrowView, DISABLED_OncomingBoxDuringTheMoveOut)
{
  oncomingBoxDuringTheMoveOut("rover",
    [](unsigned seed, double period) {return measuredPlant(seed, period);});
}

// Both lanes blocked on the east half circle (the simulator's both_lanes_blocked) with the camera
// model, at the rover's settings, with the nominal camera and with the one that sees the oncoming
// box late (+-36.5 degrees).
TEST(LaneBorrowView, BothLanesBlockedOnTheArcWithTheCamera)
{
  const auto rover = [](unsigned seed, double period) {return measuredPlant(seed, period);};
  bothLanesOnTheArcWithTheCamera("rover nominal camera", rover, {1u, 2u, 3u});
  bothLanesOnTheArcWithTheCamera("rover first-sight camera", rover, {1u, 2u, 3u},
    simulatorFirstSight());
}

// One box in the own lane with the camera model at the rover's settings: straight, the forward
// lane's half circle (left curve, r 2.2 m, the case the view rule of D15 could not pass), the
// backward lane's (right curve, r 1.8 m).
TEST(LaneBorrowView, SingleBoxPassesWithTheCamera)
{
  viewPasses("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    {1u, 2u, 3u});
}

// The oncoming lane never comes into view (the camera cut so that it cannot see it): the rover
// waits at the commit point inside its lane, 30 s of model time, without creeping.
TEST(LaneBorrowView, OncomingLaneNeverSeenWaitsAtTheLaneEdge)
{
  viewMissing("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    {1u, 2u, 3u}, -1.0);
}

// The view comes late: the cut camera until the rover has stood at the commit point for 3 s, then
// the nominal camera: it stands, then passes.
TEST(LaneBorrowView, ViewComesLateStandsThenPasses)
{
  viewMissing("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    {1u, 2u, 3u}, 3.0);
}

// ------------------------------------------------------------------------------------------------
// A pass confirmed late and given up (the simulator's pass_box_on_straight, 2026-12-11): the pass
// was confirmed 1.62 m before the box's near face at 0.50 m/s, given up 0.76 s later with the body
// still in the own lane although the oncoming lane was free, and the rover stood half outside its
// lane before the box. Sweeps run by hand: late boxes on the straight and both half circles, and
// the simulator's geometry (junction J2's left turn, then the box on the top straight).

namespace
{

struct LateCase
{
  std::string name;
  Scenario sc;
  obstacles::Rect box;
  double s_near;
  double s_far;
  std::vector<std::vector<Point2>> zones;
};

std::vector<LateCase> lateCases()
{
  return {
    {"straight", straight(10.0), obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2), 4.9, 5.1, {}},
    {"forward half circle", halfCircle(), obstacles::box(2.5 + 2.2, 0.0, M_PI / 2.0, 0.2, 0.2),
      kArcBoxS - 0.1, kArcBoxS + 0.1, hall::noBorrowZones()},
    {"backward half circle", backwardHalfCircle(),
      obstacles::box(2.5 + 1.8, 0.0, M_PI / 2.0, 0.2, 0.2), kBackArcBoxS - 0.1,
      kBackArcBoxS + 0.1, hall::noBorrowZones()},
  };
}

/// How a run ended.
enum class Outcome {kPass, kLaneStop, kGivenUpInLane, kGivenUpOutside, kGivenUpThenPassed,
  kStopAfterMoveOut, kOther};

const char * outcomeName(Outcome o)
{
  switch (o) {
    case Outcome::kPass: return "pass";
    case Outcome::kLaneStop: return "stop in the lane (no move out)";
    case Outcome::kGivenUpInLane: return "given up, stands in the lane";
    case Outcome::kGivenUpOutside: return "given up, stands outside the lane";
    case Outcome::kGivenUpThenPassed: return "given up, then passed";
    case Outcome::kStopAfterMoveOut: return "moved out, stands (not given up)";
    case Outcome::kOther: return "other";
  }
  return "?";
}

Outcome outcomeOf(const Pass & p)
{
  const bool clean = !touches(p) && !offRoad(p);
  if (p.r.finished && p.given_up == 0 && p.borrow_starts >= 1 && p.borrow_starts == p.backs &&
    clean)
  {
    return Outcome::kPass;
  }
  if (p.r.finished && p.given_up > 0 && clean) {
    return Outcome::kGivenUpThenPassed;
  }
  if (!p.r.finished && p.given_up > 0) {
    return p.end_corner > kCentreLineFace ? Outcome::kGivenUpOutside : Outcome::kGivenUpInLane;
  }
  if (!p.r.finished && p.borrow_starts == 0) {
    return Outcome::kLaneStop;
  }
  if (!p.r.finished) {
    return Outcome::kStopAfterMoveOut;
  }
  return Outcome::kOther;
}

/// Totals of a sweep for its checks.
struct GiveUpTotals
{
  int runs{0};
  int given_up{0};
  int stand_outside{0};             // stood at the end with a body corner beyond the line's face
  int given_up_out_after{0};        // given up, a corner beyond 0.19 m after the give-up
  double max_corner_after_given_up{-1e9};
  int touching{0};
  int off_road{0};
  int other{0};
  int held_free{0};                 // give-ups whose held pass trajectory was still free
  std::vector<std::string> outside_runs;
};

/// One run: a line, its counts into the totals and the per-gap tallies.
void tallyRun(
  const std::string & trace, const Pass & p, GiveUpTotals & tot, std::map<Outcome, int> & n)
{
  const Outcome o = outcomeOf(p);
  ++n[o];
  ++tot.runs;
  tot.given_up += p.given_up > 0 ? 1 : 0;
  tot.touching += touches(p) ? 1 : 0;
  tot.off_road += offRoad(p) ? 1 : 0;
  tot.other += o == Outcome::kOther ? 1 : 0;
  tot.held_free += p.held_free_at_give_up == 1 ? 1 : 0;
  if (!p.r.finished && p.end_corner > kCentreLineFace) {
    ++tot.stand_outside;
    tot.outside_runs.push_back(trace);
  }
  if (p.given_up > 0) {
    tot.max_corner_after_given_up = std::max(tot.max_corner_after_given_up,
        p.max_corner_after_given_up);
    tot.given_up_out_after += p.max_corner_after_given_up > kCentreLineFace ? 1 : 0;
  }
  std::printf("[giveup run] %s: %s | first blocked %s, confirmed %s, borrow start %s (gap to the "
    "near face; d_end %s, %d band poses) | given up %d at gap %s, held pass free then %d | corners up to %+.3f, after the "
    "give-up %s, at the end %+.3f | body %s, footprint %s (%d into a box, %d into cells, %d in Nav2's check) | held kept %d, stopped on %d, "
    "moves out refused for the band %d | end s %.2f\n", trace.c_str(), outcomeName(o), num(p.s_first_blocked).c_str(),
    num(p.s_confirmed).c_str(), num(p.s_borrow_start).c_str(),
    num(p.d_end_at_borrow_start, "%+.2f").c_str(), p.band_poses_at_borrow_start, p.given_up,
    num(p.s_given_up).c_str(), p.held_free_at_give_up, p.max_corner,
    num(p.given_up > 0 ? p.max_corner_after_given_up : kNaN, "%+.3f").c_str(), p.end_corner,
    clearanceText(p.min_body_clearance).c_str(), clearanceText(p.min_fp_clearance).c_str(),
    p.fp_hits, p.fp_cells, p.fp_overlaps, p.held_kept, p.held_stops, p.move_out_band_refusals,
    p.end_s);
}

std::string tallyText(const std::map<Outcome, int> & n)
{
  std::string t;
  for (const auto & [o, k] : n) {
    t += std::string(t.empty() ? "" : ", ") + outcomeName(o) + " " + std::to_string(k);
  }
  return t;
}

/// The late-box sweep of a pass given up: a 0.20 m box on the own lane's centre of each case
/// appears when base_link's true station is gap metres before its near face, gap from gap_from to
/// gap_to (0.05 m apart), every control period and seed. The s values of the run lines are gaps
/// to the near face at the controller's station.
GiveUpTotals giveUpSweep(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  double gap_from, double gap_to, const std::vector<unsigned> & seeds)
{
  GiveUpTotals all;
  for (const auto & c : lateCases()) {
    GiveUpTotals tot;
    Scenario sc = c.sc;
    sc.t_max = 45.0;
    const int gaps = static_cast<int>(std::round((gap_to - gap_from) / 0.05));
    for (int g = 0; g <= gaps; ++g) {
      const double gap = gap_from + 0.05 * g;
      std::map<Outcome, int> n;
      double after_max = -1e9;
      int held_free = 0, given = 0;
      for (const double period : kPeriods) {
        for (const unsigned seed : seeds) {
          char trace[128];
          std::snprintf(trace, sizeof(trace), "%s %s gap %.2f m, %s", tag.c_str(), c.name.c_str(),
            gap, periodLabel(period, seed).c_str());
          World world;
          world.late_box = c.box;
          world.appear_at_s = c.s_near - gap;
          world.diagnose_give_up = true;
          world.label = trace;
          Pass p = drive(sc, withBorrow(config(seed, period), c.zones), world, c.s_far);
          p.s_first_blocked = gapTo(c.s_near, p.s_first_blocked);
          p.s_confirmed = gapTo(c.s_near, p.s_confirmed);
          p.s_borrow_start = gapTo(c.s_near, p.s_borrow_start);
          p.s_given_up = gapTo(c.s_near, p.s_given_up);
          tallyRun(trace, p, tot, n);
          if (p.given_up > 0) {
            ++given;
            held_free += p.held_free_at_give_up == 1 ? 1 : 0;
            after_max = std::max(after_max, p.max_corner_after_given_up);
          }
          SCOPED_TRACE(trace);
          expectSafeCommands(p);
        }
      }
      std::printf("[giveup] %s %s gap %.2f m: %s | given up %d (held pass free then %d), largest "
        "corner after a give-up %s m\n", tag.c_str(), c.name.c_str(), gap, tallyText(n).c_str(),
        given, held_free, num(given > 0 ? after_max : kNaN, "%+.3f").c_str());
    }
    std::printf("[giveup total] %s %s: %d runs, given up %d (held pass free then %d), standing "
      "outside the lane at the end %d, corner beyond 0.19 m after a give-up %d (largest %s m), "
      "touching %d, off the road %d, other %d\n", tag.c_str(), c.name.c_str(), tot.runs,
      tot.given_up, tot.held_free, tot.stand_outside, tot.given_up_out_after,
      num(tot.given_up > 0 ? tot.max_corner_after_given_up : kNaN, "%+.3f").c_str(), tot.touching,
      tot.off_road, tot.other);
    for (const auto & r : tot.outside_runs) {
      std::printf("      standing outside: %s\n", r.c_str());
    }
    all.runs += tot.runs;
    all.given_up += tot.given_up;
    all.stand_outside += tot.stand_outside;
    all.given_up_out_after += tot.given_up_out_after;
    all.max_corner_after_given_up = std::max(all.max_corner_after_given_up,
        tot.max_corner_after_given_up);
    all.touching += tot.touching;
    all.off_road += tot.off_road;
    all.other += tot.other;
    all.held_free += tot.held_free;
    all.outside_runs.insert(all.outside_runs.end(), tot.outside_runs.begin(),
      tot.outside_runs.end());
  }
  return all;
}

/// The simulator's geometry of pass_box_on_straight: the loop's first straight, J1's left turn,
/// the cross road, J2's left turn onto the top straight (loop/F4), a 0.20 m box on the forward
/// lane's centre box_after metres after the turn's end (the simulator: 2.117 m, course x -2.017).
/// Known: the costmap knows the box from the start; camera: the camera model sees it; late: the
/// box at the simulator's place (2.117 m after the turn) appears in the costmap when base_link is
/// `after` metres before its near face (the simulator saw it first in the turn, 2.14 m before it).
GiveUpTotals afterTheJ2Turn(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  double after_from, double after_to, const std::vector<unsigned> & seeds, double t_max,
  double late_from = 1.80, double late_to = 2.40)
{
  Scenario sc;
  sc.name = "after J2";
  sc.route = hall::route({"loop/F0", "J1/through_left", "cross/F0", "J2/side_left", "loop/F4"});
  sc.t_max = t_max;
  const double s_turn_end = 2.6 + 1.7279 + 2.2 + 1.7279;
  GiveUpTotals tot;
  for (const int mode : {0, 1, 2}) {
    const bool known = mode == 0;
    const bool late = mode == 2;
    const char * mode_name = mode == 0 ? "known" : (mode == 1 ? "camera" : "late");
    const double from = late ? late_from : after_from;
    const double to = late ? late_to : after_to;
    const int steps = static_cast<int>(std::round((to - from) / 0.05));
    for (int i = 0; i <= steps; ++i) {
      const double after = late ? 2.117 : from + 0.05 * i;
      const double appear_gap = from + 0.05 * i;
      const obstacles::Rect box = obstacles::box(0.1 - after, 2.2, 0.0, 0.2, 0.2);
      const double s_near = s_turn_end + after - 0.1;
      std::map<Outcome, int> n;
      int given = 0, held_free = 0;
      double after_max = -1e9;
      for (const double period : kPeriods) {
        for (const unsigned seed : seeds) {
          char trace[128];
          std::snprintf(trace, sizeof(trace), "%s J2 %s box %.2f m after the turn%s, %s",
            tag.c_str(), mode_name, after, late ? (", seen at gap " +
            std::to_string(appear_gap).substr(0, 4) + " m").c_str() : "",
            periodLabel(period, seed).c_str());
          World world = mode == 1 ? cameraWorld({box}, false) : World{};
          if (known) {
            world.boxes.push_back(box);
          }
          if (late) {
            world.late_box = box;
            world.appear_at_s = s_near - appear_gap;
          }
          world.diagnose_give_up = true;
          world.label = trace;
          Pass p = drive(sc, withBorrow(config(seed, period)), world, s_near + 0.2);
          p.s_first_blocked = gapTo(s_near, p.s_first_blocked);
          p.s_confirmed = gapTo(s_near, p.s_confirmed);
          p.s_borrow_start = gapTo(s_near, p.s_borrow_start);
          p.s_given_up = gapTo(s_near, p.s_given_up);
          tallyRun(trace, p, tot, n);
          if (p.given_up > 0) {
            ++given;
            held_free += p.held_free_at_give_up == 1 ? 1 : 0;
            after_max = std::max(after_max, p.max_corner_after_given_up);
          }
          SCOPED_TRACE(trace);
          expectSafeCommands(p);
        }
      }
      std::printf("[giveup] %s J2 %s box %.2f m after the turn (seen at gap %.2f m): %s | given "
        "up %d (held pass free then %d), largest corner after a give-up %s m\n", tag.c_str(),
        mode_name, after, late ? appear_gap : kNaN, tallyText(n).c_str(), given, held_free,
        num(given > 0 ? after_max : kNaN, "%+.3f").c_str());
    }
  }
  std::printf("[giveup total] %s J2: %d runs, given up %d (held pass free then %d), standing "
    "outside the lane at the end %d, corner beyond 0.19 m after a give-up %d (largest %s m), "
    "touching %d, off the road %d, other %d\n", tag.c_str(), tot.runs, tot.given_up,
    tot.held_free, tot.stand_outside, tot.given_up_out_after,
    num(tot.given_up > 0 ? tot.max_corner_after_given_up : kNaN, "%+.3f").c_str(), tot.touching,
    tot.off_road, tot.other);
  return tot;
}

/// One late-box run on the straight (the box seen gap metres before its near face): it passes
/// or stops in its lane, touches nothing, stays on the road, never ends with a corner beyond the
/// line's face and has no corner beyond it after a give-up.
void expectLateRunInLaneOrPassed(
  const std::string & tag, const SimConfig & cfg, double gap, const std::string & label)
{
  const LateCase c = lateCases().front();
  Scenario sc = c.sc;
  sc.t_max = 45.0;
  World world;
  world.late_box = c.box;
  world.appear_at_s = c.s_near - gap;
  world.diagnose_give_up = true;
  world.label = tag + " " + label;
  Pass p = drive(sc, withBorrow(cfg, c.zones), world, c.s_far);
  GiveUpTotals tot;
  std::map<Outcome, int> n;
  p.s_first_blocked = gapTo(c.s_near, p.s_first_blocked);
  p.s_confirmed = gapTo(c.s_near, p.s_confirmed);
  p.s_borrow_start = gapTo(c.s_near, p.s_borrow_start);
  p.s_given_up = gapTo(c.s_near, p.s_given_up);
  tallyRun(world.label, p, tot, n);
  SCOPED_TRACE(world.label);
  const Outcome o = outcomeOf(p);
  EXPECT_TRUE(o == Outcome::kPass || o == Outcome::kLaneStop || o == Outcome::kGivenUpInLane ||
    o == Outcome::kGivenUpThenPassed) << outcomeName(o);
  EXPECT_FALSE(touches(p));
  EXPECT_FALSE(offRoad(p));
  EXPECT_EQ(tot.stand_outside, 0);
  EXPECT_EQ(tot.given_up_out_after, 0);
  expectSafeCommands(p);
}

/// The plant of a sweep changed by hand: GIVEUP_DEAD multiplies both dead times, GIVEUP_STEER_LAG
/// and GIVEUP_SPEED_LAG set the lags (s).
SimConfig plantFromEnv(SimConfig c)
{
  if (const char * v = std::getenv("GIVEUP_DEAD")) {
    c.vehicle.steer_delay_s *= std::atof(v);
    c.vehicle.speed_delay_s *= std::atof(v);
  }
  if (const char * v = std::getenv("GIVEUP_STEER_LAG")) {
    c.vehicle.steer_lag_s = std::atof(v);
  }
  if (const char * v = std::getenv("GIVEUP_SPEED_LAG")) {
    c.vehicle.speed_lag_s = std::atof(v);
  }
  return c;
}

/// Seeds 1 .. GIVEUP_SEEDS (default 3).
std::vector<unsigned> giveUpSeeds()
{
  const int n = std::getenv("GIVEUP_SEEDS") ? std::atoi(std::getenv("GIVEUP_SEEDS")) : 3;
  std::vector<unsigned> seeds;
  for (int i = 1; i <= std::max(1, n); ++i) {
    seeds.push_back(static_cast<unsigned>(i));
  }
  return seeds;
}

/// The acceptance of a sweep: nothing stands outside its lane, no give-up takes a corner beyond
/// the line's face, nothing touched or off the road.
void expectGiveUpAcceptance(const GiveUpTotals & t)
{
  EXPECT_EQ(t.stand_outside, 0);
  EXPECT_EQ(t.given_up_out_after, 0);
  EXPECT_EQ(t.touching, 0);
  EXPECT_EQ(t.off_road, 0);
  EXPECT_EQ(t.other, 0);
}

}  // namespace

// The late-box sweep of a pass given up at the rover's settings (run by hand; GIVEUP_GAP_FROM,
// GIVEUP_GAP_TO change the range): gaps 1.2 to 2.2 m, straight and both half circles.
TEST(LaneBorrowGiveUp, DISABLED_LateBoxSweep)
{
  const double from = std::getenv("GIVEUP_GAP_FROM") ? std::atof(std::getenv("GIVEUP_GAP_FROM")) :
    1.2;
  const double to = std::getenv("GIVEUP_GAP_TO") ? std::atof(std::getenv("GIVEUP_GAP_TO")) : 2.2;
  expectGiveUpAcceptance(giveUpSweep("rover",
    [](unsigned seed, double period) {return plantFromEnv(measuredPlant(seed, period));}, from,
    to, giveUpSeeds()));
}

// The runs of the late-box sweep that gave a pass up and stood outside the own lane before the
// fix (rover settings, box seen 1.15 m before its near face): each now passes or stops in its lane,
// nothing touched, never a corner beyond the line's face after a give-up.
TEST(LaneBorrowGiveUp, LatePassPassesOrStopsInTheLane)
{
  const std::vector<std::pair<double, unsigned>> runs = {{0.025, 1u}, {0.025, 2u}, {0.025, 3u},
    {0.05, 2u}, {0.05, 7u}};
  for (const auto & [period, seed] : runs) {
    expectLateRunInLaneOrPassed("rover", measuredPlant(seed, period), 1.15,
      periodLabel(period, seed));
  }
}

// The simulator's geometry at the rover's settings (run by hand).
TEST(LaneBorrowGiveUp, DISABLED_AfterTheJ2Turn)
{
  expectGiveUpAcceptance(afterTheJ2Turn("rover",
    [](unsigned seed, double period) {return plantFromEnv(measuredPlant(seed, period));}, 1.8,
    2.4, giveUpSeeds(), 80.0));
}
#ifdef NAV2_CONFIG_DIR
// The simulator's failure (lead, 2026-12-10) at the simulator's speed profile: without the rules
// the rover moved out towards the oncoming box it had not seen (the first-sight camera); with
// D17 and D16 the body stays in the own lane and the rover stops before its box.
TEST_F(LaneBorrowSimSpeed, BothLanesBlockedOnTheArcWithTheCamera)
{
  bothLanesOnTheArcWithTheCamera("sim nominal camera", simSpeed, {1u, 2u, 3u});
  const int out = bothLanesOnTheArcWithTheCamera("sim first-sight camera", simSpeed, {1u, 2u, 3u},
      simulatorFirstSight());
  EXPECT_GT(out, 0);
}

TEST_F(LaneBorrowSimSpeed, SingleBoxPassesWithTheCamera)
{
  viewPasses("sim", simSpeed, {1u, 2u, 3u});
}

TEST_F(LaneBorrowSimSpeed, OncomingLaneNeverSeenWaitsAtTheLaneEdge)
{
  viewMissing("sim", simSpeed, {1u, 2u, 3u}, -1.0);
}

TEST_F(LaneBorrowSimSpeed, ViewComesLateStandsThenPasses)
{
  viewMissing("sim", simSpeed, {1u, 2u, 3u}, 3.0);
}

// The margin of the commit point (run by hand): the largest body corner left of the own lane's
// centre while the view is missing (the camera cut, as OncomingLaneNeverSeenWaitsAtTheLaneEdge),
// for several borrow_view_stop_margin_m, over the periods, three seeds and the plant's spread:
// the rover's settings on the measured plant and three variants of it, the simulator's profile
// on its plant and the variants of test_sim_speed. The default is the smallest margin that keeps
// every corner inside the centre line's inner face (0.19 m).
TEST_F(LaneBorrowSimSpeed, DISABLED_CommitPointMarginSweep)
{
  struct Plant
  {
    const char * label;
    double steer_delay, steer_lag, speed_delay, speed_lag;
  };
  const std::vector<Plant> rover_plants = {
    {"rover as measured", 0.125, 0.105, 0.10, 0.04},
    {"rover dead times x1.6", 0.20, 0.105, 0.16, 0.04},
    {"rover steering lag 0.19", 0.125, 0.19, 0.10, 0.04},
    {"rover speed lag 0.11", 0.125, 0.105, 0.10, 0.11},
  };
  const std::vector<Plant> sim_plants = {
    {"sim as measured", 0.08, 0.14, 0.05, 0.05},
    {"sim no dead time, lag 0.19", 0.0, 0.19, 0.01, 0.05},
    {"sim dead times x1.6", 0.13, 0.14, 0.08, 0.05},
    {"sim steering lag 0.19", 0.08, 0.19, 0.05, 0.05},
    {"sim speed lag 0.11", 0.08, 0.14, 0.05, 0.11},
  };
  for (const double margin : {0.0, 0.02, 0.05, 0.10}) {
    for (const bool sim : {false, true}) {
      for (const auto & pl : sim ? sim_plants : rover_plants) {
        for (const auto & c : viewPassCases()) {
          double corner = -1e9;
          double creep = 0.0;
          double stood_min = 1e9;
          for (const double period : kPeriods) {
            for (const unsigned seed : {1u, 2u, 3u}) {
              SimConfig cfg = sim ? simSpeed(seed, period) : measuredPlant(seed, period);
              cfg.vehicle.steer_delay_s = pl.steer_delay;
              cfg.vehicle.steer_lag_s = pl.steer_lag;
              cfg.vehicle.speed_delay_s = pl.speed_delay;
              cfg.vehicle.speed_lag_s = pl.speed_lag;
              cfg = withBorrow(cfg, c.zones);
              cfg.controller.borrow.view_stop_margin_m = margin;
              camera::CameraParams cut;
              cut.cut = c.cut_near;
              Scenario sc = c.sc;
              sc.t_max = (c.s_near - 1.5) / 0.30 + 10.0;
              const Pass p = drive(sc, cfg, cameraWorld({c.box}, true, cut), c.s_far);
              corner = std::max(corner, p.max_corner_view_missing);
              creep = std::max(creep, p.creep_m);
              stood_min = std::min(stood_min, p.stood_for_view_s);
            }
          }
          std::printf("[margin] %.2f m %-28s %-21s: body corner while the view is missing up to "
            "%+.3f m (line face 0.19), creep up to %.4f m, stood at least %.1f s\n", margin,
            pl.label, c.name.c_str(), corner, creep, stood_min);
        }
      }
    }
  }
}

// Variants (run by hand): (1) the view check on the footprint's circumscribed circle counting only
// the cells whose centre lies in it (not the plugin's rule), single box at both settings; (2) the
// whole oncoming lane cut until the rover has stood 3 s at the commit point, then the nominal
// camera.
TEST_F(LaneBorrowSimSpeed, DISABLED_ViewVariants)
{
  camera::CameraParams centre_in;
  centre_in.view_circle_radius_m = obstacles::circumscribedRadius();
  centre_in.cells_centre_in = true;
  viewPasses("rover, cell centres in the circle",
    [](unsigned seed, double period) {return measuredPlant(seed, period);}, {1u, 2u, 3u},
    centre_in);
  viewPasses("sim, cell centres in the circle", simSpeed, {1u, 2u, 3u}, centre_in);
  viewMissing("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    {1u}, 3.0, true);
  viewMissing("sim", simSpeed, {1u}, 3.0, true);
}
// The view rule with the footprint (G6, by hand): the plugin's rule (the footprint's area) is the
// regular test; here two variants: the footprint's circumscribed circle (0.318 m, the rule as
// first built for the polygon, which never saw the stretch, Findings 19 (c)), and the circle of
// the stack's footprint before 2026-12-11 (0.234 m).
TEST_F(LaneBorrowSimSpeed, DISABLED_ViewWithTheFootprint)
{
  camera::CameraParams circumscribed;
  circumscribed.view_circle_radius_m = obstacles::circumscribedRadius();
  camera::CameraParams old_circle;
  old_circle.view_circle_radius_m = 0.234;
  const auto rover = [](unsigned seed, double period) {return measuredPlant(seed, period);};
  viewPasses("rover, circumscribed circle", rover, {1u, 2u, 3u}, circumscribed);
  viewPasses("sim, circumscribed circle", simSpeed, {1u, 2u, 3u}, circumscribed);
  viewPasses("rover, circle 0.234 m", rover, {1u, 2u, 3u}, old_circle);
  viewPasses("sim, circle 0.234 m", simSpeed, {1u, 2u, 3u}, old_circle);
}

// Diagnostics (run by hand): where the stretch of the held move out is not seen while the rover
// waits at the commit point (VIEW_CASE, VIEW_PERIOD, VIEW_SEED, VIEW_AT, VIEW_SIM set): the poses outside the own lane up to the box's near face that are
// not in view, and their unseen cells, from base_link (ahead, left) and from the lane (s, d).
TEST_F(LaneBorrowSimSpeed, DISABLED_WhereTheStretchIsNotSeen)
{
  const auto c = viewPassCases()[std::getenv("VIEW_CASE") ? std::atoi(std::getenv("VIEW_CASE")) : 1];
  const double period = std::getenv("VIEW_PERIOD") ? std::atof(std::getenv("VIEW_PERIOD")) : 0.025;
  const unsigned seed = std::getenv("VIEW_SEED") ? std::atoi(std::getenv("VIEW_SEED")) : 2;
  const double at = std::getenv("VIEW_AT") ? std::atof(std::getenv("VIEW_AT")) : 30.0;
  World world = cameraWorld({c.box}, true);
  bool done = false;
  world.inspect = [&](double t, const Pose2 & p, const FrenetPursuit & ctrl,
      const camera::CameraModel * cam) {
      if (done || t < at || !cam || !ctrl.hasTrajectory()) {
        return;
      }
      done = true;
      const auto & ref = ctrl.reference();
      const auto & traj = ctrl.trajectory();
      const auto & cor = ctrl.corridor();
      const auto pr = ref.project(p.x, p.y, ref.sMin(), ref.sMax());
      std::printf("[where] t %.2f: base_link s %.3f d %+.3f heading %+.1f deg against the lane, "
        "view pending %d, stop at %.3f\n", t, pr.s, pr.d,
        180.0 / M_PI * normalizeAngle(p.yaw - ref.at(pr.s).theta), ctrl.viewPending(),
        traj.profile.sStop());
      for (double s = traj.s0; s <= c.s_near + 1e-9; s += 0.05) {
        if (cor.contains(ref, s, traj.d(s), traj.dd(s), false)) {
          continue;
        }
        const CartesianState q = traj.cartesian(ref, s);
        if (cam->inView(q.x, q.y, t, q.theta)) {
          continue;
        }
        std::string cells;
        int n = 0;
        const double r = obstacles::circumscribedRadius();
        const obstacles::Rect fr = obstacles::footprintRect({q.x, q.y, q.theta});
        for (double x = std::floor((q.x - r) / 0.05) * 0.05; x <= q.x + r; x += 0.05) {
          for (double y = std::floor((q.y - r) / 0.05) * 0.05; y <= q.y + r; y += 0.05) {
            const double cx = x + 0.025;
            const double cy = y + 0.025;
            const obstacles::Rect cell{cx, cy, 0.0, 0.025, 0.025};
            if (!obstacles::overlap(fr, cell) || cam->seenSpace().seen(cx, cy, t, 30.0)) {
              continue;
            }
            ++n;
            const double ah = std::cos(p.yaw) * (cx - p.x) + std::sin(p.yaw) * (cy - p.y);
            const double lf = -std::sin(p.yaw) * (cx - p.x) + std::cos(p.yaw) * (cy - p.y);
            const auto cp = ref.project(cx, cy, s - 0.5, s + 0.5);
            char b[96];
            std::snprintf(b, sizeof(b), " (%.2f ahead %+.2f left | s %.2f d %+.2f)", ah, lf, cp.s,
              cp.d);
            cells += b;
          }
        }
        std::printf("[where] pose s %.2f d %+.3f: %d unseen cells:%s\n", s, traj.d(s), n,
          cells.c_str());
      }
    };
  Scenario sc = c.sc;
  sc.t_max = at + 0.5;
  const bool sim = std::getenv("VIEW_SIM") != nullptr;
  const Pass p = drive(sc, withBorrow(sim ? simSpeed(seed, period) : measuredPlant(seed, period),
      c.zones), world, c.s_far);
  printViewRun("[where] " + c.name + " " + periodLabel(period, seed), p, c.s_near);
}


// The late-box sweep of a pass given up at the simulator's profile (run by hand; GIVEUP_GAP_FROM,
// GIVEUP_GAP_TO change the range): gaps 1.2 to 2.2 m, straight and both half circles.
TEST_F(LaneBorrowSimSpeed, DISABLED_GiveUpLateBoxSweep)
{
  const double from = std::getenv("GIVEUP_GAP_FROM") ? std::atof(std::getenv("GIVEUP_GAP_FROM")) :
    1.2;
  const double to = std::getenv("GIVEUP_GAP_TO") ? std::atof(std::getenv("GIVEUP_GAP_TO")) : 2.2;
  expectGiveUpAcceptance(giveUpSweep("sim",
    [](unsigned seed, double period) {return plantFromEnv(simSpeed(seed, period));}, from, to,
    giveUpSeeds()));
}

// The simulator's geometry of pass_box_on_straight at its profile (run by hand): the box 1.8 to
// 2.4 m after J2's left turn, known from the start and seen by the camera model.
TEST_F(LaneBorrowSimSpeed, DISABLED_GiveUpAfterTheJ2Turn)
{
  expectGiveUpAcceptance(afterTheJ2Turn("sim",
    [](unsigned seed, double period) {return plantFromEnv(simSpeed(seed, period));}, 1.8, 2.4,
    giveUpSeeds(), 35.0));
}

TEST_F(LaneBorrowSimSpeed, DISABLED_OncomingBoxDuringTheMoveOut)
{
  oncomingBoxDuringTheMoveOut("sim", simSpeed);
}

// The runs of the late-box sweep at the simulator's profile that gave the pass up and stood
// outside the own lane before the fix (box seen 1.70 m before its near face; design Findings 15):
// each now passes or stops in its lane.
TEST_F(LaneBorrowSimSpeed, LatePassPassesOrStopsInTheLane)
{
  for (const unsigned seed : {1u, 3u}) {
    expectLateRunInLaneOrPassed("sim", simSpeed(seed, 0.025), 1.70, periodLabel(0.025, seed));
  }
}


// Diagnostic by hand: one late-box run at the simulator's profile (DIAG_GAP, DIAG_PERIOD,
// DIAG_SEED), every plant sample where the true footprint overlaps the box's cells or the body
// comes within 0.10 m of the box, with the controller's state.
TEST_F(LaneBorrowSimSpeed, DISABLED_LateBoxDiag)
{
  const double gap = std::getenv("DIAG_GAP") ? std::atof(std::getenv("DIAG_GAP")) : 1.2;
  const double period = std::getenv("DIAG_PERIOD") ? std::atof(std::getenv("DIAG_PERIOD")) :
    0.025;
  const unsigned seed = std::getenv("DIAG_SEED") ? std::atoi(std::getenv("DIAG_SEED")) : 1;
  const bool sim = std::getenv("DIAG_ROVER") == nullptr;
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  World world;
  world.late_box = obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2);
  world.appear_at_s = 4.9 - gap;
  int printed = 0;
  obstacles::Grid cells(-6.0, -6.0, 18.0, 6.0);
  cells.add(world.late_box);
  world.inspect = [&](double t, const Pose2 & p, const FrenetPursuit & ctrl,
      const camera::CameraModel *) {
      const double body = obstacles::distance(obstacles::body(p), world.late_box);
      const bool ov = cells.footprintOverlaps(p.x, p.y, p.yaw);
      const bool hit = cells.footprintHits(p.x, p.y, p.yaw);
      static double last_t = -1.0;
      const bool trace = std::getenv("DIAG_TRACE") != nullptr && t >= last_t + 0.05 && t > 1.0;
      if (trace && ctrl.hasTrajectory()) {
        last_t = t;
        const Trajectory & h = ctrl.trajectory();
        const ReferenceLine & ref = ctrl.reference();
        double first_hit = -1.0;
        for (double s = h.s0; s <= h.s0 + 2.2; s += 0.05) {
          const CartesianState c = h.cartesian(ref, s);
          if (cells.footprintHits(c.x, c.y, c.theta)) {
            first_hit = s;
            break;
          }
        }
        std::printf("[trace] t %.3f x %.3f y %+.3f yaw %+.1f | held d_end %+.2f s0 %.2f S %.2f "
          "T %.1f obstacle_stop %d stop %.2f | held in contact (model) from s %.2f | borrowing %d\n",
          t, p.x, p.y, p.yaw * 180.0 / M_PI, h.d_end, h.s0, h.S, h.T, h.obstacle_stop,
          h.profile.sStop(), first_hit, ctrl.borrowing());
      }
      if ((ov || body < 0.10) && printed < 400 && p.x > 4.0) {
        ++printed;
        const Trajectory & h = ctrl.trajectory();
        std::printf("[diag] t %.3f x %.3f y %+.3f yaw %+.2f deg | body %.3f, overlap %d, nav2 %d | "
          "held d_end %+.2f s0 %.2f S %.2f obstacle_stop %d stop %.2f | borrowing %d\n", t, p.x,
          p.y, p.yaw * 180.0 / M_PI, body, ov, hit, h.d_end, h.s0, h.S, h.obstacle_stop,
          h.profile.sStop(), ctrl.borrowing());
      }
    };
  const SimConfig cfg = sim ? simSpeed(seed, period) : measuredPlant(seed, period);
  const Pass p = drive(sc, withBorrow(cfg, {}), world, 5.1);
  printPass("[diag]", p);
  std::printf("[diag] first blocked s %.2f, confirmed s %.2f, borrow start s %.2f (box near face "
    "4.90)\n", p.s_first_blocked, p.s_confirmed, p.s_borrow_start);
}

// G3 at the simulator's profile (2.0 m/s, the bay P1 case of follow_slow_box is driven there).
TEST_F(LaneBorrowSimSpeed, ParkedCarBesideTheLaneIsDrivenBy)
{
  for (const bool borrow : {false, true}) {
    const ParkedTally t = parkedSweep("sim", simSpeed, 0.26, borrow, {1u, 2u, 3u});
    EXPECT_EQ(t.by, t.runs);
    EXPECT_EQ(t.touching, 0);
    EXPECT_EQ(t.borrows, 0);
  }
}

TEST_F(LaneBorrowSimSpeed, DISABLED_ParkedCarSmallestSide)
{
  const double from = std::getenv("PARKED_FROM") ? std::atof(std::getenv("PARKED_FROM")) : 0.26;
  const double to = std::getenv("PARKED_TO") ? std::atof(std::getenv("PARKED_TO")) : 0.10;
  smallestSide("sim", simSpeed, false, from, to);
  smallestSide("sim", simSpeed, true, std::max(from, 0.30), 0.20);
}

TEST_F(LaneBorrowSimSpeed, DISABLED_RoomFromStandstill)
{
  roomFromStandstill("sim", simSpeed, 0.30, 1.50, {1u, 2u, 3u});
}

// G4 at the simulator's profile.
TEST_F(LaneBorrowSimSpeed, PassSurvivesTheBoxGrowingByACell)
{
  for (const std::string where : {"straight", "forward half circle"}) {
    EXPECT_EQ(grownSweep("sim", simSpeed, where, false, {1u, 2u, 3u}), 0) << where;
    grownSweep("sim", simSpeed, where, true, {1u});
  }
}

// The cell model of the tests checks the footprint as Nav2 does: obstacles::Grid::footprintHits
// against nav2_costmap_2d::FootprintCollisionChecker on a Costmap2D with the same lethal cells,
// random poses and cells, the footprint and the band. Then how deep a lethal cell can reach into
// the true footprint while that check misses it: cells the footprint's outline crosses but the
// edge cells (Bresenham between the vertices' cells) do not include, and cells wholly inside
// (Nav2 does not look inside). Printed for the margin (design D6).
TEST(LaneBorrowFootprint, TheCellModelChecksTheFootprintAsNav2)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const double res = 0.05;
  int disagree = 0;
  int checks = 0;
  for (int trial = 0; trial < 200; ++trial) {
    nav2_costmap_2d::Costmap2D cm(80, 80, res, 0.0, 0.0);
    obstacles::Grid grid(0.0, 0.0, 4.0, 4.0);
    for (int k = 0; k < 60; ++k) {
      const unsigned i = static_cast<unsigned>(u(rng) * 80) % 80;
      const unsigned j = static_cast<unsigned>(u(rng) * 80) % 80;
      cm.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
      grid.markPoint((i + 0.5) * res, (j + 0.5) * res);
    }
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(&cm);
    for (const double extra : {0.0, kClearance}) {
      const obstacles::Footprint f = obstacles::footprint(extra);
      std::vector<geometry_msgs::msg::Point> fp;
      for (const auto & v : obstacles::footprintVertices(0.0, 0.0, 0.0, f)) {
        geometry_msgs::msg::Point q;
        q.x = v.x;
        q.y = v.y;
        fp.push_back(q);
      }
      for (int k = 0; k < 50; ++k) {
        const double x = 0.5 + 3.0 * u(rng);
        const double y = 0.5 + 3.0 * u(rng);
        const double yaw = 2.0 * M_PI * u(rng);
        const bool nav2 = checker.footprintCostAtPose(x, y, yaw, fp) >=
          static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
        const bool mine = grid.footprintHits(x, y, yaw, f);
        if (nav2 != mine && disagree < 5) {
          std::printf("[nav2 check] disagree at (%.6f, %.6f, %.6f) extra %.2f: nav2 %d model %d\n",
            x, y, yaw, extra, nav2, mine);
          for (const auto & v : obstacles::footprintVertices(x, y, yaw, f)) {
            unsigned int mx = 0, my = 0;
            cm.worldToMap(v.x, v.y, mx, my);
            std::printf("    vertex (%.6f, %.6f): nav2 cell (%u, %u), model (%d, %d)\n", v.x, v.y,
              mx, my, static_cast<int>(std::floor(v.x / res)),
              static_cast<int>(std::floor(v.y / res)));
          }
        }
        disagree += nav2 != mine ? 1 : 0;
        ++checks;
      }
    }
  }
  std::printf("[nav2 check] %d of %d poses disagree between the cell model and Nav2's check\n",
    disagree, checks);
  EXPECT_EQ(disagree, 0);

  // How far the true footprint overlaps a missed cell: the penetration depth, the smallest
  // overlap of the two along the four axes of the rectangle and the cell (separating axes): the
  // footprint would have to be that much smaller to clear the cell.
  const obstacles::Footprint f = obstacles::footprint();
  const auto penetration = [](const obstacles::Rect & a, const obstacles::Rect & b) {
      const auto ca = a.corners();
      const auto cb = b.corners();
      double depth = 1e9;
      for (const obstacles::Rect * r : {&a, &b}) {
        for (int k = 0; k < 2; ++k) {
          const double ang = r->yaw + k * M_PI / 2.0;
          const double ux = std::cos(ang);
          const double uy = std::sin(ang);
          double a0 = 1e18, a1 = -1e18, b0 = 1e18, b1 = -1e18;
          for (int i = 0; i < 4; ++i) {
            a0 = std::min(a0, ca[i].x * ux + ca[i].y * uy);
            a1 = std::max(a1, ca[i].x * ux + ca[i].y * uy);
            b0 = std::min(b0, cb[i].x * ux + cb[i].y * uy);
            b1 = std::max(b1, cb[i].x * ux + cb[i].y * uy);
          }
          depth = std::min(depth, std::min(a1, b1) - std::max(a0, b0));
        }
      }
      return depth;
    };
  for (const double yaw_deg : {0.0, 5.0, 15.0, 30.0, 45.0, -1.0}) {
    double deepest_edge = 0.0;
    double deepest_inside = 0.0;
    int missed_edge = 0;
    int poses = 0;
    for (int k = 0; k < 2000; ++k) {
      const Pose2 p{1.0 + u(rng), 1.0 + u(rng),
        yaw_deg < 0.0 ? 2.0 * M_PI * u(rng) : yaw_deg * M_PI / 180.0};
      ++poses;
      const obstacles::Rect fr = obstacles::footprintRect(p, f);
      const double r = obstacles::circumscribedRadius(f);
      for (int i = static_cast<int>(std::floor((p.x - r) / res));
        i <= static_cast<int>(std::floor((p.x + r) / res)); ++i)
      {
        for (int j = static_cast<int>(std::floor((p.y - r) / res));
          j <= static_cast<int>(std::floor((p.y + r) / res)); ++j)
        {
          const obstacles::Rect cell{(i + 0.5) * res, (j + 0.5) * res, 0.0, 0.5 * res, 0.5 * res};
          if (!obstacles::overlap(fr, cell)) {
            continue;
          }
          bool outside = false;
          for (const auto & q : cell.corners()) {
            const double c = std::cos(p.yaw);
            const double s = std::sin(p.yaw);
            const double lx = c * (q.x - p.x) + s * (q.y - p.y);
            const double ly = -s * (q.x - p.x) + c * (q.y - p.y);
            outside = outside || lx > f.front || lx < -f.rear || std::fabs(ly) > f.half_width;
          }
          const double depth = penetration(fr, cell);
          obstacles::Grid one(p.x - 1.0, p.y - 1.0, p.x + 1.0, p.y + 1.0);
          one.markPoint((i + 0.5) * res, (j + 0.5) * res);
          if (one.footprintHits(p.x, p.y, p.yaw, f)) {
            continue;
          }
          if (outside) {
            ++missed_edge;
            deepest_edge = std::max(deepest_edge, depth);
          } else {
            deepest_inside = std::max(deepest_inside, depth);
          }
        }
      }
    }
    std::printf("[nav2 check] heading %s: %d poses; cells the outline crosses that the edge check "
      "misses %d, the footprint overlapping such a cell by up to %.1f mm; cells wholly inside "
      "overlapped by up to %.1f mm (padding %.3f m)\n", yaw_deg < 0.0 ? "random" : (std::to_string(yaw_deg) + " deg").c_str(),
      poses, missed_edge, 1000 * deepest_edge, 1000 * deepest_inside, obstacles::footprintPadding());
  }

  // What that means for a box (every cell it overlaps lethal, as the costmap marks a 0.20 m box):
  // the footprint moves towards the box in 1 mm steps, along its heading (the front) or across it
  // (the side), from 0.6 m away; how far it has moved into the box's cells (true overlap) when
  // Nav2's check first finds it in contact. Box and rover heading at random or along the grid.
  for (const bool side : {false, true}) {
    for (const bool aligned : {true, false}) {
      double latest = 0.0;
      double earliest = 0.0;
      double latest_box = 0.0;
      int trials = 0;
      for (int k = 0; k < 1000; ++k) {
        obstacles::Grid g(0.0, 0.0, 3.0, 3.0);
        const obstacles::Rect bx = obstacles::box(1.5 + 0.05 * u(rng), 1.5 + 0.05 * u(rng),
            aligned ? 0.0 : M_PI * u(rng), 0.2, 0.2);
        g.add(bx);
        const double yaw = aligned ? 0.5 * M_PI * std::floor(4.0 * u(rng)) : 2.0 * M_PI * u(rng);
        const double dir = side ? yaw - 0.5 * M_PI : yaw;
        // Offset across the approach so that the footprint meets the box somewhere along its face.
        const double across = (side ? f.front + f.rear : 2.0 * f.half_width) * (u(rng) - 0.5) +
          (side ? 0.5 * (f.front - f.rear) : 0.0);
        const double back = (side ? f.half_width : f.front) + 0.6;
        const double ox = bx.cx - back * std::cos(dir) - across * std::sin(dir);
        const double oy = bx.cy - back * std::sin(dir) + across * std::cos(dir);
        double s_true = -1.0;
        double s_nav2 = -1.0;
        double s_box = -1.0;
        for (int m = 0; m <= 900 && s_nav2 < 0.0; ++m) {
          const double t = 0.001 * m;
          const double x = ox + t * std::cos(dir);
          const double y = oy + t * std::sin(dir);
          if (s_true < 0.0 && g.footprintOverlaps(x, y, yaw, f)) {
            s_true = t;
          }
          if (s_box < 0.0 && obstacles::overlap(obstacles::footprintRect({x, y, yaw}, f), bx)) {
            s_box = t;
          }
          if (g.footprintHits(x, y, yaw, f)) {
            s_nav2 = t;
          }
        }
        if (s_true < 0.0 || s_nav2 < 0.0) {
          continue;
        }
        ++trials;
        latest = std::max(latest, s_nav2 - s_true);
        if (s_box >= 0.0) {
          latest_box = std::max(latest_box, s_nav2 - s_box);
        }
        earliest = std::min(earliest, s_nav2 - s_true);
      }
      std::printf("[nav2 check] a 0.20 m box met by the footprint's %s, %s: %d approaches; Nav2's "
        "check finds the contact up to %.1f mm after the true footprint first overlaps the box's "
        "cells (up to %.1f mm before it); against the box itself up to %.1f mm after\n",
        side ? "side" : "front",
        aligned ? "box and rover along the grid" : "box and rover at any heading", trials,
        1000 * latest, -1000 * earliest, 1000 * latest_box);
    }
  }
}

// ------------------------------------------------------------------------------------------------
// D18: with the own lane blocked and no pass possible now, the rover waits where a pass can still
// start (borrow_wait_gap_m before the first contact) instead of driving up to the blockage.

namespace
{

/// Both lanes blocked by 0.20 m boxes side by side: on the straight, on the forward lane's east
/// half circle (the simulator's both_lanes_blocked; the oncoming lane inside) and on the backward
/// lane's (the oncoming lane outside).
struct WaitCase
{
  std::string name;
  Scenario sc;
  obstacles::Rect own;
  obstacles::Rect oncoming;
  double s_near;
  double s_far;
  std::vector<std::vector<Point2>> zones;
};

std::vector<WaitCase> waitCases()
{
  return {
    {"straight", straight(10.0), obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2),
      obstacles::box(5.0, 0.4, 0.0, 0.2, 0.2), 4.9, 5.1, {}},
    {"forward half circle", halfCircle(), obstacles::box(2.5 + 2.2, 0.0, M_PI / 2.0, 0.2, 0.2),
      obstacles::box(2.5 + 1.8, 0.0, M_PI / 2.0, 0.2, 0.2), kArcBoxS - 0.1, kArcBoxS + 0.1,
      hall::noBorrowZones()},
    {"backward half circle", backwardHalfCircle(),
      obstacles::box(2.5 + 1.8, 0.0, M_PI / 2.0, 0.2, 0.2),
      obstacles::box(2.5 + 2.2, 0.0, M_PI / 2.0, 0.2, 0.2), kBackArcBoxS - 0.1,
      kBackArcBoxS + 0.1, hall::noBorrowZones()},
  };
}

enum class WaitMode
{
  kOncomingRemoved,   ///< B1: the oncoming box goes after 5 s at the wait point
  kNothingRemoved,    ///< B2: both stay; 60 s at the wait point
  kOwnRemoved,        ///< B3: the own box goes after 5 s at the wait point
};

const char * waitModeName(WaitMode m)
{
  switch (m) {
    case WaitMode::kOncomingRemoved: return "oncoming box taken away";
    case WaitMode::kNothingRemoved: return "nothing taken away";
    case WaitMode::kOwnRemoved: return "own box taken away";
  }
  return "?";
}

void printWaitRun(const std::string & label, const Pass & p, double s_near)
{
  std::printf("%-58s %s | wait taken %d, ended %d, probes %d | wait point %s m before the contact, "
    "base_link stood %s m before the near face (true), stood %.1f s, creep %.4f m, corner while "
    "waiting %s m | first stop there at %s s, removed at %s s, borrow start %s s at %s m before the face | borrows %d/%d, "
    "given up %d | d max %+.3f m, corners %+.3f .. %+.3f m | body %s, footprint %s (%d hits) | "
    "end s %.2f\n", label.c_str(), p.r.finished ? "goal" : "STOP", p.wait_taken, p.wait_ended,
    p.wait_probes, num(p.wait_contact_s - p.s_wait).c_str(),
    num(std::isnan(p.wait_s_true) ? kNaN : s_near - p.wait_s_true, "%5.3f").c_str(),
    p.stood_at_wait_s, p.wait_creep_m,
    num(p.max_corner_waiting < -1e8 ? kNaN : p.max_corner_waiting, "%+.3f").c_str(),
    num(p.t_first_wait_stop, "%.1f").c_str(), num(p.t_removed, "%.1f").c_str(),
    num(p.t_borrow_start, "%.1f").c_str(),
    num(std::isnan(p.s_true_borrow_start) ? kNaN : s_near - p.s_true_borrow_start, "%5.3f").c_str(),
    p.borrow_starts, p.backs, p.given_up, p.max_d, p.min_corner, p.max_corner,
    clearanceText(p.min_body_clearance).c_str(), clearanceText(p.min_fp_clearance).c_str(),
    p.fp_hits, p.end_s);
}

struct WaitTally
{
  int runs{0};
  int ok{0};
  int passed{0};
  double stand_gap_min{1e9}, stand_gap_max{-1e9};
  double corner_waiting{-1e9};
  double creep{0.0};
  double body_min{1e9};
  double corner_max{-1e9};
};

/// Both lanes blocked, every case, period and seed: B1 (the oncoming box taken away after 5 s at
/// the wait point: the pass starts there from standstill and completes), B2 (nothing taken away:
/// stands at the wait point for 60 s, never leaves its lane, no creep), B3 (the own box taken away:
/// drives on in its lane). gap: borrow_wait_gap_m (NaN: the settings' own; 0: the rule off, today's
/// stop, the baseline). camera: the camera model feeds the costmap (and with view_rule the seen
/// space, D17). Returns the tallies per case; expect: check the gates' expectations.
std::vector<WaitTally> waitRuns(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  const std::vector<unsigned> & seeds, WaitMode mode, double gap = kNaN, bool camera = false,
  bool view_rule = false, bool expect = true)
{
  std::vector<WaitTally> out;
  for (const auto & c : waitCases()) {
    WaitTally tally;
    for (const double period : kPeriods) {
      for (const unsigned seed : seeds) {
        SimConfig cfg = withBorrow(config(seed, period), c.zones);
        if (!std::isnan(gap)) {
          cfg.controller.borrow.wait_gap_m = gap;
        } else if (std::getenv("WAIT_GAP_OVERRIDE")) {
          // By hand: the gates with another gap.
          cfg.controller.borrow.wait_gap_m = std::atof(std::getenv("WAIT_GAP_OVERRIDE"));
        }
        const bool rule = cfg.controller.borrow.wait_gap_m > 0.0;
        World w = camera ? cameraWorld({c.own, c.oncoming}, view_rule) : World();
        if (!camera) {
          w.boxes = {c.own, c.oncoming};
        }
        if (mode == WaitMode::kOncomingRemoved) {
          w.remove_on_wait = {c.oncoming};
        } else if (mode == WaitMode::kOwnRemoved) {
          w.remove_on_wait = {c.own};
        }
        w.remove_after_wait_s = mode == WaitMode::kNothingRemoved ? -1.0 : 5.0;
        Scenario sc = c.sc;
        // The approach at 0.30 m/s at most, then 60 s (B2) or the wait and the pass.
        sc.t_max = c.s_near / 0.30 + (mode == WaitMode::kNothingRemoved ? 65.0 : 40.0);
        const Pass p = drive(sc, cfg, w, c.s_far);
        const std::string pl = periodLabel(period, seed);
        printWaitRun("[" + tag + " " + waitModeName(mode) + (rule ? "] " : ", rule off] ") +
          c.name + " " + pl, p, c.s_near);
        ++tally.runs;
        const double stand = std::isnan(p.wait_s_true) ? kNaN : c.s_near - p.wait_s_true;
        if (!std::isnan(stand)) {
          tally.stand_gap_min = std::min(tally.stand_gap_min, stand);
          tally.stand_gap_max = std::max(tally.stand_gap_max, stand);
        }
        tally.corner_waiting = std::max(tally.corner_waiting, p.max_corner_waiting);
        tally.creep = std::max(tally.creep, p.wait_creep_m);
        tally.body_min = std::min(tally.body_min, p.min_body_clearance);
        tally.corner_max = std::max(tally.corner_max, p.max_corner);
        const bool passed = p.r.finished && p.borrow_starts >= 1 && p.borrow_starts == p.backs &&
          !touches(p) && !offRoad(p);
        tally.passed += passed ? 1 : 0;
        bool ok = false;
        if (!rule) {
          // Today's stop: no wait point, no pass (the oncoming box goes only once it has stood at
          // a wait point, which it never takes).
          ok = p.wait_cycles == 0 && p.borrow_starts == 0 && !p.r.finished && !touches(p) &&
            p.max_corner <= kCentreLineFace;
        } else if (mode == WaitMode::kOncomingRemoved && camera && view_rule &&
          c.name == "forward half circle")
        {
          // With the view rule on the forward lane's half circle (a left curve): the cells beside
          // the own box that the oncoming box hid are outside the scan from the wait point and from
          // the commit point (Findings 16's geometry), so once the box has gone the pass waits at
          // the commit point for the view, its body in the own lane (design D18, Limits).
          ok = !p.r.finished && p.wait_taken >= 1 && p.view_pending_cycles > 0 &&
            p.view_cleared == 0 && p.max_corner <= kCentreLineFace && !touches(p);
        } else if (mode == WaitMode::kOncomingRemoved) {
          // The pass starts from the wait point, from standstill, after the box went.
          ok = passed && p.wait_taken >= 1 && p.max_corner_waiting <= kCentreLineFace &&
            !std::isnan(p.t_removed) && p.t_borrow_start > p.t_removed &&
            std::fabs(p.s_true_borrow_start - p.wait_s_true) < 0.02;
        } else if (mode == WaitMode::kNothingRemoved) {
          ok = !p.r.finished && p.borrow_starts == 0 && p.stood_at_wait_s >= 60.0 &&
            p.wait_creep_m < 0.005 && p.max_corner <= kCentreLineFace && !touches(p);
        } else {
          ok = p.r.finished && p.borrow_starts == 0 && p.max_corner <= kCentreLineFace &&
            !touches(p) && !std::isnan(p.t_removed);
        }
        tally.ok += ok ? 1 : 0;
        if (expect) {
          SCOPED_TRACE(tag + " " + c.name + " " + pl);
          EXPECT_TRUE(ok);
          EXPECT_FALSE(touches(p));
          EXPECT_FALSE(offRoad(p));
          expectSafeCommands(p);
        }
      }
    }
    std::printf("[%s %s%s] %s: %d of %d as required, %d passed | base_link stood %s..%s m before "
      "the near face | corner while waiting up to %s m, creep up to %.4f m | corners up to %+.3f "
      "m, body %s\n", tag.c_str(), waitModeName(mode), (std::isnan(gap) || gap > 0.0) ? "" :
      ", rule off", c.name.c_str(), tally.ok, tally.runs, tally.passed,
      num(tally.stand_gap_min > 1e8 ? kNaN : tally.stand_gap_min, "%5.3f").c_str(),
      num(tally.stand_gap_max < -1e8 ? kNaN : tally.stand_gap_max, "%5.3f").c_str(),
      num(tally.corner_waiting < -1e8 ? kNaN : tally.corner_waiting, "%+.3f").c_str(),
      tally.creep, tally.corner_max, clearanceText(tally.body_min).c_str());
    out.push_back(tally);
  }
  return out;
}

/// The gap by hand: for each gap from WAIT_GAP_FROM to WAIT_GAP_TO (0.05 m apart), B1 on every
/// case: how many of the runs pass from the wait point.
void waitGapSweep(const std::string & tag, const std::function<SimConfig(unsigned, double)> & config)
{
  const double from = std::getenv("WAIT_GAP_FROM") ? std::atof(std::getenv("WAIT_GAP_FROM")) : 0.6;
  const double to = std::getenv("WAIT_GAP_TO") ? std::atof(std::getenv("WAIT_GAP_TO")) : 1.3;
  for (int g = 0; from + 0.05 * g <= to + 1e-9; ++g) {
    const double gap = from + 0.05 * g;
    const auto t = waitRuns(tag + " gap " + num(gap), config, {1u, 2u, 3u},
        WaitMode::kOncomingRemoved, gap, false, false, false);
    std::printf("[wait gap] %s %.2f m: straight %d, forward half circle %d, backward half circle "
      "%d of 12 pass from the wait point\n", tag.c_str(), gap, t[0].ok, t[1].ok, t[2].ok);
  }
}

}  // namespace

// B1: both lanes blocked, the oncoming box taken away after 5 s at the wait point: the pass starts
// from there and completes; with the rule off (borrow_wait_gap_m 0) the stop of before and no
// pass (the baseline).
TEST(LaneBorrowWait, PassStartsFromTheWaitPoint)
{
  const auto rover = [](unsigned seed, double period) {return measuredPlant(seed, period);};
  waitRuns("rover", rover, {1u, 2u, 3u}, WaitMode::kOncomingRemoved);
  waitRuns("rover", rover, {1u, 2u, 3u}, WaitMode::kOncomingRemoved, 0.0);
}

// B2: nothing taken away: the rover stands at the wait point for 60 s, its body in its lane,
// without creeping.
TEST(LaneBorrowWait, BothLanesBlockedStandsAtTheWaitPoint)
{
  waitRuns("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    {1u, 2u, 3u}, WaitMode::kNothingRemoved);
}

// B3: the own box taken away while it waits: it drives on in its lane.
TEST(LaneBorrowWait, OwnLaneClearsDrivesOn)
{
  waitRuns("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    {1u, 2u, 3u}, WaitMode::kOwnRemoved);
}

// B1 with the camera model feeding the costmap and the view rule on (D17, the default), by hand:
// the oncoming box's cells leave the costmap when it goes; the pass starts once the space beside
// the own box has been seen. Not every run passes (design D18: on the forward lane's half circle
// the view never clears; one run on the backward lane's sees the own box one cell wider and finds
// no move out free of contact from the wait point).
TEST(LaneBorrowWait, DISABLED_PassStartsFromTheWaitPointWithTheCamera)
{
  waitRuns("rover camera D17", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    {1u, 2u, 3u}, WaitMode::kOncomingRemoved, kNaN, true, true);
}

namespace
{

/// B7: a slow box (a 0.30 x 0.20 m car) moves along the own lane of a 12 m straight ahead of the
/// rover at speed v, its rear starting 2.0 m before the rover's front, with lane borrowing on and
/// the oncoming lane free: does the rover keep behind it without contact, what gap does it keep
/// (base_link to the box's rear), does it start a pass, does it take the wait point.
void followMovingBox(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config, double v,
  const std::vector<unsigned> & seeds)
{
  int touching = 0, passes = 0, waits = 0, runs = 0, finished = 0;
  double gap_min = 1e9;
  for (const double period : kPeriods) {
    for (const unsigned seed : seeds) {
      Scenario sc = straight(12.0);
      sc.t_max = 80.0;
      World w;
      const double x0 = 0.237 + 2.0 + 0.15;
      w.boxes = {obstacles::box(x0, 0.0, 0.0, 0.3, 0.2)};
      w.moving_index = 0;
      w.moving = [x0, v](double t) {return obstacles::box(x0 + v * t, 0.0, 0.0, 0.3, 0.2);};
      const Pass p = drive(sc, withBorrow(config(seed, period), {}), w);
      ++runs;
      touching += touches(p) ? 1 : 0;
      passes += p.borrow_starts > 0 ? 1 : 0;
      waits += p.wait_cycles > 0 ? 1 : 0;
      finished += p.r.finished ? 1 : 0;
      gap_min = std::min(gap_min, p.min_follow_gap);
      std::printf("[%s moving box %.3f m/s] %s %s | borrows %d/%d, given up %d, wait taken %d (%d "
        "cycles) | smallest gap base_link to the box's rear %.3f m | body %s, footprint %s (%d "
        "hits) | corners %+.3f .. %+.3f m | end s %.2f\n", tag.c_str(), v,
        periodLabel(period, seed).c_str(), p.r.finished ? "goal" : "STOP", p.borrow_starts,
        p.backs, p.given_up, p.wait_taken, p.wait_cycles, p.min_follow_gap,
        clearanceText(p.min_body_clearance).c_str(), clearanceText(p.min_fp_clearance).c_str(),
        p.fp_hits, p.min_corner, p.max_corner, p.end_s);
      SCOPED_TRACE(tag + " " + periodLabel(period, seed));
      EXPECT_FALSE(touches(p));
      EXPECT_FALSE(offRoad(p));
      expectSafeCommands(p);
    }
  }
  std::printf("[%s moving box %.3f m/s] %d runs: %d reach the goal, %d start a pass, %d take the "
    "wait point, %d touching; smallest gap base_link to the box's rear %.3f m\n", tag.c_str(), v,
    runs, finished, passes, waits, touching, gap_min);
}

}  // namespace

// B7: a box moving ahead in the lane at 0.055 m/s (the brief's speed) at the rover's settings.
TEST(LaneBorrowWait, SlowBoxAheadIsFollowedOrPassed)
{
  followMovingBox("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    0.055, {1u, 2u, 3u});
}

// By hand: why a run at the wait point does not pass once the oncoming box has gone (WAIT_CASE,
// WAIT_PERIOD, WAIT_SEED, WAIT_CAMERA): 3 s after the box went, a plan with the oncoming lane
// allowed from the rover's state, and its counts.
TEST(LaneBorrowWait, DISABLED_WhyNoPassFromTheWaitPoint)
{
  const auto c = waitCases()[std::getenv("WAIT_CASE") ? std::atoi(std::getenv("WAIT_CASE")) : 2];
  const double period = std::getenv("WAIT_PERIOD") ? std::atof(std::getenv("WAIT_PERIOD")) : 0.025;
  const unsigned seed = std::getenv("WAIT_SEED") ? std::atoi(std::getenv("WAIT_SEED")) : 1;
  const bool camera = std::getenv("WAIT_CAMERA") != nullptr;
  World w = camera ? cameraWorld({c.own, c.oncoming}, true) : World();
  if (!camera) {
    w.boxes = {c.own, c.oncoming};
  }
  w.remove_on_wait = {c.oncoming};
  w.remove_after_wait_s = 5.0;
  double t_said = -1.0;
  Scenario sc = c.sc;
  sc.t_max = c.s_near / 0.30 + 40.0;
  w.inspect = [&](double t, const Pose2 & p, const FrenetPursuit & ctrl,
      const camera::CameraModel * cam) {
      if (!ctrl.hasTrajectory() || t < t_said) {
        return;
      }
      t_said = t + 3.0;
      const auto & ref = ctrl.reference();
      const auto pr = ref.project(p.x, p.y, ref.sMin(), ref.sMax());
      FrenetPlanner planner(ctrl.params().planner);
      FrenetState st;
      st.s = pr.s;
      st.d = pr.d;
      st.v = 0.0;
      PlanStats ps;
      const CollisionFn col = [&](double x, double y, double yaw) {
          return cam ? cam->costmap().footprintHits(x, y, yaw) : false;
        };
      const obstacles::Footprint band = obstacles::footprint(ctrl.params().borrow.pass_clearance_m);
      const CollisionFn inb = [&](double x, double y, double yaw) {
          return cam ? cam->costmap().footprintHits(x, y, yaw, band) : false;
        };
      const Trajectory tr = planner.plan(ref, st, ctrl.params().planner.speed.v_max, ref.length(),
          col, &ps, &ctrl.corridor(), true, inb);
      if (cam && t > 15.0) {
        std::string cells;
        for (int i = -40; i <= 40; ++i) {
          for (int j = -40; j <= 40; ++j) {
            const double cx = c.own.cx + 0.05 * i, cy = c.own.cy + 0.05 * j;
            if (cam->costmap().lethal(static_cast<int>(std::floor(cx / 0.05)),
              static_cast<int>(std::floor(cy / 0.05))))
            {
              char b[48];
              std::snprintf(b, sizeof(b), " (%.3f, %.3f)", cx, cy);
              cells += b;
            }
          }
        }
        std::printf("[why] lethal cells near the own box (%.2f, %.2f):%s\n", c.own.cx, c.own.cy,
          cells.c_str());
      }
      std::printf("[why] t %.1f s %.3f d %+.3f: %s d_end %+.2f | %d/%d feasible of %d, corridor %d, "
        "move-out share %d, move-out band %d, own offsets only %d, blocked %d at %.2f\n", t, pr.s,
        pr.d, tr.valid ? "plan" : "none", tr.d_end, ps.feasible, ps.evaluated, ps.candidates,
        ps.corridor_rejections, ps.move_out_rejections, ps.move_out_band_refusals,
        ps.own_offsets_only, ps.own_lane_blocked, ps.first_contact_s);
    };
  const Pass p = drive(sc, withBorrow(measuredPlant(seed, period), c.zones), w, c.s_far);
  printWaitRun("[why] " + c.name + " " + periodLabel(period, seed), p, c.s_near);
}

// By hand: the gap (WAIT_GAP_FROM, WAIT_GAP_TO).
TEST(LaneBorrowWait, DISABLED_WaitGapSweep)
{
  waitGapSweep("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);});
}

// ------------------------------------------------------------------------------------------------
// D19: the wait holds. (A) The rover never drives past a wait point without a confirmed pass or a
// free lane: the approach is capped at the wait point while the block is not confirmed, and what
// is known about the block outlives the path. (B) Waiting counts as progress for Nav2, up to a
// limit (borrow.wait_limit_s), then the goal ends with the reason, the rover standing.

namespace
{

/// Lane borrowing without D19 (the cap off, nothing taken over by a new path, no wait limit): the
/// controller of D18 alone, for the comparisons.
SimConfig withoutHold(SimConfig c)
{
  c.controller.borrow.cap_unconfirmed_approach = false;
  c.controller.borrow.block_memory_s = -1.0;   // a known block is never taken over
  c.controller.borrow.wait_limit_s = 0.0;
  return c;
}

enum class HoldMode
{
  kProgressCheck,   ///< Nav2's progress check around the controller (bct1's chain); the oncoming
                    ///< box goes 20 s after the first stop at the wait point
  kRestart,         ///< the route sent again 3 s into the wait, after the server's reset and the
                    ///< recovery's 5 s; the oncoming box goes 12 s after the first stop
  kRestartNoReset,  ///< the route sent again 3 s into the wait without a reset (a goal sent
                    ///< again); the oncoming box goes 12 s after the first stop
  kLimit,           ///< nothing goes; Nav2's progress check; the wait limit 20 s
};

const char * holdModeName(HoldMode m)
{
  switch (m) {
    case HoldMode::kProgressCheck: return "progress check, oncoming box goes after 20 s";
    case HoldMode::kRestart: return "path again after reset + 5 s, oncoming box goes after 12 s";
    case HoldMode::kRestartNoReset: return "path again without reset, oncoming box goes after 12 s";
    case HoldMode::kLimit: return "nothing goes, progress check, wait limit 20 s";
  }
  return "?";
}

constexpr double kTestWaitLimit = 20.0;

void printHoldRun(const std::string & label, const Pass & p)
{
  std::string fails;
  for (const double t : p.progress_failures) {
    fails += " " + num(t - p.t_first_wait_stop, "%+.1f");
  }
  std::printf("%-70s %s | first wait stop %s s | progress failures %zu (s after the first stop:%s) "
    "| new paths %d, known block taken over %d, dropped %d | capped cycles %d | past the wait "
    "point %s m | removed %s s after, borrow start %s s after, %s m from the wait point | borrows "
    "%d/%d | goal ended %s, wait limit at %s s after the first stop | waited up to %.1f s, not "
    "counted %d | creep %.4f m, corners %+.3f .. %+.3f m | body %s, footprint %s (%d hits)\n",
    label.c_str(), p.r.finished ? "goal" : "STOP", num(p.t_first_wait_stop, "%.1f").c_str(),
    p.progress_failures.size(), fails.c_str(), p.new_paths, p.known_applied, p.known_dropped,
    p.capped_cycles,
    num(std::isnan(p.wait_s_true) ? kNaN : p.max_s_before_pass - p.wait_s_true, "%+.3f").c_str(),
    num(p.t_removed - p.t_first_wait_stop, "%.1f").c_str(),
    num(p.t_borrow_start - p.t_first_wait_stop, "%.1f").c_str(),
    num(p.s_true_borrow_start - p.wait_s_true, "%+.3f").c_str(), p.borrow_starts, p.backs,
    p.goal_ended ? "yes" : "no", num(p.t_wait_limit - p.t_first_wait_stop, "%.1f").c_str(),
    p.max_waiting_s, p.wait_not_counted, p.wait_creep_m, p.min_corner, p.max_corner,
    clearanceText(p.min_body_clearance).c_str(), clearanceText(p.min_fp_clearance).c_str(),
    p.fp_hits);
}

struct HoldTally
{
  int runs{0};
  int ok{0};
  int failures{0};      ///< runs with a progress failure
  int passed{0};
  double past_max{-1e9};
  double start_off_max{0.0};
};

/// Both lanes blocked (waitCases: straight, forward and backward half circle), every period and
/// seed, in one of the modes; rules: D19 on (the settings' own) or off (withoutHold, Nav2's own
/// progress check: the baseline). Checks the gates with D19 on; returns the tallies per case.
std::vector<HoldTally> holdRuns(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  const std::vector<unsigned> & seeds, HoldMode mode, bool rules = true)
{
  std::vector<HoldTally> out;
  for (const auto & c : waitCases()) {
    HoldTally tally;
    for (const double period : kPeriods) {
      for (const unsigned seed : seeds) {
        SimConfig cfg = withBorrow(config(seed, period), c.zones);
        if (!rules) {
          cfg = withoutHold(cfg);
        }
        if (mode == HoldMode::kLimit && rules) {
          cfg.controller.borrow.wait_limit_s = kTestWaitLimit;
        }
        World w;
        w.boxes = {c.own, c.oncoming};
        w.wait_counts_as_progress = rules;
        if (mode != HoldMode::kLimit) {
          w.remove_on_wait = {c.oncoming};
          w.remove_after_first_stop_s = mode == HoldMode::kProgressCheck ? 20.0 : 12.0;
        }
        w.nav2_progress = mode == HoldMode::kProgressCheck || mode == HoldMode::kLimit;
        if (mode == HoldMode::kRestart || mode == HoldMode::kRestartNoReset) {
          w.restart_after_wait_s = 3.0;
          w.restart_with_reset = mode == HoldMode::kRestart;
          w.restart_pause_s = 5.0;
        }
        Scenario sc = c.sc;
        sc.t_max = c.s_near / 0.30 + 60.0;
        const Pass p = drive(sc, cfg, w, c.s_far);
        const std::string pl = periodLabel(period, seed);
        printHoldRun("[" + tag + (rules ? " D19" : " before D19") + ", " + holdModeName(mode) +
          "] " + c.name + " " + pl, p);
        ++tally.runs;
        const bool passed = p.r.finished && p.borrow_starts >= 1 && p.borrow_starts == p.backs &&
          !touches(p) && !offRoad(p);
        const double past = std::isnan(p.wait_s_true) ? kNaN : p.max_s_before_pass - p.wait_s_true;
        tally.passed += passed ? 1 : 0;
        tally.failures += p.progress_failures.empty() ? 0 : 1;
        if (!std::isnan(past)) {
          tally.past_max = std::max(tally.past_max, past);
        }
        if (!std::isnan(p.s_true_borrow_start) && !std::isnan(p.wait_s_true)) {
          tally.start_off_max = std::max(tally.start_off_max,
              std::fabs(p.s_true_borrow_start - p.wait_s_true));
        }
        bool ok = false;
        const bool at_wait_point = !std::isnan(past) && past < 0.02;
        if (!rules) {
          ok = true;   // the baseline: printed, not judged
        } else if (mode == HoldMode::kLimit) {
          const double ended_after = p.t_wait_limit - p.t_first_wait_stop;
          ok = p.progress_failures.empty() && p.goal_ended && !p.r.finished &&
            p.borrow_starts == 0 && ended_after >= kTestWaitLimit - 1e-6 &&
            ended_after <= kTestWaitLimit + 0.5 && p.wait_creep_m < 0.005 &&
            p.wait_not_counted == 0 && p.max_corner <= kCentreLineFace && !touches(p);
        } else {
          ok = passed && at_wait_point && p.progress_failures.empty() &&
            p.t_borrow_start > p.t_removed &&
            std::fabs(p.s_true_borrow_start - p.wait_s_true) < 0.02 &&
            p.max_corner_waiting <= kCentreLineFace && p.wait_not_counted == 0;
          if (mode == HoldMode::kRestart || mode == HoldMode::kRestartNoReset) {
            ok = ok && p.new_paths == 1 && p.known_applied == 1 && p.known_dropped == 0;
          }
        }
        tally.ok += ok ? 1 : 0;
        SCOPED_TRACE(tag + " " + c.name + " " + pl);
        if (rules) {
          EXPECT_TRUE(ok);
        }
        EXPECT_FALSE(touches(p));
        EXPECT_FALSE(offRoad(p));
        expectSafeCommands(p);
      }
    }
    std::printf("[%s %s, %s] %s: %d of %d as required, %d passed, %d with a progress failure | "
      "past the wait point up to %+.3f m | pass started up to %.3f m from the wait point\n",
      tag.c_str(), rules ? "D19" : "before D19", holdModeName(mode), c.name.c_str(), tally.ok,
      tally.runs, tally.passed, tally.failures, tally.past_max, tally.start_off_max);
    out.push_back(tally);
  }
  return out;
}

/// A controller that has waited 3 s before both boxes on the straight (the rover standing at x 3.0,
/// 0.76 m before the wait point), for the direct tests of what a new path takes over.
struct WaitingController
{
  std::unique_ptr<FrenetPursuit> ctrl;
  obstacles::Grid grid{-6.0, -6.0, 18.0, 6.0};
  CollisionFn collides;
  CollisionFn in_band;
  double t{0.0};
  StepResult last;
};

std::vector<Point2> straightPoints(double x0, double x1, double y = 0.0)
{
  std::vector<Point2> p;
  const int n = static_cast<int>(std::round(std::fabs(x1 - x0) / 0.05));
  for (int i = 0; i <= n; ++i) {
    p.push_back({x0 + (x1 - x0) * i / n, y});
  }
  return p;
}

void makeWaiting(WaitingController & w, double x_rover = 3.0)
{
  const SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
  w.ctrl = std::make_unique<FrenetPursuit>(cfg.controller);
  w.grid.add(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
  w.grid.add(obstacles::box(5.0, 0.4, 0.0, 0.2, 0.2));
  const obstacles::Grid * g = &w.grid;
  w.collides = [g](double x, double y, double yaw) {return g->footprintHits(x, y, yaw);};
  const obstacles::Footprint band = obstacles::footprint(cfg.controller.borrow.pass_clearance_m);
  w.in_band = [g, band](double x, double y, double yaw) {return g->footprintHits(x, y, yaw, band);};
  ASSERT_TRUE(w.ctrl->setPath(straightPoints(0.0, 10.0)).empty());
  for (int i = 0; i < 30; ++i) {
    w.last = w.ctrl->step({x_rover, 0.0, 0.0}, 0.0, 0.0, w.collides, w.t, w.in_band);
    w.t += 0.1;
  }
}

}  // namespace

// The central case (bct1's chain), at the rover's settings: both lanes blocked, Nav2's progress
// check around the controller (0.5 m in 10 s). With D19 the wait counts as progress (no failure),
// and the pass starts from the wait point once the oncoming box has gone (20 s after the stop).
// Before D19 (the baseline, printed): Nav2's check ends the wait about 10 s after the stop.
TEST(LaneBorrowWaitHold, WaitCountsAsProgressAndThePassStartsFromTheWaitPoint)
{
  const auto rover = [](unsigned seed, double period) {return measuredPlant(seed, period);};
  holdRuns("rover", rover, {1u, 2u, 3u}, HoldMode::kProgressCheck);
  const auto before = holdRuns("rover", rover, {1u, 2u, 3u}, HoldMode::kProgressCheck, false);
  for (const auto & t : before) {
    EXPECT_EQ(t.failures, t.runs);   // Nav2's check ended every wait before D19
  }
}

// A path sent again in the middle of the wait (after the controller server's reset and the lane
// tree's 5 s, as after any failure; and without a reset, as a goal sent again): the new path takes
// the known block over, the rover never drives past the wait point, and the pass starts from there
// once the oncoming box has gone. Before D19 (printed): the wait is forgotten with the path.
TEST(LaneBorrowWaitHold, PathSentAgainKeepsTheWait)
{
  const auto rover = [](unsigned seed, double period) {return measuredPlant(seed, period);};
  holdRuns("rover", rover, {1u, 2u, 3u}, HoldMode::kRestart);
  holdRuns("rover", rover, {1u, 2u, 3u}, HoldMode::kRestartNoReset);
  holdRuns("rover", rover, {1u, 2u, 3u}, HoldMode::kRestart, false);
}

// The wait limit (here 20 s): the wait counts as progress until then, and then the goal ends with
// the rover standing at the wait point, never moved out.
TEST(LaneBorrowWaitHold, WaitEndsAtTheLimitWithTheRoverStanding)
{
  holdRuns("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    {1u, 2u, 3u}, HoldMode::kLimit);
}

// What a new path takes over (direct, the controller standing before both boxes on the straight
// after 3 s of plans): the same place on a path that starts elsewhere, also after reset(); not on
// the oncoming lane's path, nor on the same line driven the other way, nor when it is older than
// block_memory_s, nor behind the rover; nothing after forgetKnownBlock().
TEST(LaneBorrowWaitHold, KnownBlockIsTakenOverOrDropped)
{
  {
    WaitingController w;
    makeWaiting(w);
    ASSERT_TRUE(w.ctrl->hasKnownBlock());
    ASSERT_TRUE(w.last.own_lane_blocked || w.last.wait_point);
    const double x_wait_before = w.ctrl->reference().at(w.last.s_wait).x;
    ASSERT_TRUE(w.ctrl->setPath(straightPoints(2.5, 10.0)).empty());
    const StepResult r = w.ctrl->step({3.0, 0.0, 0.0}, 0.0, 0.0, w.collides, w.t, w.in_band);
    const double x_wait = w.ctrl->reference().at(r.s_wait).x;
    std::printf("[known] same place: applied %d dropped %d at s %.3f (age %.2f s), wait point %d at "
      "x %.3f (before: x %.3f on the old path), blocked for %.2f s, confirmed %d\n",
      r.known_block_applied, r.known_block_dropped, r.known_block_s, r.known_block_age_s,
      r.wait_point, x_wait, x_wait_before, r.blocked_total_s, r.borrow_confirmed);
    EXPECT_TRUE(r.known_block_applied);
    EXPECT_TRUE(r.wait_point);
    EXPECT_NEAR(x_wait, x_wait_before, 0.01);
    EXPECT_GT(r.blocked_total_s, 2.9);
    EXPECT_TRUE(r.borrow_confirmed);   // confirmed before: confirmed at once
  }
  {
    WaitingController w;
    makeWaiting(w);
    w.ctrl->reset();   // the controller server after a goal
    EXPECT_TRUE(w.ctrl->hasKnownBlock());
    ASSERT_TRUE(w.ctrl->setPath(straightPoints(0.0, 10.0)).empty());
    const StepResult r = w.ctrl->step({3.0, 0.0, 0.0}, 0.0, 0.0, w.collides, w.t + 5.0, w.in_band);
    EXPECT_TRUE(r.known_block_applied);
    EXPECT_TRUE(r.wait_point);
  }
  {
    // The oncoming lane's path (the box's place 0.40 m beside it), the rover on it heading back.
    WaitingController w;
    makeWaiting(w);
    ASSERT_TRUE(w.ctrl->setPath(straightPoints(10.0, 0.0, 0.4)).empty());
    const StepResult r = w.ctrl->step({8.0, 0.4, M_PI}, 0.0, 0.0, w.collides, w.t, w.in_band);
    EXPECT_EQ(r.status, StepStatus::kOk);
    EXPECT_FALSE(r.known_block_applied);
    EXPECT_TRUE(r.known_block_dropped);
  }
  {
    // The same line driven the other way.
    WaitingController w;
    makeWaiting(w);
    ASSERT_TRUE(w.ctrl->setPath(straightPoints(10.0, 0.0, 0.0)).empty());
    const StepResult r = w.ctrl->step({8.0, 0.0, M_PI}, 0.0, 0.0, w.collides, w.t, w.in_band);
    EXPECT_EQ(r.status, StepStatus::kOk);
    EXPECT_TRUE(r.known_block_dropped);
  }
  {
    // Too old.
    WaitingController w;
    makeWaiting(w);
    const double memory = w.ctrl->params().borrow.block_memory_s;
    ASSERT_TRUE(w.ctrl->setPath(straightPoints(2.5, 10.0)).empty());
    const StepResult r = w.ctrl->step({3.0, 0.0, 0.0}, 0.0, 0.0, w.collides,
        w.t + memory + 0.5, w.in_band);
    EXPECT_TRUE(r.known_block_dropped);
    EXPECT_FALSE(r.known_block_applied);
  }
  {
    // Behind the rover (a new path: the same path again is no new path).
    WaitingController w;
    makeWaiting(w);
    ASSERT_TRUE(w.ctrl->setPath(straightPoints(0.5, 10.0)).empty());
    const StepResult r = w.ctrl->step({5.6, 0.0, 0.0}, 0.0, 0.0, CollisionFn(), w.t, w.in_band);
    EXPECT_TRUE(r.known_block_dropped);
  }
  {
    WaitingController w;
    makeWaiting(w);
    w.ctrl->forgetKnownBlock();
    EXPECT_FALSE(w.ctrl->hasKnownBlock());
    ASSERT_TRUE(w.ctrl->setPath(straightPoints(2.5, 10.0)).empty());
    const StepResult r = w.ctrl->step({3.0, 0.0, 0.0}, 0.0, 0.0, w.collides, w.t, w.in_band);
    EXPECT_FALSE(r.known_block_applied);
    EXPECT_FALSE(r.known_block_dropped);
  }
}

// Before the confirmation, with a pass possible (only the own lane blocked), the approach stops at
// the wait point (D19 (A)), not at the stop of version 1; with the cap off at version 1's stop.
TEST(LaneBorrowWaitHold, ApproachIsCappedAtTheWaitPointUntilConfirmed)
{
  for (const bool cap : {true, false}) {
    SimConfig cfg = withBorrow(measuredPlant(1, 0.1), {});
    cfg.controller.borrow.cap_unconfirmed_approach = cap;
    FrenetPursuit ctrl(cfg.controller);
    obstacles::Grid grid(-6.0, -6.0, 18.0, 6.0);
    grid.add(obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2));
    const CollisionFn col = [&grid](double x, double y, double yaw) {
        return grid.footprintHits(x, y, yaw);
      };
    const obstacles::Footprint band = obstacles::footprint(cfg.controller.borrow.pass_clearance_m);
    const CollisionFn inb = [&grid, band](double x, double y, double yaw) {
        return grid.footprintHits(x, y, yaw, band);
      };
    ASSERT_TRUE(ctrl.setPath(straightPoints(0.0, 10.0)).empty());
    const StepResult r = ctrl.step({2.7, 0.0, 0.0}, 0.3, 0.0, col, 0.0, inb);
    const double s_stop = ctrl.trajectory().profile.sStop();
    std::printf("[cap] %s: blocked %d, probe %d, capped %d, wait point %d, stop at s %.3f (contact "
      "%.3f)\n", cap ? "on" : "off", r.own_lane_blocked, r.wait_probe, r.approach_capped,
      r.wait_point, s_stop, ctrl.trajectory().s_collision);
    EXPECT_TRUE(r.own_lane_blocked);
    EXPECT_TRUE(r.wait_probe);
    EXPECT_FALSE(r.wait_point);   // a pass is possible: no wait
    EXPECT_EQ(r.approach_capped, cap);
    // The contact: base_link 0.287 m (the padded front) before the box's cells at 4.9.
    if (cap) {
      EXPECT_NEAR(s_stop, 4.9 - 0.287 - cfg.controller.borrow.wait_gap_m, 0.03);
    } else {
      EXPECT_NEAR(s_stop, 4.9 - 0.287 - cfg.controller.planner.obstacle_stop_margin_m, 0.06);
    }
  }
}

namespace
{

/// The cases D19 must not change, D19 against the controller without it (withoutHold), one line
/// each: late boxes on the straight (gaps gap_from..gap_to every 0.10 m), a box that crosses the
/// lane and leaves it, a goal before the wait point; the slow boxes of B7 are their own tests.
void unchangedCases(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  double gap_from, double gap_to, const std::vector<unsigned> & seeds)
{
  // Late boxes.
  Scenario sc = straight(10.0);
  sc.t_max = 40.0;
  int same = 0, differ = 0, runs = 0;
  for (double gap = gap_from; gap <= gap_to + 1e-9; gap += 0.10) {
    for (const double period : kPeriods) {
      for (const unsigned seed : seeds) {
        World world;
        world.late_box = obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2);
        world.appear_at_s = 4.9 - gap;
        const SimConfig on = withBorrow(config(seed, period), {});
        const Pass a = drive(sc, on, world, 5.1);
        const Pass b = drive(sc, withoutHold(on), world, 5.1);
        const auto outcome = [](const Pass & p) {
            return p.r.finished ? (p.borrow_starts > 0 ? "pass" : "goal") :
                   (p.borrow_starts > 0 ? "stop after a borrow start" : "stop");
          };
        // The same outcome; a stop at the same place (a pass ends at the path's end, within the stop
        // error).
        const bool eq = std::string(outcome(a)) == outcome(b) &&
          (a.r.finished || std::fabs(a.end_s - b.end_s) < 0.005);
        ++runs;
        (eq ? same : differ) += 1;
        std::printf("[%s unchanged late box %.2f m] %s: D19 %s end s %.3f (capped %d, wait %d) | "
          "before %s end s %.3f | %s\n", tag.c_str(), gap, periodLabel(period, seed).c_str(),
          outcome(a), a.end_s, a.capped_cycles, a.wait_cycles, outcome(b), b.end_s,
          eq ? "same" : "DIFFERS");
        SCOPED_TRACE(tag + " late box " + num(gap) + " " + periodLabel(period, seed));
        // Never worse: a run that passed before D19 passes with it.
        if (b.r.finished) {
          EXPECT_TRUE(a.r.finished);
        }
        EXPECT_FALSE(offRoad(a));
        if (!touches(b)) {
          EXPECT_FALSE(touches(a));
        }
        expectSafeCommands(a);
      }
    }
  }
  std::printf("[%s unchanged late boxes] %d runs: %d the same, %d differ\n", tag.c_str(), runs,
    same, differ);
  // A box that crosses the own lane from the right at 0.3 m/s 2.0 m ahead (a walker), and leaves
  // it on the left into the oncoming lane and beyond.
  for (const double period : kPeriods) {
    for (const unsigned seed : seeds) {
      World world;
      const double x0 = 3.0;
      world.boxes = {obstacles::box(x0, -1.0, 0.0, 0.2, 0.2)};
      world.moving_index = 0;
      world.moving = [x0](double t) {
          return obstacles::box(x0, -1.0 + 0.3 * std::max(0.0, t - 2.0), 0.0, 0.2, 0.2);
        };
      const SimConfig on = withBorrow(config(seed, period), {});
      const Pass a = drive(sc, on, world);
      const Pass b = drive(sc, withoutHold(on), world);
      std::printf("[%s unchanged crossing box] %s: D19 %s in %.1f s, capped %d, borrows %d, body %s "
        "| before %s in %.1f s, borrows %d, body %s\n", tag.c_str(),
        periodLabel(period, seed).c_str(), a.r.finished ? "goal" : "STOP", a.r.drive_time,
        a.capped_cycles, a.borrow_starts, clearanceText(a.min_body_clearance).c_str(),
        b.r.finished ? "goal" : "STOP", b.r.drive_time, b.borrow_starts,
        clearanceText(b.min_body_clearance).c_str());
      SCOPED_TRACE(tag + " crossing box " + periodLabel(period, seed));
      EXPECT_TRUE(a.r.finished);
      EXPECT_FALSE(touches(a));
      EXPECT_FALSE(offRoad(a));
      expectSafeCommands(a);
    }
  }
  // A goal before the wait point: the path ends 0.3 m before where the wait point of the two boxes
  // would be (beyond the path's end the boxes are not on it): the goal as without the boxes.
  for (const double period : kPeriods) {
    for (const unsigned seed : seeds) {
      Scenario g = straight(4.9 - 0.287 - 0.85 - 0.3);
      g.t_max = 40.0;
      World world;
      world.boxes = {obstacles::box(5.0, 0.0, 0.0, 0.2, 0.2), obstacles::box(5.0, 0.4, 0.0, 0.2, 0.2)};
      const SimConfig on = withBorrow(config(seed, period), {});
      const Pass a = drive(g, on, world);
      const Pass b = drive(g, withoutHold(on), World{});
      std::printf("[%s unchanged goal before the wait point] %s: D19 %s stop %+.1f cm, capped %d "
        "| no boxes %s stop %+.1f cm\n", tag.c_str(), periodLabel(period, seed).c_str(),
        a.r.finished ? "goal" : "STOP", 100 * a.r.stop_along, a.capped_cycles,
        b.r.finished ? "goal" : "STOP", 100 * b.r.stop_along);
      SCOPED_TRACE(tag + " goal before the wait point " + periodLabel(period, seed));
      EXPECT_TRUE(a.r.finished);
      EXPECT_EQ(a.capped_cycles, 0);
      EXPECT_NEAR(a.r.stop_along, b.r.stop_along, 0.01);
    }
  }
}

}  // namespace

// The cases D19 must not change (rover settings), against the controller without D19.
TEST(LaneBorrowWaitHold, CasesThatMustNotChange)
{
  unchangedCases("rover", [](unsigned seed, double period) {return measuredPlant(seed, period);},
    0.50, 2.00, {1u, 2u});
}

namespace
{

/// The simulator's both_lanes_blocked_then_clear in the model's hall (the course's top straight
/// after J2 is the model's loop/F4 straight, x from 0.1 down to -2.5 at y 2.2, the oncoming lane at
/// y 1.8): from the start of loop/F0 through J1's left turn, the cross road and J2's left turn onto
/// the top straight; 0.20 m boxes side by side at x -2.02 (2.12 m after J2's split, as the
/// scenario's road s 15.8); the path ends at the middle of the west half circle (the scenario's
/// goal, course (-4.7, 0.0)).
struct BctCase
{
  Scenario sc;
  obstacles::Rect own;
  obstacles::Rect oncoming;
  double s_near;
  double s_far;
};

BctCase bctCase()
{
  BctCase c;
  c.sc.name = "both lanes blocked then clear";
  c.sc.route = hall::route({"loop/F0", "J1/through_left", "cross/F0", "J2/side_left", "loop/F4"});
  const auto full = hall::routePath(c.sc.route);
  std::size_t end = 0;
  double best = 1e18;
  for (std::size_t i = 0; i < full.size(); ++i) {
    const double d = std::hypot(full[i].x + 4.7, full[i].y);
    if (d < best) {
      best = d;
      end = i;
    }
  }
  c.sc.path.assign(full.begin(), full.begin() + static_cast<long>(end) + 1);
  c.sc.t_max = 90.0;
  c.own = obstacles::box(-2.02, 2.2, 0.0, 0.2, 0.2);
  c.oncoming = obstacles::box(-2.02, 1.8, 0.0, 0.2, 0.2);
  // Route s of the top straight's start (x 0.1): F0 2.6, J1's turn 1.7279, the cross road 2.2,
  // J2's turn 1.7279.
  const double s_top = 2.6 + 1.7279 + 2.2 + 1.7279;
  c.s_near = s_top + (0.1 - (-2.02 + 0.1));
  c.s_far = c.s_near + 0.2;
  return c;
}

struct LateStartTally
{
  int runs{0};
  int passed{0};
  int pass_within_1s{0};
  double start_max{0.0};
  double start_min{1e9};
  double cleared_max{0.0};
};

/// The oncoming box goes once the rover has stood 5 s at the wait point; per run: when its cells
/// left the controller's costmap, when the pass started, and what the plans between said.
LateStartTally latePassStart(
  const std::string & tag, const std::function<SimConfig(unsigned, double)> & config,
  const std::vector<unsigned> & seeds, bool clear_by_rays, bool view_rule, bool d19,
  double wait_s = kNaN)
{
  LateStartTally tally;
  const BctCase c = bctCase();
  for (const double period : kPeriods) {
    for (const unsigned seed : seeds) {
      SimConfig cfg = withBorrow(config(seed, period), hall::noBorrowZones());
      if (!d19) {
        cfg = withoutHold(cfg);
      }
      camera::CameraParams cp;
      cp.clear_by_rays = clear_by_rays;
      World w = cameraWorld({c.own, c.oncoming}, view_rule, cp);
      w.forget_instantly = !clear_by_rays;
      w.remove_on_wait = {c.oncoming};
      // By hand: how long it stands before the box goes (LATE_WAIT_S; the scenario's 5 s), and
      // whether rays that read +inf clear (LATE_INF_CLEARS=0: they do not, as Nav2's obstacle
      // layer drops them without inf_is_valid, for a scan with no wall in range behind the box).
      w.remove_after_wait_s = !std::isnan(wait_s) ? wait_s :
        (std::getenv("LATE_WAIT_S") ? std::atof(std::getenv("LATE_WAIT_S")) : 5.0);
      w.camera_params.inf_clears = !(std::getenv("LATE_INF_CLEARS") &&
        std::string(std::getenv("LATE_INF_CLEARS")) == "0");
      // And the view rule's memory (LATE_VIEW_MEMORY_S; the plugin's 150 s, 30 s before D19).
      if (std::getenv("LATE_VIEW_MEMORY_S")) {
        w.camera_params.view_memory_s = std::atof(std::getenv("LATE_VIEW_MEMORY_S"));
      }
      double t_cells_gone = kNaN;
      double s_first_wait = kNaN;
      double v_first_wait = kNaN;
      int plans_no_pass = 0;
      std::string first_no_pass;
      w.on_result_extra = [&](double t, const StepResult & r, const camera::CameraModel * cam,
          const Pass & so_far) {
          if (r.wait_taken && std::isnan(s_first_wait)) {
            s_first_wait = r.s;
            v_first_wait = r.v;
          }
          const double t_removed = so_far.t_removed;
          if (std::isnan(t_removed)) {
            return;
          }
          if (std::isnan(t_cells_gone) && cam != nullptr && !cam->costmap().anyLethalIn(c.oncoming)) {
            t_cells_gone = t;
          }
          if (so_far.borrow_starts == 0 && r.replan != ReplanReason::kNone && r.own_lane_blocked) {
            ++plans_no_pass;
            if (first_no_pass.empty() && !std::isnan(t_cells_gone)) {
              char b[220];
              std::snprintf(b, sizeof(b), "t+%.2f (cells gone): confirmed %d, %d/%d feasible, "
                "corridor %d, move-out share %d, move-out band %d, own offsets only %d",
                t - t_removed, r.borrow_confirmed, r.plan_stats.feasible, r.plan_stats.evaluated,
                r.plan_stats.corridor_rejections, r.plan_stats.move_out_rejections,
                r.plan_stats.move_out_band_refusals, r.plan_stats.own_offsets_only);
              first_no_pass = b;
            }
          }
        };
      Scenario sc = c.sc;
      sc.t_max = 60.0 + w.remove_after_wait_s;
      const Pass p = drive(sc, cfg, w, c.s_far);
      tally.cleared_max = std::max(tally.cleared_max, t_cells_gone - p.t_removed);
      const std::string pl = periodLabel(period, seed);
      const double start_after = p.t_borrow_start - p.t_removed;
      const bool passed = p.r.finished && p.borrow_starts >= 1 && p.borrow_starts == p.backs &&
        !touches(p) && !offRoad(p);
      ++tally.runs;
      tally.passed += passed ? 1 : 0;
      if (!std::isnan(start_after)) {
        tally.start_max = std::max(tally.start_max, start_after);
        tally.start_min = std::min(tally.start_min, start_after);
        tally.pass_within_1s += start_after <= 1.0 ? 1 : 0;
      }
      std::printf("[%s late start%s%s%s] %s: %s | wait taken first at gap %s m to the near face, "
        "v %s | stood at the wait point %s m before the face | removed at %s s, borrow start %s s "
        "after (%s m from the wait point), its cells left the costmap %s s after, view pending %d "
        "cycles, cleared %d | plans without a pass after the removal %d%s%s | borrows %d/%d | "
        "corners up to %+.3f m, body %s\n",
        tag.c_str(), clear_by_rays ? ", cleared by rays" : ", forgotten at once",
        view_rule ? ", view rule" : ", no view rule", d19 ? "" : ", before D19", pl.c_str(),
        p.r.finished ? "goal" : "STOP", num(gapTo(c.s_near, s_first_wait), "%.2f").c_str(),
        num(v_first_wait, "%.2f").c_str(),
        num(std::isnan(p.wait_s_true) ? kNaN : c.s_near - p.wait_s_true, "%.3f").c_str(),
        num(p.t_removed, "%.1f").c_str(), num(start_after, "%.2f").c_str(),
        num(p.s_true_borrow_start - p.wait_s_true, "%+.3f").c_str(),
        num(t_cells_gone - p.t_removed, "%.2f").c_str(), p.view_pending_cycles,
        p.view_cleared, plans_no_pass, first_no_pass.empty() ? "" : ", first with the cells gone: ",
        first_no_pass.c_str(), p.borrow_starts, p.backs, p.max_corner,
        clearanceText(p.min_body_clearance).c_str());
      SCOPED_TRACE(tag + " " + pl);
      EXPECT_FALSE(touches(p));
      EXPECT_FALSE(offRoad(p));
      expectSafeCommands(p);
    }
  }
  std::printf("[%s late start%s%s%s] %d runs: %d passed, %d started the pass within 1.0 s of the "
    "removal; start %.2f .. %.2f s after the removal; the box's cells gone up to %.2f s after\n",
    tag.c_str(),
    clear_by_rays ? ", cleared by rays" : ", forgotten at once",
    view_rule ? ", view rule" : ", no view rule", d19 ? "" : ", before D19", tally.runs,
    tally.passed, tally.pass_within_1s, tally.start_min > 1e8 ? kNaN : tally.start_min,
    tally.start_max, tally.cleared_max);
  return tally;
}

}  // namespace

// A wait longer than the view rule's memory was before (30 s) ends in a pass (the memory, 150 s,
// outlasts the wait limit, D19): the simulator's both_lanes_blocked_then_clear with the camera
// model clearing by rays and the view rule, the oncoming box taken away after 40 s at the wait
// point; every run passes from the wait point (with 30 s: 1 of 12, Findings 21 (d)).
TEST(LaneBorrowWaitHold, LongWaitEndsInAPassWithTheView)
{
  const auto t = latePassStart("rover", [](unsigned seed, double period) {
        return measuredPlant(seed, period);
      }, {1u, 2u, 3u}, true, true, true, 40.0);
  EXPECT_EQ(t.passed, t.runs);
  EXPECT_EQ(t.pass_within_1s, t.runs);
}

// Why a pass may start late after the oncoming lane clears (simulator run bct1: no pass in the
// 3.8 s from the oncoming box's removal to Nav2's progress failure), by hand: the scenario's
// geometry with the camera model, the oncoming box taken away after 5 s at the wait point; its
// cells forgotten at once (the model so far) or cleared by the camera's rays as Nav2's obstacle
// layer clears them; with and without the view rule; with D19 and before it (LATE_D19=0).
TEST(LaneBorrowWaitHold, DISABLED_LatePassStartAfterTheOncomingBoxGoes)
{
  const bool d19 = !(std::getenv("LATE_D19") && std::string(std::getenv("LATE_D19")) == "0");
  const auto rover = [](unsigned seed, double period) {return measuredPlant(seed, period);};
  for (const bool rays : {false, true}) {
    for (const bool view : {true, false}) {
      latePassStart("rover", rover, {1u, 2u, 3u}, rays, view, d19);
    }
  }
}

#ifdef NAV2_CONFIG_DIR
TEST_F(LaneBorrowSimSpeed, PassStartsFromTheWaitPoint)
{
  waitRuns("sim", simSpeed, {1u, 2u, 3u}, WaitMode::kOncomingRemoved);
  waitRuns("sim", simSpeed, {1u, 2u, 3u}, WaitMode::kOncomingRemoved, 0.0);
}

TEST_F(LaneBorrowSimSpeed, BothLanesBlockedStandsAtTheWaitPoint)
{
  waitRuns("sim", simSpeed, {1u, 2u, 3u}, WaitMode::kNothingRemoved);
}

TEST_F(LaneBorrowSimSpeed, OwnLaneClearsDrivesOn)
{
  waitRuns("sim", simSpeed, {1u, 2u, 3u}, WaitMode::kOwnRemoved);
}

TEST_F(LaneBorrowSimSpeed, DISABLED_PassStartsFromTheWaitPointWithTheCamera)
{
  waitRuns("sim camera D17", simSpeed, {1u, 2u, 3u}, WaitMode::kOncomingRemoved, kNaN, true, true);
}

// B7 at the simulator's profile: 0.055 m/s, and follow_slow_box's car speed 0.5 m/s.
TEST_F(LaneBorrowSimSpeed, SlowBoxAheadIsFollowedOrPassed)
{
  followMovingBox("sim", simSpeed, 0.055, {1u, 2u, 3u});
  followMovingBox("sim", simSpeed, 0.5, {1u, 2u, 3u});
}

TEST_F(LaneBorrowSimSpeed, DISABLED_WaitGapSweep)
{
  waitGapSweep("sim", simSpeed);
}

// D19 at the simulator's profile (the profile of bct1).
TEST_F(LaneBorrowSimSpeed, WaitCountsAsProgressAndThePassStartsFromTheWaitPoint)
{
  holdRuns("sim", simSpeed, {1u, 2u, 3u}, HoldMode::kProgressCheck);
  const auto before = holdRuns("sim", simSpeed, {1u, 2u, 3u}, HoldMode::kProgressCheck, false);
  for (const auto & t : before) {
    EXPECT_EQ(t.failures, t.runs);
  }
}

TEST_F(LaneBorrowSimSpeed, PathSentAgainKeepsTheWait)
{
  holdRuns("sim", simSpeed, {1u, 2u, 3u}, HoldMode::kRestart);
  holdRuns("sim", simSpeed, {1u, 2u, 3u}, HoldMode::kRestartNoReset);
  holdRuns("sim", simSpeed, {1u, 2u, 3u}, HoldMode::kRestart, false);
}

TEST_F(LaneBorrowSimSpeed, WaitEndsAtTheLimitWithTheRoverStanding)
{
  holdRuns("sim", simSpeed, {1u, 2u, 3u}, HoldMode::kLimit);
}

TEST_F(LaneBorrowSimSpeed, CasesThatMustNotChange)
{
  unchangedCases("sim", simSpeed, 0.50, 2.50, {1u, 2u});
}

TEST_F(LaneBorrowSimSpeed, LongWaitEndsInAPassWithTheView)
{
  const auto t = latePassStart("sim", simSpeed, {1u, 2u, 3u}, true, true, true, 40.0);
  EXPECT_EQ(t.passed, t.runs);
  EXPECT_EQ(t.pass_within_1s, t.runs);
}

TEST_F(LaneBorrowSimSpeed, DISABLED_LatePassStartAfterTheOncomingBoxGoes)
{
  const bool d19 = !(std::getenv("LATE_D19") && std::string(std::getenv("LATE_D19")) == "0");
  for (const bool rays : {false, true}) {
    for (const bool view : {true, false}) {
      latePassStart("sim", simSpeed, {1u, 2u, 3u}, rays, view, d19);
    }
  }
}
#endif  // NAV2_CONFIG_DIR

#endif  // NAV2_CONFIG_DIR

namespace
{

/// Distance from a point to an oriented rectangle, 0 inside it.
double pointRectDistance(const Point2 & q, const obstacles::Rect & r)
{
  const double c = std::cos(r.yaw);
  const double s = std::sin(r.yaw);
  const double lx = c * (q.x - r.cx) + s * (q.y - r.cy);
  const double ly = -s * (q.x - r.cx) + c * (q.y - r.cy);
  const double dx = std::max(std::fabs(lx) - r.hl, 0.0);
  const double dy = std::max(std::fabs(ly) - r.hw, 0.0);
  return std::hypot(dx, dy);
}

}  // namespace

// How far the footprint can cut into a cell between two check poses 0.05 m apart (the circle's
// 1.4 mm before): the largest distance of a footprint vertex, moving with the rover along a path
// of constant curvature, from the two footprints at the check poses either side of it (the
// vertices sweep the outermost points). Curvatures from the straight to the planner's limit.
double footprintCutAt(double k, double step = 0.05, double extra = 0.0)
{
  const obstacles::Footprint f = obstacles::footprint(extra);
  double worst = 0.0;
  {
    const auto pose = [k](double s) {
        if (k == 0.0) {
          return Pose2{s, 0.0, 0.0};
        }
        return Pose2{std::sin(k * s) / k, (1.0 - std::cos(k * s)) / k, k * s};
      };
    const obstacles::Rect r0 = obstacles::footprintRect(pose(0.0), f);
    const obstacles::Rect r1 = obstacles::footprintRect(pose(step), f);
    for (int i = 1; i < 100; ++i) {
      const Pose2 p = pose(step * i / 100.0);
      for (const auto & v : obstacles::footprintVertices(p.x, p.y, p.yaw, f)) {
        worst = std::max(worst, std::min(pointRectDistance(v, r0), pointRectDistance(v, r1)));
      }
    }
  }
  return worst;
}

double footprintCut(double step = 0.05, double extra = 0.0)
{
  const double kmax = PlannerParams{}.max_curvature;
  double worst = 0.0;
  for (const double k : {0.0, 1.0 / 2.2, 1.0 / 1.8, 0.5 * kmax, 0.8 * kmax, kmax}) {
    worst = std::max(worst, footprintCutAt(k, step, extra));
  }
  return worst;
}

// The default pass_clearance_m by the lead's rule for the footprint (2026-12-11): a held pass must
// survive the obstacle's picture growing by one costmap cell, so the band is one cell (0.05 m) +
// the largest tracking error during a pass in the closed loop + what the footprint can cut between
// two check poses, rounded up to a full centimetre. The tracking error is the footprint's (its
// vertices across the held trajectory, which includes base_link's offset and the heading error);
// base_link's alone is printed beside it. Its own test suite, defined last, so it runs after the
// pass tests of both suites (skipped alone).
TEST(LaneBorrowClearance, DefaultClearanceCoversTheTrackingError)
{
  if (passTrackingError().empty()) {
    GTEST_SKIP() << "no pass test ran before";
  }
  // The band is what the plan checks at the poses: what it can cut between two of them.
  const double cut = footprintCut(0.05, kClearance);
  const double cell = 0.05;
  for (const double k : {0.0, 1.0 / 2.2, 1.0 / 1.8, 1.0, 0.8 / 0.45, 1.0 / 0.45}) {
    std::printf("[clearance] cut between check poses 0.05 m apart at curvature %.2f 1/m: %.2f mm "
      "(the footprint), %.2f mm (the band)\n", k, 1000 * footprintCutAt(k),
      1000 * footprintCutAt(k, 0.05, kClearance));
  }
  double worst = 0.0;
  double worst_base = 0.0;
  for (const auto & [key, err] : passTrackingError()) {
    const double fp = passFootprintTrackingError()[key];
    std::printf("[clearance] %s settings, control period %.3f s: largest tracking error during "
      "a pass: base_link %.1f mm, footprint vertices %.1f mm\n", key.first.c_str(), key.second,
      1000 * err, 1000 * fp);
    worst = std::max(worst, fp);
    worst_base = std::max(worst_base, err);
  }
  const double needed = std::ceil(100.0 * (cell + worst + cut) - 1e-9) / 100.0;
  std::printf("[clearance] one cell %.0f mm + largest footprint tracking error %.1f mm (base_link "
    "%.1f mm) + %.2f mm cut of the band = %.1f mm: needed %.2f m, default %.2f m\n", 1000 * cell,
    1000 * worst, 1000 * worst_base, 1000 * cut, 1000 * (cell + worst + cut), needed, kClearance);
  EXPECT_GE(kClearance + 1e-9, needed);
}
