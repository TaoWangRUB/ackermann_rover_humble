// The controller cycle without ROS: reference line, held Frenet trajectory,
// re-planning rules and pure pursuit. The Nav2 plugin and the closed-loop
// tests both run this class.
//
// Hold: the chosen trajectory is kept and re-planned every
// replan_every_n_cycles control cycles, not every cycle, so the vehicle can
// align itself to it. It is re-planned at once on a new path, a changed speed
// limit, a collision on the held trajectory or a tracking error beyond
// replan_max_*_error. The new plan starts from the held trajectory's state at
// the vehicle's position while the tracking error is within
// start_from_held_max_*_error, else from the measured state.
//
// Stop for an obstacle: once the controller has commanded the stop, it keeps the
// command at zero while the held plan still stops for an obstacle and its stop
// point lies less than obstacle_restart_distance_m beyond the stop point of the
// moment it stopped. It drives again when a plan finds the way free, or when the
// stop point has moved on by at least that distance (the obstacle has moved
// away). Without this a rover standing at its stop point started again at the
// minimum speed whenever a few millimetres of measurement noise put the stop
// point more than half a cycle's travel ahead, and every re-plan put the stop
// point at its new position: it crept into the obstacle, more so at short
// control periods.
//
// Lane borrowing (params.borrow.enabled): each path gets a lane corridor
// (lane_corridor.hpp) and the planner samples end offsets across it, so a
// blocked lane is passed through the oncoming lane where that is allowed. A
// borrow starts when a plan ends outside the own lane and ends when the plan
// ends inside it again and the body is back in the own lane.
//
// A single plan that sees an obstacle never moves the rover out of its lane:
// end offsets outside the own lane are offered only after every plan for
// borrow.confirm_s has found the own lane blocked (no own-lane candidate free
// of contact, so the plan is the obstacle stop) with the first contact within
// borrow.confirm_station_tolerance_m of the same station. One plan with the
// own lane free starts the count again. Until then the rover approaches and
// brakes for the stop as without borrowing, at no more than
// borrow.max_speed_mps. A borrow that has started goes on as long as it is
// needed; the return needs no confirmation.
//
// During a borrow the held trajectory stays the plan until a valid one replaces
// it: when a re-plan finds no valid candidate in the corridor, the held
// trajectory is kept if it is still free of contact and inside the corridor
// over the checked length, else the rover stops on it before its first pose
// in contact or out of the corridor (obstacle_stop_margin_m before it, at no
// more than borrow.max_speed_mps). It is re-checked every cycle as always.
// Without this the plan on the own end offsets took over (from the held
// state, at the full target speed) and could leave the road.
//
// A pass leaves the own lane only once the oncoming lane beside the obstacle has been seen (D17):
// with a view check from the caller (does the seen space cover the footprint at a pose), the
// move out a plan takes is checked: every pose of it whose body is outside the own lane, from its
// start up to the own lane's first contact plus borrow.view_beyond_contact_m (the stretch). Seen:
// the pass runs as it is. Not seen: the same trajectory, but its speed profile stops at the commit
// point, the last station where the stopped body is still inside the own lane less
// borrow.view_stop_margin_m (a stop like an obstacle stop: from the profile's v_min, the
// half-cycle rule, the hold). While the view is pending the held trajectory's stretch is checked
// against the seen space every cycle and every re-plan's move out again; once it is seen a re-plan
// follows at once and the pass goes on with its normal profile (a rover that has not stopped yet
// does not stop). Past that check the pass is not checked again. A rover at the commit point waits
// there for as long as the lane stays blocked and the stretch unseen.
//
// A pass that is blocked before the body left the own lane is given up (D16): during a borrow,
// when a re-plan finds no valid candidate, the held trajectory is checked first as above (on the
// poses its plan was checked on); while it is free it stays the plan, also with the body still in
// the own lane. Only when it is blocked and the body is still inside the own lane does the borrow
// end, with the own lane's plan (its obstacle stop, at no more than borrow.max_speed_mps); a new
// pass needs a new confirmation. This also ends a wait at the commit point when the oncoming lane
// turns out blocked. With the body already outside, the held trajectory rule above applies.
//
// A blocked lane with no way round it now is waited at from where a pass can still start (D18):
// when the own lane is blocked (the own lane's plan stops for an obstacle), no pass is possible
// now (the plan with the oncoming lane allowed finds no valid candidate: the confirming plan once
// D9 has confirmed the block, before that an extra plan made only to ask, from the pass speed D11
// brakes to) and borrowing is allowed
// over the stretch a move out from the wait point is checked on (from the wait point over
// collision_check_length_m), the own lane's stop moves back to the wait point, borrow.wait_gap_m
// before the first contact (instead of obstacle_stop_margin_m), if the rover can still stop there
// at decel_max; else the stop of version 1. Once taken, the rover waits there until a pass starts
// (from standstill) or the own lane is free: a wait point that moves back (the obstacle's picture
// grows) is not followed (it stops where it can, and never backs up), one that moves on by at
// least borrow.wait_follow_m is. Where borrowing is not allowed, and without lane borrowing,
// nothing changes.
//
// The wait holds (D19). (A) The rover never drives past a wait point without a confirmed pass or a
// free lane: (1) while the own lane is blocked and the block is not confirmed yet (D9), the
// approach stops at the wait point too where it can still stop there (borrowing allowed, as D18),
// also when a pass looks possible (StepResult::approach_capped); once confirmed the pass starts
// from wherever the rover is, or the wait goes on. (2) What is known about the blockage outlives
// the path: its place (the own lane's first contact on the reference line, in the path frame),
// since when it is blocked there, whether the rover waits for it and since when it stands there,
// with the time a plan last found it. reset() keeps it (the controller server resets its
// controllers after every goal); forgetKnownBlock() drops it. The first cycle on a new path takes
// it over if its place lies on the new reference line (within a quarter lane width, heading the
// same way, ahead of the rover) and it was last found at most borrow.block_memory_s ago; else it is
// dropped. Taken over, the block counts as found at that station since then (a confirmed block is
// confirmed at once), and a wait goes on where the rover stands (a standing rover can stop "here").
// (B) While the rover stands held at the wait point or at the lane edge for the view (D17), the
// time it has stood there is counted (StepResult::waiting_s, over new paths through the known
// block); up to borrow.wait_limit_s the wait counts as progress (the plugin tells Nav2's progress
// check), beyond it StepResult::wait_limit_reached (the plugin ends the goal with the reason).
//
// With lane borrowing the planner also keeps a clearance where it can: the
// caller's band check (the footprint grown by borrow.pass_clearance_m) ranks
// the candidates free of contact, inside the own lane as well. The held
// trajectory's check and the obstacle stop use the plain footprint.
#ifndef FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_HPP_
#define FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_HPP_

#include <limits>
#include <string>
#include <vector>

#include "frenet_pursuit_controller/feedforward_feedback.hpp"
#include "frenet_pursuit_controller/frenet_planner.hpp"
#include "frenet_pursuit_controller/lane_corridor.hpp"
#include "frenet_pursuit_controller/pure_pursuit.hpp"
#include "frenet_pursuit_controller/reference_line.hpp"

namespace frenet_pursuit_controller
{

/// What the angular command carries.
enum class AngularOutput
{
  kYawRate,    ///< yaw rate = v * curvature (Nav2's convention)
  kSteering,   ///< a steering command: atan(wheel_base * curvature) / steering_per_angular_command,
               ///< for a drive that turns the angular command into a fixed steering angle per
               ///< unit whatever the speed (PX4 RoverManual through px4_bringup)
};

/// The speed the yaw-rate command is made for (yaw rate = that speed x curvature).
enum class YawRateSpeed
{
  kCommand,     ///< the speed command (Nav2's convention; default)
  kPredicted,   ///< the speed the rover will have when the command acts: the measured speed
                ///< moved toward the command by the speed response,
                ///< v + (v_cmd - v) (1 - exp(-latency_s / speed_latency_s))
};

struct FrenetPursuitParams
{
  ReferenceLineParams reference;
  PlannerParams planner;
  PurePursuitParams pursuit;
  /// Which law tracks the held trajectory (pure pursuit by default); the feed-forward law's
  /// values. Both use pursuit.latency_s for the pose prediction and pursuit.max_curvature.
  SteeringLaw steering_law{SteeringLaw::kPurePursuit};
  FeedforwardFeedbackParams fffb;
  YawRateSpeed yaw_rate_speed{YawRateSpeed::kCommand};
  /// Passing a blocked lane through the oncoming lane; off by default.
  LaneBorrowParams borrow;
  /// Control period: 1 / controller_frequency until the plugin has measured it.
  double control_period_s{0.1};
  int replan_every_n_cycles{5};
  /// Re-plan at once (from the measured state) beyond these tracking errors.
  double replan_max_lateral_error_m{0.10};
  double replan_max_heading_error_rad{0.35};
  /// A re-plan starts from the held trajectory while the tracking error is within these.
  double start_from_held_max_lateral_error_m{0.04};
  double start_from_held_max_heading_error_rad{0.15};
  /// Stopped for an obstacle: drive again only when the stop point has moved this far ahead
  /// (or the way is free).
  double obstacle_restart_distance_m{0.10};
  /// Heading off the path beyond this: the path would need reversing; refused.
  double max_heading_error_rad{1.2};
  /// The rover is looked for on the first this many metres of a new path.
  double initial_search_length_m{2.0};
  /// Farther than this from the path: off the path, refused.
  double max_distance_from_path_m{1.0};
  /// Yaw rate below this speed is not trusted for the measured curvature.
  double min_speed_for_curvature_mps{0.05};
  AngularOutput angular_output{AngularOutput::kYawRate};
  /// For kSteering: wheel base and steering angle (rad) per unit of angular command.
  double wheel_base_m{0.174};
  double steering_per_angular_command{0.4};
};

enum class StepStatus
{
  kOk,
  kNoPath,
  kOffPath,          ///< farther than max_distance_from_path_m from the path
  kNeedsReversing,   ///< heading beyond max_heading_error_rad: forward driving cannot follow
};

enum class ReplanReason
{
  kNone,
  kNoTrajectory,
  kNewPath,
  kSpeedLimit,
  kTrackingError,
  kCollision,
  kCycle,
  kViewCleared,   ///< the held move out's stretch has been seen (D17)
};

const char * toString(ReplanReason r);
const char * toString(StepStatus s);

struct StepResult
{
  StepStatus status{StepStatus::kNoPath};
  double v{0.0};          ///< commanded speed: 0 or in [v_min, v_max]
  double yaw_rate{0.0};   ///< v * curvature (v: the speed of yaw_rate_speed)
  double curvature{0.0};
  double angular{0.0};    ///< the angular command sent (yaw_rate, or the steering command)
  ReplanReason replan{ReplanReason::kNone};
  bool start_from_held{false};
  bool stopped_at_end{false};
  bool stopping_for_obstacle{false};
  double s{0.0};               ///< vehicle's s on the reference line
  double lateral_error{0.0};   ///< vehicle offset from the held trajectory (left positive)
  double heading_error{0.0};   ///< vehicle heading minus trajectory heading
  double s_speed{0.0};         ///< s where a speed command takes effect (speed_latency_s ahead)
  double remaining{0.0};       ///< from there to the stop
  PursuitResult pursuit;
  double cycle_time_us{0.0};   ///< wall time of this step
  double plan_time_us{0.0};    ///< of which re-planning
  PlanStats plan_stats;
  double d_end{0.0};           ///< end offset of the held trajectory
  /// With a lane corridor, on re-plan cycles: base_link's offset range at the rover for the
  /// body parallel to the reference (NaN otherwise).
  double corridor_min{std::numeric_limits<double>::quiet_NaN()};
  double corridor_max{std::numeric_limits<double>::quiet_NaN()};
  bool borrowing{false};       ///< between a borrow start and the return to the own lane
  bool borrow_started{false};  ///< this cycle's plan leaves the own lane
  bool back_in_lane{false};    ///< this cycle the rover is back in its own lane after a borrow
  /// During a borrow this cycle's re-plan found no valid candidate: the held trajectory was
  /// kept (free and inside the corridor), or the rover stops on it (held_stop).
  bool held_kept{false};
  bool held_stop{false};
  /// Re-plan cycles while not borrowing: the own lane is blocked, for how long every plan has
  /// found it blocked at the same station, and whether this plan was then made with the
  /// oncoming lane allowed.
  bool own_lane_blocked{false};
  double blocked_for_s{0.0};
  bool borrow_confirmed{false};
  /// D17, with a view check: the held move out's stretch has not been seen, so its speed profile
  /// stops at the commit point s_commit (NaN otherwise); and whether the rover stands there, held.
  bool view_pending{false};
  double s_commit{std::numeric_limits<double>::quiet_NaN()};
  bool stopped_for_view{false};
  /// This cycle the pending stretch was seen: the pass goes on with its normal profile.
  bool view_cleared{false};
  /// This cycle a borrow was given up: blocked before the body left the own lane (D16).
  bool pass_given_up{false};
  /// During a borrow, on a re-plan without a valid candidate whose held pass trajectory is
  /// blocked (the pass given up, or the rover stopping on it): where its first pose that is not
  /// free lies (NaN otherwise), and whether that pose leaves the corridor (true) or is in contact
  /// (false).
  double pass_blocked_s{std::numeric_limits<double>::quiet_NaN()};
  bool pass_blocked_on_road{false};
  /// D18: the held plan stops at the wait point before a blockage no pass can get round now
  /// (s_wait, NaN otherwise; wait_contact_s: the first contact it keeps borrow.wait_gap_m from);
  /// this cycle the rover took the wait point (wait_taken) or left it (wait_ended: a pass starts
  /// or the own lane is free); and whether this re-plan made the extra plan that asks whether a
  /// pass is possible now (wait_probe).
  bool wait_point{false};
  double s_wait{std::numeric_limits<double>::quiet_NaN()};
  double wait_contact_s{std::numeric_limits<double>::quiet_NaN()};
  bool wait_taken{false};
  bool wait_ended{false};
  bool wait_ended_by_pass{false};
  bool wait_probe{false};
  /// D19 (A): the held plan stops at the wait point because the block is not confirmed yet (a pass
  /// looks possible; s_wait holds the stop).
  bool approach_capped{false};
  /// D19 (A), on the first cycle of a new path: the known block was taken over (at
  /// known_block_s along the new path, last found known_block_age_s ago) or dropped (not on the
  /// new reference line, or older than borrow.block_memory_s).
  bool known_block_applied{false};
  bool known_block_dropped{false};
  double known_block_s{std::numeric_limits<double>::quiet_NaN()};
  double known_block_age_s{std::numeric_limits<double>::quiet_NaN()};
  /// D19 (B): the rover stands held at the wait point or at the lane edge for the view, for
  /// waiting_s so far (0 otherwise); within borrow.wait_limit_s that counts as progress, beyond it
  /// wait_limit_reached (with the limit 0: neither). blocked_total_s: how long the own lane has
  /// been found blocked at that place, every cycle (NaN when it is not).
  bool waiting_held{false};
  double waiting_s{0.0};
  bool wait_counts_as_progress{false};
  bool wait_limit_reached{false};
  double blocked_total_s{std::numeric_limits<double>::quiet_NaN()};
};

class FrenetPursuit
{
public:
  explicit FrenetPursuit(const FrenetPursuitParams & params = FrenetPursuitParams());

  void setParams(const FrenetPursuitParams & params);
  const FrenetPursuitParams & params() const {return params_;}

  /// New path (points in the path frame). Returns an empty string on success,
  /// else the reason it is refused (reversal, too short). An identical path is
  /// accepted without a re-plan. borrow_on_path false: the oncoming lane is not
  /// used on this path (the no-borrow zones are not known in its frame).
  std::string setPath(const std::vector<Point2> & points, bool borrow_on_path = true);
  bool hasPath() const {return ref_.valid();}

  /// Absolute speed limit in m/s; 0 or less: none.
  void setSpeedLimit(double v);
  /// The control period as measured on the clock the vehicle moves in (control_period.hpp: with
  /// the controller server's loop on wall time it differs from 1 / frequency in a simulation).
  void setControlPeriod(double period_s);
  double speedLimit() const {return speed_limit_;}

  /// One control cycle: pose in the path frame, measured speed and yaw rate. t_s: the time of
  /// this cycle in seconds (for the borrow confirmation); NaN: counted in control periods.
  /// in_band: the footprint grown by borrow.pass_clearance_m touches an obstacle (used only
  /// with lane borrowing; empty: no band). in_view: the space under the footprint at a pose has
  /// been seen (D17; used with lane borrowing for the move out of a pass; empty: no view rule).
  StepResult step(
    const Pose2 & pose, double v, double yaw_rate, const CollisionFn & collides,
    double t_s = std::numeric_limits<double>::quiet_NaN(),
    const CollisionFn & in_band = CollisionFn(), const ViewFn & in_view = ViewFn());

  /// Forget path, trajectory and stop state. The known block (D19) is kept: its place is in the
  /// path frame, not on the path.
  void reset();
  /// Forget the known block too (the path frame changes, or the plugin is cleaned up).
  void forgetKnownBlock() {known_ = KnownBlock{};}
  /// Whether a blockage is known (D19), for tests and logs.
  bool hasKnownBlock() const {return known_.valid;}

  const ReferenceLine & reference() const {return ref_;}
  const Trajectory & trajectory() const {return held_;}
  bool hasTrajectory() const {return held_.valid;}
  const LaneCorridor & corridor() const {return corridor_;}
  bool borrowing() const {return borrowing_;}
  bool viewPending() const {return view_pending_;}

  /// The held trajectory as poses from s_from on, every step metres, up to
  /// the horizon (at least min_length) and at most max_points.
  std::vector<Pose2> trajectoryPoses(
    double s_from, double step, double min_length, std::size_t max_points) const;

private:
  double targetSpeed() const;
  /// D18: the station, to 2 mm, at which the held own lane stop plan first touches the blockage
  /// (between its first colliding check pose s_hit and the pose one check step before).
  double refinedContact(double s_from, double s_hit, const CollisionFn & collides) const;
  /// D18: borrowing is allowed at every station of [s_from, s_to] (0.05 m apart).
  bool borrowAllowedOver(double s_from, double s_to) const;
  FrenetState measuredState(const Pose2 & pose, double v, double yaw_rate, double s) const;

  FrenetPursuitParams params_;
  FrenetPlanner planner_;
  ReferenceLine ref_;
  std::vector<Point2> path_points_;
  LaneCorridor corridor_;
  bool borrow_on_path_{true};
  bool borrowing_{false};
  // Borrow confirmation: every plan since blocked_since_s_ found the own lane blocked, the
  // first of them at blocked_station_.
  bool blocked_{false};
  double blocked_since_s_{0.0};
  double blocked_station_{0.0};
  // D17: the move out of the borrow has not been seen yet; its stretch ends at view_to_s_.
  bool view_pending_{false};
  double view_to_s_{0.0};
  // D18: the rover has taken the wait point before the current blockage (it keeps waiting there
  // until a pass starts or the own lane is free, also when the wait point moves back).
  bool waiting_{false};
  double wait_contact_s_{0.0};   // the refined first contact of the held wait stop
  // D19 (A): the approach stops at the wait point while the block is not confirmed (a pass looks
  // possible); kept like waiting_ until the confirmation, a free lane or a pass.
  bool capped_{false};
  // D19 (B): since when the rover stands held at the wait point or the lane edge (NaN: it does not).
  double hold_since_s_{std::numeric_limits<double>::quiet_NaN()};
  // D19 (A): what is known about the blockage, in the path frame; taken over by a new path at its
  // first cycle (apply_known_).
  struct KnownBlock
  {
    bool valid{false};
    double x{0.0};
    double y{0.0};
    double heading{0.0};          // the reference line's heading at the first contact
    double blocked_since_s{0.0};  // found blocked at that place since
    double last_seen_s{0.0};      // the last plan that found it there
    bool waiting{false};
    bool capped{false};
    double hold_since_s{std::numeric_limits<double>::quiet_NaN()};
    // The rover stands held at the wait point: where that stop point is (a new path holds it there
    // too, followed only when the wait point moves on by wait_follow_m, as on one path).
    bool held{false};
    double stop_x{0.0};
    double stop_y{0.0};
  };
  KnownBlock known_;
  bool apply_known_{false};
  double clock_s_{0.0};   // cycle time when the caller gives none
  Trajectory held_;
  bool new_path_{false};
  bool speed_limit_changed_{false};
  bool located_{false};
  bool stopped_at_end_{false};
  bool obstacle_hold_{false};    ///< stopped for an obstacle (see the top of this file)
  double obstacle_hold_s_{0.0};  ///< the stop point when it stopped
  double s_vehicle_{0.0};
  double speed_limit_{0.0};
  int cycles_since_plan_{0};
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_HPP_
