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
#ifndef FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_HPP_
#define FRENET_PURSUIT_CONTROLLER__FRENET_PURSUIT_HPP_

#include <string>
#include <vector>

#include "frenet_pursuit_controller/frenet_planner.hpp"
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

struct FrenetPursuitParams
{
  ReferenceLineParams reference;
  PlannerParams planner;
  PurePursuitParams pursuit;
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
};

const char * toString(ReplanReason r);
const char * toString(StepStatus s);

struct StepResult
{
  StepStatus status{StepStatus::kNoPath};
  double v{0.0};          ///< commanded speed: 0 or in [v_min, v_max]
  double yaw_rate{0.0};   ///< v * curvature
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
};

class FrenetPursuit
{
public:
  explicit FrenetPursuit(const FrenetPursuitParams & params = FrenetPursuitParams());

  void setParams(const FrenetPursuitParams & params);
  const FrenetPursuitParams & params() const {return params_;}

  /// New path (points in the path frame). Returns an empty string on success,
  /// else the reason it is refused (reversal, too short). An identical path is
  /// accepted without a re-plan.
  std::string setPath(const std::vector<Point2> & points);
  bool hasPath() const {return ref_.valid();}

  /// Absolute speed limit in m/s; 0 or less: none.
  void setSpeedLimit(double v);
  /// The control period as measured on the clock the vehicle moves in (control_period.hpp: with
  /// the controller server's loop on wall time it differs from 1 / frequency in a simulation).
  void setControlPeriod(double period_s);
  double speedLimit() const {return speed_limit_;}

  /// One control cycle: pose in the path frame, measured speed and yaw rate.
  StepResult step(const Pose2 & pose, double v, double yaw_rate, const CollisionFn & collides);

  /// Forget path, trajectory and stop state.
  void reset();

  const ReferenceLine & reference() const {return ref_;}
  const Trajectory & trajectory() const {return held_;}
  bool hasTrajectory() const {return held_.valid;}

  /// The held trajectory as poses from s_from on, every step metres, up to
  /// the horizon (at least min_length) and at most max_points.
  std::vector<Pose2> trajectoryPoses(
    double s_from, double step, double min_length, std::size_t max_points) const;

private:
  double targetSpeed() const;
  FrenetState measuredState(const Pose2 & pose, double v, double yaw_rate, double s) const;

  FrenetPursuitParams params_;
  FrenetPlanner planner_;
  ReferenceLine ref_;
  std::vector<Point2> path_points_;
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
