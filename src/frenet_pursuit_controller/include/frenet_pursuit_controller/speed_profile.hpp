// Longitudinal profile v(s) along the reference line (ROS-free).
//
// Keeps the target speed, slows for curvature (lateral acceleration limit),
// accelerates and brakes within the limits and stops at a given s (path end or
// obstacle). The drive of the real rover does not move below about 0.27 m/s,
// so the profile never asks for a speed between 0 and v_min: it starts at
// max(v0, v_min), approaches the stop at v_min and is 0 from the stop on.
#ifndef FRENET_PURSUIT_CONTROLLER__SPEED_PROFILE_HPP_
#define FRENET_PURSUIT_CONTROLLER__SPEED_PROFILE_HPP_

#include <vector>

#include "frenet_pursuit_controller/reference_line.hpp"

namespace frenet_pursuit_controller
{

struct SpeedProfileParams
{
  double v_max{0.5};            ///< target speed (m/s) without a speed limit
  double v_min{0.30};           ///< lowest speed that is commanded other than 0
  double accel_max{0.5};        ///< m/s^2
  double decel_max{0.5};        ///< m/s^2 (positive)
  /// m/s^2 (positive) for the profiles that stop before an obstacle (the obstacle stop, a borrow's
  /// approach, wait and commit points): an obstacle seen late needs the full braking, while curves
  /// and path ends can be braked for gently (a drive that steers badly while braking: PX4's Rover
  /// Speed Rate). 0: decel_max.
  double obstacle_decel_max{0.0};
  double lateral_accel_max{1.0};  ///< m/s^2, speed limit v <= sqrt(a / |kappa|)
  /// The last metres before a stop are driven at v_min, so the stop is commanded from v_min
  /// whatever the speed before (0: the profile reaches v_min at the stop point itself).
  double stop_approach_m{0.0};
  double step_m{0.05};          ///< grid step
  double max_length_m{8.0};     ///< grid length when no stop lies closer

  /// These parameters with decel_max = obstacle_decel_max (when that is above 0).
  SpeedProfileParams forObstacle() const
  {
    SpeedProfileParams p = *this;
    if (obstacle_decel_max > 0.0) {
      p.decel_max = obstacle_decel_max;
    }
    return p;
  }
};

class SpeedProfile
{
public:
  /// Builds v(s) on [s_start, min(s_stop, s_start + max_length)]; v = 0 from s_stop on.
  void build(
    const ReferenceLine & ref, double s_start, double v_start, double v_target,
    double s_stop, const SpeedProfileParams & params);

  /// Lowers the profile to at most v_cap (at least v_min), reached by braking at decel_max
  /// from the speed at the start; it never raises a speed, so the stop stays where it is.
  void capFromStart(double v_cap, double decel_max);

  bool valid() const {return !v_.empty();}
  double sStart() const {return s_start_;}
  /// Where the profile stops (path end or obstacle); +inf-like if it does not stop on the grid.
  double sStop() const {return s_stop_;}
  bool stopsOnGrid() const {return stops_on_grid_;}
  double sEnd() const {return s_start_ + step_ * static_cast<double>(v_.size() - 1);}

  /// Speed at s: 0 at and after the stop, v_min..v_target before it.
  double speedAt(double s) const;
  /// Time from s_start to s along the profile.
  double timeAt(double s) const;
  /// s reached at time t (capped at the stop).
  double sAtTime(double t) const;

private:
  /// The time table t_ from v_.
  void computeTimes();

  std::vector<double> v_;
  std::vector<double> t_;
  double s_start_{0.0};
  double step_{0.05};
  double s_stop_{0.0};
  double v_min_{0.0};
  bool stops_on_grid_{false};
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__SPEED_PROFILE_HPP_
