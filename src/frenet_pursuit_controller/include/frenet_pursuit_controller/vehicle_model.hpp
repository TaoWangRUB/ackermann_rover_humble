// Small vehicle model for closed-loop tests (ROS-free): kinematic bicycle at
// the rear axle; speed and steering each follow their command after a pure
// delay and a first-order lag. The command is (v, yaw rate) as Nav2 sends it;
// the steering angle is atan(wheel_base * yaw_rate / v), as an Ackermann
// steering controller computes it.
#ifndef FRENET_PURSUIT_CONTROLLER__VEHICLE_MODEL_HPP_
#define FRENET_PURSUIT_CONTROLLER__VEHICLE_MODEL_HPP_

#include <deque>

#include "frenet_pursuit_controller/reference_line.hpp"

namespace frenet_pursuit_controller
{

struct VehicleModelParams
{
  double wheel_base_m{0.174};
  double max_steer_rad{0.40};
  double speed_delay_s{0.10};
  double speed_lag_s{0.15};
  double steer_delay_s{0.10};
  double steer_lag_s{0.15};
  double integration_step_s{0.001};
  /// 0: the drive realises the commanded curvature (steering = atan(wheel_base * yaw_rate / v)).
  /// > 0: the drive turns a yaw-rate command into a steering angle of this many rad per rad/s
  /// whatever the speed, like PX4 RoverManual through px4_bringup (0.4 rad per 1 rad/s).
  double steer_per_yaw_rate{0.0};
  /// With steer_per_yaw_rate: a different value for negative (right) commands; 0 = the same.
  double steer_per_yaw_rate_right{0.0};
  /// Largest steering angle rate (rad/s) on top of the lag, as a joint velocity limit would
  /// enforce it; 0 = none.
  double max_steer_rate_radps{0.0};
  /// true: the drive closes the yaw rate at its own speed, as PX4's Rover Speed Rate does
  /// (plan1, 2026-12-12): the yaw-rate command (after steer_delay_s) is turned into the steering
  /// target atan(wheel_base * yaw_rate / v) with the vehicle's actual speed v at every step (held
  /// below 0.05 m/s), then the steering lag. Not modelled: PX4's feed-forward with the throttle's
  /// speed (it over-steers while braking), its PID, the yaw-rate limit.
  bool yaw_rate_closed{false};
  /// > 0: the speed lag after a zero speed command (PX4's speed loop is off at a zero setpoint and
  /// the motor brakes with its own time constant); 0: speed_lag_s.
  double speed_lag_at_zero_s{0.0};
  /// With yaw_rate_closed: the yaw rate the drive realises per unit of yaw-rate command (a gain
  /// error of the drive's yaw-rate loop; 1: none).
  double yaw_rate_gain{1.0};
};

class VehicleModel
{
public:
  explicit VehicleModel(const VehicleModelParams & params = VehicleModelParams())
  : params_(params) {}

  void reset(const Pose2 & pose, double v = 0.0, double steer = 0.0);
  /// Command issued at time t (the model's clock).
  void command(double t, double v, double yaw_rate);
  /// Integrates up to time t.
  void advanceTo(double t);
  /// Moves the vehicle (a disturbance, not a motion).
  void displace(double dx, double dy);

  const Pose2 & pose() const {return pose_;}
  double speed() const {return v_;}
  double steer() const {return steer_;}
  double yawRate() const;
  double time() const {return t_;}

private:
  struct Cmd
  {
    double t;
    double v;
    double steer;
  };
  VehicleModelParams params_;
  Pose2 pose_;
  double v_{0.0};
  double steer_{0.0};
  double t_{0.0};
  double last_steer_cmd_{0.0};
  double v_target_{0.0};
  double steer_target_{0.0};
  double yaw_rate_target_{0.0};
  std::deque<Cmd> speed_queue_;
  std::deque<Cmd> steer_queue_;
};

}  // namespace frenet_pursuit_controller

#endif  // FRENET_PURSUIT_CONTROLLER__VEHICLE_MODEL_HPP_
