// Filter on course -> odom (x, y, yaw) that fuses the marker fit with lane
// poses from the painted lines (lane_marking_localizer). No ROS
// dependencies, unit tested on its own (test/test_course_map_filter.cpp).
//
// State T = course -> ref, p_course = R(yaw) p_ref + (x, y). course_localizer
// uses ref = odom: odom -> base_link is smooth, so the lines see T change
// only by the odometry's drift, not by RTAB-Map's corrections of map -> odom
// (up to 10 cm and 0.7 deg per update in the sim); course -> map is then
// T composed with odom -> map at the time it is sent.
//   predict:     P += Q dt (slow drift with time; only while the time
//                drift is on: the caller turns it off while the odometry
//                stands, set_time_drift, so a standing rover's covariance
//                does not grow; the clock still advances) and, per metre
//                driven, the odometry's drift where the rover is
//                (predict_motion):
//                position along / across the rover's heading and heading;
//                a heading error turns T about the rover, not about the
//                odom origin, so the rover's own course position stays and
//                only its heading and what comes after it are open.
//   marker fit:  z = the fit composed with map -> ref, by covariance
//                intersection (Julier and Uhlmann): RTAB-Map sends the same
//                landmarks once per update, a repeated fit carries the same
//                error and must not count as new information each time.
//                Repeated, the same z never brings P below R.
//   lane pose:   z = base_link in the course frame at the image stamp,
//                h(T) = T composed with ref -> base_link at that stamp; a
//                Kalman update, gated on the Mahalanobis distance. A lane
//                pose from the same view again (the caller decides: the
//                rover has not moved since the last one fused as a new
//                view) carries the same error as that one (the same lines,
//                the same far points) and passes the same gate; it is not
//                new information: in each direction of the simultaneous
//                diagonalisation of P and its covariance (in the state
//                space) the state stays where it is the more precise; where
//                the pose is, the smallest step that brings the variance
//                down to the pose's own. Repeated, it never brings P below
//                the pose's own and never moves the state where the state
//                is already the better one. (Covariance intersection with one weight for all
//                three axes, as for marker fits, lets the time noise on
//                across and yaw pull a share of a biased along in with
//                every frame and widens sigma along; unit test
//                ABiasedViewWhileStandingMovesTheEstimateOnce.)
#pragma once

#include <array>

#include "course_map/rigid_fit_2d.hpp"

namespace course_map
{

using Mat3 = std::array<double, 9>;   // row-major

struct FilterOptions
{
  double q_xy{1e-5};      // m^2/s process noise per axis (while the time drift is on)
  double q_yaw{1e-6};     // rad^2/s (while the time drift is on)
  double q_along_per_m{4e-4};    // m^2 per metre driven, along the rover's heading
  double q_across_per_m{1e-4};   // m^2 per metre driven, across it
  double q_yaw_per_m{2.7e-5};    // rad^2 per metre driven
  double gate_chi2{11.345};   // 3 dof, 99 %
};

struct LaneUpdate
{
  bool accepted{false};
  double mahalanobis2{0.0};
  // z - h(T): base_link position (course frame) and yaw
  double innovation[3]{0.0, 0.0, 0.0};
  // Fused as the same view again, and in how many of the three directions
  // it moved the state (0 = it added nothing).
  bool same_view{false};
  int view_directions{0};
};

class CourseMapFilter
{
public:
  explicit CourseMapFilter(const FilterOptions & options = FilterOptions{}) : options_(options) {}

  bool initialised() const {return initialised_;}
  void reset() {initialised_ = false;}
  void init(const Transform2 & z, const Mat3 & R, double t);
  // Advance the clock to t; adds Q (t - t_last) only while the time drift
  // is on. The updates call it with their stamps.
  void predict(double t);
  // The time drift (default on). Off: predict, update_fit and update_lane
  // add nothing for the time that passes, the clock still advances (so
  // turning it on again counts only the time after that).
  void set_time_drift(bool on) {time_drift_ = on;}
  bool time_drift() const {return time_drift_;}
  // The rover drove distance_m (odometry) to q = ref -> base.
  void predict_motion(const Transform2 & q, double distance_m);
  // Marker fit as course -> ref. Starts the filter when not yet started.
  // Returns the weight of the old state (omega in [0, 1]; 0 = z taken whole).
  double update_fit(const Transform2 & z, const Mat3 & R, double t);
  // Lane pose z (base in course) with q = ref -> base at the pose's stamp.
  // same_view: the same view as an earlier lane pose (after the gate the
  // same-view fusion above instead of the Kalman update).
  LaneUpdate update_lane(
    const Transform2 & z, const Mat3 & Rz, const Transform2 & q, double t, bool same_view = false);

  // Add Q (state frame) to the covariance: a state that turned out wrong
  // opens up again (course_position_tracker, losing support).
  void add_covariance(const Mat3 & Q);

  const Transform2 & state() const {return x_;}
  const Mat3 & covariance() const {return P_;}

private:
  void update(const double innov[3], const double H[9], const Mat3 & R);
  // Covariance intersection with z (course -> ref, covariance R); returns
  // the old state's weight.
  double intersect(const Transform2 & z, const Mat3 & R);
  // Same view: per direction of the simultaneous diagonalisation of P and R,
  // down to R where P is larger, else nothing (z = course -> ref, R its
  // covariance); returns the number of directions that moved.
  int fuse_same_view(const Transform2 & z, const Mat3 & R);

  FilterOptions options_;
  bool initialised_{false};
  Transform2 x_;
  Mat3 P_{};
  double t_{0.0};
  bool time_drift_{true};
};

// a * b for 2-D rigid transforms (frames: a = A -> B, b = B -> C gives A -> C).
Transform2 compose(const Transform2 & a, const Transform2 & b);
Transform2 inverse(const Transform2 & a);

// A prior on the rover's pose as the filter's state. prior = base in the
// course frame, prior_cov its covariance (x, y, yaw in the course frame),
// q = ref -> base at the same moment. State T = prior * q^-1; covariance
// through the lever arm of the lane update (H of update_lane at that state:
// prior = h(T) = T * q): Sigma_T = H^-1 Sigma_P H^-T. A lane update right
// after it then sees exactly prior_cov as H P H^T.
void state_from_prior(
  const Transform2 & prior, const Mat3 & prior_cov, const Transform2 & q, Transform2 & state,
  Mat3 & state_cov);

// The other way: base in the course frame through the state (T * q) and its
// covariance H P H^T (course frame).
void base_from_state(
  const Transform2 & state, const Mat3 & state_cov, const Transform2 & q, Transform2 & base,
  Mat3 & base_cov);

// Standard deviations of a course-frame covariance along and across a
// heading (the rover's) and of the yaw.
struct RoverSigmas
{
  double along{0.0};
  double across{0.0};
  double yaw{0.0};
};
RoverSigmas rover_sigmas(const Mat3 & cov, double heading);

// Course-frame covariance from standard deviations along / across a heading
// and of the yaw (no correlations in the rover frame).
Mat3 cov_from_rover_sigmas(double sigma_along, double sigma_across, double sigma_yaw, double heading);

}  // namespace course_map
