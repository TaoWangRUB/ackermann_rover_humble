// Filter on course -> odom (x, y, yaw) that fuses the marker fit with lane
// poses from the painted lines (lane_marking_localizer). No ROS
// dependencies, unit tested on its own (test/test_course_map_filter.cpp).
//
// State T = course -> ref, p_course = R(yaw) p_ref + (x, y). course_localizer
// uses ref = odom: odom -> base_link is smooth, so the lines see T change
// only by the odometry's drift, not by RTAB-Map's corrections of map -> odom
// (up to 10 cm and 0.7 deg per update in the sim); course -> map is then
// T composed with odom -> map at the time it is sent.
//   predict:     P += Q dt (slow drift with time) and, per metre driven,
//                the odometry's drift where the rover is (predict_motion):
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
//                Kalman update, gated on the Mahalanobis distance.
#pragma once

#include <array>

#include "course_map/rigid_fit_2d.hpp"

namespace course_map
{

using Mat3 = std::array<double, 9>;   // row-major

struct FilterOptions
{
  double q_xy{1e-5};      // m^2/s process noise per axis
  double q_yaw{1e-6};     // rad^2/s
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
};

class CourseMapFilter
{
public:
  explicit CourseMapFilter(const FilterOptions & options = FilterOptions{}) : options_(options) {}

  bool initialised() const {return initialised_;}
  void reset() {initialised_ = false;}
  void init(const Transform2 & z, const Mat3 & R, double t);
  void predict(double t);
  // The rover drove distance_m (odometry) to q = ref -> base.
  void predict_motion(const Transform2 & q, double distance_m);
  // Marker fit as course -> ref. Starts the filter when not yet started.
  // Returns the weight of the old state (omega in [0, 1]; 0 = z taken whole).
  double update_fit(const Transform2 & z, const Mat3 & R, double t);
  // Lane pose z (base in course) with q = ref -> base at the pose's stamp.
  LaneUpdate update_lane(const Transform2 & z, const Mat3 & Rz, const Transform2 & q, double t);

  const Transform2 & state() const {return x_;}
  const Mat3 & covariance() const {return P_;}

private:
  void update(const double innov[3], const double H[9], const Mat3 & R);

  FilterOptions options_;
  bool initialised_{false};
  Transform2 x_;
  Mat3 P_{};
  double t_{0.0};
};

// a * b for 2-D rigid transforms (frames: a = A -> B, b = B -> C gives A -> C).
Transform2 compose(const Transform2 & a, const Transform2 & b);
Transform2 inverse(const Transform2 & a);

}  // namespace course_map
