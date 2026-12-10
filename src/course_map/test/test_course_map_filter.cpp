// The filter on course -> ref (course_map/course_map_filter.hpp; ref = odom
// in course_localizer): marker fits by covariance intersection and lane
// poses; it converges to the lines across the lane, keeps the markers along
// it, repeated fits do not outvote the lines, and its gate rejects a lane
// pose far off.

#include <gtest/gtest.h>

#include <cmath>

#include "course_map/course_map_filter.hpp"

using course_map::compose;
using course_map::CourseMapFilter;
using course_map::FilterOptions;
using course_map::Mat3;
using course_map::Transform2;

namespace
{

constexpr double kDeg = M_PI / 180.0;

Mat3 diag(double sx, double sy, double syaw)
{
  return {sx * sx, 0, 0, 0, sy * sy, 0, 0, 0, syaw * syaw};
}

}  // namespace

TEST(CourseMapFilter, StartsAtTheFitAndFollowsFits)
{
  CourseMapFilter f;
  EXPECT_FALSE(f.initialised());
  const Transform2 fit{1.0, -2.0, 0.3};
  f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  ASSERT_TRUE(f.initialised());
  EXPECT_DOUBLE_EQ(f.state().x, 1.0);
  EXPECT_DOUBLE_EQ(f.state().y, -2.0);
  EXPECT_DOUBLE_EQ(f.state().yaw, 0.3);
  EXPECT_NEAR(f.covariance()[0], 0.0025, 1e-12);
  // Predict widens P.
  f.predict(10.0);
  EXPECT_NEAR(f.covariance()[0], 0.0025 + FilterOptions{}.q_xy * 10.0, 1e-12);
  // The same fit again: state stays, and P comes back to R, not below it
  // (covariance intersection: the repeated fit is no new information).
  for (int i = 0; i < 50; ++i) {
    f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 10.0 + i);
    EXPECT_NEAR(f.state().x, 1.0, 1e-12);
    EXPECT_GE(f.covariance()[0], 0.0025 - 1e-12);
    EXPECT_GE(f.covariance()[8], std::pow(1.0 * kDeg, 2) - 1e-15);
  }
  // With nothing but fits, P is about R: a fit 4 cm off is taken whole,
  // as the fit alone would be.
  const double w = f.update_fit(Transform2{1.04, -2.0, 0.3}, diag(0.05, 0.05, 1.0 * kDeg), 61.0);
  EXPECT_NEAR(w, 0.0, 1e-9);
  EXPECT_NEAR(f.state().x, 1.04, 1e-9);
  f.reset();
  EXPECT_FALSE(f.initialised());
}

TEST(CourseMapFilter, RepeatedFitsDoNotOutvoteTheLines)
{
  // The markers put course -> ref 3 cm off in y and 1.7 deg off in yaw (what
  // the sim showed); RTAB-Map repeats that fit once a second while the lines
  // see the truth 4 times a second. Before, with a Kalman update per fit,
  // P fell to the fits' level and the gate threw the lines out.
  const Transform2 truth{0.5, -0.2, 10.0 * kDeg};
  const Transform2 fit{0.5, -0.17, 11.7 * kDeg};
  const Mat3 R = diag(0.05, 0.05, 1.0 * kDeg);
  CourseMapFilter f;
  f.update_fit(fit, R, 0.0);
  int accepted = 0, rejected = 0;
  double t = 0.0;
  for (int k = 0; k < 120; ++k) {
    for (int j = 0; j < 4; ++j) {
      t += 0.25;
      // the rover drives a 4 m square in the course frame, heading along it
      const double s = std::fmod(0.3 * t, 16.0);
      const int side = static_cast<int>(s / 4.0);
      const double u = s - 4.0 * side;
      const double xs[4] = {u, 4.0, 4.0 - u, 0.0}, ys[4] = {0.0, u, 4.0, 4.0 - u};
      const Transform2 rover{xs[side] - 2.0, ys[side] - 2.0, side * M_PI / 2.0};
      const Transform2 q = compose(course_map::inverse(truth), rover);
      // the lines fix across and yaw; along is open (0.5 m)
      const double c = std::cos(rover.yaw), sn = std::sin(rover.yaw);
      const double sa = 0.5, sc = 0.005;
      const Mat3 Rz{c * c * sa * sa + sn * sn * sc * sc, c * sn * (sa * sa - sc * sc), 0,
        c * sn * (sa * sa - sc * sc), sn * sn * sa * sa + c * c * sc * sc, 0, 0, 0,
        std::pow(0.2 * kDeg, 2)};
      const auto up = f.update_lane(rover, Rz, q, t);
      (up.accepted ? accepted : rejected)++;
    }
    f.update_fit(fit, R, t);
  }
  EXPECT_EQ(rejected, 0);
  EXPECT_NEAR(f.state().x, truth.x, 0.01);
  EXPECT_NEAR(f.state().y, truth.y, 0.01);
  EXPECT_NEAR(std::remainder(f.state().yaw - truth.yaw, 2 * M_PI), 0.0, 0.2 * kDeg);
}

TEST(CourseMapFilter, ComposeAndInverse)
{
  const Transform2 a{1.0, -2.0, 30.0 * kDeg}, b{0.5, 0.25, -50.0 * kDeg};
  const Transform2 ab = compose(a, b);
  const Transform2 back = compose(ab, course_map::inverse(b));
  EXPECT_NEAR(back.x, a.x, 1e-12);
  EXPECT_NEAR(back.y, a.y, 1e-12);
  EXPECT_NEAR(back.yaw, a.yaw, 1e-12);
  const Transform2 id = compose(a, course_map::inverse(a));
  EXPECT_NEAR(id.x, 0.0, 1e-12);
  EXPECT_NEAR(id.y, 0.0, 1e-12);
  EXPECT_NEAR(id.yaw, 0.0, 1e-12);
}

TEST(CourseMapFilter, LanePosesCorrectAcrossTheLaneAndLeaveAlong)
{
  // True course -> map; the markers say 8 cm off in y and 3 cm in x. The
  // rover drives along course x (heading 0 in the course frame), so the
  // lines fix y (across) and yaw but not x (along).
  const Transform2 truth{0.5, -0.2, 10.0 * kDeg};
  const Transform2 fit{0.53, -0.12, 10.0 * kDeg};
  CourseMapFilter f;
  f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  int accepted = 0;
  for (int i = 0; i < 20; ++i) {
    const double t = 0.25 * (i + 1);
    // base_link in map: moving along course x at 0.3 m/s
    const Transform2 course_pose{-2.3 + 0.3 * t, -2.2, 0.0};
    const double c = std::cos(truth.yaw), s = std::sin(truth.yaw);
    const double dx = course_pose.x - truth.x, dy = course_pose.y - truth.y;
    const Transform2 q{c * dx + s * dy, -s * dx + c * dy, course_pose.yaw - truth.yaw};
    ASSERT_NEAR(compose(truth, q).x, course_pose.x, 1e-12);
    const auto up = f.update_lane(course_pose, diag(0.5, 0.005, 0.2 * kDeg), q, t);
    accepted += up.accepted ? 1 : 0;
  }
  EXPECT_EQ(accepted, 20);
  // Across (course y of the rover at its last position) converged to the lines.
  const double c = std::cos(truth.yaw), s = std::sin(truth.yaw);
  const Transform2 last_course{-2.3 + 0.3 * 5.0, -2.2, 0.0};
  const Transform2 q{c * (last_course.x - truth.x) + s * (last_course.y - truth.y),
    -s * (last_course.x - truth.x) + c * (last_course.y - truth.y), -truth.yaw};
  const Transform2 est = compose(f.state(), q);
  EXPECT_NEAR(est.y, last_course.y, 0.005);
  EXPECT_NEAR(std::remainder(est.yaw - last_course.yaw, 2 * M_PI), 0.0, 0.2 * kDeg);
  // Along stays where the markers put it (3 cm), give or take.
  EXPECT_NEAR(est.x - last_course.x, 0.03, 0.02);
}

TEST(CourseMapFilter, GateRejectsALanePoseFarOff)
{
  CourseMapFilter f;
  const Transform2 fit{0.0, 0.0, 0.0};
  f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  const Transform2 q{1.0, 0.0, 0.0};
  // 0.5 m across with 1 cm sigma: far outside 99 %.
  auto up = f.update_lane(Transform2{1.0, 0.5, 0.0}, diag(0.5, 0.01, 0.2 * kDeg), q, 0.1);
  EXPECT_FALSE(up.accepted);
  EXPECT_GT(up.mahalanobis2, 11.345);
  EXPECT_NEAR(up.innovation[1], 0.5, 1e-9);
  EXPECT_DOUBLE_EQ(f.state().y, 0.0);
  // 3 cm across is accepted (within the markers' 5 cm).
  up = f.update_lane(Transform2{1.0, 0.03, 0.0}, diag(0.5, 0.01, 0.2 * kDeg), q, 0.2);
  EXPECT_TRUE(up.accepted);
  EXPECT_GT(f.state().y, 0.02);
  // Not initialised: nothing happens.
  CourseMapFilter g;
  up = g.update_lane(Transform2{1.0, 0.03, 0.0}, diag(0.5, 0.01, 0.2 * kDeg), q, 0.2);
  EXPECT_FALSE(up.accepted);
  EXPECT_FALSE(g.initialised());
}

TEST(CourseMapFilter, YawLeverArm)
{
  // The rover 4 m from the map origin: a yaw error of T moves it sideways;
  // a lane pose with yaw fixes yaw and position together.
  const Transform2 truth{0.0, 0.0, 0.0};
  CourseMapFilter f;
  f.update_fit(Transform2{0.0, 0.0, 1.0 * kDeg}, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  const Transform2 q{4.0, 0.0, 0.0};
  for (int i = 0; i < 10; ++i) {
    f.update_lane(compose(truth, q), diag(0.5, 0.005, 0.1 * kDeg), q, 0.1 * (i + 1));
  }
  const Transform2 est = compose(f.state(), q);
  EXPECT_NEAR(est.y, 0.0, 0.005);
  EXPECT_NEAR(f.state().yaw, 0.0, 0.15 * kDeg);
}

TEST(CourseMapFilter, MotionNoiseGrowsWithDistanceAndTurnsAboutTheRover)
{
  // The rover 5 m from the ref origin, heading along course y. One metre
  // driven: the rover's course position gets the along / across variances
  // per metre, not 5 m times the heading noise; its heading the heading noise.
  FilterOptions o;
  CourseMapFilter f(o);
  f.update_fit(Transform2{0.0, 0.0, 0.0}, diag(0.001, 0.001, 0.01 * kDeg), 0.0);
  const Mat3 P0 = f.covariance();
  const Transform2 q{5.0, 0.0, M_PI / 2.0};
  f.predict_motion(q, 0.0);   // no distance, no change
  for (int i = 0; i < 9; ++i) {
    EXPECT_DOUBLE_EQ(f.covariance()[static_cast<std::size_t>(i)], P0[static_cast<std::size_t>(i)]);
  }
  f.predict_motion(q, 1.0);
  const Mat3 & P = f.covariance();
  // Rover position in course = (x, y) + R(yaw) q: Jacobian rows (1, 0, -qy'), (0, 1, qx').
  const double Hx[3] = {1.0, 0.0, -0.0}, Hy[3] = {0.0, 1.0, 5.0};
  auto quad = [&](const double a[3], const double b[3], const Mat3 & M) {
      double v = 0.0;
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          v += a[i] * M[static_cast<std::size_t>(3 * i + j)] * b[j];
        }
      }
      return v;
    };
  // Heading along course y: along = y, across = x.
  EXPECT_NEAR(quad(Hy, Hy, P) - quad(Hy, Hy, P0), o.q_along_per_m, 1e-12);
  EXPECT_NEAR(quad(Hx, Hx, P) - quad(Hx, Hx, P0), o.q_across_per_m, 1e-12);
  EXPECT_NEAR(P[8] - P0[8], o.q_yaw_per_m, 1e-15);
  // T itself (at the ref origin, 5 m away) swings by 5 m times the heading.
  EXPECT_NEAR(P[4] - P0[4], o.q_across_per_m * 0.0 + o.q_along_per_m + 25.0 * o.q_yaw_per_m, 1e-12);
}

// A prior on the rover's pose (change add-marker-free-course-start): the
// state is prior * q^-1 and its covariance carries the lever arm from the
// rover to the ref origin, so the rover's own pose has exactly the prior's
// covariance and a lane pose right after it is weighed against that.
TEST(CourseMapFilter, PriorThroughTheLeverArm)
{
  const Transform2 prior{2.0, 1.0, 30.0 * kDeg};
  const Mat3 prior_cov = course_map::cov_from_rover_sigmas(0.10, 0.05, 10.0 * kDeg, prior.yaw);
  const Transform2 q{3.0, -4.0, -20.0 * kDeg};   // ref -> base, 5 m from the ref origin
  Transform2 T;
  Mat3 P;
  course_map::state_from_prior(prior, prior_cov, q, T, P);
  const Transform2 b = compose(T, q);
  EXPECT_NEAR(b.x, prior.x, 1e-12);
  EXPECT_NEAR(b.y, prior.y, 1e-12);
  EXPECT_NEAR(std::remainder(b.yaw - prior.yaw, 2 * M_PI), 0.0, 1e-12);
  // The state's position is 5 m of lever arm away: its x, y variance
  // includes 5 m times the 10 deg yaw sigma.
  EXPECT_GT(P[0] + P[4], prior_cov[0] + prior_cov[4] + 25.0 * prior_cov[8] * 0.9);
  // Back to the rover: the prior's covariance exactly.
  Transform2 b2;
  Mat3 C;
  course_map::base_from_state(T, P, q, b2, C);
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(C[static_cast<std::size_t>(i)], prior_cov[static_cast<std::size_t>(i)], 1e-12) << i;
  }
  const auto s = course_map::rover_sigmas(C, prior.yaw);
  EXPECT_NEAR(s.along, 0.10, 1e-9);
  EXPECT_NEAR(s.across, 0.05, 1e-9);
  EXPECT_NEAR(s.yaw, 10.0 * kDeg, 1e-9);
  // A lane pose 8 cm across with 5 mm sigma right after the prior: the
  // innovation is weighed against the prior's 5 cm across (accepted), and
  // the update moves the rover, not just T about the ref origin.
  CourseMapFilter f;
  f.init(T, P, 0.0);
  const double c = std::cos(prior.yaw), sn = std::sin(prior.yaw);
  const Transform2 z{prior.x - sn * 0.08, prior.y + c * 0.08, prior.yaw};
  const auto up = f.update_lane(z, course_map::cov_from_rover_sigmas(0.5, 0.005, 0.2 * kDeg, prior.yaw), q, 0.0);
  EXPECT_TRUE(up.accepted);
  EXPECT_NEAR(up.mahalanobis2, 0.08 * 0.08 / (0.05 * 0.05 + 0.005 * 0.005), 0.05);
  const Transform2 after = compose(f.state(), q);
  EXPECT_NEAR(-sn * (after.x - prior.x) + c * (after.y - prior.y), 0.08 * 0.05 * 0.05 / (0.05 * 0.05 + 0.005 * 0.005),
    1e-4);
}

namespace
{

// A + eps I positive definite (Sylvester: its leading principal minors > 0).
bool psd(const Mat3 & A, double eps)
{
  const double a = A[0] + eps, e = A[4] + eps, k = A[8] + eps;
  const double m1 = a;
  const double m2 = a * e - A[1] * A[3];
  const double m3 = a * (e * k - A[5] * A[7]) - A[1] * (A[3] * k - A[5] * A[6]) + A[2] * (A[3] * A[7] - e * A[6]);
  return m1 > 0.0 && m2 > 0.0 && m3 > 0.0;
}

Mat3 minus(const Mat3 & A, const Mat3 & B)
{
  Mat3 r;
  for (std::size_t i = 0; i < 9; ++i) {
    r[i] = A[i] - B[i];
  }
  return r;
}

}  // namespace

TEST(CourseMapFilter, TheSameViewIsNeverBelowEitherAndAddsNothingTwice)
{
  // A state with correlations (5 m of lever arm) and a lane pose that is
  // better across and in yaw, worse along: after the same-view fusion the
  // covariance is below both (in the state space), the state keeps along
  // and moves across nearly to the pose (variance 100 times the pose's:
  // gain 99 / 101); the same pose again changes nothing.
  const Transform2 base{2.0, 1.0, 30.0 * kDeg};
  const Transform2 q{3.0, -4.0, -20.0 * kDeg};
  Transform2 T;
  Mat3 P;
  course_map::state_from_prior(base, course_map::cov_from_rover_sigmas(0.05, 0.05, 3.0 * kDeg, base.yaw), q, T, P);
  CourseMapFilter f;
  f.init(T, P, 0.0);
  const double c = std::cos(base.yaw), s = std::sin(base.yaw);
  // 0.15 m along, 0.02 m across off
  const Transform2 z{base.x + c * 0.15 - s * 0.02, base.y + s * 0.15 + c * 0.02, base.yaw};
  const Mat3 Rz = course_map::cov_from_rover_sigmas(0.20, 0.005, 0.2 * kDeg, base.yaw);
  const auto up = f.update_lane(z, Rz, q, 0.0, true);
  ASSERT_TRUE(up.accepted);
  EXPECT_TRUE(up.same_view);
  EXPECT_EQ(up.view_directions, 2);   // across and yaw
  Transform2 Zs;
  Mat3 Rs;
  course_map::state_from_prior(z, Rz, q, Zs, Rs);
  const Mat3 Pn = f.covariance();
  EXPECT_TRUE(psd(minus(P, Pn), 1e-12));
  EXPECT_TRUE(psd(minus(Rs, Pn), 1e-12));
  Transform2 b;
  Mat3 C;
  course_map::base_from_state(f.state(), Pn, q, b, C);
  const auto sg = course_map::rover_sigmas(C, b.yaw);
  EXPECT_NEAR(sg.along, 0.05, 0.002);
  EXPECT_NEAR(sg.across, 0.005, 0.0005);
  EXPECT_NEAR(sg.yaw, 0.2 * kDeg, 0.02 * kDeg);
  // along stays (well under a centimetre), across moves to the pose
  EXPECT_LT(std::abs(c * (b.x - base.x) + s * (b.y - base.y)), 0.01);
  EXPECT_NEAR(-s * (b.x - base.x) + c * (b.y - base.y), 0.02, 0.002);
  const Transform2 before = f.state();
  const auto again = f.update_lane(z, Rz, q, 0.0, true);
  EXPECT_TRUE(again.accepted);
  EXPECT_EQ(again.view_directions, 0);
  EXPECT_NEAR(f.state().x, before.x, 1e-12);
  EXPECT_NEAR(f.state().y, before.y, 1e-12);
  EXPECT_NEAR(f.state().yaw, before.yaw, 1e-12);
}

TEST(CourseMapFilter, TimeDriftOffAddsNothingAndKeepsTheClock)
{
  // Phase J: with the time drift off predict adds nothing but advances the
  // clock; the updates at a later stamp add nothing for the time either;
  // turned on again only the time after that counts.
  const FilterOptions o;
  CourseMapFilter f(o);
  const Transform2 fit{1.0, -2.0, 0.3};
  f.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  ASSERT_TRUE(f.time_drift());
  f.set_time_drift(false);
  const Mat3 P0 = f.covariance();
  f.predict(100.0);
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_EQ(f.covariance()[i], P0[i]) << i;
  }
  f.set_time_drift(true);
  f.predict(101.0);
  EXPECT_NEAR(f.covariance()[0], P0[0] + o.q_xy * 1.0, 1e-15);
  EXPECT_NEAR(f.covariance()[4], P0[4] + o.q_xy * 1.0, 1e-15);
  EXPECT_NEAR(f.covariance()[8], P0[8] + o.q_yaw * 1.0, 1e-15);

  // Updates at a later stamp with the drift off: the same result as a filter
  // without time noise.
  FilterOptions no_time = o;
  no_time.q_xy = 0.0;
  no_time.q_yaw = 0.0;
  CourseMapFilter a(o), b(no_time);
  a.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  b.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 0.0);
  a.set_time_drift(false);
  const Transform2 q{0.4, -0.2, 0.35};
  const Transform2 z = compose(compose(fit, q), Transform2{0.0, 0.003, 0.001});
  const Mat3 Rz = diag(0.5, 0.005, 0.2 * kDeg);
  const auto ua = a.update_lane(z, Rz, q, 50.0);
  const auto ub = b.update_lane(z, Rz, q, 50.0);
  EXPECT_EQ(ua.accepted, ub.accepted);
  a.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 80.0);
  b.update_fit(fit, diag(0.05, 0.05, 1.0 * kDeg), 80.0);
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_DOUBLE_EQ(a.covariance()[i], b.covariance()[i]) << i;
  }
  EXPECT_DOUBLE_EQ(a.state().x, b.state().x);
  EXPECT_DOUBLE_EQ(a.state().y, b.state().y);
  EXPECT_DOUBLE_EQ(a.state().yaw, b.state().yaw);
}
