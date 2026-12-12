// Position states of course_localizer (CoursePositionTracker) and the
// remembered pose file, without ROS.
#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "course_map/course_pose_file.hpp"
#include "course_map/course_position_tracker.hpp"

namespace course_map
{
namespace
{

constexpr double kDeg = M_PI / 180.0;

// The rover at (2.0, 0.3) heading along course x; odometry starts at its own
// origin, so course -> odom is not the identity.
const Transform2 kRover{2.0, 0.3, 0.0};
const Transform2 kOdomBase{0.4, -0.2, 20.0 * kDeg};

Mat3 lane_R()
{
  // 0.5 m along (lines parallel to the heading), 5 mm across, 0.2 deg.
  return cov_from_rover_sigmas(0.5, 0.005, 0.2 * kDeg, 0.0);
}

CoursePositionTracker with_prior(double t = 0.0, const TrackerOptions & o = TrackerOptions{})
{
  CoursePositionTracker tr(o);
  tr.set_prior(kRover, cov_from_rover_sigmas(0.10, 0.10, 10.0 * kDeg, kRover.yaw), kOdomBase, t, Source::kPlace);
  tr.odometry(kOdomBase, t);
  return tr;
}

TEST(CoursePositionTracker, StartsUnknown)
{
  CoursePositionTracker tr;
  EXPECT_EQ(tr.position(), Position::kUnknown);
  EXPECT_FALSE(tr.known());
  EXPECT_STREQ(position_name(tr.position()), "unknown");
  EXPECT_STREQ(source_name(tr.source()), "");
}

TEST(CoursePositionTracker, PriorIsUnconfirmedAtThePriorWithItsSigmas)
{
  auto tr = with_prior();
  EXPECT_EQ(tr.position(), Position::kUnconfirmed);
  EXPECT_EQ(tr.source(), Source::kPlace);
  const Transform2 b = tr.base();
  EXPECT_NEAR(b.x, kRover.x, 1e-9);
  EXPECT_NEAR(b.y, kRover.y, 1e-9);
  EXPECT_NEAR(b.yaw, kRover.yaw, 1e-9);
  const RoverSigmas s = tr.sigmas();
  EXPECT_NEAR(s.along, 0.10, 1e-6);
  EXPECT_NEAR(s.across, 0.10, 1e-6);
  EXPECT_NEAR(s.yaw, 10.0 * kDeg, 1e-6);
  EXPECT_NE(tr.detail().find("not yet backed by lane lines: 0 of 5"), std::string::npos) << tr.detail();
}

TEST(CoursePositionTracker, FiveLanePosesConfirm)
{
  auto tr = with_prior();
  for (int i = 0; i < 4; ++i) {
    EXPECT_TRUE(tr.lane_pose(kRover, lane_R(), kOdomBase, 0.2 * (i + 1)).accepted);
    tr.lane_frame(true, false, 0.2 * (i + 1));
    EXPECT_EQ(tr.position(), Position::kUnconfirmed) << i;
  }
  EXPECT_TRUE(tr.lane_pose(kRover, lane_R(), kOdomBase, 1.0).accepted);
  EXPECT_EQ(tr.position(), Position::kConfirmed) << tr.detail();
  EXPECT_EQ(tr.source(), Source::kPlace);
  EXPECT_LE(tr.sigmas().across, 0.03);
  EXPECT_EQ(tr.accepted_since_prior(), 5u);
}

TEST(CoursePositionTracker, AnAmbiguousSearchHoldsConfirmationBack)
{
  auto tr = with_prior();
  double t = 0.0;
  for (int i = 0; i < 4; ++i) {
    t += 0.2;
    tr.lane_pose(kRover, lane_R(), kOdomBase, t);
    tr.lane_frame(true, false, t);
  }
  t += 0.2;
  tr.lane_frame(false, true, t);   // ambiguous: no pose
  EXPECT_EQ(tr.lane_ambiguous(), 1u);
  t += 0.2;
  tr.lane_pose(kRover, lane_R(), kOdomBase, t);
  EXPECT_EQ(tr.position(), Position::kUnconfirmed);
  EXPECT_NE(tr.detail().find("ambiguous"), std::string::npos) << tr.detail();
  // Five clean outcomes later the flag has left the window.
  for (int i = 0; i < 4; ++i) {
    t += 0.2;
    tr.lane_pose(kRover, lane_R(), kOdomBase, t);
  }
  EXPECT_EQ(tr.position(), Position::kConfirmed) << tr.detail();
}

TEST(CoursePositionTracker, ConfirmNeedsSmallSigmaAcrossAndYaw)
{
  auto tr = with_prior();
  // Poorly fixed across (10 cm): five accepted poses do not confirm.
  const Mat3 weak = cov_from_rover_sigmas(0.5, 0.10, 0.2 * kDeg, 0.0);
  for (int i = 0; i < 6; ++i) {
    tr.lane_pose(kRover, weak, kOdomBase, 0.2 * (i + 1));
  }
  EXPECT_EQ(tr.accepted_since_prior(), 6u);
  EXPECT_EQ(tr.position(), Position::kUnconfirmed) << tr.detail();
}

TEST(CoursePositionTracker, MarkerFitConfirmsFromUnknown)
{
  CoursePositionTracker tr;
  const Transform2 z{1.0, 2.0, 0.3};
  const Mat3 R = cov_from_rover_sigmas(0.05, 0.05, 1.0 * kDeg, 0.0);
  EXPECT_DOUBLE_EQ(tr.marker_fit(z, R, kOdomBase, true, 0.0), 0.0);
  EXPECT_EQ(tr.position(), Position::kConfirmed);
  EXPECT_EQ(tr.source(), Source::kMarkers);
  EXPECT_NEAR(tr.filter().state().x, 1.0, 1e-12);
}

TEST(CoursePositionTracker, AMarkerFitReplacesAnUnconfirmedPrior)
{
  // A remembered pose 4 m off (sigma 5 cm), then one marker fit: the state is
  // the fit, not a position between the two.
  CoursePositionTracker tr;
  const Transform2 wrong{kRover.x + 4.0, kRover.y, kRover.yaw};
  tr.set_prior(wrong, cov_from_rover_sigmas(0.05, 0.05, 3.0 * kDeg, wrong.yaw), kOdomBase, 0.0,
    Source::kRemembered);
  ASSERT_EQ(tr.position(), Position::kUnconfirmed);
  // The fit as course -> odom (ref) for the rover at kRover.
  const Transform2 z = compose(kRover, inverse(kOdomBase));
  const Mat3 R = cov_from_rover_sigmas(0.05, 0.05, 1.0 * kDeg, 0.0);
  EXPECT_DOUBLE_EQ(tr.marker_fit(z, R, kOdomBase, true, 0.1), 0.0);
  EXPECT_EQ(tr.position(), Position::kConfirmed);
  EXPECT_EQ(tr.source(), Source::kMarkers);
  EXPECT_NEAR(tr.filter().state().x, z.x, 1e-9);
  EXPECT_NEAR(tr.filter().state().y, z.y, 1e-9);
  EXPECT_NEAR(tr.filter().state().yaw, z.yaw, 1e-9);
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(tr.filter().covariance()[static_cast<std::size_t>(i)], R[static_cast<std::size_t>(i)], 1e-12) << i;
  }
  EXPECT_NEAR(tr.base().x, kRover.x, 1e-9);
  // Once confirmed, a second fit is mixed in (covariance intersection): a
  // much less certain one moves the state only a little.
  const Transform2 z2{z.x + 0.02, z.y, z.yaw};
  Mat3 R2 = R;
  for (double & v : R2) {
    v *= 100.0;
  }
  const double w = tr.marker_fit(z2, R2, kOdomBase, true, 0.2);
  EXPECT_GT(w, 0.5);
  EXPECT_LT(tr.filter().state().x, z.x + 0.01);
}

TEST(CoursePositionTracker, OdometryJitterAtStandstillIsNotDriving)
{
  TrackerOptions o;
  o.filter.q_xy = 0.0;      // no time noise: only motion noise could change the covariance
  o.filter.q_yaw = 0.0;
  auto tr = with_prior(0.0, o);
  const Mat3 before = tr.filter().covariance();
  double t = 0.0;
  for (int i = 0; i < 1000; ++i) {
    Transform2 q = kOdomBase;
    q.x += (i % 2 == 0 ? 0.001 : -0.001);
    q.y += (i % 3 == 0 ? 0.001 : -0.001);
    t += 0.1;
    tr.odometry(q, t);
  }
  EXPECT_EQ(tr.distance_since_support(), 0.0);
  for (int i = 0; i < 9; ++i) {
    EXPECT_EQ(tr.filter().covariance()[static_cast<std::size_t>(i)], before[static_cast<std::size_t>(i)]) << i;
  }
  const double along_still = tr.sigmas().along;
  // A 1 m drive in 1 mm steps counts as 1 m (within 2 %).
  Transform2 q = kOdomBase;
  for (int i = 0; i < 1000; ++i) {
    q.x += 0.001 * std::cos(q.yaw);
    q.y += 0.001 * std::sin(q.yaw);
    t += 0.1;
    tr.odometry(q, t);
  }
  EXPECT_NEAR(tr.distance_since_support(), 1.0, 0.02);
  EXPECT_GT(tr.sigmas().along, along_still);
  // base() follows every tick, also below the step.
  EXPECT_NEAR(tr.last_odometry().x, q.x, 1e-12);
}

// Frames with enough points (5 Hz): `accepted` of them give an accepted lane
// pose (the pose first, then the frame report). Returns the time after the
// last one.
double frames(CoursePositionTracker & tr, double t, int n, bool accepted, bool enough = true)
{
  for (int i = 0; i < n; ++i) {
    t += 0.2;
    if (accepted) {
      tr.lane_pose(kRover, lane_R(), kOdomBase, t);
    }
    tr.lane_frame(accepted, false, t, enough);
    tr.odometry(kOdomBase, t);
  }
  return t;
}

TEST(CoursePositionTracker, ConfirmationNeedsTheSupportShare)
{
  auto tr = with_prior();
  // 15 frames with enough points and no accepted pose, then 5 accepted:
  // 5 lane poses, but 5 of 20 frames is below half.
  double t = frames(tr, 0.0, 15, false);
  t = frames(tr, t, 5, true);
  EXPECT_EQ(tr.position(), Position::kUnconfirmed) << tr.detail();
  EXPECT_NEAR(tr.support_share(), 0.25, 1e-12);
  EXPECT_NE(tr.detail().find("only 5 of the last 20 lane frames"), std::string::npos) << tr.detail();
  t = frames(tr, t, 5, true);
  EXPECT_EQ(tr.position(), Position::kConfirmed) << tr.detail();
  EXPECT_GE(tr.support_share(), 0.5);
}

TEST(CoursePositionTracker, LowSupportUnconfirmsAndThenLoses)
{
  // The share rule alone (the streak rule has its own test).
  TrackerOptions o;
  o.support_streak = 0;
  auto tr = with_prior(0.0, o);
  double t = frames(tr, 0.0, 20, true);
  ASSERT_EQ(tr.position(), Position::kConfirmed);
  // The lines stop agreeing: frames with enough points, no pose accepted.
  int n = 0;
  while (tr.confirmed() && n < 40) {
    t = frames(tr, t, 1, false);
    ++n;
  }
  EXPECT_EQ(tr.position(), Position::kUnconfirmed);
  EXPECT_EQ(n, 11);   // 9 of 20 accepted is the first share below half
  EXPECT_NE(tr.detail().find("no longer backed: only 9 of the last 20"), std::string::npos) << tr.detail();
  // Unknown after confirm_timeout_s of low support with frames arriving.
  const double t_low = t;
  while (tr.known() && t < t_low + 40.0) {
    t = frames(tr, t, 1, false);
  }
  EXPECT_EQ(tr.position(), Position::kUnknown);
  EXPECT_NEAR(t - t_low, 20.0, 0.5);
  EXPECT_NE(tr.detail().find("does not agree with the lines in view"), std::string::npos) << tr.detail();
}

TEST(CoursePositionTracker, AStreakOfRefusedFramesUnconfirmsAndWidens)
{
  auto tr = with_prior();
  double t = frames(tr, 0.0, 20, true);
  ASSERT_EQ(tr.position(), Position::kConfirmed);
  const RoverSigmas before = tr.sigmas();
  int n = 0;
  while (tr.confirmed() && n < 40) {
    t = frames(tr, t, 1, false);
    ++n;
  }
  EXPECT_EQ(n, 5);   // the share is still 15 of 20
  EXPECT_EQ(tr.position(), Position::kUnconfirmed);
  EXPECT_NE(tr.detail().find("no longer backed: the last 5 lane frames"), std::string::npos) << tr.detail();
  EXPECT_NE(tr.detail().find("covariance widened by 0.10 m / 10.0 deg"), std::string::npos) << tr.detail();
  // Widened once by the start sigmas (rover frame).
  const RoverSigmas after = tr.sigmas();
  EXPECT_NEAR(after.across, std::hypot(before.across, 0.10), 1e-3);
  EXPECT_NEAR(after.along, std::hypot(before.along, 0.10), 1e-3);
  EXPECT_NEAR(after.yaw, std::hypot(before.yaw, 10.0 * kDeg), 1e-4);
  t = frames(tr, t, 3, false);
  EXPECT_NEAR(tr.sigmas().across, after.across, 1e-3);   // once
  // Then as after a prior: 5 accepted lane poses confirm again.
  t = frames(tr, t, 4, true);
  EXPECT_EQ(tr.position(), Position::kUnconfirmed) << tr.detail();
  t = frames(tr, t, 1, true);
  EXPECT_EQ(tr.position(), Position::kConfirmed) << tr.detail();
}

// R1's event: confirmed at standstill, then at the first motion (0.3 m/s,
// 5 Hz) one lane pose 0.27 m ahead of the truth with sigma along 0.043 m is
// accepted, and the good lane poses after it (sigma along 1 cm) are refused
// by the gate. Returns the frames after the event until the estimate is back
// within 5 cm of the truth (-1: not within 100 frames).
int r1_event(const TrackerOptions & o, bool & unknown_seen, bool & confirmed_at_end)
{
  auto tr = with_prior(0.0, o);
  double t = frames(tr, 0.0, 20, true);
  EXPECT_TRUE(tr.confirmed());
  const Mat3 R_wrong = cov_from_rover_sigmas(0.043, 0.002, 0.1 * kDeg, kRover.yaw);
  const Mat3 R_good = cov_from_rover_sigmas(0.01, 0.005, 0.2 * kDeg, kRover.yaw);
  double d = 0.0;
  auto step = [&](double along_error, const Mat3 & R) {
      t += 0.2;
      d += 0.06;
      const Transform2 q = compose(kOdomBase, Transform2{d, 0.0, 0.0});
      tr.odometry(q, t);
      bool accepted = false;
      const bool had_pose = tr.known();
      if (had_pose) {
        accepted = tr.lane_pose(compose(kRover, Transform2{d + along_error, 0.0, 0.0}), R, q, t).accepted;
      }
      tr.lane_frame(had_pose, false, t, true);
      return accepted;
    };
  EXPECT_TRUE(step(0.27, R_wrong));
  const double err0 = tr.base().x - compose(kRover, Transform2{d, 0.0, 0.0}).x;
  EXPECT_GT(err0, 0.15);
  unknown_seen = false;
  int back = -1;
  for (int i = 1; i <= 100; ++i) {
    step(0.0, R_good);
    unknown_seen = unknown_seen || !tr.known();
    const double err = tr.base().x - compose(kRover, Transform2{d, 0.0, 0.0}).x;
    if (back < 0 && tr.known() && std::abs(err) < 0.05) {
      back = i;
    }
  }
  confirmed_at_end = tr.confirmed();
  return back;
}

TEST(CoursePositionTracker, AWrongTightStateRecoversOnTheStreak)
{
  bool unknown = false, confirmed = false;
  // With the streak rule and the widening: back within 2 s, confirmed again,
  // never unknown.
  const int back = r1_event(TrackerOptions{}, unknown, confirmed);
  EXPECT_GE(back, 1);
  EXPECT_LE(back, 10);
  EXPECT_FALSE(unknown);
  EXPECT_TRUE(confirmed);
  // Without them (before): not back within 2 s.
  TrackerOptions off;
  off.support_streak = 0;
  off.widen_sigma_xy_m = 0.0;
  off.widen_sigma_yaw_rad = 0.0;
  const int back_off = r1_event(off, unknown, confirmed);
  EXPECT_TRUE(back_off < 0 || back_off > 10) << back_off;
}

TEST(CoursePositionTracker, FramesWithTooFewPointsCountForNeitherSide)
{
  auto tr = with_prior();
  double t = frames(tr, 0.0, 20, true);
  ASSERT_EQ(tr.position(), Position::kConfirmed);
  t = frames(tr, t, 200, false, false);
  EXPECT_EQ(tr.position(), Position::kConfirmed) << tr.detail();
  EXPECT_EQ(tr.support_frames(), 20u);
  EXPECT_DOUBLE_EQ(tr.support_share(), 1.0);
}

TEST(CoursePositionTracker, APoseCountsItsFrameWhateverItsPoints)
{
  auto tr = with_prior();
  double t = frames(tr, 0.0, 20, true);
  ASSERT_TRUE(tr.confirmed());
  const std::size_t acc = tr.stop_accepted(), ref = tr.stop_refused();
  // A frame with too few points and no pose: neither side.
  t += 0.2;
  tr.lane_frame(false, false, t, false);
  EXPECT_EQ(tr.support_frames(), 20u);
  EXPECT_DOUBLE_EQ(tr.support_share(), 1.0);
  EXPECT_EQ(tr.stop_accepted(), acc);
  EXPECT_EQ(tr.stop_refused(), ref);
  // A gate-refused pose from a frame with too few points: refused.
  t += 0.2;
  EXPECT_FALSE(tr.lane_pose(compose(kRover, Transform2{0.0, 0.6, 0.0}), lane_R(), kOdomBase, t).accepted);
  tr.lane_frame(true, false, t, false);
  EXPECT_NEAR(tr.support_share(), 19.0 / 20.0, 1e-12);
  EXPECT_EQ(tr.stop_refused(), ref + 1);
  // An accepted pose from a frame with too few points: accepted.
  t += 0.2;
  EXPECT_TRUE(tr.lane_pose(kRover, lane_R(), kOdomBase, t).accepted);
  tr.lane_frame(true, false, t, false);
  EXPECT_EQ(tr.stop_accepted(), acc + 1);
  EXPECT_EQ(tr.support_frames(), 20u);
  // Without count_lane_support (markers mode): no support entries.
  TrackerOptions off;
  off.count_lane_support = false;
  auto tr_off = with_prior(0.0, off);
  frames(tr_off, 0.0, 20, true);
  EXPECT_EQ(tr_off.support_frames(), 0u);
  EXPECT_EQ(tr_off.stop_accepted(), 0u);
  EXPECT_TRUE(tr_off.confirmed()) << tr_off.detail();
}

// One lane frame for the order test: a pose (good: the truth; bad: 0.6 m
// across, refused by the gate) or none, and enough points or not.
struct OrderFrame
{
  enum Pose {kNone, kGood, kBad} pose;
  bool enough;
};

struct OrderTrace
{
  std::vector<std::string> steps;   // after each pair: position, window, counters
  Transform2 base;
};

// Feeds pairs of frames: 0 = pose then frame report, 1 = frame report then
// pose, 2 = both poses then one status for both (course_localizer's rule:
// with no pose in the pair the last frame counts as a frame without a pose,
// the first as a frame only; with a pose, both frames only).
OrderTrace feed_pairs(const std::vector<OrderFrame> & seq, int mode)
{
  auto tr = with_prior();
  OrderTrace out;
  double t = 0.0;
  auto pose = [&tr](const OrderFrame & f, double tp) {
      if (f.pose != OrderFrame::kNone) {
        tr.lane_pose(f.pose == OrderFrame::kGood ? kRover : compose(kRover, Transform2{0.0, 0.6, 0.0}),
          lane_R(), kOdomBase, tp);
      }
    };
  for (std::size_t i = 0; i + 1 < seq.size(); i += 2) {
    const OrderFrame & a = seq[i];
    const OrderFrame & b = seq[i + 1];
    const double ta = t + 0.2, tb = t + 0.4;
    t = tb;
    if (mode == 2) {
      pose(a, ta);
      pose(b, tb);
      const bool none = a.pose == OrderFrame::kNone && b.pose == OrderFrame::kNone;
      tr.lane_frame(false, false, tb, false);
      tr.lane_frame(false, false, tb, none && b.enough);
    } else {
      for (const auto & [f, tf] : {std::pair<OrderFrame, double>{a, ta}, {b, tb}}) {
        const bool had = f.pose != OrderFrame::kNone;
        if (mode == 0) {
          pose(f, tf);
          tr.lane_frame(had, false, tf, f.enough);
        } else {
          tr.lane_frame(had, false, tf, f.enough);
          pose(f, tf);
        }
      }
    }
    tr.odometry(kOdomBase, t);
    out.steps.push_back(std::string(position_name(tr.position())) + " " + std::to_string(tr.support_frames()) +
      " " + std::to_string(tr.support_share()) + " " + std::to_string(tr.stop_accepted()) + "/" +
      std::to_string(tr.stop_refused()));
  }
  out.base = tr.base();
  return out;
}

TEST(CoursePositionTracker, OrderOfPoseAndFrameReportDoesNotMatter)
{
  // Pairs whose outcome a status covering both frames can still tell: both
  // with a pose, a pose and a frame with too few points, or no pose in either.
  using F = OrderFrame;
  std::vector<F> seq;
  for (int i = 0; i < 10; ++i) {
    seq.insert(seq.end(), {{F::kGood, true}, {F::kGood, true}});
  }
  seq.insert(seq.end(), {{F::kNone, false}, {F::kGood, true}});   // few points, no pose
  seq.insert(seq.end(), {{F::kGood, false}, {F::kNone, false}});  // a pose from few points
  seq.insert(seq.end(), {{F::kBad, true}, {F::kBad, false}});     // refused, one with few points
  seq.insert(seq.end(), {{F::kNone, false}, {F::kNone, true}});   // a frame without a pose
  seq.insert(seq.end(), {{F::kBad, true}, {F::kBad, true}});      // 5 refused in a row: unconfirmed
  for (int i = 0; i < 6; ++i) {
    seq.insert(seq.end(), {{F::kGood, true}, {F::kGood, true}});
  }
  const OrderTrace a = feed_pairs(seq, 0);
  const OrderTrace b = feed_pairs(seq, 1);
  const OrderTrace c = feed_pairs(seq, 2);
  ASSERT_EQ(a.steps.size(), b.steps.size());
  ASSERT_EQ(a.steps.size(), c.steps.size());
  for (std::size_t i = 0; i < a.steps.size(); ++i) {
    EXPECT_EQ(a.steps[i], b.steps[i]) << "pair " << i;
    EXPECT_EQ(a.steps[i], c.steps[i]) << "pair " << i;
  }
  for (const auto * o : {&b, &c}) {
    EXPECT_NEAR(o->base.x, a.base.x, 1e-9);
    EXPECT_NEAR(o->base.y, a.base.y, 1e-9);
    EXPECT_NEAR(o->base.yaw, a.base.yaw, 1e-9);
  }
  // What the sequence does: confirmed, unconfirmed on the streak, confirmed again.
  EXPECT_EQ(a.steps[9].rfind("confirmed 20 1.000000", 0), 0u) << a.steps[9];
  EXPECT_EQ(a.steps[14].rfind("unconfirmed", 0), 0u) << a.steps[14];
  // 15 of the last 20: the 12 good ones, 3 before the refused ones.
  EXPECT_EQ(a.steps.back().rfind("confirmed 20 0.750000", 0), 0u) << a.steps.back();
}

// Same view: n lane poses z_i (base + offset along the heading, R) at
// odometry kOdomBase moved step_m along the heading per pose, 10 Hz, after a
// prior at kRover with prior_cov.
struct ViewRun
{
  CoursePositionTracker tr;
  Transform2 base_true;   // true base at the last pose
};

ViewRun lane_poses_while(
  const TrackerOptions & o, const Mat3 & prior_cov, const Transform2 & offset, const Mat3 & R, int n,
  double step_m, std::vector<RoverSigmas> * sigmas = nullptr)
{
  ViewRun r{CoursePositionTracker(o), kRover};
  r.tr.set_prior(kRover, prior_cov, kOdomBase, 0.0, Source::kPlace);
  r.tr.odometry(kOdomBase, 0.0);
  for (int i = 1; i <= n; ++i) {
    const double t = 0.1 * i;
    const Transform2 move{step_m * (i - 1), 0.0, 0.0};   // the first pose where the prior is
    const Transform2 q = compose(kOdomBase, move);
    r.base_true = compose(kRover, move);
    r.tr.odometry(q, t);
    EXPECT_TRUE(r.tr.lane_pose(compose(r.base_true, offset), R, q, t).accepted) << i;
    r.tr.lane_frame(true, false, t, true);
    if (sigmas) {
      sigmas->push_back(r.tr.sigmas());
    }
  }
  return r;
}

TEST(CoursePositionTracker, TheSameViewAgainIsNotNewInformation)
{
  // 50 identical lane poses standing: only the first is a new view; the
  // sigma never goes below the pose's own (the first combines with a prior
  // ten times wider: 0.5 % below) and the state is at the pose.
  const Transform2 offset{0.05, 0.03, 1.0 * kDeg};
  const Mat3 R = cov_from_rover_sigmas(0.02, 0.01, 0.3 * kDeg, 0.0);
  const Mat3 prior = cov_from_rover_sigmas(0.20, 0.20, 10.0 * kDeg, 0.0);
  std::vector<RoverSigmas> s;
  auto r = lane_poses_while(TrackerOptions{}, prior, offset, R, 50, 0.0, &s);
  EXPECT_EQ(r.tr.lane_accepted(), 50u);
  EXPECT_EQ(r.tr.lane_same_view(), 49u);
  for (std::size_t i = 0; i < s.size(); ++i) {
    EXPECT_GE(s[i].along, 0.99 * 0.02) << i;
    EXPECT_GE(s[i].across, 0.99 * 0.01) << i;
    EXPECT_GE(s[i].yaw, 0.99 * 0.3 * kDeg) << i;
  }
  const Transform2 z = compose(r.base_true, offset);
  const Transform2 b = r.tr.base();
  EXPECT_NEAR(b.x, z.x, 0.002);
  EXPECT_NEAR(b.y, z.y, 0.002);
  EXPECT_NEAR(b.yaw, z.yaw, 0.05 * kDeg);
  EXPECT_EQ(r.tr.position(), Position::kConfirmed) << r.tr.detail();

  // Off (every pose a new view): 50 Kalman updates take sigma along far
  // below the pose's own (0.02 / sqrt(50) without the time noise).
  TrackerOptions off;
  off.same_view_xy_m = 0.0;
  auto k = lane_poses_while(off, prior, offset, R, 50, 0.0);
  EXPECT_EQ(k.tr.lane_same_view(), 0u);
  EXPECT_LT(k.tr.sigmas().along, 0.5 * 0.02);
}

TEST(CoursePositionTracker, ABiasedViewWhileStandingMovesTheEstimateOnce)
{
  // Prior sigma along 0.05 m; 50 standing lane poses 0.15 m along off with
  // sigma along 0.20 m, tight across and yaw. One Kalman update moves along
  // by 0.15 * 0.05^2 / (0.05^2 + 0.20^2) = 8.8 mm; 50 of them would move it
  // about 0.11 m.
  const Transform2 offset{0.15, 0.0, 0.0};
  const Mat3 R = cov_from_rover_sigmas(0.20, 0.005, 0.2 * kDeg, 0.0);
  const Mat3 prior = cov_from_rover_sigmas(0.05, 0.05, 3.0 * kDeg, 0.0);
  auto r = lane_poses_while(TrackerOptions{}, prior, offset, R, 50, 0.0);
  EXPECT_EQ(r.tr.lane_same_view(), 49u);
  EXPECT_LT(r.tr.base().x - kRover.x, 0.015);
  EXPECT_GT(r.tr.base().x - kRover.x, 0.0);
  TrackerOptions off;
  off.same_view_xy_m = 0.0;
  auto k = lane_poses_while(off, prior, offset, R, 50, 0.0);
  EXPECT_NEAR(k.tr.base().x - kRover.x, 0.11, 0.01);
}

TEST(CoursePositionTracker, NewViewsWhileDrivingAreKalmanUpdatesAsBefore)
{
  // The same poses with 0.03 m of odometry between them (beyond
  // same_view_xy_m): all new views, the same state as with the rule off.
  const Transform2 offset{0.15, 0.0, 0.0};
  const Mat3 R = cov_from_rover_sigmas(0.20, 0.005, 0.2 * kDeg, 0.0);
  const Mat3 prior = cov_from_rover_sigmas(0.05, 0.05, 3.0 * kDeg, 0.0);
  auto r = lane_poses_while(TrackerOptions{}, prior, offset, R, 50, 0.03);
  TrackerOptions off;
  off.same_view_xy_m = 0.0;
  auto k = lane_poses_while(off, prior, offset, R, 50, 0.03);
  EXPECT_EQ(r.tr.lane_same_view(), 0u);
  EXPECT_EQ(r.tr.lane_accepted(), 50u);
  const Transform2 a = r.tr.base(), b = k.tr.base();
  EXPECT_NEAR(a.x, b.x, 1e-12);
  EXPECT_NEAR(a.y, b.y, 1e-12);
  EXPECT_NEAR(a.yaw, b.yaw, 1e-12);
  // along: moved most of the way to the poses (Kalman on every view)
  const double along = std::cos(r.base_true.yaw) * (a.x - r.base_true.x) +
    std::sin(r.base_true.yaw) * (a.y - r.base_true.y);
  EXPECT_GT(along, 0.09);
}

TEST(CoursePositionTracker, LanePosesAreIgnoredWhileUnknown)
{
  CoursePositionTracker tr;
  EXPECT_FALSE(tr.lane_pose(kRover, lane_R(), kOdomBase, 0.0).accepted);
  tr.lane_frame(false, false, 0.0);
  EXPECT_EQ(tr.position(), Position::kUnknown);
  EXPECT_EQ(tr.lane_accepted(), 0u);
}

TEST(CoursePositionTracker, ConfirmedFallsBackAfterDrivingWithoutSupport)
{
  auto tr = with_prior();
  for (int i = 0; i < 5; ++i) {
    tr.lane_pose(kRover, lane_R(), kOdomBase, 0.2 * (i + 1));
  }
  ASSERT_EQ(tr.position(), Position::kConfirmed);
  // Drive 4.1 m straight on (odometry along its own heading), the lane camera
  // running with no line in view (frames with too few points, no pose).
  double t = 1.0;
  Transform2 q = kOdomBase;
  for (int i = 0; i < 41; ++i) {
    q.x += 0.1 * std::cos(q.yaw);
    q.y += 0.1 * std::sin(q.yaw);
    t += 0.1;
    tr.odometry(q, t);
    tr.lane_frame(false, false, t, false);
  }
  EXPECT_EQ(tr.position(), Position::kUnconfirmed);
  EXPECT_NE(tr.detail().find("no lane pose and no marker fit over"), std::string::npos) << tr.detail();
  EXPECT_EQ(tr.accepted_since_prior(), 0u);   // to be earned again
}

TEST(CoursePositionTracker, ConfirmedFallsBackOnSigmaAcrossAndIsLostBeyondHalfTheWindow)
{
  TrackerOptions o;
  o.filter.q_across_per_m = 0.01;    // 10 cm across per sqrt(m): fast
  o.unconfirm_distance_m = 1e9;
  auto tr = with_prior(0.0, o);
  for (int i = 0; i < 5; ++i) {
    tr.lane_pose(kRover, lane_R(), kOdomBase, 0.2 * (i + 1));
  }
  ASSERT_EQ(tr.position(), Position::kConfirmed);
  double t = 1.0;
  Transform2 q = kOdomBase;
  bool saw_unconfirmed = false;
  for (int i = 0; i < 200 && tr.known(); ++i) {
    q.x += 0.1 * std::cos(q.yaw);
    q.y += 0.1 * std::sin(q.yaw);
    t += 0.1;
    tr.odometry(q, t);
    if (tr.position() == Position::kUnconfirmed) {
      if (!saw_unconfirmed) {
        EXPECT_GT(tr.sigmas().across, 0.08);
        EXPECT_NE(tr.detail().find("sigma across"), std::string::npos) << tr.detail();
      }
      saw_unconfirmed = true;
    }
  }
  EXPECT_TRUE(saw_unconfirmed);
  EXPECT_EQ(tr.position(), Position::kUnknown);
  EXPECT_NE(tr.detail().find("position lost"), std::string::npos) << tr.detail();
}

TEST(CoursePositionTracker, PriorThatTheLinesDoNotBackTimesOut)
{
  auto tr = with_prior(10.0);
  double t = 10.0;
  // Frames keep coming (5 Hz), no lane pose accepted.
  while (t < 30.5) {
    t += 0.2;
    tr.lane_frame(false, false, t);
    tr.odometry(kOdomBase, t);
    if (!tr.known()) {
      break;
    }
  }
  EXPECT_EQ(tr.position(), Position::kUnknown);
  EXPECT_GT(t, 30.0);
  EXPECT_NE(tr.detail().find("does not agree with the lines in view"), std::string::npos) << tr.detail();
}

TEST(CoursePositionTracker, NoTimeoutWithoutFrames)
{
  auto tr = with_prior(0.0);
  for (double t = 0.1; t < 40.0; t += 0.1) {
    tr.odometry(kOdomBase, t);
  }
  EXPECT_EQ(tr.position(), Position::kUnconfirmed) << tr.detail();
}

// Lane camera silence. Confirmed by the lines (20 frames with accepted lane
// poses, 5 Hz, standing), then nothing from the lane node while the
// odometry ticks at 10 Hz. The twin gets the same calls with the rule off.
struct SilenceRun
{
  CoursePositionTracker tr;
  CoursePositionTracker twin;
  double t;   // the last lane frame
};

SilenceRun confirmed_then_silent(const TrackerOptions & o)
{
  TrackerOptions off = o;
  off.lane_silent_s = 0.0;
  SilenceRun r{with_prior(0.0, o), with_prior(0.0, off), 0.0};
  r.t = frames(r.tr, 0.0, 20, true);
  frames(r.twin, 0.0, 20, true);
  return r;
}

TEST(CoursePositionTracker, ASilentLaneCameraUnconfirmsWhileDriving)
{
  auto r = confirmed_then_silent(TrackerOptions{});
  ASSERT_TRUE(r.tr.confirmed()) << r.tr.detail();
  // 0.3 m/s along the heading.
  auto tick = [&r](double dt) {
      const Transform2 q = compose(kOdomBase, Transform2{0.3 * dt, 0.0, 0.0});
      r.tr.odometry(q, r.t + dt);
      r.twin.odometry(q, r.t + dt);
    };
  for (int i = 1; i <= 19; ++i) {
    tick(0.1 * i);
  }
  EXPECT_TRUE(r.tr.confirmed()) << "1.9 s without a lane frame: " << r.tr.detail();
  tick(2.1);
  EXPECT_EQ(r.tr.position(), Position::kUnconfirmed);
  EXPECT_NE(r.tr.detail().find("no longer backed: no lane frame for 2.1 s (lane camera or lane node silent)"),
    std::string::npos) << r.tr.detail();
  EXPECT_EQ(r.tr.detail().find("marker fit"), std::string::npos) << r.tr.detail();
  EXPECT_EQ(r.tr.detail().find("widened"), std::string::npos) << r.tr.detail();
  EXPECT_EQ(r.tr.accepted_since_prior(), 0u);   // to be earned again
  // Not widened: the covariance is the twin's (rule off, still confirmed).
  EXPECT_TRUE(r.twin.confirmed()) << r.twin.detail();
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_EQ(r.tr.filter().covariance()[i], r.twin.filter().covariance()[i]) << i;
  }
}

TEST(CoursePositionTracker, ASilentLaneCameraUnconfirmsWhileStanding)
{
  // The same standing (no odometry motion): the sigmas stay, the position
  // does not; then it stays unconfirmed with the reason, never unknown.
  auto r = confirmed_then_silent(TrackerOptions{});
  ASSERT_TRUE(r.tr.confirmed()) << r.tr.detail();
  const RoverSigmas before = r.tr.sigmas();
  for (int i = 1; i <= 19; ++i) {
    r.tr.odometry(kOdomBase, r.t + 0.1 * i);
  }
  EXPECT_TRUE(r.tr.confirmed()) << "1.9 s without a lane frame: " << r.tr.detail();
  r.tr.odometry(kOdomBase, r.t + 2.1);
  EXPECT_EQ(r.tr.position(), Position::kUnconfirmed);
  EXPECT_NE(r.tr.detail().find("no longer backed: no lane frame for 2.1 s (lane camera or lane node silent)"),
    std::string::npos) << r.tr.detail();
  const RoverSigmas after = r.tr.sigmas();
  EXPECT_NEAR(after.along, before.along, 1e-12);
  EXPECT_NEAR(after.across, before.across, 1e-12);
  EXPECT_NEAR(after.yaw, before.yaw, 1e-12);
  for (int i = 22; i <= 600; ++i) {
    r.tr.odometry(kOdomBase, r.t + 0.1 * i);
  }
  EXPECT_EQ(r.tr.position(), Position::kUnconfirmed);
  EXPECT_NE(r.tr.detail().find("no lane frame for 2.1 s"), std::string::npos) << r.tr.detail();
}

TEST(CoursePositionTracker, FramesWithoutAPoseAreNotSilence)
{
  // The lane camera running with no line in view (frames with too few
  // points, 5 Hz) while driving 1.5 m: confirmed throughout.
  auto r = confirmed_then_silent(TrackerOptions{});
  ASSERT_TRUE(r.tr.confirmed()) << r.tr.detail();
  for (int i = 1; i <= 50; ++i) {
    const double dt = 0.1 * i;
    r.tr.odometry(compose(kOdomBase, Transform2{0.3 * dt, 0.0, 0.0}), r.t + dt);
    if (i % 2 == 0) {
      r.tr.lane_frame(false, false, r.t + dt, false);
    }
    ASSERT_TRUE(r.tr.confirmed()) << dt << " s: " << r.tr.detail();
  }
}

TEST(CoursePositionTracker, AMarkerFitInTheWindowKeepsTheConfirmation)
{
  // Markers in use: marker fits at 1 Hz (RTAB-Map's updates) back the
  // position while the lane node is silent; once they stop as well, the
  // position becomes unconfirmed after lane_silent_s and the reason names
  // both.
  TrackerOptions o;
  o.markers_in_use = true;
  auto tr = with_prior(0.0, o);
  const double t0 = frames(tr, 0.0, 20, true);
  ASSERT_TRUE(tr.confirmed()) << tr.detail();
  const Transform2 z = compose(kRover, inverse(kOdomBase));   // the fit as course -> odom
  const Mat3 R = cov_from_rover_sigmas(0.05, 0.05, 1.0 * kDeg, 0.0);
  for (int i = 1; i <= 50; ++i) {
    const double t = t0 + 0.1 * i;
    if (i % 10 == 0) {
      tr.marker_fit(z, R, kOdomBase, true, t);
    }
    tr.odometry(kOdomBase, t);
    ASSERT_TRUE(tr.confirmed()) << 0.1 * i << " s: " << tr.detail();
  }
  const double t_fit = t0 + 5.0;   // the last fit
  for (int i = 1; i <= 19; ++i) {
    tr.odometry(kOdomBase, t_fit + 0.1 * i);
  }
  EXPECT_TRUE(tr.confirmed()) << "1.9 s after the last fit: " << tr.detail();
  tr.odometry(kOdomBase, t_fit + 2.1);
  EXPECT_EQ(tr.position(), Position::kUnconfirmed);
  EXPECT_NE(tr.detail().find("no longer backed: no lane frame and no marker fit for 2.1 s (lane camera or lane "
    "node silent)"), std::string::npos) << tr.detail();
}

TEST(CoursePositionTracker, AfterSilenceLanePosesConfirmAsAfterAPrior)
{
  auto r = confirmed_then_silent(TrackerOptions{});
  r.tr.odometry(kOdomBase, r.t + 2.5);
  ASSERT_EQ(r.tr.position(), Position::kUnconfirmed) << r.tr.detail();
  // Frames come back without a pose (no line in view): frames alone do not
  // confirm.
  double t = frames(r.tr, r.t + 2.5, 10, false, false);
  EXPECT_EQ(r.tr.position(), Position::kUnconfirmed) << r.tr.detail();
  EXPECT_NE(r.tr.detail().find("no lane frame for 2.5 s"), std::string::npos) << r.tr.detail();
  // Accepted lane poses: 4 are not enough, the 5th confirms.
  t = frames(r.tr, t, 4, true);
  EXPECT_EQ(r.tr.position(), Position::kUnconfirmed) << r.tr.detail();
  frames(r.tr, t, 1, true);
  EXPECT_EQ(r.tr.position(), Position::kConfirmed) << r.tr.detail();
}

TEST(CoursePositionTracker, LaneSilenceOffNeverFires)
{
  TrackerOptions o;
  o.lane_silent_s = 0.0;
  auto tr = with_prior(0.0, o);
  const double t0 = frames(tr, 0.0, 20, true);
  ASSERT_TRUE(tr.confirmed()) << tr.detail();
  for (int i = 1; i <= 600; ++i) {   // 60 s standing without a lane frame
    tr.odometry(kOdomBase, t0 + 0.1 * i);
  }
  EXPECT_TRUE(tr.confirmed()) << tr.detail();
}

TEST(CoursePositionTracker, LaneSilenceLeavesAnUnconfirmedPositionAlone)
{
  // A prior that no lane frame has backed: 10 s without frames leave it
  // unconfirmed with the prior's reason.
  auto tr = with_prior(0.0);
  for (int i = 1; i <= 100; ++i) {
    tr.odometry(kOdomBase, 0.1 * i);
  }
  EXPECT_EQ(tr.position(), Position::kUnconfirmed);
  EXPECT_EQ(tr.detail().rfind("position from place; not yet backed by lane lines", 0), 0u) << tr.detail();
  EXPECT_EQ(tr.detail().find("no lane frame"), std::string::npos) << tr.detail();
}

TEST(CoursePositionTracker, ResetDropsEverything)
{
  auto tr = with_prior();
  tr.reset("because");
  EXPECT_EQ(tr.position(), Position::kUnknown);
  EXPECT_EQ(tr.source(), Source::kNone);
  EXPECT_EQ(tr.detail(), "because");
  EXPECT_FALSE(tr.filter().initialised());
}

TEST(CoursePositionTracker, PoseFileDueOncePerStopWhileConfirmed)
{
  // Without the lane condition (as with markers, no lane frames counted).
  // The ticks below are up to 2.1 s apart with no lane frame between them:
  // the lane silence rule (its own tests) off.
  TrackerOptions o;
  o.pose_file_min_accepted = 0;
  o.lane_silent_s = 0.0;
  auto tr = with_prior(0.0, o);
  EXPECT_FALSE(tr.pose_file_due(5.0));   // not confirmed
  for (int i = 0; i < 5; ++i) {
    tr.lane_pose(kRover, lane_R(), kOdomBase, 0.2 * (i + 1));
  }
  ASSERT_TRUE(tr.confirmed());
  tr.odometry(kOdomBase, 1.0);
  EXPECT_FALSE(tr.pose_file_due(1.5));   // standing for less than 2 s
  tr.odometry(kOdomBase, 2.5);
  EXPECT_TRUE(tr.pose_file_due(2.5));
  tr.odometry(kOdomBase, 4.0);
  EXPECT_FALSE(tr.pose_file_due(4.0));   // once per stop
  // Drive 0.2 m, stop again: due once more after 2 s.
  Transform2 q = kOdomBase;
  q.x += 0.2;
  tr.odometry(q, 5.0);
  EXPECT_FALSE(tr.pose_file_due(5.5));
  tr.odometry(q, 7.1);
  EXPECT_TRUE(tr.pose_file_due(7.1));
}

TEST(CoursePositionTracker, PoseFileOnlyOnSolidGround)
{
  // The stop below jumps 2.5 s without a lane frame: the lane silence rule
  // (its own tests) off.
  TrackerOptions o;
  o.lane_silent_s = 0.0;
  auto tr = with_prior(0.0, o);
  double t = frames(tr, 0.0, 20, true);
  ASSERT_TRUE(tr.confirmed());
  // Drive 0.2 m and stop: R1's sequence at the stop, accepted frames with one
  // refused among them: no file for this stop, however long it stands.
  double d = 0.2;
  Transform2 q = compose(kOdomBase, Transform2{d, 0.0, 0.0});
  tr.odometry(q, t);
  auto frame = [&tr, &q, &t, &d](bool accepted) {
      t += 0.2;
      if (accepted) {
        tr.lane_pose(compose(kRover, Transform2{d, 0.0, 0.0}), lane_R(), q, t);
      }
      tr.lane_frame(accepted, false, t, true);
      tr.odometry(q, t);
    };
  for (int i = 0; i < 3; ++i) {
    frame(true);
  }
  frame(false);
  for (int i = 0; i < 20; ++i) {
    frame(true);
    EXPECT_FALSE(tr.pose_file_due(t)) << t;
  }
  EXPECT_TRUE(tr.confirmed());
  EXPECT_EQ(tr.stop_refused(), 1u);
  EXPECT_FALSE(tr.pose_file_solid());
  // Next stop: 4 accepted frames are not enough, the 5th is.
  d += 0.2;
  q = compose(kOdomBase, Transform2{d, 0.0, 0.0});
  tr.odometry(q, t);
  const double t_stop = t;
  for (int i = 0; i < 4; ++i) {
    frame(true);
  }
  t += 2.5;
  tr.odometry(q, t);
  EXPECT_GE(t - t_stop, 2.0);
  EXPECT_FALSE(tr.pose_file_due(t));
  frame(true);
  EXPECT_TRUE(tr.pose_file_solid());
  EXPECT_TRUE(tr.pose_file_due(t));
}

// Phase J: standing. The rover stands at kRover (odometry constant, 10 Hz);
// lane frames at 2.5 Hz: with lines in view a lane pose that carries no
// information along (as at start: the lines in view are parallel), with no
// line in view a frame with too few points and no pose, or no frames at
// all. Ticks counted in integers so that the times are exact. Returns the
// time of the last tick.
enum class View {kLines, kNoLine, kNoFrames};

double stand(CoursePositionTracker & tr, long tick0, long ticks, View view, const Transform2 & q = kOdomBase)
{
  double t = 0.1 * static_cast<double>(tick0);
  for (long k = tick0 + 1; k <= tick0 + ticks; ++k) {
    t = 0.1 * static_cast<double>(k);
    tr.odometry(q, t);
    if (k % 4 == 0 && view != View::kNoFrames) {
      if (view == View::kLines) {
        tr.lane_pose(compose(kRover, compose(inverse(kOdomBase), q)), lane_R(), q, t);
        tr.lane_frame(true, false, t, true);
      } else {
        tr.lane_frame(false, false, t, false);
      }
    }
  }
  return t;
}

constexpr long kTicks3h = 3L * 3600L * 10L;

TEST(CoursePositionTracker, StandingThreeHoursKeepsTheSigmas)
{
  // T1: place start, lines in view that carry nothing along, 3 h standing.
  auto tr = with_prior(0.0);
  stand(tr, 0, 20, View::kLines);
  ASSERT_TRUE(tr.confirmed()) << tr.detail();
  const RoverSigmas s2 = tr.sigmas();   // 2 s after the start
  stand(tr, 20, kTicks3h - 20, View::kLines);
  const RoverSigmas s = tr.sigmas();
  EXPECT_TRUE(tr.confirmed()) << tr.detail();
  EXPECT_NEAR(s.along, s2.along, 0.001) << "sigma along after 3 h " << s.along << " m";
  EXPECT_LE(s.across, s2.across + 1e-4) << s.across;
  EXPECT_LE(s.yaw, s2.yaw + 0.001 * kDeg) << s.yaw / kDeg;
}

TEST(CoursePositionTracker, AStreakAfterThreeHoursStandingIsNotLost)
{
  // T2: after T1, 5 frames with enough points and no pose: unconfirmed and
  // widened, not unknown; accepted lane poses confirm again.
  auto tr = with_prior(0.0);
  stand(tr, 0, kTicks3h, View::kLines);
  ASSERT_TRUE(tr.confirmed()) << tr.detail();
  double t = 0.1 * static_cast<double>(kTicks3h);
  long k = kTicks3h;
  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 4; ++j) {
      t = 0.1 * static_cast<double>(++k);
      tr.odometry(kOdomBase, t);
    }
    tr.lane_frame(false, false, t, true);
  }
  EXPECT_EQ(tr.position(), Position::kUnconfirmed) << tr.detail();
  stand(tr, k, 40, View::kLines);
  EXPECT_EQ(tr.position(), Position::kConfirmed) << tr.detail();
}

TEST(CoursePositionTracker, RememberedAfterThreeHoursStandingConfirms)
{
  // T3: the sigmas the node writes after 3 h of standing are those of 2 s
  // after the stop, and a start from them (remembered prior) confirms.
  auto tr = with_prior(0.0);
  stand(tr, 0, 20, View::kLines);
  const RoverSigmas s2 = tr.sigmas();
  stand(tr, 20, kTicks3h - 20, View::kLines);
  const RoverSigmas s = tr.sigmas();
  EXPECT_NEAR(s.along, s2.along, 0.001);
  EXPECT_NEAR(s.across, s2.across, 0.001);
  EXPECT_NEAR(s.yaw, s2.yaw, 0.001 * kDeg);
  RememberedPose p;
  const Transform2 b = tr.base();
  p.x = b.x;
  p.y = b.y;
  p.yaw_deg = b.yaw / kDeg;
  p.sigma_along_m = s.along;
  p.sigma_across_m = s.across;
  p.sigma_yaw_deg = s.yaw / kDeg;
  Transform2 base;
  Mat3 cov;
  remembered_prior(p, 0.05, 3.0 * kDeg, base, cov);
  CoursePositionTracker next;
  next.set_prior(base, cov, kOdomBase, 0.0, Source::kRemembered);
  next.odometry(kOdomBase, 0.0);
  EXPECT_EQ(next.position(), Position::kUnconfirmed) << next.detail();
  stand(next, 0, 40, View::kLines);
  EXPECT_EQ(next.position(), Position::kConfirmed) << next.detail();
}

TEST(CoursePositionTracker, StandingWithNoLineInViewStaysConfirmed)
{
  // T4: confirmed, then 3 h with no line in view (frames with too few
  // points, no lane pose): still confirmed, sigmas unchanged.
  auto tr = with_prior(0.0);
  stand(tr, 0, 40, View::kLines);
  ASSERT_TRUE(tr.confirmed()) << tr.detail();
  const RoverSigmas s4 = tr.sigmas();
  stand(tr, 40, kTicks3h, View::kNoLine);
  EXPECT_TRUE(tr.confirmed()) << tr.detail();
  const RoverSigmas s = tr.sigmas();
  EXPECT_NEAR(s.along, s4.along, 1e-6);
  EXPECT_NEAR(s.across, s4.across, 1e-6) << s.across;
  EXPECT_NEAR(s.yaw, s4.yaw, 1e-6 * kDeg);
}

// The tracker's covariance next to a filter fed by hand with the same
// steps: the motion noise per odometry tick (beyond motion_step_m) and the
// time noise of every tick (time: whether predict(t) is called).
Mat3 drive_reference(const TrackerOptions & o, const Mat3 & prior_cov, int ticks, double step_m, bool time)
{
  Transform2 x;
  Mat3 P;
  state_from_prior(kRover, prior_cov, kOdomBase, x, P);
  CourseMapFilter f(o.filter);
  f.init(x, P, 0.0);
  Transform2 anchor = kOdomBase;
  for (int i = 1; i <= ticks; ++i) {
    const Transform2 q = compose(kOdomBase, Transform2{step_m * i, 0.0, 0.0});
    const double d = std::hypot(q.x - anchor.x, q.y - anchor.y);
    if (d > o.motion_step_m) {
      f.predict_motion(q, d);
      anchor = q;
    }
    if (time) {
      f.predict(0.1 * i);
    }
  }
  return f.covariance();
}

TEST(CoursePositionTracker, MovingKeepsTheTimeAndDistanceNoise)
{
  // T5: 0.3 m/s for 10 s, no lane poses: the covariance is the motion noise
  // per metre plus q dt for the whole 10 s, to the last digit.
  // A prior as after a confirmation (with the start's 10 deg the position
  // would be lost across after about 1.4 m).
  const TrackerOptions o;
  const Mat3 prior_cov = cov_from_rover_sigmas(0.05, 0.01, 1.0 * kDeg, kRover.yaw);
  CoursePositionTracker tr(o);
  tr.set_prior(kRover, prior_cov, kOdomBase, 0.0, Source::kPlace);
  tr.odometry(kOdomBase, 0.0);
  for (int i = 1; i <= 100; ++i) {
    tr.odometry(compose(kOdomBase, Transform2{0.03 * i, 0.0, 0.0}), 0.1 * i);
  }
  ASSERT_TRUE(tr.known()) << tr.detail();
  const Mat3 ref = drive_reference(o, prior_cov, 100, 0.03, true);
  const Mat3 no_time = drive_reference(o, prior_cov, 100, 0.03, false);
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_DOUBLE_EQ(tr.filter().covariance()[i], ref[i]) << i;
  }
  EXPECT_NEAR(tr.filter().covariance()[0] - no_time[0], o.filter.q_xy * 10.0, 1e-12);
  EXPECT_NEAR(tr.filter().covariance()[4] - no_time[4], o.filter.q_xy * 10.0, 1e-12);
  EXPECT_NEAR(tr.filter().covariance()[8] - no_time[8], o.filter.q_yaw * 10.0, 1e-12);
}

TEST(CoursePositionTracker, TimeNoiseStopsAfterTheStopAndStartsWithTheDrive)
{
  // T6: time noise only (no per-metre terms). It runs for standstill_s
  // after the stop, then stops; after 1 h of standing the first moving tick
  // adds one tick of it, not the hour.
  TrackerOptions o;
  o.filter.q_along_per_m = 0.0;
  o.filter.q_across_per_m = 0.0;
  o.filter.q_yaw_per_m = 0.0;
  auto tr = with_prior(0.0, o);
  long k = 0;
  Transform2 q = kOdomBase;
  for (int i = 1; i <= 10; ++i) {   // 1 s at 0.3 m/s
    q = compose(kOdomBase, Transform2{0.03 * i, 0.0, 0.0});
    tr.odometry(q, 0.1 * static_cast<double>(++k));
  }
  const double q_xy = o.filter.q_xy;
  const double p_stop = tr.filter().covariance()[0];
  stand(tr, k, 30, View::kNoFrames, q);   // 3 s standing
  k += 30;
  const double added = tr.filter().covariance()[0] - p_stop;
  EXPECT_GE(added, 1.85 * q_xy) << added / q_xy << " s of time noise";
  EXPECT_LE(added, 2.05 * q_xy) << added / q_xy << " s of time noise";
  const Mat3 p_still = tr.filter().covariance();
  stand(tr, k, 36000, View::kNoFrames, q);   // 1 h
  k += 36000;
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_EQ(tr.filter().covariance()[i], p_still[i]) << i;
  }
  q = compose(q, Transform2{0.03, 0.0, 0.0});
  tr.odometry(q, 0.1 * static_cast<double>(++k));
  EXPECT_NEAR(tr.filter().covariance()[0] - p_still[0], 0.1 * q_xy, 1e-12);
  EXPECT_NEAR(tr.filter().covariance()[8] - p_still[8], 0.1 * o.filter.q_yaw, 1e-12);
}

TEST(CoursePositionTracker, CreepingOdometryKeepsTheTimeNoise)
{
  // T7: odometry creeping at standstill reports motion. At 3 mm/s it leaves
  // the 5 mm anchor every 1.7 s, never still for standstill_s: the time
  // noise runs all the time. At 2 mm/s it leaves it every 2.5 s, so the
  // detector sees 0.5 s of standstill in each 2.5 s and the time noise runs
  // 80 % of the time.
  TrackerOptions o;
  o.filter.q_along_per_m = 0.0;
  o.filter.q_across_per_m = 0.0;
  o.filter.q_yaw_per_m = 0.0;
  for (const double v : {0.003, 0.002}) {
    auto tr = with_prior(0.0, o);
    const double p0 = tr.filter().covariance()[0];
    for (int i = 1; i <= 600; ++i) {   // 60 s
      tr.odometry(compose(kOdomBase, Transform2{v * 0.1 * i, 0.0, 0.0}), 0.1 * i);
    }
    const double share = (tr.filter().covariance()[0] - p0) / (o.filter.q_xy * 60.0);
    if (v > 0.0025) {
      EXPECT_NEAR(share, 1.0, 1e-9) << v;
    } else {
      EXPECT_NEAR(share, 0.8, 0.03) << v;
    }
  }
}

TEST(CoursePositionTracker, PoseFileLeftOnceBeyondTheFloorSigmas)
{
  auto tr = with_prior();
  auto at = [](double along, double dyaw_deg) {
      Transform2 q = compose(kOdomBase, Transform2{along, 0.0, 0.0});
      q.yaw += dyaw_deg * kDeg;
      return q;
    };
  // Never without a file held.
  tr.odometry(at(1.0, 0.0), 0.1);
  EXPECT_FALSE(tr.pose_file_left());
  EXPECT_FALSE(tr.pose_file_held());
  // Held at the odometry of the write: 4 cm is still the place, 6 cm is not.
  tr.odometry(kOdomBase, 0.2);
  tr.pose_file_holds(kOdomBase);
  EXPECT_TRUE(tr.pose_file_held());
  tr.odometry(at(0.04, 0.0), 0.3);
  EXPECT_FALSE(tr.pose_file_left());
  tr.odometry(at(0.06, 0.0), 0.4);
  EXPECT_TRUE(tr.pose_file_left());
  // Once.
  EXPECT_FALSE(tr.pose_file_left());
  EXPECT_FALSE(tr.pose_file_held());
  tr.odometry(kOdomBase, 0.5);
  EXPECT_FALSE(tr.pose_file_left());
  // Yaw: 2 deg is still the place, 4 deg is not.
  tr.pose_file_holds(kOdomBase);
  tr.odometry(at(0.0, 2.0), 0.6);
  EXPECT_FALSE(tr.pose_file_left());
  tr.odometry(at(0.0, 4.0), 0.7);
  EXPECT_TRUE(tr.pose_file_left());
  // An odometry jump (a VIO restart to the origin) is leaving too.
  tr.odometry(kOdomBase, 0.8);
  tr.pose_file_holds(kOdomBase);
  tr.odometry(Transform2{0.0, 0.0, 0.0}, 0.9);
  EXPECT_TRUE(tr.pose_file_left());
  // A reset of the position does not drop the file.
  tr.odometry(kOdomBase, 1.0);
  tr.pose_file_holds(kOdomBase);
  tr.reset("test");
  EXPECT_TRUE(tr.pose_file_held());
  tr.odometry(at(0.2, 0.0), 1.1);
  EXPECT_TRUE(tr.pose_file_left());
}

// --- pose file --------------------------------------------------------------------

class PoseFile : public ::testing::Test
{
protected:
  void SetUp() override
  {
    dir_ = std::filesystem::temp_directory_path() /
      ("course_pose_file_" + std::to_string(::getpid()) + "_" +
      ::testing::UnitTest::GetInstance()->current_test_info()->name());
    path_ = (dir_ / "sub" / "pose.yaml").string();
  }
  void TearDown() override
  {
    std::error_code ec;
    std::filesystem::remove_all(dir_, ec);
  }
  static RememberedPose sample()
  {
    RememberedPose p;
    p.course = "hall";
    p.map_hash = "0123456789abcdef";
    p.x = -1.2175;
    p.y = 2.2;
    p.yaw_deg = 179.5;
    p.sigma_along_m = 0.012;
    p.sigma_across_m = 0.002;
    p.sigma_yaw_deg = 0.05;
    p.wall_time = "2026-12-10T00:00:00Z";
    return p;
  }
  void write_text(const std::string & text)
  {
    std::filesystem::create_directories(std::filesystem::path(path_).parent_path());
    std::ofstream f(path_);
    f << text;
  }
  std::string text_with(const std::string & key, const std::string & value)
  {
    EXPECT_TRUE(write_pose_file(path_, sample()));
    std::ifstream f(path_);
    std::string line, out;
    while (std::getline(f, line)) {
      if (line.rfind(key + ":", 0) == 0) {
        if (!value.empty()) {
          out += key + ": " + value + "\n";
        }
      } else {
        out += line + "\n";
      }
    }
    return out;
  }
  bool read(std::string & error)
  {
    RememberedPose out;
    return read_pose_file(path_, "hall", "0123456789abcdef", out, &error);
  }

  std::filesystem::path dir_;
  std::string path_;
};

TEST_F(PoseFile, RoundTripAndNoTemporaryLeft)
{
  std::string error;
  ASSERT_TRUE(write_pose_file(path_, sample(), &error)) << error;
  RememberedPose out;
  ASSERT_TRUE(read_pose_file(path_, "hall", "0123456789abcdef", out, &error)) << error;
  EXPECT_EQ(out.format, kPoseFileFormat);
  EXPECT_EQ(out.course, "hall");
  EXPECT_NEAR(out.x, -1.2175, 1e-9);
  EXPECT_NEAR(out.y, 2.2, 1e-9);
  EXPECT_NEAR(out.yaw_deg, 179.5, 1e-9);
  EXPECT_NEAR(out.sigma_along_m, 0.012, 1e-12);
  EXPECT_NEAR(out.sigma_across_m, 0.002, 1e-12);
  EXPECT_NEAR(out.sigma_yaw_deg, 0.05, 1e-12);
  EXPECT_EQ(out.wall_time, "2026-12-10T00:00:00Z");
  std::size_t files = 0;
  for (const auto & e : std::filesystem::directory_iterator(std::filesystem::path(path_).parent_path())) {
    (void)e;
    ++files;
  }
  EXPECT_EQ(files, 1u);   // the temporary file was renamed
  // Overwritten in place.
  auto p = sample();
  p.x = 3.0;
  ASSERT_TRUE(write_pose_file(path_, p, &error)) << error;
  ASSERT_TRUE(read_pose_file(path_, "hall", "0123456789abcdef", out, &error)) << error;
  EXPECT_NEAR(out.x, 3.0, 1e-12);
}

TEST_F(PoseFile, EachWayItIsInvalid)
{
  std::string error;
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("no pose file"), std::string::npos) << error;

  write_text("format: 1\nthis is not yaml\n");
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("not 'key: value'"), std::string::npos) << error;

  write_text(text_with("sigma_yaw_deg", ""));
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("no sigma_yaw_deg"), std::string::npos) << error;

  write_text(text_with("x", "abc"));
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("x is not a number"), std::string::npos) << error;

  write_text(text_with("y", "nan"));
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("y is not a number"), std::string::npos) << error;

  write_text(text_with("format", "2"));
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("format 2"), std::string::npos) << error;

  write_text(text_with("sigma_across_m", "-0.1"));
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("negative sigma"), std::string::npos) << error;

  write_text(text_with("course", "\"other\""));
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("course 'other'"), std::string::npos) << error;

  write_text(text_with("map_hash", "\"ffffffffffffffff\""));
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("the course was changed"), std::string::npos) << error;

  write_text(text_with("wall_time", "\"unterminated"));
  EXPECT_FALSE(read(error));
  EXPECT_NE(error.find("bad quoting"), std::string::npos) << error;
}

TEST(RememberedPrior, FileSigmasWithAFloor)
{
  RememberedPose p;
  p.x = 1.0;
  p.y = -2.0;
  p.yaw_deg = 90.0;
  p.sigma_along_m = 0.002;
  p.sigma_across_m = 0.2;
  p.sigma_yaw_deg = 0.04;
  Transform2 b;
  Mat3 cov;
  remembered_prior(p, 0.05, 3.0 * kDeg, b, cov);
  EXPECT_NEAR(b.x, 1.0, 1e-12);
  EXPECT_NEAR(b.y, -2.0, 1e-12);
  EXPECT_NEAR(b.yaw, 90.0 * kDeg, 1e-12);
  const RoverSigmas s = rover_sigmas(cov, b.yaw);
  EXPECT_NEAR(s.along, 0.05, 1e-9);   // floor
  EXPECT_NEAR(s.across, 0.2, 1e-9);   // the file's, larger
  EXPECT_NEAR(s.yaw, 3.0 * kDeg, 1e-9);
  // Heading 90 deg: along is course y.
  EXPECT_NEAR(std::sqrt(cov[4]), 0.05, 1e-9);
  EXPECT_NEAR(std::sqrt(cov[0]), 0.2, 1e-9);
}

TEST(LaneMapHash, StableAndSensitive)
{
  const std::vector<std::string> kinds{"line", "lane"}, labels{"a", "b"};
  const std::vector<int64_t> rgb{1, 2}, counts{2, 2};
  const std::vector<double> widths{0.02, 0.4}, xy{0, 0, 1, 0, 0, 1, 1, 1};
  const std::string h = lane_map_hash(kinds, labels, rgb, widths, counts, xy);
  EXPECT_EQ(h.size(), 16u);
  EXPECT_EQ(h, lane_map_hash(kinds, labels, rgb, widths, counts, xy));
  auto xy2 = xy;
  xy2[3] += 0.001;   // a point moved by 1 mm
  EXPECT_NE(h, lane_map_hash(kinds, labels, rgb, widths, counts, xy2));
  auto labels2 = labels;
  labels2[1] = "c";
  EXPECT_NE(h, lane_map_hash(kinds, labels2, rgb, widths, counts, xy));
}

}  // namespace
}  // namespace course_map
