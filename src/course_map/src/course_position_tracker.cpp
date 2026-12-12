#include "course_map/course_position_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace course_map
{

namespace
{

std::string fixed(double v, int decimals)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
  return buf;
}

constexpr double kDeg = M_PI / 180.0;

}  // namespace

const char * position_name(Position p)
{
  switch (p) {
    case Position::kUnknown: return "unknown";
    case Position::kUnconfirmed: return "unconfirmed";
    case Position::kConfirmed: return "confirmed";
  }
  return "unknown";
}

const char * source_name(Source s)
{
  switch (s) {
    case Source::kNone: return "";
    case Source::kMarkers: return "markers";
    case Source::kPlace: return "place";
    case Source::kPose: return "pose";
    case Source::kRemembered: return "remembered";
    case Source::kInitialPose: return "initial_pose";
  }
  return "";
}

CoursePositionTracker::CoursePositionTracker(const TrackerOptions & options)
: o_(options), filter_(options.filter)
{
}

void CoursePositionTracker::set_position(Position p, const std::string & detail)
{
  position_ = p;
  detail_ = detail;
}

void CoursePositionTracker::set_prior(
  const Transform2 & base, const Mat3 & cov, const Transform2 & q, double t, Source source)
{
  Transform2 state;
  Mat3 state_cov;
  state_from_prior(base, cov, q, state, state_cov);
  filter_.init(state, state_cov, t);
  have_q_ = true;
  last_q_ = q;
  motion_anchor_ = q;
  have_view_anchor_ = false;
  prior_t_ = t;
  awaiting_support_ = true;
  accepted_since_prior_ = 0;
  frames_since_prior_ = 0;
  recent_ambiguous_.clear();
  support_.clear();
  low_support_ = false;
  distance_since_support_ = 0.0;
  source_ = source;
  fallback_.clear();
  set_position(Position::kUnconfirmed,
    std::string("position from ") + source_name(source) + ", not yet backed by lane lines");
  evaluate(t);
}

double CoursePositionTracker::marker_fit(
  const Transform2 & z, const Mat3 & R, const Transform2 & q, bool have_q, double t)
{
  last_fit_t_ = std::max(last_fit_t_, t);
  double w = 0.0;
  if (!confirmed() || !filter_.initialised()) {
    // Not confirmed: the fit replaces the state. Mixing it with a prior
    // (a remembered pose metres off) would give a position between the two.
    filter_.init(z, R, t);
    source_ = Source::kMarkers;
    have_view_anchor_ = false;
    support_.clear();
    low_support_ = false;
    if (have_q) {
      last_q_ = q;
      have_q_ = true;
      motion_anchor_ = q;
    }
  } else {
    if (have_q) {
      motion_to(q, t);
    }
    w = filter_.update_fit(z, R, t);
  }
  distance_since_support_ = 0.0;
  awaiting_support_ = false;
  fallback_.clear();
  set_position(Position::kConfirmed, "confirmed by a marker fit");
  return w;
}

void CoursePositionTracker::reset(const std::string & detail)
{
  filter_.reset();
  have_view_anchor_ = false;
  source_ = Source::kNone;
  awaiting_support_ = false;
  accepted_since_prior_ = 0;
  frames_since_prior_ = 0;
  recent_ambiguous_.clear();
  support_.clear();
  low_support_ = false;
  distance_since_support_ = 0.0;
  fallback_.clear();
  set_position(Position::kUnknown, detail);
}

LaneUpdate CoursePositionTracker::lane_pose(
  const Transform2 & z, const Mat3 & Rz, const Transform2 & q, double t)
{
  last_lane_t_ = std::max(last_lane_t_, t);
  LaneUpdate up;
  if (!known() || !filter_.initialised()) {
    return up;
  }
  // The motion noise comes from odometry() with the newest odometry; q here
  // is the odometry at the (older) image stamp.
  // The same view again (the rover has not moved since the last new view):
  // covariance intersection, not new information.
  bool same = false;
  if (have_view_anchor_ && o_.same_view_xy_m > 0.0 && o_.same_view_yaw_rad > 0.0) {
    const double dyaw = std::abs(std::remainder(q.yaw - view_anchor_.yaw, 2.0 * M_PI));
    same = std::hypot(q.x - view_anchor_.x, q.y - view_anchor_.y) <= o_.same_view_xy_m &&
      dyaw <= o_.same_view_yaw_rad;
  }
  up = filter_.update_lane(z, Rz, q, t, same);
  if (up.accepted) {
    if (same) {
      ++lane_same_view_;
    } else {
      view_anchor_ = q;
      have_view_anchor_ = true;
    }
    ++lane_accepted_;
    ++accepted_since_prior_;
    recent_ambiguous_.push_back(false);
    while (recent_ambiguous_.size() > std::max<std::size_t>(1, o_.confirm_min_lane_poses)) {
      recent_ambiguous_.pop_front();
    }
    distance_since_support_ = 0.0;
    awaiting_support_ = false;
  } else {
    ++lane_rejected_;
  }
  // The pose counts its own frame (whatever its point count): the frame
  // report (lane_frame with had_pose) adds nothing.
  if (o_.count_lane_support) {
    support_entry(up.accepted);
  }
  evaluate(t);
  return up;
}

void CoursePositionTracker::support_entry(bool accepted)
{
  if (accepted) {
    ++stop_accepted_;
  } else {
    ++stop_refused_;
  }
  support_.push_back(accepted);
  while (support_.size() > std::max<std::size_t>(1, o_.support_window)) {
    support_.pop_front();
  }
  if (low_support_) {
    ++low_support_frames_;
  }
}

void CoursePositionTracker::lane_frame(bool had_pose, bool ambiguous, double t, bool enough_points)
{
  last_lane_t_ = std::max(last_lane_t_, t);
  if (!known()) {
    return;
  }
  ++frames_since_prior_;
  // A frame without a pose that had enough points for a fit: refused. A frame
  // with a pose counted itself in lane_pose.
  if (!had_pose && enough_points) {
    support_entry(false);
  }
  if (ambiguous) {
    ++lane_ambiguous_;
    recent_ambiguous_.push_back(true);
    while (recent_ambiguous_.size() > std::max<std::size_t>(1, o_.confirm_min_lane_poses)) {
      recent_ambiguous_.pop_front();
    }
  }
  evaluate(t);
}

void CoursePositionTracker::motion_to(const Transform2 & q, double t)
{
  (void)t;
  // Distance from an anchor, not the sum of every tick: odometry jitter at
  // standstill is not driving.
  if (have_q_) {
    const double d = std::hypot(q.x - motion_anchor_.x, q.y - motion_anchor_.y);
    if (d > o_.motion_step_m) {
      filter_.predict_motion(q, d);
      distance_since_support_ += d;
      motion_anchor_ = q;
    }
  } else {
    motion_anchor_ = q;
  }
  last_q_ = q;
  have_q_ = true;
}

void CoursePositionTracker::odometry(const Transform2 & q, double t)
{
  // Standstill (for the remembered pose), whatever the position.
  const double dyaw = std::abs(std::remainder(q.yaw - still_anchor_.yaw, 2.0 * M_PI));
  if (!have_still_anchor_ || std::hypot(q.x - still_anchor_.x, q.y - still_anchor_.y) > o_.standstill_xy_m ||
    dyaw > o_.standstill_yaw_rad)
  {
    have_still_anchor_ = true;
    still_anchor_ = q;
    still_since_ = t;
    pose_file_written_this_stop_ = false;
    stop_accepted_ = 0;
    stop_refused_ = 0;
  }
  // No time drift once the rover has stood for standstill_s: the
  // state course -> odom cannot change while the odometry and the rover
  // stand. The updates between two ticks keep this setting.
  filter_.set_time_drift(t - still_since_ < o_.standstill_s);
  if (!known() || !filter_.initialised()) {
    last_q_ = q;
    motion_anchor_ = q;
    have_q_ = true;
    return;
  }
  motion_to(q, t);
  filter_.predict(t);
  evaluate(t);
}

Transform2 CoursePositionTracker::base() const
{
  return compose(filter_.state(), last_q_);
}

Mat3 CoursePositionTracker::base_covariance() const
{
  Transform2 b;
  Mat3 c;
  base_from_state(filter_.state(), filter_.covariance(), last_q_, b, c);
  return c;
}

RoverSigmas CoursePositionTracker::sigmas() const
{
  if (!filter_.initialised()) {
    return {};
  }
  return rover_sigmas(base_covariance(), base().yaw);
}

double CoursePositionTracker::support_share() const
{
  if (support_.empty()) {
    return std::nan("");
  }
  const auto a = std::count(support_.begin(), support_.end(), true);
  return static_cast<double>(a) / static_cast<double>(support_.size());
}

void CoursePositionTracker::evaluate(double t)
{
  if (!known() || !filter_.initialised()) {
    return;
  }
  const RoverSigmas s = sigmas();
  const std::string sig = "sigma along " + fixed(s.along, 3) + " m, across " + fixed(s.across, 3) +
    " m, yaw " + fixed(s.yaw / kDeg, 2) + " deg";
  const double share = support_share();
  const std::size_t window = std::max<std::size_t>(1, o_.support_window);
  const std::string share_text = std::to_string(std::count(support_.begin(), support_.end(), true)) + " of the last " +
    std::to_string(support_.size()) + " lane frames gave an accepted lane pose";
  if (position_ == Position::kConfirmed) {
    bool lost_support = false;
    // Time since the newest lane frame or marker fit (a confirmed position
    // has had one of them).
    const double silent = t - std::max(last_lane_t_, last_fit_t_);
    if (support_.size() >= window && share < o_.support_min_share) {
      set_position(Position::kUnconfirmed, "no longer backed: only " + share_text + " (need " +
        fixed(100.0 * o_.support_min_share, 0) + " %)");
      lost_support = true;
    } else if (refused_streak()) {
      set_position(Position::kUnconfirmed, "no longer backed: the last " + std::to_string(o_.support_streak) +
        " lane frames gave no accepted lane pose");
      lost_support = true;
    } else if (o_.lane_silent_s > 0.0 && silent > o_.lane_silent_s) {
      set_position(Position::kUnconfirmed, std::string("no longer backed: no lane frame") +
        (o_.markers_in_use ? " and no marker fit" : "") + " for " + fixed(silent, 1) +
        " s (lane camera or lane node silent)");
    } else if (s.across > o_.unconfirm_sigma_across_m) {
      set_position(Position::kUnconfirmed, "no longer backed: sigma across " + fixed(s.across, 3) +
        " m above " + fixed(o_.unconfirm_sigma_across_m, 3) + " m");
    } else if (distance_since_support_ > o_.unconfirm_distance_m) {
      set_position(Position::kUnconfirmed, "no longer backed: no lane pose and no marker fit over " +
        fixed(distance_since_support_, 1) + " m of driving");
    } else {
      return;
    }
    // Backing has to be earned again: count from here.
    if (lost_support) {
      widen();
      fallback_ = detail_ + "; covariance widened by " + fixed(o_.widen_sigma_xy_m, 2) + " m / " +
        fixed(o_.widen_sigma_yaw_rad / kDeg, 1) + " deg";
    } else {
      fallback_ = detail_;
    }
    accepted_since_prior_ = 0;
    recent_ambiguous_.clear();
    low_support_ = false;
    evaluate(t);   // the low support timer starts now
    return;
  }
  // unconfirmed
  if (s.along > o_.lost_sigma_xy_m || s.across > o_.lost_sigma_xy_m || s.yaw > o_.lost_sigma_yaw_rad) {
    reset("position lost: " + sig + " beyond half the lane search window (" +
      fixed(o_.lost_sigma_xy_m, 2) + " m, " + fixed(o_.lost_sigma_yaw_rad / kDeg, 1) + " deg)");
    return;
  }
  if (awaiting_support_ && accepted_since_prior_ == 0 && t - prior_t_ > o_.confirm_timeout_s &&
    frames_since_prior_ >= o_.timeout_min_frames)
  {
    reset("the given position does not agree with the lines in view: no lane pose accepted in " +
      fixed(t - prior_t_, 0) + " s (" + std::to_string(frames_since_prior_) + " frames)");
    return;
  }
  // Counted lane frames keep arriving and too few agree with the
  // position: unknown after confirm_timeout_s of that.
  const bool low = !support_.empty() && support_.size() >= o_.timeout_min_frames && share < o_.support_min_share;
  if (low && !low_support_) {
    low_support_ = true;
    low_support_since_ = t;
    low_support_frames_ = 0;
  } else if (!low) {
    low_support_ = false;
  }
  if (low_support_ && t - low_support_since_ > o_.confirm_timeout_s &&
    low_support_frames_ >= o_.timeout_min_frames)
  {
    reset("the position does not agree with the lines in view: " + share_text + " (need " +
      fixed(100.0 * o_.support_min_share, 0) + " %) for " + fixed(t - low_support_since_, 0) + " s");
    return;
  }
  const bool any_ambiguous =
    std::find(recent_ambiguous_.begin(), recent_ambiguous_.end(), true) != recent_ambiguous_.end();
  const bool supported = support_.empty() || share >= o_.support_min_share;
  if (accepted_since_prior_ >= o_.confirm_min_lane_poses && !any_ambiguous && supported &&
    s.across <= o_.confirm_sigma_across_m && s.yaw <= o_.confirm_sigma_yaw_rad)
  {
    fallback_.clear();
    set_position(Position::kConfirmed, "backed by lane lines (" + std::to_string(accepted_since_prior_) +
      " lane poses)");
    return;
  }
  std::string why = (fallback_.empty() ? std::string("position from ") + source_name(source_) :
    fallback_) + "; not yet backed by lane lines: " + std::to_string(accepted_since_prior_) + " of " +
    std::to_string(o_.confirm_min_lane_poses) + " lane poses, " + sig;
  if (any_ambiguous) {
    why += ", lane search ambiguous";
  }
  if (!supported) {
    why += ", only " + share_text;
  }
  detail_ = why;
}

bool CoursePositionTracker::refused_streak() const
{
  const std::size_t n = o_.support_streak;
  if (n == 0 || support_.size() < n) {
    return false;
  }
  return std::none_of(support_.end() - static_cast<std::ptrdiff_t>(n), support_.end(), [](bool a) {return a;});
}

void CoursePositionTracker::widen()
{
  if (!filter_.initialised() || !(o_.widen_sigma_xy_m > 0.0 || o_.widen_sigma_yaw_rad > 0.0)) {
    return;
  }
  // The start sigmas in the rover frame, as base covariance, into the state
  // frame (linear: the state covariance of a prior with that covariance).
  const Transform2 b = base();
  const Mat3 add = cov_from_rover_sigmas(o_.widen_sigma_xy_m, o_.widen_sigma_xy_m, o_.widen_sigma_yaw_rad, b.yaw);
  Transform2 st;
  Mat3 q;
  state_from_prior(b, add, last_q_, st, q);
  filter_.add_covariance(q);
  // The next lane pose is a new view (a Kalman update), as after a prior.
  have_view_anchor_ = false;
}

bool CoursePositionTracker::pose_file_solid() const
{
  return confirmed() && (o_.pose_file_min_accepted == 0 ||
         (stop_accepted_ >= o_.pose_file_min_accepted && stop_refused_ == 0));
}

void CoursePositionTracker::pose_file_holds(const Transform2 & q)
{
  pose_file_held_ = true;
  pose_file_q_ = q;
}

bool CoursePositionTracker::pose_file_left()
{
  if (!pose_file_held_ || !have_q_) {
    return false;
  }
  const double dyaw = std::abs(std::remainder(last_q_.yaw - pose_file_q_.yaw, 2.0 * M_PI));
  if (std::hypot(last_q_.x - pose_file_q_.x, last_q_.y - pose_file_q_.y) <= o_.pose_file_leave_xy_m &&
    dyaw <= o_.pose_file_leave_yaw_rad)
  {
    return false;
  }
  pose_file_held_ = false;
  return true;
}

bool CoursePositionTracker::pose_file_due(double t)
{
  if (!confirmed() || !have_still_anchor_ || pose_file_written_this_stop_) {
    return false;
  }
  if (t - still_since_ < o_.standstill_s) {
    return false;
  }
  if (!pose_file_solid()) {
    return false;
  }
  pose_file_written_this_stop_ = true;
  return true;
}

}  // namespace course_map
