// The rover's position on the course and how far it is backed by what the
// camera sees: the state machine of course_localizer around the filter
// (course_map/course_map_filter.hpp). No ROS dependencies, so the node, the
// unit tests (test/test_course_position_tracker.cpp) and the replay of
// driven routes (test/study_lane_start.cpp, replay) run the same rules.
//
// Position:
//   unknown      no estimate; nothing is sent.
//   unconfirmed  an estimate from a prior (a named place, a given pose, the
//                remembered pose, an initial pose from an operator tool) or
//                a confirmed position that lost its backing; course -> map
//                is sent (the lane node and the operator's view need it).
//   confirmed    backed by lane lines (or by a marker fit).
// Transitions:
//   prior                      -> unconfirmed (filter state from the prior,
//                                 state_from_prior)
//   unconfirmed -> confirmed   confirm_min_lane_poses lane poses accepted
//                              since the prior, none of the last
//                              confirm_min_lane_poses lane outcomes flagged
//                              ambiguous, sigma across <= confirm_sigma_across_m
//                              and sigma yaw <= confirm_sigma_yaw_rad (sigma
//                              along is reported, not required: parallel
//                              lines cannot give it), and of the last
//                              support_window counted lane frames (see
//                              Support window below) at least
//                              support_min_share gave an accepted lane pose
//   valid marker fit           -> confirmed; it replaces the state unless the
//                                 position is confirmed (then covariance
//                                 intersection with it)
//   confirmed -> unconfirmed   sigma across > unconfirm_sigma_across_m, or no
//                              lane pose accepted and no marker fit over
//                              unconfirm_distance_m of driving, or a full
//                              support_window of counted lane frames below
//                              support_min_share accepted, or the last
//                              support_streak counted lane frames all
//                              without an accepted lane pose, or no lane
//                              frame and no marker fit for more than
//                              lane_silent_s (see Lane camera silence below).
//                              On the support rules (share and streak) the
//                              covariance is widened once by widen_sigma_xy_m
//                              / widen_sigma_yaw_rad (rover frame; the start
//                              sigmas), so that the lane node's search window
//                              opens again; then the rules of a prior apply
//                              (confirm_min_lane_poses lane poses to confirm,
//                              unknown after confirm_timeout_s of low support)
//   unconfirmed -> unknown     sigma along or across > lost_sigma_xy_m or sigma
//                              yaw > lost_sigma_yaw_rad (half the lane node's
//                              largest search window), or confirm_timeout_s
//                              after a prior with lane frames arriving and no
//                              lane pose accepted, or confirm_timeout_s with
//                              counted lane frames arriving and their
//                              accepted share below support_min_share
//                              (the position does not agree with the lines in
//                              view)
// Lane poses: a lane pose from the same view as the last one fused as a new
// view (odometry within same_view_xy_m and same_view_yaw_rad of it) is
// fused by covariance intersection after the same gate (the same lines
// from the same place carry the same error, frame after frame); otherwise
// a Kalman update, and its odometry becomes the view anchor. A same-view
// pose counts as accepted for confirmation and for the support share.
// Support window and stop counters (count_lane_support): every lane frame
// counts once, from the one call that knows its outcome. A lane pose counts
// itself when it is handled (lane_pose): gate-accepted -> an accepted entry,
// gate-refused -> a refused entry, whatever its point count. A frame without
// a pose counts in lane_frame (had_pose false): refused when it had enough
// points for a fit, else for neither side. lane_frame with had_pose true
// adds nothing to the window. So the order of a frame's pose and its frame
// report (two topics in course_localizer) does not matter, and no flag is
// shared between them. A pose dropped before the tracker (no TF at its
// stamp) counts for neither side.
// Lane camera silence: every lane_pose and lane_frame call is a sign of life
// of the lane camera and lane node, whatever its outcome and whatever the
// position (a frame without a pose is the camera seeing no line, not
// silence); every marker_fit is one of the markers. A confirmed position
// with neither for more than lane_silent_s (t of the call minus the newest
// of those times) becomes unconfirmed: a sensor fault, so no widening (the
// estimate is not contradicted, only no longer backed). Checked on every
// call, odometry() included, so also while no lane message comes and while
// the rover stands. Only a confirmed position is touched.
// Sigmas are those of the rover's pose (base in the course frame, H P H^T),
// along and across its heading.
// Standing: after standstill_s with the odometry still (the standstill
// detector below) the filter's time drift is off until the odometry moves
// again, so standing alone never changes the sigmas or the position state
// (a direction no lane pose observes, as along at start, would otherwise
// grow without bound).
// Remembered pose: written once per stop on solid ground (pose_file_due) and
// true only while the rover stands where it was written: once the odometry
// is more than pose_file_leave_xy_m / pose_file_leave_yaw_rad from the
// odometry at the write (pose_file_holds), pose_file_left says so once and
// the caller removes the file. A file found at start is tied to the first
// odometry the same way. An odometry jump (a VIO restart) counts as leaving.
#pragma once

#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <string>

#include "course_map/course_map_filter.hpp"

namespace course_map
{

enum class Position {kUnknown, kUnconfirmed, kConfirmed};
enum class Source {kNone, kMarkers, kPlace, kPose, kRemembered, kInitialPose};

const char * position_name(Position p);
const char * source_name(Source s);

struct TrackerOptions
{
  FilterOptions filter;
  std::size_t confirm_min_lane_poses{5};
  double confirm_sigma_across_m{0.03};
  double confirm_sigma_yaw_rad{1.5 * M_PI / 180.0};
  double unconfirm_sigma_across_m{0.08};
  double unconfirm_distance_m{4.0};
  double lost_sigma_xy_m{0.25};                  // half of acquire_max_xy_m (0.5)
  double lost_sigma_yaw_rad{12.5 * M_PI / 180.0};   // half of acquire_max_yaw_deg (25)
  double confirm_timeout_s{20.0};
  std::size_t timeout_min_frames{5};             // lane frames since the prior for the timeout rule
  // Standstill (the remembered pose and the time noise): odometry within
  // these of where it was for standstill_s. Once the rover has stood that
  // long the filter's time drift is off: course -> odom changes
  // only when the odometry departs from the rover's true motion, and a
  // standing odometry does not; odometry that creeps leaves the anchor and
  // counts again, with time and with distance.
  double standstill_s{2.0};
  double standstill_xy_m{0.005};
  double standstill_yaw_rad{0.3 * M_PI / 180.0};
  // Driven distance (motion noise, unconfirm_distance_m): counted when the
  // odometry is more than this from where it was last counted.
  double motion_step_m{0.01};
  // Share of counted lane frames (each lane pose, gate-accepted or refused,
  // and each frame without a pose that had enough points for a fit; the
  // caller decides) whose pose the filter accepted, over the last
  // support_window of them.
  // Lane poses make support entries only when the caller reports every lane
  // frame (lane_frame; course_localizer: with lane_status_topic); off, the
  // support window stays empty and the support rules do not apply.
  bool count_lane_support{true};
  // Measured on the replays (design.md): normal driving >= 0.95, a rover
  // carried to a look-alike straight 0.00 once it drives on.
  std::size_t support_window{20};
  double support_min_share{0.5};
  // Support lost on a streak too: the last support_streak counted lane
  // frames all without an accepted lane pose (0 = off). Measured on
  // real frames (design.md): a wrong state with a small sigma refuses every
  // good fit after it (14 in a row in R1) while the share stays above 50 %
  // for 20 frames.
  std::size_t support_streak{5};
  // Added once (rover frame) to the covariance when support is lost (0 = off).
  double widen_sigma_xy_m{0.10};
  double widen_sigma_yaw_rad{10.0 * M_PI / 180.0};
  // Remembered pose only on solid ground: since the stop at least
  // pose_file_min_accepted counted lane frames gave an accepted lane pose and
  // none counted as refused (0 = no lane condition).
  std::size_t pose_file_min_accepted{5};
  // The file describes the rover only where it was written: withdrawn once
  // the odometry is more than these from the odometry at the write
  // (course_localizer: remembered_min_sigma_*, the floor sigmas of the
  // remembered prior; inside them the file is still a valid prior).
  double pose_file_leave_xy_m{0.05};
  double pose_file_leave_yaw_rad{3.0 * M_PI / 180.0};
  // Same view: a lane pose whose odometry is within these of the last lane
  // pose fused as a new view (0 = off: every lane pose is a new view).
  double same_view_xy_m{0.02};
  double same_view_yaw_rad{1.0 * M_PI / 180.0};
  // Lane camera silence (0 = off): confirmed -> unconfirmed after more than
  // this without a lane frame and without a marker fit. Measured in the
  // simulator: lane frames 0.26 to 0.29 s apart (median), p99 below 0.9 s,
  // the largest gap 1.5 s.
  double lane_silent_s{2.0};
  // Markers in use (course_localizer: use_markers): the silence reason then
  // names the marker fits too. Wording only.
  bool markers_in_use{false};
};

class CoursePositionTracker
{
public:
  explicit CoursePositionTracker(const TrackerOptions & options = TrackerOptions{});

  // A prior: base in the course frame with its covariance (course frame), q =
  // ref -> base (odom -> base) at that moment, t in seconds.
  void set_prior(const Transform2 & base, const Mat3 & cov, const Transform2 & q, double t, Source source);
  // A valid marker fit as course -> ref (fit composed with map -> ref); q =
  // ref -> base now (for the motion noise; have_q false when unknown).
  // Returns the weight of the old state (covariance intersection), 0 when the
  // fit replaced the state (the position was not confirmed).
  double marker_fit(const Transform2 & z, const Mat3 & R, const Transform2 & q, bool have_q, double t);
  // Drop everything: position unknown; detail says why.
  void reset(const std::string & detail);
  // A lane pose (base in course at the image stamp) with q = ref -> base at
  // that stamp. Ignored (not accepted) while unknown. No motion noise here
  // (q is older than the newest odometry): that comes from odometry().
  LaneUpdate lane_pose(const Transform2 & z, const Mat3 & Rz, const Transform2 & q, double t);
  // One frame processed by the lane node: had_pose, it gave a lane pose (that
  // pose counts itself in lane_pose; nothing for the support window here);
  // ambiguous: its search found two different solutions; enough_points: it
  // had enough points for a fit (a frame without a pose then counts as a
  // refused support entry; with too few, for neither side). Every frame
  // counts for frames_since_prior. A frame the caller cannot pair with its
  // outcome: had_pose false, enough_points false (a frame only).
  void lane_frame(bool had_pose, bool ambiguous, double t, bool enough_points = false);
  // Odometry (ref -> base) now, called regularly (course_localizer: 10 Hz):
  // motion noise for the distance driven, the time noise, the transitions.
  void odometry(const Transform2 & q, double t);

  Position position() const {return position_;}
  Source source() const {return source_;}
  bool confirmed() const {return position_ == Position::kConfirmed;}
  bool known() const {return position_ != Position::kUnknown;}
  const std::string & detail() const {return detail_;}
  const CourseMapFilter & filter() const {return filter_;}
  // Base in the course frame through the state at the newest odometry, and
  // its covariance (course frame); sigmas along / across its heading.
  bool have_odometry() const {return have_q_;}
  const Transform2 & last_odometry() const {return last_q_;}
  Transform2 base() const;
  Mat3 base_covariance() const;
  RoverSigmas sigmas() const;
  std::size_t accepted_since_prior() const {return accepted_since_prior_;}
  std::size_t frames_since_prior() const {return frames_since_prior_;}
  double distance_since_support() const {return distance_since_support_;}
  std::size_t lane_accepted() const {return lane_accepted_;}
  std::size_t lane_rejected() const {return lane_rejected_;}
  std::size_t lane_ambiguous() const {return lane_ambiguous_;}
  // Accepted lane poses fused as the same view again (included in lane_accepted).
  std::size_t lane_same_view() const {return lane_same_view_;}
  // Support share over the last support_window counted lane frames (NaN
  // when there is none) and how many frames it covers.
  double support_share() const;
  std::size_t support_frames() const {return support_.size();}

  // True once per stop: confirmed, the odometry has not moved for
  // standstill_s, and since the stop at least pose_file_min_accepted counted
  // lane frames gave an accepted lane pose and none counted as refused (then
  // the remembered pose is written).
  bool pose_file_due(double t);
  // The lane condition of pose_file_due alone (confirmed and, since the
  // stop, enough accepted lane frames and none refused): for the write at
  // shutdown.
  bool pose_file_solid() const;
  // The pose file on disk describes the rover at odometry q (after a
  // successful write; a file found at start: the first odometry).
  void pose_file_holds(const Transform2 & q);
  // True once, when the newest odometry has left that q by more than
  // pose_file_leave_xy_m or pose_file_leave_yaw_rad: the file no longer
  // describes the rover and is to be removed. An odometry jump (a VIO
  // restart) counts as leaving: the safe side (no file rather than one of
  // another place). False while no file is held.
  bool pose_file_left();
  bool pose_file_held() const {return pose_file_held_;}
  // Counted lane frames since the stop: accepted / refused (support entries).
  std::size_t stop_accepted() const {return stop_accepted_;}
  std::size_t stop_refused() const {return stop_refused_;}

private:
  void motion_to(const Transform2 & q, double t);
  void evaluate(double t);
  bool refused_streak() const;
  void widen();
  void set_position(Position p, const std::string & detail);
  void support_entry(bool accepted);

  TrackerOptions o_;
  CourseMapFilter filter_;
  Position position_{Position::kUnknown};
  Source source_{Source::kNone};
  std::string detail_{"no position yet"};
  std::string fallback_;             // why a confirmed position became unconfirmed

  bool have_q_{false};
  Transform2 last_q_;
  Transform2 motion_anchor_;         // odometry where the driven distance was last counted
  double prior_t_{0.0};
  bool awaiting_support_{false};     // since a prior, no lane pose or marker fit yet
  std::size_t accepted_since_prior_{0};
  std::size_t frames_since_prior_{0};
  std::deque<bool> recent_ambiguous_;   // last lane outcomes: accepted (false) / ambiguous (true)
  double distance_since_support_{0.0};
  std::size_t lane_accepted_{0};
  std::size_t lane_rejected_{0};
  std::size_t lane_ambiguous_{0};
  std::size_t lane_same_view_{0};
  bool have_view_anchor_{false};     // a lane pose was fused as a new view since the state was set
  Transform2 view_anchor_;           // its odometry
  std::deque<bool> support_;         // last lane frames counted: accepted or not
  bool low_support_{false};          // unconfirmed with the share below support_min_share
  double low_support_since_{0.0};
  std::size_t low_support_frames_{0};
  // lane camera silence: t of the newest lane frame / marker fit (-inf: none yet)
  double last_lane_t_{-std::numeric_limits<double>::infinity()};
  double last_fit_t_{-std::numeric_limits<double>::infinity()};

  // standstill
  bool have_still_anchor_{false};
  Transform2 still_anchor_;
  double still_since_{0.0};
  bool pose_file_written_this_stop_{false};
  std::size_t stop_accepted_{0};
  std::size_t stop_refused_{0};
  // the pose file on disk (not touched by reset: the file is there whatever the position)
  bool pose_file_held_{false};
  Transform2 pose_file_q_;
};

}  // namespace course_map
