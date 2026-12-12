/**
 * course_localizer: where the rover is on the course map, from fiducial
 * markers that RTAB-Map detects (RGBD/MarkerDetection) and registers as
 * landmarks.
 *
 * In:   RTAB-Map's `labels` (visualization_msgs/MarkerArray, root namespace,
 *       one update per RTAB-Map update). While someone subscribes, RTAB-Map
 *       adds one TEXT marker per landmark with ns "landmarks", id = landmark
 *       id = -(marker id) and the landmark position in its map frame.
 *       No image subscription: the detection runs inside RTAB-Map on the
 *       image it already has.
 *       The known marker positions come as parameters generated from the
 *       course file by course_map's generator (one source of truth).
 * Out:  TF course -> map, only while the fit is valid;
 *       status (std_msgs/String, latched), "key=value;..." like
 *       /px4_modes/drive_mode_status, `detail` last:
 *         state=initialised;markers_used=2;ids=1,2;seen=1,2;unknown=;
 *         rejected=;rms_m=0.004;max_error_m=0.005;baseline_m=0.90;
 *         x=..;y=..;yaw_deg=..;detail=fit valid
 *       state is `initialised` or `not_initialised`; markers_used and ids
 *       are the markers the transform rests on (0 and empty while not
 *       initialised); seen = known marker ids RTAB-Map has as landmarks,
 *       unknown = landmark ids that are not in the course file; rms_m,
 *       max_error_m and baseline_m describe the last fit attempt; x, y,
 *       yaw_deg (course -> map) only while initialised.
 *
 * Every RTAB-Map update is evaluated on its own: the state follows the
 * landmarks RTAB-Map currently has, so after a reset (landmarks gone) it is
 * `not_initialised` again and course -> map is no longer published.
 * RTAB-Map's own map -> odom is never touched.
 *
 * Lane poses (lane_pose_topic, empty = off, the default): with a topic set,
 * a filter (course_map/course_map_filter.hpp) estimates course -> odom
 * (odom_frame): it starts at the first valid marker fit, takes every later
 * fit (composed with map -> odom from TF, by covariance intersection with R
 * from marker_sigma_*, since RTAB-Map repeats the same landmarks each
 * update) and every lane pose of lane_marking_localizer
 * (geometry_msgs/PoseWithCovarianceStamped of base_frame in course_frame at
 * the image stamp: h(T) = T composed with odom -> base_frame at that stamp
 * from TF), gated on the Mahalanobis distance (chi-square, 3 dof,
 * lane_gate_chi2). course -> map is then that estimate composed with the
 * newest odom -> map, so RTAB-Map's corrections of map -> odom do not move
 * the rover on the course while the lines hold it. When the fit is not
 * valid or the landmarks are gone the filter is dropped and the state is
 * not_initialised, as without lanes. The status then also has, before
 * detail:
 *   lane=on;lane_accepted=..;lane_rejected=..;lane_m2=..;
 *   lane_innov_along_m=..;lane_innov_across_m=..;lane_innov_yaw_deg=..;
 *   marker_fit_weight=..;
 *   fused_minus_fit_along_m=..;fused_minus_fit_across_m=..;fused_minus_fit_yaw_deg=..
 * (innovation of the last lane pose, along and across the rover's heading;
 * marker_fit_weight = how much of the last marker fit the filter took, 0 to
 * 1; fused_minus_fit_along_m / _across_m = base_frame's position through the
 * fused course -> map minus its position through the marker fit, both with
 * the newest map -> odom -> base_frame, along and across the fused heading
 * of base_frame; empty without a valid fit or odom -> base_frame; x, y,
 * yaw_deg are then the fused course -> map as sent). Off, node and status
 * are exactly as before.
 *
 * It also publishes the course's semantic map (lines, lanes, bays, markers,
 * places in course_frame) once at start on semantic_map_topic
 * (visualization_msgs/MarkerArray, reliable + transient local, depth 1),
 * from the semantic_* parameters the generator writes; the marker rules are
 * in course_map/semantic_markers.hpp. Without those parameters, or with
 * semantic_map_topic empty, nothing is published there.
 *
 * Start without markers (change add-marker-free-course-start). The filter
 * runs whenever lane poses are on, start_mode is not `markers` or
 * use_markers is false; it is then owned by a CoursePositionTracker
 * (course_map/course_position_tracker.hpp: position unknown / unconfirmed /
 * confirmed and the rules between them). start_mode: `markers` (default,
 * today), `place` and `pose` (start_pose = [x, y, yaw_deg] of the base in
 * course_frame; the launch file resolves a place name, start_place names it),
 * `remembered` (pose_file), `auto` (remembered if the file is valid, else
 * markers if in use, else unknown). A prior has the sigmas start_sigma_xy_m /
 * start_sigma_yaw_deg (remembered: the file's, at least
 * remembered_min_sigma_*); TEST SETTING test_start_error [along_m, across_m,
 * yaw_deg] is added to the start prior. It enters the filter at the next
 * odometry tick that has odom -> base_frame in TF. A
 * PoseWithCovarianceStamped in course_frame on initial_pose_topic sets a new
 * prior at any time (all-zero covariance: the default sigmas). use_markers
 * false: no labels subscription, no labels timeout. With markers in use only
 * a marker-sourced position is reset by an invalid fit or the labels
 * timeout. course -> map is sent while the position is not unknown;
 * `state=initialised` only while confirmed. pose_topic (10 Hz while not
 * unknown): base_frame in course_frame with the filter's covariance, for the
 * lane node's search window. lane_status_topic (the lane node's status):
 * frames arriving, their points (>= support_min_points counts for the support
 * share) and ambiguous searches, for the confirm, support and timeout rules.
 * Support counting without a flag shared between the two topics (they have
 * no order between them, and one status can cover several frames): a lane
 * pose counts its own frame when it is handled (gate-accepted / refused,
 * whatever its points); a status counts only the frames without a pose, from
 * the lane node's cumulative frames and published counters: one new frame
 * and no new pose -> refused when its points >= support_min_points, else for
 * neither side; one new frame with a pose -> nothing; several new frames and
 * no new pose -> the last as one frame without a pose, the others as frames
 * only; several with a pose -> frames only. Every new frame counts for the
 * timeout rules; acquire=ambiguous marks the last frame (it gave no pose). A
 * lane pose dropped here (wrong frame, no TF) counts for neither side.
 * Without lane_status_topic (markers mode) lane poses make no support
 * entries: the support window stays empty.
 * A lane pose whose odometry is within same_view_xy_m / same_view_yaw_deg of
 * the last lane pose fused as a new view is the same view again: covariance
 * intersection instead of the Kalman update (0 = off).
 * A marker fit replaces the state unless the position is confirmed.
 * Confirmed -> unconfirmed also when the last support_streak counted lane
 * frames gave no accepted lane pose; on losing support (that or
 * the share) the covariance is widened once by the start sigmas.
 * With lane poses on, confirmed -> unconfirmed also after more than
 * lane_silent_s (2.0 s, node clock; 0 = off) without a lane frame (a lane
 * pose handed to the tracker, or a new frame in the lane node's status) and,
 * with markers in use, without a valid marker fit: a silent lane camera or
 * lane node. Checked at every odometry tick, so also while no lane message
 * comes and while the rover stands; no widening.
 * pose_file (empty = off): written once per stop of standstill_s while
 * confirmed (with lane_status_topic: since the stop at least
 * pose_file_min_lane_frames counted lane frames gave an accepted lane pose and
 * none counted as refused) and at shutdown; hash of the semantic_* parameters. The file
 * is true only where it was written: it is removed once the odometry is more
 * than remembered_min_sigma_xy_m / remembered_min_sigma_yaw_deg from the
 * odometry at the write (a file found at start: from the first odometry; an
 * odometry jump counts as leaving), and the next stop on solid ground writes
 * it again. (Not watched in the marker-only mode without the filter, which
 * neither reads nor writes it.) The status
 * then also has, before detail: position, source, sigma_along_m,
 * sigma_across_m, sigma_yaw_deg (rover frame), support_share (with the frames
 * it covers), lane_same_view (lane poses fused as the same view again) and
 * test_start_error when set.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "course_map/course_map_filter.hpp"
#include "course_map/course_pose_file.hpp"
#include "course_map/course_position_tracker.hpp"
#include "course_map/rigid_fit_2d.hpp"
#include "course_map/semantic_markers.hpp"

namespace course_map
{

namespace
{

std::string join(const std::vector<int> & ids)
{
  std::string out;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    out += (i ? "," : "") + std::to_string(ids[i]);
  }
  return out;
}

std::string fixed(double v, int decimals)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
  return buf;
}

}  // namespace

class CourseLocalizer : public rclcpp::Node
{
public:
  explicit CourseLocalizer(const rclcpp::NodeOptions & options)
  : Node("course_localizer", options)
  {
    course_name_ = declare_parameter<std::string>("course_name", "");
    course_frame_ = declare_parameter<std::string>("course_frame", "course");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    const auto labels_topic = declare_parameter<std::string>("labels_topic", "/labels");
    const auto status_topic = declare_parameter<std::string>("status_topic", "/course_localizer/status");

    const auto ids = declare_parameter<std::vector<int64_t>>("marker_ids", std::vector<int64_t>{});
    const auto xs = declare_parameter<std::vector<double>>("marker_x", std::vector<double>{});
    const auto ys = declare_parameter<std::vector<double>>("marker_y", std::vector<double>{});

    // Two markers fix x, y and yaw with one distance left over as a check;
    // one marker leaves the yaw open. Decision 3 of the change.
    options_.min_markers = static_cast<std::size_t>(declare_parameter<int64_t>("min_markers", 2));
    // Yaw error is about (e1 + e2) / baseline. With the per-marker errors
    // measured inside Marker/MaxRange (about 1 cm, see design.md) a 0.5 m
    // baseline keeps it near 2 degrees, inside the 3 degree budget.
    options_.min_baseline_m = declare_parameter<double>("min_baseline_m", 0.5);
    // RMS of the fitted marker positions. Markers inside Marker/MaxRange were
    // within about 1 cm in the sim trials; 3 cm leaves room for that and still
    // rejects a fit that would put the rover more than the 5 cm budget off.
    options_.max_rms_m = declare_parameter<double>("max_rms_m", 0.03);
    // A marker further than this from where the others place it is left out
    // (wrong id, bad estimate). Several times the expected error, well below
    // the spacing of markers on a course (>= 0.5 m).
    options_.inlier_threshold_m = declare_parameter<double>("inlier_threshold_m", 0.10);
    // RTAB-Map sends labels once per update (1 Hz on laptop and Jetson).
    // Ten missed updates mean RTAB-Map is gone or stuck; the position is then
    // unknown rather than old.
    labels_timeout_s_ = declare_parameter<double>("labels_timeout_s", 10.0);
    // course -> map is sent on /tf (not /tf_static) so it can be withdrawn
    // after a reset. 10 Hz with stamps 0.2 s ahead lets lookups at the newest
    // sensor stamps succeed without extrapolation errors (as AMCL does with
    // transform_tolerance).
    const double tf_rate_hz = declare_parameter<double>("tf_rate_hz", 10.0);
    tf_future_dating_s_ = declare_parameter<double>("tf_future_dating_s", 0.2);
    const double status_period_s = declare_parameter<double>("status_period_s", 2.0);

    // Lane poses from the painted lines (lane_marking_localizer). Empty = off.
    const auto lane_topic = declare_parameter<std::string>("lane_pose_topic", "");
    lane_on_ = !lane_topic.empty();
    base_frame_ = declare_parameter<std::string>("base_frame", "ackermann/base_link");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    // The labels come right after RTAB-Map's update; its map -> odom of the
    // same update reaches TF up to one tf_delay (0.05 s) later.
    marker_tf_delay_s_ = declare_parameter<double>("marker_tf_delay_s", 0.1);
    // TEST SETTING (default false): with lane poses, only the first valid
    // marker fit counts (it starts the filter); later fits, valid or not, do
    // not touch it, so odometry and lines alone carry the position. For
    // measuring how far that goes without surveyed markers.
    ignore_fits_after_first_ = declare_parameter<bool>("test_ignore_marker_fits_after_first", false);
    // Error of the marker fit as the rover's position on the course: in the
    // sim 0.05 to 0.15 m across the lane with exact odometry (landmarks and
    // the rover's pose from RTAB-Map's graph), so a lane pose with its
    // centimetres across wins there and the markers hold the position along.
    // A bound, not a per-update noise: repeated fits do not shrink it.
    const double marker_sigma_xy = declare_parameter<double>("marker_sigma_xy_m", 0.05);
    const double marker_sigma_yaw = declare_parameter<double>("marker_sigma_yaw_deg", 1.0) * M_PI / 180.0;
    marker_R_ = {marker_sigma_xy * marker_sigma_xy, 0, 0, 0, marker_sigma_xy * marker_sigma_xy, 0,
      0, 0, marker_sigma_yaw * marker_sigma_yaw};
    FilterOptions fo;
    // Drift of course -> odom = drift of the odometry: a little with time
    // (only while the odometry moves: after standstill_s standing the time
    // term stops), mostly with the distance driven and where the
    // rover is. The per-metre values cover a poor VIO (2 % scale, 0.3 deg
    // per metre heading: the sim_odom_drift test setting); the T265 on the
    // rover is not measured.
    const double q_xy = declare_parameter<double>("process_sigma_xy_m_per_sqrt_s", 0.003);
    const double q_yaw = declare_parameter<double>("process_sigma_yaw_deg_per_sqrt_s", 0.05) * M_PI / 180.0;
    const double q_along = declare_parameter<double>("process_sigma_along_m_per_sqrt_m", 0.02);
    const double q_across = declare_parameter<double>("process_sigma_across_m_per_sqrt_m", 0.01);
    const double q_yaw_m = declare_parameter<double>("process_sigma_yaw_deg_per_sqrt_m", 0.3) * M_PI / 180.0;
    fo.q_xy = q_xy * q_xy;
    fo.q_yaw = q_yaw * q_yaw;
    fo.q_along_per_m = q_along * q_along;
    fo.q_across_per_m = q_across * q_across;
    fo.q_yaw_per_m = q_yaw_m * q_yaw_m;
    // 3 degrees of freedom, 99 %.
    fo.gate_chi2 = declare_parameter<double>("lane_gate_chi2", 11.345);
    lane_tf_timeout_s_ = declare_parameter<double>("lane_tf_timeout_s", 0.05);
    declare_start_parameters(fo);

    if (ids.empty() || ids.size() != xs.size() || ids.size() != ys.size()) {
      throw std::invalid_argument(
        "course_localizer: marker_ids, marker_x and marker_y must be non-empty and of equal length "
        "(generate them from the course file with course_map's course_gen)");
    }
    for (std::size_t i = 0; i < ids.size(); ++i) {
      if (ids[i] <= 0) {
        throw std::invalid_argument("course_localizer: marker ids must be > 0 (RTAB-Map landmark ids are -id)");
      }
      if (!known_.emplace(static_cast<int>(ids[i]), Point2{xs[i], ys[i]}).second) {
        throw std::invalid_argument("course_localizer: duplicate marker id " + std::to_string(ids[i]));
      }
    }
    if (options_.min_markers < 2) {
      throw std::invalid_argument("course_localizer: min_markers must be >= 2 (one marker leaves the yaw open)");
    }

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    status_pub_ = create_publisher<std_msgs::msg::String>(
      status_topic, rclcpp::QoS(1).reliable().transient_local());
    if (use_markers_) {
      labels_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
        labels_topic, rclcpp::QoS(1).reliable(),
        [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) {on_labels(*msg);});
    }
    filter_mode_ = lane_on_ || start_mode_ != "markers" || !use_markers_;
    if (filter_mode_) {
      tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
      // course -> map goes out with every map -> odom RTAB-Map sends, with its
      // stamp, so the two never disagree in TF (with the 10 Hz timer and
      // future-dated stamps a map -> odom jump showed for 0.1 s as a jump of
      // the rover on the course).
      tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", rclcpp::QoS(100),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {on_tf(*msg);});
      start_filter_mode(tf_rate_hz);
    }
    if (lane_on_) {
      lane_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        lane_topic, rclcpp::QoS(10),
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {on_lane_pose(*msg);});
      RCLCPP_INFO(get_logger(), "lane poses on %s: %s -> %s from a filter on markers and lines "
        "(course -> %s; marker sigma %.3f m, %.2f deg; gate chi2 %.2f)", lane_topic.c_str(),
        course_frame_.c_str(), map_frame_.c_str(), odom_frame_.c_str(), marker_sigma_xy,
        marker_sigma_yaw * 180.0 / M_PI, fo.gate_chi2);
      if (ignore_fits_after_first_) {
        RCLCPP_WARN(get_logger(), "TEST SETTING test_ignore_marker_fits_after_first: only the first valid "
          "marker fit counts; odometry and lines alone after it");
      }
    }

    tf_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(tf_rate_hz, 0.1)), [this]() {send_tf();});
    status_timer_ = create_wall_timer(
      std::chrono::duration<double>(std::max(status_period_s, 0.1)), [this]() {on_status_timer();});

    detail_ = use_markers_ ? "waiting for RTAB-Map landmarks on " + labels_topic :
      std::string("markers not in use (use_markers false)");
    publish_status(true);
    RCLCPP_INFO(get_logger(), "course '%s': %zu known markers, %s -> %s once %zu agree",
      course_name_.c_str(), known_.size(), course_frame_.c_str(), map_frame_.c_str(),
      options_.min_markers);

    publish_semantic_map();
  }

  // At shutdown the confirmed position goes to the pose file (with the lane
  // condition of the standstill write).
  ~CourseLocalizer() override
  {
    if (filter_mode_ && !pose_file_.empty() && tracker_.pose_file_solid()) {
      write_pose_file_now();
    }
  }

private:
  // Once: the map does not change while the node runs, and transient local
  // hands it to every later subscriber.
  void publish_semantic_map()
  {
    const auto topic = declare_parameter<std::string>("semantic_map_topic", "/semantic_map/markers");
    const SemanticMapParams & p = semantic_;
    if (topic.empty()) {
      RCLCPP_INFO(get_logger(), "semantic map: off (semantic_map_topic is empty)");
      return;
    }
    if (p.size() == 0) {
      RCLCPP_INFO(get_logger(), "semantic map: none in the parameters, nothing published on %s",
        topic.c_str());
      return;
    }
    visualization_msgs::msg::MarkerArray markers;
    std::string error;
    if (!semantic_markers(p, course_frame_, markers, &error)) {
      RCLCPP_ERROR(get_logger(), "semantic map not published: %s", error.c_str());
      return;
    }
    semantic_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      topic, rclcpp::QoS(1).reliable().transient_local());
    semantic_pub_->publish(markers);
    RCLCPP_INFO(get_logger(), "semantic map: %zu outlines, %zu points in %s on %s",
      markers.markers.size(), p.xy.size() / 2, course_frame_.c_str(), topic.c_str());
  }


  // The semantic map parameters (also the lane map the remembered pose
  // belongs to: its hash).
  void declare_semantic_parameters()
  {
    SemanticMapParams & p = semantic_;
    p.kinds = declare_parameter<std::vector<std::string>>("semantic_kinds", std::vector<std::string>{});
    p.labels = declare_parameter<std::vector<std::string>>("semantic_labels", std::vector<std::string>{});
    p.rgb = declare_parameter<std::vector<int64_t>>("semantic_rgb", std::vector<int64_t>{});
    p.widths = declare_parameter<std::vector<double>>("semantic_widths", std::vector<double>{});
    p.point_counts =
      declare_parameter<std::vector<int64_t>>("semantic_point_counts", std::vector<int64_t>{});
    p.xy = declare_parameter<std::vector<double>>("semantic_xy", std::vector<double>{});
    map_hash_ = lane_map_hash(p.kinds, p.labels, p.rgb, p.widths, p.point_counts, p.xy);
  }

  void declare_start_parameters(const FilterOptions & fo)
  {
    declare_semantic_parameters();
    start_mode_ = declare_parameter<std::string>("start_mode", "markers");
    if (start_mode_ != "markers" && start_mode_ != "place" && start_mode_ != "pose" &&
      start_mode_ != "remembered" && start_mode_ != "auto")
    {
      throw std::invalid_argument("course_localizer: start_mode must be markers, place, pose, remembered or "
              "auto, got '" + start_mode_ + "'");
    }
    const auto start_pose = declare_parameter<std::vector<double>>("start_pose", std::vector<double>{});
    const auto start_place = declare_parameter<std::string>("start_place", "");
    start_sigma_xy_ = declare_parameter<double>("start_sigma_xy_m", 0.10);
    start_sigma_yaw_ = declare_parameter<double>("start_sigma_yaw_deg", 10.0) * M_PI / 180.0;
    // TEST SETTING: added to the start prior (a rover put down carelessly).
    test_start_error_ = declare_parameter<std::vector<double>>("test_start_error", std::vector<double>{0.0, 0.0, 0.0});
    if (test_start_error_.size() != 3) {
      throw std::invalid_argument("course_localizer: test_start_error must be [along_m, across_m, yaw_deg]");
    }
    use_markers_ = declare_parameter<bool>("use_markers", true);
    pose_file_ = declare_parameter<std::string>("pose_file", "");
    const double rem_xy = declare_parameter<double>("remembered_min_sigma_xy_m", 0.05);
    const double rem_yaw = declare_parameter<double>("remembered_min_sigma_yaw_deg", 3.0) * M_PI / 180.0;
    initial_pose_topic_ = declare_parameter<std::string>("initial_pose_topic", "/course_localizer/initial_pose");
    pose_topic_ = declare_parameter<std::string>("pose_topic", "/course_localizer/pose");
    lane_status_topic_ = declare_parameter<std::string>("lane_status_topic", "");
    TrackerOptions to;
    to.filter = fo;
    to.confirm_min_lane_poses = static_cast<std::size_t>(
      std::max<int64_t>(1, declare_parameter<int64_t>("confirm_min_lane_poses", 5)));
    to.confirm_sigma_across_m = declare_parameter<double>("confirm_sigma_across_m", 0.03);
    to.confirm_sigma_yaw_rad = declare_parameter<double>("confirm_sigma_yaw_deg", 1.5) * M_PI / 180.0;
    to.unconfirm_sigma_across_m = declare_parameter<double>("unconfirm_sigma_across_m", 0.08);
    to.unconfirm_distance_m = declare_parameter<double>("unconfirm_distance_m", 4.0);
    to.confirm_timeout_s = declare_parameter<double>("confirm_timeout_s", 20.0);
    // Share of counted lane frames (each lane pose, and each frame without a
    // pose with at least support_min_points, the lane node's
    // acquire_min_points) whose pose was accepted, over the last
    // support_window of them (design.md: normal driving >= 0.95, a rover on
    // a look-alike straight 0.00 once it drives on).
    to.support_window = static_cast<std::size_t>(
      std::max<int64_t>(1, declare_parameter<int64_t>("support_window", 20)));
    to.support_min_share = declare_parameter<double>("support_min_share", 0.5);
    support_min_points_ = declare_parameter<int64_t>("support_min_points", 40);
    // Lane poses count in the support window only where the lane frames are
    // counted too (the lane node's status).
    to.count_lane_support = !lane_status_topic_.empty();
    // Support lost also on a streak: the last support_streak counted lane
    // frames all without an accepted lane pose (0 = off). On losing
    // support the covariance is widened once by the start sigmas, so that the
    // lane node's search window opens again (a wrong state with a small sigma
    // refuses every good fit after it).
    to.support_streak = static_cast<std::size_t>(std::max<int64_t>(0, declare_parameter<int64_t>("support_streak", 5)));
    to.widen_sigma_xy_m = start_sigma_xy_;
    to.widen_sigma_yaw_rad = start_sigma_yaw_;
    // The pose file only on solid ground: since the stop at least
    // pose_file_min_lane_frames counted lane frames gave an accepted lane
    // pose and none counted as refused (only where lane frames are counted: with
    // lane_status_topic; 0 = no lane condition).
    const auto pose_file_min = declare_parameter<int64_t>("pose_file_min_lane_frames", 5);
    to.pose_file_min_accepted = lane_status_topic_.empty() ? 0 :
      static_cast<std::size_t>(std::max<int64_t>(0, pose_file_min));
    // The file describes the rover only where it was written: removed once
    // the odometry leaves that place by more than the remembered prior's
    // floor sigmas (inside them it is still a valid prior).
    to.pose_file_leave_xy_m = rem_xy;
    to.pose_file_leave_yaw_rad = rem_yaw;
    // A file found now describes the place of the first odometry (if any).
    {
      std::error_code ec;
      pose_file_tie_at_start_ = !pose_file_.empty() && std::filesystem::exists(pose_file_, ec);
    }
    // A lane pose with the odometry within these of the last one fused as a
    // new view is the same view again: covariance intersection (0 = off).
    to.same_view_xy_m = declare_parameter<double>("same_view_xy_m", 0.02);
    to.same_view_yaw_rad = declare_parameter<double>("same_view_yaw_deg", 1.0) * M_PI / 180.0;
    // Lost beyond half the lane node's largest search window (its
    // acquire_max_xy_m / acquire_max_yaw_deg).
    to.lost_sigma_xy_m = 0.5 * declare_parameter<double>("acquire_max_xy_m", 0.5);
    to.lost_sigma_yaw_rad = 0.5 * declare_parameter<double>("acquire_max_yaw_deg", 25.0) * M_PI / 180.0;
    // A silent lane camera or lane node (only with lane poses on; 0 = off):
    // confirmed -> unconfirmed after more than this (node clock) without a
    // lane frame (a lane pose, or a new frame in the lane node's status) and,
    // with markers in use, without a valid marker fit.
    const double lane_silent_s = declare_parameter<double>("lane_silent_s", 2.0);
    to.lane_silent_s = lane_on_ ? std::max(0.0, lane_silent_s) : 0.0;
    to.markers_in_use = use_markers_;
    if (lane_on_) {
      RCLCPP_INFO(get_logger(), "lane silence: %s", to.lane_silent_s > 0.0 ?
        ("a confirmed position becomes unconfirmed after " + fixed(to.lane_silent_s, 1) + " s without a lane frame" +
        (use_markers_ ? " and without a marker fit" : "")).c_str() : "off (lane_silent_s 0)");
    }
    tracker_ = CoursePositionTracker(to);

    // The start prior.
    auto with_test_error = [this](Transform2 b) {
        const double c = std::cos(b.yaw), s = std::sin(b.yaw);
        const double a = test_start_error_[0], x = test_start_error_[1];
        return Transform2{b.x + c * a - s * x, b.y + s * a + c * x,
          b.yaw + test_start_error_[2] * M_PI / 180.0};
      };
    if (start_mode_ == "place" || start_mode_ == "pose") {
      if (start_pose.size() != 3) {
        throw std::invalid_argument("course_localizer: start_mode " + start_mode_ +
                " needs start_pose [x, y, yaw_deg]");
      }
      const Transform2 b{start_pose[0], start_pose[1], start_pose[2] * M_PI / 180.0};
      queue_prior(with_test_error(b), cov_from_rover_sigmas(start_sigma_xy_, start_sigma_xy_, start_sigma_yaw_, b.yaw),
        start_mode_ == "place" ? Source::kPlace : Source::kPose,
        start_mode_ == "place" ? "place " + start_place : std::string("the given pose"));
    } else if (start_mode_ == "remembered" || start_mode_ == "auto") {
      RememberedPose rp;
      std::string error = "pose_file is empty";
      if (!pose_file_.empty() && read_pose_file(pose_file_, course_name_, map_hash_, rp, &error)) {
        Transform2 b;
        Mat3 cov;
        remembered_prior(rp, rem_xy, rem_yaw, b, cov);
        queue_prior(with_test_error(b), cov, Source::kRemembered, "the pose file of " + rp.wall_time);
      } else if (start_mode_ == "auto" && use_markers_) {
        tracker_.reset("no remembered pose (" + error + "): waiting for markers");
      } else {
        tracker_.reset("no remembered pose: " + error);
      }
    } else {
      tracker_.reset(use_markers_ ? "waiting for markers" : "no position source: use_markers is false");
    }
  }

  void queue_prior(const Transform2 & base, const Mat3 & cov, Source source, const std::string & what)
  {
    pending_prior_ = true;
    prior_base_ = base;
    prior_cov_ = cov;
    prior_source_ = source;
    prior_what_ = what;
  }

  void start_filter_mode(double tf_rate_hz)
  {
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(pose_topic_, rclcpp::QoS(10));
    if (!initial_pose_topic_.empty()) {
      initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        initial_pose_topic_, rclcpp::QoS(10),
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {on_initial_pose(*msg);});
    }
    if (!lane_status_topic_.empty()) {
      lane_status_sub_ = create_subscription<std_msgs::msg::String>(
        lane_status_topic_, rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr msg) {on_lane_status(*msg);});
    }
    odom_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(tf_rate_hz, 0.1)), [this]() {on_odom_timer();});
    RCLCPP_INFO(get_logger(), "position: start_mode %s, markers %s, pose on %s, initial pose on %s, lane status "
      "%s, pose file %s", start_mode_.c_str(), use_markers_ ? "in use" : "not in use", pose_topic_.c_str(),
      initial_pose_topic_.empty() ? "(off)" : initial_pose_topic_.c_str(),
      lane_status_topic_.empty() ? "(off)" : lane_status_topic_.c_str(),
      pose_file_.empty() ? "(off)" : pose_file_.c_str());
    if (test_start_error_[0] != 0.0 || test_start_error_[1] != 0.0 || test_start_error_[2] != 0.0) {
      RCLCPP_WARN(get_logger(), "TEST SETTING test_start_error: the start prior is off by %.3f m along, %.3f m "
        "across, %.2f deg", test_start_error_[0], test_start_error_[1], test_start_error_[2]);
    }
  }

  // 10 Hz: the odometry for the tracker (motion noise, rules), the pending
  // prior (once odom -> base is in TF), the pose for the lane node, the file.
  void on_odom_timer()
  {
    Transform2 ob;
    if (!odom_base_latest(ob)) {
      if (pending_prior_) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "start prior from %s waits for %s -> %s",
          prior_what_.c_str(), odom_frame_.c_str(), base_frame_.c_str());
      }
      return;
    }
    const double t = now().seconds();
    if (pending_prior_) {
      pending_prior_ = false;
      tracker_.set_prior(prior_base_, prior_cov_, ob, t, prior_source_);
      RCLCPP_INFO(get_logger(), "prior from %s: x=%.3f y=%.3f yaw=%.2f deg", prior_what_.c_str(), prior_base_.x,
        prior_base_.y, prior_base_.yaw * 180.0 / M_PI);
    }
    tracker_.odometry(ob, t);
    if (pose_file_tie_at_start_) {
      pose_file_tie_at_start_ = false;
      tracker_.pose_file_holds(ob);
    }
    if (!pose_file_.empty() && tracker_.pose_file_left()) {
      remove_pose_file();
    }
    if (tracker_.known()) {
      publish_pose();
      if (have_map_odom_) {
        fused_ = compose(tracker_.filter().state(), inverse(map_odom_));
      }
    }
    if (!pose_file_.empty() && tracker_.pose_file_due(t) && write_pose_file_now()) {
      tracker_.pose_file_holds(tracker_.last_odometry());
    }
    after_tracker();
  }

  void publish_pose()
  {
    const Transform2 b = tracker_.base();
    const Mat3 P = tracker_.base_covariance();
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    m.header.stamp = now();
    m.header.frame_id = course_frame_;
    m.pose.pose.position.x = b.x;
    m.pose.pose.position.y = b.y;
    m.pose.pose.orientation.z = std::sin(b.yaw / 2.0);
    m.pose.pose.orientation.w = std::cos(b.yaw / 2.0);
    auto & c = m.pose.covariance;
    const int idx[3] = {0, 1, 5};   // x, y, yaw in the 6x6 matrix
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        c[static_cast<std::size_t>(6 * idx[i] + idx[j])] = P[static_cast<std::size_t>(3 * i + j)];
      }
    }
    c[14] = c[21] = c[28] = 1e6;    // z, roll, pitch: not estimated
    pose_pub_->publish(m);
  }

  bool write_pose_file_now()
  {
    const Transform2 b = tracker_.base();
    const RoverSigmas sg = tracker_.sigmas();
    RememberedPose rp;
    rp.course = course_name_;
    rp.map_hash = map_hash_;
    rp.x = b.x;
    rp.y = b.y;
    rp.yaw_deg = std::remainder(b.yaw, 2.0 * M_PI) * 180.0 / M_PI;
    rp.sigma_along_m = sg.along;
    rp.sigma_across_m = sg.across;
    rp.sigma_yaw_deg = sg.yaw * 180.0 / M_PI;
    rp.wall_time = utc_now_iso8601();
    std::string error;
    if (!write_pose_file(pose_file_, rp, &error)) {
      RCLCPP_WARN(get_logger(), "pose file %s not written: %s", pose_file_.c_str(), error.c_str());
      return false;
    }
    RCLCPP_INFO(get_logger(), "pose file %s: x=%.3f y=%.3f yaw=%.2f deg", pose_file_.c_str(), rp.x, rp.y,
      rp.yaw_deg);
    return true;
  }

  // The rover left the place the file describes: no file rather than one of
  // another place for the next remembered start.
  void remove_pose_file()
  {
    std::error_code ec;
    const bool removed = std::filesystem::remove(pose_file_, ec);
    if (ec) {
      RCLCPP_WARN(get_logger(), "pose file %s not removed: %s", pose_file_.c_str(), ec.message().c_str());
    } else if (removed) {
      RCLCPP_INFO(get_logger(), "pose file %s removed: the rover left the place it describes", pose_file_.c_str());
    }
  }

  void on_initial_pose(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
  {
    if (msg.header.frame_id != course_frame_) {
      RCLCPP_WARN(get_logger(), "initial pose in frame '%s', expected '%s': ignored", msg.header.frame_id.c_str(),
        course_frame_.c_str());
      return;
    }
    const auto & q = msg.pose.pose.orientation;
    const Transform2 b{msg.pose.pose.position.x, msg.pose.pose.position.y,
      std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
    const auto & c = msg.pose.covariance;
    Mat3 cov{c[0], c[1], c[5], c[6], c[7], c[11], c[30], c[31], c[35]};
    if (!(c[0] > 0.0) && !(c[7] > 0.0) && !(c[35] > 0.0)) {
      cov = cov_from_rover_sigmas(start_sigma_xy_, start_sigma_xy_, start_sigma_yaw_, b.yaw);
    }
    queue_prior(b, cov, Source::kInitialPose, "an initial pose on " + initial_pose_topic_);
  }

  // The lane node's status: frames processed (images arriving), poses
  // published, the last frame's points and whether its search was ambiguous.
  // Counts only the frames without a pose (the poses count themselves in
  // on_lane_pose; see the header).
  void on_lane_status(const std_msgs::msg::String & msg)
  {
    auto field = [&msg](const std::string & key) {
        const std::string k = key + "=";
        std::size_t i = msg.data.rfind(";" + k);
        if (i == std::string::npos) {
          if (msg.data.compare(0, k.size(), k) != 0) {
            return std::string();
          }
          i = 0;
        } else {
          i += 1;
        }
        const std::size_t j = msg.data.find(';', i);
        return msg.data.substr(i + k.size(), j == std::string::npos ? std::string::npos : j - i - k.size());
      };
    const std::string f = field("frames");
    if (f.empty()) {
      return;
    }
    long frames = 0;
    try {
      frames = std::stol(f);
    } catch (const std::exception &) {
      return;
    }
    // published missing or unreadable: every new frame counts as a frame only.
    long published = -1;
    try {
      published = std::stol(field("published"));
    } catch (const std::exception &) {
      published = -1;
    }
    // The first status, or a restarted lane node: the baseline.
    if (!have_lane_frames_ || frames < lane_frames_ || (published >= 0 && published < lane_published_)) {
      have_lane_frames_ = true;
      lane_frames_ = frames;
      lane_published_ = std::max<long>(0, published);
      return;
    }
    const long new_frames = frames - lane_frames_;
    const long new_poses = published >= 0 ? published - lane_published_ : -1;
    lane_frames_ = frames;
    if (published >= 0) {
      lane_published_ = published;
    }
    const long n = std::min<long>(new_frames, 50);
    if (n <= 0) {
      return;
    }
    const bool ambiguous = field("acquire") == "ambiguous";
    // points = the last frame's points given to the matcher (occluded ones
    // already out); frames before it in this message: unknown.
    long points = -1;
    try {
      points = std::stol(field("points"));
    } catch (const std::exception &) {
      points = -1;
    }
    // The last frame of this status is known to be without a pose only when
    // no new frame gave one.
    const bool last_without_pose = new_poses == 0;
    const bool enough = points >= support_min_points_;
    const double t = now().seconds();
    for (long i = 0; i < n; ++i) {
      const bool last = i == n - 1;
      if (last && last_without_pose) {
        tracker_.lane_frame(false, ambiguous, t, enough);
      } else if (last && n == 1) {
        tracker_.lane_frame(true, ambiguous, t, false);   // its pose counts itself
      } else {
        tracker_.lane_frame(false, ambiguous && last, t, false);   // a frame only
      }
    }
    after_tracker();
  }

  // After every tracker call: log a change of the position, update status.
  void after_tracker()
  {
    const Position p = tracker_.position();
    if (p != last_position_) {
      if (p == Position::kConfirmed) {
        RCLCPP_INFO(get_logger(), "course position confirmed: %s", tracker_.detail().c_str());
      } else if (p == Position::kUnconfirmed) {
        RCLCPP_INFO(get_logger(), "course position unconfirmed: %s", tracker_.detail().c_str());
      } else {
        RCLCPP_WARN(get_logger(), "course position unknown: %s", tracker_.detail().c_str());
      }
      last_position_ = p;
    }
    publish_status(false);
  }

  void on_labels(const visualization_msgs::msg::MarkerArray & msg)
  {
    last_labels_ = now();
    have_labels_ = true;

    std::vector<Landmark> landmarks;
    for (const auto & m : msg.markers) {
      if (m.ns != "landmarks" || m.id >= 0) {
        continue;  // node ids ("ids") and labels ("labels") share the topic
      }
      if (!m.header.frame_id.empty() && m.header.frame_id != map_frame_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
          "landmark in frame '%s', expected '%s': ignored", m.header.frame_id.c_str(), map_frame_.c_str());
        continue;
      }
      landmarks.push_back(Landmark{-m.id, Point2{m.pose.position.x, m.pose.position.y}});
    }
    std::vector<int> unknown;
    const auto points = match_known(known_, landmarks, &unknown);

    fit_ = fit_course_to_map(points, options_);
    seen_.clear();
    for (const auto & p : points) {
      seen_.push_back(p.id);
    }
    unknown_ = unknown;
    detail_ = fit_.valid ? "fit valid" : fit_.reason;
    if (filter_mode_) {
      if (lane_on_ && ignore_fits_after_first_ && marker_fit_taken_) {
        // TEST SETTING: odometry and lines alone from here on; the fit is
        // still computed and shown in the status, it no longer counts.
        detail_ += " (ignored: test_ignore_marker_fits_after_first)";
        publish_status(false);
        return;
      }
      if (fit_.valid) {
        // Fused with the next map -> odom of this update (on_tf).
        pending_fit_ = true;
        pending_since_ = now();
      } else {
        pending_fit_ = false;
        // Only a position the markers gave is dropped (as before); one from
        // a prior or the lines stays.
        if (tracker_.known() && tracker_.source() == Source::kMarkers) {
          tracker_.reset("markers: " + detail_);
        }
      }
      after_tracker();
      return;
    }
    set_initialised(fit_.valid);
    publish_status(false);
  }

  // Every map -> odom RTAB-Map sends: fuse a waiting marker fit with it and
  // send course -> map with its stamp.
  void on_tf(const tf2_msgs::msg::TFMessage & msg)
  {
    for (const auto & t : msg.transforms) {
      if (t.header.frame_id != map_frame_ || t.child_frame_id != odom_frame_) {
        continue;
      }
      const auto & q = t.transform.rotation;
      map_odom_ = Transform2{t.transform.translation.x, t.transform.translation.y,
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
      have_map_odom_ = true;
      if (pending_fit_ && (now() - pending_since_).seconds() >= marker_tf_delay_s_) {
        pending_fit_ = false;
        if (fit_.valid) {
          Transform2 ob;
          const bool have_ob = odom_base_latest(ob);
          // course -> odom = (course -> map) * (map -> odom)
          marker_weight_ = 1.0 - tracker_.marker_fit(compose(fit_.transform, map_odom_), marker_R_, ob, have_ob,
            now().seconds());
          have_marker_weight_ = true;
          marker_fit_taken_ = true;
          after_tracker();
        }
      }
      if (tracker_.known()) {
        // course -> map = (course -> odom) * (odom -> map)
        fused_ = compose(tracker_.filter().state(), inverse(map_odom_));
        send_course_map(t.header.stamp);
      }
    }
  }

  bool odom_base_latest(Transform2 & out)
  {
    try {
      const auto t = tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
      const auto & q = t.transform.rotation;
      out = Transform2{t.transform.translation.x, t.transform.translation.y,
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void on_lane_pose(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
  {
    if (!tracker_.known()) {
      return;
    }
    if (msg.header.frame_id != course_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
        "lane pose in frame '%s', expected '%s': ignored", msg.header.frame_id.c_str(), course_frame_.c_str());
      return;
    }
    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
    geometry_msgs::msg::TransformStamped ob;
    try {
      ob = tf_buffer_->lookupTransform(odom_frame_, base_frame_, stamp,
          rclcpp::Duration::from_seconds(lane_tf_timeout_s_));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000, "lane pose ignored: no %s -> %s at its stamp: %s",
        odom_frame_.c_str(), base_frame_.c_str(), e.what());
      return;
    }
    auto yaw = [](const geometry_msgs::msg::Quaternion & q) {
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      };
    const Transform2 z{msg.pose.pose.position.x, msg.pose.pose.position.y, yaw(msg.pose.pose.orientation)};
    const Transform2 q{ob.transform.translation.x, ob.transform.translation.y, yaw(ob.transform.rotation)};
    const auto & c = msg.pose.covariance;
    const Mat3 R{c[0], c[1], c[5], c[6], c[7], c[11], c[30], c[31], c[35]};
    // The motion noise comes with the odometry (on_odom_timer).
    const auto up = tracker_.lane_pose(z, R, q, stamp.seconds());
    (up.accepted ? lane_accepted_ : lane_rejected_)++;
    const double h = z.yaw;
    lane_m2_ = up.mahalanobis2;
    lane_innov_along_ = std::cos(h) * up.innovation[0] + std::sin(h) * up.innovation[1];
    lane_innov_across_ = -std::sin(h) * up.innovation[0] + std::cos(h) * up.innovation[1];
    lane_innov_yaw_ = up.innovation[2];
    have_lane_innov_ = true;
    if (up.accepted && have_map_odom_) {
      fused_ = compose(tracker_.filter().state(), inverse(map_odom_));
    }
    after_tracker();
  }

  void on_status_timer()
  {
    if (have_labels_ && (now() - last_labels_).seconds() > labels_timeout_s_) {
      have_labels_ = false;
      fit_ = FitResult{};
      seen_.clear();
      unknown_.clear();
      detail_ = "no RTAB-Map landmarks for " + fixed(labels_timeout_s_, 0) + " s";
      if (filter_mode_) {
        pending_fit_ = false;
        // Only a position the markers gave keeps this rule.
        if (tracker_.known() && tracker_.source() == Source::kMarkers) {
          tracker_.reset(detail_);
        }
        after_tracker();
      } else {
        set_initialised(false);
      }
    }
    publish_status(true);
  }

  void set_initialised(bool value)
  {
    if (value && !initialised_) {
      RCLCPP_INFO(get_logger(), "course position known: %zu markers (%s), RMS %.3f m; %s -> %s x=%.3f y=%.3f yaw=%.2f deg",
        fit_.used_ids.size(), join(fit_.used_ids).c_str(), fit_.rms_m, course_frame_.c_str(),
        map_frame_.c_str(), fit_.transform.x, fit_.transform.y, fit_.transform.yaw * 180.0 / M_PI);
    } else if (!value && initialised_) {
      RCLCPP_WARN(get_logger(), "course position unknown: %s", detail_.c_str());
    }
    initialised_ = value;
  }

  void send_tf()
  {
    // With the filter course -> map goes out with each map -> odom (on_tf).
    if (filter_mode_ || !initialised_) {
      return;
    }
    send_course_map(now() + rclcpp::Duration::from_seconds(tf_future_dating_s_));
  }

  void send_course_map(const rclcpp::Time & stamp)
  {
    const Transform2 & T = published();
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = course_frame_;
    t.child_frame_id = map_frame_;
    t.transform.translation.x = T.x;
    t.transform.translation.y = T.y;
    t.transform.rotation.z = std::sin(T.yaw / 2.0);
    t.transform.rotation.w = std::cos(T.yaw / 2.0);
    tf_broadcaster_->sendTransform(t);
  }

  void publish_status(bool always)
  {
    std::ostringstream s;
    // With the filter: initialised = confirmed; the markers back it while
    // their fit is valid.
    const bool init = filter_mode_ ? tracker_.confirmed() : initialised_;
    const bool by_markers = filter_mode_ ? tracker_.known() && fit_.valid : initialised_;
    const bool known = filter_mode_ ? tracker_.known() && have_map_odom_ : initialised_;
    s << "state=" << (init ? "initialised" : "not_initialised")
      << ";markers_used=" << (by_markers ? fit_.used_ids.size() : 0)
      << ";ids=" << (by_markers ? join(fit_.used_ids) : std::string())
      << ";seen=" << join(seen_)
      << ";unknown=" << join(unknown_)
      << ";rejected=" << join(fit_.rejected_ids)
      << ";rms_m=" << fixed(fit_.rms_m, 3)
      << ";max_error_m=" << fixed(fit_.max_error_m, 3)
      << ";baseline_m=" << fixed(fit_.baseline_m, 2);
    if (known) {
      const Transform2 & T = published();
      s << ";x=" << fixed(T.x, 3) << ";y=" << fixed(T.y, 3)
        << ";yaw_deg=" << fixed(T.yaw * 180.0 / M_PI, 2);
    }
    if (lane_on_) {
      const Transform2 & T = published();
      const double dyaw = std::atan2(std::sin(T.yaw - fit_.transform.yaw), std::cos(T.yaw - fit_.transform.yaw));
      // The base through the fused course -> map minus the base through the marker fit, both
      // with the newest map -> odom -> base, along and across the fused base heading: how far
      // the lines moved the rover from where the markers put it. A difference of the two
      // course -> map transforms would add the lever arm of their yaw difference.
      const bool fused = known && fit_.valid;
      Transform2 ob;
      const bool at_base = fused && have_map_odom_ && odom_base_latest(ob);
      double along = 0.0, across = 0.0;
      if (at_base) {
        const Transform2 map_base = compose(map_odom_, ob);
        const Transform2 bf = compose(T, map_base);
        const Transform2 bm = compose(fit_.transform, map_base);
        const double dx = bf.x - bm.x, dy = bf.y - bm.y;
        along = std::cos(bf.yaw) * dx + std::sin(bf.yaw) * dy;
        across = -std::sin(bf.yaw) * dx + std::cos(bf.yaw) * dy;
      }
      s << ";lane=on;lane_accepted=" << lane_accepted_ << ";lane_rejected=" << lane_rejected_
        << ";lane_m2=" << (have_lane_innov_ ? fixed(lane_m2_, 2) : std::string())
        << ";lane_innov_along_m=" << (have_lane_innov_ ? fixed(lane_innov_along_, 3) : std::string())
        << ";lane_innov_across_m=" << (have_lane_innov_ ? fixed(lane_innov_across_, 3) : std::string())
        << ";lane_innov_yaw_deg=" << (have_lane_innov_ ? fixed(lane_innov_yaw_ * 180.0 / M_PI, 2) : std::string())
        << ";marker_fit_weight=" << (have_marker_weight_ ? fixed(marker_weight_, 3) : std::string())
        << ";fused_minus_fit_along_m=" << (at_base ? fixed(along, 3) : std::string())
        << ";fused_minus_fit_across_m=" << (at_base ? fixed(across, 3) : std::string())
        << ";fused_minus_fit_yaw_deg=" << (fused ? fixed(dyaw * 180.0 / M_PI, 2) : std::string());
    }
    if (lane_on_ && ignore_fits_after_first_) {
      s << ";test_markers_after_first=ignored";
    }
    if (filter_mode_) {
      const bool k = tracker_.known();
      const RoverSigmas sg = tracker_.sigmas();
      s << ";position=" << position_name(tracker_.position()) << ";source=" << source_name(tracker_.source())
        << ";sigma_along_m=" << (k ? fixed(sg.along, 3) : std::string())
        << ";sigma_across_m=" << (k ? fixed(sg.across, 3) : std::string())
        << ";sigma_yaw_deg=" << (k ? fixed(sg.yaw * 180.0 / M_PI, 2) : std::string())
        << ";support_share=" << (k && tracker_.support_frames() > 0 ? fixed(tracker_.support_share(), 2) + "/" +
        std::to_string(tracker_.support_frames()) : std::string())
        << ";lane_same_view=" << tracker_.lane_same_view();
      if (test_start_error_[0] != 0.0 || test_start_error_[1] != 0.0 || test_start_error_[2] != 0.0) {
        s << ";test_start_error=" << fixed(test_start_error_[0], 3) << "," << fixed(test_start_error_[1], 3) << ","
          << fixed(test_start_error_[2], 2);
      }
      s << ";detail=" << tracker_.detail();
      if (use_markers_) {
        s << "; markers: " << detail_;
      }
    } else {
      s << ";detail=" << detail_;
    }
    const std::string text = s.str();
    if (!always && text == last_status_) {
      return;
    }
    last_status_ = text;
    std_msgs::msg::String msg;
    msg.data = text;
    status_pub_->publish(msg);
  }

  // course -> map as sent: the filter's when it runs, else the fit.
  const Transform2 & published() const
  {
    return filter_mode_ && tracker_.known() && have_map_odom_ ? fused_ : fit_.transform;
  }

  std::map<int, Point2> known_;
  FitOptions options_;
  std::string course_name_;
  std::string course_frame_;
  std::string map_frame_;
  double labels_timeout_s_{10.0};
  double tf_future_dating_s_{0.2};

  FitResult fit_;
  bool initialised_{false};
  bool have_labels_{false};
  rclcpp::Time last_labels_;
  std::vector<int> seen_;
  std::vector<int> unknown_;
  std::string detail_;
  std::string last_status_;

  bool lane_on_{false};
  std::string base_frame_;
  std::string odom_frame_;
  double marker_tf_delay_s_{0.1};
  bool ignore_fits_after_first_{false};
  bool marker_fit_taken_{false};      // a marker fit went into the tracker (test_ignore_marker_fits_after_first)
  int64_t support_min_points_{40};     // lane frames with at least this many points count for the support share
  bool pending_fit_{false};
  rclcpp::Time pending_since_;
  Transform2 map_odom_;
  bool have_map_odom_{false};
  Transform2 fused_;
  double marker_weight_{0.0};
  bool have_marker_weight_{false};
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;

  // Start without markers (filter mode).
  bool filter_mode_{false};
  bool use_markers_{true};
  std::string start_mode_{"markers"};
  double start_sigma_xy_{0.10};
  double start_sigma_yaw_{10.0 * M_PI / 180.0};
  std::vector<double> test_start_error_{0.0, 0.0, 0.0};
  std::string pose_file_;
  bool pose_file_tie_at_start_{false};   // a file was there at start: tie it to the first odometry
  std::string initial_pose_topic_;
  std::string pose_topic_;
  std::string lane_status_topic_;
  SemanticMapParams semantic_;
  std::string map_hash_;
  CoursePositionTracker tracker_;
  Position last_position_{Position::kUnknown};
  bool pending_prior_{false};
  Transform2 prior_base_;
  Mat3 prior_cov_{};
  Source prior_source_{Source::kNone};
  std::string prior_what_;
  bool have_lane_frames_{false};
  long lane_frames_{0};                // the lane node's frames at its last status
  long lane_published_{0};             // and its published poses
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr lane_status_sub_;
  rclcpp::TimerBase::SharedPtr odom_timer_;

  Mat3 marker_R_{};
  double lane_tf_timeout_s_{0.05};
  std::size_t lane_accepted_{0};
  std::size_t lane_rejected_{0};
  bool have_lane_innov_{false};
  double lane_m2_{0.0};
  double lane_innov_along_{0.0};
  double lane_innov_across_{0.0};
  double lane_innov_yaw_{0.0};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr lane_sub_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr labels_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr semantic_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace course_map

RCLCPP_COMPONENTS_REGISTER_NODE(course_map::CourseLocalizer)
