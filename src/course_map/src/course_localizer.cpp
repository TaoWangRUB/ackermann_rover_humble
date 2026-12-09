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
 *   fused_minus_fit_x_m=..;fused_minus_fit_y_m=..;fused_minus_fit_yaw_deg=..
 * (innovation of the last lane pose, along and across the rover's heading;
 * marker_fit_weight = how much of the last marker fit the filter took, 0 to
 * 1; x, y, yaw_deg are then the fused course -> map as sent). Off, node and
 * status are exactly as before.
 *
 * It also publishes the course's semantic map (lines, lanes, bays, markers,
 * places in course_frame) once at start on semantic_map_topic
 * (visualization_msgs/MarkerArray, reliable + transient local, depth 1),
 * from the semantic_* parameters the generator writes; the marker rules are
 * in course_map/semantic_markers.hpp. Without those parameters, or with
 * semantic_map_topic empty, nothing is published there.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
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
    // Drift of course -> odom = drift of the odometry: a little with time,
    // mostly with the distance driven and where the rover is. The per-metre
    // values cover a poor VIO (2 % scale, 0.3 deg per metre heading: the
    // sim_odom_drift test setting); the T265 on the rover is not measured.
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
    filter_ = CourseMapFilter(fo);
    lane_tf_timeout_s_ = declare_parameter<double>("lane_tf_timeout_s", 0.05);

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
    labels_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      labels_topic, rclcpp::QoS(1).reliable(),
      [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) {on_labels(*msg);});
    lane_on_ = !lane_topic.empty();
    if (lane_on_) {
      tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
      lane_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        lane_topic, rclcpp::QoS(10),
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {on_lane_pose(*msg);});
      // course -> map goes out with every map -> odom RTAB-Map sends, with its
      // stamp, so the two never disagree in TF (with the 10 Hz timer and
      // future-dated stamps a map -> odom jump showed for 0.1 s as a jump of
      // the rover on the course).
      tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", rclcpp::QoS(100),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {on_tf(*msg);});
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

    detail_ = "waiting for RTAB-Map landmarks on " + labels_topic;
    publish_status(true);
    RCLCPP_INFO(get_logger(), "course '%s': %zu known markers, %s -> %s once %zu agree",
      course_name_.c_str(), known_.size(), course_frame_.c_str(), map_frame_.c_str(),
      options_.min_markers);

    publish_semantic_map();
  }

private:
  // Once: the map does not change while the node runs, and transient local
  // hands it to every later subscriber.
  void publish_semantic_map()
  {
    const auto topic = declare_parameter<std::string>("semantic_map_topic", "/semantic_map/markers");
    SemanticMapParams p;
    p.kinds = declare_parameter<std::vector<std::string>>("semantic_kinds", std::vector<std::string>{});
    p.labels = declare_parameter<std::vector<std::string>>("semantic_labels", std::vector<std::string>{});
    p.rgb = declare_parameter<std::vector<int64_t>>("semantic_rgb", std::vector<int64_t>{});
    p.widths = declare_parameter<std::vector<double>>("semantic_widths", std::vector<double>{});
    p.point_counts =
      declare_parameter<std::vector<int64_t>>("semantic_point_counts", std::vector<int64_t>{});
    p.xy = declare_parameter<std::vector<double>>("semantic_xy", std::vector<double>{});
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
    if (lane_on_ && ignore_fits_after_first_ && filter_.initialised()) {
      // TEST SETTING: odometry and lines alone from here on; the fit is
      // still computed and shown in the status, it no longer counts.
      detail_ += " (ignored: test_ignore_marker_fits_after_first)";
      publish_status(false);
      return;
    }
    set_initialised(fit_.valid);
    if (lane_on_) {
      if (fit_.valid) {
        // Fused with the next map -> odom of this update (on_tf).
        pending_fit_ = true;
        pending_since_ = now();
      } else {
        pending_fit_ = false;
        filter_.reset();
        have_last_ob_ = false;
      }
    }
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
          if (odom_base_latest(ob)) {
            predict_motion_to(ob);
          }
          // course -> odom = (course -> map) * (map -> odom)
          marker_weight_ = 1.0 - filter_.update_fit(compose(fit_.transform, map_odom_), marker_R_,
            now().seconds());
          have_marker_weight_ = true;
        }
      }
      if (filter_.initialised()) {
        // course -> map = (course -> odom) * (odom -> map)
        fused_ = compose(filter_.state(), inverse(map_odom_));
      }
      if (initialised_) {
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

  // Process noise for the distance driven since the last update.
  void predict_motion_to(const Transform2 & ob)
  {
    if (have_last_ob_) {
      filter_.predict_motion(ob, std::hypot(ob.x - last_ob_.x, ob.y - last_ob_.y));
    }
    last_ob_ = ob;
    have_last_ob_ = true;
  }

  void on_lane_pose(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
  {
    if (!initialised_ || !filter_.initialised()) {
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
    predict_motion_to(q);
    const auto up = filter_.update_lane(z, R, q, stamp.seconds());
    (up.accepted ? lane_accepted_ : lane_rejected_)++;
    const double h = z.yaw;
    lane_m2_ = up.mahalanobis2;
    lane_innov_along_ = std::cos(h) * up.innovation[0] + std::sin(h) * up.innovation[1];
    lane_innov_across_ = -std::sin(h) * up.innovation[0] + std::cos(h) * up.innovation[1];
    lane_innov_yaw_ = up.innovation[2];
    have_lane_innov_ = true;
    if (up.accepted && have_map_odom_) {
      fused_ = compose(filter_.state(), inverse(map_odom_));
    }
  }

  void on_status_timer()
  {
    if (have_labels_ && (now() - last_labels_).seconds() > labels_timeout_s_) {
      have_labels_ = false;
      fit_ = FitResult{};
      seen_.clear();
      unknown_.clear();
      detail_ = "no RTAB-Map landmarks for " + fixed(labels_timeout_s_, 0) + " s";
      set_initialised(false);
      filter_.reset();
      pending_fit_ = false;
      have_last_ob_ = false;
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
    // With lane poses course -> map goes out with each map -> odom (on_tf).
    if (lane_on_ || !initialised_) {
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
    s << "state=" << (initialised_ ? "initialised" : "not_initialised")
      << ";markers_used=" << (initialised_ ? fit_.used_ids.size() : 0)
      << ";ids=" << (initialised_ ? join(fit_.used_ids) : std::string())
      << ";seen=" << join(seen_)
      << ";unknown=" << join(unknown_)
      << ";rejected=" << join(fit_.rejected_ids)
      << ";rms_m=" << fixed(fit_.rms_m, 3)
      << ";max_error_m=" << fixed(fit_.max_error_m, 3)
      << ";baseline_m=" << fixed(fit_.baseline_m, 2);
    if (initialised_) {
      const Transform2 & T = published();
      s << ";x=" << fixed(T.x, 3) << ";y=" << fixed(T.y, 3)
        << ";yaw_deg=" << fixed(T.yaw * 180.0 / M_PI, 2);
    }
    if (lane_on_) {
      const bool fused = initialised_ && filter_.initialised() && have_map_odom_;
      const Transform2 & T = published();
      const double dyaw = std::atan2(std::sin(T.yaw - fit_.transform.yaw), std::cos(T.yaw - fit_.transform.yaw));
      s << ";lane=on;lane_accepted=" << lane_accepted_ << ";lane_rejected=" << lane_rejected_
        << ";lane_m2=" << (have_lane_innov_ ? fixed(lane_m2_, 2) : std::string())
        << ";lane_innov_along_m=" << (have_lane_innov_ ? fixed(lane_innov_along_, 3) : std::string())
        << ";lane_innov_across_m=" << (have_lane_innov_ ? fixed(lane_innov_across_, 3) : std::string())
        << ";lane_innov_yaw_deg=" << (have_lane_innov_ ? fixed(lane_innov_yaw_ * 180.0 / M_PI, 2) : std::string())
        << ";marker_fit_weight=" << (have_marker_weight_ ? fixed(marker_weight_, 3) : std::string())
        << ";fused_minus_fit_x_m=" << (fused ? fixed(T.x - fit_.transform.x, 3) : std::string())
        << ";fused_minus_fit_y_m=" << (fused ? fixed(T.y - fit_.transform.y, 3) : std::string())
        << ";fused_minus_fit_yaw_deg=" << (fused ? fixed(dyaw * 180.0 / M_PI, 2) : std::string());
    }
    if (lane_on_ && ignore_fits_after_first_) {
      s << ";test_markers_after_first=ignored";
    }
    s << ";detail=" << detail_;
    const std::string text = s.str();
    if (!always && text == last_status_) {
      return;
    }
    last_status_ = text;
    std_msgs::msg::String msg;
    msg.data = text;
    status_pub_->publish(msg);
  }

  // course -> map as sent: the filter's with lane poses on, else the fit.
  const Transform2 & published() const
  {
    return lane_on_ && filter_.initialised() && have_map_odom_ ? fused_ : fit_.transform;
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
  bool pending_fit_{false};
  rclcpp::Time pending_since_;
  Transform2 map_odom_;
  bool have_map_odom_{false};
  Transform2 fused_;
  double marker_weight_{0.0};
  bool have_marker_weight_{false};
  Transform2 last_ob_;
  bool have_last_ob_{false};
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  CourseMapFilter filter_;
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
