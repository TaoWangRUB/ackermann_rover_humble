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
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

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
    set_initialised(fit_.valid);
    publish_status(false);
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
    if (!initialised_) {
      return;
    }
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now() + rclcpp::Duration::from_seconds(tf_future_dating_s_);
    t.header.frame_id = course_frame_;
    t.child_frame_id = map_frame_;
    t.transform.translation.x = fit_.transform.x;
    t.transform.translation.y = fit_.transform.y;
    t.transform.rotation.z = std::sin(fit_.transform.yaw / 2.0);
    t.transform.rotation.w = std::cos(fit_.transform.yaw / 2.0);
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
      s << ";x=" << fixed(fit_.transform.x, 3) << ";y=" << fixed(fit_.transform.y, 3)
        << ";yaw_deg=" << fixed(fit_.transform.yaw * 180.0 / M_PI, 2);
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

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr labels_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr semantic_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace course_map

RCLCPP_COMPONENTS_REGISTER_NODE(course_map::CourseLocalizer)
