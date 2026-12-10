/**
 * lane_marking_localizer: the rover's pose on the course from the painted
 * lines its camera sees now, matched against the course's painted lines
 * (the semantic map). Like Autoware's YabLoc (camera road markings against
 * the lane map, pose with covariance to the filter), with a deterministic
 * line fit instead of a particle filter: the markers and RTAB-Map already
 * give a close first position. Rules in course_map/lane_marking.hpp.
 *
 * In:   colour image + camera info (image_topic, camera_info_topic);
 *       TF: the camera mount (base_frame <- image frame) and
 *       course_frame -> base_frame at the image stamp (the first position);
 *       the semantic map (semantic_map_topic, transient local, frame
 *       course_frame; kinds "line" and "stop_line" with their paint colour).
 * Out:  pose_topic (geometry_msgs/PoseWithCovarianceStamped, frame
 *       course_frame, stamp = image stamp): base_frame's pose, covariance of
 *       x, y, yaw from the fit (z, roll, pitch: 1e6 = not measured). Only for
 *       a valid fit.
 *       points_topic (sensor_msgs/PointCloud2 in base_frame): the detected
 *       line points; fields x, y, z (float32), paint (uint8: 0 white,
 *       1 yellow, 2 red), matched (uint8: within the gate of a line of its
 *       paint), used (uint8: 0 = hidden behind a marker plate, object or wall
 *       of the semantic map, so not floor and not matched).
 *       status_topic (std_msgs/String, latched), "key=value;..." with
 *       `detail` last:
 *         state=tracking;frames=..;published=..;rejected=..;skipped=..;
 *         points=..;occluded=..;matched=..;inliers=..;rms_m=..;corr_along_m=..;
 *         corr_across_m=..;
 *         corr_yaw_deg=..;sigma_along_m=..;sigma_across_m=..;
 *         sigma_yaw_deg=..;ms_median=..;ms_max=..;detail=..
 *       state is waiting (no camera, map or course position yet), tracking
 *       (last frame gave a pose) or lost (last frame gave none; detail says
 *       why). points = detected, occluded = of those behind a known object,
 *       matched/inliers/rms_m of the rest; along/across are relative to the
 *       rover's heading; ms_* is the work per processed frame (without the
 *       wait for TF) over the last 100 frames.
 * At most max_rate_hz frames per second (by image stamp); the time per
 * frame is logged every stats_period_s.
 *
 * Search as wide as the uncertainty (change add-marker-free-course-start,
 * rules in course_map/lane_acquire.hpp): course_pose_topic (default
 * /course_localizer/pose; empty = off) gives the covariance of the position
 * the stack has (the prior pose itself stays TF at the image stamp). No such
 * message within course_pose_timeout_s, or sigma xy <= acquire_sigma_xy_m and
 * sigma yaw <= acquire_sigma_yaw_deg (0.02 m, 1 deg): tracking, the single fit
 * as before. In both, points more than fit_max_x_m (2.3 m) ahead of
 * base_frame are left out; the fit's covariance comes from its information
 * without the max(fit_support_min_points, fit_support_share x matched)
 * points (3, 3 %) that carry the most of its weakest direction (along needs
 * several points that agree, not one far point on an arc chord), and it is
 * widened along its weakest direction where the cost profile there is wider
 * than the fit says (a second minimum close by; lane_acquire.hpp).
 * Otherwise acquisition: a grid over +-2.5 sigma (at most acquire_max_xy_m,
 * acquire_max_yaw_deg), the best maxima refined, a pose only when the
 * solution is unique (stricter: acquire_min_matched_fraction,
 * acquire_min_points). The status then also has, before detail:
 * mode=tracking|acquisition;candidates=..;refined=..;best_fraction=..;
 * second_fraction=..;acquire=ok|ambiguous|no_fit (empty while tracking).
 *
 * Diagnosis: frame_dump_file (default empty = off) appends every processed
 * frame to that file (text, for the offline replay of real frames in
 * test/study_lane_start.cpp, mode real): a line
 *   F frame stamp_s now_s prior_x prior_y prior_yaw u_known u_along u_across
 *     u_yaw u_age_s n_points valid acquisition acquire pose_x pose_y pose_yaw
 *     cov[9] matched inliers rms_m ms
 * then n_points lines "p x y paint pixels cxx cxy cyy occluded" (all
 * detected points in base_frame; occluded 1 = not given to the matcher).
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "course_map/lane_acquire.hpp"
#include "course_map/lane_marking.hpp"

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

double quat_yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

constexpr double kDeg = M_PI / 180.0;

}  // namespace

class LaneMarkingLocalizer : public rclcpp::Node
{
public:
  explicit LaneMarkingLocalizer(const rclcpp::NodeOptions & options)
  : Node("lane_marking_localizer", options)
  {
    const auto image_topic = declare_parameter<std::string>("image_topic", "/d435i/image");
    const auto info_topic = declare_parameter<std::string>("camera_info_topic", "/d435i/camera_info");
    const auto map_topic = declare_parameter<std::string>("semantic_map_topic", "/semantic_map/markers");
    course_frame_ = declare_parameter<std::string>("course_frame", "course");
    base_frame_ = declare_parameter<std::string>("base_frame", "ackermann/base_link");
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "/lane_marking/pose");
    const auto points_topic = declare_parameter<std::string>("points_topic", "/lane_marking/points");
    const auto status_topic = declare_parameter<std::string>("status_topic", "/lane_marking/status");
    // The Jetson is short of CPU: a few frames a second are enough for a
    // position that changes slowly (the filter carries it in between).
    max_rate_hz_ = declare_parameter<double>("max_rate_hz", 5.0);
    tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.1);
    stats_period_s_ = declare_parameter<double>("stats_period_s", 30.0);
    const double status_period_s = declare_parameter<double>("status_period_s", 2.0);

    // Detection (lane_marking.hpp). base_height_m: base_link above the floor
    // (the wheel radius; not base_footprint, which the URDF puts 1 cm below
    // base_link).
    auto & d = det_params_;
    d.floor_z = -declare_parameter<double>("base_height_m", 0.0385);
    // A 2 cm line is under 3 px wide beyond about 2.8 m; points beyond 2 m
    // were up to 38 cm off in the trial on a sim frame.
    d.max_range_m = declare_parameter<double>("range_m", 2.2);
    d.tophat_kernel_px = static_cast<int>(declare_parameter<int64_t>("tophat_kernel_px", 31));
    d.tophat_min = static_cast<int>(declare_parameter<int64_t>("tophat_min", 20));
    d.white_s_max = static_cast<int>(declare_parameter<int64_t>("white_s_max", 30));
    d.white_v_min = static_cast<int>(declare_parameter<int64_t>("white_v_min", 120));
    d.yellow_h_min = static_cast<int>(declare_parameter<int64_t>("yellow_h_min", 15));
    d.yellow_h_max = static_cast<int>(declare_parameter<int64_t>("yellow_h_max", 35));
    d.yellow_s_min = static_cast<int>(declare_parameter<int64_t>("yellow_s_min", 90));
    d.yellow_v_min = static_cast<int>(declare_parameter<int64_t>("yellow_v_min", 90));
    d.red_h_low_max = static_cast<int>(declare_parameter<int64_t>("red_h_low_max", 8));
    d.red_h_high_min = static_cast<int>(declare_parameter<int64_t>("red_h_high_min", 172));
    d.red_s_min = static_cast<int>(declare_parameter<int64_t>("red_s_min", 90));
    d.red_v_min = static_cast<int>(declare_parameter<int64_t>("red_v_min", 70));
    // 1.5 times the widest paint (stop lines, 4 cm).
    d.max_run_m = declare_parameter<double>("max_run_m", 0.06);
    d.cell_m = declare_parameter<double>("thin_cell_m", 0.03);
    d.min_pixels_per_cell = static_cast<int>(declare_parameter<int64_t>("min_pixels_per_cell", 2));
    d.sigma_pixel_px = declare_parameter<double>("sigma_pixel_px", 1.0);
    // Added to camera_info's cx and cy. Gazebo's camera_info puts the
    // principal point at width/2, height/2 while its image is centred between
    // pixels (319.5, 239.5 in the ROS convention): -0.5 in simulation (the
    // launch sets it), 0 for a calibrated camera.
    pixel_offset_ = declare_parameter<double>("pixel_offset_px", 0.0);
    occluder_margin_m_ = declare_parameter<double>("occluder_margin_m", 0.05);
    const auto dump_path = declare_parameter<std::string>("frame_dump_file", "");

    auto & m = match_params_;
    m.gate_m = declare_parameter<double>("gate_m", 0.12);
    m.huber_k = declare_parameter<double>("huber_k", 2.0);
    m.inlier_k = declare_parameter<double>("inlier_k", 3.0);
    m.max_rounds = static_cast<int>(declare_parameter<int64_t>("max_rounds", 5));
    m.sigma_floor_m = declare_parameter<double>("sigma_floor_m", 0.005);
    m.prior_sigma_xy_m = declare_parameter<double>("prior_sigma_xy_m", 0.5);
    m.prior_sigma_yaw_rad = declare_parameter<double>("prior_sigma_yaw_deg", 10.0) * kDeg;
    m.min_points = static_cast<std::size_t>(declare_parameter<int64_t>("min_points", 20));
    m.min_matched_fraction = declare_parameter<double>("min_matched_fraction", 0.3);
    m.max_rms_m = declare_parameter<double>("max_rms_m", 0.025);
    m.max_correction_m = declare_parameter<double>("max_correction_m", 0.15);
    m.max_correction_yaw_rad = declare_parameter<double>("max_correction_yaw_deg", 6.0) * kDeg;
    m.covariance_scale = declare_parameter<double>("covariance_scale", 1.0);

    const auto rgb = declare_parameter<std::vector<int64_t>>(
      "paint_rgb", std::vector<int64_t>{0xEBEBE6, 0xEBBE1E, 0xD72D28});
    if (rgb.size() != lane::kPaintCount) {
      throw std::invalid_argument("lane_marking_localizer: paint_rgb needs 3 colours (white, yellow, red)");
    }
    for (std::size_t i = 0; i < rgb.size(); ++i) {
      paints_.rgb[i] = rgb[i];
    }
    paints_.max_rgb_distance = declare_parameter<double>("paint_max_rgb_distance", 60.0);

    // Search as wide as the uncertainty (lane_acquire.hpp).
    const auto course_pose_topic = declare_parameter<std::string>("course_pose_topic", "/course_localizer/pose");
    course_pose_timeout_s_ = declare_parameter<double>("course_pose_timeout_s", 1.0);
    auto & a = acquire_params_;
    a.tracking_sigma_xy_m = declare_parameter<double>("acquire_sigma_xy_m", 0.02);
    a.tracking_sigma_yaw_rad = declare_parameter<double>("acquire_sigma_yaw_deg", 1.0) * kDeg;
    a.max_xy_m = declare_parameter<double>("acquire_max_xy_m", 0.5);
    a.max_yaw_rad = declare_parameter<double>("acquire_max_yaw_deg", 25.0) * kDeg;
    a.min_matched_fraction = declare_parameter<double>("acquire_min_matched_fraction", 0.6);
    a.min_points = static_cast<std::size_t>(declare_parameter<int64_t>("acquire_min_points", 40));
    // Along needs support (both branches): the reported covariance without
    // the max(fit_support_min_points, fit_support_share x matched) points
    // that carry the most of its weakest direction (0, 0: off).
    a.support_min_points = static_cast<std::size_t>(
      std::max<int64_t>(0, declare_parameter<int64_t>("fit_support_min_points", 3)));
    a.support_share = declare_parameter<double>("fit_support_share", 0.03);
    // Points farther ahead of base_frame than this are not used (0 = all).
    a.fit_max_x_m = declare_parameter<double>("fit_max_x_m", 2.3);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(pose_topic, 10);
    points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(points_topic, rclcpp::SensorDataQoS());
    status_pub_ = create_publisher<std_msgs::msg::String>(
      status_topic, rclcpp::QoS(1).reliable().transient_local());

    map_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      map_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) {on_map(*msg);});
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {on_info(*msg);});
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_image(*msg);});
    if (!course_pose_topic.empty()) {
      course_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        course_pose_topic, rclcpp::QoS(10),
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {on_course_pose(*msg);});
    }
    status_timer_ = create_wall_timer(
      std::chrono::duration<double>(std::max(status_period_s, 0.1)), [this]() {publish_status(true);});

    if (!dump_path.empty()) {
      dump_ = std::fopen(dump_path.c_str(), "a");
      if (dump_ == nullptr) {
        RCLCPP_WARN(get_logger(), "frame_dump_file %s: cannot open, no dump", dump_path.c_str());
      } else {
        std::fprintf(dump_, "# lane frame dump v1: gate_m %.4f huber_k %.3f inlier_k %.3f sigma_floor_m %.4f "
          "max_correction_m %.3f track_xy_m %.4f track_yaw_rad %.6f max_xy_m %.3f max_yaw_rad %.5f "
          "acq_min_fraction %.3f acq_min_points %zu occluder_margin_m %.3f support_min_points %zu support_share "
          "%.3f fit_max_x_m %.2f\n", match_params_.gate_m,
          match_params_.huber_k, match_params_.inlier_k, match_params_.sigma_floor_m, match_params_.max_correction_m,
          a.tracking_sigma_xy_m, a.tracking_sigma_yaw_rad, a.max_xy_m, a.max_yaw_rad, a.min_matched_fraction,
          a.min_points, occluder_margin_m_, a.support_min_points, a.support_share, a.fit_max_x_m);
        std::fflush(dump_);
        RCLCPP_WARN(get_logger(), "DIAGNOSIS frame_dump_file: every frame is appended to %s", dump_path.c_str());
      }
    }

    detail_ = "waiting for the semantic map on " + map_topic + " and the camera on " + image_topic;
    publish_status(true);
    RCLCPP_INFO(get_logger(), "lines on the floor up to %.2f m ahead (floor %.4f m below %s) from %s, "
      "matched against %s; at most %.1f frames/s", d.max_range_m, -d.floor_z, base_frame_.c_str(),
      image_topic.c_str(), map_topic.c_str(), max_rate_hz_);
  }

  ~LaneMarkingLocalizer() override
  {
    if (dump_ != nullptr) {
      std::fclose(dump_);
    }
  }

private:
  void on_map(const visualization_msgs::msg::MarkerArray & msg)
  {
    std::size_t skipped = 0;
    auto segments = lane::segments_from_semantic_map(msg, course_frame_, paints_, &skipped);
    std::size_t by_paint[lane::kPaintCount] = {0, 0, 0};
    for (const auto & s : segments) {
      ++by_paint[s.paint];
    }
    field_.build(segments);
    map_.set(std::move(segments), std::max(0.3, match_params_.gate_m));
    occluders_ = lane::occluders_from_semantic_map(msg, course_frame_);
    const std::string left_out =
      skipped ? ", " + std::to_string(skipped) + " lines left out (frame or colour)" : std::string();
    RCLCPP_INFO(get_logger(), "semantic map: %zu painted segments (white %zu, yellow %zu, red %zu) in %s%s; "
      "%zu segments of plates, objects and walls hide the floor behind them",
      map_.size(), by_paint[0], by_paint[1], by_paint[2], course_frame_.c_str(), left_out.c_str(),
      occluders_.size());
  }

  // The uncertainty of the position the stack has (rover frame).
  void on_course_pose(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
  {
    const auto & c = msg.pose.covariance;
    const double h = quat_yaw(msg.pose.pose.orientation), ch = std::cos(h), sh = std::sin(h);
    const double va = ch * ch * c[0] + 2 * ch * sh * c[1] + sh * sh * c[7];
    const double vc = sh * sh * c[0] - 2 * ch * sh * c[1] + ch * ch * c[7];
    course_unc_ = lane::Uncertainty{true, std::sqrt(std::max(0.0, va)), std::sqrt(std::max(0.0, vc)),
      std::sqrt(std::max(0.0, c[35]))};
    course_unc_time_ = std::chrono::steady_clock::now();
  }

  void on_info(const sensor_msgs::msg::CameraInfo & msg)
  {
    if (msg.k[0] <= 0.0 || msg.k[4] <= 0.0 || msg.width == 0 || msg.height == 0) {
      return;
    }
    const bool same = have_info_ && info_.width == msg.width && info_.height == msg.height &&
      info_.k == msg.k && info_.d == msg.d;
    if (same) {
      return;
    }
    info_ = msg;
    have_info_ = true;
    detector_ready_ = false;   // configure again with the new intrinsics
  }

  bool configure_detector(const std::string & image_frame)
  {
    geometry_msgs::msg::TransformStamped mount;
    try {
      mount = tf_buffer_->lookupTransform(base_frame_, image_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      detail_ = "no camera mount " + base_frame_ + " <- " + image_frame + ": " + e.what();
      return false;
    }
    lane::CameraModel cam;
    cam.width = static_cast<int>(info_.width);
    cam.height = static_cast<int>(info_.height);
    cam.fx = info_.k[0];
    cam.fy = info_.k[4];
    cam.cx = info_.k[2] + pixel_offset_;
    cam.cy = info_.k[5] + pixel_offset_;
    if (info_.distortion_model == "plumb_bob" || info_.distortion_model == "rational_polynomial") {
      cam.distortion.assign(info_.d.begin(), info_.d.begin() + std::min<std::size_t>(5, info_.d.size()));
    } else if (std::any_of(info_.d.begin(), info_.d.end(), [](double v) {return v != 0.0;})) {
      RCLCPP_WARN(get_logger(), "distortion model '%s' is not supported: taken as none",
        info_.distortion_model.c_str());
    }
    const auto & q = mount.transform.rotation;
    const double w = q.w, x = q.x, y = q.y, z = q.z;
    cam.R = {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
      2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
      2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)};
    cam.t = {mount.transform.translation.x, mount.transform.translation.y, mount.transform.translation.z};
    const auto tc = std::chrono::steady_clock::now();
    if (!detector_.configure(cam, det_params_)) {
      detail_ = "the camera sees no floor within " + fixed(det_params_.max_range_m, 2) + " m";
      return false;
    }
    detector_ready_ = true;
    RCLCPP_INFO(get_logger(), "camera %s at %s (%.3f, %.3f, %.3f), %dx%d, floor from image row %d "
      "(floor table in %.0f ms)", image_frame.c_str(), base_frame_.c_str(), cam.t[0], cam.t[1], cam.t[2],
      cam.width, cam.height, detector_.first_row(),
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tc).count());
    return true;
  }

  void on_image(const sensor_msgs::msg::Image & msg)
  {
    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
    if (have_last_ && (stamp - last_stamp_).seconds() < 1.0 / std::max(0.1, max_rate_hz_) - 1e-3 &&
      stamp >= last_stamp_)
    {
      ++skipped_;
      return;
    }
    if (map_.empty() || !have_info_) {
      state_ = "waiting";
      detail_ = map_.empty() ? "no semantic map yet" : "no camera info yet";
      publish_status(false);
      return;
    }
    const bool bgr = msg.encoding == "bgr8";
    if (!bgr && msg.encoding != "rgb8") {
      state_ = "waiting";
      detail_ = "image encoding " + msg.encoding + " (needs rgb8 or bgr8)";
      publish_status(false);
      return;
    }
    if (msg.width != info_.width || msg.height != info_.height) {
      state_ = "waiting";
      detail_ = "image size differs from camera info";
      publish_status(false);
      return;
    }
    if (!detector_ready_ && !configure_detector(msg.header.frame_id)) {
      state_ = "waiting";
      publish_status(false);
      return;
    }
    const auto tw = std::chrono::steady_clock::now();
    geometry_msgs::msg::TransformStamped first;
    try {
      first = tf_buffer_->lookupTransform(course_frame_, base_frame_, stamp,
          rclcpp::Duration::from_seconds(tf_timeout_s_));
    } catch (const tf2::TransformException & e) {
      state_ = "waiting";
      detail_ = std::string("no ") + course_frame_ + " -> " + base_frame_ + " at the image stamp: " + e.what();
      publish_status(false);
      return;
    }
    have_last_ = true;
    last_stamp_ = stamp;
    ++frames_;
    // The time per frame is the work, not the wait for TF.
    const auto t0 = std::chrono::steady_clock::now();
    const double tf_wait_ms = std::chrono::duration<double, std::milli>(t0 - tw).count();

    const auto points = detector_.detect(msg.data.data(), msg.step, bgr);
    const auto t1 = std::chrono::steady_clock::now();
    lane::Pose2 initial{first.transform.translation.x, first.transform.translation.y,
      quat_yaw(first.transform.rotation)};
    // Marker plates, objects and walls seen below the horizon are not floor.
    const auto occluded = lane::occluded_points(points, occluders_, initial,
        detector_.camera().t[0], detector_.camera().t[1], occluder_margin_m_);
    std::vector<lane::FloorPoint> used;
    used.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
      if (!occluded[i]) {
        used.push_back(points[i]);
      }
    }
    last_occluded_ = points.size() - used.size();
    lane::Uncertainty u;
    const double u_age_s = course_unc_.known ?
      std::chrono::duration<double>(std::chrono::steady_clock::now() - course_unc_time_).count() : -1.0;
    if (course_unc_.known && u_age_s <= course_pose_timeout_s_) {
      u = course_unc_;
    }
    last_locate_ = lane::locate(used, map_, field_, initial, u, match_params_, acquire_params_);
    const auto & res = last_locate_.fit;
    const auto t2 = std::chrono::steady_clock::now();

    publish_points(msg.header.stamp, points, occluded, res);
    last_ = res;
    if (res.valid) {
      publish_pose(msg.header.stamp, res);
      ++published_;
      state_ = "tracking";
      detail_ = "fit valid";
    } else {
      ++rejected_;
      state_ = "lost";
      detail_ = res.reason;
    }
    const auto t3 = std::chrono::steady_clock::now();
    if (dump_ != nullptr) {
      dump_frame(stamp, initial, u, u_age_s, points, occluded, last_locate_,
        std::chrono::duration<double, std::milli>(t2 - t1).count());
    }
    record_time(std::chrono::duration<double, std::milli>(t3 - t0).count(),
      std::chrono::duration<double, std::milli>(t1 - t0).count(),
      std::chrono::duration<double, std::milli>(t2 - t1).count(), points.size(), tf_wait_ms);
    publish_status(false);
  }

  void dump_frame(
    const rclcpp::Time & stamp, const lane::Pose2 & prior, const lane::Uncertainty & u, double u_age_s,
    const std::vector<lane::FloorPoint> & pts, const std::vector<uint8_t> & occluded,
    const lane::LocateResult & lr, double match_ms)
  {
    const auto & r = lr.fit;
    std::fprintf(dump_, "F %zu %.6f %.6f %.6f %.6f %.8f %d %.6f %.6f %.8f %.3f %zu %d %d %s %.6f %.6f %.8f",
      frames_, stamp.seconds(), now().seconds(), prior.x, prior.y, prior.yaw, u.known ? 1 : 0, u.along, u.across,
      u.yaw, u_age_s, pts.size(), r.valid ? 1 : 0, lr.acquisition ? 1 : 0,
      lr.acquire.empty() ? "-" : lr.acquire.c_str(), r.pose.x, r.pose.y, r.pose.yaw);
    for (const double c : r.cov) {
      std::fprintf(dump_, " %.6e", c);
    }
    std::fprintf(dump_, " %zu %zu %.5f %.3f\n", r.matched, r.inliers, r.rms_m, match_ms);
    for (std::size_t i = 0; i < pts.size(); ++i) {
      const auto & q = pts[i];
      std::fprintf(dump_, "p %.6f %.6f %u %u %.6e %.6e %.6e %u\n", q.x, q.y, static_cast<unsigned>(q.paint),
        static_cast<unsigned>(q.pixels), q.cxx, q.cxy, q.cyy, static_cast<unsigned>(occluded[i]));
    }
    std::fflush(dump_);
  }

  void publish_pose(const builtin_interfaces::msg::Time & stamp, const lane::MatchResult & res)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped p;
    p.header.stamp = stamp;
    p.header.frame_id = course_frame_;
    p.pose.pose.position.x = res.pose.x;
    p.pose.pose.position.y = res.pose.y;
    p.pose.pose.orientation.z = std::sin(res.pose.yaw / 2.0);
    p.pose.pose.orientation.w = std::cos(res.pose.yaw / 2.0);
    auto & c = p.pose.covariance;
    std::fill(c.begin(), c.end(), 0.0);
    const int idx[3] = {0, 1, 5};   // x, y, yaw in the 6x6 matrix
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        c[static_cast<std::size_t>(6 * idx[i] + idx[j])] = res.cov[static_cast<std::size_t>(3 * i + j)];
      }
    }
    c[14] = c[21] = c[28] = 1e6;    // z, roll, pitch: not measured
    pose_pub_->publish(p);
  }

  // All detected points; `used` = 0 for those hidden behind a known object
  // (not matched), `matched` = within the gate of a line of their paint.
  void publish_points(
    const builtin_interfaces::msg::Time & stamp, const std::vector<lane::FloorPoint> & pts,
    const std::vector<uint8_t> & occluded, const lane::MatchResult & res)
  {
    if (points_pub_->get_subscription_count() == 0) {
      return;
    }
    sensor_msgs::msg::PointCloud2 pc;
    pc.header.stamp = stamp;
    pc.header.frame_id = base_frame_;
    pc.height = 1;
    pc.width = static_cast<uint32_t>(pts.size());
    auto field = [](const char * name, uint32_t offset, uint8_t type) {
        sensor_msgs::msg::PointField f;
        f.name = name;
        f.offset = offset;
        f.datatype = type;
        f.count = 1;
        return f;
      };
    using PF = sensor_msgs::msg::PointField;
    pc.fields = {field("x", 0, PF::FLOAT32), field("y", 4, PF::FLOAT32), field("z", 8, PF::FLOAT32),
      field("paint", 12, PF::UINT8), field("matched", 13, PF::UINT8), field("used", 14, PF::UINT8)};
    pc.point_step = 16;
    pc.row_step = pc.point_step * pc.width;
    pc.is_dense = true;
    pc.is_bigendian = false;
    pc.data.assign(pc.row_step, 0);
    const float z = static_cast<float>(det_params_.floor_z);
    std::size_t k = 0;   // index among the used points (res.is_matched)
    for (std::size_t i = 0; i < pts.size(); ++i) {
      uint8_t * p = pc.data.data() + i * pc.point_step;
      std::memcpy(p, &pts[i].x, 4);
      std::memcpy(p + 4, &pts[i].y, 4);
      std::memcpy(p + 8, &z, 4);
      p[12] = pts[i].paint;
      p[14] = occluded[i] ? 0 : 1;
      if (!occluded[i]) {
        p[13] = k < res.is_matched.size() ? res.is_matched[k] : 0;
        ++k;
      }
    }
    points_pub_->publish(pc);
  }

  void record_time(double total_ms, double detect_ms, double match_ms, std::size_t points, double tf_wait_ms)
  {
    times_.push_back(total_ms);
    if (times_.size() > 100) {
      times_.pop_front();
    }
    window_.push_back({total_ms, detect_ms, match_ms, static_cast<double>(points), tf_wait_ms});
    max_total_ms_ = std::max(max_total_ms_, total_ms);
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_stats_).count() < stats_period_s_) {
      return;
    }
    last_stats_ = now;
    auto median = [](std::vector<double> v) {
        if (v.empty()) {
          return 0.0;
        }
        std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
        return v[v.size() / 2];
      };
    std::vector<double> tot, det, mat, pts, tfw;
    for (const auto & w : window_) {
      tot.push_back(w[0]);
      det.push_back(w[1]);
      mat.push_back(w[2]);
      pts.push_back(w[3]);
      tfw.push_back(w[4]);
    }
    RCLCPP_INFO(get_logger(), "%zu frames in %.0f s: per frame median %.2f ms, max %.2f ms "
      "(detection median %.2f ms, matching median %.2f ms), median %.0f points, TF wait median %.2f ms; "
      "since start %zu frames, %zu poses, %zu rejected, %zu skipped (rate), max %.2f ms",
      window_.size(), stats_period_s_, median(tot), *std::max_element(tot.begin(), tot.end()),
      median(det), median(mat), median(pts), median(tfw), frames_, published_, rejected_, skipped_,
      max_total_ms_);
    window_.clear();
  }

  void publish_status(bool always)
  {
    std::ostringstream s;
    std::vector<double> t(times_.begin(), times_.end());
    double med = 0.0, mx = 0.0;
    if (!t.empty()) {
      std::sort(t.begin(), t.end());
      med = t[t.size() / 2];
      mx = t.back();
    }
    // Correction and sigma relative to the rover's heading.
    const double h = last_.pose.yaw, c = std::cos(h), sn = std::sin(h);
    const double along = c * last_.dx + sn * last_.dy, across = -sn * last_.dx + c * last_.dy;
    const auto & P = last_.cov;
    const double var_along = c * c * P[0] + 2 * c * sn * P[1] + sn * sn * P[4];
    const double var_across = sn * sn * P[0] - 2 * c * sn * P[1] + c * c * P[4];
    s << "state=" << state_ << ";frames=" << frames_ << ";published=" << published_
      << ";rejected=" << rejected_ << ";skipped=" << skipped_
      << ";points=" << last_.points << ";occluded=" << last_occluded_ << ";matched=" << last_.matched
      << ";inliers=" << last_.inliers
      << ";rms_m=" << fixed(last_.rms_m, 4)
      << ";corr_along_m=" << fixed(along, 3) << ";corr_across_m=" << fixed(across, 3)
      << ";corr_yaw_deg=" << fixed(last_.dyaw / kDeg, 2)
      << ";sigma_along_m=" << fixed(std::sqrt(std::max(0.0, var_along)), 3)
      << ";sigma_across_m=" << fixed(std::sqrt(std::max(0.0, var_across)), 4)
      << ";sigma_yaw_deg=" << fixed(std::sqrt(std::max(0.0, P[8])) / kDeg, 3)
      << ";ms_median=" << fixed(med, 2) << ";ms_max=" << fixed(mx, 2);
    const auto & L = last_locate_;
    s << ";mode=" << (L.acquisition ? "acquisition" : "tracking") << ";candidates=" << L.candidates
      << ";refined=" << L.refined << ";best_fraction=" << (L.acquisition ? fixed(L.best_fraction, 2) : std::string())
      << ";second_fraction=" << (L.acquisition && L.second_fraction >= 0.0 ? fixed(L.second_fraction, 2) :
      std::string())
      << ";acquire=" << L.acquire
      << ";detail=" << detail_;
    const std::string text = s.str();
    if (!always && text == last_status_) {
      return;
    }
    last_status_ = text;
    std_msgs::msg::String msg;
    msg.data = text;
    status_pub_->publish(msg);
  }

  std::string course_frame_;
  std::string base_frame_;
  double max_rate_hz_{5.0};
  double tf_timeout_s_{0.1};
  double stats_period_s_{30.0};
  double pixel_offset_{0.0};
  double occluder_margin_m_{0.05};
  lane::DetectionParams det_params_;
  lane::MatchParams match_params_;
  lane::MapPaints paints_;

  lane::LaneDetector detector_;
  bool detector_ready_{false};
  lane::LineMap map_;
  lane::DistanceField field_;
  lane::AcquireParams acquire_params_;
  double course_pose_timeout_s_{1.0};
  lane::Uncertainty course_unc_;
  std::chrono::steady_clock::time_point course_unc_time_{};
  lane::LocateResult last_locate_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr course_pose_sub_;
  std::vector<lane::Segment> occluders_;
  std::size_t last_occluded_{0};
  sensor_msgs::msg::CameraInfo info_;
  bool have_info_{false};

  bool have_last_{false};
  rclcpp::Time last_stamp_;
  lane::MatchResult last_;
  std::size_t frames_{0};
  std::size_t published_{0};
  std::size_t rejected_{0};
  std::size_t skipped_{0};
  std::deque<double> times_;
  std::vector<std::array<double, 5>> window_;
  double max_total_ms_{0.0};
  std::chrono::steady_clock::time_point last_stats_{std::chrono::steady_clock::now()};
  std::string state_{"waiting"};
  std::string detail_;
  std::string last_status_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  std::FILE * dump_{nullptr};
};

}  // namespace course_map

RCLCPP_COMPONENTS_REGISTER_NODE(course_map::LaneMarkingLocalizer)
