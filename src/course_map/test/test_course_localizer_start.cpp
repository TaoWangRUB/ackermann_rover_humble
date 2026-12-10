// course_localizer without markers (change add-marker-free-course-start),
// node level like test_course_localizer_lane.cpp: start modes, the position
// states in the status, the initial pose topic, use_markers false, the labels
// timeout rules, the remembered pose file, start_mode markers as before, and
// a silent lane node taking the confirmation back.
#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "course_map/course_pose_file.hpp"

namespace
{

constexpr double kDeg = M_PI / 180.0;

struct Pose
{
  double x, y, yaw;
};

Pose compose(const Pose & T, const Pose & q)
{
  const double c = std::cos(T.yaw), s = std::sin(T.yaw);
  return {T.x + c * q.x - s * q.y, T.y + s * q.x + c * q.y, T.yaw + q.yaw};
}

Pose inverse(const Pose & T)
{
  const double c = std::cos(T.yaw), s = std::sin(T.yaw);
  return {-(c * T.x + s * T.y), -(-s * T.x + c * T.y), -T.yaw};
}

// The rover on the course at (2.0, 0.3) heading along course x; RTAB-Map's
// map -> odom and the odometry are arbitrary.
const Pose kRover{2.0, 0.3, 0.0};
const Pose kMapOdom{0.3, -0.1, 4.0 * kDeg};
const Pose kOdomBase{0.7, 0.2, -15.0 * kDeg};

class LocalizerStart : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    const std::string id = std::to_string(getpid()) + "_" +
      ::testing::UnitTest::GetInstance()->current_test_info()->name();
    course_ = "course_" + id;
    map_ = "map_" + id;
    odom_ = "odom_" + id;
    base_ = "base_" + id;
    topic_ = "/test_start_" + id;
    dir_ = std::filesystem::temp_directory_path() / ("course_start_" + id);
  }

  // lane: lane poses on; extra: more parameters.
  void start(bool lane, const std::vector<std::string> & extra = {})
  {
    loader_ = std::make_unique<class_loader::ClassLoader>(COURSE_MAP_COMPONENTS_LIB);
    std::string factory_name;
    for (const auto & name : loader_->getAvailableClasses<rclcpp_components::NodeFactory>()) {
      if (name.find("course_map::CourseLocalizer") != std::string::npos) {
        factory_name = name;
      }
    }
    ASSERT_FALSE(factory_name.empty());
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(factory_name);
    rclcpp::NodeOptions options;
    std::vector<std::string> args = {"--ros-args",
      "-p", "marker_ids:=[1, 2, 3]", "-p", "marker_x:=[0.0, 1.0, 0.0]", "-p", "marker_y:=[0.0, 0.0, 1.0]",
      "-p", "course_frame:=" + course_, "-p", "map_frame:=" + map_,
      "-p", "base_frame:=" + base_, "-p", "odom_frame:=" + odom_,
      "-p", "labels_topic:=" + topic_ + "_labels", "-p", "status_topic:=" + topic_ + "_status",
      "-p", "initial_pose_topic:=" + topic_ + "_initial", "-p", "pose_topic:=" + topic_ + "_cpose",
      "-p", "semantic_map_topic:=''", "-p", "tf_rate_hz:=20.0", "-p", "status_period_s:=0.5"};
    if (lane) {
      args.insert(args.end(), {"-p", "lane_pose_topic:=" + topic_ + "_pose",
          "-p", "lane_status_topic:=" + topic_ + "_lane_status"});
    }
    args.insert(args.end(), extra.begin(), extra.end());
    options.arguments(args);
    wrapper_ = std::make_unique<rclcpp_components::NodeInstanceWrapper>(factory_->create_node_instance(options));
    node_ = std::static_pointer_cast<rclcpp::Node>(wrapper_->get_node_instance());

    helper_ = std::make_shared<rclcpp::Node>("start_test_helper");
    labels_pub_ = helper_->create_publisher<visualization_msgs::msg::MarkerArray>(
      topic_ + "_labels", rclcpp::QoS(1).reliable());
    pose_pub_ = helper_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      topic_ + "_pose", rclcpp::QoS(10));
    initial_pub_ = helper_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      topic_ + "_initial", rclcpp::QoS(10));
    lane_status_pub_ = helper_->create_publisher<std_msgs::msg::String>(
      topic_ + "_lane_status", rclcpp::QoS(1).reliable().transient_local());
    status_sub_ = helper_->create_subscription<std_msgs::msg::String>(
      topic_ + "_status", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::SharedPtr m) {status_ = m->data;});
    cpose_sub_ = helper_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      topic_ + "_cpose", rclcpp::QoS(10),
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {cpose_ = *m; ++cpose_count_;});
    tf_sub_ = helper_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100),
      [this](tf2_msgs::msg::TFMessage::SharedPtr m) {
        for (const auto & t : m->transforms) {
          if (t.header.frame_id == course_ && t.child_frame_id == map_) {
            const auto & q = t.transform.rotation;
            tf_ = Pose{t.transform.translation.x, t.transform.translation.y,
              std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
            ++tf_count_;
          }
        }
      });
    exec_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    exec_->add_node(node_);
    exec_->add_node(helper_);
    stb_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(helper_);
    tfb_ = std::make_unique<tf2_ros::TransformBroadcaster>(helper_);
    stb_->sendTransform(make_tf(odom_, base_, kOdomBase));
  }

  void stop()
  {
    if (exec_) {
      exec_->remove_node(helper_);
      exec_->remove_node(node_);
    }
    exec_.reset();
    stb_.reset();
    tfb_.reset();
    labels_pub_.reset();
    pose_pub_.reset();
    initial_pub_.reset();
    lane_status_pub_.reset();
    status_sub_.reset();
    cpose_sub_.reset();
    tf_sub_.reset();
    node_.reset();
    helper_.reset();
    wrapper_.reset();   // the node's destructor (pose file at shutdown)
    factory_.reset();
    status_.clear();
    tf_count_ = 0;
    cpose_count_ = 0;
    published_ = 0;
  }

  void TearDown() override
  {
    stop();
    std::error_code ec;
    std::filesystem::remove_all(dir_, ec);
  }

  void spin_for(double seconds, const std::function<bool()> & done = nullptr)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      if (std::chrono::steady_clock::now() >= next_map_odom_) {
        next_map_odom_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
        auto t = make_tf(map_, odom_, kMapOdom);
        t.header.stamp = helper_->now();
        tfb_->sendTransform(t);
      }
      exec_->spin_some(std::chrono::milliseconds(20));
      if (done && done()) {
        return;
      }
    }
  }

  bool wait_value(const std::string & key, const std::string & v, double seconds)
  {
    spin_for(seconds, [&]() {return value(key) == v;});
    return value(key) == v;
  }

  void send_labels(const Pose & T)
  {
    const Pose Ti = inverse(T);
    visualization_msgs::msg::MarkerArray a;
    const double xs[3] = {0.0, 1.0, 0.0}, ys[3] = {0.0, 0.0, 1.0};
    for (int i = 0; i < 3; ++i) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = map_;
      m.ns = "landmarks";
      m.id = -(i + 1);
      const Pose p = compose(Ti, Pose{xs[i], ys[i], 0.0});
      m.pose.position.x = p.x;
      m.pose.position.y = p.y;
      a.markers.push_back(m);
    }
    labels_pub_->publish(a);
  }

  // course -> map for the rover at kRover: T = rover * (map -> base)^-1.
  static Pose course_map_truth() {return compose(kRover, inverse(compose(kMapOdom, kOdomBase)));}

  void send_lane_pose(const Pose & z)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    m.header.stamp = node_->now();
    m.header.frame_id = course_;
    m.pose.pose.position.x = z.x;
    m.pose.pose.position.y = z.y;
    m.pose.pose.orientation.z = std::sin(z.yaw / 2);
    m.pose.pose.orientation.w = std::cos(z.yaw / 2);
    m.pose.covariance[0] = 0.5 * 0.5;
    m.pose.covariance[7] = 0.005 * 0.005;
    m.pose.covariance[35] = std::pow(0.2 * kDeg, 2);
    pose_pub_->publish(m);
    ++published_;
  }

  // The lane node's status: cumulative frames and published poses (default:
  // the lane poses sent so far), the last frame's points and acquire.
  void send_lane_status(int frames, const std::string & acquire, int points = -1, int published = -1)
  {
    std_msgs::msg::String m;
    m.data = "state=lost;frames=" + std::to_string(frames) + ";published=" +
      std::to_string(published >= 0 ? published : published_) + ";" +
      (points >= 0 ? "points=" + std::to_string(points) + ";" : std::string()) + "mode=acquisition;acquire=" +
      acquire + ";detail=test";
    lane_status_pub_->publish(m);
  }

  // The rover's pose on the course through what the node sends.
  Pose estimate() const {return compose(compose(tf_, kMapOdom), kOdomBase);}

  std::string value(const std::string & key) const
  {
    const auto k = key + "=";
    std::size_t i = status_.rfind(";" + k);
    if (i == std::string::npos) {
      if (status_.compare(0, k.size(), k) != 0) {
        return "<none>";
      }
      i = 0;
    } else {
      i += 1;
    }
    const auto j = status_.find(';', i);
    return status_.substr(i + k.size(), j == std::string::npos ? std::string::npos : j - i - k.size());
  }

  static geometry_msgs::msg::TransformStamped make_tf(
    const std::string & parent, const std::string & child, const Pose & p)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = parent;
    t.child_frame_id = child;
    t.transform.translation.x = p.x;
    t.transform.translation.y = p.y;
    t.transform.rotation.z = std::sin(p.yaw / 2);
    t.transform.rotation.w = std::cos(p.yaw / 2);
    return t;
  }

  std::string course_, map_, odom_, base_, topic_;
  std::filesystem::path dir_;
  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  std::unique_ptr<rclcpp_components::NodeInstanceWrapper> wrapper_;
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<rclcpp::Node> helper_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> stb_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tfb_;
  std::chrono::steady_clock::time_point next_map_odom_{};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr labels_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lane_status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr cpose_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  std::string status_;
  Pose tf_{0, 0, 0};
  int tf_count_{0};
  geometry_msgs::msg::PoseWithCovarianceStamped cpose_;
  int cpose_count_{0};
  int published_{0};   // lane poses sent since start()
};

const std::vector<std::string> kPlaceStart = {"-p", "start_mode:=place", "-p", "start_place:=start",
  "-p", "start_pose:=[2.0, 0.3, 0.0]"};

std::vector<std::string> operator+(std::vector<std::string> a, const std::vector<std::string> & b)
{
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

TEST_F(LocalizerStart, MarkersModeIsTheMarkerFitAsBefore)
{
  start(false, {"-p", "start_mode:=markers", "-p", "use_markers:=true"});
  spin_for(1.0);
  send_labels(Pose{0.5, -0.2, 10.0 * kDeg});
  spin_for(5.0, [this]() {return status_.rfind("state=initialised", 0) == 0 && tf_count_ > 3;});
  EXPECT_EQ(status_,
    "state=initialised;markers_used=3;ids=1,2,3;seen=1,2,3;unknown=;rejected=;rms_m=0.000;"
    "max_error_m=0.000;baseline_m=1.41;x=0.500;y=-0.200;yaw_deg=10.00;detail=fit valid");
  // Nothing of the marker-free start runs.
  EXPECT_EQ(node_->count_subscribers(topic_ + "_initial"), 0u);
  EXPECT_EQ(node_->count_publishers(topic_ + "_cpose"), 0u);
}

TEST_F(LocalizerStart, PlaceStartIsUnconfirmedUntilTheLinesBackIt)
{
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  spin_for(5.0, [this]() {return tf_count_ > 3 && cpose_count_ > 3 && value("x") != "<none>";});
  EXPECT_EQ(status_.rfind("state=not_initialised", 0), 0u) << status_;
  EXPECT_EQ(value("source"), "place");
  EXPECT_EQ(value("sigma_along_m"), "0.100");
  EXPECT_EQ(value("sigma_across_m"), "0.100");
  EXPECT_EQ(value("sigma_yaw_deg"), "10.00");
  EXPECT_NE(status_.find("not yet backed by lane lines"), std::string::npos) << status_;
  // course -> map is sent while unconfirmed and puts the rover at the place.
  ASSERT_GT(tf_count_, 3);
  const Pose est = estimate();
  EXPECT_NEAR(est.x, kRover.x, 1e-6);
  EXPECT_NEAR(est.y, kRover.y, 1e-6);
  EXPECT_NEAR(std::remainder(est.yaw - kRover.yaw, 2 * M_PI), 0.0, 1e-6);
  // The pose for the lane node: base in course with the prior's covariance.
  ASSERT_GT(cpose_count_, 3);
  EXPECT_EQ(cpose_.header.frame_id, course_);
  EXPECT_NEAR(cpose_.pose.pose.position.x, kRover.x, 1e-6);
  EXPECT_NEAR(cpose_.pose.covariance[0], 0.01, 1e-4);   // + the time noise since the prior
  EXPECT_NEAR(cpose_.pose.covariance[35], std::pow(10.0 * kDeg, 2), 1e-4);
  // No labels subscription with use_markers false.
  EXPECT_EQ(node_->count_subscribers(topic_ + "_labels"), 0u);

  // Five lane poses where the rover is: confirmed.
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  EXPECT_EQ(status_.rfind("state=initialised", 0), 0u) << status_;
  EXPECT_EQ(value("lane_accepted"), "6");
  EXPECT_EQ(value("markers_used"), "0");
  EXPECT_LE(std::stod(value("sigma_across_m")), 0.01);
}

TEST_F(LocalizerStart, ImagesWithoutLanePosesTimeOutToUnknown)
{
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false", "-p", "confirm_timeout_s:=1.0",
      "-p", "test_start_error:=[0.05, 0.02, 2.0]"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  EXPECT_EQ(value("test_start_error"), "0.050,0.020,2.00");
  spin_for(1.0, [this]() {return tf_count_ > 3;});
  // The prior is the place plus the test error (along = course x here).
  EXPECT_NEAR(estimate().x, kRover.x + 0.05, 1e-6);
  EXPECT_NEAR(estimate().y, kRover.y + 0.02, 1e-6);
  int frames = 3;
  send_lane_status(frames, "no_fit");   // the first message is the baseline
  for (int i = 0; i < 20 && value("position") != "unknown"; ++i) {
    spin_for(0.15);
    frames += 2;
    send_lane_status(frames, "no_fit");
  }
  ASSERT_TRUE(wait_value("position", "unknown", 2.0)) << status_;
  EXPECT_NE(status_.find("does not agree with the lines in view"), std::string::npos) << status_;
  // Nothing is sent while unknown.
  const int n = tf_count_;
  const int c = cpose_count_;
  spin_for(0.5);
  EXPECT_EQ(tf_count_, n);
  EXPECT_EQ(cpose_count_, c);
}

TEST_F(LocalizerStart, AnAmbiguousSearchHoldsConfirmationBack)
{
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  send_lane_status(1, "ok");
  spin_for(0.2);
  int frames = 1;
  for (int i = 0; i < 4; ++i) {
    send_lane_pose(kRover);
    send_lane_status(++frames, "ok");
    spin_for(0.1);
  }
  send_lane_status(++frames, "ambiguous");
  spin_for(0.2);
  send_lane_pose(kRover);
  send_lane_status(++frames, "ok");
  spin_for(1.0);
  EXPECT_EQ(value("position"), "unconfirmed") << status_;
  EXPECT_NE(status_.find("ambiguous"), std::string::npos) << status_;
  for (int i = 0; i < 5; ++i) {
    send_lane_pose(kRover);
    send_lane_status(++frames, "ok");
    spin_for(0.1);
  }
  EXPECT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
}

TEST_F(LocalizerStart, InitialPoseSetsAPrior)
{
  start(false, {"-p", "use_markers:=false"});
  ASSERT_TRUE(wait_value("position", "unknown", 5.0)) << status_;
  EXPECT_NE(status_.find("use_markers is false"), std::string::npos) << status_;
  EXPECT_EQ(node_->count_subscribers(topic_ + "_labels"), 0u);
  spin_for(1.0, [this]() {return node_->count_publishers(topic_ + "_initial") > 0;});
  geometry_msgs::msg::PoseWithCovarianceStamped m;
  m.header.frame_id = course_;
  m.pose.pose.position.x = kRover.x;
  m.pose.pose.position.y = kRover.y;
  m.pose.pose.orientation.w = 1.0;   // all-zero covariance: the default sigmas
  initial_pub_->publish(m);
  ASSERT_TRUE(wait_value("position", "unconfirmed", 3.0)) << status_;
  EXPECT_EQ(value("source"), "initial_pose");
  EXPECT_EQ(value("sigma_along_m"), "0.100");
  EXPECT_EQ(value("sigma_yaw_deg"), "10.00");
  // With its own covariance; another frame is ignored.
  m.pose.covariance[0] = m.pose.covariance[7] = 0.02 * 0.02;
  m.pose.covariance[35] = std::pow(2.0 * kDeg, 2);
  initial_pub_->publish(m);
  EXPECT_TRUE(wait_value("sigma_yaw_deg", "2.00", 3.0)) << status_;
  EXPECT_EQ(value("sigma_along_m"), "0.020");
  m.header.frame_id = "elsewhere";
  m.pose.covariance[35] = std::pow(5.0 * kDeg, 2);
  initial_pub_->publish(m);
  spin_for(0.5);
  EXPECT_EQ(value("sigma_yaw_deg"), "2.00");
}

TEST_F(LocalizerStart, LabelsTimeoutDropsOnlyAMarkerPosition)
{
  // Position from the place, confirmed by the lines, then a marker fit
  // (mixed in): kept after the labels stop.
  start(true, kPlaceStart + std::vector<std::string>{"-p", "labels_timeout_s:=1.0"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 5.0)) << status_;
  send_labels(course_map_truth());
  ASSERT_TRUE(wait_value("markers_used", "3", 5.0)) << status_;
  spin_for(0.5);
  EXPECT_EQ(value("source"), "place");
  spin_for(3.0, [this]() {return status_.find("no RTAB-Map landmarks") != std::string::npos;});
  EXPECT_NE(status_.find("no RTAB-Map landmarks"), std::string::npos) << status_;
  EXPECT_EQ(value("position"), "confirmed") << status_;
  EXPECT_EQ(value("source"), "place");
  stop();

  // A place start not yet confirmed: the marker fit replaces it (source
  // markers), so the labels timeout then drops it.
  start(true, kPlaceStart + std::vector<std::string>{"-p", "labels_timeout_s:=1.0"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  send_labels(course_map_truth());
  ASSERT_TRUE(wait_value("position", "confirmed", 5.0)) << status_;
  EXPECT_EQ(value("source"), "markers");
  ASSERT_TRUE(wait_value("position", "unknown", 4.0)) << status_;
  stop();

  // Position from the markers: dropped as before.
  start(true, {"-p", "labels_timeout_s:=1.0"});
  spin_for(1.0);
  send_labels(course_map_truth());
  ASSERT_TRUE(wait_value("position", "confirmed", 5.0)) << status_;
  EXPECT_EQ(value("source"), "markers");
  EXPECT_EQ(status_.rfind("state=initialised", 0), 0u) << status_;
  ASSERT_TRUE(wait_value("position", "unknown", 4.0)) << status_;
  EXPECT_EQ(status_.rfind("state=not_initialised", 0), 0u) << status_;
}

TEST_F(LocalizerStart, FirstMarkerFitCountsAfterAPrior)
{
  // TEST SETTING test_ignore_marker_fits_after_first with a place start: the
  // first marker fit is taken (it replaces the unconfirmed prior), later ones
  // are ignored.
  start(true, kPlaceStart + std::vector<std::string>{"-p", "test_ignore_marker_fits_after_first:=true"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  send_labels(course_map_truth());
  ASSERT_TRUE(wait_value("position", "confirmed", 5.0)) << status_;
  EXPECT_EQ(value("source"), "markers");
  spin_for(0.5);
  const Pose before = estimate();
  Pose shifted = course_map_truth();
  shifted.x += 0.3;
  send_labels(shifted);
  spin_for(2.0, [this]() {return status_.find("(ignored: test_ignore_marker_fits_after_first)") != std::string::npos;});
  EXPECT_NE(status_.find("(ignored: test_ignore_marker_fits_after_first)"), std::string::npos) << status_;
  spin_for(0.5);
  EXPECT_NEAR(estimate().x, before.x, 1e-3);
}

TEST_F(LocalizerStart, LaneFramesThatDoNotAgreeUnconfirm)
{
  // Frames with enough points (lane status points >= support_min_points):
  // while they give accepted lane poses the position confirms; 5 of them in
  // a row without a pose (support_streak) take the confirmation back.
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  int frames = 0;
  send_lane_status(frames, "", 100);
  spin_for(0.2);
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
    send_lane_status(++frames, "ok", 100);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 5.0)) << status_;
  for (int i = 0; i < 25 && value("position") == "confirmed"; ++i) {
    send_lane_status(++frames, "no_fit", 100);
    spin_for(0.15);
  }
  ASSERT_TRUE(wait_value("position", "unconfirmed", 3.0)) << status_;
  EXPECT_NE(status_.find("no longer backed: the last 5 lane frames"), std::string::npos) << status_;
  EXPECT_NE(status_.find("covariance widened by 0.10 m / 10.0 deg"), std::string::npos) << status_;
  EXPECT_NE(value("support_share"), "") << status_;
}

TEST_F(LocalizerStart, StatusBeforePoseCountsEveryFrameOnce)
{
  // Two topics, no order between them: the status of frame N (counting its
  // pose as published) arrives before the pose of frame N, 30 times. Every
  // frame gave an accepted pose: share 1.00, and the pose file at the stop.
  const std::string file = (dir_ / "pose.yaml").string();
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false", "-p", "pose_file:=" + file,
      "-p", "course_name:=testcourse"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  send_lane_status(0, "", 100, 0);   // the baseline
  spin_for(0.2);
  for (int i = 1; i <= 30; ++i) {
    send_lane_status(i, "ok", 100, i);
    spin_for(0.05);
    send_lane_pose(kRover);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  spin_for(0.6);
  EXPECT_EQ(value("support_share"), "1.00/20") << status_;
  spin_for(4.0, [&file]() {return std::filesystem::exists(file);});
  EXPECT_TRUE(std::filesystem::exists(file));
}

TEST_F(LocalizerStart, StatusCoveringTwoFramesCountsBothPoses)
{
  // One status for two frames that both gave a pose (the second status of
  // the pair was not seen): both poses count, the status adds nothing.
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  send_lane_status(0, "", 100, 0);   // the baseline
  spin_for(0.2);
  for (int i = 1; i <= 15; ++i) {
    send_lane_pose(kRover);
    spin_for(0.05);
    send_lane_pose(kRover);
    spin_for(0.05);
    send_lane_status(2 * i, "ok", 100);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  spin_for(0.6);
  EXPECT_EQ(value("support_share"), "1.00/20") << status_;
}

TEST_F(LocalizerStart, MarkersModeLanePosesMakeNoSupportEntries)
{
  // Markers mode with lane poses on and no lane status (the default path):
  // no support window, as before.
  start(true, {"-p", "lane_status_topic:=''"});
  spin_for(1.0);
  send_labels(course_map_truth());
  ASSERT_TRUE(wait_value("position", "confirmed", 5.0)) << status_;
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
  }
  spin_for(0.6);
  EXPECT_NE(value("lane_accepted"), "0") << status_;
  EXPECT_EQ(value("support_share"), "") << status_;
}

TEST_F(LocalizerStart, PoseFileRemovedWhenTheRoverLeaves)
{
  const std::string file = (dir_ / "pose.yaml").string();
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false", "-p", "pose_file:=" + file,
      "-p", "course_name:=testcourse"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  int frames = 0;
  send_lane_status(frames, "", 100);   // the baseline
  spin_for(0.2);
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
    send_lane_status(++frames, "ok", 100);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  spin_for(4.0, [&file]() {return std::filesystem::exists(file);});
  ASSERT_TRUE(std::filesystem::exists(file));
  // 3 cm: still the place it describes.
  stb_->sendTransform(make_tf(odom_, base_, compose(kOdomBase, Pose{0.03, 0.0, 0.0})));
  spin_for(0.5);
  EXPECT_TRUE(std::filesystem::exists(file));
  // 0.2 m: gone.
  stb_->sendTransform(make_tf(odom_, base_, compose(kOdomBase, Pose{0.2, 0.0, 0.0})));
  spin_for(2.0, [&file]() {return !std::filesystem::exists(file);});
  EXPECT_FALSE(std::filesystem::exists(file));
  stop();

  // The next remembered start has no pose.
  start(true, {"-p", "start_mode:=remembered", "-p", "use_markers:=false", "-p", "pose_file:=" + file,
      "-p", "course_name:=testcourse"});
  ASSERT_TRUE(wait_value("position", "unknown", 5.0)) << status_;
  EXPECT_NE(status_.find("no remembered pose"), std::string::npos) << status_;
  stop();

  // A file found at start (any start mode, valid or not) is tied to the
  // first odometry: gone once the rover has moved.
  {
    std::ofstream f(file);
    f << "not a pose file\n";
  }
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false", "-p", "pose_file:=" + file,
      "-p", "course_name:=testcourse"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  spin_for(0.5);
  EXPECT_TRUE(std::filesystem::exists(file));
  stb_->sendTransform(make_tf(odom_, base_, compose(kOdomBase, Pose{0.2, 0.0, 0.0})));
  spin_for(2.0, [&file]() {return !std::filesystem::exists(file);});
  EXPECT_FALSE(std::filesystem::exists(file));
}

TEST_F(LocalizerStart, StandingDoesNotGrowTheSigmasNorLoseTheRememberedStart)
{
  // Phase J: the time noise raised (0.08 m per sqrt(s)) so that without the
  // standstill rule sigma along passes lost_sigma_xy_m (0.25 m) within the
  // test. The rover stands; the lines in view carry nothing along. Position
  // confirmed throughout, the file at shutdown with the sigma along of the
  // stop, and a remembered start from it confirms.
  const std::string file = (dir_ / "pose.yaml").string();
  const std::vector<std::string> common{"-p", "use_markers:=false", "-p", "pose_file:=" + file,
    "-p", "course_name:=testcourse", "-p", "process_sigma_xy_m_per_sqrt_s:=0.08"};
  start(true, kPlaceStart + common);
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  int frames = 0;
  send_lane_status(frames, "", 100);   // the baseline
  spin_for(0.2);
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
    send_lane_status(++frames, "ok", 100);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  spin_for(4.0, [&file]() {return std::filesystem::exists(file);});
  ASSERT_TRUE(std::filesystem::exists(file));
  course_map::RememberedPose at_stop;
  std::string error;
  const std::string hash = course_map::lane_map_hash({}, {}, {}, {}, {}, {});
  ASSERT_TRUE(course_map::read_pose_file(file, "testcourse", hash, at_stop, &error)) << error;
  // 12 s more standing, lane frames at 2.5 Hz.
  for (int i = 0; i < 30; ++i) {
    send_lane_pose(kRover);
    spin_for(0.2);
    send_lane_status(++frames, "ok", 100);
    spin_for(0.2);
    ASSERT_EQ(value("position"), "confirmed") << status_;
  }
  spin_for(0.6);
  EXPECT_NEAR(std::stod(value("sigma_along_m")), at_stop.sigma_along_m, 0.002) << status_;
  stop();   // the shutdown write
  course_map::RememberedPose at_end;
  ASSERT_TRUE(course_map::read_pose_file(file, "testcourse", hash, at_end, &error)) << error;
  EXPECT_NEAR(at_end.sigma_along_m, at_stop.sigma_along_m, 0.001);
  EXPECT_LT(at_end.sigma_along_m, 0.25);

  start(true, std::vector<std::string>{"-p", "start_mode:=remembered"} + common);
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  EXPECT_EQ(value("source"), "remembered");
  frames = 0;
  send_lane_status(frames, "", 100);
  spin_for(0.2);
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
    send_lane_status(++frames, "ok", 100);
    spin_for(0.1);
  }
  EXPECT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
}

TEST_F(LocalizerStart, PoseFileAtStandstillThenRememberedStart)
{
  const std::string file = (dir_ / "pose.yaml").string();
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false", "-p", "pose_file:=" + file,
      "-p", "course_name:=testcourse"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  // Lane frames with enough points, each with an accepted lane pose: the
  // file needs at least 5 of them since the stop and none without.
  int frames = 0;
  send_lane_status(frames, "", 100);   // the baseline
  spin_for(0.2);
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
    send_lane_status(++frames, "ok", 100);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  // The rover stands still: written within 2 s (+ the 10 Hz tick).
  spin_for(4.0, [&file]() {return std::filesystem::exists(file);});
  ASSERT_TRUE(std::filesystem::exists(file));
  course_map::RememberedPose rp;
  std::string error;
  const std::string hash = course_map::lane_map_hash({}, {}, {}, {}, {}, {});
  ASSERT_TRUE(course_map::read_pose_file(file, "testcourse", hash, rp, &error)) << error;
  EXPECT_NEAR(rp.x, kRover.x, 1e-3);
  EXPECT_NEAR(rp.y, kRover.y, 1e-3);
  EXPECT_LE(rp.sigma_across_m, 0.01);
  stop();

  // Next start from the file: unconfirmed, the file's sigmas but at least
  // 5 cm / 3 deg (along was not seen: the lines are parallel).
  start(true, {"-p", "start_mode:=remembered", "-p", "use_markers:=false", "-p", "pose_file:=" + file,
      "-p", "course_name:=testcourse"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  EXPECT_EQ(value("source"), "remembered");
  EXPECT_NEAR(std::stod(value("sigma_along_m")), std::max(0.05, rp.sigma_along_m), 0.002) << status_;
  EXPECT_GT(rp.sigma_along_m, 0.05);
  EXPECT_EQ(value("sigma_across_m"), "0.050");
  EXPECT_EQ(value("sigma_yaw_deg"), "3.00");
  spin_for(1.0, [this]() {return tf_count_ > 3;});
  EXPECT_NEAR(estimate().x, kRover.x, 1e-3);
  stop();

  // Another course: the file is not used.
  start(true, {"-p", "start_mode:=remembered", "-p", "use_markers:=false", "-p", "pose_file:=" + file,
      "-p", "course_name:=othercourse"});
  ASSERT_TRUE(wait_value("position", "unknown", 5.0)) << status_;
  EXPECT_NE(status_.find("no remembered pose"), std::string::npos) << status_;
  stop();

  // auto: the file when valid ...
  start(true, {"-p", "start_mode:=auto", "-p", "pose_file:=" + file, "-p", "course_name:=testcourse"});
  ASSERT_TRUE(wait_value("source", "remembered", 5.0)) << status_;
  stop();
  // ... else the markers when in use.
  start(true, {"-p", "start_mode:=auto", "-p", "pose_file:=" + (dir_ / "none.yaml").string()});
  ASSERT_TRUE(wait_value("position", "unknown", 5.0)) << status_;
  EXPECT_NE(status_.find("waiting for markers"), std::string::npos) << status_;
}

TEST_F(LocalizerStart, ASilentLaneNodeTakesTheConfirmationBack)
{
  // Confirmed by the lines, the rover standing. Frames without a pose (no
  // line in view) keep it confirmed; then the lane node falls silent (no
  // status, no pose): unconfirmed with the reason within lane_silent_s (2 s,
  // the default) + one status period (0.5 s here), the sigmas as they were.
  // Frames and accepted lane poses again: confirmed again.
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  int frames = 0;
  send_lane_status(frames, "", 100);   // the baseline
  spin_for(0.2);
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
    send_lane_status(++frames, "ok", 100);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  for (int i = 0; i < 12; ++i) {   // 3 s of frames with too few points
    send_lane_status(++frames, "no_fit", 10);
    spin_for(0.25);
    ASSERT_EQ(value("position"), "confirmed") << status_;
  }
  const std::string across = value("sigma_across_m");
  send_lane_status(++frames, "no_fit", 10);   // the last frame
  const auto last = std::chrono::steady_clock::now();
  spin_for(3.0, [this]() {return value("position") != "confirmed";});
  const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - last).count();
  ASSERT_EQ(value("position"), "unconfirmed") << status_;
  EXPECT_GT(waited, 2.0) << status_;
  EXPECT_LE(waited, 2.0 + 0.5) << status_;
  EXPECT_NE(status_.find(";detail=no longer backed: no lane frame for "), std::string::npos) << status_;
  EXPECT_NE(status_.find(" s (lane camera or lane node silent)"), std::string::npos) << status_;
  EXPECT_EQ(status_.find("marker fit"), std::string::npos) << status_;
  EXPECT_EQ(status_.find("widened"), std::string::npos) << status_;
  EXPECT_EQ(status_.rfind("state=not_initialised", 0), 0u) << status_;
  EXPECT_EQ(value("sigma_across_m"), across) << status_;
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
    send_lane_status(++frames, "ok", 100);
    spin_for(0.1);
  }
  EXPECT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  stop();

  // lane_silent_s 0: no frame for 3 s, still confirmed.
  start(true, kPlaceStart + std::vector<std::string>{"-p", "use_markers:=false", "-p", "lane_silent_s:=0.0"});
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  spin_for(3.0);
  EXPECT_EQ(value("position"), "confirmed") << status_;
}

TEST_F(LocalizerStart, MarkerFitsBackThePositionWhileTheLaneNodeIsSilent)
{
  // Markers in use (place start, confirmed by the lines): valid marker fits
  // every 0.5 s keep the position confirmed for 3 s without a lane frame;
  // once they stop as well, unconfirmed within lane_silent_s + one status
  // period of the last fit (it enters marker_tf_delay_s, 0.1 s, after its
  // labels), the reason naming both.
  start(true, kPlaceStart);
  ASSERT_TRUE(wait_value("position", "unconfirmed", 5.0)) << status_;
  for (int i = 0; i < 6; ++i) {
    send_lane_pose(kRover);
    spin_for(0.1);
  }
  ASSERT_TRUE(wait_value("position", "confirmed", 3.0)) << status_;
  auto last = std::chrono::steady_clock::now();
  for (int i = 0; i < 6; ++i) {
    send_labels(course_map_truth());
    last = std::chrono::steady_clock::now();
    spin_for(0.5);
    ASSERT_EQ(value("position"), "confirmed") << status_;
  }
  EXPECT_EQ(value("markers_used"), "3") << status_;
  spin_for(3.0, [this]() {return value("position") != "confirmed";});
  const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - last).count();
  ASSERT_EQ(value("position"), "unconfirmed") << status_;
  EXPECT_GT(waited, 2.0) << status_;
  EXPECT_LE(waited, 2.0 + 0.15 + 0.5) << status_;
  EXPECT_NE(status_.find(";detail=no longer backed: no lane frame and no marker fit for "), std::string::npos)
    << status_;
  EXPECT_NE(status_.find(" s (lane camera or lane node silent)"), std::string::npos) << status_;
}

}  // namespace
