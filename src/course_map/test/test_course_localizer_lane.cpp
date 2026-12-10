// course_localizer with and without lane poses, the real node from its
// component library on topics and frames of its own:
//  - lane_pose_topic empty (the default): status and course -> map exactly
//    as before the lane poses existed (the marker fit);
//  - lane_pose_topic set: lane poses that put the rover 8 cm beside where
//    the markers put it pull course -> map there (across the lane), the
//    status counts them, and a lane pose far off is rejected by the gate;
//  - lane_pose_topic set: fused minus fit in the status is taken at the base
//    (along / across its heading), not between the two course -> map;
//  - lane_pose_topic set: RTAB-Map moving map -> odom (a correction) does
//    not move the rover on the course while the lines hold it; course -> map
//    takes the jump up;
//  - test_ignore_marker_fits_after_first: later fits (off or invalid) do not
//    move course -> map, the state stays initialised.

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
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

class LocalizerLane : public ::testing::Test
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
    topic_ = "/test_lane_" + id;
  }

  std::shared_ptr<rclcpp::Node> start(bool lane, const std::vector<std::string> & extra = {})
  {
    loader_ = std::make_unique<class_loader::ClassLoader>(COURSE_MAP_COMPONENTS_LIB);
    std::string factory_name;
    for (const auto & name : loader_->getAvailableClasses<rclcpp_components::NodeFactory>()) {
      if (name.find("course_map::CourseLocalizer") != std::string::npos) {
        factory_name = name;
      }
    }
    EXPECT_FALSE(factory_name.empty());
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(factory_name);
    rclcpp::NodeOptions options;
    std::vector<std::string> args = {"--ros-args",
      "-p", "marker_ids:=[1, 2, 3]", "-p", "marker_x:=[0.0, 1.0, 0.0]", "-p", "marker_y:=[0.0, 0.0, 1.0]",
      "-p", "course_frame:=" + course_, "-p", "map_frame:=" + map_,
      "-p", "labels_topic:=" + topic_ + "_labels", "-p", "status_topic:=" + topic_ + "_status",
      "-p", "semantic_map_topic:=''", "-p", "tf_rate_hz:=20.0", "-p", "status_period_s:=0.5"};
    if (lane) {
      args.insert(args.end(), {"-p", "lane_pose_topic:=" + topic_ + "_pose", "-p", "base_frame:=" + base_,
          "-p", "odom_frame:=" + odom_});
    }
    args.insert(args.end(), extra.begin(), extra.end());
    options.arguments(args);
    wrapper_ = std::make_unique<rclcpp_components::NodeInstanceWrapper>(
      factory_->create_node_instance(options));
    auto node = std::static_pointer_cast<rclcpp::Node>(wrapper_->get_node_instance());

    helper_ = std::make_shared<rclcpp::Node>("lane_test_helper");
    labels_pub_ = helper_->create_publisher<visualization_msgs::msg::MarkerArray>(
      topic_ + "_labels", rclcpp::QoS(1).reliable());
    pose_pub_ = helper_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      topic_ + "_pose", rclcpp::QoS(10));
    status_sub_ = helper_->create_subscription<std_msgs::msg::String>(
      topic_ + "_status", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::SharedPtr m) {status_ = m->data;});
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
    exec_->add_node(node);
    exec_->add_node(helper_);
    node_ = node;
    return node;
  }

  void TearDown() override
  {
    tfb_.reset();
    if (exec_) {
      exec_->remove_node(helper_);
      exec_->remove_node(node_);
    }
    exec_.reset();
    node_.reset();
    helper_.reset();
    wrapper_.reset();
    factory_.reset();
  }

  void spin_for(double seconds, const std::function<bool()> & done = nullptr)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      // map -> odom as RTAB-Map sends it: on /tf, 20 Hz.
      if (map_odom_on_ && std::chrono::steady_clock::now() >= next_map_odom_) {
        next_map_odom_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
        auto t = make_tf(map_, odom_, map_odom_);
        t.header.stamp = helper_->now();
        tfb_->sendTransform(t);
      }
      exec_->spin_some(std::chrono::milliseconds(20));
      if (done && done()) {
        return;
      }
    }
  }

  // Landmarks as RTAB-Map reports them for course -> map = T.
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

  void send_lane_pose(const Pose & z, double sx, double sy, double syaw)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    m.header.stamp = node_->now();
    m.header.frame_id = course_;
    m.pose.pose.position.x = z.x;
    m.pose.pose.position.y = z.y;
    m.pose.pose.orientation.z = std::sin(z.yaw / 2);
    m.pose.pose.orientation.w = std::cos(z.yaw / 2);
    m.pose.covariance[0] = sx * sx;
    m.pose.covariance[7] = sy * sy;
    m.pose.covariance[35] = syaw * syaw;
    pose_pub_->publish(m);
  }

  std::string value(const std::string & key) const
  {
    const auto k = ";" + key + "=";
    const auto i = status_.find(k);
    if (i == std::string::npos) {
      return "<none>";
    }
    const auto j = status_.find(';', i + 1);
    return status_.substr(i + k.size(), j - i - k.size());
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

  // odom -> base static; map -> odom on /tf from spin_for (set again to change).
  void send_tf_tree(tf2_ros::StaticTransformBroadcaster & stb, const Pose & map_odom, const Pose & odom_base)
  {
    stb.sendTransform(make_tf(odom_, base_, odom_base));
    if (!tfb_) {
      tfb_ = std::make_unique<tf2_ros::TransformBroadcaster>(helper_);
    }
    map_odom_ = map_odom;
    map_odom_on_ = true;
  }

  std::unique_ptr<tf2_ros::TransformBroadcaster> tfb_;
  Pose map_odom_{0, 0, 0};
  bool map_odom_on_{false};
  std::chrono::steady_clock::time_point next_map_odom_{};

  std::string course_, map_, odom_, base_, topic_;
  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  std::unique_ptr<rclcpp_components::NodeInstanceWrapper> wrapper_;
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<rclcpp::Node> helper_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr labels_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  std::string status_;
  Pose tf_{0, 0, 0};
  int tf_count_{0};
};

}  // namespace

TEST_F(LocalizerLane, OffIsTheMarkerFitAsBefore)
{
  start(false);
  const Pose T{0.5, -0.2, 10.0 * kDeg};
  spin_for(1.0);   // discovery
  send_labels(T);
  spin_for(5.0, [this]() {return status_.rfind("state=initialised", 0) == 0 && tf_count_ > 3;});
  // The status of the node before lane poses existed, key by key.
  EXPECT_EQ(status_,
    "state=initialised;markers_used=3;ids=1,2,3;seen=1,2,3;unknown=;rejected=;rms_m=0.000;"
    "max_error_m=0.000;baseline_m=1.41;x=0.500;y=-0.200;yaw_deg=10.00;detail=fit valid");
  ASSERT_GT(tf_count_, 3);
  EXPECT_NEAR(tf_.x, 0.5, 1e-9);
  EXPECT_NEAR(tf_.y, -0.2, 1e-9);
  EXPECT_NEAR(tf_.yaw, 10.0 * kDeg, 1e-9);
  // Lane poses on the default topic name are not listened to.
  EXPECT_EQ(node_->count_subscribers("/lane_marking/pose"), 0u);
}

TEST_F(LocalizerLane, OnConvergesToTheLinesAcrossAndTheGateRejects)
{
  start(true);
  // The markers put course -> map 8 cm off in y; the lines see the truth.
  const Pose truth{0.5, -0.2, 10.0 * kDeg};
  const Pose fit{0.5, -0.12, 10.0 * kDeg};
  // The rover on the course at (2.0, 0.3) heading along course x.
  const Pose rover{2.0, 0.3, 0.0};
  const Pose q = compose(inverse(truth), rover);   // base in map
  // RTAB-Map's map -> odom; odom -> base follows.
  const Pose map_odom{0.3, -0.1, 4.0 * kDeg};
  tf2_ros::StaticTransformBroadcaster stb(helper_);
  send_tf_tree(stb, map_odom, compose(inverse(map_odom), q));
  spin_for(1.0);
  send_labels(fit);
  spin_for(5.0, [this]() {return status_.rfind("state=initialised", 0) == 0 && tf_count_ > 3;});
  ASSERT_EQ(status_.rfind("state=initialised", 0), 0u) << status_;
  EXPECT_EQ(value("lane"), "on");
  spin_for(0.5);
  EXPECT_NEAR(tf_.y, -0.12, 1e-6);   // the fit until a lane pose comes

  for (int i = 0; i < 20; ++i) {
    send_lane_pose(rover, 0.5, 0.005, 0.2 * kDeg);
    spin_for(0.1);
  }
  spin_for(1.0);
  const Pose est = compose(tf_, q);
  EXPECT_NEAR(est.y, rover.y, 0.01) << status_;
  EXPECT_NEAR(std::remainder(est.yaw - rover.yaw, 2 * M_PI), 0.0, 0.3 * kDeg);
  EXPECT_GE(std::stoi(value("lane_accepted")), 15) << status_;
  EXPECT_EQ(value("lane_rejected"), "0");
  // The base through the fused course -> map minus the base through the fit, along and across
  // the fused heading: the lines moved the rover 8 cm across (right of the fit), not along.
  {
    const Pose map_base = compose(map_odom, compose(inverse(map_odom), q));
    const Pose bf = compose(tf_, map_base), bm = compose(fit, map_base);
    const double dx = bf.x - bm.x, dy = bf.y - bm.y;
    const double along = std::cos(bf.yaw) * dx + std::sin(bf.yaw) * dy;
    const double across = -std::sin(bf.yaw) * dx + std::cos(bf.yaw) * dy;
    EXPECT_NEAR(across, -0.08, 0.01);
    EXPECT_NEAR(along, 0.0, 0.01);
    EXPECT_NEAR(std::stod(value("fused_minus_fit_across_m")), across, 0.002) << status_;
    EXPECT_NEAR(std::stod(value("fused_minus_fit_along_m")), along, 0.002) << status_;
    EXPECT_EQ(value("fused_minus_fit_x_m"), "<none>");   // the old course-frame fields are gone
  }
  // x, y, yaw_deg in the status are what is sent.
  EXPECT_NEAR(std::stod(value("y")), tf_.y, 0.0015);

  // 0.5 m across with 5 mm sigma: rejected, course -> map unchanged.
  const Pose before = tf_;
  send_lane_pose(Pose{rover.x, rover.y + 0.5, rover.yaw}, 0.5, 0.005, 0.2 * kDeg);
  spin_for(1.5);
  EXPECT_EQ(value("lane_rejected"), "1") << status_;
  EXPECT_NEAR(tf_.y, before.y, 1e-6);
  EXPECT_GT(std::stod(value("lane_m2")), 1000.0);   // about (0.5 / 0.005)^2
}

TEST_F(LocalizerLane, FusedMinusFitIsTakenAtTheBase)
{
  start(true);
  // The markers put the rover where it is, heading 2 deg off. Turned about the rover, the
  // course -> map of the fit is several cm away from the true one (the lever arm to the map
  // origin), yet the rover's own position agrees: along and across must say so.
  const Pose truth{0.5, -0.2, 10.0 * kDeg};
  const Pose rover{2.0, 0.3, 0.0};
  const Pose q = compose(inverse(truth), rover);   // base in map
  const Pose fit = compose(Pose{rover.x, rover.y, rover.yaw + 2.0 * kDeg}, inverse(q));
  const Pose map_odom{0.3, -0.1, 4.0 * kDeg};
  tf2_ros::StaticTransformBroadcaster stb(helper_);
  send_tf_tree(stb, map_odom, compose(inverse(map_odom), q));
  spin_for(1.0);
  send_labels(fit);
  spin_for(5.0, [this]() {return status_.rfind("state=initialised", 0) == 0 && tf_count_ > 3;});
  ASSERT_EQ(status_.rfind("state=initialised", 0), 0u) << status_;
  for (int i = 0; i < 20; ++i) {
    send_lane_pose(rover, 0.005, 0.005, 0.2 * kDeg);
    spin_for(0.1);
  }
  spin_for(1.0);
  const Pose est = compose(tf_, q);
  ASSERT_NEAR(est.x, rover.x, 0.003) << status_;
  ASSERT_NEAR(est.y, rover.y, 0.003) << status_;
  ASSERT_NEAR(std::remainder(est.yaw - rover.yaw, 2 * M_PI), 0.0, 0.2 * kDeg) << status_;
  EXPECT_GT(std::hypot(tf_.x - fit.x, tf_.y - fit.y), 0.03);   // the course -> map transforms differ
  EXPECT_NEAR(std::stod(value("fused_minus_fit_along_m")), 0.0, 0.004) << status_;
  EXPECT_NEAR(std::stod(value("fused_minus_fit_across_m")), 0.0, 0.004) << status_;
  EXPECT_NEAR(std::stod(value("fused_minus_fit_yaw_deg")), -2.0, 0.2) << status_;
}

TEST_F(LocalizerLane, MapOdomCorrectionDoesNotMoveTheRoverOnTheLines)
{
  start(true);
  const Pose truth{0.5, -0.2, 10.0 * kDeg};
  const Pose rover{2.0, 0.3, 0.0};
  const Pose q = compose(inverse(truth), rover);   // base in map
  const Pose map_odom{0.3, -0.1, 4.0 * kDeg};
  const Pose odom_base = compose(inverse(map_odom), q);
  tf2_ros::StaticTransformBroadcaster stb(helper_);
  send_tf_tree(stb, map_odom, odom_base);
  spin_for(1.0);
  send_labels(truth);
  spin_for(5.0, [this]() {return status_.rfind("state=initialised", 0) == 0 && tf_count_ > 3;});
  ASSERT_EQ(status_.rfind("state=initialised", 0), 0u) << status_;
  for (int i = 0; i < 10; ++i) {
    send_lane_pose(rover, 0.5, 0.005, 0.2 * kDeg);
    spin_for(0.1);
  }
  spin_for(0.5);
  EXPECT_NEAR(compose(tf_, q).y, rover.y, 0.002) << status_;
  // RTAB-Map corrects map -> odom by 10 cm and 1 deg; the rover has not
  // moved (odom -> base the same) and the lines still see it where it is.
  const Pose jumped{map_odom.x + 0.06, map_odom.y + 0.08, map_odom.yaw + 1.0 * kDeg};
  send_tf_tree(stb, jumped, odom_base);
  spin_for(0.5);
  for (int i = 0; i < 5; ++i) {
    send_lane_pose(rover, 0.5, 0.005, 0.2 * kDeg);
    spin_for(0.1);
  }
  spin_for(0.5);
  // course -> base = (course -> map)(map -> odom)(odom -> base), with the new map -> odom.
  const Pose est = compose(compose(tf_, jumped), odom_base);
  EXPECT_NEAR(est.x, rover.x, 0.002) << status_;
  EXPECT_NEAR(est.y, rover.y, 0.002) << status_;
  EXPECT_NEAR(std::remainder(est.yaw - rover.yaw, 2 * M_PI), 0.0, 0.05 * kDeg);
  EXPECT_EQ(value("lane_rejected"), "0") << status_;
}

TEST_F(LocalizerLane, TestSettingIgnoresFitsAfterTheFirst)
{
  // No lane frame comes here and the later fits are ignored, so the lane
  // silence rule (tested in test_course_localizer_start) is off.
  start(true, {"-p", "test_ignore_marker_fits_after_first:=true", "-p", "lane_silent_s:=0.0"});
  const Pose truth{0.5, -0.2, 10.0 * kDeg};
  const Pose rover{2.0, 0.3, 0.0};
  const Pose q = compose(inverse(truth), rover);
  const Pose map_odom{0.3, -0.1, 4.0 * kDeg};
  tf2_ros::StaticTransformBroadcaster stb(helper_);
  send_tf_tree(stb, map_odom, compose(inverse(map_odom), q));
  spin_for(1.0);
  send_labels(truth);
  spin_for(5.0, [this]() {return status_.rfind("state=initialised", 0) == 0 && tf_count_ > 3;});
  ASSERT_EQ(status_.rfind("state=initialised", 0), 0u) << status_;
  spin_for(0.5);
  EXPECT_EQ(value("test_markers_after_first"), "ignored");
  const Pose first = tf_;
  // A later fit 10 cm off: ignored.
  send_labels(Pose{truth.x, truth.y + 0.1, truth.yaw});
  spin_for(1.0);
  EXPECT_NEAR(tf_.y, first.y, 1e-9) << status_;
  EXPECT_NE(status_.find("ignored: test_ignore_marker_fits_after_first"), std::string::npos) << status_;
  // No landmarks (invalid fit): still initialised, course -> map unchanged.
  labels_pub_->publish(visualization_msgs::msg::MarkerArray{});
  spin_for(1.0);
  EXPECT_EQ(status_.rfind("state=initialised", 0), 0u) << status_;
  EXPECT_NEAR(tf_.y, first.y, 1e-9);
}
