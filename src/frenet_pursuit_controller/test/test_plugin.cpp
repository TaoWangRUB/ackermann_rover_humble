// The plugin through pluginlib, as the controller server loads it: a
// lifecycle node, a configured (not activated) costmap without layers whose
// cells are set by hand, and a TF buffer filled by hand (course -> odom).
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/parameter_map.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

#if __has_include("nav2_core/controller_exceptions.hpp")
#include "nav2_core/controller_exceptions.hpp"
using PathError = nav2_core::InvalidPath;
using ControlError = nav2_core::NoValidControl;
#else
#include "nav2_core/exceptions.hpp"
using PathError = nav2_core::PlannerException;
using ControlError = nav2_core::PlannerException;
#endif

namespace
{

// course -> odom: the course frame is turned by 20 degrees and moved.
constexpr double kYaw = 20.0 * M_PI / 180.0;
constexpr double kTx = 1.5;
constexpr double kTy = -1.0;

void courseToOdom(double cx, double cy, double & ox, double & oy)
{
  ox = kTx + std::cos(kYaw) * cx - std::sin(kYaw) * cy;
  oy = kTy + std::sin(kYaw) * cx + std::cos(kYaw) * cy;
}

geometry_msgs::msg::PoseStamped odomPose(double cx, double cy, double cyaw)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "odom";
  courseToOdom(cx, cy, p.pose.position.x, p.pose.position.y);
  const double yaw = cyaw + kYaw;
  p.pose.orientation.z = std::sin(0.5 * yaw);
  p.pose.orientation.w = std::cos(0.5 * yaw);
  return p;
}

nav_msgs::msg::Path straightPath(double length, bool reverse_at_end = false)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "course";
  for (double x = 0.0; x <= length + 1e-9; x += 0.05) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "course";
    ps.pose.position.x = x;
    ps.pose.orientation.w = 1.0;   // the route server leaves orientations unset
    path.poses.push_back(ps);
  }
  if (reverse_at_end) {
    for (double x = length - 0.05; x >= 0.5; x -= 0.05) {
      auto ps = path.poses.front();
      ps.pose.position.x = x;
      path.poses.push_back(ps);
    }
  }
  return path;
}

class PluginTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("frenet_plugin_test");
    node_->declare_parameter("controller_frequency", 10.0);
    if (override_latency_) {
      node_->declare_parameter("FollowLane.latency_s", 0.2);
    }
    costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("frenet_test_costmap");
    costmap_->set_parameter(rclcpp::Parameter("global_frame", "odom"));
    costmap_->set_parameter(rclcpp::Parameter("robot_base_frame", "base_link"));
    costmap_->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
    costmap_->set_parameter(rclcpp::Parameter("width", 12));
    costmap_->set_parameter(rclcpp::Parameter("height", 12));
    costmap_->set_parameter(rclcpp::Parameter("resolution", 0.05));
    costmap_->set_parameter(rclcpp::Parameter("origin_x", -4.0));
    costmap_->set_parameter(rclcpp::Parameter("origin_y", -6.0));
    costmap_->set_parameter(rclcpp::Parameter("robot_radius", 0.22));
    costmap_->on_configure(rclcpp_lifecycle::State());

    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "odom";
    t.child_frame_id = "course";
    t.transform.translation.x = kTx;
    t.transform.translation.y = kTy;
    t.transform.rotation.z = std::sin(0.5 * kYaw);
    t.transform.rotation.w = std::cos(0.5 * kYaw);
    tf_->setTransform(t, "test", true);

    loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core", "nav2_core::Controller");
    ctrl_ = loader_->createSharedInstance("frenet_pursuit_controller::FrenetPursuitController");
    ctrl_->configure(node_, "FollowLane", tf_, costmap_);
    ctrl_->activate();
  }

  void TearDown() override
  {
    if (ctrl_) {
      ctrl_->deactivate();
      ctrl_->cleanup();
      ctrl_.reset();
    }
    costmap_->on_cleanup(rclcpp_lifecycle::State());
    costmap_.reset();
    loader_.reset();
    node_.reset();
  }

  bool override_latency_{true};
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  std::shared_ptr<nav2_core::Controller> ctrl_;
};

// The plugin with no parameter given at all.
class PluginDefaultsTest : public PluginTest
{
protected:
  PluginDefaultsTest() {override_latency_ = false;}
};

}  // namespace

TEST_F(PluginDefaultsTest, DocumentedFileMatchesTheDefaults)
{
  // config/follow_lane.yaml documents every parameter with its default: same set, same values,
  // same types.
  const auto map = rclcpp::parameter_map_from_yaml_file(FPC_CONFIG_FILE);
  ASSERT_EQ(map.count("/controller_server"), 1u);
  std::vector<std::string> in_file;
  for (const auto & p : map.at("/controller_server")) {
    if (p.get_name() == "FollowLane.plugin") {
      continue;  // declared by the controller server, not by the plugin
    }
    in_file.push_back(p.get_name());
    ASSERT_TRUE(node_->has_parameter(p.get_name())) << p.get_name();
    EXPECT_EQ(node_->get_parameter(p.get_name()).get_parameter_value(), p.get_parameter_value())
      << p.get_name() << ": file " << p.value_to_string() << ", default "
      << node_->get_parameter(p.get_name()).value_to_string();
  }
  const auto declared = node_->list_parameters({"FollowLane"}, 0).names;
  for (const auto & name : declared) {
    EXPECT_NE(std::find(in_file.begin(), in_file.end(), name), in_file.end())
      << name << " is not documented in the file";
  }
  EXPECT_EQ(in_file.size(), declared.size());
}

TEST_F(PluginTest, DeclaresParametersWithDefaults)
{
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowLane.latency_s").as_double(), 0.2);  // given
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowLane.min_speed_mps").as_double(), 0.30);
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowLane.horizon_min_s").as_double(), 2.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowLane.horizon_max_s").as_double(), 8.0);
  EXPECT_EQ(node_->get_parameter("FollowLane.replan_every_n_cycles").as_int(), 5);
  EXPECT_EQ(node_->get_parameter("FollowLane.trajectory_topic").as_string(), "optimal_trajectory");
}

TEST_F(PluginTest, DrivesForwardAndSteersBackToThePath)
{
  ctrl_->setPlan(straightPath(4.0));
  // 3 cm left of the path in the course frame, standing.
  const auto cmd = ctrl_->computeVelocityCommands(odomPose(0.2, 0.03, 0.0),
      geometry_msgs::msg::Twist(), nullptr);
  EXPECT_EQ(cmd.header.frame_id, "base_link");
  EXPECT_GE(cmd.twist.linear.x, 0.30 - 1e-9);
  EXPECT_LE(cmd.twist.linear.x, 0.50 + 1e-9);
  EXPECT_LT(cmd.twist.angular.z, 0.0);  // turns right, toward the path
}

TEST_F(PluginTest, RefusesReversingPathAndBackwardHeading)
{
  EXPECT_THROW(ctrl_->setPlan(straightPath(3.0, true)), PathError);
  ctrl_->setPlan(straightPath(3.0));
  EXPECT_THROW(ctrl_->computeVelocityCommands(odomPose(0.5, 0.0, M_PI),
    geometry_msgs::msg::Twist(), nullptr), ControlError);
}

TEST_F(PluginTest, StopsForAnObstacleInTheCostmap)
{
  ctrl_->setPlan(straightPath(6.0));
  // Lethal cells across the path at course x = 2.0 .. 2.1.
  auto * cm = costmap_->getCostmap();
  for (double cx = 2.0; cx <= 2.1; cx += 0.02) {
    for (double cy = -0.3; cy <= 0.3; cy += 0.02) {
      double ox = 0.0;
      double oy = 0.0;
      courseToOdom(cx, cy, ox, oy);
      unsigned int mx = 0;
      unsigned int my = 0;
      ASSERT_TRUE(cm->worldToMap(ox, oy, mx, my));
      cm->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  geometry_msgs::msg::Twist v;
  v.linear.x = 0.3;
  // Far from it the rover drives; close to it (inside the stop margin) it stops.
  auto cmd = ctrl_->computeVelocityCommands(odomPose(0.5, 0.0, 0.0), v, nullptr);
  EXPECT_GE(cmd.twist.linear.x, 0.30 - 1e-9);
  double x = 0.5;
  double v_cmd = cmd.twist.linear.x;
  for (int i = 0; i < 100 && v_cmd > 0.0; ++i) {
    x += 0.03;
    cmd = ctrl_->computeVelocityCommands(odomPose(x, 0.0, 0.0), v, nullptr);
    v_cmd = cmd.twist.linear.x;
  }
  EXPECT_DOUBLE_EQ(v_cmd, 0.0);
  // Stopped with the 0.22 m footprint clear of x = 2.0 (latency 0.2 s at 0.3 m/s ahead).
  EXPECT_LT(x + 0.2 * 0.3, 2.0 - 0.22);
  EXPECT_GT(x, 2.0 - 0.22 - 0.4);
  std::printf("[plugin] obstacle at course x 2.00: stop commanded at x %.2f\n", x);
}

TEST_F(PluginTest, TimePerCycle)
{
  ctrl_->setPlan(straightPath(30.0));
  geometry_msgs::msg::Twist v;
  v.linear.x = 0.5;
  std::vector<double> us;
  double x = 0.2;
  for (int i = 0; i < 500; ++i) {
    const auto pose = odomPose(x, 0.01 * std::sin(0.1 * i), 0.0);
    const auto t0 = std::chrono::steady_clock::now();
    (void)ctrl_->computeVelocityCommands(pose, v, nullptr);
    us.push_back(std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - t0).count());
    x += 0.05;
  }
  std::vector<double> plan, track;
  for (std::size_t i = 0; i < us.size(); ++i) {
    (i % 5 == 0 ? plan : track).push_back(us[i]);
  }
  auto stats = [](std::vector<double> a) {
      std::sort(a.begin(), a.end());
      double sum = 0.0;
      for (double x : a) {
        sum += x;
      }
      std::printf("n %zu, mean %.1f us, median %.1f us, p95 %.1f us, max %.1f us\n", a.size(),
        sum / a.size(), a[a.size() / 2], a[static_cast<std::size_t>(0.95 * a.size())], a.back());
    };
  std::printf("[plugin time] planning cycles (every 5th, with costmap checks + publish): ");
  stats(plan);
  std::printf("[plugin time] tracking cycles (held trajectory, costmap check + publish): ");
  stats(track);
}
