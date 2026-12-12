// The plugin through pluginlib, as the controller server loads it: a
// lifecycle node, a configured (not activated) costmap without layers whose
// cells are set by hand, and a TF buffer filled by hand (course -> odom).
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <ctime>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/progress_checker.hpp"
#include "frenet_pursuit_controller/frenet_pursuit_controller.hpp"
#include "frenet_pursuit_controller/lane_wait_progress_checker.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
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
using TimedOutError = nav2_core::ControllerTimedOut;
#else
#include "nav2_core/exceptions.hpp"
using PathError = nav2_core::PlannerException;
using ControlError = nav2_core::PlannerException;
using TimedOutError = nav2_core::PlannerException;
#endif

#include "camera_model.hpp"
#include "obstacles.hpp"
#include "rcutils/logging.h"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace
{

// course -> odom: the course frame is turned by 20 degrees and moved.
constexpr double kYaw = 20.0 * M_PI / 180.0;

/// The local costmap's footprint and footprint_padding as the stack sets them
/// (ackermann_nav2_bringup/config/nav2_params.yaml).
struct StackFootprint
{
  std::string footprint;
  double padding{0.0};
};

StackFootprint stackFootprint(const std::string & costmap = "/local_costmap/local_costmap")
{
  StackFootprint out;
  const auto map = rclcpp::parameter_map_from_yaml_file(NAV2_PARAMS_FILE);
  const auto it = map.find(costmap);
  if (it == map.end()) {
    return out;
  }
  for (const auto & p : it->second) {
    if (p.get_name() == "footprint") {
      out.footprint = p.as_string();
    } else if (p.get_name() == "footprint_padding") {
      out.padding = p.as_double();
    }
  }
  return out;
}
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
    for (const auto & p : given_) {
      node_->declare_parameter(p.get_name(), p.get_parameter_value());
    }
    costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("frenet_test_costmap");
    costmap_->set_parameter(rclcpp::Parameter("global_frame", "odom"));
    costmap_->set_parameter(rclcpp::Parameter("robot_base_frame", "base_link"));
    costmap_->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
    // 16 m: Nav2's footprint check counts a vertex outside the costmap as lethal, and with the
    // footprint's band (0.387 m ahead of base_link) the checked length of the 8 m path's last
    // poses reached beyond a 12 m costmap (course x 6.8 m, a pass given up there).
    costmap_->set_parameter(rclcpp::Parameter("width", 16));
    costmap_->set_parameter(rclcpp::Parameter("height", 16));
    costmap_->set_parameter(rclcpp::Parameter("resolution", 0.05));
    costmap_->set_parameter(rclcpp::Parameter("origin_x", -4.0));
    costmap_->set_parameter(rclcpp::Parameter("origin_y", -6.0));
    const StackFootprint fp = stackFootprint();
    costmap_->set_parameter(rclcpp::Parameter("footprint", fp.footprint));
    costmap_->set_parameter(rclcpp::Parameter("footprint_padding", fp.padding));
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
  // Parameters given before the plugin is configured.
  std::vector<rclcpp::Parameter> given_;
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

// Lane borrowing as the launch file sets it for a course: the lane geometry and the zones' frame
// (no zones here). zones_frame: "course" is the path's frame. scan_topic: the view rule's scan
// (D17); empty (the tests of the rules before it): no view rule.
std::vector<rclcpp::Parameter> borrowParams(
  const std::string & zones_frame, const std::string & scan_topic = "")
{
  return {
    rclcpp::Parameter("FollowLane.lane_borrow", true),
    rclcpp::Parameter("FollowLane.lane_width_m", 0.40),
    rclcpp::Parameter("FollowLane.line_width_m", 0.02),
    rclcpp::Parameter("FollowLane.oncoming_lane_side", std::string("left")),
    rclcpp::Parameter("FollowLane.no_borrow_zones", std::string("[]")),
    rclcpp::Parameter("FollowLane.no_borrow_zones_frame", zones_frame),
    rclcpp::Parameter("FollowLane.borrow_view_scan_topic", scan_topic),
  };
}

// The node clock is the wall clock here: the confirmation time is shortened to none (a borrow
// may start on the second plan that finds the lane blocked at the same station), except where a
// test waits for it.
class PluginBorrowTest : public PluginTest
{
protected:
  PluginBorrowTest()
  {
    given_ = borrowParams("course");
    given_.push_back(rclcpp::Parameter("FollowLane.borrow_confirm_s", 0.0));
  }
};

class PluginBorrowConfirmTest : public PluginTest
{
protected:
  PluginBorrowConfirmTest() {given_ = borrowParams("course");}
};

class PluginBorrowOtherFrameTest : public PluginTest
{
protected:
  PluginBorrowOtherFrameTest()
  {
    given_ = borrowParams("map");
    given_.push_back(rclcpp::Parameter("FollowLane.borrow_confirm_s", 0.0));
  }
};

// The view rule on its own scan topic (confirmation shortened to none as above).
constexpr char kViewScanTopic[] = "/frenet_view_test_scan";

class PluginBorrowViewTest : public PluginTest
{
protected:
  PluginBorrowViewTest()
  {
    given_ = borrowParams("course", kViewScanTopic);
    given_.push_back(rclcpp::Parameter("FollowLane.borrow_confirm_s", 0.0));
  }
};

// Every cycle re-plans (worst case for the time per cycle).
class PluginBorrowTimeTest : public PluginTest
{
protected:
  PluginBorrowTimeTest()
  {
    given_ = borrowParams("course");
    given_.push_back(rclcpp::Parameter("FollowLane.borrow_confirm_s", 0.0));
    given_.push_back(rclcpp::Parameter("FollowLane.replan_every_n_cycles", 1));
  }
};

/// Sets the cells under a course-frame rectangle (x0..x1, y0..y1) to value; returns them.
std::vector<std::pair<unsigned int, unsigned int>> markCourseRect(
  nav2_costmap_2d::Costmap2D * cm, double x0, double x1, double y0, double y1,
  unsigned char value)
{
  std::vector<std::pair<unsigned int, unsigned int>> cells;
  for (double cx = x0; cx <= x1 + 1e-9; cx += 0.01) {
    for (double cy = y0; cy <= y1 + 1e-9; cy += 0.01) {
      double ox = 0.0;
      double oy = 0.0;
      courseToOdom(cx, cy, ox, oy);
      unsigned int mx = 0;
      unsigned int my = 0;
      if (cm->worldToMap(ox, oy, mx, my)) {
        cm->setCost(mx, my, value);
        cells.push_back({mx, my});
      }
    }
  }
  return cells;
}

/// The costmap's footprint grown as the plugin grows it for the band: a polygon padded by c
/// (padFootprint), a circle's radius by c.
std::vector<geometry_msgs::msg::Point> grownFootprint(
  nav2_costmap_2d::Costmap2DROS & costmap, double c)
{
  auto fp = costmap.getRobotFootprint();
  if (!costmap.getUseRadius()) {
    nav2_costmap_2d::padFootprint(fp, c);
    return fp;
  }
  for (auto & q : fp) {
    const double r = std::hypot(q.x, q.y);
    if (r > 1e-9) {
      q.x *= (r + c) / r;
      q.y *= (r + c) / r;
    }
  }
  return fp;
}

double threadCpuUs()
{
  timespec ts{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return 1e6 * static_cast<double>(ts.tv_sec) + 1e-3 * static_cast<double>(ts.tv_nsec);
}

struct Drive
{
  double max_y{-1e9};
  double x_at_max_y{0.0};
  double back_at_x{-1.0};   // first x after the box where |y| <= 0.02 m again
  double end_x{0.0};
  double end_v{0.0};
  double min_body_clearance{1e9};
  double max_corner{-1e9};  // left-most body corner (course y, the lane centre at y 0)
  int lethal_footprints{0};
  int band_footprints{0};   // true poses where the band (footprint + pass_clearance_m) touches
  int stops{0};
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

// One collision shape for the whole stack (2026-12-11): in both parameter files (MPPI and RPP)
// both costmaps have the footprint and no robot_radius, the footprint is the body outline that
// FollowLane's corridor uses (follow_lane.yaml outline_*), and the padding is the one the
// closed-loop tests model (obstacles.hpp). FollowLane, the collision monitor's FootprintApproach
// and the behaviours all take the local costmap's (published) footprint.
TEST(StackFootprint, EveryCostmapHasTheOutlineGrownByThePadding)
{
  const std::string params = NAV2_PARAMS_FILE;
  const std::string dir = params.substr(0, params.rfind('/') + 1);
  const auto outline_map = rclcpp::parameter_map_from_yaml_file(FPC_CONFIG_FILE);
  double front = 0.0, rear = 0.0, half = 0.0;
  for (const auto & p : outline_map.at("/controller_server")) {
    if (p.get_name() == "FollowLane.outline_front_m") {
      front = p.as_double();
    } else if (p.get_name() == "FollowLane.outline_rear_m") {
      rear = p.as_double();
    } else if (p.get_name() == "FollowLane.outline_half_width_m") {
      half = p.as_double();
    }
  }
  EXPECT_DOUBLE_EQ(front, obstacles::kFront);
  EXPECT_DOUBLE_EQ(rear, obstacles::kRear);
  EXPECT_DOUBLE_EQ(half, obstacles::kHalfWidth);
  for (const std::string file : {"nav2_params.yaml", "nav2_params_rpp.yaml"}) {
    const auto map = rclcpp::parameter_map_from_yaml_file(dir + file);
    for (const std::string costmap : {"/local_costmap/local_costmap",
        "/global_costmap/global_costmap"})
    {
      SCOPED_TRACE(file + " " + costmap);
      ASSERT_EQ(map.count(costmap), 1u);
      std::string fp;
      double padding = -1.0;
      bool radius = false;
      for (const auto & p : map.at(costmap)) {
        if (p.get_name() == "footprint") {
          fp = p.as_string();
        } else if (p.get_name() == "footprint_padding") {
          padding = p.as_double();
        } else if (p.get_name() == "robot_radius") {
          radius = true;
        }
      }
      EXPECT_FALSE(radius);
      std::vector<geometry_msgs::msg::Point> pts;
      ASSERT_TRUE(nav2_costmap_2d::makeFootprintFromString(fp, pts)) << fp;
      ASSERT_EQ(pts.size(), 4u);
      double xmax = -1e9, xmin = 1e9, ymax = -1e9, ymin = 1e9;
      for (const auto & q : pts) {
        xmax = std::max(xmax, q.x);
        xmin = std::min(xmin, q.x);
        ymax = std::max(ymax, q.y);
        ymin = std::min(ymin, q.y);
      }
      EXPECT_NEAR(xmax, front, 1e-6);   // stored as floats
      EXPECT_NEAR(-xmin, rear, 1e-6);
      EXPECT_NEAR(ymax, half, 1e-6);
      EXPECT_NEAR(-ymin, half, 1e-6);
      EXPECT_DOUBLE_EQ(padding, obstacles::footprintPadding());
    }
  }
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

TEST_F(PluginTest, TuningParametersChangeAtRunTime)
{
  // plan1 (2026-12-12): the tracking and speed-profile values can be set while the controller
  // runs (ros2 param set, for tuning); others are left to the node; a wrong type is refused.
  const auto * fpc =
    dynamic_cast<const frenet_pursuit_controller::FrenetPursuitController *>(ctrl_.get());
  ASSERT_NE(fpc, nullptr);
  EXPECT_DOUBLE_EQ(fpc->params().pursuit.stop_run_on_s, 0.0);
  const auto r = node_->set_parameters_atomically({
    rclcpp::Parameter("FollowLane.latency_s", 0.17),
    rclcpp::Parameter("FollowLane.speed_latency_s", 0.33),
    rclcpp::Parameter("FollowLane.lookahead_max_m", 0.8),
    rclcpp::Parameter("FollowLane.max_obstacle_decel_mps2", 3.0),
    rclcpp::Parameter("FollowLane.stop_run_on_s", 0.4),
    rclcpp::Parameter("FollowLane.max_decel_mps2", 1.5),
    rclcpp::Parameter("FollowLane.stop_approach_m", 0.3)});
  ASSERT_TRUE(r.successful) << r.reason;
  const auto & p = fpc->params();
  EXPECT_DOUBLE_EQ(p.pursuit.latency_s, 0.17);
  EXPECT_DOUBLE_EQ(p.pursuit.speed_latency_s, 0.33);
  EXPECT_DOUBLE_EQ(p.pursuit.lookahead_max_m, 0.8);
  EXPECT_DOUBLE_EQ(p.planner.speed.obstacle_decel_max, 3.0);
  EXPECT_DOUBLE_EQ(p.pursuit.stop_run_on_s, 0.4);
  EXPECT_DOUBLE_EQ(p.planner.speed.decel_max, 1.5);
  EXPECT_DOUBLE_EQ(p.planner.speed.stop_approach_m, 0.3);
  // Not a tuning parameter: the node takes it, the controller's copy stays.
  const int n = p.replan_every_n_cycles;
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("FollowLane.replan_every_n_cycles", 3)).successful);
  EXPECT_EQ(fpc->params().replan_every_n_cycles, n);
  // A tuning parameter of the wrong type is refused.
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("FollowLane.latency_s", "x")).successful);
  EXPECT_DOUBLE_EQ(fpc->params().pursuit.latency_s, 0.17);
  // It still drives.
  ctrl_->setPlan(straightPath(4.0));
  const auto cmd = ctrl_->computeVelocityCommands(odomPose(0.2, 0.03, 0.0),
      geometry_msgs::msg::Twist(), nullptr);
  EXPECT_GE(cmd.twist.linear.x, 0.30 - 1e-9);
}

TEST_F(PluginTest, SteeringLawChangesAtRunTime)
{
  // fffb_sim (2026-12-12): the steering law can be switched while the controller runs, so the
  // simulator's comparison alternates the two laws in one session; a wrong value or type is
  // refused with the reason and leaves the law as it was.
  using frenet_pursuit_controller::SteeringLaw;
  const auto * fpc =
    dynamic_cast<const frenet_pursuit_controller::FrenetPursuitController *>(ctrl_.get());
  ASSERT_NE(fpc, nullptr);
  EXPECT_EQ(fpc->params().steering_law, SteeringLaw::kPurePursuit);
  ctrl_->setPlan(straightPath(4.0));
  // 3 cm left of the path at 0.3 m/s: pure pursuit turns right, toward the path. (Standing, the
  // feed-forward plus feedback law gives 0: the held trajectory starts at the vehicle's pose with
  // the curvature 0, and with no speed its feed-forward window is that point.)
  const auto pose = odomPose(0.2, 0.03, 0.0);
  geometry_msgs::msg::Twist v;
  v.linear.x = 0.3;
  const auto pp = ctrl_->computeVelocityCommands(pose, v, nullptr);
  EXPECT_LT(pp.twist.angular.z, 0.0);
  auto r = node_->set_parameter(rclcpp::Parameter("FollowLane.steering_law",
      std::string("feedforward_feedback")));
  ASSERT_TRUE(r.successful) << r.reason;
  EXPECT_EQ(fpc->params().steering_law, SteeringLaw::kFeedforwardFeedback);
  const auto ff = ctrl_->computeVelocityCommands(pose, v, nullptr);
  EXPECT_GE(ff.twist.linear.x, 0.30 - 1e-9);
  EXPECT_LE(ff.twist.angular.z, 0.0);                        // never away from the path
  EXPECT_DOUBLE_EQ(ff.twist.linear.x, pp.twist.linear.x);   // the speed is the same for both
  EXPECT_NE(ff.twist.angular.z, pp.twist.angular.z);         // the law in use changed
  // A wrong value and a wrong type are refused, with the reason; the law stays.
  r = node_->set_parameter(rclcpp::Parameter("FollowLane.steering_law", std::string("stanley")));
  EXPECT_FALSE(r.successful);
  EXPECT_NE(r.reason.find("stanley"), std::string::npos) << r.reason;
  EXPECT_EQ(fpc->params().steering_law, SteeringLaw::kFeedforwardFeedback);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("FollowLane.steering_law", 1.0)).successful);
  EXPECT_EQ(fpc->params().steering_law, SteeringLaw::kFeedforwardFeedback);
  // Back to pure pursuit: the same command as before the switch.
  r = node_->set_parameter(rclcpp::Parameter("FollowLane.steering_law",
      std::string("pure_pursuit")));
  ASSERT_TRUE(r.successful) << r.reason;
  EXPECT_EQ(fpc->params().steering_law, SteeringLaw::kPurePursuit);
  const auto pp2 = ctrl_->computeVelocityCommands(pose, v, nullptr);
  EXPECT_LT(pp2.twist.angular.z, 0.0);
  EXPECT_NEAR(pp2.twist.angular.z, pp.twist.angular.z, 1e-9);
}

TEST_F(PluginTest, RunTimeSetKeepsTheMeasuredControlPeriod)
{
  // fffb_sim (2026-12-12): a run-time set must not put the nominal period (1 /
  // controller_frequency) back into the tracking: the measured one stays (the feed-forward's lead
  // and the speed hold are in periods).
  const auto * fpc =
    dynamic_cast<const frenet_pursuit_controller::FrenetPursuitController *>(ctrl_.get());
  ASSERT_NE(fpc, nullptr);
  ctrl_->setPlan(straightPath(4.0));
  const auto pose = odomPose(0.2, 0.0, 0.0);
  for (int i = 0; i < 4; ++i) {
    (void)ctrl_->computeVelocityCommands(pose, geometry_msgs::msg::Twist(), nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  const double nominal = fpc->params().control_period_s;
  const double measured = fpc->controlPeriod();
  ASSERT_LT(measured, 0.5 * nominal) << "nominal " << nominal;   // about 0.02 s against 0.1 s
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("FollowLane.steering_law",
      std::string("feedforward_feedback"))).successful);
  EXPECT_DOUBLE_EQ(fpc->controlPeriod(), measured);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("FollowLane.latency_s", 0.1)).successful);
  EXPECT_DOUBLE_EQ(fpc->controlPeriod(), measured);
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
  // Stopped with the footprint's front (0.237 m + the padding) clear of x = 2.0 (latency 0.2 s
  // at 0.3 m/s ahead).
  double front = 0.0;
  for (const auto & q : costmap_->getRobotFootprint()) {
    front = std::max(front, q.x);
  }
  EXPECT_NEAR(front, obstacles::footprint().front, 1e-6);   // the padding is a float
  EXPECT_LT(x + 0.2 * 0.3, 2.0 - front);
  EXPECT_GT(x, 2.0 - front - 0.4);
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

namespace
{

/// Drives the plugin's commands as a unicycle (no lag) along the 8 m straight path past a
/// 0.20 m box on the lane centre at course x 3.0 .. 3.2, from course x 0.2, 0.1 s per cycle.
/// before_cycle: called with the course pose before every cycle.
Drive driveByTheBox(
  nav2_core::Controller & ctrl, nav2_costmap_2d::Costmap2DROS & costmap, double clearance,
  const std::function<void(double, double, double)> & before_cycle = {})
{
  auto * cm = costmap.getCostmap();
  markCourseRect(cm, 3.0, 3.2, -0.1, 0.1, nav2_costmap_2d::LETHAL_OBSTACLE);
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(cm);
  const auto footprint = costmap.getRobotFootprint();
  const auto band = grownFootprint(costmap, clearance);
  const obstacles::Rect box = obstacles::box(3.1, 0.0, 0.0, 0.2, 0.2);
  Drive out;
  double x = 0.2;
  double y = 0.0;
  double yaw = 0.0;
  geometry_msgs::msg::Twist v;
  for (int i = 0; i < 400 && x < 6.5; ++i) {
    if (before_cycle) {
      before_cycle(x, y, yaw);
    }
    const auto cmd = ctrl.computeVelocityCommands(odomPose(x, y, yaw), v, nullptr);
    v = cmd.twist;
    if (v.linear.x <= 0.0) {
      ++out.stops;
      if (out.stops > 30) {
        break;   // stands
      }
    }
    for (int k = 0; k < 10; ++k) {
      x += 0.01 * v.linear.x * std::cos(yaw);
      y += 0.01 * v.linear.x * std::sin(yaw);
      yaw += 0.01 * v.angular.z;
      double ox = 0.0;
      double oy = 0.0;
      courseToOdom(x, y, ox, oy);
      if (checker.footprintCostAtPose(ox, oy, yaw + kYaw, footprint) >=
        static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE))
      {
        ++out.lethal_footprints;
      }
      if (checker.footprintCostAtPose(ox, oy, yaw + kYaw, band) >=
        static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE))
      {
        ++out.band_footprints;
      }
      out.min_body_clearance = std::min(out.min_body_clearance,
        obstacles::distance(obstacles::body({x, y, yaw}), box));
      for (const auto & c : obstacles::body({x, y, yaw}).corners()) {
        out.max_corner = std::max(out.max_corner, c.y);
      }
      if (y > out.max_y) {
        out.max_y = y;
        out.x_at_max_y = x;
      }
      if (out.back_at_x < 0.0 && x > 3.2 && out.max_y > 0.1 && std::fabs(y) <= 0.02) {
        out.back_at_x = x;
      }
    }
  }
  out.end_x = x;
  out.end_v = v.linear.x;
  return out;
}

}  // namespace

TEST_F(PluginTest, LaneBorrowIsOffByDefault)
{
  EXPECT_FALSE(node_->get_parameter("FollowLane.lane_borrow").as_bool());
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowLane.lane_width_m").as_double(), 0.0);
  EXPECT_EQ(node_->get_parameter("FollowLane.no_borrow_zones").as_string(), "");
}

// The box blocks the lane: the rover moves into the oncoming lane only as far as the costmap
// footprint needs, passes and returns (real costmap, TF, pluginlib).
TEST_F(PluginBorrowTest, PassesABoxThroughTheOncomingLane)
{
  ctrl_->setPlan(straightPath(8.0));
  const double c = node_->get_parameter("FollowLane.pass_clearance_m").as_double();
  const Drive d = driveByTheBox(*ctrl_, *costmap_, c);
  std::printf("[plugin borrow] y max %.3f m at x %.2f, back within 2 cm at x %.2f, end x %.2f, "
    "body clearance %.3f m, lethal footprints %d, band (%.2f m) footprints %d, stopped cycles "
    "%d\n", d.max_y, d.x_at_max_y, d.back_at_x, d.end_x, d.min_body_clearance,
    d.lethal_footprints, c, d.band_footprints, d.stops);
  EXPECT_GT(d.end_x, 6.0);
  EXPECT_GT(d.max_y, 0.25);
  EXPECT_LE(d.max_y, 0.483);
  EXPECT_GT(d.back_at_x, 3.2);
  EXPECT_GT(d.min_body_clearance, 0.05);
  EXPECT_EQ(d.lethal_footprints, 0);
}

// The zones are in another frame than the path: no borrowing on this path, the rover stops
// before the box in its own lane.
TEST_F(PluginBorrowOtherFrameTest, StopsInItsLaneWhenTheZonesAreInAnotherFrame)
{
  ctrl_->setPlan(straightPath(8.0));
  const Drive d = driveByTheBox(*ctrl_, *costmap_, 0.0);
  std::printf("[plugin other frame] y max %.3f m, end x %.2f, end v %.2f, body clearance %.3f m\n",
    d.max_y, d.end_x, d.end_v, d.min_body_clearance);
  EXPECT_LE(d.max_y, 0.083);
  EXPECT_DOUBLE_EQ(d.end_v, 0.0);
  EXPECT_LT(d.end_x + 0.237, 3.0);
  EXPECT_GT(d.min_body_clearance, 0.0);
}

// The confirmation on the node clock: with the rover standing before a box that blocks its lane
// (its face 1.8 m ahead), the plans keep to the lane for borrow_confirm_s (1.0 s), then one
// moves out.
TEST_F(PluginBorrowConfirmTest, BorrowsOnlyAfterTheLaneWasBlockedForTheConfirmationTime)
{
  ctrl_->setPlan(straightPath(8.0));
  markCourseRect(costmap_->getCostmap(), 2.0, 2.2, -0.1, 0.1, nav2_costmap_2d::LETHAL_OBSTACLE);
  const auto t0 = std::chrono::steady_clock::now();
  double first_left = -1.0;
  double max_w_before = 0.0;
  while (true) {
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (t > 1.8) {
      break;
    }
    const auto cmd = ctrl_->computeVelocityCommands(odomPose(0.2, 0.0, 0.0),
        geometry_msgs::msg::Twist(), nullptr);
    if (cmd.twist.angular.z > 0.01 && first_left < 0.0) {
      first_left = t;
    }
    if (t < 0.95) {
      max_w_before = std::max(max_w_before, std::fabs(cmd.twist.angular.z));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  std::printf("[plugin confirm] largest |angular| before 0.95 s %.3f rad/s; first left turn at "
    "%.2f s\n", max_w_before, first_left);
  EXPECT_LT(max_w_before, 0.005);
  EXPECT_GE(first_left, 1.0);
  EXPECT_LT(first_left, 1.7);
}

// Planning time in the plugin: a re-plan every cycle with both lanes blocked by a wall one cell
// deep, at the distance that costs the most, after the borrow was confirmed (the own lane, then all
// 143 candidates, then the obstacle stop): thread CPU time and wall time per cycle, with TF, the
// costmap footprint checks and the trajectory publisher.
TEST_F(PluginBorrowTimeTest, PlanningTimeWithBothLanesBlocked)
{
  ctrl_->setPlan(straightPath(8.0));
  auto * cm = costmap_->getCostmap();
  geometry_msgs::msg::Twist v;
  v.linear.x = 0.30;
  const auto pose = odomPose(0.5, 0.0, 0.0);
  auto measure = [&](double ahead, int n, std::vector<double> * cpu, std::vector<double> * wall) {
      const auto cells = markCourseRect(cm, 0.5 + ahead, 0.5 + ahead + 0.04, -0.8, 1.2,
          nav2_costmap_2d::LETHAL_OBSTACLE);
      for (int i = 0; i < n + 2; ++i) {
        const double c0 = threadCpuUs();
        const auto w0 = std::chrono::steady_clock::now();
        (void)ctrl_->computeVelocityCommands(pose, v, nullptr);
        const double w = std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - w0).count();
        if (i >= 2) {   // after the confirmation
          cpu->push_back(threadCpuUs() - c0);
          wall->push_back(w);
        }
      }
      for (const auto & c : cells) {
        cm->setCost(c.first, c.second, nav2_costmap_2d::FREE_SPACE);
      }
    };
  double worst_ahead = 0.0;
  double worst_mean = -1.0;
  for (double ahead = 0.30; ahead <= 2.30 + 1e-9; ahead += 0.05) {
    std::vector<double> cpu, wall;
    measure(ahead, 10, &cpu, &wall);
    double sum = 0.0;
    for (double c : cpu) {
      sum += c;
    }
    if (sum / cpu.size() > worst_mean) {
      worst_mean = sum / cpu.size();
      worst_ahead = ahead;
    }
  }
  std::vector<double> cpu, wall;
  measure(worst_ahead, 200, &cpu, &wall);
  auto stats = [](std::vector<double> a) {
      std::sort(a.begin(), a.end());
      double sum = 0.0;
      for (double x : a) {
        sum += x;
      }
      return std::vector<double>{sum / a.size(), a[static_cast<std::size_t>(0.95 * a.size())],
        a.back()};
    };
  const auto c = stats(cpu);
  const auto w = stats(wall);
  std::printf("[plugin time] both lanes blocked, wall %.2f m ahead, re-plan every cycle: CPU mean "
    "%.0f us, p95 %.0f us, max %.0f us; wall mean %.0f us, p95 %.0f us, max %.0f us\n",
    worst_ahead, c[0], c[1], c[2], w[0], w[1], w[2]);
  EXPECT_LT(c[2], 10000.0);
}

// The full band count in the plugin: a borrow goes on past a box in the own lane 1.0 m ahead,
// and a cell beside the rover touches the band but not the footprint (searched on the costmap's
// grid), so every candidate free of contact has a pose in the band and the band poses of all of
// them are counted, every cycle (re-plan every cycle, the rover held in place). Thread CPU time
// per cycle; reported, not held to a limit.
// The full band count during a borrow. The rover stands still 1.0 m before the box with the cell
// in its band: no pass is possible at its first plan, so with D18 it would take the wait point and
// never borrow; the cost measured here is the borrow's, so the wait is off (borrow_wait_gap_m 0).
class PluginBorrowBandTimeTest : public PluginBorrowTimeTest
{
protected:
  PluginBorrowBandTimeTest()
  {
    given_.push_back(rclcpp::Parameter("FollowLane.borrow_wait_gap_m", 0.0));
  }
};

TEST_F(PluginBorrowBandTimeTest, PlanningTimeWithTheFullBandCount)
{
  ctrl_->setPlan(straightPath(8.0));
  auto * cm = costmap_->getCostmap();
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(cm);
  const double c = node_->get_parameter("FollowLane.pass_clearance_m").as_double();
  const auto footprint = costmap_->getRobotFootprint();
  const auto band = grownFootprint(*costmap_, c);
  const double x0 = 0.5;
  const auto lethal = static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
  // At the rover and on the lane centre ahead of it, up to 0.2 m.
  const auto cost = [&](double x, const std::vector<geometry_msgs::msg::Point> & fp) {
      double ox = 0.0;
      double oy = 0.0;
      courseToOdom(x, 0.0, ox, oy);
      return checker.footprintCostAtPose(ox, oy, kYaw, fp);
    };
  double cell_x = 0.0;
  double cell_y = 0.0;
  for (double dx = -0.10; dx <= 1e-9 && cell_y == 0.0; dx += 0.025) {
    for (double y = -0.30; y <= -0.10; y += 0.005) {
      const auto cells = markCourseRect(cm, x0 + dx, x0 + dx, y, y,
          nav2_costmap_2d::LETHAL_OBSTACLE);
      bool clear = cost(x0, band) >= lethal;
      for (int k = 0; k <= 4 && clear; ++k) {
        clear = cost(x0 + 0.05 * k, footprint) < lethal;
      }
      if (clear) {
        cell_x = dx;
        cell_y = y;
        break;
      }
      for (const auto & q : cells) {
        cm->setCost(q.first, q.second, nav2_costmap_2d::FREE_SPACE);
      }
    }
  }
  ASSERT_LT(cell_y, 0.0);
  markCourseRect(cm, x0 + 1.0, x0 + 1.2, -0.1, 0.1, nav2_costmap_2d::LETHAL_OBSTACLE);
  geometry_msgs::msg::Twist v;
  v.linear.x = 0.30;
  const auto pose = odomPose(x0, 0.0, 0.0);
  std::vector<double> cpu;
  double angular = 0.0;
  for (int i = 0; i < 205; ++i) {
    const double c0 = threadCpuUs();
    const auto cmd = ctrl_->computeVelocityCommands(pose, v, nullptr);
    if (i >= 5) {   // borrowing from the second cycle on
      cpu.push_back(threadCpuUs() - c0);
      angular = std::max(angular, cmd.twist.angular.z);
    }
  }
  std::sort(cpu.begin(), cpu.end());
  double sum = 0.0;
  for (double x : cpu) {
    sum += x;
  }
  std::printf("[plugin time] borrowing, cell %.3f m right of and %.3f m behind the rover in the "
    "band only, re-plan every cycle: CPU mean %.0f us, p95 %.0f us, max %.0f us\n", -cell_y,
    -cell_x, sum / cpu.size(), cpu[static_cast<std::size_t>(0.95 * cpu.size())], cpu.back());
  EXPECT_GT(angular, 0.0);   // the plan leaves the lane to the left: the borrow goes on
}

namespace
{

/// Publishes the view rule's scan as the plugin's node receives it: the camera model's scan of
/// the box from the rover's course pose (or a scan made by hand), the transforms odom ->
/// view_test_camera and odom -> base_link at the scan's stamp, then spins the plugin's node until
/// the message is there (the plugin marks it in its next cycle).
class ScanFeeder
{
public:
  enum class Mode {kNone, kCamera, kNarrow};

  ScanFeeder(
    rclcpp_lifecycle::LifecycleNode::SharedPtr node, std::shared_ptr<tf2_ros::Buffer> tf,
    Mode mode)
  : node_(std::move(node)), tf_(std::move(tf)), mode_(mode)
  {
    pub_node_ = std::make_shared<rclcpp::Node>("frenet_view_test_scan_pub");
    pub_ = pub_node_->create_publisher<sensor_msgs::msg::LaserScan>(kViewScanTopic,
        rclcpp::SensorDataQoS());
    if (mode_ != Mode::kNone) {
      // Wait for the plugin's subscription.
      for (int i = 0; i < 200 && pub_->get_subscription_count() == 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
  }

  bool matched() const {return pub_->get_subscription_count() > 0;}
  int published() const {return published_;}

  void operator()(double x, double y, double yaw)
  {
    if (mode_ == Mode::kNone) {
      return;
    }
    const rclcpp::Time now = node_->now();
    cam_.scan(0.0, {x, y, yaw}, {obstacles::box(3.1, 0.0, 0.0, 0.2, 0.2)});
    const auto & sensor = cam_.sensor();
    const auto frame = [this, &now](const char * child, double cx, double cy, double cyaw) {
        geometry_msgs::msg::TransformStamped t;
        t.header.frame_id = "odom";
        t.header.stamp = now;
        t.child_frame_id = child;
        courseToOdom(cx, cy, t.transform.translation.x, t.transform.translation.y);
        t.transform.rotation.z = std::sin(0.5 * (cyaw + kYaw));
        t.transform.rotation.w = std::cos(0.5 * (cyaw + kYaw));
        tf_->setTransform(t, "test", false);
      };
    frame("view_test_camera", sensor.x, sensor.y, sensor.yaw);
    frame("base_link", x, y, yaw);
    sensor_msgs::msg::LaserScan msg;
    msg.header.frame_id = "view_test_camera";
    msg.header.stamp = now;
    msg.angle_min = static_cast<float>(cam_.rays().angle_min);
    msg.angle_increment = static_cast<float>(cam_.rays().angle_increment);
    msg.angle_max = static_cast<float>(cam_.rays().angle_min +
      (cam_.rays().ranges.size() - 1) * cam_.rays().angle_increment);
    msg.range_min = 0.1f;
    msg.range_max = 20.0f;
    msg.ranges = cam_.rays().ranges;
    if (mode_ == Mode::kNarrow) {
      // The rays beyond +-10 degrees are cut away: the scan does not cover the oncoming lane
      // beside the box.
      const int n = static_cast<int>(msg.ranges.size());
      const int keep_from = static_cast<int>(std::ceil((-10.0 * M_PI / 180.0 - msg.angle_min) /
        msg.angle_increment));
      const int keep_to = static_cast<int>(std::floor((10.0 * M_PI / 180.0 - msg.angle_min) /
        msg.angle_increment));
      msg.ranges = std::vector<float>(msg.ranges.begin() + keep_from,
          msg.ranges.begin() + std::min(n, keep_to + 1));
      msg.angle_min += static_cast<float>(keep_from * cam_.rays().angle_increment);
      msg.angle_max = static_cast<float>(msg.angle_min +
        (msg.ranges.size() - 1) * cam_.rays().angle_increment);
    }
    pub_->publish(msg);
    ++published_;
    // Let the plugin's node take it (a few milliseconds over the middleware).
    for (int i = 0; i < 10; ++i) {
      rclcpp::spin_some(node_->get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

private:
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  Mode mode_;
  rclcpp::Node::SharedPtr pub_node_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  camera::CameraModel cam_;
  int published_{0};
};

/// The messages logged while it lives (rcutils' output handler, restored at the end).
class LogCapture
{
public:
  LogCapture()
  {
    previous_ = rcutils_logging_get_output_handler();
    lines().clear();
    rcutils_logging_set_output_handler(&LogCapture::handler);
  }
  ~LogCapture() {rcutils_logging_set_output_handler(previous_);}

  static std::vector<std::string> & lines()
  {
    static std::vector<std::string> l;
    return l;
  }
  int count(const std::string & text) const
  {
    return static_cast<int>(std::count_if(lines().begin(), lines().end(),
      [&text](const std::string & l) {return l.find(text) != std::string::npos;}));
  }

private:
  static void handler(
    const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
    const char * format, va_list * args)
  {
    char buf[1024];
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(buf, sizeof(buf), format, copy);
    va_end(copy);
    lines().push_back(buf);
  }
  rcutils_logging_output_handler_t previous_;
};

void printViewDrive(const char * label, const Drive & d, const LogCapture & log)
{
  std::printf("[plugin view] %s: y max %.3f m at x %.2f, body corner up to %+.3f m, back within "
    "2 cm at x %.2f, end x %.2f, end v %.2f, body clearance %.3f m, lethal footprints %d, stopped "
    "cycles %d; log lines: %d 'waiting at the lane edge', %d 'moving out up to the lane edge', %d "
    "'has been seen', %d 'passing through'\n", label, d.max_y, d.x_at_max_y, d.max_corner,
    d.back_at_x, d.end_x, d.end_v, d.min_body_clearance, d.lethal_footprints, d.stops,
    log.count("waiting at the lane edge"), log.count("moving out up to the lane edge"),
    log.count("has been seen"), log.count("passing through the oncoming lane"));
  for (const auto & l : LogCapture::lines()) {
    if (l.find("lane edge") != std::string::npos || l.find("has been seen") != std::string::npos) {
      std::printf("      log: %s\n", l.c_str());
      break;
    }
  }
}

/// The plugin's INFO lines are throttled to 2 s per call site over the whole process (the node
/// clock is the wall clock here): wait that long so an earlier test cannot hide this test's line.
void waitOutTheLogThrottle()
{
  std::this_thread::sleep_for(std::chrono::milliseconds(2100));
}

}  // namespace

// The view rule (D17) with a real costmap and published scans. No scan at all: nothing has been
// seen, so the rover moves out only up to the commit point and waits there, its body inside the
// own lane, before the box, and says why.
TEST_F(PluginBorrowViewTest, NoScanHoldsAtTheLaneEdge)
{
  waitOutTheLogThrottle();
  ctrl_->setPlan(straightPath(8.0));
  LogCapture log;
  ScanFeeder feed(node_, tf_, ScanFeeder::Mode::kNone);
  const Drive d = driveByTheBox(*ctrl_, *costmap_, 0.0, std::ref(feed));
  printViewDrive("no scan", d, log);
  EXPECT_LE(d.max_corner, 0.19);
  EXPECT_DOUBLE_EQ(d.end_v, 0.0);
  EXPECT_LT(d.end_x + 0.237, 3.0);
  EXPECT_EQ(d.lethal_footprints, 0);
  EXPECT_GE(log.count("moving out up to the lane edge"), 1);
  EXPECT_GE(log.count("waiting at the lane edge"), 1);
  EXPECT_EQ(log.count("has been seen"), 0);
}

// The camera's scans of the box from the rover (they cover the oncoming lane beside it on the
// approach): the rover passes as without the view rule, without waiting.
TEST_F(PluginBorrowViewTest, CameraScansPass)
{
  waitOutTheLogThrottle();
  ctrl_->setPlan(straightPath(8.0));
  LogCapture log;
  ScanFeeder feed(node_, tf_, ScanFeeder::Mode::kCamera);
  ASSERT_TRUE(feed.matched());
  const Drive d = driveByTheBox(*ctrl_, *costmap_, 0.0, std::ref(feed));
  printViewDrive("camera scans", d, log);
  EXPECT_GT(d.end_x, 6.0);
  EXPECT_GT(d.max_y, 0.25);
  EXPECT_LE(d.max_y, 0.483);
  EXPECT_EQ(d.lethal_footprints, 0);
  EXPECT_EQ(log.count("waiting at the lane edge"), 0);
  EXPECT_GE(log.count("passing through the oncoming lane"), 1);
}

// The same scans cut to +-10 degrees: they never cover the oncoming lane beside the box, so the
// rover waits at the lane edge inside its lane.
TEST_F(PluginBorrowViewTest, NarrowScansHoldAtTheLaneEdge)
{
  waitOutTheLogThrottle();
  ctrl_->setPlan(straightPath(8.0));
  LogCapture log;
  ScanFeeder feed(node_, tf_, ScanFeeder::Mode::kNarrow);
  ASSERT_TRUE(feed.matched());
  const Drive d = driveByTheBox(*ctrl_, *costmap_, 0.0, std::ref(feed));
  printViewDrive("narrow scans", d, log);
  EXPECT_LE(d.max_corner, 0.19);
  EXPECT_DOUBLE_EQ(d.end_v, 0.0);
  EXPECT_LT(d.end_x + 0.237, 3.0);
  EXPECT_EQ(d.lethal_footprints, 0);
  EXPECT_GE(log.count("waiting at the lane edge"), 1);
  EXPECT_EQ(log.count("has been seen"), 0);
}

// D18 with a real costmap: boxes in both lanes (the oncoming lane's box beside the own one). The
// rover stops borrow_wait_gap_m (0.85 m) before the first contact, base_link about 0.85 + 0.287 m
// before the box's face at x 3.0, and says why; with borrow_wait_gap_m 0 it drives up to the stop
// of before (obstacle_stop_margin_m before the contact).
class PluginBorrowNoWaitTest : public PluginTest
{
protected:
  PluginBorrowNoWaitTest()
  {
    given_ = borrowParams("course");
    given_.push_back(rclcpp::Parameter("FollowLane.borrow_confirm_s", 0.0));
    given_.push_back(rclcpp::Parameter("FollowLane.borrow_wait_gap_m", 0.0));
  }
};

TEST_F(PluginBorrowTest, WaitsWhereAPassCanStillStartWhenBothLanesAreBlocked)
{
  waitOutTheLogThrottle();
  ctrl_->setPlan(straightPath(8.0));
  markCourseRect(costmap_->getCostmap(), 3.0, 3.2, 0.3, 0.5, nav2_costmap_2d::LETHAL_OBSTACLE);
  LogCapture log;
  const Drive d = driveByTheBox(*ctrl_, *costmap_, 0.0);
  const double gap = node_->get_parameter("FollowLane.borrow_wait_gap_m").as_double();
  std::printf("[plugin wait] gap %.2f m: y max %.3f m, end x %.3f (base_link %.3f m before the "
    "face), end v %.2f, body clearance %.3f m, lethal footprints %d; log lines: %d 'waiting', %d "
    "'passing through'\n", gap, d.max_y, d.end_x, 3.0 - d.end_x, d.end_v, d.min_body_clearance,
    d.lethal_footprints, log.count("no pass possible now: waiting"),
    log.count("passing through the oncoming lane"));
  EXPECT_DOUBLE_EQ(gap, 0.85);
  EXPECT_LE(d.max_y, 0.083);
  EXPECT_DOUBLE_EQ(d.end_v, 0.0);
  // The contact: the padded front 0.287 m before the box's cells, which in this costmap (the
  // course frame turned against the grid) reach up to 0.13 m nearer than the face (measured: the
  // stop with the wait off lies 0.51 m before the face, 0.10 m before the contact); the stop
  // within a cycle's travel of the wait point.
  EXPECT_GT(3.0 - d.end_x, gap + 0.287);
  EXPECT_LT(3.0 - d.end_x, gap + 0.287 + 0.15);
  EXPECT_EQ(d.lethal_footprints, 0);
  EXPECT_GE(log.count("no pass possible now: waiting"), 1);
  EXPECT_EQ(log.count("passing through the oncoming lane"), 0);
}

TEST_F(PluginBorrowNoWaitTest, StopsBeforeTheBoxWithTheWaitOff)
{
  ctrl_->setPlan(straightPath(8.0));
  markCourseRect(costmap_->getCostmap(), 3.0, 3.2, 0.3, 0.5, nav2_costmap_2d::LETHAL_OBSTACLE);
  const Drive d = driveByTheBox(*ctrl_, *costmap_, 0.0);
  std::printf("[plugin wait] gap 0: end x %.3f (base_link %.3f m before the face), end v %.2f, "
    "body clearance %.3f m\n", d.end_x, 3.0 - d.end_x, d.end_v, d.min_body_clearance);
  EXPECT_DOUBLE_EQ(d.end_v, 0.0);
  EXPECT_LE(d.max_y, 0.083);
  EXPECT_LT(3.0 - d.end_x, 0.287 + 0.10 + 0.15);
  EXPECT_GT(d.min_body_clearance, 0.0);
}

// D19 (B) with the plugins as the controller server loads them: FollowLane and the lane trees'
// progress checker (LaneWaitProgressChecker, through pluginlib) on one node. Both lanes blocked:
// while the rover approaches the checker is Nav2's (it moves); once it stands at the wait point
// the wait counts as progress beyond movement_time_allowance; at borrow_wait_limit_s the cycle
// throws ControllerTimedOut (FOLLOW_PATH 107) with the reason in plain words. The node clock is
// the wall clock: allowance 2 s, limit 4 s, 50 ms per cycle.
class PluginWaitLimitTest : public PluginTest
{
protected:
  PluginWaitLimitTest()
  {
    given_ = borrowParams("course");
    given_.push_back(rclcpp::Parameter("FollowLane.borrow_confirm_s", 0.0));
    given_.push_back(rclcpp::Parameter("FollowLane.borrow_wait_limit_s", 4.0));
    given_.push_back(rclcpp::Parameter("lane_progress_checker.required_movement_radius", 0.5));
    given_.push_back(rclcpp::Parameter("lane_progress_checker.movement_time_allowance", 2.0));
  }

  std::shared_ptr<nav2_core::ProgressChecker> makeChecker()
  {
    checker_loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::ProgressChecker>>(
      "nav2_core", "nav2_core::ProgressChecker");
    auto c = checker_loader_->createSharedInstance(
      "frenet_pursuit_controller::LaneWaitProgressChecker");
    c->initialize(node_, "lane_progress_checker");
    return c;
  }

  void TearDown() override
  {
    checker_.reset();
    PluginTest::TearDown();
    checker_loader_.reset();
  }

  std::unique_ptr<pluginlib::ClassLoader<nav2_core::ProgressChecker>> checker_loader_;
  std::shared_ptr<nav2_core::ProgressChecker> checker_;
};

TEST_F(PluginWaitLimitTest, WaitCountsAsProgressThenEndsAtTheLimit)
{
  checker_ = makeChecker();
  auto * lane_checker = dynamic_cast<frenet_pursuit_controller::LaneWaitProgressChecker *>(
    checker_.get());
  ASSERT_NE(lane_checker, nullptr);
  ctrl_->setPlan(straightPath(8.0));
  markCourseRect(costmap_->getCostmap(), 3.0, 3.2, -0.1, 0.1, nav2_costmap_2d::LETHAL_OBSTACLE);
  markCourseRect(costmap_->getCostmap(), 3.0, 3.2, 0.3, 0.5, nav2_costmap_2d::LETHAL_OBSTACLE);
  checker_->reset();
  double x = 0.2;
  geometry_msgs::msg::Twist v;
  double stood_since = -1.0;
  double longest_wait_counted = 0.0;
  bool all_checks_passed = true;
  std::string why;
  double thrown_after = -1.0;
  const auto t0 = std::chrono::steady_clock::now();
  const auto wall = [&t0]() {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    };
  for (int i = 0; i < 400; ++i) {
    auto pose = odomPose(x, 0.0, 0.0);
    // As the controller server: the progress check before the controller.
    if (!checker_->check(pose)) {
      all_checks_passed = false;
      break;
    }
    if (lane_checker->lastCheckWasWait() && stood_since >= 0.0) {
      longest_wait_counted = std::max(longest_wait_counted, wall() - stood_since);
    }
    try {
      v = ctrl_->computeVelocityCommands(odomPose(x, 0.0, 0.0), v, nullptr).twist;
    } catch (const TimedOutError & e) {
      why = e.what();
      thrown_after = stood_since >= 0.0 ? wall() - stood_since : -1.0;
      break;
    }
    if (v.linear.x <= 0.0 && stood_since < 0.0) {
      stood_since = wall();
    }
    x += 0.1 * v.linear.x;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  std::printf("[plugin wait limit] stood at x %.3f (base_link %.3f m before the face); every "
    "check passed until the end: %d; the wait counted as progress up to %.2f s after the stop; "
    "thrown %.2f s after the stop: %s\n", x, 3.0 - x, all_checks_passed, longest_wait_counted,
    thrown_after, why.c_str());
  EXPECT_TRUE(all_checks_passed);
  EXPECT_GT(longest_wait_counted, 2.5);   // beyond Nav2's movement_time_allowance (2 s)
  EXPECT_GE(thrown_after, 4.0 - 0.15);
  EXPECT_LE(thrown_after, 4.0 + 0.5);
  EXPECT_NE(why.find("the lane has been blocked for"), std::string::npos);
  EXPECT_NE(why.find("no pass through the oncoming lane"), std::string::npos);
  EXPECT_GT(3.0 - x, 0.85 + 0.287);    // stands at the wait point
  // After the goal the server resets the controller: no report, so standing still is Nav2's
  // case again (fails after the allowance).
  ctrl_->reset();
  checker_->reset();
  auto pose = odomPose(x, 0.0, 0.0);
  EXPECT_TRUE(checker_->check(pose));
  std::this_thread::sleep_for(std::chrono::milliseconds(2200));
  EXPECT_FALSE(checker_->check(pose));
}

// D19 (A) with the plugin: the controller server resets FollowLane after a goal and the lane tree
// sends the route again; the new path takes the known blockage over and the rover stays at the
// wait point (it does not drive on to the stop of version 1). A path in another frame drops it.
TEST_F(PluginBorrowTest, NewPathKeepsTheWaitBeforeAKnownBlockage)
{
  waitOutTheLogThrottle();
  ctrl_->setPlan(straightPath(8.0));
  markCourseRect(costmap_->getCostmap(), 3.0, 3.2, -0.1, 0.1, nav2_costmap_2d::LETHAL_OBSTACLE);
  markCourseRect(costmap_->getCostmap(), 3.0, 3.2, 0.3, 0.5, nav2_costmap_2d::LETHAL_OBSTACLE);
  LogCapture log;
  double x = 0.2;
  geometry_msgs::msg::Twist v;
  int stood = 0;
  for (int i = 0; i < 400 && stood < 10; ++i) {
    v = ctrl_->computeVelocityCommands(odomPose(x, 0.0, 0.0), v, nullptr).twist;
    stood = v.linear.x <= 0.0 ? stood + 1 : 0;
    x += 0.1 * v.linear.x;
  }
  const double x_wait = x;
  // The goal fails, the server resets the controller, the lane tree's recovery sends the route
  // again from where the rover stands (a path that starts 0.25 m behind it).
  ctrl_->reset();
  nav_msgs::msg::Path again = straightPath(8.0);
  again.poses.erase(again.poses.begin(), again.poses.begin() + static_cast<long>((x - 0.25) / 0.05));
  ctrl_->setPlan(again);
  double moved = 0.0;
  for (int i = 0; i < 40; ++i) {
    v = ctrl_->computeVelocityCommands(odomPose(x, 0.0, 0.0), v, nullptr).twist;
    x += 0.1 * v.linear.x;
    moved = std::max(moved, x - x_wait);
  }
  std::printf("[plugin known block] stood at x %.3f, after the new path moved %.3f m; log: %d 'a "
    "new path over the blockage known from before'\n", x_wait, moved,
    log.count("a new path over the blockage known from before"));
  EXPECT_LT(moved, 0.005);
  EXPECT_GT(3.0 - x_wait, 0.85 + 0.287);
  EXPECT_EQ(log.count("a new path over the blockage known from before"), 1);
  // A path in another frame: the known blockage is dropped (nothing applied, nothing logged).
  ctrl_->reset();
  nav_msgs::msg::Path other = again;
  other.header.frame_id = "odom";
  for (auto & ps : other.poses) {
    ps.header.frame_id = "odom";
  }
  ctrl_->setPlan(other);
  EXPECT_EQ(log.count("the blockage known from before is dropped"), 0);
  EXPECT_EQ(log.count("a new path over the blockage known from before"), 1);
}

// D19: a view memory shorter than the wait limit is warned about at configure.
TEST_F(PluginBorrowViewTest, WarnsWhenTheViewMemoryIsShorterThanTheWaitLimit)
{
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowLane.borrow_view_memory_s").as_double(), 150.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowLane.borrow_wait_limit_s").as_double(), 120.0);
  {
    LogCapture log;
    ctrl_->deactivate();
    ctrl_->cleanup();
    ctrl_->configure(node_, "FollowLane", tf_, costmap_);
    EXPECT_EQ(log.count("is shorter than borrow_wait_limit_s"), 0);
  }
  node_->set_parameter(rclcpp::Parameter("FollowLane.borrow_view_memory_s", 30.0));
  LogCapture log;
  ctrl_->cleanup();
  ctrl_->configure(node_, "FollowLane", tf_, costmap_);
  ctrl_->activate();
  EXPECT_EQ(log.count("borrow_view_memory_s (30 s) is shorter than borrow_wait_limit_s (120 s)"), 1);
}
