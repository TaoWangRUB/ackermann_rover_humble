// BlindZoneHoldNode on a ROS graph of its own (ROS_DOMAIN_ID 73, this machine only, set in
// CMakeLists.txt): scans in on 'scan', the held scan out on 'scan_blind_zone_hold'.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "ackermann_nav2_bringup/blind_zone_hold_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using sensor_msgs::msg::LaserScan;
using namespace std::chrono_literals;

namespace
{

constexpr float kInf = std::numeric_limits<float>::infinity();

class Graph : public ::testing::Test
{
protected:
  void start(const std::string & ns, const std::vector<rclcpp::Parameter> & overrides = {})
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/" + ns});
    options.parameter_overrides(overrides);
    node_ = std::make_shared<ackermann_nav2_bringup::BlindZoneHoldNode>(options);
    test_ = std::make_shared<rclcpp::Node>("hold_test", ns);
    executor_.add_node(node_);
    executor_.add_node(test_);
    pub_ = test_->create_publisher<LaserScan>("scan", rclcpp::SensorDataQoS());
    sub_ = test_->create_subscription<LaserScan>(
      "scan_blind_zone_hold", rclcpp::SensorDataQoS(),
      [this](LaserScan::SharedPtr m) {out_.push_back(*m);});
    ASSERT_TRUE(spinUntil([this] {
        return pub_->get_subscription_count() > 0 && sub_->get_publisher_count() > 0;
      }, 10s)) << "no discovery";
  }

  void TearDown() override
  {
    if (node_) {executor_.remove_node(node_);}
    if (test_) {executor_.remove_node(test_);}
  }

  bool spinUntil(const std::function<bool()> & done, std::chrono::nanoseconds timeout)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(10ms);
      if (done()) {return true;}
      std::this_thread::sleep_for(1ms);
    }
    return done();
  }

  // 640 rays as the simulator's scan; rays 300..339 read `object`, the others 3.0 m.
  static LaserScan scan(int sec, int nanosec, float object)
  {
    LaserScan m;
    m.header.stamp.sec = sec;
    m.header.stamp.nanosec = nanosec;
    m.header.frame_id = "d435i_depth_frame";
    m.angle_min = -0.6965892314910889f;
    m.angle_increment = 0.002182659227401018f;
    m.angle_max = m.angle_min + 639 * m.angle_increment;
    m.time_increment = 0.0f;
    m.scan_time = 0.033f;
    m.range_min = 0.1f;
    m.range_max = 20.0f;
    m.ranges.assign(640, 3.0f);
    for (int i = 300; i < 340; ++i) {m.ranges[i] = object;}
    return m;
  }

  // Publishes and waits for the node's answer to that scan.
  const LaserScan & send(const LaserScan & m)
  {
    const std::size_t n = out_.size();
    pub_->publish(m);
    EXPECT_TRUE(spinUntil([&] {return out_.size() > n;}, 5s));
    return out_.back();
  }

  static std::size_t held(const LaserScan & m)
  {
    std::size_t n = 0;
    for (float r : m.ranges) {n += std::isfinite(r) ? 1 : 0;}
    return n;
  }

  // An object coming near (0.50 -> 0.32 m) and turning blind; returns the answer to the last.
  const LaserScan & approach(int sec)
  {
    const float ranges[] = {0.50f, 0.44f, 0.38f, 0.32f};
    int k = 0;
    for (float r : ranges) {send(scan(sec, 33000000 * k++, r));}
    return send(scan(sec, 33000000 * k, -kInf));
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<ackermann_nav2_bringup::BlindZoneHoldNode> node_;
  rclcpp::Node::SharedPtr test_;
  rclcpp::Publisher<LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr sub_;
  std::vector<LaserScan> out_;
};

}  // namespace

TEST_F(Graph, OneHeldScanPerScanWithTheScansHeaderAndGeometry)
{
  start("plain");
  const auto in = scan(50, 123, 1.0f);
  const auto & out = send(in);
  EXPECT_EQ(out.header.stamp.sec, 50);
  EXPECT_EQ(out.header.stamp.nanosec, 123u);
  EXPECT_EQ(out.header.frame_id, "d435i_depth_frame");
  EXPECT_EQ(out.angle_min, in.angle_min);
  EXPECT_EQ(out.angle_max, in.angle_max);
  EXPECT_EQ(out.angle_increment, in.angle_increment);
  EXPECT_EQ(out.scan_time, in.scan_time);
  EXPECT_EQ(out.range_min, in.range_min);
  EXPECT_EQ(out.range_max, in.range_max);
  ASSERT_EQ(out.ranges.size(), 640u);
  EXPECT_EQ(held(out), 0u);              // nothing held: all NaN, published all the same
  for (float r : out.ranges) {EXPECT_TRUE(std::isnan(r));}
  EXPECT_TRUE(out.intensities.empty());
}

TEST_F(Graph, AnObjectThatGoesBlindCloseIsHeldThenReleased)
{
  start("held");
  const auto & out = approach(60);
  EXPECT_EQ(held(out), 40u);
  EXPECT_FLOAT_EQ(out.ranges[320], 0.32f);
  EXPECT_TRUE(std::isnan(out.ranges[200]));
  // The camera sees the bearings again: released.
  EXPECT_EQ(held(send(scan(60, 300000000, 3.0f))), 0u);
}

TEST_F(Graph, TheSwitchTurnsItOffAtRunTime)
{
  start("switch");
  ASSERT_EQ(held(approach(70)), 40u);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("enabled", false)).successful);
  const auto & out = send(scan(70, 500000000, -kInf));
  EXPECT_EQ(out.ranges.size(), 640u);     // still published, nothing held
  EXPECT_EQ(held(out), 0u);
  EXPECT_EQ(held(approach(71)), 0u);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("enabled", true)).successful);
  EXPECT_EQ(held(approach(72)), 40u);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("hold_timeout_s", 0.0)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("output_topic", "x")).successful);
}

TEST_F(Graph, StartsSwitchedOffFromTheParameterFile)
{
  start("off", {rclcpp::Parameter("enabled", false)});
  EXPECT_FALSE(node_->params().enabled);
  EXPECT_EQ(held(approach(80)), 0u);
}

TEST(BlindZoneHoldNodeParameters, RejectsBadValues)
{
  for (const char * name : {"near_distance_m", "start_window_s", "hold_timeout_s"}) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter(name, 0.0)});
    EXPECT_THROW(ackermann_nav2_bringup::BlindZoneHoldNode node(options), std::invalid_argument)
      << name;
  }
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("join_gap_deg", -1.0)});
  EXPECT_THROW(ackermann_nav2_bringup::BlindZoneHoldNode node(options), std::invalid_argument);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
