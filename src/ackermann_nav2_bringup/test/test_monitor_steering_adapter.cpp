// MonitorSteeringAdapter on a ROS graph of its own (ROS_DOMAIN_ID 72, this machine only, set in
// CMakeLists.txt): steering commands in, a stand-in collision monitor that halves both components
// of what it gets, cmd_vel out.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "ackermann_nav2_bringup/monitor_steering.hpp"
#include "ackermann_nav2_bringup/monitor_steering_adapter.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

using geometry_msgs::msg::TwistStamped;
using namespace std::chrono_literals;

namespace
{

class Graph : public ::testing::Test
{
protected:
  // Every test gets its own namespace, so no message of an earlier test reaches it.
  void start(const std::string & ns, double timeout_s, bool monitor = true)
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/" + ns});
    options.parameter_overrides({
        rclcpp::Parameter("steering_timeout_s", timeout_s),
        rclcpp::Parameter("wheel_base_m", 0.174),
        rclcpp::Parameter("steering_per_command", 0.36),
        rclcpp::Parameter("max_steering_command", 1.0),
        rclcpp::Parameter("mirror_when_reversing", true)});
    adapter_ = std::make_shared<ackermann_nav2_bringup::MonitorSteeringAdapter>(options);
    test_ = std::make_shared<rclcpp::Node>("adapter_test", ns);
    executor_.add_node(adapter_);
    executor_.add_node(test_);

    command_pub_ = test_->create_publisher<TwistStamped>("cmd_vel_smoothed", 10);
    monitor_out_pub_ = test_->create_publisher<TwistStamped>("cmd_vel_monitor_out", 10);
    cmd_vel_sub_ = test_->create_subscription<TwistStamped>(
      "cmd_vel", 10, [this](TwistStamped::SharedPtr m) {cmd_vel_.push_back(*m);});
    // The stand-in monitor: halves linear.x and angular.z, stamps its own frame id.
    monitor_in_sub_ = test_->create_subscription<TwistStamped>(
      "cmd_vel_monitor_in", 10, [this, monitor](TwistStamped::SharedPtr m) {
        monitor_in_.push_back(*m);
        if (monitor) {
          TwistStamped out = *m;
          out.header.frame_id = "monitor";
          out.twist.linear.x *= 0.5;
          out.twist.angular.z *= 0.5;
          monitor_out_pub_->publish(out);
        }
      });
    ASSERT_TRUE(spinUntil([this] {
        return command_pub_->get_subscription_count() > 0 &&
               monitor_out_pub_->get_subscription_count() > 0 &&
               cmd_vel_sub_->get_publisher_count() > 0 &&
               monitor_in_sub_->get_publisher_count() > 0;
      }, 10s)) << "no discovery";
  }

  void TearDown() override
  {
    if (adapter_) {executor_.remove_node(adapter_);}
    if (test_) {executor_.remove_node(test_);}
  }

  bool spinUntil(const std::function<bool()> & done, std::chrono::nanoseconds timeout)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(10ms);
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(1ms);
    }
    return done();
  }

  void spinFor(std::chrono::nanoseconds duration)
  {
    spinUntil([] {return false;}, duration);
  }

  static TwistStamped twist(double v, double u, int32_t sec)
  {
    TwistStamped m;
    m.header.stamp.sec = sec;
    m.header.frame_id = "ackermann/base_link";
    m.twist.linear.x = v;
    m.twist.angular.z = u;
    return m;
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<ackermann_nav2_bringup::MonitorSteeringAdapter> adapter_;
  rclcpp::Node::SharedPtr test_;
  rclcpp::Publisher<TwistStamped>::SharedPtr command_pub_;
  rclcpp::Publisher<TwistStamped>::SharedPtr monitor_out_pub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr monitor_in_sub_;
  std::vector<TwistStamped> cmd_vel_;
  std::vector<TwistStamped> monitor_in_;
};

}  // namespace

TEST_F(Graph, HalfTheSpeedAndTheFullSteering)
{
  start("halved", 0.5);
  ackermann_nav2_bringup::SteeringGeometry g;
  g.wheel_base_m = 0.174;
  g.steering_per_command = 0.36;
  g.max_steering_command = 1.0;
  g.mirror_when_reversing = true;

  // Forward on the arc (measured case), a right turn, reversing (mirrored), standing still.
  const std::vector<std::pair<double, double>> commands{
    {1.48, 0.40}, {1.48, -0.36}, {-0.30, 0.30}, {0.0, 0.44}};
  for (std::size_t i = 0; i < commands.size(); ++i) {
    const auto [v, u] = commands[i];
    const std::size_t n = cmd_vel_.size();
    command_pub_->publish(twist(v, u, static_cast<int32_t>(100 + i)));
    ASSERT_TRUE(spinUntil([&] {return cmd_vel_.size() > n;}, 5s)) << i;

    // The monitor saw the true yaw rate, the command's speed and header.
    const auto & seen = monitor_in_.back();
    EXPECT_EQ(seen.twist.linear.x, v);
    EXPECT_DOUBLE_EQ(seen.twist.angular.z, ackermann_nav2_bringup::yawRateOf(v, u, g));
    EXPECT_EQ(seen.header.stamp.sec, static_cast<int32_t>(100 + i));
    EXPECT_EQ(seen.header.frame_id, "ackermann/base_link");

    // The drive gets half the speed and the full steering command, with the monitor's header.
    const auto & out = cmd_vel_.back();
    EXPECT_EQ(out.twist.linear.x, 0.5 * v) << i;
    EXPECT_EQ(out.twist.angular.z, u) << i;
    EXPECT_EQ(out.header.frame_id, "monitor");
    EXPECT_EQ(out.header.stamp.sec, static_cast<int32_t>(100 + i));
  }
  // Reversing with a positive command turns CCW: the monitor projects a left turn.
  EXPECT_GT(monitor_in_[2].twist.angular.z, 0.0);
  EXPECT_EQ(monitor_in_[3].twist.angular.z, 0.0);
  // One message out per message in, in both directions.
  spinFor(200ms);
  EXPECT_EQ(monitor_in_.size(), commands.size());
  EXPECT_EQ(cmd_vel_.size(), commands.size());
}

TEST_F(Graph, AStaleSteeringCommandIsStraight)
{
  start("stale", 0.3, /*monitor=*/false);
  command_pub_->publish(twist(1.0, 0.4, 1));
  ASSERT_TRUE(spinUntil([&] {return !monitor_in_.empty();}, 5s));

  // The monitor's output within the timeout keeps the steering ...
  monitor_out_pub_->publish(twist(0.5, 0.123, 2));
  ASSERT_TRUE(spinUntil([&] {return cmd_vel_.size() == 1;}, 5s));
  EXPECT_EQ(cmd_vel_[0].twist.linear.x, 0.5);
  EXPECT_EQ(cmd_vel_[0].twist.angular.z, 0.4);

  // ... and after it (e.g. the monitor's zero commands once the smoother has stopped) it is 0.
  spinFor(500ms);
  monitor_out_pub_->publish(twist(0.0, 0.2, 3));
  ASSERT_TRUE(spinUntil([&] {return cmd_vel_.size() == 2;}, 5s));
  EXPECT_EQ(cmd_vel_[1].twist.linear.x, 0.0);
  EXPECT_EQ(cmd_vel_[1].twist.angular.z, 0.0);
}

TEST_F(Graph, NoSteeringCommandYetIsStraight)
{
  start("none", 0.5, /*monitor=*/false);
  monitor_out_pub_->publish(twist(0.3, 0.5, 7));
  ASSERT_TRUE(spinUntil([&] {return cmd_vel_.size() == 1;}, 5s));
  EXPECT_EQ(cmd_vel_[0].twist.linear.x, 0.3);
  EXPECT_EQ(cmd_vel_[0].twist.angular.z, 0.0);
  EXPECT_EQ(cmd_vel_[0].header.stamp.sec, 7);
}

TEST(MonitorSteeringAdapterParameters, RejectsNonPositiveValues)
{
  for (const char * name :
    {"wheel_base_m", "steering_per_command", "max_steering_command", "steering_timeout_s"})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter(name, 0.0)});
    EXPECT_THROW(
      ackermann_nav2_bringup::MonitorSteeringAdapter adapter(options), std::invalid_argument)
      << name;
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
