// Copyright 2026, Tao Wang. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause

// DriveModeAuto against fake PX4 topics.
//
// Every topic in here has a name of its own, made from the process id. The
// code under test sends mode commands, and a test must not be able to reach a
// real PX4 or the rover's monitor, whatever ROS domain it happens to run in.
// The clock is made up as well, so no test waits for a retry period.

#include <gtest/gtest.h>
#include <unistd.h>

#include <px4_bringup/drive_mode_auto.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using px4_bringup::DriveModeAuto;
using px4_bringup::DriveModeAutoOptions;
using px4_bringup::DriveModeDecision;
using px4_bringup::DriveModeState;
using px4_msgs::msg::FailsafeFlags;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleCommandAck;
using px4_msgs::msg::VehicleStatus;
using namespace std::chrono_literals;

namespace px4_bringup
{
// Lets gtest print a state by name when an expectation fails.
void PrintTo(DriveModeState state, std::ostream * os)
{
  *os << drive_mode_state_name(state);
}
}  // namespace px4_bringup

namespace
{

constexpr uint8_t kModeId = 23;
constexpr char kModeName[] = "TestMode";
constexpr uint8_t kHold = VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
constexpr uint8_t kManual = VehicleStatus::NAVIGATION_STATE_MANUAL;
constexpr uint8_t kDisarmed = VehicleStatus::ARMING_STATE_DISARMED;
constexpr uint8_t kArmed = VehicleStatus::ARMING_STATE_ARMED;

// Nodes that stay off the shared topics (/rosout, /parameter_events).
rclcpp::NodeOptions quiet_node_options()
{
  return rclcpp::NodeOptions()
         .enable_rosout(false)
         .start_parameter_services(false)
         .start_parameter_event_publisher(false);
}

// Stands in for a registered px4_ros2 mode in start_drive_mode_auto().
struct FakeMode
{
  uint8_t id() const {return kModeId;}
};

class DriveModeAutoTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    static int test_number = 0;
    prefix_ = "/drive_mode_auto_test_" + std::to_string(getpid()) + "_" +
      std::to_string(++test_number) + "/";
    drive_status_topic_ = prefix_ + "drive_mode_status";

    // Node names of its own as well: TearDown looks the nodes up by name.
    node_suffix_ = "_" + std::to_string(getpid()) + "_" + std::to_string(test_number);

    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    px4_node_ = std::make_shared<rclcpp::Node>("fake_px4" + node_suffix_, quiet_node_options());
    executor_->add_node(px4_node_);

    const rclcpp::QoS px4_qos = rclcpp::QoS(1).best_effort();
    status_pub_ = px4_node_->create_publisher<VehicleStatus>(
      prefix_ + "fmu/out/vehicle_status_v2", px4_qos);
    flags_pub_ = px4_node_->create_publisher<FailsafeFlags>(
      prefix_ + "fmu/out/failsafe_flags", px4_qos);
    ack_pub_ = px4_node_->create_publisher<VehicleCommandAck>(
      prefix_ + "fmu/out/vehicle_command_ack_v1", px4_qos);
    // Reliable, unlike the real PX4 side: every command that leaves the code
    // under test must arrive here and be counted.
    command_sub_ = px4_node_->create_subscription<VehicleCommand>(
      prefix_ + "fmu/in/vehicle_command", rclcpp::QoS(10).reliable(),
      [this](VehicleCommand::ConstSharedPtr msg) {commands_.push_back(*msg);});
  }

  void TearDown() override
  {
    // Whatever a test did: the only command there is, is "select mode 23".
    for (const VehicleCommand & command : commands_) {
      EXPECT_EQ(command.command, VehicleCommand::VEHICLE_CMD_SET_NAV_STATE);
      EXPECT_FLOAT_EQ(command.param1, static_cast<float>(kModeId));
    }
    // And no test may publish or listen outside its own topic names.
    expectOnlyTestTopics(px4_node_);
    if (mode_node_) {
      expectOnlyTestTopics(mode_node_);
    }

    executor_.reset();
    auto_.reset();
    mode_node_.reset();
    px4_node_.reset();
  }

  // Creates the node of the mode with these parameters and starts the code
  // under test on it.
  void startAuto(
    const std::vector<rclcpp::Parameter> & parameters, uint8_t mode_id = kModeId,
    std::chrono::milliseconds status_period = 2000ms)
  {
    createModeNode(parameters);
    auto_ = std::make_unique<DriveModeAuto>(
      *mode_node_, kModeName, mode_id, options(status_period));
  }

  void createModeNode(const std::vector<rclcpp::Parameter> & parameters)
  {
    mode_node_ = std::make_shared<rclcpp::Node>(
      "mode_under_test" + node_suffix_, quiet_node_options().parameter_overrides(parameters));
    executor_->add_node(mode_node_);
  }

  DriveModeAutoOptions options(std::chrono::milliseconds status_period = 2000ms)
  {
    DriveModeAutoOptions options;
    options.topic_namespace_prefix = prefix_;
    options.status_topic = drive_status_topic_;
    options.watch_period = watch_period_;
    options.status_period = status_period;
    options.clock = [this] {return now_s_;};
    options.on_evaluated = [this](const DriveModeDecision & decision, bool on_new_status) {
        evaluations_.push_back({decision, on_new_status});
      };
    return options;
  }

  void startEnabled()
  {
    listenToDriveModeStatus();
    startAuto({rclcpp::Parameter("auto_activate", true)});
    ASSERT_TRUE(waitForPx4Topics());
  }

  // The monitor's side of the status topic, with the QoS of the design.
  void listenToDriveModeStatus()
  {
    drive_status_sub_ = px4_node_->create_subscription<std_msgs::msg::String>(
      drive_status_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {statuses_.push_back(msg->data);});
  }

  void spinFor(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_->spin_some(5ms);
      std::this_thread::sleep_for(1ms);
    }
  }

  // Spins until the condition holds. The timeout is only reached when
  // something is broken, so it can be generous for a loaded machine.
  bool waitFor(const std::function<bool()> & condition, std::chrono::seconds timeout = 20s)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      executor_->spin_some(5ms);
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(1ms);
    }
    return condition();
  }

  // The code under test and the fake PX4 have found each other.
  bool waitForPx4Topics()
  {
    return waitFor(
      [this] {
        return status_pub_->get_subscription_count() >= 1 &&
               flags_pub_->get_subscription_count() >= 1 &&
               ack_pub_->get_subscription_count() >= 1 &&
               command_sub_->get_publisher_count() >= 1;
      });
  }

  size_t statusEvaluations() const
  {
    size_t count = 0;
    for (const Evaluation & evaluation : evaluations_) {
      count += evaluation.on_new_status ? 1 : 0;
    }
    return count;
  }

  // PX4 publishes a vehicle_status. Returns what the code under test decided
  // for exactly this message.
  DriveModeDecision px4Reports(uint8_t nav_state, uint8_t arming_state = kDisarmed)
  {
    return reportOn(status_pub_, nav_state, arming_state);
  }

  DriveModeDecision reportOn(
    const rclcpp::Publisher<VehicleStatus>::SharedPtr & publisher, uint8_t nav_state,
    uint8_t arming_state)
  {
    const size_t before = statusEvaluations();
    VehicleStatus msg;
    msg.nav_state = nav_state;
    msg.arming_state = arming_state;
    publisher->publish(msg);
    const bool handled = waitFor([this, before] {return statusEvaluations() > before;});
    EXPECT_TRUE(handled) << "vehicle_status was not handled";
    if (!handled) {
      return DriveModeDecision();
    }
    for (auto it = evaluations_.rbegin(); it != evaluations_.rend(); ++it) {
      if (it->on_new_status) {
        return it->decision;
      }
    }
    return DriveModeDecision();
  }

  // Repeats the vehicle_status until the decision for it fits. For inputs
  // that arrive on another topic, whose handling cannot be seen directly.
  bool px4ReportsUntil(
    uint8_t nav_state, const std::function<bool(const DriveModeDecision &)> & fits,
    uint8_t arming_state = kDisarmed)
  {
    const auto end = std::chrono::steady_clock::now() + 20s;
    while (std::chrono::steady_clock::now() < end) {
      if (fits(px4Reports(nav_state, arming_state))) {
        return true;
      }
      if (::testing::Test::HasFailure()) {
        return false;
      }
      spinFor(5ms);
    }
    return false;
  }

  void rcReports(bool connected)
  {
    FailsafeFlags msg;
    msg.manual_control_signal_lost = !connected;
    flags_pub_->publish(msg);
  }

  void px4Answers(uint8_t result, uint32_t command, uint16_t target_component)
  {
    VehicleCommandAck msg;
    msg.command = command;
    msg.result = result;
    msg.target_system = 1;
    msg.target_component = target_component;
    ack_pub_->publish(msg);
  }

  // Commands are published inside the vehicle_status callback, so after a
  // short spin every command that was decided has arrived here.
  size_t commandsReceived()
  {
    spinFor(100ms);
    return commands_.size();
  }

  bool lastStatusContains(const std::string & text) const
  {
    return !statuses_.empty() && statuses_.back().find(text) != std::string::npos;
  }

  void expectOnlyTestTopics(const rclcpp::Node::SharedPtr & node)
  {
    const auto graph = node->get_node_graph_interface();
    try {
      for (const auto & topic :
        graph->get_publisher_names_and_types_by_node(node->get_name(), node->get_namespace()))
      {
        EXPECT_EQ(topic.first.rfind(prefix_, 0), 0u) << node->get_name() << " publishes on " <<
          topic.first;
      }
      for (const auto & topic :
        graph->get_subscriber_names_and_types_by_node(node->get_name(), node->get_namespace()))
      {
        // Every ROS node listens there for a change of use_sim_time.
        if (topic.first == "/parameter_events") {
          continue;
        }
        EXPECT_EQ(topic.first.rfind(prefix_, 0), 0u) << node->get_name() << " listens on " <<
          topic.first;
      }
    } catch (const std::exception & e) {
      ADD_FAILURE() << "could not list the topics of " << node->get_name() << ": " << e.what();
    }
  }

  struct Evaluation
  {
    DriveModeDecision decision;
    bool on_new_status;
  };

  std::string prefix_;
  std::string node_suffix_;
  std::string drive_status_topic_;
  double now_s_{1000.0};  // the made-up monotonic clock
  // Real time between two looks of the watch timer. Short, so that a gap in
  // the made-up time is noticed at once.
  std::chrono::milliseconds watch_period_{20ms};

  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Node::SharedPtr px4_node_;
  rclcpp::Node::SharedPtr mode_node_;
  std::unique_ptr<DriveModeAuto> auto_;

  rclcpp::Publisher<VehicleStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<FailsafeFlags>::SharedPtr flags_pub_;
  rclcpp::Publisher<VehicleCommandAck>::SharedPtr ack_pub_;
  rclcpp::Subscription<VehicleCommand>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr drive_status_sub_;

  std::vector<VehicleCommand> commands_;
  std::vector<std::string> statuses_;
  std::vector<Evaluation> evaluations_;
};

}  // namespace

TEST_F(DriveModeAutoTest, OffByDefaultOnlyPublishesOff)
{
  // No parameter given. The short status period shows the repeated status.
  startAuto({}, kModeId, 50ms);

  EXPECT_FALSE(mode_node_->get_parameter("auto_activate").as_bool());
  EXPECT_DOUBLE_EQ(mode_node_->get_parameter("auto_activate_retry_period_s").as_double(), 2.0);
  EXPECT_EQ(mode_node_->get_parameter("auto_activate_max_attempts").as_int(), 10);
  EXPECT_DOUBLE_EQ(
    mode_node_->get_parameter("auto_activate_slow_retry_period_s").as_double(), 10.0);

  // A subscriber that joins afterwards still gets the state: it is latched.
  listenToDriveModeStatus();
  ASSERT_TRUE(waitFor([this] {return !statuses_.empty();}));
  EXPECT_EQ(
    statuses_.back(), "mode=TestMode;nav_state=23;state=off;detail=auto_activate is false");
  EXPECT_EQ(auto_->statusText(), statuses_.back());

  // Nothing towards PX4 exists: no command publisher, no subscriptions.
  EXPECT_EQ(px4_node_->count_publishers(prefix_ + "fmu/in/vehicle_command"), 0u);
  EXPECT_EQ(px4_node_->count_subscribers(prefix_ + "fmu/out/vehicle_status_v2"), 0u);
  EXPECT_EQ(px4_node_->count_subscribers(prefix_ + "fmu/out/vehicle_status"), 0u);
  EXPECT_EQ(px4_node_->count_subscribers(prefix_ + "fmu/out/failsafe_flags"), 0u);
  EXPECT_EQ(px4_node_->count_subscribers(prefix_ + "fmu/out/vehicle_command_ack_v1"), 0u);

  // PX4 disarmed and in Hold for a long time: still nothing.
  VehicleStatus hold;
  hold.nav_state = kHold;
  hold.arming_state = kDisarmed;
  for (int i = 0; i < 10; ++i) {
    status_pub_->publish(hold);
    now_s_ += 1.0;
    spinFor(30ms);
  }
  EXPECT_EQ(commandsReceived(), 0u);
  // "off" is repeated at the status period like every other state, so that
  // rover_monitor can tell a silent mode node from one that says "off".
  EXPECT_GT(statuses_.size(), 1u);
  for (const auto & status : statuses_) {
    EXPECT_EQ(status, "mode=TestMode;nav_state=23;state=off;detail=auto_activate is false");
  }
}

TEST_F(DriveModeAutoTest, ExplicitFalseIsOffToo)
{
  listenToDriveModeStatus();
  startAuto({rclcpp::Parameter("auto_activate", false)});

  ASSERT_TRUE(waitFor([this] {return !statuses_.empty();}));
  EXPECT_TRUE(lastStatusContains("state=off"));
  EXPECT_EQ(px4_node_->count_publishers(prefix_ + "fmu/in/vehicle_command"), 0u);
}

TEST_F(DriveModeAutoTest, WaitsWhilePx4IsSilent)
{
  startEnabled();

  ASSERT_TRUE(waitFor([this] {return !statuses_.empty();}));
  EXPECT_EQ(
    statuses_.back(),
    "mode=TestMode;nav_state=23;state=waiting;detail=no vehicle_status from PX4 yet");

  // When enabled it listens on the versioned names only, as px4_ros2 does.
  EXPECT_EQ(px4_node_->count_subscribers(prefix_ + "fmu/out/vehicle_status_v2"), 1u);
  EXPECT_EQ(px4_node_->count_subscribers(prefix_ + "fmu/out/vehicle_status"), 0u);
  EXPECT_EQ(px4_node_->count_subscribers(prefix_ + "fmu/out/failsafe_flags"), 1u);
  EXPECT_EQ(px4_node_->count_subscribers(prefix_ + "fmu/out/vehicle_command_ack_v1"), 1u);
  EXPECT_EQ(px4_node_->count_subscribers(prefix_ + "fmu/out/vehicle_command_ack"), 0u);
  EXPECT_EQ(px4_node_->count_publishers(prefix_ + "fmu/in/vehicle_command"), 1u);

  for (int i = 0; i < 10; ++i) {
    now_s_ += 5.0;
    spinFor(30ms);
  }
  EXPECT_EQ(commandsReceived(), 0u);
  for (const Evaluation & evaluation : evaluations_) {
    EXPECT_EQ(evaluation.decision.state, DriveModeState::Waiting);
    EXPECT_FALSE(evaluation.decision.send);
  }
}

TEST_F(DriveModeAutoTest, SelectsItsModeFromHoldAndReportsActive)
{
  startEnabled();

  // PX4 is disarmed and in Hold: the mode is requested at once.
  DriveModeDecision decision = px4Reports(kHold);
  EXPECT_EQ(decision.state, DriveModeState::Selecting);
  EXPECT_TRUE(decision.send);
  ASSERT_TRUE(waitFor([this] {return commands_.size() == 1;}));

  // The command the Control Center's Activate button leads to.
  const VehicleCommand & command = commands_.front();
  EXPECT_EQ(command.command, VehicleCommand::VEHICLE_CMD_SET_NAV_STATE);
  EXPECT_FLOAT_EQ(command.param1, 23.0f);
  EXPECT_FLOAT_EQ(command.param2, 0.0f);
  EXPECT_FLOAT_EQ(command.param3, 0.0f);
  EXPECT_FLOAT_EQ(command.param4, 0.0f);
  EXPECT_DOUBLE_EQ(command.param5, 0.0);
  EXPECT_DOUBLE_EQ(command.param6, 0.0);
  EXPECT_FLOAT_EQ(command.param7, 0.0f);
  EXPECT_EQ(command.target_system, 1);
  EXPECT_EQ(command.target_component, 1);
  EXPECT_EQ(command.source_system, 1);
  EXPECT_EQ(command.source_component, 1);
  EXPECT_EQ(command.confirmation, 0);
  EXPECT_TRUE(command.from_external);

  ASSERT_TRUE(
    waitFor(
      [this] {
        return lastStatusContains("state=selecting");
      }));
  EXPECT_EQ(
    statuses_.back(), "mode=TestMode;nav_state=23;state=selecting;detail=attempt 1");

  // PX4 stays in Hold. No second request before the retry period is over.
  now_s_ += 1.0;
  EXPECT_FALSE(px4Reports(kHold).send);
  now_s_ += 0.875;
  EXPECT_FALSE(px4Reports(kHold).send);
  EXPECT_EQ(commandsReceived(), 1u);

  now_s_ += 0.125;  // 2.0 s after the first request
  decision = px4Reports(kHold);
  EXPECT_TRUE(decision.send);
  EXPECT_EQ(decision.detail, "attempt 2");
  ASSERT_TRUE(waitFor([this] {return commands_.size() == 2;}));

  // PX4 switches to the mode.
  now_s_ += 0.2;
  decision = px4Reports(kModeId);
  EXPECT_EQ(decision.state, DriveModeState::Active);
  EXPECT_FALSE(decision.send);
  ASSERT_TRUE(waitFor([this] {return lastStatusContains("state=active");}));
  EXPECT_EQ(
    statuses_.back(),
    "mode=TestMode;nav_state=23;state=active;detail=selected after 2 attempts");

  // And stays there, armed or not: nothing more is sent.
  for (int i = 0; i < 20; ++i) {
    now_s_ += 1.0;
    EXPECT_FALSE(px4Reports(kModeId, i % 2 == 0 ? kArmed : kDisarmed).send);
  }
  EXPECT_EQ(commandsReceived(), 2u);
}

TEST_F(DriveModeAutoTest, NeverSendsWhileArmed)
{
  startEnabled();

  // Armed in Hold and in Manual for two minutes, with and without a remote
  // control: many retry periods, and not one request.
  for (int i = 0; i < 120; ++i) {
    now_s_ += 1.0;
    if (i == 40) {
      rcReports(true);
    }
    if (i == 80) {
      rcReports(false);
    }
    const DriveModeDecision decision = px4Reports(i % 3 == 0 ? kManual : kHold, kArmed);
    EXPECT_EQ(decision.state, DriveModeState::Armed);
    EXPECT_FALSE(decision.send);
  }
  EXPECT_EQ(commandsReceived(), 0u);
  EXPECT_TRUE(lastStatusContains("state=armed"));

  // The same PX4, disarmed and in Hold: now the request goes out. This also
  // shows that the test would have seen a command above.
  now_s_ += 1.0;
  EXPECT_TRUE(px4Reports(kHold, kDisarmed).send);
  EXPECT_EQ(commandsReceived(), 1u);
}

TEST_F(DriveModeAutoTest, UnknownArmingStateCountsAsArmed)
{
  startEnabled();

  // Neither "disarmed" (1) nor "armed" (2): nothing is sent on a guess.
  for (uint8_t arming_state : {uint8_t{0}, uint8_t{3}, uint8_t{255}}) {
    now_s_ += 1.0;
    const DriveModeDecision decision = px4Reports(kHold, arming_state);
    EXPECT_EQ(decision.state, DriveModeState::Armed);
    EXPECT_FALSE(decision.send);
  }
  EXPECT_EQ(commandsReceived(), 0u);
}

TEST_F(DriveModeAutoTest, RequestsOnlyInAnswerToANewVehicleStatus)
{
  startEnabled();

  EXPECT_TRUE(px4Reports(kHold).send);
  EXPECT_EQ(commandsReceived(), 1u);

  // The retry period is over, but PX4 has not said anything new: the old
  // "disarmed and in Hold" is not acted on again.
  now_s_ += 2.0;
  spinFor(200ms);
  EXPECT_EQ(commands_.size(), 1u);

  // Silent for longer than the timeout: waiting, and still nothing sent.
  now_s_ += 0.5;
  ASSERT_TRUE(waitFor([this] {return lastStatusContains("state=waiting");}));
  EXPECT_EQ(
    statuses_.back(),
    "mode=TestMode;nav_state=23;state=waiting;detail=PX4 stopped sending vehicle_status");
  now_s_ += 60.0;
  spinFor(200ms);
  EXPECT_EQ(commands_.size(), 1u);

  // PX4 is back and in Hold: a new session, one request.
  const DriveModeDecision decision = px4Reports(kHold);
  EXPECT_TRUE(decision.send);
  EXPECT_EQ(decision.detail, "attempt 1");
  EXPECT_EQ(commandsReceived(), 2u);
}

TEST_F(DriveModeAutoTest, HoldIsLeftToAConnectedRemoteControlAfterStartup)
{
  startEnabled();

  // Startup: the mode is already active.
  EXPECT_EQ(px4Reports(kModeId).state, DriveModeState::Active);

  // The operator's remote control is on and PX4 goes to Hold.
  rcReports(true);
  ASSERT_TRUE(
    px4ReportsUntil(
      kHold, [](const DriveModeDecision & decision) {
        return decision.detail == "Hold, left to the remote control's mode switch";
      }));
  for (int i = 0; i < 30; ++i) {
    now_s_ += 1.0;
    rcReports(true);
    const DriveModeDecision decision = px4Reports(kHold);
    EXPECT_EQ(decision.state, DriveModeState::Rc);
    EXPECT_FALSE(decision.send);
  }
  EXPECT_EQ(commandsReceived(), 0u);
  EXPECT_TRUE(lastStatusContains("state=rc"));
}

TEST_F(DriveModeAutoTest, HoldWithoutARemoteControlGoesBackToTheMode)
{
  startEnabled();
  EXPECT_EQ(px4Reports(kModeId).state, DriveModeState::Active);

  // PX4 says that no remote control is connected, and falls back to Hold.
  rcReports(false);
  ASSERT_TRUE(
    px4ReportsUntil(
      kHold, [](const DriveModeDecision & decision) {
        return decision.state == DriveModeState::Selecting;
      }));
  EXPECT_EQ(commandsReceived(), 1u);
}

TEST_F(DriveModeAutoTest, UnknownRemoteControlStateIsTreatedLikeConnected)
{
  startEnabled();
  EXPECT_EQ(px4Reports(kModeId).state, DriveModeState::Active);

  // No failsafe_flags ever arrived.
  DriveModeDecision decision = px4Reports(kHold);
  EXPECT_EQ(decision.state, DriveModeState::Rc);
  EXPECT_EQ(decision.detail, "Hold, left alone while the remote control state is unknown");

  // "Not connected" is believed while failsafe_flags keep arriving ...
  rcReports(false);
  ASSERT_TRUE(
    px4ReportsUntil(
      kHold, [](const DriveModeDecision & d) {return d.state == DriveModeState::Selecting;}));
  EXPECT_EQ(px4Reports(kModeId).state, DriveModeState::Active);

  // ... and forgotten once they have stopped for longer than the timeout.
  now_s_ += 1.5;
  EXPECT_EQ(px4Reports(kModeId).state, DriveModeState::Active);
  now_s_ += 1.5;
  decision = px4Reports(kHold);
  EXPECT_EQ(decision.state, DriveModeState::Rc);
  EXPECT_FALSE(decision.send);
  EXPECT_EQ(commandsReceived(), 1u);
}

TEST_F(DriveModeAutoTest, SessionStartsOverAfterAGapInVehicleStatus)
{
  startEnabled();
  EXPECT_EQ(px4Reports(kModeId).state, DriveModeState::Active);
  rcReports(true);
  ASSERT_TRUE(
    px4ReportsUntil(
      kHold, [](const DriveModeDecision & decision) {
        return decision.detail == "Hold, left to the remote control's mode switch";
      }));

  // PX4 restarts: silence, then Hold again with the remote control still on.
  now_s_ += 5.0;
  ASSERT_TRUE(waitFor([this] {return lastStatusContains("state=waiting");}));
  rcReports(true);
  const DriveModeDecision decision = px4Reports(kHold);
  EXPECT_EQ(decision.state, DriveModeState::Selecting);
  EXPECT_TRUE(decision.send);
  EXPECT_EQ(commandsReceived(), 1u);
}

TEST_F(DriveModeAutoTest, GapNoticedOnlyByTheNextVehicleStatusStartsOverToo)
{
  // The watch timer does not look during this test, so only the message that
  // ends a gap can notice it.
  watch_period_ = std::chrono::hours(1);
  startEnabled();
  EXPECT_EQ(px4Reports(kModeId).state, DriveModeState::Active);
  rcReports(true);
  ASSERT_TRUE(
    px4ReportsUntil(
      kHold, [](const DriveModeDecision & decision) {
        return decision.detail == "Hold, left to the remote control's mode switch";
      }));

  // A pause shorter than the timeout is not a gap.
  now_s_ += 1.9;
  rcReports(true);
  DriveModeDecision decision = px4Reports(kHold);
  EXPECT_EQ(decision.state, DriveModeState::Rc);
  EXPECT_FALSE(decision.send);

  // 2.5 s of silence: PX4 may have restarted. The new session gets its mode
  // once, remote control or not.
  now_s_ += 2.5;
  rcReports(true);
  decision = px4Reports(kHold);
  EXPECT_EQ(decision.state, DriveModeState::Selecting);
  EXPECT_TRUE(decision.send);
  EXPECT_EQ(decision.detail, "attempt 1");
  EXPECT_EQ(commandsReceived(), 1u);

  // The gap itself was evaluated, as "waiting", just before that message.
  ASSERT_GE(evaluations_.size(), 2u);
  const Evaluation & gap = evaluations_[evaluations_.size() - 2];
  EXPECT_FALSE(gap.on_new_status);
  EXPECT_EQ(gap.decision.state, DriveModeState::Waiting);
  EXPECT_FALSE(gap.decision.send);
}

TEST_F(DriveModeAutoTest, ForeignModeFirstLeavesALaterHoldToTheRemoteControl)
{
  startEnabled();
  rcReports(true);

  // PX4 starts in Manual, as the remote control's mode switch says, and is
  // put into Hold later. Startup was done by the Manual, so the Hold is the
  // operator's.
  EXPECT_EQ(px4Reports(kManual).state, DriveModeState::Operator);
  ASSERT_TRUE(
    px4ReportsUntil(
      kHold, [](const DriveModeDecision & decision) {
        return decision.detail == "Hold, left to the remote control's mode switch";
      }));
  for (int i = 0; i < 30; ++i) {
    now_s_ += 1.0;
    rcReports(true);
    const DriveModeDecision decision = px4Reports(kHold);
    EXPECT_EQ(decision.state, DriveModeState::Rc);
    EXPECT_FALSE(decision.send);
  }
  EXPECT_EQ(commandsReceived(), 0u);
}

TEST_F(DriveModeAutoTest, ForeignModeIsLeftAlone)
{
  startEnabled();

  for (int i = 0; i < 30; ++i) {
    now_s_ += 1.0;
    const DriveModeDecision decision = px4Reports(kManual);
    EXPECT_EQ(decision.state, DriveModeState::Operator);
    EXPECT_FALSE(decision.send);
  }
  EXPECT_EQ(commandsReceived(), 0u);
  ASSERT_TRUE(waitFor([this] {return lastStatusContains("state=operator");}));
  EXPECT_EQ(
    statuses_.back(),
    "mode=TestMode;nav_state=23;state=operator;"
    "detail=PX4 is in Manual (nav_state 0), chosen elsewhere");
}

TEST_F(DriveModeAutoTest, FailedAfterMaxAttemptsThenSlowRetries)
{
  listenToDriveModeStatus();
  startAuto(
    {rclcpp::Parameter("auto_activate", true),
      rclcpp::Parameter("auto_activate_retry_period_s", 1.0),
      rclcpp::Parameter("auto_activate_max_attempts", 3),
      rclcpp::Parameter("auto_activate_slow_retry_period_s", 4.0)});
  ASSERT_TRUE(waitForPx4Topics());

  // PX4 never leaves Hold. One status every 0.5 s for 15 s.
  std::vector<double> sent_at;
  for (int step = 0; step <= 30; ++step) {
    const double t = step * 0.5;
    const DriveModeDecision decision = px4Reports(kHold);
    if (decision.send) {
      sent_at.push_back(t);
    }
    EXPECT_EQ(decision.state, t < 3.0 ? DriveModeState::Selecting : DriveModeState::Failed)
      << "t = " << t;
    now_s_ += 0.5;
  }
  EXPECT_EQ(sent_at, (std::vector<double>{0.0, 1.0, 2.0, 6.0, 10.0, 14.0}));
  EXPECT_EQ(commandsReceived(), 6u);
  ASSERT_TRUE(waitFor([this] {return lastStatusContains("state=failed");}));
  EXPECT_EQ(
    statuses_.back(),
    "mode=TestMode;nav_state=23;state=failed;detail=attempt 6, no effect, retrying every 4 s");
}

TEST_F(DriveModeAutoTest, RejectingAckShowsInTheStatus)
{
  startEnabled();
  EXPECT_TRUE(px4Reports(kHold).send);
  ASSERT_TRUE(waitFor([this] {return commands_.size() == 1;}));

  // Acks that are not ours: another command, another receiver.
  px4Answers(
    VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED,
    VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1);
  px4Answers(
    VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED,
    VehicleCommand::VEHICLE_CMD_SET_NAV_STATE, 190);
  spinFor(100ms);
  EXPECT_EQ(px4Reports(kHold).detail, "attempt 1");

  // PX4 refuses our command.
  px4Answers(
    VehicleCommandAck::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED,
    VehicleCommand::VEHICLE_CMD_SET_NAV_STATE, 1);
  ASSERT_TRUE(
    px4ReportsUntil(
      kHold, [](const DriveModeDecision & decision) {
        return decision.detail == "attempt 1, PX4 answered: temporarily rejected";
      }));
  ASSERT_TRUE(waitFor([this] {return lastStatusContains("temporarily rejected");}));
  EXPECT_EQ(
    statuses_.back(),
    "mode=TestMode;nav_state=23;state=selecting;"
    "detail=attempt 1, PX4 answered: temporarily rejected");
  EXPECT_EQ(commandsReceived(), 1u);
}

TEST_F(DriveModeAutoTest, StatusIsRepeatedEveryStatusPeriod)
{
  listenToDriveModeStatus();
  startAuto({rclcpp::Parameter("auto_activate", true)}, kModeId, 50ms);

  ASSERT_TRUE(waitFor([this] {return statuses_.size() >= 5;}));
  for (const std::string & status : statuses_) {
    EXPECT_EQ(
      status, "mode=TestMode;nav_state=23;state=waiting;detail=no vehicle_status from PX4 yet");
  }
}

TEST_F(DriveModeAutoTest, LateSubscriberGetsTheCurrentState)
{
  startAuto({rclcpp::Parameter("auto_activate", true)});
  ASSERT_TRUE(waitForPx4Topics());
  EXPECT_EQ(px4Reports(kManual).state, DriveModeState::Operator);

  // The monitor starts after the last change and long before the next
  // periodic message.
  listenToDriveModeStatus();
  ASSERT_TRUE(waitFor([this] {return !statuses_.empty();}));
  EXPECT_TRUE(lastStatusContains("state=operator"));
}

TEST_F(DriveModeAutoTest, PlainVehicleStatusTopicIsNotListenedTo)
{
  startEnabled();

  // A PX4 without the version suffix sends a message of another layout, in
  // which "disarmed and in Hold" cannot be trusted. Nothing is decided on it.
  auto plain_status_pub = px4_node_->create_publisher<VehicleStatus>(
    prefix_ + "fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
  VehicleStatus hold;
  hold.nav_state = kHold;
  hold.arming_state = kDisarmed;
  for (int i = 0; i < 10; ++i) {
    now_s_ += 1.0;
    plain_status_pub->publish(hold);
    spinFor(30ms);
  }
  EXPECT_EQ(plain_status_pub->get_subscription_count(), 0u);
  EXPECT_EQ(statusEvaluations(), 0u);
  EXPECT_EQ(commandsReceived(), 0u);

  // The same message under the versioned name is acted on, which shows that
  // the test would have seen a command above.
  EXPECT_TRUE(px4Reports(kHold).send);
  EXPECT_EQ(commandsReceived(), 1u);
}

TEST_F(DriveModeAutoTest, ModeIdThatIsNotExternalIsNeverRequested)
{
  listenToDriveModeStatus();
  startAuto({rclcpp::Parameter("auto_activate", true)}, kHold);  // a wrong id: 4
  ASSERT_TRUE(waitForPx4Topics());

  for (int i = 0; i < 30; ++i) {
    now_s_ += 1.0;
    const DriveModeDecision decision = px4Reports(kHold);
    EXPECT_EQ(decision.state, DriveModeState::Failed);
    EXPECT_FALSE(decision.send);
  }
  EXPECT_EQ(commandsReceived(), 0u);
}

TEST_F(DriveModeAutoTest, OutOfRangeParametersFallBackToTheDefaults)
{
  listenToDriveModeStatus();
  startAuto(
    {rclcpp::Parameter("auto_activate", true),
      rclcpp::Parameter("auto_activate_retry_period_s", 0.0),
      rclcpp::Parameter("auto_activate_max_attempts", -5),
      rclcpp::Parameter("auto_activate_slow_retry_period_s", -1.0)});
  ASSERT_TRUE(waitForPx4Topics());

  // A retry period of zero must not turn into a request per status message.
  EXPECT_TRUE(px4Reports(kHold).send);
  for (int i = 0; i < 15; ++i) {
    now_s_ += 0.125;
    EXPECT_FALSE(px4Reports(kHold).send);
  }
  now_s_ += 0.125;  // 2.0 s, the default
  EXPECT_TRUE(px4Reports(kHold).send);
  EXPECT_EQ(commandsReceived(), 2u);
}

TEST_F(DriveModeAutoTest, StartHelperWorksLikeTheConstructor)
{
  listenToDriveModeStatus();
  createModeNode({});

  FakeMode mode;
  const auto started = px4_bringup::start_drive_mode_auto(mode_node_, kModeName, mode, options());
  ASSERT_NE(started, nullptr);
  ASSERT_TRUE(waitFor([this] {return !statuses_.empty();}));
  EXPECT_EQ(
    statuses_.back(), "mode=TestMode;nav_state=23;state=off;detail=auto_activate is false");
}

TEST_F(DriveModeAutoTest, StartHelperSurvivesAParameterOfTheWrongType)
{
  // auto_activate as text: declaring it as bool throws inside the constructor.
  createModeNode({rclcpp::Parameter("auto_activate", "yes")});

  FakeMode mode;
  std::shared_ptr<DriveModeAuto> started;
  EXPECT_NO_THROW(
    started = px4_bringup::start_drive_mode_auto(mode_node_, kModeName, mode, options()));
  EXPECT_EQ(started, nullptr);

  // The node goes on, and nothing of the automatic selection is left behind.
  spinFor(100ms);
  EXPECT_EQ(px4_node_->count_publishers(prefix_ + "fmu/in/vehicle_command"), 0u);
  EXPECT_EQ(px4_node_->count_publishers(drive_status_topic_), 0u);
}
