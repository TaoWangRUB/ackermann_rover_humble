// The lane goal behaviour tree nodes, loaded from their plugin library:
//  - CoursePositionConfirmed alone in a tree with fake course_localizer statuses on a topic of
//    the test's own: confirmed -> SUCCESS; unconfirmed, unknown, stale, a status that waited in
//    the queue, never received -> FAILURE with code and reason on the blackboard; a marker-only
//    status (no position) follows its state;
//  - EndPathAtGoal alone: goal in another frame through the TF buffer, the path published on its
//    topic; no transform -> the route's path unchanged;
//  - HoldGoalInFrame alone: the goal converted at its own stamp while the transform moves, the
//    same pose for the same goal after the buffer has lost that time, a new goal converted again,
//    no transform -> the goal passed on and converted at a later tick; always the frame given and
//    a zero stamp once converted;
//  - the package's two lane trees (behavior_trees/navigate_to_pose_on_lanes_*.xml) with Nav2's
//    control nodes and conditions and stand-ins for its action nodes (ComputeRoute, FollowPath,
//    the recoveries): a goal without a confirmed position fails at the first tick with nothing
//    else started; a drive (FollowPath running) and a running recovery are halted when the
//    position stops being confirmed; FollowPath gets the path ending at the goal; the route gets
//    the goal in the course frame with a zero stamp, and on a retry the identical pose although
//    the course placement moved; no recovery clears a costmap; the result's code and message as
//    bt_navigator and the navigator take them from the blackboard.
#include <gtest/gtest.h>
#include <unistd.h>

#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"

#include "ackermann_nav2_bringup/course_position_status.hpp"
#include "ackermann_nav2_bringup/navigate_to_pose_with_error_msg.hpp"

using BT::NodeStatus;
using namespace std::chrono_literals;

namespace
{

const char * kConfirmed =
  "state=initialised;markers_used=0;ids=;seen=;unknown=;rejected=;rms_m=0.000;max_error_m=0.000;"
  "baseline_m=0.00;x=-3.5;y=0.9;yaw_deg=-20.0;lane=on;position=confirmed;source=place;"
  "sigma_along_m=0.101;sigma_across_m=0.002;sigma_yaw_deg=0.09;support_share=1.00/20;"
  "lane_same_view=12;detail=lines confirm the place";
const char * kUnconfirmed =
  "state=not_initialised;markers_used=0;ids=;seen=;unknown=;rejected=;rms_m=0.000;"
  "max_error_m=0.000;baseline_m=0.00;x=-3.5;y=0.9;yaw_deg=-20.0;lane=on;position=unconfirmed;"
  "source=initial_pose;sigma_along_m=0.100;sigma_across_m=0.100;sigma_yaw_deg=10.00;"
  "support_share=;lane_same_view=0;detail=prior from an initial pose";
const char * kUnknown =
  "state=not_initialised;markers_used=0;ids=;seen=;unknown=;rejected=;rms_m=0.000;"
  "max_error_m=0.000;baseline_m=0.00;lane=on;position=unknown;source=none;sigma_along_m=;"
  "sigma_across_m=;sigma_yaw_deg=;support_share=;lane_same_view=0;detail=no lane pose for 20 s";
const char * kMarkersInitialised =
  "state=initialised;markers_used=2;ids=1,2;seen=1,2;unknown=;rejected=;rms_m=0.004;"
  "max_error_m=0.005;baseline_m=0.90;x=0.5;y=-0.2;yaw_deg=10.00;detail=fit valid";
const char * kMarkersNotInitialised =
  "state=not_initialised;markers_used=0;ids=;seen=1;unknown=;rejected=;rms_m=0.000;"
  "max_error_m=0.000;baseline_m=0.00;detail=fewer than 2 markers";

const std::vector<std::string> kErrorCodeNames{
  "compute_path_error_code", "follow_path_error_code", "course_position_error_code"};

/// The crossing lane of the hall (x 1.2 in the course frame, north), as the route server sends
/// it: 5 cm poses up to the node at y = +0.1222 (route graph node 64).
nav_msgs::msg::Path crossRoute(const std::string & frame)
{
  nav_msgs::msg::Path p;
  p.header.frame_id = frame;
  for (double y = -1.1; y < 0.1222 - 1e-9; y += 0.05) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = frame;
    ps.pose.position.x = 1.2;
    ps.pose.position.y = y;
    ps.pose.orientation.z = std::sin(M_PI / 4);
    ps.pose.orientation.w = std::cos(M_PI / 4);
    p.poses.push_back(ps);
  }
  auto last = p.poses.back();
  last.pose.position.y = 0.1222;
  p.poses.push_back(last);
  return p;
}

/// course -> map: map's origin at course (1.0, -0.5), turned 30 degrees.
constexpr double kMapX = 1.0;
constexpr double kMapY = -0.5;
constexpr double kMapYaw = 30.0 * M_PI / 180.0;

geometry_msgs::msg::PoseStamped goalInMap(double cx, double cy)
{
  // course point -> map: R(-yaw) * (p - t)
  const double dx = cx - kMapX;
  const double dy = cy - kMapY;
  geometry_msgs::msg::PoseStamped g;
  g.header.frame_id = "map";
  g.pose.position.x = std::cos(kMapYaw) * dx + std::sin(kMapYaw) * dy;
  g.pose.position.y = -std::sin(kMapYaw) * dx + std::cos(kMapYaw) * dy;
  g.pose.orientation.w = 1.0;
  return g;
}

struct Calls
{
  int starts{0};
  int running_ticks{0};
  int halts{0};
};

/// A stand-in for one of Nav2's action nodes: counts its starts, ticks and halts; on_start
/// decides what it returns (and may set outputs), RUNNING while started.
class StandIn : public BT::StatefulActionNode
{
public:
  StandIn(
    const std::string & name, const BT::NodeConfig & config, Calls * calls,
    std::function<NodeStatus(StandIn &)> on_start, std::function<NodeStatus(StandIn &)> on_running)
  : BT::StatefulActionNode(name, config), calls_(calls), on_start_(std::move(on_start)),
    on_running_(std::move(on_running)) {}

  NodeStatus onStart() override
  {
    ++calls_->starts;
    return on_start_ ? on_start_(*this) : NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    ++calls_->running_ticks;
    return on_running_ ? on_running_(*this) : NodeStatus::RUNNING;
  }
  void onHalted() override {++calls_->halts;}

private:
  Calls * calls_;
  std::function<NodeStatus(StandIn &)> on_start_;
  std::function<NodeStatus(StandIn &)> on_running_;
};

/// rclcpp once for all test suites of this file.
class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
[[maybe_unused]] ::testing::Environment * const kRclcpp =
  ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

class LaneGoalBt : public ::testing::Test
{
protected:
  void SetUp() override
  {
    id_ = std::to_string(getpid()) + "_" +
      ::testing::UnitTest::GetInstance()->current_test_info()->name();
    for (auto & c : id_) {
      if (!std::isalnum(static_cast<unsigned char>(c))) {
        c = '_';
      }
    }
    node_ = std::make_shared<rclcpp::Node>("lane_goal_bt_test_" + id_);
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_->setUsingDedicatedThread(true);
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "course";
    t.child_frame_id = "map";
    t.transform.translation.x = kMapX;
    t.transform.translation.y = kMapY;
    t.transform.rotation.z = std::sin(kMapYaw / 2);
    t.transform.rotation.w = std::cos(kMapYaw / 2);
    tf_->setTransform(t, "test", true);
    bb_ = BT::Blackboard::create();
    bb_->set<rclcpp::Node::SharedPtr>("node", node_);
    bb_->set<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer", tf_);
    factory_.registerFromPlugin(LANE_GOAL_BT_NODES_LIB);
    status_topic_ = "/test_course_status_" + id_;
    status_pub_ = node_->create_publisher<std_msgs::msg::String>(
      status_topic_, rclcpp::QoS(1).reliable().transient_local());
  }

  void TearDown() override
  {
    tree_.reset();
    status_pub_.reset();
    node_.reset();
  }

  void publish(const char * text)
  {
    std_msgs::msg::String m;
    m.data = text;
    status_pub_->publish(m);
  }

  /// Ticks until the tree returns want (or timeout); returns the last status.
  NodeStatus tickUntil(NodeStatus want, double timeout_s = 3.0)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    NodeStatus s = NodeStatus::IDLE;
    while (std::chrono::steady_clock::now() < end) {
      s = tree_->tickExactlyOnce();
      if (s == want) {
        return s;
      }
      std::this_thread::sleep_for(20ms);
    }
    return s;
  }

  void createConditionTree(double max_age_s)
  {
    const std::string xml =
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"T\"><CoursePositionConfirmed status_topic=\"" +
      status_topic_ + "\" max_age_s=\"" + std::to_string(max_age_s) +
      "\" error_code_id=\"{course_position_error_code}\" error_msg=\"{course_position_error_msg}\"/>"
      "</BehaviorTree></root>";
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb_));
  }

  uint16_t code() const {return bb_->get<uint16_t>("course_position_error_code");}
  std::string msg() const {return bb_->get<std::string>("course_position_error_msg");}

  /// Nav2's control nodes and conditions of the lane trees, and stand-ins for its action nodes.
  void registerLaneTreeNodes()
  {
    for (const char * lib : {"libnav2_recovery_node_bt_node.so", "libnav2_pipeline_sequence_bt_node.so",
        "libnav2_goal_updated_controller_bt_node.so", "libnav2_goal_updated_condition_bt_node.so",
        "libnav2_round_robin_node_bt_node.so", "libnav2_are_error_codes_active_condition_bt_node.so",
        "libnav2_would_a_controller_recovery_help_condition_bt_node.so"})
    {
      factory_.registerFromPlugin(lib);
    }
    auto add = [this](const std::string & id, const BT::PortsList & ports, Calls * calls,
        std::function<NodeStatus(StandIn &)> on_start, std::function<NodeStatus(StandIn &)> on_running) {
        BT::TreeNodeManifest m;
        m.type = BT::NodeType::ACTION;
        m.registration_ID = id;
        m.ports = ports;
        factory_.registerBuilder(m,
          [calls, on_start, on_running](const std::string & name, const BT::NodeConfig & config) {
            return std::make_unique<StandIn>(name, config, calls, on_start, on_running);
          });
      };
    add("ControllerSelector", {BT::OutputPort<std::string>("selected_controller"),
        BT::InputPort<std::string>("default_controller"), BT::InputPort<std::string>("topic_name")},
      &selector_, [](StandIn & n) {
        n.setOutput("selected_controller", n.getInput<std::string>("default_controller").value());
        return NodeStatus::SUCCESS;
      }, nullptr);
    add("ComputeRoute", {BT::InputPort<bool>("use_poses"),
        BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
        BT::OutputPort<nav_msgs::msg::Path>("path"), BT::OutputPort("route"),
        BT::OutputPort<uint16_t>("error_code_id")},
      &route_, [this](StandIn & n) {
        routed_goals_.push_back(n.getInput<geometry_msgs::msg::PoseStamped>("goal").value());
        n.setOutput("path", crossRoute("course"));
        n.setOutput("error_code_id", static_cast<uint16_t>(0));
        return NodeStatus::SUCCESS;
      }, nullptr);
    add("FollowPath", {BT::InputPort<nav_msgs::msg::Path>("path"),
        BT::InputPort<std::string>("controller_id"), BT::InputPort<std::string>("goal_checker_id"),
        BT::OutputPort<uint16_t>("error_code_id")},
      &follow_, [this](StandIn & n) {
        followed_ = n.getInput<nav_msgs::msg::Path>("path").value();
        return followStep(n);
      }, [this](StandIn & n) {return followStep(n);});
    add("ClearEntireCostmap", {BT::InputPort<std::string>("service_name")}, &clear_,
      [](StandIn &) {return NodeStatus::SUCCESS;}, nullptr);
    add("Wait", {BT::InputPort<double>("wait_duration")}, &wait_,
      [this](StandIn &) {return wait_result_;}, nullptr);
    add("BackUp", {BT::InputPort<double>("backup_dist"), BT::InputPort<double>("backup_speed"),
        BT::OutputPort<uint16_t>("error_code_id")}, &backup_, nullptr, nullptr);
  }

  NodeStatus followStep(StandIn & n)
  {
    if (follow_fail_left_ > 0) {
      --follow_fail_left_;
      n.setOutput("error_code_id", follow_fail_code_);   // 105: failed to make progress
      return NodeStatus::FAILURE;
    }
    return NodeStatus::RUNNING;
  }

  /// The package's lane tree with the guard listening on the test's status topic.
  void createLaneTree(const std::string & file)
  {
    std::ifstream in(std::string(TREE_DIR) + "/" + file);
    ASSERT_TRUE(in.good()) << file;
    std::string xml((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const std::string from = "status_topic=\"/course_localizer/status\"";
    const auto at = xml.find(from);
    ASSERT_NE(at, std::string::npos);
    xml.replace(at, from.size(), "status_topic=\"" + status_topic_ + "\"");
    bb_->set<geometry_msgs::msg::PoseStamped>("goal", goalInMap(1.2, 0.0));
    // As NavigateToPoseWithErrorMsg puts its route_frame parameter on the blackboard.
    bb_->set<std::string>("route_frame", "course");
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb_));
  }

  int recoveries() const {return clear_.starts + wait_.starts + backup_.starts;}

  std::string id_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  BT::Blackboard::Ptr bb_;
  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<BT::Tree> tree_;
  std::string status_topic_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  Calls selector_, route_, follow_, clear_, wait_, backup_;
  int follow_fail_left_{0};
  uint16_t follow_fail_code_{105};
  NodeStatus wait_result_{NodeStatus::RUNNING};
  nav_msgs::msg::Path followed_;
  std::vector<geometry_msgs::msg::PoseStamped> routed_goals_;
};

/// A transform course -> drift (drift's origin at course (x, y), not turned) at time t_s.
geometry_msgs::msg::TransformStamped driftAt(double t_s, double x, double y)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = "course";
  t.header.stamp = rclcpp::Time(static_cast<int64_t>(t_s * 1e9), RCL_ROS_TIME);
  t.child_frame_id = "drift";
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.rotation.w = 1.0;
  return t;
}

geometry_msgs::msg::PoseStamped goalIn(const std::string & frame, double t_s, double x, double y)
{
  geometry_msgs::msg::PoseStamped g;
  g.header.frame_id = frame;
  g.header.stamp = rclcpp::Time(static_cast<int64_t>(t_s * 1e9), RCL_ROS_TIME);
  g.pose.position.x = x;
  g.pose.position.y = y;
  g.pose.orientation.w = 1.0;
  return g;
}

bool zeroStamp(const geometry_msgs::msg::PoseStamped & p)
{
  return p.header.stamp.sec == 0 && p.header.stamp.nanosec == 0;
}

class HoldGoal : public LaneGoalBt
{
protected:
  void SetUp() override
  {
    LaneGoalBt::SetUp();
    const std::string xml =
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"T\"><HoldGoalInFrame input_goal=\"{goal}\" "
      "frame=\"course\" output_goal=\"{route_goal}\"/></BehaviorTree></root>";
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb_));
  }

  /// Ticks once with this goal; the node's output.
  geometry_msgs::msg::PoseStamped held(const geometry_msgs::msg::PoseStamped & goal)
  {
    bb_->set<geometry_msgs::msg::PoseStamped>("goal", goal);
    EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::SUCCESS);
    return bb_->get<geometry_msgs::msg::PoseStamped>("route_goal");
  }
};

}  // namespace

TEST_F(LaneGoalBt, NeverReceivedIsRefused)
{
  createConditionTree(3.0);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionNoStatus);
  EXPECT_NE(msg().find("no course position status on " + status_topic_ + " (none received in"),
    std::string::npos) << msg();
}

TEST_F(LaneGoalBt, ConfirmedUnconfirmedUnknown)
{
  createConditionTree(3.0);
  publish(kConfirmed);
  EXPECT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS);
  publish(kUnconfirmed);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionUnconfirmed);
  EXPECT_EQ(msg(), "course position unconfirmed: prior from an initial pose");
  publish(kUnknown);
  const auto end = std::chrono::steady_clock::now() + 3s;
  while (code() != ackermann_nav2_bringup::kCoursePositionUnknown && std::chrono::steady_clock::now() < end) {
    tree_->tickExactlyOnce();
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionUnknown);
  EXPECT_EQ(msg(), "course position unknown: no lane pose for 20 s");
  publish(kConfirmed);
  EXPECT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS);
}

TEST_F(LaneGoalBt, StaleStatusIsRefused)
{
  createConditionTree(0.5);
  publish(kConfirmed);
  ASSERT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS);
  std::this_thread::sleep_for(800ms);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionNoStatus);
  EXPECT_EQ(msg().rfind("no course position status for ", 0), 0u) << msg();
}

TEST_F(LaneGoalBt, AStatusThatWaitedInTheQueueIsNotNew)
{
  // Published 0.8 s before the first tick: its age is from its source time, not from the tick
  // that takes it from the queue.
  createConditionTree(0.5);
  publish(kConfirmed);
  std::this_thread::sleep_for(800ms);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionNoStatus);
  EXPECT_EQ(msg().rfind("no course position status for ", 0), 0u) << msg();
}

TEST_F(LaneGoalBt, MarkerOnlyStatusFollowsTheState)
{
  createConditionTree(3.0);
  publish(kMarkersInitialised);
  EXPECT_EQ(tickUntil(NodeStatus::SUCCESS), NodeStatus::SUCCESS);
  publish(kMarkersNotInitialised);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(code(), ackermann_nav2_bringup::kCoursePositionUnknown);
  EXPECT_EQ(msg(), "course position unknown: fewer than 2 markers");
}

TEST_F(LaneGoalBt, EndPathAtGoalTransformsTheGoalAndPublishesThePath)
{
  nav_msgs::msg::Path published;
  int n_published = 0;
  const std::string topic = "/test_lane_plan_" + id_;
  auto sub = node_->create_subscription<nav_msgs::msg::Path>(topic, rclcpp::QoS(1).reliable(),
      [&](nav_msgs::msg::Path::ConstSharedPtr m) {published = *m; ++n_published;});
  const std::string xml =
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"T\"><EndPathAtGoal input_path=\"{route_path}\" "
    "goal=\"{goal}\" output_path=\"{path}\" topic_name=\"" + topic + "\"/></BehaviorTree></root>";
  tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb_));
  std::this_thread::sleep_for(300ms);   // discovery
  bb_->set<nav_msgs::msg::Path>("route_path", crossRoute("course"));
  bb_->set<geometry_msgs::msg::PoseStamped>("goal", goalInMap(1.2, 0.02));
  ASSERT_EQ(tree_->tickExactlyOnce(), NodeStatus::SUCCESS);
  const auto out = bb_->get<nav_msgs::msg::Path>("path");
  ASSERT_GE(out.poses.size(), 2u);
  EXPECT_EQ(out.header.frame_id, "course");
  EXPECT_NEAR(out.poses.back().pose.position.x, 1.2, 1e-6);
  EXPECT_NEAR(out.poses.back().pose.position.y, 0.02, 1e-6);
  EXPECT_NEAR(2.0 * std::atan2(out.poses.back().pose.orientation.z, out.poses.back().pose.orientation.w),
    M_PI / 2, 1e-6);
  auto exec = rclcpp::executors::SingleThreadedExecutor();
  exec.add_node(node_);
  const auto end = std::chrono::steady_clock::now() + 3s;
  while (n_published == 0 && std::chrono::steady_clock::now() < end) {
    exec.spin_some(20ms);
  }
  exec.remove_node(node_);
  ASSERT_EQ(n_published, 1);
  EXPECT_EQ(published.poses.size(), out.poses.size());
  EXPECT_NEAR(published.poses.back().pose.position.y, 0.02, 1e-6);

  // A goal in a frame TF does not know: the route's path as it is, still SUCCESS.
  auto unknown = goalInMap(1.2, 0.02);
  unknown.header.frame_id = "nowhere";
  bb_->set<geometry_msgs::msg::PoseStamped>("goal", unknown);
  ASSERT_EQ(tree_->tickExactlyOnce(), NodeStatus::SUCCESS);
  const auto same = bb_->get<nav_msgs::msg::Path>("path");
  ASSERT_EQ(same.poses.size(), crossRoute("course").poses.size());
  EXPECT_NEAR(same.poses.back().pose.position.y, 0.1222, 1e-9);
}

TEST_F(LaneGoalBt, ErrorMessageFromTheBlackboard)
{
  BT::Blackboard::Ptr bb = BT::Blackboard::create();
  bb->set<uint16_t>("compute_path_error_code", 0);
  bb->set<uint16_t>("follow_path_error_code", 105);
  bb->set<uint16_t>("course_position_error_code", 91);
  bb->set<std::string>("course_position_error_msg", "course position unconfirmed: x");
  using ackermann_nav2_bringup::errorMsgFromBlackboard;
  EXPECT_EQ(errorMsgFromBlackboard(*bb, kErrorCodeNames, 91), "course position unconfirmed: x");
  EXPECT_EQ(errorMsgFromBlackboard(*bb, kErrorCodeNames, 105), "");   // no message for it
  EXPECT_EQ(errorMsgFromBlackboard(*bb, kErrorCodeNames, 0), "");
  EXPECT_EQ(errorMsgFromBlackboard(*bb, {"follow_path_error_code"}, 91), "");
  ackermann_nav2_bringup::clearErrorMsgs(*bb, kErrorCodeNames);
  EXPECT_EQ(bb->get<std::string>("course_position_error_msg"), "");
  EXPECT_FALSE(bb->getEntry("follow_path_error_msg"));   // not created by clearing
}

TEST_F(HoldGoal, ConvertsAtTheGoalsStampWhileTheTransformMoves)
{
  // The course placement moved by 0.4 m between 10 s and 11 s; the goal was given at 10 s.
  tf_->setTransform(driftAt(10.0, 1.0, 2.0), "test", false);
  tf_->setTransform(driftAt(11.0, 1.4, 2.0), "test", false);
  const auto out = held(goalIn("drift", 10.0, 0.5, 0.0));
  EXPECT_EQ(out.header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(out));
  EXPECT_NEAR(out.pose.position.x, 1.5, 1e-9);   // not 1.9 (the latest transform)
  EXPECT_NEAR(out.pose.position.y, 2.0, 1e-9);
}

TEST_F(HoldGoal, SameGoalSameOutputAfterTheBufferLostItsTime)
{
  tf_->setTransform(driftAt(10.0, 1.0, 2.0), "test", false);
  const auto goal = goalIn("drift", 10.0, 0.5, 0.0);
  const auto first = held(goal);
  // Minutes later: the buffer no longer holds 10 s, and the placement has moved.
  tf_->clear();
  tf_->setTransform(driftAt(200.0, 1.7, 2.3), "test", false);
  for (int i = 0; i < 3; ++i) {
    const auto again = held(goal);
    EXPECT_EQ(again, first);
  }
  EXPECT_NEAR(first.pose.position.x, 1.5, 1e-9);
  EXPECT_NEAR(first.pose.position.y, 2.0, 1e-9);
}

TEST_F(HoldGoal, NewGoalIsConvertedAgain)
{
  tf_->setTransform(driftAt(10.0, 1.0, 2.0), "test", false);
  const auto first = held(goalIn("drift", 10.0, 0.5, 0.0));
  tf_->setTransform(driftAt(20.0, 1.7, 2.3), "test", false);
  // The same point given again later is a new goal.
  const auto second = held(goalIn("drift", 20.0, 0.5, 0.0));
  EXPECT_EQ(second.header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(second));
  EXPECT_NEAR(second.pose.position.x, 2.2, 1e-9);
  EXPECT_NEAR(second.pose.position.y, 2.3, 1e-9);
  EXPECT_NE(second, first);
  // A goal whose time is no longer in the buffer: the latest transform.
  tf_->clear();
  tf_->setTransform(driftAt(300.0, 0.0, 1.0), "test", false);
  const auto third = held(goalIn("drift", 20.0, 0.5, 0.1));
  EXPECT_NEAR(third.pose.position.x, 0.5, 1e-9);
  EXPECT_NEAR(third.pose.position.y, 1.1, 1e-9);
  // A goal already in the frame: as it is, with a zero stamp.
  const auto in_course = held(goalIn("course", 300.0, -1.0, -2.2));
  EXPECT_EQ(in_course.header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(in_course));
  EXPECT_DOUBLE_EQ(in_course.pose.position.x, -1.0);
  EXPECT_DOUBLE_EQ(in_course.pose.position.y, -2.2);
}

TEST_F(HoldGoal, WithoutTransformTheGoalPassesAndIsConvertedLater)
{
  const auto goal = goalIn("drift", 10.0, 0.5, 0.0);
  const auto passed = held(goal);   // no transform course -> drift at all
  EXPECT_EQ(passed, goal);
  tf_->setTransform(driftAt(10.0, 1.0, 2.0), "test", false);
  const auto converted = held(goal);
  EXPECT_EQ(converted.header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(converted));
  EXPECT_NEAR(converted.pose.position.x, 1.5, 1e-9);
  EXPECT_NEAR(converted.pose.position.y, 2.0, 1e-9);
}

class LaneTree : public LaneGoalBt, public ::testing::WithParamInterface<std::string>
{
protected:
  void SetUp() override
  {
    LaneGoalBt::SetUp();
    registerLaneTreeNodes();
  }

  /// bt_navigator's result code: the lowest non-zero code of error_code_names.
  int resultCode() const
  {
    int best = 0;
    for (const auto & n : kErrorCodeNames) {
      int v = 0;
      if (bb_->get<int>(n, v) && v != 0 && (best == 0 || v < best)) {
        best = v;
      }
    }
    return best;
  }
};

TEST_P(LaneTree, GoalWithoutConfirmedPositionIsRefusedAtOnce)
{
  createLaneTree(GetParam());
  publish(kUnconfirmed);
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(route_.starts, 0);
  EXPECT_EQ(follow_.starts, 0);
  EXPECT_EQ(recoveries(), 0);
  EXPECT_EQ(resultCode(), ackermann_nav2_bringup::kCoursePositionUnconfirmed);
  EXPECT_EQ(ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode()),
    "course position unconfirmed: prior from an initial pose");
}

TEST_P(LaneTree, DriveIsHaltedWhenThePositionIsNoLongerConfirmed)
{
  createLaneTree(GetParam());
  publish(kConfirmed);
  std::this_thread::sleep_for(300ms);
  ASSERT_EQ(tickUntil(NodeStatus::RUNNING), NodeStatus::RUNNING);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::RUNNING);
  }
  EXPECT_EQ(route_.starts, 1);   // once per goal
  // The route gets the goal in its own frame, with a zero stamp.
  ASSERT_EQ(routed_goals_.size(), 1u);
  EXPECT_EQ(routed_goals_[0].header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(routed_goals_[0]));
  EXPECT_NEAR(routed_goals_[0].pose.position.x, 1.2, 1e-9);
  EXPECT_NEAR(routed_goals_[0].pose.position.y, 0.0, 1e-9);
  EXPECT_EQ(follow_.starts, 1);
  EXPECT_GE(follow_.running_ticks, 5);
  // FollowPath drives the path ending at the goal (1.2, 0.0), not at the node (y 0.1222).
  ASSERT_GE(followed_.poses.size(), 2u);
  EXPECT_NEAR(followed_.poses.back().pose.position.x, 1.2, 1e-6);
  EXPECT_NEAR(followed_.poses.back().pose.position.y, 0.0, 1e-6);

  publish(kUnconfirmed);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.halts, 1);
  EXPECT_EQ(recoveries(), 0);
  EXPECT_EQ(resultCode(), ackermann_nav2_bringup::kCoursePositionUnconfirmed);
}

TEST_P(LaneTree, RunningRecoveryIsHaltedToo)
{
  const bool reversible = GetParam().find("reversible") != std::string::npos;
  // FollowPath fails (105) and the recoveries take turns: wait, (back up). The last one of the
  // turn stays running.
  follow_fail_left_ = reversible ? 2 : 1;
  wait_result_ = reversible ? NodeStatus::SUCCESS : NodeStatus::RUNNING;
  createLaneTree(GetParam());
  publish(kConfirmed);
  std::this_thread::sleep_for(300ms);
  Calls & last = reversible ? backup_ : wait_;
  const auto end = std::chrono::steady_clock::now() + 3s;
  while (last.starts == 0 && std::chrono::steady_clock::now() < end) {
    tree_->tickExactlyOnce();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_EQ(last.starts, 1);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::RUNNING);
  // No recovery clears a costmap: the box the rover stands before is inside the depth
  // camera's minimum range and lives in the local costmap from memory alone.
  EXPECT_EQ(clear_.starts, 0);
  EXPECT_EQ(resultCode(), 105);   // what FollowPath left

  publish(kUnknown);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(last.halts, 1);
  // The guard's code wins over FollowPath's 105 (lowest non-zero), with its message.
  EXPECT_EQ(resultCode(), ackermann_nav2_bringup::kCoursePositionUnknown);
  EXPECT_EQ(ackermann_nav2_bringup::errorMsgFromBlackboard(*bb_, kErrorCodeNames, resultCode()),
    "course position unknown: no lane pose for 20 s");
}

TEST_P(LaneTree, RetryRoutesTheSameCoursePose)
{
  // FollowPath fails once (105); the recovery (a wait) succeeds and the retry routes again.
  follow_fail_left_ = 1;
  wait_result_ = NodeStatus::SUCCESS;
  createLaneTree(GetParam());
  publish(kConfirmed);
  std::this_thread::sleep_for(300ms);
  const auto end = std::chrono::steady_clock::now() + 3s;
  while (route_.starts < 2 && std::chrono::steady_clock::now() < end) {
    if (route_.starts == 1 && follow_.starts == 1) {
      // After the first route the course placement moves by 0.3 m (a correction).
      geometry_msgs::msg::TransformStamped t;
      t.header.frame_id = "course";
      t.child_frame_id = "map";
      t.transform.translation.x = kMapX + 0.3;
      t.transform.translation.y = kMapY;
      t.transform.rotation.z = std::sin(kMapYaw / 2);
      t.transform.rotation.w = std::cos(kMapYaw / 2);
      tf_->setTransform(t, "test", true);
    }
    tree_->tickExactlyOnce();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_EQ(route_.starts, 2);
  ASSERT_EQ(routed_goals_.size(), 2u);
  EXPECT_EQ(routed_goals_[1], routed_goals_[0]);   // the identical pose
  EXPECT_EQ(routed_goals_[1].header.frame_id, "course");
  EXPECT_TRUE(zeroStamp(routed_goals_[1]));
  EXPECT_NEAR(routed_goals_[1].pose.position.x, 1.2, 1e-9);
  EXPECT_EQ(wait_.starts, 1);
  EXPECT_EQ(clear_.starts, 0);
  EXPECT_EQ(tree_->tickExactlyOnce(), NodeStatus::RUNNING);   // driving again
}

TEST_P(LaneTree, WaitLimitEndsTheGoalWithoutRecovery)
{
  // FollowLane's wait limit (design D19 of add-lane-borrow-pass): FollowPath fails with 107
  // (controller timed out, "the lane has been blocked for ... s"). WouldAControllerRecoveryHelp
  // does not take 107, so the lane tree runs no recovery and does not retry: the goal fails at
  // once with 107, the rover standing where FollowLane left it.
  follow_fail_left_ = 1;
  follow_fail_code_ = 107;
  wait_result_ = NodeStatus::SUCCESS;
  createLaneTree(GetParam());
  publish(kConfirmed);
  std::this_thread::sleep_for(300ms);
  ASSERT_EQ(tickUntil(NodeStatus::FAILURE), NodeStatus::FAILURE);
  EXPECT_EQ(follow_.starts, 1);
  EXPECT_EQ(route_.starts, 1);
  EXPECT_EQ(recoveries(), 0);
  EXPECT_EQ(resultCode(), 107);
}

INSTANTIATE_TEST_SUITE_P(
  BothDriveModes, LaneTree,
  ::testing::Values(
    "navigate_to_pose_on_lanes_forward_only.xml", "navigate_to_pose_on_lanes_reversible.xml"));
