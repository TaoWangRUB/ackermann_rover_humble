// course_localizer with the parameter file the generator writes for the hall
// course: the file loads into the real node (its component library, the one
// robot_bringup starts) and the semantic map comes out on the topic as the
// marker rules say (course_map/semantic_markers.hpp).

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace fs = std::filesystem;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace
{

class CourseLocalizerParams : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    char dir[] = "/tmp/course_map_params_XXXXXX";
    ASSERT_NE(mkdtemp(dir), nullptr);
    dir_ = dir;
  }
  void TearDown() override
  {
    std::error_code ec;
    fs::remove_all(dir_, ec);
  }

  // The generator's files for the hall course, as robot_bringup makes them.
  std::string generate_hall() const
  {
    const std::string src = COURSE_MAP_SOURCE_DIR;
    const std::string cmd = "PYTHONPATH='" + src + "':\"$PYTHONPATH\" python3 '" + src +
      "/scripts/course_gen' '" + src + "/config/courses/hall.yaml' --out-dir '" + dir_.string() +
      "' --no-preview > '" + (dir_ / "course_gen.log").string() + "' 2>&1";
    if (std::system(cmd.c_str()) != 0) {
      return "";
    }
    return (dir_ / "course_localizer.yaml").string();
  }

  fs::path dir_;
};

}  // namespace

TEST_F(CourseLocalizerParams, HallFileLoadsAndTheSemanticMapComesOut)
{
  const std::string params_file = generate_hall();
  ASSERT_FALSE(params_file.empty()) << "course_gen failed, see " << (dir_ / "course_gen.log");
  ASSERT_TRUE(fs::exists(params_file));

  // A topic of its own, so that nothing else on the domain interferes.
  const std::string topic = "/test_semantic_map_" + std::to_string(getpid());

  class_loader::ClassLoader loader(COURSE_MAP_COMPONENTS_LIB);
  std::string factory_name;
  for (const auto & name : loader.getAvailableClasses<rclcpp_components::NodeFactory>()) {
    if (name.find("course_map::CourseLocalizer") != std::string::npos) {
      factory_name = name;
    }
  }
  ASSERT_FALSE(factory_name.empty()) << "no CourseLocalizer in " << COURSE_MAP_COMPONENTS_LIB;

  {
    auto factory = loader.createInstance<rclcpp_components::NodeFactory>(factory_name);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", params_file,
        "-p", "semantic_map_topic:=" + topic,
        "-p", "labels_topic:=" + topic + "_labels",
        "-p", "status_topic:=" + topic + "_status"});
    auto wrapper = factory->create_node_instance(options);
    auto localizer = std::static_pointer_cast<rclcpp::Node>(wrapper.get_node_instance());
    ASSERT_TRUE(localizer);

    // The arrays came from the file, with their types: labels like "17"
    // stay strings.
    const auto kinds = localizer->get_parameter("semantic_kinds").as_string_array();
    const auto labels = localizer->get_parameter("semantic_labels").as_string_array();
    const auto rgb = localizer->get_parameter("semantic_rgb").as_integer_array();
    const auto widths = localizer->get_parameter("semantic_widths").as_double_array();
    const auto counts = localizer->get_parameter("semantic_point_counts").as_integer_array();
    const auto xy = localizer->get_parameter("semantic_xy").as_double_array();
    const auto marker_ids = localizer->get_parameter("marker_ids").as_integer_array();
    ASSERT_GT(kinds.size(), 100u);
    ASSERT_EQ(labels.size(), kinds.size());
    ASSERT_EQ(rgb.size(), kinds.size());
    ASSERT_EQ(widths.size(), kinds.size());
    ASSERT_EQ(counts.size(), kinds.size());

    auto listener = std::make_shared<rclcpp::Node>("semantic_map_listener");
    MarkerArray::SharedPtr got;
    // Subscribed after the node published: transient local still hands it over.
    auto sub = listener->create_subscription<MarkerArray>(
      topic, rclcpp::QoS(1).reliable().transient_local(),
      [&got](MarkerArray::SharedPtr msg) {got = msg;});
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(localizer);
    exec.add_node(listener);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (!got && std::chrono::steady_clock::now() < deadline) {
      exec.spin_some(std::chrono::milliseconds(100));
    }
    ASSERT_TRUE(got) << "no semantic map on " << topic;

    ASSERT_EQ(got->markers.size(), kinds.size());
    std::set<std::string> ns;
    std::vector<std::string> marker_labels;
    std::size_t points = 0;
    for (std::size_t i = 0; i < got->markers.size(); ++i) {
      const Marker & m = got->markers[i];
      EXPECT_EQ(m.header.frame_id, "course");
      EXPECT_EQ(m.type, Marker::LINE_STRIP);
      EXPECT_EQ(m.action, Marker::ADD);
      EXPECT_EQ(m.pose.orientation.w, 1.0);
      EXPECT_EQ(m.ns, kinds[i]);
      EXPECT_EQ(m.text, labels[i]);
      EXPECT_EQ(static_cast<int64_t>(m.points.size()), counts[i]);
      EXPECT_DOUBLE_EQ(m.scale.x, widths[i]);
      EXPECT_GE(m.points.size(), 2u);
      ns.insert(m.ns);
      if (m.ns == "marker") {
        marker_labels.push_back(m.text);
      }
      if (m.ns == "line" || m.ns == "stop_line") {
        EXPECT_GT(m.scale.x, 0.0);   // painted width
        EXPECT_EQ(m.text, "");       // empty labels load too
      }
      points += m.points.size();
    }
    EXPECT_EQ(ns, (std::set<std::string>{"floor", "obstacle", "bay", "line", "stop_line",
        "lane_centre", "junction_path", "marker", "place"}));
    EXPECT_EQ(points * 2, xy.size());
    // About 700 points for the hall at 5 mm thinning.
    EXPECT_GT(points, 500u);
    EXPECT_LT(points, 1000u);
    // One plate per marker of the course, labelled with its id as text.
    ASSERT_EQ(marker_labels.size(), marker_ids.size());
    for (std::size_t i = 0; i < marker_ids.size(); ++i) {
      EXPECT_EQ(marker_labels[i], std::to_string(marker_ids[i]));
    }
    // The localiser itself still came up with its markers.
    EXPECT_EQ(localizer->get_parameter("course_frame").as_string(), "course");
    EXPECT_FALSE(marker_ids.empty());
  }
}

TEST_F(CourseLocalizerParams, EmptyTopicPublishesNothingAndTheNodeStillStarts)
{
  const std::string params_file = generate_hall();
  ASSERT_FALSE(params_file.empty());
  class_loader::ClassLoader loader(COURSE_MAP_COMPONENTS_LIB);
  std::string factory_name;
  for (const auto & name : loader.getAvailableClasses<rclcpp_components::NodeFactory>()) {
    if (name.find("course_map::CourseLocalizer") != std::string::npos) {
      factory_name = name;
    }
  }
  ASSERT_FALSE(factory_name.empty());
  {
    auto factory = loader.createInstance<rclcpp_components::NodeFactory>(factory_name);
    const std::string topic = "/test_semantic_off_" + std::to_string(getpid());
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", params_file,
        "-p", "semantic_map_topic:=''",
        "-p", "labels_topic:=" + topic + "_labels",
        "-p", "status_topic:=" + topic + "_status"});
    auto wrapper = factory->create_node_instance(options);
    auto localizer = std::static_pointer_cast<rclcpp::Node>(wrapper.get_node_instance());
    ASSERT_TRUE(localizer);
    EXPECT_EQ(localizer->get_parameter("semantic_map_topic").as_string(), "");
    // Nothing else on the test's domain publishes the default topic.
    EXPECT_EQ(localizer->count_publishers("/semantic_map/markers"), 0u);
  }
}
