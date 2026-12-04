// Ego view helpers (ego_geometry.cpp): the rover's outline from its URDF and
// the thinning of paths for the Control Center.

#include <gtest/gtest.h>

#include "rover_monitor/ego_geometry.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

using rover_monitor::ego::Point2;
using rover_monitor::ego::RoverGeometry;
using rover_monitor::ego::Wheel;
using rover_monitor::ego::geometry_from_urdf;
using rover_monitor::ego::path_length;
using rover_monitor::ego::thin_path;

namespace
{

// The rover's URDF (description_robot/models/ackermann_rover/ackermann_rover.urdf)
// as xacro expands it, cut down to the links the outline reads: wheelbase and
// track 0.174 m, wheel diameter 0.077 m, collision cylinders 0.03 m wide and
// moved 0.015 m inwards, steering limits +-0.6 rad, body box 0.3 x 0.09 m.
std::string wheel_link(const std::string & name, double collision_y)
{
  return "<link name=\"ackermann/" + name + "\">"
         "<collision><origin xyz=\"0 " + std::to_string(collision_y) + " 0\" rpy=\"-1.5707963 0 0\"/>"
         "<geometry><cylinder radius=\"0.0385\" length=\"0.03\"/></geometry></collision></link>";
}

std::string steering(const std::string & side, double y, const std::string & limits)
{
  return "<link name=\"ackermann/front_" + side + "_wheel_steering_link\"/>"
         "<joint name=\"ackermann/front_" + side + "_wheel_steering_joint\" type=\"revolute\">"
         "<origin xyz=\"0.174 " + std::to_string(y) + " 0\" rpy=\"0 0 0\"/>"
         "<parent link=\"ackermann/base_link\"/>"
         "<child link=\"ackermann/front_" + side + "_wheel_steering_link\"/>"
         "<axis xyz=\"0 0 1\"/>" + limits + "</joint>"
         "<joint name=\"ackermann/front_" + side + "_wheel_joint\" type=\"continuous\">"
         "<origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>"
         "<parent link=\"ackermann/front_" + side + "_wheel_steering_link\"/>"
         "<child link=\"ackermann/front_" + side + "_wheel_link\"/>"
         "<axis xyz=\"0 1 0\"/></joint>";
}

std::string rear(const std::string & side, double y)
{
  return "<joint name=\"ackermann/rear_" + side + "_wheel_joint\" type=\"continuous\">"
         "<origin xyz=\"0 " + std::to_string(y) + " 0\" rpy=\"0 0 0\"/>"
         "<parent link=\"ackermann/base_link\"/>"
         "<child link=\"ackermann/rear_" + side + "_wheel_link\"/>"
         "<axis xyz=\"0 1 0\"/></joint>";
}

const char * kLimits = "<limit lower=\"-0.6\" upper=\"0.6\" effort=\"25\" velocity=\"1\"/>";

std::string rover_urdf(
  const std::string & left_limits = kLimits, const std::string & extra = "")
{
  return std::string("<?xml version=\"1.0\"?><robot name=\"ackermann\">") +
         "<link name=\"ackermann/base_footprint\"/>"
         "<joint name=\"ackermann/base_joint\" type=\"fixed\">"
         "<parent link=\"ackermann/base_link\"/><child link=\"ackermann/base_footprint\"/>"
         "<origin xyz=\"0 0 -0.01\" rpy=\"0 0 0\"/></joint>"
         "<link name=\"ackermann/base_link\">"
         "<visual><geometry><mesh filename=\"package://description_robot/models/donkey/meshes/BaseReduced.dae\"/></geometry></visual>"
         "<collision><origin xyz=\"0.087 0 .06\" rpy=\"0 0 0\"/>"
         "<geometry><box size=\".3 .09 .12\"/></geometry></collision></link>" +
         steering("left", 0.087, left_limits) + wheel_link("front_left_wheel_link", -0.015) +
         steering("right", -0.087, kLimits) + wheel_link("front_right_wheel_link", 0.015) +
         rear("left", 0.087) + wheel_link("rear_left_wheel_link", -0.015) +
         rear("right", -0.087) + wheel_link("rear_right_wheel_link", 0.015) +
         extra + "</robot>";
}

const Wheel * find_wheel(const RoverGeometry & geometry, double x, double y)
{
  for (const auto & wheel : geometry.wheels) {
    if (std::abs(wheel.x - x) < 1e-6 && std::abs(wheel.y - y) < 1e-6) {
      return &wheel;
    }
  }
  return nullptr;
}

std::vector<Point2> line(std::size_t count, double step)
{
  std::vector<Point2> points;
  for (std::size_t i = 0; i < count; ++i) {
    points.push_back({static_cast<double>(i) * step, 0.0});
  }
  return points;
}

}  // namespace

// ── Outline from the URDF ─────────────────────────────────────────────

TEST(EgoGeometry, TheRoversFourWheelsWithTheirCollisionCylinders)
{
  const auto geometry = geometry_from_urdf(rover_urdf(), "ackermann/base_link");
  ASSERT_TRUE(geometry.has_value());
  EXPECT_EQ(geometry->robot_name, "ackermann");
  ASSERT_EQ(geometry->wheels.size(), 4u);

  // The collision cylinders sit 0.015 m inside the wheel joints (y = +-0.087).
  const Wheel * front_left = find_wheel(*geometry, 0.174, 0.072);
  const Wheel * front_right = find_wheel(*geometry, 0.174, -0.072);
  const Wheel * rear_left = find_wheel(*geometry, 0.0, 0.072);
  const Wheel * rear_right = find_wheel(*geometry, 0.0, -0.072);
  ASSERT_NE(front_left, nullptr);
  ASSERT_NE(front_right, nullptr);
  ASSERT_NE(rear_left, nullptr);
  ASSERT_NE(rear_right, nullptr);
  for (const Wheel * wheel : {front_left, front_right, rear_left, rear_right}) {
    EXPECT_NEAR(wheel->radius, 0.0385, 1e-9);
    EXPECT_NEAR(wheel->width, 0.03, 1e-9);
  }
  EXPECT_TRUE(front_left->steerable);
  EXPECT_TRUE(front_right->steerable);
  EXPECT_FALSE(rear_left->steerable);
  EXPECT_FALSE(rear_right->steerable);
}

TEST(EgoGeometry, WheelbaseSteeringLimitAndBody)
{
  const auto geometry = geometry_from_urdf(rover_urdf(), "ackermann/base_link");
  ASSERT_TRUE(geometry.has_value());
  EXPECT_NEAR(geometry->wheelbase_m, 0.174, 1e-9);
  EXPECT_NEAR(geometry->max_steer_rad, 0.6, 1e-9);
  ASSERT_TRUE(geometry->has_body);
  // Box 0.3 x 0.09 centred 0.087 m ahead of the rear axle.
  EXPECT_NEAR(geometry->body_min_x, 0.087 - 0.15, 1e-9);
  EXPECT_NEAR(geometry->body_max_x, 0.087 + 0.15, 1e-9);
  EXPECT_NEAR(geometry->body_min_y, -0.045, 1e-9);
  EXPECT_NEAR(geometry->body_max_y, 0.045, 1e-9);
}

TEST(EgoGeometry, TheSmallestSteeringLimitCounts)
{
  const auto geometry = geometry_from_urdf(
    rover_urdf("<limit lower=\"-0.45\" upper=\"0.6\" effort=\"25\" velocity=\"1\"/>"),
    "ackermann/base_link");
  ASSERT_TRUE(geometry.has_value());
  EXPECT_NEAR(geometry->max_steer_rad, 0.45, 1e-9);
}

TEST(EgoGeometry, ARootAboveBaseLinkDoesNotMoveTheOutline)
{
  // base_footprint as the root, base_link 0.01 m above it and turned by 90
  // degrees: positions are still relative to base_link.
  std::string urdf = rover_urdf();
  const std::string fixed =
    "<joint name=\"ackermann/base_joint\" type=\"fixed\">"
    "<parent link=\"ackermann/base_link\"/><child link=\"ackermann/base_footprint\"/>"
    "<origin xyz=\"0 0 -0.01\" rpy=\"0 0 0\"/></joint>";
  const std::string inverted =
    "<joint name=\"ackermann/base_joint\" type=\"fixed\">"
    "<parent link=\"ackermann/base_footprint\"/><child link=\"ackermann/base_link\"/>"
    "<origin xyz=\"0.5 0.2 0.01\" rpy=\"0 0 1.5707963\"/></joint>";
  const auto at = urdf.find(fixed);
  ASSERT_NE(at, std::string::npos);
  urdf.replace(at, fixed.size(), inverted);

  const auto geometry = geometry_from_urdf(urdf, "ackermann/base_link");
  ASSERT_TRUE(geometry.has_value());
  ASSERT_EQ(geometry->wheels.size(), 4u);
  EXPECT_NE(find_wheel(*geometry, 0.174, 0.072), nullptr);
  EXPECT_NE(find_wheel(*geometry, 0.0, -0.072), nullptr);
  EXPECT_NEAR(geometry->body_max_x, 0.237, 1e-9);
}

TEST(EgoGeometry, OnlyFlatCylindersOfWheelLinksAreWheels)
{
  // A lidar (vertical cylinder), a link named like a wheel with a vertical
  // cylinder, and a wheel with only a mesh: none of them is drawn as a wheel.
  const std::string extra =
    "<link name=\"rplidar_link\"><collision><geometry><cylinder radius=\"0.04\" length=\"0.04\"/>"
    "</geometry></collision></link>"
    "<joint name=\"rplidar_joint\" type=\"fixed\"><parent link=\"ackermann/base_link\"/>"
    "<child link=\"rplidar_link\"/><origin xyz=\"0.047 0 0.22\"/></joint>"
    "<link name=\"spare_wheel_mount\"><collision><geometry><cylinder radius=\"0.03\" length=\"0.01\"/>"
    "</geometry></collision></link>"
    "<joint name=\"spare_joint\" type=\"fixed\"><parent link=\"ackermann/base_link\"/>"
    "<child link=\"spare_wheel_mount\"/><origin xyz=\"-0.05 0 0.1\"/></joint>"
    "<link name=\"mesh_wheel\"><visual><geometry><mesh filename=\"package://x/w.dae\"/></geometry>"
    "</visual></link>"
    "<joint name=\"mesh_joint\" type=\"fixed\"><parent link=\"ackermann/base_link\"/>"
    "<child link=\"mesh_wheel\"/><origin xyz=\"0.3 0 0\"/></joint>";
  const auto geometry = geometry_from_urdf(rover_urdf(kLimits, extra), "ackermann/base_link");
  ASSERT_TRUE(geometry.has_value());
  EXPECT_EQ(geometry->wheels.size(), 4u);
}

TEST(EgoGeometry, AUrdfThatDoesNotParseSaysSo)
{
  std::string error;
  EXPECT_FALSE(geometry_from_urdf("<robot name=\"x\"><link", "base_link", &error).has_value());
  EXPECT_NE(error.find("could not be parsed"), std::string::npos) << error;

  error.clear();
  EXPECT_FALSE(geometry_from_urdf("", "base_link", &error).has_value());
  EXPECT_FALSE(error.empty());
}

TEST(EgoGeometry, AMissingBaseLinkIsNamed)
{
  std::string error;
  EXPECT_FALSE(geometry_from_urdf(rover_urdf(), "base_link", &error).has_value());
  EXPECT_NE(error.find("'base_link'"), std::string::npos) << error;
}

TEST(EgoGeometry, ARoverWithoutBoxesOrSteeringHasNoBodyAndNoWheelbase)
{
  const std::string urdf =
    "<?xml version=\"1.0\"?><robot name=\"cart\"><link name=\"base_link\"/>"
    "<link name=\"left_wheel\"><collision><origin rpy=\"1.5707963 0 0\"/>"
    "<geometry><cylinder radius=\"0.1\" length=\"0.05\"/></geometry></collision></link>"
    "<joint name=\"left_joint\" type=\"continuous\"><parent link=\"base_link\"/>"
    "<child link=\"left_wheel\"/><origin xyz=\"0 0.2 0\"/><axis xyz=\"0 1 0\"/></joint>"
    "</robot>";
  const auto geometry = geometry_from_urdf(urdf, "base_link");
  ASSERT_TRUE(geometry.has_value());
  ASSERT_EQ(geometry->wheels.size(), 1u);
  EXPECT_FALSE(geometry->wheels[0].steerable);
  EXPECT_FALSE(geometry->has_body);
  EXPECT_EQ(geometry->wheelbase_m, 0.0);
  EXPECT_EQ(geometry->max_steer_rad, 0.0);
}

// ── Path thinning ─────────────────────────────────────────────────────

TEST(EgoThinPath, ShortPathsStayAsTheyAre)
{
  EXPECT_TRUE(thin_path({}, 0.05, 100).empty());
  EXPECT_EQ(thin_path({{1.0, 2.0}}, 0.05, 100), (std::vector<std::size_t>{0}));
  EXPECT_EQ(thin_path({{0.0, 0.0}, {0.001, 0.0}}, 0.05, 100),
    (std::vector<std::size_t>{0, 1}));
}

TEST(EgoThinPath, KeepsAPointEveryMinSpacing)
{
  // 1 m in steps of 1 cm, kept every 5 cm: 21 points, first and last included.
  const auto kept = thin_path(line(101, 0.01), 0.05, 300);
  ASSERT_EQ(kept.size(), 21u);
  for (std::size_t i = 0; i < kept.size(); ++i) {
    EXPECT_EQ(kept[i], i * 5);
  }
}

TEST(EgoThinPath, NeverMoreThanMaxPoints)
{
  // 10 m in steps of 1 cm: 0.05 m spacing would keep 201 points.
  const auto points = line(1001, 0.01);
  for (std::size_t max_points : {2u, 3u, 7u, 50u, 200u}) {
    const auto kept = thin_path(points, 0.05, max_points);
    ASSERT_LE(kept.size(), max_points);
    ASSERT_GE(kept.size(), 2u);
    EXPECT_EQ(kept.front(), 0u);
    EXPECT_EQ(kept.back(), 1000u);
    for (std::size_t i = 1; i < kept.size(); ++i) {
      EXPECT_LT(kept[i - 1], kept[i]);
    }
  }
  // Fewer than two is not a path.
  EXPECT_EQ(thin_path(points, 0.05, 0).size(), 2u);
}

TEST(EgoThinPath, PointsThatAreNotFiniteAreLeftOut)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<Point2> points{{nan, 0.0}, {0.0, 0.0}, {0.5, nan}, {1.0, 0.0},
    {std::numeric_limits<double>::infinity(), 0.0}};
  EXPECT_EQ(thin_path(points, 0.05, 100), (std::vector<std::size_t>{1, 3}));
}

TEST(EgoThinPath, APathThatDoesNotMoveKeepsItsEnds)
{
  const std::vector<Point2> points(50, Point2{2.0, 3.0});
  EXPECT_EQ(thin_path(points, 0.05, 100), (std::vector<std::size_t>{0, 49}));
}

TEST(EgoPathLength, SumsTheSegmentsOfTheFinitePoints)
{
  EXPECT_NEAR(path_length(line(101, 0.01)), 1.0, 1e-9);
  EXPECT_EQ(path_length({}), 0.0);
  EXPECT_NEAR(path_length({{0.0, 0.0}, {3.0, 4.0},
    {std::numeric_limits<double>::quiet_NaN(), 0.0}, {3.0, 5.0}}), 6.0, 1e-9);
}
