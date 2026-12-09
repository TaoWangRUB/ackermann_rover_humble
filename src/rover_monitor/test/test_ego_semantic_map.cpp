// The ego view's semantic map layer (ego_semantic_map.cpp): a MarkerArray
// that follows the marker rules becomes shapes in order, markers that break
// a rule are left out and counted, the map's id is a stable checksum that is
// never 0, and a map above the point limit is refused whole.

#include <gtest/gtest.h>

#include "rover_monitor/ego_semantic_map.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

using rover_monitor::ego::SemanticShape;
using rover_monitor::ego::rgb_from_color;
using rover_monitor::ego::semantic_map_from_markers;
using rover_monitor::ego::semantic_map_id;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace
{

constexpr std::size_t kLimit = 4000;

Marker strip(
  const std::string & ns, const std::string & text, std::vector<std::pair<double, double>> pts,
  const std::string & frame = "course")
{
  Marker m;
  m.header.frame_id = frame;
  m.ns = ns;
  m.text = text;
  m.type = Marker::LINE_STRIP;
  m.action = Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = 0.02;
  m.color.r = 1.0f;
  m.color.g = 1.0f;
  m.color.b = 1.0f;
  m.color.a = 1.0f;
  for (const auto & [x, y] : pts) {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    m.points.push_back(p);
  }
  return m;
}

// A painted yellow dash, a closed bay and a marker plate labelled with its id.
MarkerArray course_map()
{
  MarkerArray a;
  auto dash = strip("line", "", {{0.0, -0.0}, {0.2, 0.0}});
  dash.color.r = 235.0f / 255.0f;
  dash.color.g = 190.0f / 255.0f;
  dash.color.b = 30.0f / 255.0f;
  a.markers.push_back(dash);
  auto bay = strip("bay", "A1", {{3.0, 1.0}, {3.4, 1.0}, {3.4, 1.55}, {3.0, 1.55}, {3.0, 1.0}});
  bay.scale.x = 0.01;
  a.markers.push_back(bay);
  a.markers.push_back(strip("marker", "17", {{-1.0, 2.0}, {-1.2, 2.1}}));
  return a;
}

}  // namespace

TEST(EgoSemanticMap, LineStripsBecomeShapesInOrder)
{
  const auto r = semantic_map_from_markers(course_map(), kLimit);
  ASSERT_NE(r.map.id, 0u);
  EXPECT_FALSE(r.too_many_points);
  EXPECT_EQ(r.map.frame_id, "course");
  ASSERT_EQ(r.map.shapes.size(), 3u);
  EXPECT_EQ(r.map.points, 9u);
  EXPECT_EQ(r.points, 9u);

  const SemanticShape & dash = r.map.shapes[0];
  EXPECT_EQ(dash.kind, "line");
  EXPECT_EQ(dash.label, "");
  EXPECT_EQ(dash.rgb, 0xEBBE1Eu);  // (235, 190, 30)
  EXPECT_FLOAT_EQ(dash.width, 0.02f);
  EXPECT_EQ(dash.xy, (std::vector<float>{0.0f, -0.0f, 0.2f, 0.0f}));

  const SemanticShape & bay = r.map.shapes[1];
  EXPECT_EQ(bay.kind, "bay");
  EXPECT_EQ(bay.label, "A1");
  EXPECT_FLOAT_EQ(bay.width, 0.01f);
  ASSERT_EQ(bay.xy.size(), 10u);
  // Closed as it came: the last point repeats the first.
  EXPECT_EQ(bay.xy[0], bay.xy[8]);
  EXPECT_EQ(bay.xy[1], bay.xy[9]);
  EXPECT_FLOAT_EQ(bay.xy[5], 1.55f);

  EXPECT_EQ(r.map.shapes[2].kind, "marker");
  EXPECT_EQ(r.map.shapes[2].label, "17");
  EXPECT_EQ(r.map.shapes[2].rgb, 0xFFFFFFu);
  EXPECT_EQ(r.ignored.other_type + r.ignored.not_identity + r.ignored.other_frame +
    r.ignored.bad_points, 0u);
}

TEST(EgoSemanticMap, EmptyArrayIsNoMap)
{
  const auto r = semantic_map_from_markers(MarkerArray{}, kLimit);
  EXPECT_EQ(r.map.id, 0u);
  EXPECT_EQ(r.map.frame_id, "");
  EXPECT_TRUE(r.map.shapes.empty());
  EXPECT_FALSE(r.too_many_points);
}

TEST(EgoSemanticMap, OtherMarkerTypesAndActionsAreLeftOut)
{
  auto a = course_map();
  auto text = strip("place", "start", {{0.0, 0.0}});
  text.type = Marker::TEXT_VIEW_FACING;
  auto list = strip("line", "", {{0.0, 0.0}, {1.0, 0.0}});
  list.type = Marker::LINE_LIST;
  auto removed = strip("line", "", {{0.0, 0.0}, {1.0, 0.0}});
  removed.action = Marker::DELETE;
  Marker clear;
  clear.action = Marker::DELETEALL;
  a.markers.insert(a.markers.begin(), text);
  a.markers.push_back(list);
  a.markers.push_back(removed);
  a.markers.push_back(clear);
  const auto r = semantic_map_from_markers(a, kLimit);
  EXPECT_EQ(r.ignored.other_type, 4u);
  EXPECT_NE(r.ignored.other_type_example.find("place"), std::string::npos);
  EXPECT_EQ(r.map.shapes.size(), 3u);
  // The kept shapes are the same map as without the others.
  EXPECT_EQ(r.map.id, semantic_map_from_markers(course_map(), kLimit).map.id);
}

TEST(EgoSemanticMap, MarkersWithAnotherPoseAreLeftOut)
{
  auto a = course_map();
  auto moved = strip("line", "", {{0.0, 0.0}, {1.0, 0.0}});
  moved.pose.position.x = 0.5;
  auto turned = strip("line", "", {{0.0, 0.0}, {1.0, 0.0}});
  turned.pose.orientation.z = 0.3826834;
  turned.pose.orientation.w = 0.9238795;
  auto lifted = strip("line", "", {{0.0, 0.0}, {1.0, 0.0}});
  lifted.pose.position.z = 0.1;
  auto zero_quaternion = strip("line", "", {{0.0, 0.0}, {1.0, 0.0}});
  zero_quaternion.pose.orientation.w = 0.0;
  a.markers.push_back(moved);
  a.markers.push_back(turned);
  a.markers.push_back(lifted);
  a.markers.push_back(zero_quaternion);
  // w = -1 is the identity too.
  auto negative_w = strip("line", "", {{5.0, 5.0}, {6.0, 5.0}});
  negative_w.pose.orientation.w = -1.0;
  a.markers.push_back(negative_w);
  const auto r = semantic_map_from_markers(a, kLimit);
  EXPECT_EQ(r.ignored.not_identity, 4u);
  EXPECT_EQ(r.map.shapes.size(), 4u);
}

TEST(EgoSemanticMap, MarkersInAnotherFrameThanTheFirstAreLeftOut)
{
  MarkerArray a;
  // The first marker breaks another rule: the first one kept sets the frame.
  auto text = strip("place", "start", {{0.0, 0.0}, {1.0, 0.0}}, "map");
  text.type = Marker::TEXT_VIEW_FACING;
  a.markers.push_back(text);
  a.markers.push_back(strip("line", "", {{0.0, 0.0}, {1.0, 0.0}}, "course"));
  a.markers.push_back(strip("line", "", {{0.0, 1.0}, {1.0, 1.0}}, "map"));
  a.markers.push_back(strip("line", "", {{0.0, 2.0}, {1.0, 2.0}}, ""));
  a.markers.push_back(strip("bay", "B", {{0.0, 3.0}, {1.0, 3.0}}, "course"));
  const auto r = semantic_map_from_markers(a, kLimit);
  EXPECT_EQ(r.map.frame_id, "course");
  EXPECT_EQ(r.map.shapes.size(), 2u);
  EXPECT_EQ(r.ignored.other_type, 1u);
  EXPECT_EQ(r.ignored.other_frame, 2u);
  EXPECT_NE(r.ignored.other_frame_example.find("'map'"), std::string::npos);
}

TEST(EgoSemanticMap, MarkersWithTooFewOrBrokenPointsAreLeftOut)
{
  auto a = course_map();
  a.markers.push_back(strip("place", "one", {{0.0, 0.0}}));
  a.markers.push_back(strip("place", "none", {}));
  a.markers.push_back(strip("line", "", {{0.0, 0.0}, {std::numeric_limits<double>::quiet_NaN(), 1.0}}));
  a.markers.push_back(strip("line", "", {{0.0, std::numeric_limits<double>::infinity()}, {1.0, 1.0}}));
  const auto r = semantic_map_from_markers(a, kLimit);
  EXPECT_EQ(r.ignored.bad_points, 4u);
  EXPECT_EQ(r.map.shapes.size(), 3u);
}

TEST(EgoSemanticMap, NothingThatFollowsTheRulesIsNoMap)
{
  MarkerArray a;
  a.markers.push_back(strip("line", "", {{0.0, 0.0}}));
  auto text = strip("place", "start", {{0.0, 0.0}, {1.0, 0.0}});
  text.type = Marker::TEXT_VIEW_FACING;
  a.markers.push_back(text);
  const auto r = semantic_map_from_markers(a, kLimit);
  EXPECT_EQ(r.map.id, 0u);
  EXPECT_EQ(r.map.frame_id, "");
  EXPECT_TRUE(r.map.shapes.empty());
}

TEST(EgoSemanticMap, WidthAndColour)
{
  EXPECT_EQ(rgb_from_color(1.0f, 0.5f, 0.0f), 0xFF8000u);  // 127.5 rounds up
  EXPECT_EQ(rgb_from_color(0.0f, 0.0f, 0.0f), 0x000000u);
  // Outside 0..1 is clamped, not a number is 0.
  EXPECT_EQ(rgb_from_color(2.0f, -1.0f, std::numeric_limits<float>::quiet_NaN()), 0xFF0000u);
  // A colour that went 0..255 -> /255 -> here comes back exactly.
  for (int c = 0; c <= 255; ++c) {
    EXPECT_EQ(rgb_from_color(c / 255.0f, 0.0f, 0.0f), static_cast<uint32_t>(c) << 16);
  }

  MarkerArray a;
  a.markers.push_back(strip("line", "", {{0.0, 0.0}, {1.0, 0.0}}));
  a.markers.back().scale.x = -0.1;
  a.markers.push_back(strip("line", "", {{0.0, 0.0}, {1.0, 0.0}}));
  a.markers.back().scale.x = std::numeric_limits<double>::quiet_NaN();
  a.markers.push_back(strip("lane_centre", "loop/F0", {{0.0, 0.0}, {1.0, 0.0}}));
  a.markers.back().scale.x = 0.0;
  const auto r = semantic_map_from_markers(a, kLimit);
  ASSERT_EQ(r.map.shapes.size(), 3u);
  for (const auto & s : r.map.shapes) {
    EXPECT_EQ(s.width, 0.0f);  // "not given"
  }
}

TEST(EgoSemanticMap, IdIsAStableChecksum)
{
  const auto a = semantic_map_from_markers(course_map(), kLimit);
  const auto b = semantic_map_from_markers(course_map(), kLimit);
  EXPECT_EQ(a.map.id, b.map.id);
  EXPECT_EQ(a.map.id, semantic_map_id(a.map.frame_id, a.map.shapes));
  // FNV-1a of the bytes, nothing from the process: the same value after a
  // restart and on the rover (little-endian bytes on every machine). The
  // value was computed apart from this code, from the byte layout in
  // ego_semantic_map.hpp.
  EXPECT_EQ(a.map.id, 0x859B08E7u) << std::hex << a.map.id;
}

TEST(EgoSemanticMap, IdChangesWithTheContent)
{
  const auto base = semantic_map_from_markers(course_map(), kLimit).map;
  auto id_after = [&base](auto change) {
      auto shapes = base.shapes;
      std::string frame = base.frame_id;
      change(frame, shapes);
      return semantic_map_id(frame, shapes);
    };
  const std::vector<uint32_t> ids = {
    base.id,
    id_after([](std::string & f, auto &) {f = "course2";}),
    id_after([](std::string &, auto & s) {s[0].kind = "stop_line";}),
    id_after([](std::string &, auto & s) {s[1].label = "A2";}),
    id_after([](std::string &, auto & s) {s[0].rgb = 0xEBBE1F;}),
    id_after([](std::string &, auto & s) {s[0].width = 0.021f;}),
    id_after([](std::string &, auto & s) {s[1].xy[4] += 0.001f;}),           // 1 mm
    id_after([](std::string &, auto & s) {std::swap(s[0], s[2]);}),          // order
    id_after([](std::string &, auto & s) {s.pop_back();}),
    // A point moved from one shape to the next: the same numbers, split otherwise.
    id_after([](std::string &, auto & s) {
        s[1].xy.insert(s[1].xy.begin(), s[0].xy.end() - 2, s[0].xy.end());
        s[0].xy.resize(s[0].xy.size() - 2);
      }),
    // The kind's text running into the label's.
    id_after([](std::string &, auto & s) {s[1].kind = "bayA"; s[1].label = "1";}),
  };
  for (std::size_t i = 0; i < ids.size(); ++i) {
    for (std::size_t j = i + 1; j < ids.size(); ++j) {
      EXPECT_NE(ids[i], ids[j]) << i << " vs " << j;
    }
  }
}

TEST(EgoSemanticMap, IdIsNeverZero)
{
  // A frame whose plain FNV-1a over (length, frame, no shapes) is exactly 0
  // (found by meeting in the middle): it gets id 1, which stays free for "no map".
  const char raw[] = {'z', 'e', 'r', 'o', '_', '\x01', '\x1f', '\x90', '\x4e', '\x90'};
  const std::string frame(raw, sizeof(raw));
  EXPECT_EQ(semantic_map_id(frame, {}), 1u);
  EXPECT_NE(semantic_map_id("course", {}), 0u);
  EXPECT_NE(semantic_map_id("", {}), 0u);
}

TEST(EgoSemanticMap, MapAboveThePointLimitIsRefusedWhole)
{
  const auto a = course_map();  // 9 points
  const auto at_limit = semantic_map_from_markers(a, 9);
  EXPECT_FALSE(at_limit.too_many_points);
  EXPECT_EQ(at_limit.map.shapes.size(), 3u);

  const auto above = semantic_map_from_markers(a, 8);
  EXPECT_TRUE(above.too_many_points);
  EXPECT_EQ(above.points, 9u);
  EXPECT_EQ(above.map.id, 0u);          // no map, not a shorter one
  EXPECT_EQ(above.map.frame_id, "");
  EXPECT_TRUE(above.map.shapes.empty());

  // Markers left out do not count.
  auto b = course_map();
  b.markers.push_back(strip("line", "", {{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, "map"));
  EXPECT_FALSE(semantic_map_from_markers(b, 9).too_many_points);
}

TEST(EgoSemanticMap, HallSizedMapFitsTheDefaultLimit)
{
  // About the hall course: 163 outlines, 716 points.
  MarkerArray a;
  for (int i = 0; i < 163; ++i) {
    std::vector<std::pair<double, double>> pts;
    for (int k = 0; k < (i < 65 ? 5 : 4); ++k) {
      pts.emplace_back(0.1 * k, 0.01 * i);
    }
    a.markers.push_back(strip("line", "", pts));
  }
  const auto r = semantic_map_from_markers(a, kLimit);
  EXPECT_FALSE(r.too_many_points);
  EXPECT_EQ(r.map.points, 717u);
  EXPECT_EQ(r.map.shapes.size(), 163u);
}
