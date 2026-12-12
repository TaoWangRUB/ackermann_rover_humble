// The semantic map's MarkerArray (semantic_markers.cpp): one LINE_STRIP per
// outline as the marker rules say, and parameter arrays that do not fit
// together refused.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "course_map/semantic_markers.hpp"

using course_map::SemanticMapParams;
using course_map::semantic_markers;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace
{

// A painted white line of 3 points, a closed bay and a marker plate whose
// label is a number.
SemanticMapParams three_outlines()
{
  SemanticMapParams p;
  p.kinds = {"line", "bay", "marker"};
  p.labels = {"", "A1", "17"};
  p.rgb = {0xEBEBE6, 0x4FC3F7, 0x00BCD4};
  p.widths = {0.02, 0.01, 0.02};
  p.point_counts = {3, 5, 2};
  p.xy = {
    0.0, 0.0, 1.0, 0.0, 2.0, 0.5,                              // line
    3.0, 1.0, 3.4, 1.0, 3.4, 1.55, 3.0, 1.55, 3.0, 1.0,       // bay, closed
    -1.0, 2.0, -1.2, 2.1,                                      // marker plate
  };
  return p;
}

}  // namespace

TEST(SemanticMarkers, OneLineStripPerOutlineAsTheRulesSay)
{
  MarkerArray out;
  std::string error;
  ASSERT_TRUE(semantic_markers(three_outlines(), "course", out, &error)) << error;
  ASSERT_EQ(out.markers.size(), 3u);
  for (std::size_t i = 0; i < out.markers.size(); ++i) {
    const Marker & m = out.markers[i];
    EXPECT_EQ(m.header.frame_id, "course");
    EXPECT_EQ(m.header.stamp.sec, 0);
    EXPECT_EQ(m.header.stamp.nanosec, 0u);
    EXPECT_EQ(m.type, Marker::LINE_STRIP);
    EXPECT_EQ(m.action, Marker::ADD);
    EXPECT_EQ(m.id, static_cast<int32_t>(i));  // unique in the array, so in each ns too
    // Identity pose.
    EXPECT_EQ(m.pose.position.x, 0.0);
    EXPECT_EQ(m.pose.position.y, 0.0);
    EXPECT_EQ(m.pose.position.z, 0.0);
    EXPECT_EQ(m.pose.orientation.x, 0.0);
    EXPECT_EQ(m.pose.orientation.y, 0.0);
    EXPECT_EQ(m.pose.orientation.z, 0.0);
    EXPECT_EQ(m.pose.orientation.w, 1.0);
    EXPECT_FLOAT_EQ(m.color.a, 1.0f);
    EXPECT_EQ(m.lifetime.sec, 0);  // forever
    EXPECT_GE(m.points.size(), 2u);
  }
  EXPECT_EQ(out.markers[0].ns, "line");
  EXPECT_EQ(out.markers[1].ns, "bay");
  EXPECT_EQ(out.markers[2].ns, "marker");
  EXPECT_EQ(out.markers[0].text, "");
  EXPECT_EQ(out.markers[1].text, "A1");
  EXPECT_EQ(out.markers[2].text, "17");
  EXPECT_DOUBLE_EQ(out.markers[0].scale.x, 0.02);
  EXPECT_DOUBLE_EQ(out.markers[1].scale.x, 0.01);
  // 0xEBEBE6 = (235, 235, 230)
  EXPECT_FLOAT_EQ(out.markers[0].color.r, 235.0f / 255.0f);
  EXPECT_FLOAT_EQ(out.markers[0].color.g, 235.0f / 255.0f);
  EXPECT_FLOAT_EQ(out.markers[0].color.b, 230.0f / 255.0f);
  // 0x00BCD4 = (0, 188, 212)
  EXPECT_FLOAT_EQ(out.markers[2].color.r, 0.0f);
  EXPECT_FLOAT_EQ(out.markers[2].color.g, 188.0f / 255.0f);
  EXPECT_FLOAT_EQ(out.markers[2].color.b, 212.0f / 255.0f);
}

TEST(SemanticMarkers, PointsAreSplitByTheCounts)
{
  MarkerArray out;
  ASSERT_TRUE(semantic_markers(three_outlines(), "course", out, nullptr));
  const auto & line = out.markers[0].points;
  ASSERT_EQ(line.size(), 3u);
  EXPECT_DOUBLE_EQ(line[2].x, 2.0);
  EXPECT_DOUBLE_EQ(line[2].y, 0.5);
  EXPECT_DOUBLE_EQ(line[2].z, 0.0);
  const auto & bay = out.markers[1].points;
  ASSERT_EQ(bay.size(), 5u);
  // Closed: the last point repeats the first.
  EXPECT_DOUBLE_EQ(bay.front().x, bay.back().x);
  EXPECT_DOUBLE_EQ(bay.front().y, bay.back().y);
  EXPECT_DOUBLE_EQ(bay[2].x, 3.4);
  EXPECT_DOUBLE_EQ(bay[2].y, 1.55);
  const auto & plate = out.markers[2].points;
  ASSERT_EQ(plate.size(), 2u);
  EXPECT_DOUBLE_EQ(plate[0].x, -1.0);
  EXPECT_DOUBLE_EQ(plate[1].y, 2.1);
}

TEST(SemanticMarkers, NoOutlinesGiveAnEmptyArray)
{
  MarkerArray out;
  out.markers.resize(2);
  std::string error;
  EXPECT_TRUE(semantic_markers(SemanticMapParams{}, "course", out, &error)) << error;
  EXPECT_TRUE(out.markers.empty());
}

TEST(SemanticMarkers, ArraysThatDoNotFitTogetherAreRefused)
{
  auto refused = [](SemanticMapParams p, const std::string & frame = "course") {
      MarkerArray out;
      std::string error;
      const bool ok = semantic_markers(p, frame, out, &error);
      if (!ok) {
        EXPECT_TRUE(out.markers.empty());
        EXPECT_FALSE(error.empty());
      }
      return !ok;
    };
  {
    auto p = three_outlines();
    p.labels.pop_back();
    EXPECT_TRUE(refused(p));
  }
  {
    auto p = three_outlines();
    p.widths.push_back(0.1);
    EXPECT_TRUE(refused(p));
  }
  {
    auto p = three_outlines();  // a one-point outline
    p.point_counts = {3, 5, 1};
    p.xy.resize(p.xy.size() - 2);
    EXPECT_TRUE(refused(p));
  }
  {
    auto p = three_outlines();  // more points than counted
    p.xy.push_back(1.0);
    p.xy.push_back(1.0);
    EXPECT_TRUE(refused(p));
  }
  {
    auto p = three_outlines();  // fewer
    p.xy.resize(p.xy.size() - 2);
    EXPECT_TRUE(refused(p));
  }
  {
    auto p = three_outlines();
    p.rgb[1] = 0x1000000;
    EXPECT_TRUE(refused(p));
    p.rgb[1] = -1;
    EXPECT_TRUE(refused(p));
  }
  {
    auto p = three_outlines();
    p.widths[0] = -0.01;
    EXPECT_TRUE(refused(p));
    p.widths[0] = std::numeric_limits<double>::infinity();
    EXPECT_TRUE(refused(p));
  }
  {
    auto p = three_outlines();
    p.xy[3] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(refused(p));
  }
  EXPECT_TRUE(refused(three_outlines(), ""));
  // A width of 0 is allowed ("not given").
  {
    auto p = three_outlines();
    p.widths[2] = 0.0;
    EXPECT_FALSE(refused(p));
  }
}
