#pragma once

// The semantic map of a course (painted lines, stop lines, lane centres,
// junction paths, bays, the floor and its objects, marker plates, named
// places) as a visualization_msgs/MarkerArray, for RViz and the Control
// Center's ego view (rover_monitor's ego_probe).
//
// The outlines come from course_map's generator (course_map.semantic_map) as
// flat parameter arrays in course_localizer.yaml: one entry per outline in
// semantic_kinds, semantic_labels, semantic_rgb, semantic_widths and
// semantic_point_counts, and all points in semantic_xy (x0, y0, x1, y1, ...).
//
// Marker rules: the contract between any semantic map source and ego_probe
// (also in rover_monitor's config/rover_monitor.yaml):
//   - published reliable + transient local, depth 1 (one message holds the
//     whole map; a later subscriber gets it at once);
//   - one LINE_STRIP marker per outline, action ADD, at least 2 points,
//     identity pose; points (z = 0) in header.frame_id, the map's fixed frame
//     (for a course: course_frame, "course"); all markers in that one frame;
//   - ns = kind ("line", "stop_line", "lane_centre", "junction_path", "bay",
//     "floor", "obstacle", "marker", "place"), text = label (may be empty),
//     color r/g/b = colour (alpha is not sent on), scale.x = width in metres;
//   - a closed outline (an area) repeats its first point at the end;
//   - an empty array means "no map".
// ego_probe ignores other marker types, markers with another pose and
// markers in another frame.
//
// No ROS graph: the tests build it on its own (message structs only).

#include <cstdint>
#include <string>
#include <vector>

#include <visualization_msgs/msg/marker_array.hpp>

namespace course_map
{

struct SemanticMapParams
{
  std::vector<std::string> kinds;
  std::vector<std::string> labels;
  std::vector<int64_t> rgb;            // 0xRRGGBB
  std::vector<double> widths;          // m
  std::vector<int64_t> point_counts;   // >= 2 each
  std::vector<double> xy;              // 2 values per point, outline after outline

  std::size_t size() const {return kinds.size();}
};

// The markers of the semantic map in `frame_id`, stamped 0 (a fixed map: a
// display uses the latest transform). False, `error` set and `out` empty when
// the arrays do not fit together: lengths differ, an outline has fewer than
// 2 points, the points do not add up to semantic_xy, a colour is outside
// 0..0xFFFFFF, a width is negative or not finite, a coordinate is not finite,
// or frame_id is empty. No outlines give an empty array ("no map").
bool semantic_markers(
  const SemanticMapParams & params, const std::string & frame_id,
  visualization_msgs::msg::MarkerArray & out, std::string * error);

}  // namespace course_map
