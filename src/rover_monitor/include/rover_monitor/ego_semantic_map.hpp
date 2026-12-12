#pragma once

// The ego view's semantic map layer: what the rover was given about the place
// it drives in (a course's lanes, stop lines, parking bays, markers, named
// places), as outlines from a visualization_msgs/MarkerArray, checked and
// turned into shapes for the Control Center, with a checksum that names the
// map.
//
// Marker rules (the contract between any map source and ego_probe; also in
// config/rover_monitor.yaml and at course_map's publisher):
//   - one LINE_STRIP marker per outline, action ADD, at least 2 points,
//     identity pose; the points are in header.frame_id, the map's fixed frame;
//   - ns = kind, text = label, color r/g/b = colour (0xRRGGBB; alpha is not
//     sent on), scale.x = width in metres;
//   - a closed outline repeats its first point at the end;
//   - an empty array means "no map".
// Left out (counted, the shapes that follow the rules are kept): other marker
// types or actions, markers with a pose other than the identity, markers in
// a frame other than the first kept marker's or in no frame, and markers
// with fewer than 2 points or a point that is not a finite number.
//
// No ROS graph dependencies (message structs only): the tests build it on its
// own.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <visualization_msgs/msg/marker_array.hpp>

namespace rover_monitor::ego
{

struct SemanticShape
{
  std::string kind;
  std::string label;
  uint32_t rgb{0};        // 0xRRGGBB
  float width{0.0f};      // m
  std::vector<float> xy;  // x0, y0, x1, y1, ... in the map's frame
};

struct SemanticMap
{
  uint32_t id{0};          // 0: no map
  std::string frame_id;    // empty: no map
  std::vector<SemanticShape> shapes;
  std::size_t points{0};   // over all shapes
};

// Markers left out, by rule, with the first one of each for the warning.
struct SemanticIgnored
{
  std::size_t other_type{0};      // not a LINE_STRIP with action ADD
  std::size_t not_identity{0};    // its pose is not the identity
  std::size_t other_frame{0};     // another frame than the first kept marker's, or none
  std::size_t bad_points{0};      // fewer than 2 points, or one that is not finite
  std::string other_type_example;
  std::string not_identity_example;
  std::string other_frame_example;
  std::string bad_points_example;
};

struct SemanticConversion
{
  // No map (id 0, no frame, no shapes) when nothing follows the rules or the
  // map is refused for its size.
  SemanticMap map;
  SemanticIgnored ignored;
  bool too_many_points{false};  // more than max_points: refused, never cut short
  std::size_t points{0};        // points of the markers that follow the rules
};

// The map in a MarkerArray, in the markers' order. A map with more than
// `max_points` points is refused whole.
SemanticConversion semantic_map_from_markers(
  const visualization_msgs::msg::MarkerArray & markers, std::size_t max_points);

// 0xRRGGBB of a colour with channels 0..1 (clamped, rounded).
uint32_t rgb_from_color(float r, float g, float b);

// FNV-1a (32 bit) over the frame and every shape's kind, label, rgb, width
// and points (lengths included, numbers as their little-endian bytes); 0
// becomes 1. The same map gives the same id on every machine and restart.
uint32_t semantic_map_id(const std::string & frame_id, const std::vector<SemanticShape> & shapes);

}  // namespace rover_monitor::ego
