#pragma once

// Plain helpers of the ego view (EgoProbe): the rover's outline from its URDF
// and the thinning of paths for the Control Center. No ROS graph needed, so
// they are tested on their own (test/test_ego_geometry.cpp).

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace rover_monitor
{
namespace ego
{

struct Point2
{
  double x{0.0};
  double y{0.0};
};

struct Wheel
{
  double x{0.0};       // centre, in base_link [m]
  double y{0.0};
  double radius{0.0};  // [m]
  double width{0.0};   // [m]
  bool steerable{false};
};

// The rover's outline in base_link, read from its URDF.
struct RoverGeometry
{
  std::string robot_name;
  std::vector<Wheel> wheels;
  bool has_body{false};
  double body_min_x{0.0};
  double body_max_x{0.0};
  double body_min_y{0.0};
  double body_max_y{0.0};
  double wheelbase_m{0.0};    // 0 when unknown
  double max_steer_rad{0.0};  // 0 when unknown
};

// Reads the outline from a URDF (the expanded XML that robot_state_publisher
// publishes on /robot_description), at zero joint positions:
//  - Wheels: links whose name contains "wheel" and that have a cylinder in
//    their collision model lying flat (axis not vertical): its centre,
//    radius and length (the width). A wheel is steerable when a revolute
//    joint turning about the vertical sits between it and base_link; the
//    smallest limit of those joints is max_steer_rad.
//  - Body: the boxes of base_link's own collision model, as one rectangle.
//  - Wheelbase: mean x of the steerable wheels minus mean x of the others.
// Returns nothing, and says why in *error (when given), if the URDF does not
// parse or has no link named base_link.
std::optional<RoverGeometry> geometry_from_urdf(
  const std::string & urdf_xml, const std::string & base_link, std::string * error = nullptr);

// Which points of a path to keep for the page: the first and the last, and
// in between each point at least `spacing` from the one kept before it, where
// spacing is min_spacing_m or more, so that at most max_points (at least 2)
// remain. Points that are not finite are left out. Returns indices into
// `points`, in order.
std::vector<std::size_t> thin_path(
  const std::vector<Point2> & points, double min_spacing_m, std::size_t max_points);

// Length of the polyline through the finite points [m].
double path_length(const std::vector<Point2> & points);

}  // namespace ego
}  // namespace rover_monitor
