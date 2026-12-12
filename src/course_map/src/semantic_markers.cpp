#include "course_map/semantic_markers.hpp"

#include <cmath>

namespace course_map
{

namespace
{

bool fail(std::string * error, const std::string & what)
{
  if (error) {
    *error = what;
  }
  return false;
}

}  // namespace

bool semantic_markers(
  const SemanticMapParams & params, const std::string & frame_id,
  visualization_msgs::msg::MarkerArray & out, std::string * error)
{
  out.markers.clear();
  const std::size_t n = params.size();
  if (params.labels.size() != n || params.rgb.size() != n || params.widths.size() != n ||
    params.point_counts.size() != n)
  {
    return fail(error, "semantic_kinds, semantic_labels, semantic_rgb, semantic_widths and "
             "semantic_point_counts must be of equal length (" + std::to_string(n) + ", " +
             std::to_string(params.labels.size()) + ", " + std::to_string(params.rgb.size()) + ", " +
             std::to_string(params.widths.size()) + ", " +
             std::to_string(params.point_counts.size()) + ")");
  }
  if (n > 0 && frame_id.empty()) {
    return fail(error, "no frame for the semantic map");
  }
  std::size_t total = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const std::string what = "outline " + std::to_string(i) + " (" + params.kinds[i] + ")";
    if (params.point_counts[i] < 2) {
      return fail(error, what + ": " + std::to_string(params.point_counts[i]) +
               " points, needs at least 2");
    }
    if (params.rgb[i] < 0 || params.rgb[i] > 0xFFFFFF) {
      return fail(error, what + ": colour " + std::to_string(params.rgb[i]) +
               " is outside 0..0xFFFFFF");
    }
    if (!std::isfinite(params.widths[i]) || params.widths[i] < 0.0) {
      return fail(error, what + ": width must be a finite number >= 0");
    }
    total += static_cast<std::size_t>(params.point_counts[i]);
  }
  if (params.xy.size() != 2 * total) {
    return fail(error, "semantic_xy holds " + std::to_string(params.xy.size()) +
             " values, the point counts need " + std::to_string(2 * total));
  }
  for (const double v : params.xy) {
    if (!std::isfinite(v)) {
      return fail(error, "semantic_xy holds a value that is not a finite number");
    }
  }

  out.markers.reserve(n);
  std::size_t next = 0;
  for (std::size_t i = 0; i < n; ++i) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;  // stamp 0: a fixed map
    m.ns = params.kinds[i];
    m.id = static_cast<int32_t>(i);
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = params.widths[i];
    const auto rgb = static_cast<uint32_t>(params.rgb[i]);
    m.color.r = static_cast<float>((rgb >> 16) & 0xFF) / 255.0f;
    m.color.g = static_cast<float>((rgb >> 8) & 0xFF) / 255.0f;
    m.color.b = static_cast<float>(rgb & 0xFF) / 255.0f;
    m.color.a = 1.0f;
    m.text = params.labels[i];
    const auto count = static_cast<std::size_t>(params.point_counts[i]);
    m.points.resize(count);
    for (std::size_t k = 0; k < count; ++k, ++next) {
      m.points[k].x = params.xy[2 * next];
      m.points[k].y = params.xy[2 * next + 1];
    }
    out.markers.push_back(std::move(m));
  }
  return true;
}

}  // namespace course_map
