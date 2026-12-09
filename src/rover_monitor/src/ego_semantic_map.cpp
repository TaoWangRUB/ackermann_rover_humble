#include "rover_monitor/ego_semantic_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace rover_monitor::ego
{

namespace
{

using visualization_msgs::msg::Marker;

std::string describe(const Marker & m)
{
  return "ns '" + m.ns + "' id " + std::to_string(m.id) + " in '" + m.header.frame_id + "'";
}

void note(std::size_t & count, std::string & example, const Marker & m)
{
  if (count++ == 0) {
    example = describe(m);
  }
}

bool identity(const geometry_msgs::msg::Pose & pose)
{
  constexpr double kTol = 1e-9;
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  if (std::abs(p.x) > kTol || std::abs(p.y) > kTol || std::abs(p.z) > kTol) {
    return false;
  }
  // (0, 0, 0, -1) is the same rotation.
  return std::abs(q.x) <= kTol && std::abs(q.y) <= kTol && std::abs(q.z) <= kTol &&
         std::abs(std::abs(q.w) - 1.0) <= kTol;
}

class Fnv1a
{
public:
  void bytes(const void * data, std::size_t size)
  {
    const auto * p = static_cast<const uint8_t *>(data);
    for (std::size_t i = 0; i < size; ++i) {
      hash_ ^= p[i];
      hash_ *= 16777619u;
    }
  }
  void u32(uint32_t v)
  {
    const uint8_t b[4] = {
      static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8),
      static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 24)};
    bytes(b, 4);
  }
  void f32(float v)
  {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    u32(bits);
  }
  void str(const std::string & s)
  {
    u32(static_cast<uint32_t>(s.size()));
    bytes(s.data(), s.size());
  }
  uint32_t value() const {return hash_;}

private:
  uint32_t hash_{2166136261u};
};

}  // namespace

uint32_t rgb_from_color(float r, float g, float b)
{
  auto channel = [](float c) -> uint32_t {
      if (!std::isfinite(c)) {
        return 0;
      }
      return static_cast<uint32_t>(std::lround(std::clamp(c, 0.0f, 1.0f) * 255.0f));
    };
  return (channel(r) << 16) | (channel(g) << 8) | channel(b);
}

uint32_t semantic_map_id(const std::string & frame_id, const std::vector<SemanticShape> & shapes)
{
  Fnv1a h;
  h.str(frame_id);
  h.u32(static_cast<uint32_t>(shapes.size()));
  for (const auto & s : shapes) {
    h.str(s.kind);
    h.str(s.label);
    h.u32(s.rgb);
    h.f32(s.width);
    h.u32(static_cast<uint32_t>(s.xy.size()));
    for (const float v : s.xy) {
      h.f32(v);
    }
  }
  return h.value() == 0 ? 1u : h.value();
}

SemanticConversion semantic_map_from_markers(
  const visualization_msgs::msg::MarkerArray & markers, std::size_t max_points)
{
  SemanticConversion out;
  std::string frame;
  std::vector<SemanticShape> shapes;
  for (const auto & m : markers.markers) {
    if (m.type != Marker::LINE_STRIP || m.action != Marker::ADD) {
      note(out.ignored.other_type, out.ignored.other_type_example, m);
      continue;
    }
    if (!identity(m.pose)) {
      note(out.ignored.not_identity, out.ignored.not_identity_example, m);
      continue;
    }
    if (m.header.frame_id.empty() || (!frame.empty() && m.header.frame_id != frame)) {
      note(out.ignored.other_frame, out.ignored.other_frame_example, m);
      continue;
    }
    const bool finite_points = std::all_of(m.points.begin(), m.points.end(),
        [](const geometry_msgs::msg::Point & p) {return std::isfinite(p.x) && std::isfinite(p.y);});
    if (m.points.size() < 2 || !finite_points) {
      note(out.ignored.bad_points, out.ignored.bad_points_example, m);
      continue;
    }
    if (frame.empty()) {
      frame = m.header.frame_id;
    }
    SemanticShape s;
    s.kind = m.ns;
    s.label = m.text;
    s.rgb = rgb_from_color(m.color.r, m.color.g, m.color.b);
    s.width = (std::isfinite(m.scale.x) && m.scale.x > 0.0) ? static_cast<float>(m.scale.x) : 0.0f;
    s.xy.reserve(2 * m.points.size());
    for (const auto & p : m.points) {
      s.xy.push_back(static_cast<float>(p.x));
      s.xy.push_back(static_cast<float>(p.y));
    }
    out.points += m.points.size();
    shapes.push_back(std::move(s));
  }
  if (shapes.empty()) {
    return out;
  }
  if (out.points > max_points) {
    out.too_many_points = true;
    return out;
  }
  out.map.frame_id = frame;
  out.map.points = out.points;
  out.map.id = semantic_map_id(frame, shapes);
  out.map.shapes = std::move(shapes);
  return out;
}

}  // namespace rover_monitor::ego
