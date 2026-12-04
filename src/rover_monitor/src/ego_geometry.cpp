#include "rover_monitor/ego_geometry.hpp"

#include <urdf/model.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <memory>

namespace rover_monitor
{
namespace ego
{

namespace
{

// A rigid transform made of urdfdom's own types.
struct Frame
{
  urdf::Vector3 p{0.0, 0.0, 0.0};
  urdf::Rotation r;  // identity
};

urdf::Vector3 add(const urdf::Vector3 & a, const urdf::Vector3 & b)
{
  return urdf::Vector3(a.x + b.x, a.y + b.y, a.z + b.z);
}

urdf::Vector3 apply(const Frame & f, const urdf::Vector3 & v)
{
  return add(f.p, f.r * v);
}

Frame compose(const Frame & a, const Frame & b)
{
  Frame out;
  out.p = apply(a, b.p);
  out.r = a.r * b.r;
  return out;
}

Frame inverse(const Frame & f)
{
  Frame out;
  out.r = f.r.GetInverse();
  const urdf::Vector3 rotated = out.r * f.p;
  out.p = urdf::Vector3(-rotated.x, -rotated.y, -rotated.z);
  return out;
}

Frame from_pose(const urdf::Pose & pose)
{
  Frame out;
  out.p = pose.position;
  out.r = pose.rotation;
  return out;
}

// Where `link` sits relative to the root of the URDF, at zero joint positions.
Frame root_from_link(urdf::LinkConstSharedPtr link)
{
  Frame result;
  while (link && link->parent_joint) {
    result = compose(from_pose(link->parent_joint->parent_to_joint_origin_transform), result);
    link = link->getParent();
  }
  return result;
}

bool contains_wheel(const std::string & name)
{
  std::string lower(name);
  std::transform(lower.begin(), lower.end(), lower.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return lower.find("wheel") != std::string::npos;
}

std::vector<urdf::CollisionSharedPtr> collisions_of(const urdf::Link & link)
{
  if (!link.collision_array.empty()) {
    return link.collision_array;
  }
  if (link.collision) {
    return {link.collision};
  }
  return {};
}

}  // namespace

std::optional<RoverGeometry> geometry_from_urdf(
  const std::string & urdf_xml, const std::string & base_link, std::string * error)
{
  auto fail = [error](const std::string & why) -> std::optional<RoverGeometry> {
      if (error) {*error = why;}
      return std::nullopt;
    };

  urdf::Model model;
  if (urdf_xml.empty() || !model.initString(urdf_xml)) {
    return fail("the URDF could not be parsed");
  }
  const urdf::LinkConstSharedPtr base = model.getLink(base_link);
  if (!base) {
    return fail("the URDF has no link named '" + base_link + "'");
  }

  RoverGeometry geometry;
  geometry.robot_name = model.getName();
  const Frame base_from_root = inverse(root_from_link(base));

  std::vector<urdf::LinkSharedPtr> links;
  model.getLinks(links);
  double smallest_steer_limit = std::numeric_limits<double>::infinity();
  for (const auto & link : links) {
    if (!link || link->name == base_link || !contains_wheel(link->name)) {
      continue;
    }
    const Frame base_from_link = compose(base_from_root, root_from_link(link));
    for (const auto & collision : collisions_of(*link)) {
      const auto cylinder = collision && collision->geometry ?
        std::dynamic_pointer_cast<urdf::Cylinder>(collision->geometry) : nullptr;
      if (!cylinder || cylinder->radius <= 0.0) {
        continue;
      }
      const Frame base_from_cylinder = compose(base_from_link, from_pose(collision->origin));
      // A cylinder's axis is its own z. A wheel rolls on a flat axis.
      const urdf::Vector3 axis = base_from_cylinder.r * urdf::Vector3(0.0, 0.0, 1.0);
      if (std::abs(axis.z) > 0.7) {
        continue;
      }

      Wheel wheel;
      wheel.x = base_from_cylinder.p.x;
      wheel.y = base_from_cylinder.p.y;
      wheel.radius = cylinder->radius;
      wheel.width = cylinder->length;

      // A revolute joint about the vertical between the wheel and base_link
      // steers it. The joint axis is given in the joint's child frame.
      urdf::LinkConstSharedPtr child = link;
      while (child && child->name != base_link && child->parent_joint) {
        const auto & joint = child->parent_joint;
        if (joint->type == urdf::Joint::REVOLUTE) {
          const Frame base_from_child = compose(base_from_root, root_from_link(child));
          const urdf::Vector3 joint_axis = base_from_child.r * joint->axis;
          if (std::abs(joint_axis.z) > 0.9) {
            wheel.steerable = true;
            if (joint->limits) {
              const double limit = std::min(std::abs(joint->limits->lower),
                  std::abs(joint->limits->upper));
              if (limit > 0.0) {
                smallest_steer_limit = std::min(smallest_steer_limit, limit);
              }
            }
          }
        }
        child = child->getParent();
      }
      geometry.wheels.push_back(wheel);
      break;  // one cylinder per wheel link
    }
  }
  if (std::isfinite(smallest_steer_limit)) {
    geometry.max_steer_rad = smallest_steer_limit;
  }

  // The body: base_link's own collision boxes, as one rectangle.
  for (const auto & collision : collisions_of(*base)) {
    const auto box = collision && collision->geometry ?
      std::dynamic_pointer_cast<urdf::Box>(collision->geometry) : nullptr;
    if (!box) {
      continue;
    }
    const Frame base_from_box = from_pose(collision->origin);
    for (int corner = 0; corner < 8; ++corner) {
      const urdf::Vector3 local(
        ((corner & 1) ? 0.5 : -0.5) * box->dim.x,
        ((corner & 2) ? 0.5 : -0.5) * box->dim.y,
        ((corner & 4) ? 0.5 : -0.5) * box->dim.z);
      const urdf::Vector3 point = apply(base_from_box, local);
      if (!geometry.has_body) {
        geometry.body_min_x = geometry.body_max_x = point.x;
        geometry.body_min_y = geometry.body_max_y = point.y;
        geometry.has_body = true;
      }
      geometry.body_min_x = std::min(geometry.body_min_x, point.x);
      geometry.body_max_x = std::max(geometry.body_max_x, point.x);
      geometry.body_min_y = std::min(geometry.body_min_y, point.y);
      geometry.body_max_y = std::max(geometry.body_max_y, point.y);
    }
  }

  double steer_x = 0.0;
  double fixed_x = 0.0;
  int steer_count = 0;
  int fixed_count = 0;
  for (const auto & wheel : geometry.wheels) {
    if (wheel.steerable) {
      steer_x += wheel.x;
      ++steer_count;
    } else {
      fixed_x += wheel.x;
      ++fixed_count;
    }
  }
  if (steer_count > 0 && fixed_count > 0) {
    geometry.wheelbase_m = std::abs(steer_x / steer_count - fixed_x / fixed_count);
  }
  return geometry;
}

std::vector<std::size_t> thin_path(
  const std::vector<Point2> & points, double min_spacing_m, std::size_t max_points)
{
  max_points = std::max<std::size_t>(max_points, 2);
  std::vector<std::size_t> finite;
  finite.reserve(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (std::isfinite(points[i].x) && std::isfinite(points[i].y)) {
      finite.push_back(i);
    }
  }
  if (finite.size() <= 2) {
    return finite;
  }

  auto distance = [&points](std::size_t a, std::size_t b) {
      return std::hypot(points[a].x - points[b].x, points[a].y - points[b].y);
    };
  double total = 0.0;
  for (std::size_t k = 1; k < finite.size(); ++k) {
    total += distance(finite[k - 1], finite[k]);
  }
  if (total <= 0.0) {
    return {finite.front(), finite.back()};
  }

  // Kept points are at least `spacing` apart in a straight line, so at least
  // that far apart along the path: at most total / spacing + 1 of them, plus
  // the last point.
  const double spacing = std::max(
    std::isfinite(min_spacing_m) ? min_spacing_m : 0.0,
    total / static_cast<double>(max_points - 1));
  // A point exactly `spacing` away counts as far enough, rounding included.
  constexpr double kTolerance = 1e-9;
  std::vector<std::size_t> kept{finite.front()};
  for (std::size_t k = 1; k + 1 < finite.size(); ++k) {
    if (distance(finite[k], kept.back()) + kTolerance >= spacing) {
      kept.push_back(finite[k]);
    }
  }
  kept.push_back(finite.back());
  while (kept.size() > max_points) {
    kept.erase(kept.end() - 2);  // the last point in between
  }
  return kept;
}

double path_length(const std::vector<Point2> & points)
{
  double total = 0.0;
  const Point2 * previous = nullptr;
  for (const auto & point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      continue;
    }
    if (previous) {
      total += std::hypot(point.x - previous->x, point.y - previous->y);
    }
    previous = &point;
  }
  return total;
}

}  // namespace ego
}  // namespace rover_monitor
