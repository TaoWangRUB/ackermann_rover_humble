#include "ackermann_nav2_bringup/blind_zone_hold_node.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace ackermann_nav2_bringup
{

namespace
{
bool valid(const BlindZoneHoldParams & p)
{
  return p.near_distance_m > 0.0 && p.start_window_s > 0.0 && p.join_gap_deg >= 0.0 &&
         p.hold_timeout_s > 0.0;
}
}  // namespace

BlindZoneHoldNode::BlindZoneHoldNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("blind_zone_hold", options)
{
  BlindZoneHoldParams p;
  p.enabled = declare_parameter("enabled", p.enabled);
  p.near_distance_m = declare_parameter("near_distance_m", p.near_distance_m);
  p.start_window_s = declare_parameter("start_window_s", p.start_window_s);
  p.join_gap_deg = declare_parameter("join_gap_deg", p.join_gap_deg);
  p.hold_timeout_s = declare_parameter("hold_timeout_s", p.hold_timeout_s);
  const auto input = declare_parameter("input_topic", std::string("scan"));
  const auto output = declare_parameter("output_topic", std::string("scan_blind_zone_hold"));
  if (!valid(p)) {
    throw std::invalid_argument(
            "blind_zone_hold: near_distance_m, start_window_s and hold_timeout_s must be > 0, "
            "join_gap_deg >= 0");
  }
  hold_.setParams(p);

  // The camera's scan and Nav2's scan subscribers (costmap observation buffers, the collision
  // monitor) use the sensor data profile (best effort, depth 5); so does this node.
  pub_ = create_publisher<Scan>(output, rclcpp::SensorDataQoS());
  sub_ = create_subscription<Scan>(
    input, rclcpp::SensorDataQoS(), [this](Scan::ConstSharedPtr msg) {onScan(std::move(msg));});
  param_cb_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & ps) {return onSetParameters(ps);});

  RCLCPP_INFO(
    get_logger(),
    "%s -> %s: %s; a run starts on a ray last seen nearer than %.2f m along the camera's axis that "
    "turns blind within %.2f s, joins blind neighbours within %.2f deg, released when the camera "
    "sees the bearing again or after %.1f s",
    sub_->get_topic_name(), pub_->get_topic_name(), p.enabled ? "on" : "OFF (publishes nothing held)",
    p.near_distance_m, p.start_window_s, p.join_gap_deg, p.hold_timeout_s);
}

rcl_interfaces::msg::SetParametersResult BlindZoneHoldNode::onSetParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  BlindZoneHoldParams p = hold_.params();
  for (const auto & param : parameters) {
    const auto & name = param.get_name();
    if (name == "enabled") {
      p.enabled = param.as_bool();
    } else if (name == "near_distance_m") {
      p.near_distance_m = param.as_double();
    } else if (name == "start_window_s") {
      p.start_window_s = param.as_double();
    } else if (name == "join_gap_deg") {
      p.join_gap_deg = param.as_double();
    } else if (name == "hold_timeout_s") {
      p.hold_timeout_s = param.as_double();
    } else if (name == "input_topic" || name == "output_topic") {
      result.successful = false;
      result.reason = name + " cannot change at run time";
      return result;
    }
  }
  if (!valid(p)) {
    result.successful = false;
    result.reason = "near_distance_m, start_window_s, hold_timeout_s must be > 0, join_gap_deg >= 0";
    return result;
  }
  if (p.enabled != hold_.params().enabled) {
    RCLCPP_WARN(get_logger(), "blind-zone hold switched %s", p.enabled ? "on" : "OFF");
  }
  hold_.setParams(p);
  return result;
}

void BlindZoneHoldNode::onScan(Scan::ConstSharedPtr msg)
{
  ScanGeometry g;
  g.angle_min = msg->angle_min;
  g.angle_increment = msg->angle_increment;
  g.range_min = msg->range_min;
  g.range_max = msg->range_max;
  const double stamp_s = rclcpp::Time(msg->header.stamp).seconds();
  auto r = hold_.update(stamp_s, msg->ranges, g);

  auto out = std::make_unique<Scan>();
  out->header = msg->header;
  out->angle_min = msg->angle_min;
  out->angle_max = msg->angle_max;
  out->angle_increment = msg->angle_increment;
  out->time_increment = msg->time_increment;
  out->scan_time = msg->scan_time;
  out->range_min = msg->range_min;
  out->range_max = msg->range_max;
  out->ranges = std::move(r.held);
  pub_->publish(std::move(out));

  if (r.reset) {
    RCLCPP_INFO(get_logger(), "scan geometry changed or time went back: state reset");
  }
  for (const auto & grp : r.started_groups) {
    RCLCPP_INFO(
      get_logger(),
      "holding %zu rays at %+.1f..%+.1f deg, %.2f..%.2f m: seen close, then blind (stamp %.3f)",
      grp.rays, grp.bearing_min_deg, grp.bearing_max_deg, grp.range_min_m, grp.range_max_m,
      stamp_s);
  }
  for (const auto & grp : r.timed_out_groups) {
    RCLCPP_WARN(
      get_logger(),
      "released %zu rays at %+.1f..%+.1f deg, %.2f..%.2f m after %.1f s blind (held since stamp "
      "%.3f, now %.3f): hold_timeout_s; what may still be there is no longer held",
      grp.rays, grp.bearing_min_deg, grp.bearing_max_deg, grp.range_min_m, grp.range_max_m,
      stamp_s - grp.run_start_s, grp.run_start_s, stamp_s);
  }
  if (held_before_ > 0 && r.held_count == 0 && r.timed_out_groups.empty()) {
    RCLCPP_INFO(get_logger(), "hold over: the camera sees the bearings again (stamp %.3f)", stamp_s);
  }
  held_before_ = r.held_count;
}

}  // namespace ackermann_nav2_bringup

RCLCPP_COMPONENTS_REGISTER_NODE(ackermann_nav2_bringup::BlindZoneHoldNode)
