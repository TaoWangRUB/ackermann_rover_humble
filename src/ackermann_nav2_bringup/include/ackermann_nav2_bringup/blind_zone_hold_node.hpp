// BlindZoneHoldNode: the blind-zone hold (blind_zone_hold.hpp) as an extra obstacle source for Nav2.
//
//   /scan (input_topic) -> rule -> /scan_blind_zone_hold (output_topic)
//
// The output is a sensor_msgs/LaserScan with the input's header, angles, timing and range limits,
// carrying only the held rays at their held range (NaN elsewhere). It is published for every input
// scan, also when nothing is held and when the hold is switched off (enabled false: all NaN), so
// the collision monitor, which lists it as a source with a source_timeout, always gets fresh data
// while /scan flows. /scan itself is not touched (RTAB-Map and the others read it).
// Both costmaps take the output as a marking-only source; the collision monitor as a second scan.
//
// Log: INFO when a run starts (bearings, held range), INFO when the last held ray is released by
// the camera's view, WARN when a run is released by hold_timeout_s (bearings, held range, start).
//
// Parameters: enabled, near_distance_m, start_window_s, join_gap_deg, hold_timeout_s (see
// BlindZoneHoldParams; enabled can be changed at run time), input_topic, output_topic.
#ifndef ACKERMANN_NAV2_BRINGUP__BLIND_ZONE_HOLD_NODE_HPP_
#define ACKERMANN_NAV2_BRINGUP__BLIND_ZONE_HOLD_NODE_HPP_

#include <vector>

#include "ackermann_nav2_bringup/blind_zone_hold.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace ackermann_nav2_bringup
{

class BlindZoneHoldNode : public rclcpp::Node
{
public:
  explicit BlindZoneHoldNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  const BlindZoneHoldParams & params() const {return hold_.params();}

private:
  using Scan = sensor_msgs::msg::LaserScan;

  void onScan(Scan::ConstSharedPtr msg);
  rcl_interfaces::msg::SetParametersResult onSetParameters(
    const std::vector<rclcpp::Parameter> & parameters);

  BlindZoneHold hold_;
  std::size_t held_before_{0};
  std::vector<float> ranges_;

  rclcpp::Publisher<Scan>::SharedPtr pub_;
  rclcpp::Subscription<Scan>::SharedPtr sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__BLIND_ZONE_HOLD_NODE_HPP_
