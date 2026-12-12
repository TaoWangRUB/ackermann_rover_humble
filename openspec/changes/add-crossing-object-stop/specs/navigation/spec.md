## ADDED Requirements

### Requirement: The lane controller stops for an object coming into its path
With `run_out_watch` true the lane controller FollowLane SHALL follow the hits of the scan on
`run_out_scan_topic` that lie beside the band its footprint sweeps (up to `run_out_width_m`
outside it) and ahead of the footprint's front (up to `collision_check_length_m`), in the
costmap's frame, from scan to scan. For a group of hits whose gap to the band shrinks at
`run_out_min_speed_mps` or more over at least `run_out_min_time_s`, and that would enter the band
no later than `run_out_time_margin_s` after the rover has passed its station (and within
`run_out_horizon_s`), FollowLane SHALL plan its obstacle stop before a line across the road at
the group's station, SHALL hold there, and SHALL drive on once the line is gone. A line SHALL
stay for `run_out_hold_s` after its group last qualified. With lane borrowing on, FollowLane
SHALL NOT pass a stop line through the oncoming lane. The package default of `run_out_watch`
SHALL be false, and with it false FollowLane SHALL behave exactly as without this change.

#### Scenario: A walker crosses
- **WHEN** a 0.10 m box walks toward the lane at 0.15 m/s from 0.23 m outside the band while the
  rover approaches at 2.0 m/s and the box comes into the scan's range 2.5 m ahead of the camera
- **THEN** FollowLane SHALL command braking before the box is inside the band, SHALL stop
  without touching it, and SHALL drive on after the box has left the band

#### Scenario: A standing object beside the lane
- **WHEN** the rover drives past a box that stands beside the lane, on a straight and in a curve
- **THEN** no stop line SHALL be set and the speed SHALL equal the speed without the watch

#### Scenario: A correction of the localisation
- **WHEN** the transform from the path's frame to the costmap's frame jumps by 0.03 m between two
  control cycles while a box stands beside the lane
- **THEN** no stop line SHALL be set

#### Scenario: Package defaults
- **WHEN** the plugin is configured with no parameters set
- **THEN** `run_out_watch` SHALL be false, no scan SHALL be subscribed for it, and every earlier
  closed-loop and plugin test SHALL give the same numbers as before
