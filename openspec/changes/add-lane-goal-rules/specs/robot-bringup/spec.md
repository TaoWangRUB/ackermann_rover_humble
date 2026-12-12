## ADDED Requirements

### Requirement: Frenet lane controller by default
`lane_controller` SHALL default to `frenet` in `robot_bringup.launch.py` and `nav2_bringup.launch.py`, and `scripts/start_sim_session.sh` SHALL default `--lane-controller` to `frenet` and always pass it on. With a route graph the lane trees then drive with `FollowLane`; `mppi` SHALL keep `FollowPath` (MPPI) on the lanes. Free-space trees SHALL keep MPPI, and without a route graph the launch SHALL be unchanged apart from an information line that the lane controller drives lane goals only.

#### Scenario: Session with a course
- **WHEN** a simulator session starts with a course that has lanes and no `--lane-controller`
- **THEN** lane goals SHALL drive with the Frenet controller and the session's status line SHALL say so

#### Scenario: No course
- **WHEN** the stack starts without a route graph
- **THEN** every goal SHALL drive with the `controller` argument's controller, as before
