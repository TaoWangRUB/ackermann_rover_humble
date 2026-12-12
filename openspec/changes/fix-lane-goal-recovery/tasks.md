# Lane goal recovery: task tracker

## 1. Goal held in the route's frame
- [x] 1.1 BT action `HoldGoalInFrame` (`ackermann_lane_goal_bt_nodes`): conversion at the goal's stamp, latest as fallback, zero stamp, held per goal, pass-through without a transform.
- [x] 1.2 Both lane trees: `ComputeRoute` and `EndPathAtGoal` read `{route_goal}`; frame `{route_frame}`.
- [x] 1.3 Launch helper passes the route server's `route_frame` to bt_navigator; the lane navigator puts it on the blackboard.

## 2. No costmap clear in the lane trees
- [x] 2.1 Forward-only: wait; reversible: wait and back up, taking turns; header comments say why.

## 3. Tests and simulator
- [x] 3.1 Node tests (`HoldGoal.*`), tree tests (route goal in `course` with a zero stamp, identical pose on a retry, no clear), launch tests (`route_frame`, tree wiring); colcon test of `ackermann_nav2_bringup` green.
- [x] 3.2 Simulator: box stays, box leaves during the recovery, box leaves early, no box (results in design.md; with the box staying, a later approach stopped up to 0.028 m beyond the first stop, within the collision check's 0.05 m step).
