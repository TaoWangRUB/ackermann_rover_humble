#!/usr/bin/env python3
"""Keep the followed lane path visible as the global plan while a goal is active.

The on-lanes trees publish the path FollowPath follows once per route (once per
goal): the route server's dense path, cut or extended so that it ends at the
goal (the EndPathAtGoal node), on lane_plan. Consumers of /plan
(the Control Center's ego view through rover_monitor, RViz) treat a plan that
is a few seconds old as gone, because the free-space planner replans every
second. This node republishes the latest route on /plan once a second as long
as NavigateToPose has an active goal, and stops when the goal ends, so a
finished goal does not leave its route on the screen.
"""

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)


class RoutePlanRelay(Node):
    def __init__(self):
        super().__init__('route_plan_relay')
        self.declare_parameter('in_topic', 'lane_plan')
        self.declare_parameter('out_topic', 'plan')
        self.declare_parameter('status_topic', 'navigate_to_pose/_action/status')
        self.declare_parameter('rate_hz', 1.0)
        self.path = None
        self.active = False
        self.pub = self.create_publisher(Path, self.get_parameter('out_topic').value, 10)
        self.create_subscription(Path, self.get_parameter('in_topic').value, self.on_path, 10)
        # Action status topics are transient local, reliable.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, self.get_parameter('status_topic').value, self.on_status, qos)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.on_timer)

    def on_path(self, msg):
        self.path = msg
        self.pub.publish(msg)   # at once; the timer repeats it

    def on_status(self, msg):
        active = any(s.status in ACTIVE for s in msg.status_list)
        if self.active and not active:
            self.path = None    # the goal ended: the route goes with it
        self.active = active

    def on_timer(self):
        if self.active and self.path is not None:
            self.pub.publish(self.path)


def main():
    rclpy.init()
    node = RoutePlanRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
