"""A small ROS graph for the session_wait.py test; runs until it is stopped.

- /fake_talker publishes /fake/data (std_msgs/Int32, best effort, 10 Hz) and the latched
  /fake/status (std_msgs/String, reliable, transient local), as the localizer's status is;
- /fake_lifecycle answers /fake_lifecycle/get_state with "active" (a lifecycle node's service
  without the lifecycle);
- a static transform course -> map.
Prints READY once everything is set up.
"""

import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32, String
from tf2_ros import StaticTransformBroadcaster


def main():
    rclpy.init()
    talker = rclpy.create_node('fake_talker')
    data = talker.create_publisher(Int32, '/fake/data', QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    status = talker.create_publisher(String, '/fake/status', QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    status.publish(String(data='position=confirmed;source=place;sigma=0.02'))
    count = [0]

    def tick():
        count[0] += 1
        data.publish(Int32(data=count[0]))

    talker.create_timer(0.1, tick)

    life = rclpy.create_node('fake_lifecycle')

    def get_state(_req, res):
        res.current_state = State(id=State.PRIMARY_STATE_ACTIVE, label='active')
        return res

    life.create_service(GetState, '/fake_lifecycle/get_state', get_state)

    tf = StaticTransformBroadcaster(talker)
    t = TransformStamped()
    t.header.stamp = talker.get_clock().now().to_msg()
    t.header.frame_id = 'course'
    t.child_frame_id = 'map'
    t.transform.translation.x = 1.0
    t.transform.rotation.w = 1.0
    tf.sendTransform(t)

    ex = SingleThreadedExecutor()
    ex.add_node(talker)
    ex.add_node(life)
    print('READY', flush=True)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
