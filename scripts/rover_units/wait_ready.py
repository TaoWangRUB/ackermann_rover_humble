#!/usr/bin/env python3
"""Wait until a component's inputs really flow, then exit 0.

Runs in the container as ExecStartPre of a rover unit (through unit_exec.sh, so
unit_stop.sh can end it), in place of launching the component and timing out:

    wait_ready.py --odom /t265/odom_base \
                  --message /d435i/color/camera_info:sensor_msgs/msg/CameraInfo \
                  --latched /map:nav_msgs/msg/OccupancyGrid

  --odom TOPIC          valid odometry: COUNT messages in a row whose pose is
                        finite (a T265 that lost tracking sends NaN or nothing)
  --message TOPIC:TYPE  at least one message arrives
  --latched TOPIC:TYPE  at least one message on a transient-local topic
  --timeout S           give up after S seconds (default 0: wait without limit)

All conditions must hold. While waiting, it reports what is still missing every
REPORT seconds, so `journalctl -u rover-<x>` shows why a unit has not started.
"""
import argparse
import math
import os
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from rosidl_runtime_py.utilities import get_message

LATCHED_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)


def pose_is_finite(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))


def split_topic_type(spec):
    topic, sep, type_name = spec.partition(':')
    if not sep or not topic or not type_name:
        raise argparse.ArgumentTypeError(f"expected TOPIC:TYPE, got '{spec}'")
    return topic, type_name


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--odom', action='append', default=[], metavar='TOPIC')
    parser.add_argument('--message', action='append', default=[], type=split_topic_type,
                        metavar='TOPIC:TYPE')
    parser.add_argument('--latched', action='append', default=[], type=split_topic_type,
                        metavar='TOPIC:TYPE')
    parser.add_argument('--count', type=int, default=10,
                        help='finite odometry messages in a row (default 10)')
    parser.add_argument('--timeout', type=float, default=0.0)
    parser.add_argument('--report', type=float, default=600.0,
                        help='seconds between "still waiting" lines (default 600)')
    args = parser.parse_args()
    if not (args.odom or args.message or args.latched):
        parser.error('nothing to wait for')

    def log(text):
        print(f'[wait_ready] {text}', flush=True)

    rclpy.init()
    node = rclpy.create_node(f'wait_ready_{os.getpid()}')
    # name -> state; a condition holds when state['ok'] is True
    conditions = {}

    for topic in args.odom:
        state = conditions[f'valid odometry on {topic}'] = {
            'ok': False, 'good': 0, 'seen': 0, 'nan': 0}

        def on_odom(msg, state=state):
            state['seen'] += 1
            if pose_is_finite(msg):
                state['good'] += 1
                if state['good'] >= args.count:
                    state['ok'] = True
            else:
                state['good'] = 0
                state['nan'] += 1
        node.create_subscription(Odometry, topic, on_odom, qos_profile_sensor_data)

    for (topic, type_name), qos, kind in (
            [(spec, qos_profile_sensor_data, 'a message') for spec in args.message]
            + [(spec, LATCHED_QOS, 'a latched message') for spec in args.latched]):
        state = conditions[f'{kind} on {topic}'] = {'ok': False}

        def on_message(_msg, state=state):
            state['ok'] = True
        node.create_subscription(get_message(type_name), topic, on_message, qos)

    def missing():
        parts = []
        for name, state in conditions.items():
            if state['ok']:
                continue
            if 'seen' in state:
                name += f" ({state['seen']} messages so far, {state['nan']} with NaN)"
            parts.append(name)
        return parts

    limit = f'timeout {args.timeout:.0f} s' if args.timeout > 0 else 'no time limit'
    log(f"waiting for {'; '.join(conditions)} ({limit})")
    start = time.monotonic()
    next_report = start + args.report
    code = 0
    try:
        while missing():
            rclpy.spin_once(node, timeout_sec=0.5)
            now = time.monotonic()
            if args.timeout > 0 and now - start > args.timeout:
                log(f"TIMEOUT after {args.timeout:.0f} s, still missing: {'; '.join(missing())}")
                code = 1
                break
            if now >= next_report:
                log(f"still waiting after {(now - start) / 60:.0f} min for: {'; '.join(missing())}")
                next_report = now + args.report
        else:
            log(f'ready after {time.monotonic() - start:.0f} s')
    except (KeyboardInterrupt, ExternalShutdownException):
        log('stopped while waiting')
        code = 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
