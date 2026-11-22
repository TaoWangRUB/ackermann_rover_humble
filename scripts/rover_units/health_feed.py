#!/usr/bin/env python3
"""Health feed of the rover supervisor: one JSON line a second on stdout.

Runs in the container (the supervisor on the host has no ROS), started by
supervisor.py through unit_exec.sh like every other component:

    unit_exec.sh supervisor-feed -- python3 -u \\
        /workspace/scripts/rover_units/health_feed.py --exit-with-pid <supervisor>

It is cheap on purpose: one subscription to /monitor/health (2 Hz, about 1 kB)
and one to /px4_modes/announce (one short string every 5 s). No images, no
odometry, no IMU: what the cameras deliver is rover_monitor's business, and
this only reads its verdict.

A line (every key is always there; null where nothing is known):

    {"up": 41.0,                  seconds this feed has run
     "health_age": 0.3,           seconds since the last /monitor/health; null: none yet
     "px4": {"connected": true, "armed": false, "nav_state": 23, "status_valid": true},
     "cams": {"d435i": {"connected": true, "fps": 7.0, "depth_fps": 6.0,
                        "imu": true, "odom": false, "brightness": 26.1},
              "t265": {...}},
     "nav2": {"available": true, "stale": false},
     "tf_age_ms": -92.0,          age of the map -> odom transform; -1.0: none
     "readiness": {"state": "READY", "drive_mode_state": "active", "codes": []},
     "announce_age": 2.1,         seconds since the last /px4_modes/announce; null: none yet
     "announce": "RoverManual:23"}

A line is printed every second whether health arrives or not: silence of the
monitor shows as a growing health_age, silence of this feed as no line at all,
and the supervisor treats the two differently.

The health message is read field by field with defaults, because it grows:
`brightness`, `status_valid` and `readiness` are newer than this file's first
version, and a monitor built before or after them must both work.
"""
import argparse
import json
import math
import os
import sys
import time

HEALTH_TOPIC = '/monitor/health'
ANNOUNCE_TOPIC = '/px4_modes/announce'
# What the aggregator puts in when rover_monitor's telemetry part, which
# watches Nav2, has not reported for 2 s (aggregator.cpp).
NAV2_STALE_ERROR_CODE = 8
NAV2_STALE_LABEL = 'STALE'


def _number(value, digits=1):
    """A finite float rounded for the line, or None (JSON has no NaN)."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number):
        return None
    return round(number, digits)


def _flag(value):
    return value if isinstance(value, bool) else None


def _text(value, limit=64):
    return value[:limit] if isinstance(value, str) else ''


def health_to_dict(msg):
    """The part of a rover_monitor/RoverHealth message the supervisor uses.

    Never raises on a missing field: an older or newer message gives null (or
    the documented default) for what it does not have.
    """
    px4 = getattr(msg, 'px4', None)
    nav2 = getattr(msg, 'nav2', None)
    readiness = getattr(msg, 'readiness', None)

    cams = {}
    for cam in getattr(msg, 'cameras', None) or ():
        camera_id = _text(getattr(cam, 'camera_id', ''))
        if not camera_id:
            continue
        cams[camera_id] = {
            'connected': _flag(getattr(cam, 'connected', None)),
            'fps': _number(getattr(cam, 'stream_fps', None)),
            'depth_fps': _number(getattr(cam, 'depth_fps', None)),
            'imu': _flag(getattr(cam, 'imu_active', None)),
            'odom': _flag(getattr(cam, 'odom_active', None)),
            # -1: not measured, also for a monitor that does not measure it.
            'brightness': _number(getattr(cam, 'brightness', -1.0)),
        }

    codes = []
    for item in getattr(readiness, 'items', None) or ():
        code = _text(getattr(item, 'code', ''))
        if code:
            codes.append(code)

    nav_state = getattr(px4, 'nav_state', None)
    return {
        'px4': {
            'connected': _flag(getattr(px4, 'connected', None)),
            'armed': _flag(getattr(px4, 'armed', None)),
            'nav_state': nav_state if isinstance(nav_state, int) else None,
            # null from a monitor that does not say whether armed is current.
            'status_valid': _flag(getattr(px4, 'status_valid', None)),
        },
        'cams': cams,
        'nav2': {
            'available': _flag(getattr(nav2, 'available', None)),
            'stale': (getattr(nav2, 'error_code', 0) == NAV2_STALE_ERROR_CODE
                      or getattr(nav2, 'goal_status_label', '') == NAV2_STALE_LABEL),
        },
        'tf_age_ms': _number(getattr(msg, 'slam_latency_ms', None)),
        'readiness': {
            'state': _text(getattr(readiness, 'state', '')),
            'drive_mode_state': _text(getattr(readiness, 'drive_mode_state', '')),
            'codes': codes,
        },
    }


EMPTY_HEALTH = {'px4': None, 'cams': None, 'nav2': None, 'tf_age_ms': None, 'readiness': None}


class FeedState(object):
    """What has arrived so far, and the line that says it. No ROS in here."""

    def __init__(self, now):
        self.started = now
        self.health = dict(EMPTY_HEALTH)
        self.health_time = None
        self.error = ''
        self.announce = ''
        self.announce_time = None

    def on_health(self, msg, now):
        # The arrival counts even when the content cannot be read: the monitor
        # is alive, and a restart would not make its message readable.
        self.health_time = now
        try:
            self.health = health_to_dict(msg)
            self.error = ''
        except Exception as exc:    # pylint: disable=broad-except
            self.health = dict(EMPTY_HEALTH)
            self.error = '%s: %s' % (type(exc).__name__, exc)

    def on_announce(self, text, now):
        self.announce = _text(text)
        self.announce_time = now

    def line(self, now):
        out = {'up': round(now - self.started, 1),
               'health_age': None if self.health_time is None
               else round(now - self.health_time, 1)}
        out.update(self.health)
        out['announce_age'] = (None if self.announce_time is None
                               else round(now - self.announce_time, 1))
        out['announce'] = self.announce
        if self.error:
            out['error'] = self.error[:200]
        return json.dumps(out, separators=(',', ':'))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--period', type=float, default=1.0,
                        help='seconds between lines (default 1)')
    parser.add_argument('--exit-with-pid', type=int, default=0, metavar='PID',
                        help='exit when this process is gone (the container shares the '
                             "host's PID namespace, so the supervisor's PID is visible)")
    args = parser.parse_args()

    def note(text):
        print('[health_feed] %s' % text, file=sys.stderr, flush=True)

    try:
        import rclpy
        from rclpy.executors import ExternalShutdownException
        from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                               ReliabilityPolicy)
        from std_msgs.msg import String
        from rover_monitor.msg import RoverHealth
    except ImportError as exc:
        note('cannot import ROS or rover_monitor.msg (is the workspace built?): %s' % exc)
        return 3

    state = FeedState(time.monotonic())
    rclpy.init()
    node = rclpy.create_node('rover_supervisor_feed')

    # The aggregator publishes reliable, volatile, depth 1. Best effort here:
    # a line lost under load must not be queued and delivered late, the next
    # one is 0.5 s away.
    health_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                            reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE)
    # As the mode node publishes it (px4_bringup/mode_announce.hpp), so a feed
    # that starts later still gets the last announcement at once.
    announce_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=16,
                              reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(
        RoverHealth, HEALTH_TOPIC,
        lambda msg: state.on_health(msg, time.monotonic()), health_qos)
    node.create_subscription(
        String, ANNOUNCE_TOPIC,
        lambda msg: state.on_announce(msg.data, time.monotonic()), announce_qos)

    code = 0
    next_line = time.monotonic()
    try:
        while rclpy.ok():
            now = time.monotonic()
            if now < next_line:
                rclpy.spin_once(node, timeout_sec=next_line - now)
                continue
            next_line = max(next_line + args.period, now)
            if args.exit_with_pid and not os.path.exists('/proc/%d' % args.exit_with_pid):
                note('supervisor (pid %d) is gone: stopping' % args.exit_with_pid)
                break
            try:
                sys.stdout.write(state.line(now) + '\n')
                sys.stdout.flush()
            except (BrokenPipeError, OSError):
                # Nobody reads any more. stdout is gone, so do not let Python
                # try to flush it again at exit.
                devnull = os.open(os.devnull, os.O_WRONLY)
                os.dup2(devnull, sys.stdout.fileno())
                note('stdout closed: stopping')
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        code = 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
