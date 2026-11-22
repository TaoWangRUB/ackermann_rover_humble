#!/usr/bin/env python3
"""Tests of health_feed.py without ROS: the RoverHealth message is stood in for
by plain objects with the fields of the old message (before brightness,
status_valid and readiness) and of the new one, and the feed's JSON line is
handed to the supervisor's rules as supervisor.py would.

    python3 -m unittest discover -s scripts/rover_units/tests -v
"""
import json
import os
import sys
import unittest
from types import SimpleNamespace as NS

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import health_feed as hf  # noqa: E402
import supervisor_policy as sp  # noqa: E402

KEYS = ['up', 'health_age', 'px4', 'cams', 'nav2', 'tf_age_ms', 'readiness',
        'announce_age', 'announce']


def old_message(d435i_fps=7.0):
    """RoverHealth as the monitor on the rover sent it before this change,
    with the values measured on the healthy rover on 2026-11-22."""
    return NS(
        cameras=[
            NS(camera_id='d435i', connected=True, stream_fps=d435i_fps, depth_fps=6.0,
               imu_active=True, odom_active=False),
            NS(camera_id='t265', connected=True, stream_fps=0.0, depth_fps=0.0,
               imu_active=True, odom_active=True),
        ],
        px4=NS(connected=True, armed=False, nav_state=23),
        nav2=NS(available=True, error_code=0, goal_status_label='IDLE'),
        slam_latency_ms=-92.0)


def new_message(d435i_fps=7.0, codes=()):
    msg = old_message(d435i_fps)
    msg.cameras[0].brightness = 26.1
    msg.cameras[1].brightness = -1.0
    msg.px4.status_valid = True
    msg.readiness = NS(state='READY', drive_mode_state='active',
                       items=[NS(code=code) for code in codes])
    return msg


class HealthToDict(unittest.TestCase):
    def test_new_message(self):
        self.assertEqual(hf.health_to_dict(new_message(codes=('MAP',))), {
            'px4': {'connected': True, 'armed': False, 'nav_state': 23, 'status_valid': True},
            'cams': {
                'd435i': {'connected': True, 'fps': 7.0, 'depth_fps': 6.0, 'imu': True,
                          'odom': False, 'brightness': 26.1},
                't265': {'connected': True, 'fps': 0.0, 'depth_fps': 0.0, 'imu': True,
                         'odom': True, 'brightness': -1.0},
            },
            'nav2': {'available': True, 'stale': False},
            'tf_age_ms': -92.0,
            'readiness': {'state': 'READY', 'drive_mode_state': 'active', 'codes': ['MAP']},
        })

    def test_old_message_gives_defaults_for_what_it_does_not_have(self):
        health = hf.health_to_dict(old_message())
        self.assertEqual(health['cams']['d435i']['brightness'], -1.0)
        self.assertIsNone(health['px4']['status_valid'])
        self.assertEqual(health['readiness'], {'state': '', 'drive_mode_state': '', 'codes': []})

    def test_nav2_part_that_did_not_report_is_stale(self):
        msg = new_message()
        msg.nav2 = NS(available=False, error_code=8, goal_status_label='STALE')
        self.assertEqual(hf.health_to_dict(msg)['nav2'], {'available': False, 'stale': True})

    def test_not_available_transform_stays_exactly_minus_one(self):
        msg = new_message()
        msg.slam_latency_ms = -1.0
        self.assertEqual(hf.health_to_dict(msg)['tf_age_ms'], -1.0)

    def test_nan_and_wrong_types_become_null(self):
        msg = new_message()
        msg.slam_latency_ms = float('nan')
        msg.cameras[0].stream_fps = float('inf')
        msg.cameras[0].connected = 1
        msg.px4.nav_state = 'Hold'
        health = hf.health_to_dict(msg)
        self.assertIsNone(health['tf_age_ms'])
        self.assertIsNone(health['cams']['d435i']['fps'])
        self.assertIsNone(health['cams']['d435i']['connected'])
        self.assertIsNone(health['px4']['nav_state'])
        json.dumps(health, allow_nan=False)     # valid JSON, no NaN


class Lines(unittest.TestCase):
    def test_line_before_anything_arrived_has_every_key(self):
        state = hf.FeedState(100.0)
        line = json.loads(state.line(103.0))
        self.assertEqual(sorted(line), sorted(KEYS))
        self.assertEqual(line['up'], 3.0)
        for key in KEYS[1:-1]:
            self.assertIsNone(line[key], key)
        self.assertEqual(line['announce'], '')

    def test_line_after_health_and_announce(self):
        state = hf.FeedState(100.0)
        state.on_health(new_message(), 140.6)
        state.on_announce('RoverManual:23', 139.0)
        line = json.loads(state.line(141.0))
        self.assertEqual(sorted(line), sorted(KEYS))
        self.assertEqual((line['up'], line['health_age'], line['announce_age'], line['announce']),
                         (41.0, 0.4, 2.0, 'RoverManual:23'))
        self.assertEqual(line['tf_age_ms'], -92.0)

    def test_a_message_that_cannot_be_read_still_counts_as_arrived(self):
        class Broken(object):
            @property
            def cameras(self):
                raise RuntimeError('field layout changed')
        state = hf.FeedState(100.0)
        state.on_health(Broken(), 101.0)
        line = json.loads(state.line(101.5))
        self.assertEqual(line['health_age'], 0.5)
        self.assertIsNone(line['px4'])
        self.assertIn('RuntimeError: field layout changed', line['error'])


class FeedLineDrivesTheRules(unittest.TestCase):
    """The JSON line as supervisor.py reads it, into supervisor_policy."""

    @staticmethod
    def run_rover(make_message, seconds):
        state = hf.FeedState(0.0)
        policy = sp.Policy()
        units = dict((u.name, sp.UnitState()) for u in sp.UNITS)
        intents = []
        for second in range(int(seconds)):
            now = 1000.0 + second
            state.on_health(make_message(), now - 0.4)     # 2 Hz
            state.on_health(make_message(), now - 0.1)
            if second % 5 == 0:
                state.on_announce('RoverManual:23', now - 0.2)
            snap = sp.Snapshot(now, json.loads(state.line(now)))
            decision = policy.decide(now + 0.05, snap, units)
            if decision.intent is not None:
                intents.append((second, decision.intent))
        return intents

    def test_healthy_rover_with_the_old_or_the_new_message_does_nothing(self):
        for make in (old_message, new_message):
            self.assertEqual(self.run_rover(make, 900), [], make.__name__)

    def test_depth_camera_without_frames_is_acted_on_with_either_message(self):
        for make in (old_message, new_message):
            intents = self.run_rover(lambda: make(d435i_fps=0.0), 120)
            self.assertEqual([(s, a.part) for s, a in intents][:1], [(45, 'depth_camera')],
                             make.__name__)


if __name__ == '__main__':
    unittest.main()
