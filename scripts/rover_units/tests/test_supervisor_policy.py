#!/usr/bin/env python3
"""Tests of the supervisor's rules (supervisor_policy.py) on a simulated rover
with a fake clock: one decision per simulated second, no process, no systemd.

    python3 -m unittest discover -s scripts/rover_units/tests -v
"""
import copy
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import supervisor_policy as sp  # noqa: E402

CONTAINER = 'rover-container.service'
MONITOR = 'rover-monitor.service'
XRCE = 'rover-xrce.service'
BRINGUP = 'rover-px4-bringup.service'
T265 = 'rover-t265.service'
D435I = 'rover-d435i.service'
SLAM = 'rover-slam.service'
NAV2 = 'rover-nav2.service'
RECORDER = 'rover-recorder.service'


def healthy_line():
    """A feed line as the healthy, disarmed rover gave it on 2026-11-22:
    the monitor shows 7 fps for the D435i's 30, the T265's frame rate is 0 by
    design, the transform age is a little negative."""
    return {
        'up': 300.0,
        'health_age': 0.2,
        'px4': {'connected': True, 'armed': False, 'nav_state': 23, 'status_valid': True},
        'cams': {
            'd435i': {'connected': True, 'fps': 7.0, 'depth_fps': 6.0, 'imu': True,
                      'odom': False, 'brightness': 26.0},
            't265': {'connected': True, 'fps': 0.0, 'depth_fps': 0.0, 'imu': True,
                     'odom': True, 'brightness': -1.0},
        },
        'nav2': {'available': True, 'stale': False},
        'tf_age_ms': -92.0,
        'readiness': {'state': 'READY', 'drive_mode_state': 'active', 'codes': []},
        'announce_age': 2.0,
        'announce': 'RoverManual:23',
    }


class Rover(object):
    """A rover to run the policy against: a clock, a feed line, unit states,
    and an executor that takes as long as the action's pauses."""

    def __init__(self, mode='active', history=None):
        self.now = 1000.0
        self.policy = sp.Policy(mode=mode, history=history)
        self.line = healthy_line()
        self.feed_alive = True
        self.units = dict((u.name, sp.UnitState()) for u in sp.UNITS)
        self.units[CONTAINER] = sp.UnitState(sub='exited')
        self.units_known = True
        self.target_active = True
        self.paused = False
        self.actions = []       # (time, Action) that were to be carried out
        self.intents = []       # (time, Action) that were decided
        self.logs = []
        self.last = None
        self.busy_until = None
        self.on_action = None   # what an action does to the rover, if anything

    def set(self, path, value):
        """set('cams.d435i.fps', 0.0)"""
        keys = path.split('.')
        node = self.line
        for key in keys[:-1]:
            node = node[key]
        node[keys[-1]] = value

    def unit(self, name, **state):
        self.units[name] = sp.UnitState(**state)

    def tick(self):
        if self.busy_until is not None and self.now >= self.busy_until:
            self.logs += self.policy.action_done(self.now, True)
            self.busy_until = None
        snap = sp.Snapshot(self.now - 0.5, copy.deepcopy(self.line)) if self.feed_alive else None
        decision = self.policy.decide(
            self.now, snap, dict(self.units) if self.units_known else None,
            target_active=self.target_active, busy=self.busy_until is not None,
            paused=self.paused)
        self.logs += decision.logs
        self.last = decision
        if decision.intent is not None:
            self.intents.append((self.now, decision.intent))
        if decision.action is not None:
            self.actions.append((self.now, decision.action))
            pauses = sum(s.seconds for s in decision.action.steps if s.kind == 'wait')
            self.busy_until = self.now + pauses + 0.5
            if self.on_action is not None:
                self.on_action(decision.action)
        self.now += 1.0
        return decision

    def run(self, seconds):
        for _ in range(int(seconds)):
            self.tick()

    def commands(self, index=-1):
        return [' '.join(s.args) if s.kind == 'systemctl' else s.text()
                for s in self.actions[index][1].steps]


def state_of(decision):
    return decision.state.state


class PolicyCase(unittest.TestCase):
    def assert_acts_after(self, rover, seconds, part, commands):
        """Nothing during `seconds` of the symptom, the action on the next tick."""
        before = len(rover.actions)
        rover.run(seconds)
        self.assertEqual(len(rover.actions), before,
                         'acted before %s s: %s' % (seconds, rover.logs[-3:]))
        rover.tick()
        self.assertEqual(len(rover.actions), before + 1, rover.logs[-3:])
        when, action = rover.actions[-1]
        self.assertEqual(action.part, part)
        self.assertEqual(rover.commands(), commands)
        return action

    def assert_quiet(self, rover, seconds):
        before = len(rover.intents)
        rover.run(seconds)
        self.assertEqual(rover.intents[before:], [], rover.logs[-5:])


class EveryRowAfterItsTime(PolicyCase):
    def test_monitor_no_health_line_30s(self):
        rover = Rover()
        rover.set('health_age', 50.0)
        action = self.assert_acts_after(
            rover, 30, 'monitor',
            ['restart --no-block rover-monitor.service', 'restart the health feed'])
        self.assertEqual(action.text, 'restarting the health monitor (try 1 of 3)')

    def test_monitor_never_any_health_30s(self):
        rover = Rover()
        rover.line = {'up': 3.0, 'health_age': None, 'px4': None, 'cams': None, 'nav2': None,
                      'tf_age_ms': None, 'readiness': None, 'announce_age': None,
                      'announce': ''}
        self.assert_acts_after(
            rover, 30, 'monitor',
            ['restart --no-block rover-monitor.service', 'restart the health feed'])

    def test_px4_link_not_connected_30s(self):
        rover = Rover()
        rover.set('px4.connected', False)
        action = self.assert_acts_after(rover, 30, 'px4_link',
                                        ['restart --no-block rover-xrce.service'])
        self.assertEqual(action.text, 'restarting the link to the flight controller (try 1 of 3)')
        self.assertEqual(action.affects, ('drive_mode',))

    def test_drive_mode_no_announce_60s(self):
        rover = Rover()
        rover.set('announce_age', 200.0)
        rover.set('px4.nav_state', 4)       # Hold
        action = self.assert_acts_after(rover, 60, 'drive_mode',
                                        ['restart --no-block rover-px4-bringup.service'])
        self.assertEqual(action.text, 'restarting the drive mode (try 1 of 2)')

    def test_drive_mode_never_announced_60s(self):
        rover = Rover()
        rover.set('announce_age', None)
        rover.set('px4.nav_state', 4)
        self.assert_acts_after(rover, 60, 'drive_mode',
                               ['restart --no-block rover-px4-bringup.service'])

    def test_depth_camera_no_frames_45s(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        action = self.assert_acts_after(rover, 45, 'depth_camera',
                                        ['restart --no-block rover-d435i.service'])
        self.assertEqual(action.text, 'restarting the depth camera (try 1 of 2)')
        self.assertEqual(action.affects, ('slam', 'navigation'))

    def test_depth_camera_not_connected_45s(self):
        rover = Rover()
        rover.set('cams.d435i.connected', False)
        rover.set('cams.d435i.fps', 3.0)
        self.assert_acts_after(rover, 45, 'depth_camera',
                               ['restart --no-block rover-d435i.service'])

    def test_tracking_camera_no_imu_45s_is_stop_pause_start(self):
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.set('cams.t265.odom', False)
        group = 'rover-t265.service rover-d435i.service rover-slam.service rover-nav2.service'
        action = self.assert_acts_after(
            rover, 45, 'tracking_camera',
            ['stop ' + group, 'wait 20 s', 'start --no-block ' + group])
        self.assertEqual(action.text, 'restarting the tracking camera (try 1 of 2)')
        self.assertEqual(action.affects, ('depth_camera', 'slam', 'navigation'))
        self.assertEqual([s.seconds for s in action.steps if s.kind == 'wait'], [20.0])

    def test_slam_no_fresh_transform_90s(self):
        rover = Rover()
        rover.set('tf_age_ms', 6000.0)
        action = self.assert_acts_after(rover, 90, 'slam',
                                        ['restart --no-block rover-slam.service'])
        self.assertEqual(action.text, 'restarting mapping (try 1 of 2)')
        self.assertEqual(action.affects, ('navigation',))

    def test_navigation_not_available_180s(self):
        rover = Rover()
        rover.set('nav2.available', False)
        action = self.assert_acts_after(rover, 180, 'navigation',
                                        ['restart --no-block rover-nav2.service'])
        self.assertEqual(action.text, 'restarting navigation (try 1 of 2)')

    def test_failed_unit_10s_is_reset_and_start(self):
        rover = Rover()
        rover.unit(RECORDER, active='failed', sub='failed', result='start-limit-hit')
        action = self.assert_acts_after(
            rover, 10, 'recorder',
            ['reset-failed rover-recorder.service', 'start --no-block rover-recorder.service'])
        self.assertEqual(action.text, 'starting the recorder again (try 1 of 3)')

    def test_a_unit_it_does_not_know_still_gets_the_unit_rows(self):
        # The counterpart of the lidar test below: without UNSUPERVISED the
        # supervisor would start a failed rover-lidar like any unit.
        rover = Rover()
        rover.unit('rover-extra.service', active='failed', sub='failed', result='exit-code')
        self.assert_acts_after(
            rover, 10, 'extra',
            ['reset-failed rover-extra.service', 'start --no-block rover-extra.service'])

    def test_the_lidar_is_never_acted_on_nor_shown(self):
        # rover-lidar (optional, ROVER_LIDAR=rplidar) is systemd's business:
        # failed, stopped or waiting for its adapter, for an hour, the
        # supervisor does nothing and the state file never names it.
        self.assertIn('rover-lidar.service', sp.UNSUPERVISED)
        for state in (dict(active='failed', sub='failed', result='start-limit-hit'),
                      dict(active='inactive', sub='dead'),
                      dict(active='activating', sub='start-pre')):
            rover = Rover()
            rover.unit('rover-lidar.service', **state)
            for _ in range(3600):
                decision = rover.tick()
                self.assertEqual(state_of(decision), 'watching', state)
                self.assertNotIn('lidar', decision.state.waiting)
                self.assertNotIn('lidar', decision.state.gave_up)
            self.assertEqual(rover.actions, [], state)
            self.assertEqual(rover.intents, [], state)
            self.assertFalse([line for line in rover.logs if 'lidar' in line], state)

    def test_the_lidar_down_does_not_hold_up_a_camera_restart(self):
        rover = Rover()
        rover.unit('rover-lidar.service', active='failed', sub='failed', result='exit-code')
        rover.set('cams.d435i.fps', 0.0)
        self.assert_acts_after(rover, 45, 'depth_camera',
                               ['restart --no-block rover-d435i.service'])

    def test_inactive_unit_30s_is_start(self):
        rover = Rover()
        rover.unit(NAV2, active='inactive', sub='dead')
        rover.set('nav2.available', False)
        action = self.assert_acts_after(rover, 30, 'navigation',
                                        ['start --no-block rover-nav2.service'])
        self.assertEqual(action.text, 'starting navigation again (try 1 of 3)')

    def test_failed_t265_keeps_the_pause_and_takes_the_d435i_down_first(self):
        rover = Rover()
        rover.unit(T265, active='failed', sub='failed', result='start-limit-hit')
        rover.set('cams.t265.imu', False)
        group = 'rover-t265.service rover-d435i.service rover-slam.service rover-nav2.service'
        self.assert_acts_after(
            rover, 10, 'tracking_camera',
            ['reset-failed rover-t265.service', 'stop ' + group, 'wait 20 s',
             'start --no-block ' + group])

    def test_a_symptom_that_pauses_starts_its_time_again(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(40)
        rover.set('cams.d435i.fps', 7.0)    # one good second
        rover.tick()
        rover.set('cams.d435i.fps', 0.0)
        self.assert_acts_after(rover, 45, 'depth_camera',
                               ['restart --no-block rover-d435i.service'])

    def test_a_tick_without_knowledge_starts_the_time_again(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(40)
        rover.feed_alive = False            # one second without a feed line
        rover.tick()
        rover.feed_alive = True
        self.assert_acts_after(rover, 45, 'depth_camera',
                               ['restart --no-block rover-d435i.service'])


class WhatIsNotASymptom(PolicyCase):
    def test_healthy_hour_does_nothing(self):
        rover = Rover()
        self.assert_quiet(rover, 3600)
        self.assertEqual(rover.actions, [])
        self.assertEqual(state_of(rover.last), 'watching')
        # Only the status line every ten minutes.
        self.assertEqual([line for line in rover.logs if not line.startswith('status:')], [])
        self.assertEqual(len(rover.logs), 6)

    def test_transform_age_slightly_negative_is_fresh(self):
        rover = Rover()
        for age in (-92.0, -0.5, -2.0, -4000.0, 0.0, 4999.0, 5000.0):
            rover.set('tf_age_ms', age)
            self.assert_quiet(rover, 200)

    def test_transform_exactly_minus_one_for_the_whole_time_is_missing(self):
        rover = Rover()
        rover.set('tf_age_ms', -1.0)
        self.assert_acts_after(rover, 90, 'slam', ['restart --no-block rover-slam.service'])

    def test_transform_minus_one_in_passing_is_not(self):
        rover = Rover()
        rover.set('tf_age_ms', -1.0)
        rover.run(89)
        rover.set('tf_age_ms', -92.0)
        self.assert_quiet(rover, 300)

    def test_transform_just_over_the_limit(self):
        rover = Rover()
        rover.set('tf_age_ms', 5001.0)
        self.assert_acts_after(rover, 90, 'slam', ['restart --no-block rover-slam.service'])

    def test_low_frame_rate_is_not_no_frames(self):
        rover = Rover()
        for fps in (7.0, 1.0, 0.5, 30.0):
            rover.set('cams.d435i.fps', fps)
            self.assert_quiet(rover, 200)

    def test_t265_without_a_pose_is_not_restarted(self):
        # The dark room: IMU data, no pose. SLAM waits at its gate, Nav2 behind it.
        rover = Rover()
        rover.set('cams.t265.odom', False)
        rover.set('tf_age_ms', -1.0)
        rover.set('nav2.available', False)
        rover.set('readiness.codes', ['TOO_DARK', 'TRACKING_CAMERA', 'MAP', 'NAVIGATION'])
        rover.unit(SLAM, active='activating', sub='start-pre')
        rover.unit(NAV2, active='inactive', sub='dead', job='1234')
        self.assert_quiet(rover, 3600)
        self.assertEqual(state_of(rover.last), 'watching')

    def test_slam_is_not_restarted_without_a_pose(self):
        rover = Rover()
        rover.set('tf_age_ms', 60000.0)
        rover.set('cams.t265.odom', False)
        self.assert_quiet(rover, 600)

    def test_slam_is_not_restarted_in_the_dark(self):
        rover = Rover()
        rover.set('tf_age_ms', 60000.0)
        rover.set('readiness.codes', ['TOO_DARK'])
        self.assert_quiet(rover, 600)

    def test_slam_is_not_restarted_without_depth_images(self):
        rover = Rover()
        rover.set('tf_age_ms', 60000.0)
        rover.set('cams.d435i.depth_fps', 0.0)
        self.assert_quiet(rover, 600)

    def test_slam_is_not_restarted_when_the_depth_camera_is_the_fault(self):
        rover = Rover()
        rover.set('tf_age_ms', 60000.0)
        rover.set('cams.d435i.fps', 0.0)
        rover.run(600)
        self.assertEqual(set(a.part for _, a in rover.actions), set(['depth_camera']))

    def test_navigation_is_not_restarted_while_slam_is_not_good(self):
        rover = Rover()
        rover.set('nav2.available', False)
        rover.set('tf_age_ms', -1.0)
        rover.set('cams.t265.odom', False)      # so that SLAM is not acted on either
        self.assert_quiet(rover, 600)

    def test_navigation_status_that_is_stale_says_nothing(self):
        rover = Rover()
        rover.set('nav2.available', False)
        rover.set('nav2.stale', True)
        self.assert_quiet(rover, 600)

    def test_drive_mode_is_left_alone_while_px4_runs_an_external_mode(self):
        # Then a mode node is alive; the feed's own subscription is the suspect.
        rover = Rover()
        rover.set('announce_age', 500.0)
        rover.set('px4.nav_state', 23)
        self.assert_quiet(rover, 600)

    def test_drive_mode_needs_px4_connected(self):
        rover = Rover()
        rover.set('announce_age', 500.0)
        rover.set('px4.connected', False)
        rover.run(120)
        self.assertEqual([a.part for _, a in rover.actions], ['px4_link'])

    def test_missing_camera_entry_is_not_known(self):
        rover = Rover()
        del rover.line['cams']['d435i']
        del rover.line['cams']['t265']
        self.assert_quiet(rover, 600)

    def test_a_line_of_nonsense_does_nothing_and_does_not_raise(self):
        for junk in ({'health_age': 'soon'},
                     {'health_age': 0.1, 'px4': 5, 'cams': [1, 2], 'nav2': 'yes',
                      'tf_age_ms': 'old', 'readiness': 7, 'announce_age': {}},
                     {'health_age': 0.1, 'px4': {'connected': 'yes', 'armed': 1},
                      'cams': {'d435i': {'connected': 1, 'fps': None},
                               't265': {'imu': 'no'}},
                      'nav2': {'available': 0, 'stale': False},
                      'tf_age_ms': float('nan'), 'readiness': {'codes': 'TOO_DARK'},
                      'announce_age': float('inf')}):
            rover = Rover()
            rover.line = junk
            rover.run(400)
            # No health that can be read: at most the monitor is looked at.
            self.assertTrue(all(a.part == 'monitor' for _, a in rover.actions), rover.logs)

    def test_feed_line_that_is_old_is_no_information(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        stale = sp.Snapshot(rover.now - 60.0, copy.deepcopy(rover.line))
        for second in range(300):
            decision = rover.policy.decide(rover.now + second, stale, dict(rover.units))
            self.assertIsNone(decision.intent)


class UnitsOnTheirWay(PolicyCase):
    def test_activating_unit_is_left_alone(self):
        for sub in ('start-pre', 'start', 'start-post', 'auto-restart'):
            rover = Rover()
            rover.unit(D435I, active='activating', sub=sub)
            rover.set('cams.d435i.connected', False)
            rover.set('cams.d435i.fps', 0.0)
            self.assert_quiet(rover, 1800)

    def test_deactivating_unit_is_left_alone(self):
        rover = Rover()
        rover.unit(D435I, active='deactivating', sub='stop-sigterm')
        rover.set('cams.d435i.fps', 0.0)
        self.assert_quiet(rover, 600)

    def test_inactive_unit_with_a_queued_job_is_left_alone(self):
        # As at boot: rover-nav2 waits behind rover-slam, which waits for odometry.
        rover = Rover()
        rover.unit(NAV2, active='inactive', sub='dead', job='2291')
        rover.set('nav2.available', False)
        self.assert_quiet(rover, 1800)

    def test_active_unit_with_a_queued_job_is_left_alone(self):
        rover = Rover()
        rover.unit(D435I, job='77')
        rover.set('cams.d435i.fps', 0.0)
        self.assert_quiet(rover, 600)

    def test_boot_in_order_does_nothing(self):
        """Units come up one after the other, health reports what is not
        there yet: no action at any point."""
        rover = Rover()
        for name in rover.units:
            rover.unit(name, active='inactive', sub='dead', job='1')
        rover.unit(CONTAINER, active='activating', sub='start')
        rover.line = {'up': 1.0, 'health_age': None, 'px4': None, 'cams': None, 'nav2': None,
                      'tf_age_ms': None, 'readiness': None, 'announce_age': None,
                      'announce': ''}
        self.assert_quiet(rover, 60)
        rover.unit(CONTAINER, sub='exited')
        for name in ('rover-base.service', MONITOR, XRCE, 'rover-mavlink.service',
                     'rover-px4-hw-monitor.service'):
            rover.unit(name, active='activating', sub='start-post')
        self.assert_quiet(rover, 30)
        for name in ('rover-base.service', MONITOR, XRCE, 'rover-mavlink.service',
                     'rover-px4-hw-monitor.service'):
            rover.unit(name)
        rover.line = healthy_line()
        rover.set('cams.d435i.connected', False)
        rover.set('cams.d435i.fps', 0.0)
        rover.set('cams.t265.imu', False)
        rover.set('cams.t265.odom', False)
        rover.set('nav2.available', False)
        rover.set('tf_age_ms', -1.0)
        rover.set('announce_age', None)
        rover.set('px4.nav_state', 4)
        rover.unit(T265, active='activating', sub='start-post')
        rover.unit(BRINGUP, active='activating', sub='start-post')
        self.assert_quiet(rover, 30)
        rover.unit(T265)
        rover.set('cams.t265.imu', True)
        rover.set('cams.t265.odom', True)
        rover.unit(D435I, active='activating', sub='start-post')
        self.assert_quiet(rover, 20)
        rover.unit(D435I)
        rover.set('cams.d435i.connected', True)
        rover.set('cams.d435i.fps', 7.0)
        rover.unit(BRINGUP)
        rover.set('announce_age', 1.0)
        rover.set('px4.nav_state', 23)
        rover.unit(SLAM, active='activating', sub='start-post')
        rover.unit(RECORDER)
        self.assert_quiet(rover, 150)
        rover.unit(SLAM)
        rover.set('tf_age_ms', -92.0)
        rover.unit(NAV2, active='activating', sub='start-post')
        self.assert_quiet(rover, 240)
        rover.unit(NAV2)
        rover.set('nav2.available', True)
        self.assert_quiet(rover, 600)
        self.assertEqual(rover.actions, [])


class Limits(PolicyCase):
    def test_two_tries_an_hour_then_gave_up(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)        # and no restart helps
        rover.run(3600)
        self.assertEqual([a.text for _, a in rover.actions],
                         ['restarting the depth camera (try 1 of 2)',
                          'restarting the depth camera (try 2 of 2)'])
        self.assertEqual(state_of(rover.last), 'gave_up')
        self.assertEqual(rover.last.state.gave_up, ('depth_camera',))
        self.assertTrue(any('gave up' in line for line in rover.logs))
        # Latched: not even when the hour is over.
        rover.run(7200)
        self.assertEqual(len(rover.actions), 2)

    def test_three_tries_an_hour_for_the_link(self):
        rover = Rover()
        rover.set('px4.connected', False)
        rover.run(3600)
        self.assertEqual([a.text for _, a in rover.actions],
                         ['restarting the link to the flight controller (try %d of 3)' % n
                          for n in (1, 2, 3)])
        self.assertEqual(rover.last.state.gave_up, ('px4_link',))

    def test_second_try_only_after_the_settle_time_and_a_full_symptom_time(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(400)
        first, second = [t for t, _ in rover.actions]
        # 60 s settle after the first action's end; the symptom, counted from
        # the action on, has lasted its 45 s by then.
        self.assertGreaterEqual(second - first, 60.0)
        self.assertLessEqual(second - first, 62.0)

    def test_all_rows_of_a_part_share_one_count(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(60)                   # try 1 (no frames)
        self.assertEqual(len(rover.actions), 1)
        rover.unit(D435I, active='failed', sub='failed', result='start-limit-hit')
        rover.run(400)
        self.assertEqual([a.text for _, a in rover.actions],
                         ['restarting the depth camera (try 1 of 2)',
                          'starting the depth camera again (try 2 of 3)',
                          'starting the depth camera again (try 3 of 3)'])
        rover.run(3600)
        self.assertEqual(len(rover.actions), 3)
        self.assertEqual(rover.last.state.gave_up, ('depth_camera',))

    def test_gave_up_is_lifted_after_ten_good_minutes(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(400)
        self.assertEqual(rover.last.state.gave_up, ('depth_camera',))
        rover.set('cams.d435i.fps', 7.0)        # someone plugged it in again
        rover.run(599)
        self.assertEqual(rover.last.state.gave_up, ('depth_camera',))
        rover.run(2)
        self.assertEqual(rover.last.state.gave_up, ())
        self.assertEqual(state_of(rover.last), 'watching')
        self.assertTrue(any('good for 10 min' in line for line in rover.logs))

    def test_good_time_is_counted_without_a_gap(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(400)
        rover.set('cams.d435i.fps', 7.0)
        rover.run(500)
        rover.set('cams.d435i.fps', 0.0)        # bad again for a moment
        rover.run(2)
        rover.set('cams.d435i.fps', 7.0)
        rover.run(500)
        self.assertEqual(rover.last.state.gave_up, ('depth_camera',))
        rover.run(110)
        self.assertEqual(rover.last.state.gave_up, ())

    def test_lifting_gave_up_does_not_refill_the_hour(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(400)                          # two tries, gave up
        rover.set('cams.d435i.fps', 7.0)
        rover.run(700)                          # lifted
        self.assertEqual(rover.last.state.gave_up, ())
        rover.set('cams.d435i.fps', 0.0)
        rover.run(200)                          # the two tries are still within the hour
        self.assertEqual(len(rover.actions), 2)
        self.assertEqual(rover.last.state.gave_up, ('depth_camera',))

    def test_after_the_hour_and_ten_good_minutes_it_tries_again(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(400)
        rover.set('cams.d435i.fps', 7.0)
        rover.run(3700)
        rover.set('cams.d435i.fps', 0.0)
        rover.run(60)
        self.assertEqual([a.text for _, a in rover.actions][-1],
                         'restarting the depth camera (try 1 of 2)')
        self.assertEqual(len(rover.actions), 3)

    def test_failed_step_still_uses_the_try_and_the_settle_time(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(46)
        self.assertEqual(len(rover.actions), 1)
        rover.busy_until = None
        logs = rover.policy.action_done(rover.now, False, 'systemctl restart (exit code 1)')
        self.assertIn('FAILED', logs[0])
        rover.run(50)
        self.assertEqual(len(rover.actions), 1)     # still settling
        rover.run(3600)
        self.assertEqual(len(rover.actions), 2)

    def test_history_survives_a_restart_of_the_supervisor(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(60)
        self.assertEqual(len(rover.actions), 1)
        self.assertTrue(rover.policy.dirty)
        stored = rover.policy.history()
        again = Rover(history=stored)
        again.now = rover.now
        again.set('cams.d435i.fps', 0.0)
        again.run(3600)
        self.assertEqual([a.text for _, a in again.actions],
                         ['restarting the depth camera (try 2 of 2)'])
        self.assertEqual(again.last.state.gave_up, ('depth_camera',))
        # And a supervisor that comes back after it gave up stays given up.
        third = Rover(history=again.policy.history())
        third.now = again.now
        third.set('cams.d435i.fps', 0.0)
        third.run(3600)
        self.assertEqual(third.actions, [])
        self.assertEqual(third.last.state.gave_up, ('depth_camera',))

    def test_history_of_nonsense_is_ignored(self):
        for junk in ({'attempts': 'many'}, {'attempts': {'slam': ['x', None]}},
                     {'gave_up': [1, 2]}, {'hold_until': {'slam': 'later'}, 'armed': 'yes'},
                     {'attempts': {'depth_camera': [10 ** 9]}}):   # from another clock
            rover = Rover(history=junk)
            self.assert_quiet(rover, 100)
            rover.set('cams.d435i.fps', 0.0)
            rover.run(46)
            self.assertEqual([a.text for _, a in rover.actions],
                             ['restarting the depth camera (try 1 of 2)'])

    def test_settle_time_further_ahead_than_any_is_not_believed(self):
        rover = Rover(history={'hold_until': {'depth_camera': 10 ** 9}})
        rover.set('cams.d435i.fps', 0.0)
        self.assert_acts_after(rover, 45, 'depth_camera',
                               ['restart --no-block rover-d435i.service'])
        # One that fits is kept.
        rover = Rover(history={'hold_until': {'depth_camera': 1000.0 + 300.0}})
        rover.set('cams.d435i.fps', 0.0)
        rover.run(299)
        self.assertEqual(rover.actions, [])
        rover.run(2)
        self.assertEqual(len(rover.actions), 1)


class Settling(PolicyCase):
    def test_part_and_what_it_affects_are_left_alone(self):
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.run(46)
        self.assertEqual([a.part for _, a in rover.actions], ['tracking_camera'])
        acted = rover.actions[0][0]
        rover.set('cams.t265.imu', True)            # the T265 came back
        # The D435i, SLAM and Nav2 restart with it and take their time.
        rover.set('cams.d435i.connected', False)
        rover.set('cams.d435i.fps', 0.0)
        rover.set('tf_age_ms', -1.0)
        rover.set('nav2.available', False)
        rover.run(470)
        self.assertEqual(len(rover.actions), 1, rover.logs[-3:])
        self.assertEqual(rover.last.state.waiting, ('depth_camera', 'slam', 'navigation'))
        rover.run(40)
        self.assertEqual([a.part for _, a in rover.actions], ['tracking_camera', 'depth_camera'])
        # 20 s pause, then 480 s settle time.
        self.assertGreaterEqual(rover.actions[1][0] - acted, 20.0 + 480.0)

    def test_parts_it_does_not_affect_are_still_looked_after(self):
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.run(46)
        rover.set('cams.t265.imu', True)
        rover.set('px4.connected', False)
        rover.run(60)
        self.assertEqual([a.part for _, a in rover.actions], ['tracking_camera', 'px4_link'])

    def test_after_the_monitor_everything_seen_through_it_waits(self):
        rover = Rover()
        rover.set('health_age', 99.0)
        rover.run(31)
        self.assertEqual([a.part for _, a in rover.actions], ['monitor'])
        rover.set('health_age', 0.2)                # back, but its probes are not yet
        rover.set('px4.connected', False)
        rover.set('cams.d435i.connected', False)
        rover.set('cams.d435i.fps', 0.0)
        rover.set('cams.t265.imu', False)
        rover.run(58)
        self.assertEqual(len(rover.actions), 1)
        rover.set('px4.connected', True)
        rover.set('cams.d435i.connected', True)
        rover.set('cams.d435i.fps', 7.0)
        rover.set('cams.t265.imu', True)
        self.assert_quiet(rover, 300)

    def test_xrce_restart_holds_the_drive_mode(self):
        rover = Rover()
        rover.set('px4.connected', False)
        rover.run(31)
        rover.set('px4.connected', True)
        rover.set('px4.nav_state', 4)
        rover.set('announce_age', None)             # the mode node restarts with the link
        rover.run(80)
        self.assertEqual([a.part for _, a in rover.actions], ['px4_link'])
        rover.run(20)
        self.assertEqual([a.part for _, a in rover.actions], ['px4_link', 'drive_mode'])


class OneAtATime(PolicyCase):
    def test_nothing_new_while_an_action_runs(self):
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.run(40)
        rover.unit(RECORDER, active='failed', sub='failed', result='exit-code')
        rover.unit('rover-mavlink.service', active='failed', sub='failed', result='exit-code')
        rover.run(40)
        times = [(t, a.part) for t, a in rover.actions]
        self.assertEqual([p for _, p in times], ['tracking_camera', 'mavlink', 'recorder'])
        # The T265's 20 s pause is still running when the two failed units
        # are due (10 s): they wait for it, and go one after the other.
        self.assertGreaterEqual(times[1][0] - times[0][0], 20.0)
        self.assertGreater(times[2][0], times[1][0])

    def test_one_decision_per_tick_even_when_many_are_due(self):
        rover = Rover()
        for name in (RECORDER, 'rover-mavlink.service', 'rover-px4-hw-monitor.service'):
            rover.unit(name, active='failed', sub='failed', result='exit-code')
        rover.run(10)
        self.assertEqual(rover.actions, [])
        seen = []
        for _ in range(6):
            before = len(rover.actions)
            rover.tick()
            seen.append(len(rover.actions) - before)
        self.assertEqual(max(seen), 1)
        self.assertEqual(sum(seen), 3)

    def test_upstream_part_first(self):
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.set('cams.d435i.connected', False)
        rover.set('cams.d435i.fps', 0.0)
        rover.run(46)
        # Both are due in the same second: the T265, which takes the D435i with it.
        self.assertEqual([a.part for _, a in rover.actions], ['tracking_camera'])


class Armed(PolicyCase):
    def test_never_while_armed(self):
        rover = Rover()
        rover.set('px4.armed', True)
        rover.set('cams.d435i.fps', 0.0)
        rover.set('nav2.available', False)
        rover.unit(RECORDER, active='failed', sub='failed', result='exit-code')
        self.assert_quiet(rover, 1800)
        self.assertEqual(rover.last.state.hold, 'armed')
        self.assertEqual(state_of(rover.last), 'watching')
        self.assertEqual(len([line for line in rover.logs if line.startswith('armed:')]), 1)

    def test_after_disarming_a_symptom_must_last_its_time_again(self):
        rover = Rover()
        rover.set('px4.armed', True)
        rover.set('cams.d435i.fps', 0.0)
        rover.run(600)
        rover.set('px4.armed', False)
        self.assert_acts_after(rover, 45, 'depth_camera',
                               ['restart --no-block rover-d435i.service'])

    def test_last_known_armed_and_link_lost_does_nothing(self):
        rover = Rover()
        rover.set('px4.armed', True)
        rover.run(5)
        # The link is gone. The monitor now reports its default: not armed.
        rover.set('px4.connected', False)
        rover.set('px4.armed', False)
        rover.unit(RECORDER, active='failed', sub='failed', result='exit-code')
        self.assert_quiet(rover, 3600)
        self.assertEqual(rover.last.state.hold, 'was_armed')
        self.assertTrue(any('doing nothing until it reports disarmed' in line
                            for line in rover.logs))
        # PX4 is heard again and says disarmed: from then on as usual.
        rover.set('px4.connected', True)
        rover.run(5)
        self.assertEqual(rover.last.state.hold, '')
        rover.set('px4.connected', False)
        rover.run(40)
        self.assertIn('px4_link', [a.part for _, a in rover.actions])

    def test_last_known_armed_and_no_health_does_nothing(self):
        rover = Rover()
        rover.set('px4.armed', True)
        rover.run(5)
        rover.set('health_age', 500.0)              # the monitor froze
        self.assert_quiet(rover, 1800)
        self.assertEqual(rover.last.state.hold, 'was_armed')
        rover.feed_alive = False                    # and with no feed at all
        self.assert_quiet(rover, 600)
        self.assertEqual(rover.last.state.hold, 'was_armed')

    def test_armed_flag_counts_only_while_px4_says_it(self):
        rover = Rover()
        rover.set('px4.armed', True)
        rover.run(5)
        # Other PX4 data still arrives, the vehicle status went old: the
        # "armed false" in there is not PX4's word.
        rover.set('px4.status_valid', False)
        rover.set('px4.armed', False)
        rover.set('cams.d435i.fps', 0.0)
        self.assert_quiet(rover, 600)
        self.assertEqual(rover.last.state.hold, 'was_armed')

    def test_never_armed_and_link_lost_is_acted_on(self):
        rover = Rover()
        rover.set('px4.connected', False)
        rover.run(31)
        self.assertEqual([a.part for _, a in rover.actions], ['px4_link'])

    def test_armed_state_survives_a_restart_of_the_supervisor(self):
        rover = Rover()
        rover.set('px4.armed', True)
        rover.run(5)
        again = Rover(history=rover.policy.history())
        again.set('px4.connected', False)
        again.set('px4.armed', False)
        self.assert_quiet(again, 600)
        self.assertEqual(again.last.state.hold, 'was_armed')

    def test_running_action_is_reported_until_it_is_done(self):
        # Arming does not undo a stop: the pause and the start still follow.
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.run(46)
        self.assertEqual(len(rover.actions), 1)
        rover.set('px4.armed', True)
        rover.run(10)
        self.assertEqual(state_of(rover.last), 'acting')
        self.assertEqual(rover.last.state.hold, 'armed')
        self.assertIsNotNone(rover.busy_until)
        rover.run(15)
        self.assertIsNone(rover.busy_until)


class ModesAndPause(PolicyCase):
    def test_dry_run_decides_but_hands_out_nothing(self):
        rover = Rover(mode='dry-run')
        rover.set('cams.d435i.fps', 0.0)
        rover.run(3600)
        self.assertEqual(rover.actions, [])
        self.assertEqual([a.text for _, a in rover.intents],
                         ['restarting the depth camera (try 1 of 2)',
                          'restarting the depth camera (try 2 of 2)'])
        would = [line for line in rover.logs if line.startswith('DRY-RUN')]
        self.assertIn('-> would be restarting the depth camera (try 1 of 2): '
                      'systemctl restart --no-block rover-d435i.service', would[0])
        self.assertTrue(any('gave up' in line for line in rover.logs))
        # Nothing for the readiness verdict: nothing is being done.
        self.assertEqual(rover.last.state, sp.State('dry-run'))

    def test_dry_run_same_decisions_at_the_same_times_as_active(self):
        active, dry = Rover(), Rover(mode='dry-run')
        for rover in (active, dry):
            rover.set('px4.connected', False)
            rover.run(1200)
        self.assertEqual([(a.text) for _, a in active.actions],
                         [(a.text) for _, a in dry.intents])
        for (t_active, _), (t_dry, _) in zip(active.actions, dry.intents):
            self.assertLessEqual(abs(t_active - t_dry), 2.0)

    def test_pause(self):
        rover = Rover()
        rover.paused = True
        rover.set('cams.d435i.fps', 0.0)
        rover.unit(NAV2, active='inactive', sub='dead')     # stopped by hand
        self.assert_quiet(rover, 1800)
        self.assertEqual(state_of(rover.last), 'paused')
        self.assertEqual(rover.last.state.acting_on, '')
        self.assertEqual(len([line for line in rover.logs if line.startswith('paused')]), 1)
        # Resumed: everything is counted from zero.
        rover.paused = False
        rover.run(30)
        self.assertEqual(rover.actions, [])
        rover.run(1)                        # the stopped unit: 30 s
        self.assertEqual([a.part for _, a in rover.actions], ['navigation'])
        rover.run(15)                       # no frames: 45 s
        self.assertEqual([a.part for _, a in rover.actions], ['navigation', 'depth_camera'])

    def test_pause_keeps_what_was_given_up(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(400)
        rover.paused = True
        rover.run(5)
        self.assertEqual(rover.last.state, sp.State('paused', gave_up=('depth_camera',)))

    def test_target_not_active(self):
        rover = Rover()
        rover.target_active = False
        for name in rover.units:
            rover.unit(name, active='inactive', sub='dead')
        self.assert_quiet(rover, 600)
        self.assertEqual(rover.last.state.hold, 'target_inactive')

    def test_unit_states_not_readable(self):
        rover = Rover()
        rover.units_known = False
        rover.set('cams.d435i.fps', 0.0)
        self.assert_quiet(rover, 600)
        self.assertEqual(rover.last.state.hold, 'units_unknown')

    def test_bad_mode(self):
        self.assertRaises(ValueError, sp.Policy, mode='off')


class HealthSilence(PolicyCase):
    def test_monitor_active_is_restarted(self):
        rover = Rover()
        rover.set('health_age', 40.0)
        self.assert_acts_after(
            rover, 30, 'monitor',
            ['restart --no-block rover-monitor.service', 'restart the health feed'])

    def test_monitor_starting_is_left_alone(self):
        rover = Rover()
        rover.unit(MONITOR, active='activating', sub='start-post')
        rover.set('health_age', None)
        self.assert_quiet(rover, 1800)

    def test_monitor_inactive_is_started_not_restarted(self):
        rover = Rover()
        rover.unit(MONITOR, active='inactive', sub='dead')
        rover.set('health_age', None)
        self.assert_acts_after(
            rover, 30, 'monitor',
            ['start --no-block rover-monitor.service', 'restart the health feed'])

    def test_feed_silent_says_nothing_about_the_monitor(self):
        rover = Rover()
        rover.feed_alive = False
        self.assert_quiet(rover, 1800)

    def test_no_health_means_no_other_health_row(self):
        # Old values must not be acted on once health has stopped.
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.set('px4.connected', False)
        rover.set('health_age', 30.0)
        rover.run(600)
        self.assertEqual(set(a.part for _, a in rover.actions), set(['monitor']))

    def test_unit_rows_work_without_any_health(self):
        rover = Rover()
        rover.feed_alive = False
        rover.unit(XRCE, active='failed', sub='failed', result='start-limit-hit')
        self.assert_acts_after(
            rover, 10, 'px4_link',
            ['reset-failed rover-xrce.service', 'start --no-block rover-xrce.service'])


class Requirements(PolicyCase):
    def test_unit_waits_for_the_unit_it_requires(self):
        # As after a PX4 that was off at boot: rover-xrce still tries, and
        # rover-px4-bringup's start was dropped with it.
        rover = Rover()
        rover.unit(XRCE, active='activating', sub='start-post')
        rover.unit(BRINGUP, active='inactive', sub='dead')
        rover.set('px4.connected', False)
        rover.set('announce_age', None)
        self.assert_quiet(rover, 900)
        self.assertEqual(rover.last.state.waiting, ('drive_mode',))
        self.assertEqual(len([line for line in rover.logs if 'waiting for that first' in line]), 1)
        rover.unit(XRCE)
        rover.set('px4.connected', True)
        rover.run(2)
        self.assertEqual(rover.commands(), ['start --no-block rover-px4-bringup.service'])

    def test_container_first(self):
        rover = Rover()
        rover.feed_alive = False
        rover.unit(CONTAINER, active='failed', sub='failed', result='timeout')
        for name in rover.units:
            if name not in (CONTAINER, 'rover-mavlink.service', 'rover-px4-hw-monitor.service'):
                rover.unit(name, active='inactive', sub='dead')
        rover.run(11)
        self.assertEqual(rover.commands(), ['reset-failed rover-container.service',
                                            'start --no-block rover-container.service'])
        rover.unit(CONTAINER, active='activating', sub='start')
        self.assert_quiet(rover, 200)

    def test_units_that_are_not_installed_are_nobodys_business(self):
        rover = Rover()
        del rover.units[NAV2]
        del rover.units[RECORDER]
        rover.units['rover-ghost.service'] = sp.UnitState(load='not-found', active='inactive',
                                                          sub='dead')
        rover.units['rover-masked.service'] = sp.UnitState(load='masked', active='inactive',
                                                           sub='dead')
        rover.set('nav2.available', False)
        self.assert_quiet(rover, 600)
        # And the T265's stop and start name only what is there.
        rover.set('cams.t265.imu', False)
        rover.run(46)
        group = 'rover-t265.service rover-d435i.service rover-slam.service'
        self.assertEqual(rover.commands(),
                         ['stop ' + group, 'wait 20 s', 'start --no-block ' + group])

    def test_unit_the_table_does_not_know(self):
        rover = Rover()
        rover.units['rover-new-thing.service'] = sp.UnitState(
            active='failed', sub='failed', result='exit-code')
        action = self.assert_acts_after(
            rover, 10, 'new_thing',
            ['reset-failed rover-new-thing.service', 'start --no-block rover-new-thing.service'])
        self.assertEqual(action.text, 'starting new-thing again (try 1 of 3)')

    def test_the_supervisor_does_not_supervise_itself(self):
        rover = Rover()
        rover.units[sp.SELF_UNIT] = sp.UnitState(active='failed', sub='failed')
        self.assert_quiet(rover, 600)


class TimeGaps(PolicyCase):
    def test_a_gap_between_decisions_is_a_gap_in_the_evidence(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(40)
        rover.now += 120.0                  # the supervisor itself stood still
        rover.run(40)
        self.assertEqual(rover.actions, [])
        rover.run(10)
        self.assertEqual(len(rover.actions), 1)
        self.assertTrue(any(line.startswith('no decision for') for line in rover.logs))


class StateFile(PolicyCase):
    def test_watching(self):
        rover = Rover()
        rover.run(5)
        self.assertEqual(
            sp.render_state(rover.last.state, 1795000000, 'active'),
            'updated=1795000000\n'
            'mode=active\n'
            'state=watching\n'
            'acting_on=\n'
            'action=\n'
            'gave_up=\n'
            'waiting=\n'
            'hold=\n')

    def test_acting(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.set('tf_age_ms', 9000.0)
        rover.set('nav2.available', False)
        rover.run(46)
        self.assertEqual(
            sp.render_state(rover.last.state, 1795000046, 'active'),
            'updated=1795000046\n'
            'mode=active\n'
            'state=acting\n'
            'acting_on=depth_camera\n'
            'action=restarting the depth camera (try 1 of 2)\n'
            'gave_up=\n'
            'waiting=\n'
            'hold=\n')
        rover.run(3)        # the action has run; the settle time has begun
        self.assertEqual(
            sp.render_state(rover.last.state, 1795000049, 'active'),
            'updated=1795000049\n'
            'mode=active\n'
            'state=acting\n'
            'acting_on=depth_camera\n'
            'action=restarting the depth camera (try 1 of 2)\n'
            'gave_up=\n'
            'waiting=slam,navigation\n'
            'hold=\n')

    def test_acting_ends_when_the_part_is_good_again(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(46)
        self.assertEqual(state_of(rover.last), 'acting')
        rover.run(3)
        rover.set('cams.d435i.fps', 7.0)
        rover.run(4)
        self.assertEqual(rover.last.state, sp.State('watching'))
        self.assertTrue(any(line.startswith('depth_camera: good again') for line in rover.logs))

    def test_acting_ends_with_the_settle_time_at_the_latest(self):
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.set('px4.armed', False)
        rover.run(46)
        rover.policy.gave_up['tracking_camera'] = rover.now    # so that no second try follows
        rover.run(400)
        self.assertEqual(state_of(rover.last), 'acting')
        rover.run(200)
        self.assertEqual(state_of(rover.last), 'gave_up')

    def test_gave_up(self):
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.run(1500)
        self.assertEqual(
            sp.render_state(rover.last.state, 1795001500, 'active'),
            'updated=1795001500\n'
            'mode=active\n'
            'state=gave_up\n'
            'acting_on=\n'
            'action=\n'
            'gave_up=tracking_camera\n'
            'waiting=\n'
            'hold=\n')

    def test_acting_on_one_part_with_another_given_up(self):
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.run(1500)
        rover.set('px4.connected', False)
        rover.run(31)
        state = rover.last.state
        self.assertEqual((state.state, state.acting_on, state.gave_up),
                         ('acting', 'px4_link', ('tracking_camera',)))

    def test_paused_and_dry_run(self):
        self.assertEqual(
            sp.render_state(sp.State('paused'), 5, 'active').splitlines()[:3],
            ['updated=5', 'mode=active', 'state=paused'])
        self.assertEqual(
            sp.render_state(sp.State('dry-run'), 5, 'dry-run').splitlines()[:3],
            ['updated=5', 'mode=dry-run', 'state=dry-run'])

    def test_ids_fit_what_rover_monitor_accepts(self):
        # readiness.cpp clean_id(): [a-z0-9_], at most 32 characters.
        allowed = set('abcdefghijklmnopqrstuvwxyz0123456789_')
        policy = sp.Policy()
        names = [u.name for u in sp.UNITS] + ['rover-New.Thing@2.service', 'x' * 80 + '.service']
        for name in names:
            part = policy._spec(name).part
            self.assertTrue(part and len(part) <= 32 and set(part) <= allowed, part)

    def test_action_text_is_plain_and_short(self):
        for unit in sp.UNITS:
            for verb in ('restarting %s', 'starting %s again'):
                text = (verb % unit.label) + ' (try 3 of 3)'
                self.assertLessEqual(len(text), 160)
                for word in ('XRCE', 'DDS', 'EKF', 'rover-', '.service', 'systemctl'):
                    self.assertNotIn(word, text)


class Tables(unittest.TestCase):
    def test_the_ladder_as_designed(self):
        """design.md D4, row by row: time and tries per hour."""
        self.assertEqual(
            [(r.part, r.for_s, r.limit) for r in sp.LADDER],
            [('monitor', 30.0, 3), ('px4_link', 30.0, 3), ('drive_mode', 60.0, 2),
             ('depth_camera', 45.0, 2), ('tracking_camera', 45.0, 2), ('slam', 90.0, 2),
             ('navigation', 180.0, 2)])
        self.assertEqual([(r.state, r.for_s, r.limit) for r in sp.UNIT_ROWS],
                         [('failed', 10.0, 3), ('inactive', 30.0, 3)])

    def test_every_ladder_part_has_a_unit(self):
        parts = dict((u.part, u) for u in sp.UNITS)
        for row in sp.LADDER:
            self.assertIn(row.part, parts)

    def test_affected_parts_and_required_units_exist(self):
        parts = set(u.part for u in sp.UNITS)
        names = set(u.name for u in sp.UNITS)
        for unit in sp.UNITS:
            self.assertTrue(set(unit.affects) <= parts, unit.name)
            self.assertTrue(set(unit.requires) <= names, unit.name)
            self.assertNotIn(unit.part, unit.affects)

    def test_settle_time_covers_what_restarts_with_the_part(self):
        ready = {'tracking_camera': 30, 'depth_camera': 20, 'px4_link': 20, 'drive_mode': 30,
                 'slam': 150, 'navigation': 240, 'monitor': 20}
        by_part = dict((u.part, u) for u in sp.UNITS)
        # What systemd itself restarts along: PartOf= and Requires=.
        restarts_with = {'tracking_camera': ('depth_camera', 'slam', 'navigation'),
                         'slam': ('navigation',), 'px4_link': ('drive_mode',)}
        for part, seconds in ready.items():
            needed = seconds + by_part[part].pause_s + sum(
                ready[p] for p in restarts_with.get(part, ()))
            self.assertGreaterEqual(by_part[part].settle_s, needed, part)
            self.assertTrue(set(restarts_with.get(part, ())) <= set(by_part[part].affects), part)

    def test_only_the_t265_has_a_pause(self):
        self.assertEqual([(u.name, u.pause_s) for u in sp.UNITS if u.pause_s],
                         [('rover-t265.service', 20.0)])

    def test_unit_class(self):
        cases = [
            (None, 'missing'),
            (sp.UnitState(load='not-found', active='inactive', sub='dead'), 'missing'),
            (sp.UnitState(load='masked', active='inactive', sub='dead'), 'missing'),
            (sp.UnitState(), 'active'),
            (sp.UnitState(sub='exited'), 'active'),
            (sp.UnitState(active='failed', sub='failed'), 'failed'),
            (sp.UnitState(active='inactive', sub='dead'), 'inactive'),
            (sp.UnitState(active='inactive', sub='dead', job='0'), 'inactive'),
            (sp.UnitState(active='inactive', sub='dead', job='812'), 'busy'),
            (sp.UnitState(active='activating', sub='start-pre'), 'busy'),
            (sp.UnitState(active='activating', sub='auto-restart'), 'busy'),
            (sp.UnitState(active='deactivating', sub='stop'), 'busy'),
            (sp.UnitState(active='reloading', sub='reload'), 'busy'),
            (sp.UnitState(active='', sub=''), 'busy'),
        ]
        for state, expected in cases:
            self.assertEqual(sp.unit_class(state), expected, state)


if __name__ == '__main__':
    unittest.main()
