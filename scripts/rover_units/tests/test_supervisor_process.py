#!/usr/bin/env python3
"""Tests of supervisor.py, the process around the rules: the executor and the
whole supervisor against a fake `systemctl` on PATH (a small script that
records its arguments and answers `show` from files), on a fake clock.

    python3 -m unittest discover -s scripts/rover_units/tests -v

No real unit is started, stopped or read: the fake is first on PATH and
supervisor.Config is given `systemctl` by name, as on the rover.
"""
import copy
import os
import select
import shutil
import stat
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import supervisor as sv  # noqa: E402
import supervisor_policy as sp  # noqa: E402
from test_supervisor_policy import RECORDER, Rover, healthy_line  # noqa: E402

GROUP = 'rover-t265.service rover-d435i.service rover-slam.service rover-nav2.service'

FAKE_SYSTEMCTL = r'''#!/bin/sh
# Fake systemctl: records its arguments, answers `show` from files, fails or
# hangs on request. Never touches systemd.
dir="${FAKE_SYSTEMCTL_DIR:?}"
printf '%s\n' "$*" >> "${dir}/calls"
if [ "$1" = show ]; then
    if [ -e "${dir}/show_fails" ]; then
        echo "Failed to connect to bus: No such file or directory" >&2
        exit 1
    fi
    case " $* " in
        *" -p Wants "*) cat "${dir}/wants" ;;
        *) cat "${dir}/show" ;;
    esac
    exit 0
fi
verb="$1"
if [ -e "${dir}/hang_${verb}" ]; then
    exec sleep 60
fi
if [ -e "${dir}/fail_${verb}" ]; then
    echo "Job for ${verb} failed because the control process exited with error code." >&2
    exit 1
fi
exit 0
'''


class FakeSystemctl(object):
    """`systemctl` first on PATH for the duration of a test."""

    def __init__(self, root):
        self.dir = os.path.join(root, 'systemctl-state')
        bin_dir = os.path.join(root, 'bin')
        os.makedirs(self.dir)
        os.makedirs(bin_dir)
        path = os.path.join(bin_dir, 'systemctl')
        with open(path, 'w') as handle:
            handle.write(FAKE_SYSTEMCTL)
        os.chmod(path, stat.S_IRWXU)
        self._saved = dict((k, os.environ.get(k)) for k in ('PATH', 'FAKE_SYSTEMCTL_DIR'))
        os.environ['PATH'] = bin_dir + os.pathsep + os.environ.get('PATH', '')
        os.environ['FAKE_SYSTEMCTL_DIR'] = self.dir

    def close(self):
        for key, value in self._saved.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value

    def flag(self, name, on=True):
        path = os.path.join(self.dir, name)
        if on:
            open(path, 'w').close()
        elif os.path.exists(path):
            os.unlink(path)

    def calls(self, with_show=False):
        try:
            with open(os.path.join(self.dir, 'calls')) as handle:
                lines = handle.read().splitlines()
        except OSError:
            return []
        return [c for c in lines if with_show or not c.startswith('show ')]

    def answer(self, units, target_active=True):
        """What `show` prints, as systemd 245 prints it: blocks in its own
        property order, an empty Job left out."""
        blocks = ['Id=%s\nLoadState=loaded\nActiveState=%s\nSubState=%s\nResult=success'
                  % (sp.TARGET, 'active' if target_active else 'inactive',
                     'active' if target_active else 'dead')]
        for name, state in units.items():
            lines = ['Id=%s' % name, 'LoadState=%s' % state.load,
                     'ActiveState=%s' % state.active, 'SubState=%s' % state.sub,
                     'Result=%s' % state.result]
            if state.job not in ('', '0'):
                lines.insert(0, 'Job=%s' % state.job)
            blocks.append('\n'.join(lines))
        with open(os.path.join(self.dir, 'show'), 'w') as handle:
            handle.write('\n\n'.join(blocks) + '\n')
        with open(os.path.join(self.dir, 'wants'), 'w') as handle:
            handle.write('Wants=%s %s docker.service\n'
                         % (' '.join(sorted(units)), sp.SELF_UNIT))


def finish(executor, now, hold=''):
    """Poll at one instant until the executor waits for the clock (a pause,
    a hold) or is done. A client it started gets the real time it needs."""
    while True:
        result = executor.poll(now, hold)
        proc = executor._proc   # pylint: disable=protected-access
        if result is not None or proc is None:
            return result
        proc.wait(timeout=10)


def drive(executor, fake, start, until, step=0.5, hold=lambda now: ''):
    """Run the executor on a fake clock. (result, [(time, call)])."""
    now, seen, count, result = start, [], len(fake.calls()), None
    while now <= until:
        result = finish(executor, now, hold(now))
        calls = fake.calls()
        seen += [(now, call) for call in calls[count:]]
        count = len(calls)
        if result is not None:
            break
        now += step
    return result, seen


def action_from(scenario):
    """The action the rules decide in a scenario of test_supervisor_policy."""
    rover = Rover()
    scenario(rover)
    rover.run(60)
    return rover.actions[0][1]


def t265_without_imu(rover):
    rover.set('cams.t265.imu', False)


class ProcessCase(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp(prefix='supervisor-test-')
        self.fake = FakeSystemctl(self.root)
        self.logs = []

    def tearDown(self):
        self.fake.close()
        shutil.rmtree(self.root, ignore_errors=True)


class ExecutorWithFakeSystemctl(ProcessCase):
    def executor(self, restart_feed=None):
        return sv.Executor('systemctl', self.logs.append, restart_feed)

    def test_t265_stop_pause_then_start_with_the_d435i(self):
        action = action_from(t265_without_imu)
        executor = self.executor()
        executor.start(action, 100.0)
        result, seen = drive(executor, self.fake, 100.0, 200.0)
        self.assertEqual([call for _, call in seen],
                         ['stop ' + GROUP, 'start --no-block ' + GROUP])
        (t_stop, _), (t_start, start) = seen
        self.assertEqual(t_stop, 100.0)
        # 20 s between the stop's end and the start: the T265 VPU needs it.
        self.assertGreaterEqual(t_start - t_stop, 20.0)
        self.assertLess(t_start - t_stop, 21.0)
        self.assertIn('rover-t265.service', start.split())
        self.assertIn('rover-d435i.service', start.split())
        ok, detail, _ = result
        self.assertTrue(ok, detail)
        self.assertFalse(executor.busy)

    def test_armed_during_the_pause_holds_the_start_until_disarmed(self):
        action = action_from(t265_without_imu)
        executor = self.executor()
        executor.start(action, 100.0)
        result, seen = drive(executor, self.fake, 100.0, 400.0,
                             hold=lambda now: 'armed' if 105.0 <= now < 300.0 else '')
        self.assertEqual(seen, [(100.0, 'stop ' + GROUP), (300.0, 'start --no-block ' + GROUP)])
        self.assertTrue(result[0])
        self.assertEqual(
            [line for line in self.logs if 'holding' in line or 'going on' in line],
            ['tracking_camera: armed: holding "systemctl start --no-block %s" and the steps '
             'after it' % GROUP,
             'tracking_camera: going on with "systemctl start --no-block %s"' % GROUP])

    def test_a_step_that_runs_is_not_interrupted_by_a_hold(self):
        action = action_from(t265_without_imu)
        self.fake.flag('hang_stop')
        executor = self.executor()
        executor.start(action, 100.0)
        self.assertIsNone(executor.poll(100.0))
        proc = executor._proc   # pylint: disable=protected-access
        self.assertIsNotNone(proc)
        self.assertIsNone(executor.poll(101.0, 'armed'))
        self.assertIs(executor._proc, proc)     # pylint: disable=protected-access
        self.assertIsNone(proc.poll())
        executor.abort()
        self.assertIsNotNone(proc.poll())

    def test_failed_unit_is_reset_then_started(self):
        def failed_recorder(rover):
            rover.unit(RECORDER, active='failed', sub='failed', result='exit-code')
        executor = self.executor()
        executor.start(action_from(failed_recorder), 100.0)
        result, seen = drive(executor, self.fake, 100.0, 120.0)
        self.assertEqual([call for _, call in seen],
                         ['reset-failed rover-recorder.service',
                          'start --no-block rover-recorder.service'])
        self.assertTrue(result[0])

    def test_monitor_restart_also_restarts_the_feed(self):
        def silent_monitor(rover):
            rover.set('health_age', 60.0)
        restarted = []
        executor = self.executor(lambda: restarted.append(True))
        executor.start(action_from(silent_monitor), 100.0)
        result, seen = drive(executor, self.fake, 100.0, 120.0)
        self.assertEqual([call for _, call in seen], ['restart --no-block rover-monitor.service'])
        self.assertEqual(restarted, [True])
        self.assertTrue(result[0])

    def test_a_failing_step_is_reported_and_the_next_still_runs(self):
        self.fake.flag('fail_stop')
        executor = self.executor()
        executor.start(action_from(t265_without_imu), 100.0)
        result, seen = drive(executor, self.fake, 100.0, 200.0)
        self.assertEqual([call for _, call in seen],
                         ['stop ' + GROUP, 'start --no-block ' + GROUP])
        ok, detail, _ = result
        self.assertFalse(ok)
        self.assertIn('systemctl stop %s (exit code 1: Job for stop failed' % GROUP, detail)
        self.assertTrue(any('step failed' in line for line in self.logs))

    def wait_for_call(self, count, seconds=5.0):
        """The fake clock jumps; the fake systemctl needs real time to start."""
        deadline = time.monotonic() + seconds
        while len(self.fake.calls()) < count and time.monotonic() < deadline:
            time.sleep(0.01)

    def test_a_step_that_does_not_answer_is_given_up_after_its_time(self):
        self.fake.flag('hang_stop')
        executor = self.executor()
        executor.start(action_from(t265_without_imu), 100.0)
        self.assertIsNone(executor.poll(100.0))
        self.wait_for_call(1)
        proc = executor._proc   # pylint: disable=protected-access
        self.assertIsNone(executor.poll(399.0))     # within its 300 s
        self.assertIsNone(proc.poll())
        self.assertIsNone(finish(executor, 401.0))  # given up; the pause begins
        self.assertIsNotNone(proc.poll())           # the client is gone
        result = finish(executor, 421.5)
        ok, detail, _ = result
        self.assertFalse(ok)
        self.assertIn('no answer after 300 s', detail)
        self.assertEqual(self.fake.calls(), ['stop ' + GROUP, 'start --no-block ' + GROUP])

    def test_abort_names_what_was_left_undone(self):
        executor = self.executor()
        executor.start(action_from(t265_without_imu), 100.0)
        finish(executor, 100.0)
        executor.abort()
        self.assertFalse(executor.busy)
        self.assertIn('not done: wait 20 s; systemctl start --no-block ' + GROUP, self.logs[-1])
        self.assertEqual(self.fake.calls(), ['stop ' + GROUP])


class FakeFeed(object):
    """Stands in for health_feed.py: the test sets `latest`."""

    def __init__(self):
        self.latest = None
        self.restarts = 0
        self.stopped = False

    def fileno(self):
        return None

    def pump(self, now):
        pass

    def service(self, now):
        pass

    def stop(self):
        self.stopped = True

    def restart(self, now):
        self.restarts += 1


class Rig(object):
    """A supervisor process on a fake clock, with the fake systemctl, a fake
    feed and its files in a temporary run directory."""

    def __init__(self, fake, run_dir, mode='active'):
        self.fake = fake
        self.run_dir = run_dir
        self.now = 5000.0
        self.wall = 1795000000
        self.logs = []
        self.line = healthy_line()
        self.units = dict((u.name, sp.UnitState()) for u in sp.UNITS)
        self.units['rover-container.service'] = sp.UnitState(sub='exited')
        self.target_active = True
        self.feed = FakeFeed()
        config = sv.Config(mode, '', run_dir, 'systemctl',
                           feed_command=['true'], feed_stop_command=['true'])
        self.sup = sv.Supervisor(config, clock=lambda: self.now, wall=lambda: self.wall,
                                 write=self.logs.append, feed=self.feed)

    def set(self, path, value):
        keys = path.split('.')
        node = self.line
        for key in keys[:-1]:
            node = node[key]
        node[keys[-1]] = value

    def tick(self):
        self.fake.answer(self.units, self.target_active)
        self.feed.latest = sp.Snapshot(self.now - 0.3, copy.deepcopy(self.line))
        self.sup.tick(self.now)
        proc = self.sup.executor._proc  # pylint: disable=protected-access
        if proc is not None:
            proc.wait(timeout=10)       # the fake answers in milliseconds
        self.now += 1.0
        self.wall += 1

    def run(self, seconds):
        for _ in range(int(seconds)):
            self.tick()

    def state(self):
        with open(os.path.join(self.run_dir, 'supervisor.state')) as handle:
            return handle.read()

    def state_fields(self):
        return dict(line.split('=', 1) for line in self.state().splitlines())

    def state_text(self, test):
        """The state file without its first line, which must be the time of
        one of the last two ticks (it is rewritten at least every 2 s)."""
        first, rest = self.state().split('\n', 1)
        test.assertIn(first, ['updated=%d' % (self.wall - 1), 'updated=%d' % (self.wall - 2)])
        return rest


class SupervisorWithFakeSystemctl(ProcessCase):
    def rig(self, mode='active'):
        return Rig(self.fake, os.path.join(self.root, 'run'), mode)

    def test_healthy_rover_runs_nothing_and_reports_watching(self):
        rig = self.rig()
        rig.run(120)
        self.assertEqual(self.fake.calls(), [])
        self.assertTrue(any(c.startswith('show -p Wants') for c in self.fake.calls(True)))
        self.assertEqual(rig.state_text(self),
                         'mode=active\nstate=watching\nacting_on=\naction=\n'
                         'gave_up=\nwaiting=\nhold=\n')

    def test_depth_camera_without_frames_is_restarted_and_reported(self):
        rig = self.rig()
        rig.set('cams.d435i.fps', 0.0)
        rig.run(45)
        self.assertEqual(self.fake.calls(), [])
        rig.run(1)
        self.assertEqual(self.fake.calls(), ['restart --no-block rover-d435i.service'])
        fields = rig.state_fields()
        self.assertEqual((fields['state'], fields['acting_on'], fields['action']),
                         ('acting', 'depth_camera', 'restarting the depth camera (try 1 of 2)'))
        self.assertTrue(any(line.startswith('depth_camera: no frames') for line in rig.logs))

    def test_dry_run_decides_and_runs_nothing(self):
        rig = self.rig('dry-run')
        rig.set('cams.d435i.fps', 0.0)
        rig.units[RECORDER] = sp.UnitState(active='failed', sub='failed', result='exit-code')
        rig.run(300)
        self.assertEqual(self.fake.calls(), [])
        would = [line for line in rig.logs if line.startswith('DRY-RUN')]
        self.assertTrue(any('would be restarting the depth camera' in line for line in would))
        self.assertTrue(any('would be starting the recorder again' in line for line in would))
        self.assertEqual(rig.state_text(self),
                         'mode=dry-run\nstate=dry-run\nacting_on=\naction=\n'
                         'gave_up=\nwaiting=\nhold=\n')

    def test_pause_file(self):
        rig = self.rig()
        os.makedirs(rig.run_dir, exist_ok=True)
        open(os.path.join(rig.run_dir, 'supervisor.pause'), 'w').close()
        rig.units['rover-nav2.service'] = sp.UnitState(active='inactive', sub='dead')
        rig.run(200)
        self.assertEqual(self.fake.calls(), [])
        self.assertEqual(rig.state_fields()['state'], 'paused')
        os.unlink(os.path.join(rig.run_dir, 'supervisor.pause'))
        rig.run(31)
        self.assertEqual(self.fake.calls(), ['start --no-block rover-nav2.service'])

    def test_pause_during_the_t265_pause_holds_its_start(self):
        rig = self.rig()
        rig.set('cams.t265.imu', False)
        rig.run(46)
        self.assertEqual(self.fake.calls(), ['stop ' + GROUP])
        open(os.path.join(rig.run_dir, 'supervisor.pause'), 'w').close()
        rig.run(60)
        self.assertEqual(self.fake.calls(), ['stop ' + GROUP])
        os.unlink(os.path.join(rig.run_dir, 'supervisor.pause'))
        rig.run(2)
        self.assertEqual(self.fake.calls(), ['stop ' + GROUP, 'start --no-block ' + GROUP])

    def test_armed_during_the_t265_pause_holds_its_start(self):
        rig = self.rig()
        rig.set('cams.t265.imu', False)
        rig.run(46)
        rig.set('px4.armed', True)
        rig.run(60)
        self.assertEqual(self.fake.calls(), ['stop ' + GROUP])
        self.assertEqual(rig.state_fields()['hold'], 'armed')
        rig.set('px4.armed', False)
        rig.run(2)
        self.assertEqual(self.fake.calls(), ['stop ' + GROUP, 'start --no-block ' + GROUP])

    def test_unit_states_that_cannot_be_read_hold_everything(self):
        rig = self.rig()
        self.fake.flag('show_fails')
        rig.set('cams.d435i.fps', 0.0)
        rig.run(200)
        self.assertEqual(self.fake.calls(), [])
        self.assertEqual(rig.state_fields()['hold'], 'units_unknown')
        self.assertTrue(any('Failed to connect to bus' in line for line in rig.logs))

    def test_target_stopped_holds_everything(self):
        rig = self.rig()
        rig.target_active = False
        for name in rig.units:
            rig.units[name] = sp.UnitState(active='inactive', sub='dead')
        rig.run(200)
        self.assertEqual(self.fake.calls(), [])

    def test_history_is_kept_within_a_mode(self):
        first = self.rig()
        first.set('cams.d435i.fps', 0.0)
        first.run(46)
        first.sup.shutdown()
        self.assertFalse(os.path.exists(os.path.join(first.run_dir, 'supervisor.state')))
        self.assertTrue(first.feed.stopped)
        second = self.rig()
        second.now = first.now
        second.set('cams.d435i.fps', 0.0)
        second.run(200)
        self.assertEqual(self.fake.calls(), ['restart --no-block rover-d435i.service'] * 2)
        self.assertEqual(second.state_fields()['gave_up'], 'depth_camera')

    def test_a_dry_run_does_not_use_up_the_limits_of_an_active_run(self):
        dry = self.rig('dry-run')
        dry.set('cams.d435i.fps', 0.0)
        dry.set('px4.armed', True)
        dry.run(3)
        dry.set('px4.armed', False)
        dry.run(400)                    # two "would be" tries, gave up
        self.assertEqual(dry.sup.policy.gave_up.keys(), set(['depth_camera']))
        dry.set('px4.armed', True)
        dry.run(2)                      # last word from PX4: armed
        dry.sup.shutdown()
        active = self.rig('active')
        active.now = dry.now
        self.assertEqual(active.sup.policy.history()['attempts'], {})
        self.assertEqual(active.sup.policy.gave_up, {})
        self.assertIs(active.sup.policy.armed, True)
        self.assertTrue(any('keeping only the last known armed state' in line
                            for line in active.logs))
        active.set('cams.d435i.fps', 0.0)
        active.set('px4.armed', False)
        active.run(46)
        self.assertEqual(self.fake.calls(), ['restart --no-block rover-d435i.service'])
        self.assertEqual(active.state_fields()['action'],
                         'restarting the depth camera (try 1 of 2)')

    def test_cleanup_removes_the_state_file(self):
        rig = self.rig()
        rig.run(3)
        self.assertEqual(sv.main(['--cleanup', '--run-dir', rig.run_dir]), 0)
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'supervisor.state')))

    def test_lock_allows_one_supervisor(self):
        first, second = self.rig(), self.rig()
        self.assertTrue(first.sup.take_lock())
        self.assertFalse(second.sup.take_lock())
        for rig in (first, second):
            os.close(rig.sup._lock)     # pylint: disable=protected-access

    def test_lock_file_planted_as_a_link_is_not_followed(self):
        rig = self.rig()
        os.makedirs(rig.run_dir, exist_ok=True)
        target = os.path.join(self.root, 'not-to-be-created')
        os.symlink(target, os.path.join(rig.run_dir, 'supervisor.lock'))
        self.assertRaises(OSError, rig.sup.take_lock)
        self.assertFalse(os.path.exists(target))


class Parsing(unittest.TestCase):
    def test_show_as_systemd_245_prints_it(self):
        text = ('Id=rover-d435i.service\nLoadState=loaded\nActiveState=active\n'
                'SubState=running\nResult=success\n\n'
                'Job=2291\nId=rover-nav2.service\nLoadState=loaded\nActiveState=inactive\n'
                'SubState=dead\nResult=success\n\n'
                'Id=rover-ghost.service\nLoadState=not-found\nActiveState=inactive\n'
                'SubState=dead\nResult=success\n')
        units = sv.parse_show(text)
        self.assertEqual(units['rover-d435i.service'], sp.UnitState())
        self.assertEqual(sp.unit_class(units['rover-nav2.service']), 'busy')
        self.assertEqual(sp.unit_class(units['rover-ghost.service']), 'missing')

    def test_show_with_an_empty_job_as_newer_systemd_prints_it(self):
        units = sv.parse_show('Id=rover-t265.service\nLoadState=loaded\nActiveState=failed\n'
                              'SubState=failed\nResult=start-limit-hit\nJob=\n')
        self.assertEqual(sp.unit_class(units['rover-t265.service']), 'failed')

    def test_wants_keeps_only_rover_services_and_not_itself(self):
        self.assertEqual(
            sv.parse_wants('Wants=rover-xrce.service docker.service rover-supervisor.service '
                           'rover-d435i.service other.target rover-xrce.service\n'),
            ['rover-xrce.service', 'rover-d435i.service'])

    def test_wants_leaves_the_lidar_out(self):
        # rover-lidar is in the target where ROVER_LIDAR=rplidar enabled it,
        # but the supervisor does not watch it (UNSUPERVISED).
        self.assertEqual(
            sv.parse_wants('Wants=rover-lidar.service rover-xrce.service rover-t265.service\n'),
            ['rover-xrce.service', 'rover-t265.service'])


class FeedReader(unittest.TestCase):
    """supervisor.Feed against a stand-in process (sh), not the container."""

    def setUp(self):
        self.root = tempfile.mkdtemp(prefix='supervisor-feed-test-')
        self.logs = []
        self.feeds = []

    def tearDown(self):
        for feed in self.feeds:
            feed.stop()
        shutil.rmtree(self.root, ignore_errors=True)

    def feed(self, script):
        feed = sv.Feed(['sh', '-c', script], ['true'], os.path.join(self.root, 'feed.pid'),
                       self.logs.append)
        self.feeds.append(feed)
        return feed

    @staticmethod
    def read_until(feed, now, done, seconds=5.0):
        deadline = time.monotonic() + seconds
        while not done() and time.monotonic() < deadline:
            fd = feed.fileno()
            if fd is None:
                time.sleep(0.05)
            else:
                select.select([fd], [], [], 0.1)
            feed.pump(now)

    def test_json_lines_become_the_latest_snapshot_and_the_rest_is_logged(self):
        feed = self.feed('echo "[supervisor-feed] starting (pid $$)"; '
                         'echo \'{"health_age": 0.2, "up": 1.0}\'; echo "{broken"; exec sleep 60')
        feed.service(100.0)
        self.read_until(feed, 100.5, lambda: 'health feed: {broken' in self.logs)
        self.assertEqual(feed.latest, sp.Snapshot(100.5, {'health_age': 0.2, 'up': 1.0}))
        self.assertTrue(any(line.startswith('health feed: [supervisor-feed] starting (pid ')
                            for line in self.logs))

    def test_a_quiet_feed_is_started_again_after_a_pause(self):
        feed = self.feed('echo \'{"up": 1.0}\'; exec sleep 60')
        feed.service(100.0)
        self.read_until(feed, 100.5, lambda: feed.latest is not None)
        proc = feed.proc
        feed.service(115.0)
        self.assertIs(feed.proc, proc)          # 15 s is still within its time
        feed.service(116.0)
        self.assertIsNone(feed.proc)
        self.assertIsNotNone(proc.poll())       # stopped, not left behind
        self.assertTrue(any('printed nothing for 15 s' in line for line in self.logs))
        feed.service(120.0)
        self.assertIsNone(feed.proc)            # waits 5 s before the next start
        feed.service(121.0)
        self.assertIsNotNone(feed.proc)

    def test_a_feed_that_ends_is_started_again_with_growing_pauses(self):
        feed = self.feed('exit 3')     # as when rover_monitor.msg cannot be imported
        feed.service(100.0)
        self.read_until(feed, 100.0, lambda: feed.fileno() is None)
        feed.proc.wait(timeout=5)
        feed.service(101.0)
        self.assertTrue(any('ended with exit code 3' in line for line in self.logs))
        self.assertTrue(any('next start in 5 s' in line for line in self.logs))
        feed.service(106.0)
        self.read_until(feed, 106.0, lambda: feed.fileno() is None)
        feed.proc.wait(timeout=5)
        feed.service(107.0)
        self.assertTrue(any('next start in 10 s' in line for line in self.logs))


if __name__ == '__main__':
    unittest.main()
