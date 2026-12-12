"""The runner with a fake rover, pose feed and world: verdicts, the stops it makes by itself,
and the end (goal cancelled, disarmed) whatever happened."""

import math
import os
import signal
import threading

import pytest
import yaml

from conftest import COURSE_DIR
from driving_scenarios.rover import Px4State
from driving_scenarios.runner import session_misfits
from driving_scenarios.scenario import load_scenario
from fakes import ENVIRON, SESSION, FakeRover, FakeSim, make_runner


def course(x, y=0.0, yaw_deg=0.0):
    return {'course': {'x': x, 'y': y, 'yaw_deg': yaw_deg}}


def drive_act(name='drive', x=2.0, y=0.0, timeout_s=60.0, **extra):
    act = {'act': name, 'action': {'acquire_position': course(x, y)}, 'timeout_s': timeout_s,
           'expect': {'goal': 'succeeded', 'stop_error': {'along_m': 0.10, 'across_m': 0.05, 'yaw_deg': 10.0},
                      'backward_m': 0.02}}
    act.update(extra)
    return act


def scenario(tmp_path, story=None, **top):
    d = {'format': 1, 'name': 'test_scenario', 'description': 'a test', 'course': 'hall',
         'session': {'lane_controller': 'frenet', 'course_markers': 'any'},
         'init': {'position': course(0.0)},
         'story': story or [drive_act()],
         'expect': {'lane_deviation': {'max_m': 0.05}, 'tilt_deg': 5.0}}
    d.update(top)
    d = {k: v for k, v in d.items() if v is not None}
    p = tmp_path / 'test_scenario.yaml'
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return load_scenario(str(p), course_dir=COURSE_DIR)


def stopped_and_disarmed(rover, result):
    assert not rover.armed
    assert rover.disarm_commands >= 1
    assert result['end']['disarm']['arming_state'] == 1
    g = rover.goal()
    assert g is None or g.done


# -- runs that end as designed -------------------------------------------------------------

def test_passing_story(tmp_path):
    sc = scenario(tmp_path, story=[drive_act('first'),
                                   {'act': 'pause', 'action': {'wait': 1.0}, 'expect': {'moved_m': 0.01}},
                                   drive_act('second', x=3.0)])
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert r['exit_code'] == 0
    assert [a['act'] for a in r['acts']] == ['first', 'pause', 'second']
    assert all(a['ended_by'] == 'stop trigger' for a in r['acts'])
    assert r['acts'][0]['goal']['status'] == 'succeeded'
    assert r['acts'][1]['duration_s'] == pytest.approx(1.0, abs=0.06)
    assert {v['key'] for v in r['story']['verdicts']} == {'lane_deviation.max_m', 'tilt_deg'}
    assert rover.arm_commands == 1
    assert rover.goals == [(2.0, 0.0, 0.0), (3.0, 0.0, 0.0)]
    stopped_and_disarmed(rover, r)
    assert lines[0].startswith('START scenario test_scenario')
    # The stop error of the first act: 0.03 m short of the target, straight.
    se = r['acts'][0]['report']['stop_error']
    assert se['along_m'] == pytest.approx(-0.03, abs=1e-6)
    # The stack's speed limits and the real-time factor are recorded with the result.
    sp = r['stack_parameters']
    assert sp['controller_server']['FollowLane.max_speed_mps'] == 0.30
    assert sp['velocity_smoother']['max_velocity'] == [0.5, 0.0, 2.0]
    assert sp['rover_manual_mode']['max_speed'] is None          # not read: recorded as such
    assert r['story']['real_time_factor'] == pytest.approx(1.0)
    assert r['acts'][0]['real_time_factor'] == pytest.approx(1.0)


def test_failing_verdict(tmp_path):
    sc = scenario(tmp_path)
    sim = FakeSim()
    rover = FakeRover(sim)
    rover.stop_short_m = 0.20
    runner, sim, rover, world, lines = make_runner(sc, sim=sim, rover=rover)
    r = runner.run()
    assert r['verdict'] == 'FAIL'
    assert r['exit_code'] == 1
    assert r['reason'] == 'failed: stop_error.along_m'
    v = next(v for v in r['acts'][0]['verdicts'] if v['key'] == 'stop_error.along_m')
    assert v['measured'] == pytest.approx(-0.20, abs=1e-4) and v['result'] == 'FAIL'
    stopped_and_disarmed(rover, r)


def test_set_position_and_a_refused_goal(tmp_path):
    story = [
        {'act': 'wrong_start', 'action': {'set_position': {'position': course(0.0), 'error': {'yaw_deg': 40.0}}},
         'stop_trigger': [[{'position_state': 'unconfirmed'}, {'elapsed': 1.0}]], 'timeout_s': 5},
        {'act': 'refused', 'action': {'acquire_position': course(2.0)},
         'stop_trigger': [[{'goal': 'done'}], [{'elapsed': 2.0}]], 'timeout_s': 10,
         'expect': {'goal': 'aborted', 'error_code': 91, 'reason_contains': 'course position unconfirmed',
                    'moved_m': 0.01}},
        {'act': 'right_start', 'action': {'set_position': {'position': course(0.0)}},
         'stop_trigger': [[{'position_state': 'confirmed'}]], 'timeout_s': 30},
    ]
    sc = scenario(tmp_path, story=story, expect=None)
    runner, sim, rover, world, lines = make_runner(sc)
    states = iter(['unconfirmed', 'confirmed'])
    plain = rover.set_position

    def set_position(*a, **k):
        rover.after_set_position = next(states)
        return plain(*a, **k)
    rover.set_position = set_position
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert rover.set_positions[0] == pytest.approx((0.0, 0.0, math.radians(40.0)))
    assert rover.set_positions[1] == pytest.approx((0.0, 0.0, 0.0))
    assert r['acts'][0]['duration_s'] == pytest.approx(1.0, abs=0.06)
    assert r['acts'][1]['goal']['status'] == 'aborted' and r['acts'][1]['goal']['error_code'] == 91
    assert r['acts'][1]['duration_s'] < 0.1
    stopped_and_disarmed(rover, r)


def test_cancel_event_and_stop_distance(tmp_path):
    act = drive_act(events=[{'event': 'operator_cancels', 'start_trigger': [[{'traveled_distance': 1.0}]],
                             'action': 'cancel_goal'}],
                    expect={'goal': 'canceled',
                            'stop_distance': {'after': 'operator_cancels',
                                              'decel_mps2': 'velocity_smoother/max_decel[0]', 'latency_s': 0.25}})
    sc = scenario(tmp_path, story=[act])
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert rover.cancels == 1                       # the event fired once
    ev = r['acts'][0]['events'][0]
    assert ev['fired_t'] is not None
    assert ev['speed_mps'] == pytest.approx(0.5)    # the fake drives 0.5 m/s
    v = r['acts'][0]['verdicts'][1]
    assert v['key'] == 'stop_distance after operator_cancels'
    assert v['measured'] == pytest.approx(0.10, abs=0.01)    # the fake rolls 0.10 m after a cancel
    # 0.5^2 / (2 * 2.5) + 0.5 * 0.25, the deceleration read from the (fake) stack.
    assert v['limit_m'] == pytest.approx(0.175) and v['speed_mps'] == pytest.approx(0.5)
    assert r['stack_parameters']['velocity_smoother']['max_decel'] == [-2.5, 0.0, -3.2]
    assert any('true speed 0.50 m/s' in ln for ln in lines)


def test_a_limit_parameter_that_cannot_be_read(tmp_path):
    act = drive_act(events=[{'event': 'operator_cancels', 'start_trigger': [[{'traveled_distance': 1.0}]],
                             'action': 'cancel_goal'}],
                    expect={'stop_distance': {'after': 'operator_cancels',
                                              'decel_mps2': 'velocity_smoother/max_decel[0]', 'latency_s': 0.25}})
    sc = scenario(tmp_path, story=[act])
    runner, sim, rover, world, lines = make_runner(sc)
    del rover.params['velocity_smoother/max_decel']
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert r['reason'] == ("the scenario's limits need stack parameters that could not be read: "
                           'velocity_smoother/max_decel[0]')
    assert rover.arm_commands == 0


def test_a_goal_does_not_outlive_its_act(tmp_path):
    act = {'act': 'short', 'action': {'acquire_position': course(2.0)}, 'stop_trigger': [[{'elapsed': 1.0}]],
           'timeout_s': 10}
    sc = scenario(tmp_path, story=[act], expect=None)
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert r['acts'][0]['goal']['status'] == 'active'
    assert r['acts'][0]['goal']['after_act_end'] == 'canceled'
    assert rover.cancels == 1
    assert 'goal_cancelled' not in r['end']        # nothing left to cancel at the end


def test_init_drive_first(tmp_path):
    sc = scenario(tmp_path)
    sim = FakeSim(x=-1.0)
    runner, sim, rover, world, lines = make_runner(sc, sim=sim)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert r['init']['drove'] is True
    assert r['init']['drive']['goal']['status'] == 'succeeded'
    assert rover.goals[0] == (0.0, 0.0, 0.0)
    assert rover.arm_commands == 1
    # The init drive is sampled as init, not judged: the act's samples start where it ended.
    assert any(s.act == 'init' and s.speed > 0.1 for s in runner.samples)
    act = [s for s in runner.samples if s.act == 'drive']
    assert act[0].x == pytest.approx(-0.03, abs=1e-6)


# -- stops the runner makes by itself: ABORTED, goal cancelled, disarmed ------------------------

def test_act_timeout(tmp_path):
    sc = scenario(tmp_path, story=[drive_act(timeout_s=2.0)])
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'ABORTED'
    assert r['exit_code'] == 2
    assert 'act drive: timeout_s 2 ran out' in r['reason']
    assert r['acts'][0]['ended_by'] == 'aborted: timeout'
    assert r['end']['goal_cancelled'] is True and rover.cancels == 1
    stopped_and_disarmed(rover, r)


def test_tilt_stops_the_run(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    sim.at(101.0, lambda: setattr(sim, 'roll', math.radians(20.0)))
    r = runner.run()
    assert r['verdict'] == 'ABORTED'
    assert r['reason'].startswith('tilted 20.0 deg')
    assert 'not upright at the end' in r['reason']
    assert rover.cancels == 1
    stopped_and_disarmed(rover, r)


def test_leaving_the_lanes_stops_the_run(tmp_path):
    sc = scenario(tmp_path, story=[drive_act(y=0.6)])
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'ABORTED'
    assert 'base_link left the lanes' in r['reason']
    assert abs(runner.samples[-1].y) < 0.40
    stopped_and_disarmed(rover, r)


def test_an_exception_inside_an_act_still_cancels_and_disarms(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    rover.raise_in_estimate_at = 101.0
    r = runner.run()
    assert r['verdict'] == 'ABORTED'
    assert r['reason'] == "internal error: RuntimeError('estimate broke')"
    assert 'Traceback' in r['traceback']
    assert rover.cancels == 1
    stopped_and_disarmed(rover, r)


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_a_signal_still_cancels_and_disarms(tmp_path, sig):
    if threading.current_thread() is not threading.main_thread():
        pytest.skip('signal handlers need the main thread')
    before = signal.getsignal(sig)
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    sim.at(101.0, lambda: os.kill(os.getpid(), sig))
    r = runner.run()
    assert r['verdict'] == 'ABORTED'
    assert r['reason'] == f'{signal.Signals(sig).name} received'
    assert rover.cancels == 1
    stopped_and_disarmed(rover, r)
    assert signal.getsignal(sig) is before        # the runner gives the handler back


def test_silent_pose_feed(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    sim.at(101.0, lambda: setattr(sim, 'feed_stopped_at', sim.wall))
    r = runner.run()
    assert r['verdict'] == 'ABORTED'
    assert r['reason'].startswith("Gazebo's pose feed is silent")
    # Gazebo and PX4 SITL stand still together: the disarm goes out, but no status confirms it.
    assert 'PX4 did not report disarmed' in r['reason']
    assert 'no pose from Gazebo for the upright check' in r['reason']
    assert rover.disarm_commands >= 2 and rover.cancels == 1


def test_px4_status_disappears(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    sim.at(101.0, lambda: setattr(rover, 'px4', lambda: Px4State(2, 0, True, 7, 'fake')))
    r = runner.run()
    assert r['verdict'] == 'ABORTED'
    assert r['reason'].startswith('PX4 status disappeared')
    assert rover.cancels == 1 and rover.disarm_commands >= 1


def test_action_server_disappears(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    sim.at(101.0, lambda: setattr(rover, 'server', False))
    r = runner.run()
    assert r['verdict'] == 'ABORTED'
    assert r['reason'] == 'the Nav2 action server navigate_to_pose disappeared'
    stopped_and_disarmed(rover, r)


# -- runs that cannot start: NOT RUN, never armed ------------------------------------------------

def test_init_elsewhere_with_otherwise_fail(tmp_path):
    sc = scenario(tmp_path, init={'position': course(0.0), 'otherwise': 'fail'})
    runner, sim, rover, world, lines = make_runner(sc, sim=FakeSim(x=0.5))
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert r['exit_code'] == 3
    assert r['reason'].startswith('init: base_link stands at')
    assert 'along +0.500 m' in r['reason']
    assert rover.arm_commands == 0 and rover.disarm_commands == 0 and rover.goals == []


def test_refused_arm(tmp_path):
    sc = scenario(tmp_path)
    sim = FakeSim()
    rover = FakeRover(sim)
    rover.arm_refused = True
    runner, sim, rover, world, lines = make_runner(sc, sim=sim, rover=rover)
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert r['reason'].startswith('PX4 did not arm within 10 s: PX4 answered denied (arming state 1')
    assert rover.arm_commands >= 5            # sent again every 2 s
    assert rover.goals == []
    assert rover.disarm_commands >= 1         # the end disarms after any arm command


def test_missing_parts_after_connect_wait(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    rover.missing_list = ['the Nav2 action server navigate_to_pose']
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert r['reason'] == 'missing after 20 s: the Nav2 action server navigate_to_pose'
    assert rover.arm_commands == 0 and rover.disarm_commands == 0


def test_no_pose_feed_at_all(tmp_path):
    sc = scenario(tmp_path)
    sim = FakeSim()
    sim.feed_stopped_at = sim.wall
    runner, sim, rover, world, lines = make_runner(sc, sim=sim)
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert "Gazebo's pose feed of the rover" in r['reason']
    assert 'the runner works in the simulator only' in r['reason']
    assert rover.arm_commands == 0


def test_not_upright_before(tmp_path):
    sc = scenario(tmp_path)
    sim = FakeSim()
    sim.pitch = math.radians(8.0)
    runner, sim, rover, world, lines = make_runner(sc, sim=sim)
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert r['reason'].startswith('not upright: roll 0.0 deg, pitch 8.0 deg')
    assert rover.arm_commands == 0


def test_foreign_goal(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    rover.foreign_goal = True
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert 'goal of someone else is running' in r['reason']
    assert rover.arm_commands == 0


def test_session_misfit(tmp_path):
    sc = scenario(tmp_path)
    session = dict(SESSION, LANE_CONTROLLER='mppi')
    environ = dict(ENVIRON, ROS_DOMAIN_ID='72')
    runner, sim, rover, world, lines = make_runner(sc, session=session, environ=environ)
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert 'lane controller: the scenario needs frenet, the session runs mppi' in r['reason']
    assert 'ROS domain: the runner has 72, the session 71' in r['reason']
    assert rover.arm_commands == 0


def test_session_misfits_pure(tmp_path):
    sc = scenario(tmp_path, session={'lane_controller': 'any', 'course_markers': 'off'})
    assert session_misfits(sc, SESSION, ENVIRON) == []
    out = session_misfits(sc, dict(SESSION, COURSE_NAME='', COURSE_MARKERS='on', LANE_CONTROLLER='mppi'),
                          dict(ENVIRON, GZ_PARTITION='other'))
    assert out == ['course: the scenario needs hall, the session runs none',
                   'course markers: the scenario needs off, the session has on',
                   'Gazebo partition: the runner has other, the session sim_session_71']


@pytest.mark.parametrize('needs, runs, fits', [
    ('sim', 'sim', True),
    ('sim', 'rover', False),
    ('rover', 'rover', True),
    ('rover', 'sim', False),
    ('any', 'sim', True),
    ('any', 'rover', True),
    ('any', None, True),      # a session file without the key fits a scenario that needs none
    ('sim', None, False),
])
def test_speed_profiles_sim_rover_any(tmp_path, needs, runs, fits):
    # start_sim_session.sh records the profile it started (SPEED_PROFILE=sim by default, rover
    # with --rover-speed); a scenario names the profile its limits are for, or any.
    sc = scenario(tmp_path, session={'lane_controller': 'frenet', 'speed_profile': needs})
    session = {k: v for k, v in SESSION.items() if k != 'SPEED_PROFILE'}
    if runs is not None:
        session['SPEED_PROFILE'] = runs
    out = session_misfits(sc, session, ENVIRON)
    if fits:
        assert out == []
    else:
        assert out == [f'speed profile: the scenario needs {needs}, the session runs {runs or "?"}']


def test_speed_profile_misfit(tmp_path):
    sc = scenario(tmp_path, session={'lane_controller': 'frenet', 'speed_profile': 'rover'})
    assert session_misfits(sc, SESSION, ENVIRON) == []
    assert session_misfits(sc, dict(SESSION, SPEED_PROFILE='sim'), ENVIRON) == [
        'speed profile: the scenario needs rover, the session runs sim']
    # A session file without the key (written before it existed) does not fit a profile.
    no_key = {k: v for k, v in SESSION.items() if k != 'SPEED_PROFILE'}
    assert session_misfits(sc, no_key, ENVIRON) == ['speed profile: the scenario needs rover, the session runs ?']
    anyp = scenario(tmp_path, session={'lane_controller': 'frenet', 'speed_profile': 'any'})
    assert session_misfits(anyp, dict(SESSION, SPEED_PROFILE='sim'), ENVIRON) == []
    runner, sim, rover, world, lines = make_runner(sc, session=dict(SESSION, SPEED_PROFILE='sim'))
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert 'speed profile: the scenario needs rover, the session runs sim' in r['reason']
    assert rover.arm_commands == 0


# -- the PX4 watches: health while armed, a drive that does not respond -----------------------

def evidence_recorder():
    calls = []

    def collect(kind):
        calls.append(kind)
        return {'work_queue': {'file': 'px4_work_queue.txt'}, 'perf': {'file': 'px4_perf.txt'},
                'backtrace': {'file': 'px4_threads_bt.txt', 'error': 'ptrace not permitted as the container user'}}
    return collect, calls


def test_px4_health_failure_while_armed(tmp_path):
    sc = scenario(tmp_path)
    collect, calls = evidence_recorder()
    runner, sim, rover, world, lines = make_runner(sc, evidence=collect)
    sim.at(101.0, lambda: rover.flags.update(battery_unhealthy=True))
    r = runner.run()
    assert r['verdict'] == 'ABORTED' and r['exit_code'] == 2
    assert r['reason'] == 'PX4 health failure while armed: battery_unhealthy'
    assert r['px4_failure']['kind'] == 'health' and r['px4_failure']['flags'] == ['battery_unhealthy']
    assert r['px4_failure']['t'] == pytest.approx(101.0, abs=0.05)
    assert rover.cancels == 1
    stopped_and_disarmed(rover, r)
    # Evidence after the rover is stopped and disarmed, named in the result.
    assert calls == ['health']
    assert r['px4_evidence']['backtrace']['file'] == 'px4_threads_bt.txt'


def test_px4_failsafe_or_own_disarm_while_armed(tmp_path):
    for change, reason in ((lambda rv: setattr(rv, 'failsafe', True), 'vehicle_status.failsafe'),
                           (lambda rv: setattr(rv, 'armed', False), 'disarmed by PX4'),
                           (lambda rv: rv.flags.update(fd_motor_failure=True), 'fd_motor_failure')):
        sc = scenario(tmp_path)
        runner, sim, rover, world, lines = make_runner(sc)
        sim.at(101.0, lambda rv=rover, c=change: c(rv))
        r = runner.run()
        assert r['verdict'] == 'ABORTED'
        assert r['reason'] == f'PX4 health failure while armed: {reason}'
        assert r['end']['disarm']['arming_state'] == 1 and rover.cancels == 1


def test_simulator_flags_and_estimator_flags_do_not_stop_a_run(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    rover.flags.update(global_position_invalid=True)     # no GPS in the hall
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert 'px4_failure' not in r


def test_refused_arm_names_the_failing_flags(tmp_path):
    sc = scenario(tmp_path)
    collect, calls = evidence_recorder()
    runner, sim, rover, world, lines = make_runner(sc, evidence=collect)
    rover.arm_refused = True
    rover.flags['battery_unhealthy'] = True
    r = runner.run()
    assert r['verdict'] == 'NOT RUN' and r['exit_code'] == 3
    assert r['reason'].endswith('pre-flight checks fail; failsafe flags set: battery_unhealthy)')
    assert r['px4_failure']['kind'] == 'arming' and r['px4_failure']['flags'] == ['battery_unhealthy']
    assert r['arm']['flags_always_set_in_sim'] == ['auto_mission_missing', 'offboard_control_signal_lost',
                                                   'manual_control_signal_lost', 'gcs_connection_lost']
    assert calls == []          # no evidence for a refused arm: PX4 never drove
    assert rover.goals == []


def test_refused_arm_without_a_flag_says_where_the_reason_is(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    rover.arm_refused = True
    r = runner.run()
    assert 'no failsafe flag set beyond those always set in the simulator' in r['reason']
    assert r['px4_failure'] == {'kind': 'arming', 'flags': [], 'act': 'init'}


def test_drive_that_does_not_respond(tmp_path):
    sc = scenario(tmp_path)
    collect, calls = evidence_recorder()
    runner, sim, rover, world, lines = make_runner(sc, evidence=collect)
    rover.stuck = True          # PX4 gets the command, the wheels do not turn
    r = runner.run()
    assert r['verdict'] == 'ABORTED' and r['exit_code'] == 2
    assert r['reason'] == 'the drive does not respond: commanded 0.50 m/s for 2 s, rover still'
    assert r['px4_failure']['kind'] == 'drive' and r['px4_failure']['commanded_mps'] == 0.5
    # 2 s (sim) after the goal, not at the act's 60 s timeout.
    assert r['acts'][0]['duration_s'] == pytest.approx(2.0, abs=0.1)
    stopped_and_disarmed(rover, r)
    assert calls == ['drive']


def test_a_slow_start_is_not_a_drive_failure(tmp_path):
    sc = scenario(tmp_path)
    runner, sim, rover, world, lines = make_runner(sc)
    rover.start_delay_s = 0.4   # the simulator's drive answers in about 0.25 s
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']


def test_standing_with_a_zero_command_never_trips_the_drive_watch(tmp_path):
    # A goal reached, then 30 s standing armed (stand_still trigger, planned stop, a recovery's
    # Wait or the controller's stop before a box all command zero).
    sc = scenario(tmp_path, story=[drive_act('first'),
                                   {'act': 'stand', 'action': {'wait': 30.0}, 'expect': {'moved_m': 0.01}},
                                   drive_act('second', x=3.0)])
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert 'px4_failure' not in r


def test_a_stale_command_does_not_trip_the_drive_watch(tmp_path):
    # The command stops coming while the rover stands (the controller ended its goal without a
    # zero): the last value ages and no longer counts.
    sc = scenario(tmp_path, story=[drive_act('first'),
                                   {'act': 'stand', 'action': {'wait': 10.0}, 'expect': {'moved_m': 0.01}}])
    runner, sim, rover, world, lines = make_runner(sc)

    def stop_publishing_with_a_drive_command():
        rover.cmd, rover.publishing = 0.5, False
    sim.at(106.0, stop_publishing_with_a_drive_command)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']


def test_drive_watch_minimum_follows_a_larger_dead_band(tmp_path):
    sc = scenario(tmp_path, story=[drive_act(timeout_s=8.0)])
    runner, sim, rover, world, lines = make_runner(sc, sim=FakeSim(speed=0.15))
    rover.params.update({'rover_manual_mode/bidirectional_esc': True,
                         'rover_manual_mode/reversible_esc.speed_deadband': 0.2})
    rover.stuck = True          # 0.15 m/s is inside that dead band: standing is what the drive does
    r = runner.run()
    assert r['drive_watch']['min_cmd_mps'] == 0.2
    assert r['verdict'] == 'ABORTED' and r['reason'].startswith('act drive: timeout_s 8 ran out')
    assert 'px4_failure' not in r
