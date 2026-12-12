"""What the lane-borrow scenarios need from the runner: the session key lane_borrow (scenario,
session.env, the runner's checks, --describe, the two scripts) and the corner_offset verdict
(the rover's outline corners against a named lane)."""

import math
import os
import subprocess

import pytest
import yaml

from conftest import COURSE_DIR, REPO
from driving_scenarios import cli, report
from driving_scenarios.judges import JudgeInput, Sample, corner_offsets, judge, rover_outline
from driving_scenarios.runner import lane_borrow_misfit, session_misfits
from driving_scenarios.scenario import ScenarioError, course_layout, load_scenario
from fakes import ENVIRON, SESSION, FakeSim, make_runner

from course_map.geometry import ROVER_FRONT_M, ROVER_HALF_WIDTH_M, ROVER_REAR_M

HALL = os.path.join(COURSE_DIR, 'hall.yaml')

BASE = """\
format: 1
name: test_scenario
description: a test
course: hall
init:
  position: {place: start}
story:
  - act: drive
    action: {acquire_position: {place: goal_bays}}
    timeout_s: 100
"""


def load(write_scenario, text, name='test_scenario'):
    return load_scenario(write_scenario(text, name), course_dir=COURSE_DIR)


def refused(write_scenario, text, *needles):
    with pytest.raises(ScenarioError) as e:
        load(write_scenario, text)
    for n in needles:
        assert n in str(e.value), str(e.value)


def with_expect(expect_yaml):
    return BASE + '    expect:\n' + ''.join(f'      {line}\n' for line in expect_yaml.splitlines())


# -- the session key ------------------------------------------------------------------------

def test_lane_borrow_key(write_scenario):
    assert load(write_scenario, BASE).session.lane_borrow == 'any'
    for written, read in (('true', 'true'), ('false', 'false'), ('any', 'any'), ("'true'", 'true')):
        sc = load(write_scenario, BASE + f'session: {{lane_borrow: {written}}}\n')
        assert sc.session.lane_borrow == read
    refused(write_scenario, BASE + 'session: {lane_borrow: maybe}\n', 'session.lane_borrow')
    # Lane borrowing is a mode of the frenet controller.
    refused(write_scenario, BASE + 'session: {lane_controller: mppi, lane_borrow: true}\n',
            'session.lane_borrow', 'frenet')
    assert load(write_scenario, BASE + 'session: {lane_controller: mppi, lane_borrow: false}\n') \
        .session.lane_borrow == 'false'


def scenario(tmp_path, lane_borrow='any', story=None, init=None):
    d = {'format': 1, 'name': 'test_scenario', 'description': 'a test', 'course': 'hall',
         'session': {'lane_controller': 'frenet', 'lane_borrow': lane_borrow},
         'init': {'position': init or {'course': {'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0}}},
         'story': story or [{'act': 'pause', 'action': {'wait': 1.0}}]}
    p = tmp_path / 'test_scenario.yaml'
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return load_scenario(str(p), course_dir=COURSE_DIR)


@pytest.mark.parametrize('needs, runs, fits', [
    ('true', 'true', True),
    ('true', 'false', False),
    ('false', 'false', True),
    ('false', 'true', False),
    ('any', 'true', True),
    ('any', 'false', True),
    ('any', None, True),      # a session.env written before the key existed fits a scenario that needs none
    ('true', None, False),
    ('false', None, False),
])
def test_session_misfits_lane_borrow(tmp_path, needs, runs, fits):
    sc = scenario(tmp_path, needs)
    session = {k: v for k, v in SESSION.items() if k != 'LANE_BORROW'}
    if runs is not None:
        session['LANE_BORROW'] = runs
    out = session_misfits(sc, session, ENVIRON)
    assert out == ([] if fits else [f'lane borrow: the scenario needs {needs}, the session runs {runs or "?"}'])


@pytest.mark.parametrize('needs, param, fits', [
    ('true', True, True),
    ('true', False, False),
    ('true', None, False),    # not read: a stack built before lane borrowing, or no lane controller
    ('false', False, True),
    ('false', None, True),    # a stack without the parameter keeps to its lane
    ('false', True, False),
    ('any', True, True),
    ('any', None, True),
])
def test_stack_lane_borrow_parameter(tmp_path, needs, param, fits):
    sc = scenario(tmp_path, needs)
    out = lane_borrow_misfit(sc, {'controller_server/FollowLane.lane_borrow': param})
    if fits:
        assert out is None
    else:
        assert 'controller_server/FollowLane.lane_borrow is' in out
        assert f'needs lane_borrow {needs}' in out


def test_runner_refuses_a_stack_that_does_not_borrow(tmp_path):
    # session.env says lane borrowing, the running controller does not: NOT RUN, nothing armed.
    sc = scenario(tmp_path, 'true')
    runner, sim, rover, world, lines = make_runner(sc, session=dict(SESSION, LANE_BORROW='true'))
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert 'FollowLane.lane_borrow is not read' in r['reason']
    assert rover.arm_commands == 0
    # With the parameter on, the same run goes ahead and records it with the stack's parameters.
    rover.params['controller_server/FollowLane.lane_borrow'] = True
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert r['stack_parameters']['controller_server']['FollowLane.lane_borrow'] is True
    # A session started without it does not fit.
    runner, sim, rover, world, lines = make_runner(sc, session=dict(SESSION, LANE_BORROW='false'))
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert 'lane borrow: the scenario needs true, the session runs false' in r['reason']


def test_describe_gives_lane_borrow(write_scenario):
    for v in ('true', 'false', 'any'):
        sc = load(write_scenario, BASE + f'session: {{lane_borrow: {v}}}\n')
        assert f'SCENARIO_LANE_BORROW={v}' in cli.describe(sc)


def test_session_env_lane_borrow_reads_back(tmp_path):
    for v in ('true', 'false'):
        out = subprocess.run(['bash', '-c', f'printf "%s=%q\\n" LANE_BORROW {v}'],
                             capture_output=True, text=True, check=True).stdout
        p = tmp_path / f'session_{v}.env'
        p.write_text(out)
        assert cli.read_session_env(str(p)) == {'LANE_BORROW': v}


# -- start_sim_session.sh ---------------------------------------------------------------------

START = os.path.join(REPO, 'scripts', 'start_sim_session.sh')


def start_text():
    return open(START, encoding='utf-8').read()


def between(text, first, last, include_last=True):
    a = text.index(first)
    b = text.index(last, a)
    return text[a:b + (len(last) if include_last else 0)]


def run_options(*args):
    """The option defaults, parsing and checks of start_sim_session.sh with these arguments."""
    block = between(start_text(), 'COURSE="hall"\n', 'NAME="sim_session_${DOMAIN}"', include_last=False)
    script = ('set -euo pipefail\nset -- ' + ' '.join(args) + '\n' + block +
              'echo "LANE_BORROW=${LANE_BORROW} LANE_CONTROLLER=${LANE_CONTROLLER} COURSE=${COURSE}"\n')
    return subprocess.run(['bash', '-c', script], capture_output=True, text=True)


def test_start_option_lane_borrow():
    r = run_options()
    assert r.returncode == 0, r.stderr
    assert 'LANE_BORROW=false' in r.stdout            # off unless asked for
    r = run_options('--lane-borrow')
    assert r.returncode == 0, r.stderr
    assert 'LANE_BORROW=true LANE_CONTROLLER=frenet COURSE=hall' in r.stdout
    r = run_options('--lane-borrow', '--course', 'none')
    assert r.returncode == 2 and '--lane-borrow needs a course with lanes' in r.stderr
    r = run_options('--lane-borrow', '--lane-controller', 'mppi')
    assert r.returncode == 2 and 'frenet lane controller' in r.stderr


def test_start_launch_line_and_summary():
    text = start_text()
    launch = between(text, 'SIM_CMD="ros2 launch robot_bringup', "SIM_CMD+=\" 'gazebo_args:=${GAZEBO_ARGS}'\"")
    summary = between(text, 'if [[ -z "${COURSE_ARGS}" ]]; then\n    echo "  Goals:', '\nfi\n')
    for lb in ('true', 'false'):
        script = (f'LANE_BORROW={lb} LANE_CONTROLLER=frenet SPEED_PROFILE=rover COURSE_ARGS="course:=hall" '
                  'CT_DIR=/tmp/x GAZEBO_ARGS="-s" ODOM_DRIFT= NAV2_SPEED_FILE=f\n'
                  + launch + '\necho "$SIM_CMD"\n' + summary)
        out = subprocess.run(['bash', '-c', script], capture_output=True, text=True, check=True).stdout
        cmd, said = out.splitlines()[0], '\n'.join(out.splitlines()[1:])
        assert (' lane_borrow:=true' in cmd) == (lb == 'true')
        assert 'lane_borrow:=false' not in cmd        # the default launch line stays as it was
        assert ('Lane borrow:   on' in said) == (lb == 'true')
        assert ('Lane borrow:   off' in said) == (lb == 'false')


def test_start_writes_lane_borrow_to_session_env(tmp_path):
    block = between(start_text(), 'SESSION_ENV_TEXT="$(', '\n)"\n')
    for lb in ('true', 'false'):
        script = f'NAME=sim_session_72 T0=$(date +%s) LANE_BORROW={lb}\n' + block + \
            '\nprintf "%s\\n" "${SESSION_ENV_TEXT}"\n'
        out = subprocess.run(['bash', '-c', script], capture_output=True, text=True, check=True).stdout
        p = tmp_path / 'session.env'
        p.write_text(out)
        env = cli.read_session_env(str(p))
        assert env['LANE_BORROW'] == lb
        assert env['SESSION_NAME'] == 'sim_session_72'


# -- run_scenario.sh --------------------------------------------------------------------------

def run_session_block(tmp_path, calls, **env):
    """The session fit and start block of run_scenario.sh, with start_sim_session.sh stubbed by
    a script that prints its arguments."""
    text = open(os.path.join(REPO, 'scripts', 'run_scenario.sh'), encoding='utf-8').read()
    block = between(text, '# ── session fit and start', '# ── end of session fit and start', include_last=False)
    stub = tmp_path / 'start_sim_session.sh'
    stub.write_text('#!/bin/bash\necho "START $*"\n')
    stub.chmod(0o755)
    preset = ''.join(f'{k}={v!s}\n' for k, v in env.items())
    script = (f'SCRIPT_DIR={tmp_path}\nDOMAIN=72\nlog() {{ echo "LOG $*"; }}\n' + preset + block + calls)
    return subprocess.run(['bash', '-c', script], capture_output=True, text=True, check=True).stdout


SCENARIO_ENV = dict(SCENARIO_NAME='pass_box_on_arc', SCENARIO_COURSE='hall', SCENARIO_START_PLACE='start',
                    SCENARIO_LANE_CONTROLLER='frenet', SCENARIO_COURSE_MARKERS='any',
                    SCENARIO_SPEED_PROFILE='rover', SESS_COURSE_NAME='hall', SESS_LANE_CONTROLLER='frenet',
                    SESS_SPEED_PROFILE='rover')


@pytest.mark.parametrize('needs, runs, misfit', [
    ('true', 'true', ''),
    ('true', 'false', 'lane borrow: the scenario needs true, the session runs false'),
    ('true', '', 'lane borrow: the scenario needs true, the session runs ?'),
    ('false', 'true', 'lane borrow: the scenario needs false, the session runs true'),
    ('false', 'false', ''),
    ('any', 'true', ''),
    ('any', '', ''),
])
def test_run_scenario_session_misfits(tmp_path, needs, runs, misfit):
    env = dict(SCENARIO_ENV, SCENARIO_LANE_BORROW=needs)
    if runs:
        env['SESS_LANE_BORROW'] = runs
    out = run_session_block(tmp_path, 'session_misfits\n', **env)
    assert out.strip() == misfit


@pytest.mark.parametrize('needs, flag', [('true', True), ('false', False), ('any', False)])
def test_run_scenario_starts_a_session_with_lane_borrow(tmp_path, needs, flag):
    out = run_session_block(tmp_path, 'start_session\necho "FAILED=${START_FAILED}"\n',
                            **dict(SCENARIO_ENV, SCENARIO_LANE_BORROW=needs))
    start = next(line for line in out.splitlines() if line.startswith('START '))
    assert start.startswith('START --domain 72 --course hall --start start --course-start place:start')
    assert ('--lane-borrow' in start.split()) == flag
    assert '--rover-speed' in start.split()
    assert 'FAILED=false' in out


def test_run_scenario_refuses_an_unknown_lane_borrow(tmp_path):
    out = run_session_block(tmp_path, 'start_session || echo "RC=$?"\necho "FAILED=${START_FAILED}"\n',
                            **dict(SCENARIO_ENV, SCENARIO_LANE_BORROW='maybe'))
    assert 'unknown lane borrow maybe' in out and 'RC=1' in out and 'FAILED=true' in out
    assert 'START ' not in out


# -- corner_offset: parsing -------------------------------------------------------------------

STRETCH = '{lane: {road: loop, lane: forward}, from_s: 0.5, to_s: 4.5, left_max_m: 0.19, right_max_m: 0.19}'


def lane_pose(road, lane, s):
    from course_map import geometry
    from course_map.course import Place
    course, lay = course_layout(HALL)
    p = Place(name='x', kind='lane', road=road, lane=lane, s=s, offset=0.0)
    return geometry._place(p, course, lay.refs, lay.lane_ranges, lay.pieces, lay.bays,
                           course.style.lane_width_m).pose


def test_corner_offset_parses_one_stretch_or_a_list(write_scenario):
    sc = load(write_scenario, with_expect(f'corner_offset: {STRETCH}'))
    (st,) = sc.story[0].expect['corner_offset']
    assert (st.road, st.lane, st.from_s, st.to_s, st.left_max_m, st.right_max_m) == \
        ('loop', 'forward', 0.5, 4.5, 0.19, 0.19)
    assert st.left_line_face_m == pytest.approx(0.19)          # 0.40 / 2 - 0.02 / 2 (hall style)
    # The polyline is the lane centre as lane positions resolve, in the lane's direction.
    assert st.points[0][:2] == pytest.approx(lane_pose('loop', 'forward', 0.5)[:2], abs=1e-9)
    assert st.points[-1][:2] == pytest.approx(lane_pose('loop', 'forward', 4.5)[:2], abs=1e-9)
    assert len(st.points) == 81                                # 4.0 m every 0.05 m
    back = load(write_scenario, with_expect(
        'corner_offset: [{lane: {road: loop, lane: backward}, from_s: 6.0, to_s: 10.0, left_max_m: 0.19}, '
        '{lane: {road: loop, lane: forward}, from_s: 6.0, to_s: 10.0, right_max_m: 0.10}]'))
    b, f = back.story[0].expect['corner_offset']
    assert b.points[0][2] == 10.0 and b.points[-1][2] == 6.0  # the backward lane runs against s
    assert b.right_max_m is None and f.left_max_m is None
    # Allowed in the story's expect too.
    story = load(write_scenario, BASE + f'expect:\n  corner_offset: {STRETCH}\n')
    assert len(story.expect['corner_offset']) == 1


@pytest.mark.parametrize('stretch, needle', [
    ('{lane: {road: loop, lane: forward}, from_s: 0.5, to_s: 4.5}', 'give left_max_m, right_max_m or both'),
    ('{lane: {road: loop, lane: forward}, from_s: 4.5, to_s: 0.5, left_max_m: 0.19}', 'from_s before to_s'),
    ('{lane: {road: loop, lane: forward}, from_s: 0.5, to_s: 30.0, left_max_m: 0.19}', 'must lie on the lanes'),
    ('{lane: {road: ring, lane: forward}, from_s: 0.5, to_s: 4.5, left_max_m: 0.19}', 'unknown road'),
    ('{lane: {road: loop, lane: left}, from_s: 0.5, to_s: 4.5, left_max_m: 0.19}', 'lane.lane'),
    ('{lane: {road: loop}, from_s: 0.5, to_s: 4.5, left_max_m: 0.19}', 'lane.lane: missing'),
    ('{lane: {road: loop, lane: forward}, to_s: 4.5, left_max_m: 0.19}', 'from_s: missing'),
    ('{lane: {road: loop, lane: forward}, from_s: 0.5, to_s: 4.5, left_max_m: -0.1}', 'at least 0'),
    ('{lane: {road: loop, lane: forward}, from_s: 0.5, to_s: 4.5, up_m: 0.1}', 'unknown key'),
    ('[]', 'a list of stretches'),
])
def test_corner_offset_errors(write_scenario, stretch, needle):
    refused(write_scenario, with_expect(f'corner_offset: {stretch}'), 'corner_offset', needle)


# -- corner_offset: measured ------------------------------------------------------------------

def stretch_of(write_scenario, text=STRETCH):
    return load(write_scenario, with_expect(f'corner_offset: {text}')).story[0].expect['corner_offset'][0]


def samples_along(points, t0=0.0, dt=0.05):
    """Samples at the given (x, y, yaw) poses, one every dt, with the path between them."""
    out = []
    for i, (x, y, yaw) in enumerate(points):
        step = 0.0 if not out else math.hypot(x - out[-1].x, y - out[-1].y)
        out.append(Sample(t=t0 + i * dt, x=x, y=y, yaw=yaw, roll=0.0, pitch=0.0, speed=step / dt, step=step,
                          forward=step))
    return out


def test_corner_offsets_on_the_straight(write_scenario):
    st = stretch_of(write_scenario)
    # The loop's south straight: forward lane centre y = -2.2, heading +x, road s = x + 2.5.
    centred = samples_along([(-2.5 + s, -2.2, 0.0) for s in (1.0, 2.0, 3.0)])
    c = corner_offsets(centred, st)
    assert c['n'] == 3
    assert c['left_m'] == pytest.approx(ROVER_HALF_WIDTH_M, abs=1e-9)
    assert c['right_m'] == pytest.approx(ROVER_HALF_WIDTH_M, abs=1e-9)
    assert c['beyond_left_line_m'] == 0.0 and c['beyond_left_line_from_s'] is None
    # A pass: base_link 0.35 m left of the lane centre from s 2.0 to 2.5 (its corners 0.437 m
    # left, beyond the centre line's face at 0.19 m).
    path = [(-2.5 + s, -2.2 + (0.35 if 2.0 <= s <= 2.5 else 0.0), 0.0)
            for s in [1.0 + 0.1 * i for i in range(26)]]
    c = corner_offsets(samples_along(path), st)
    assert c['left_m'] == pytest.approx(0.35 + ROVER_HALF_WIDTH_M, abs=1e-9)
    assert c['left_s'] == pytest.approx(2.0, abs=1e-9)
    assert c['beyond_left_line_from_s'] == pytest.approx(2.0, abs=1e-9)
    assert c['beyond_left_line_to_s'] == pytest.approx(2.5, abs=1e-9)
    # Path counted while beyond: the step into the first such sample (the move out, 0.364 m)
    # and the five 0.1 m steps beside the box.
    assert c['beyond_left_line_m'] == pytest.approx(math.hypot(0.1, 0.35) + 0.5, abs=1e-9)


def test_corner_offsets_count_only_the_stretch(write_scenario):
    st = stretch_of(write_scenario)
    # Before from_s (s 0.2), after to_s (s 4.8) and on the cross road (1.2 m from the lane): not counted.
    c = corner_offsets(samples_along([(-2.3, -2.2, 0.0), (2.3, -2.2, 0.0), (1.0, -1.0, math.pi / 2)]), st)
    assert c['n'] == 0 and c['far'] == 1
    v = judge({'corner_offset': [st]}, JudgeInput(samples=samples_along([(-2.3, -2.2, 0.0)]), t0=0.0, t1=1.0))
    assert [x.passed for x in v] == [False, False]
    assert v[0].note == 'no sample on the stretch'


def test_corner_offsets_on_the_half_circle(write_scenario):
    # East half circle: centre (2.5, 0), forward lane radius 2.2, counter-clockwise; road s 5 to
    # 11.283 (6.283 m on the 2.0 m centre line).
    st = stretch_of(write_scenario, '{lane: {road: loop, lane: forward}, from_s: 6.0, to_s: 10.0, left_max_m: 0.19}')
    poses = []
    for s in (7.0, 8.1416, 9.0):
        a = -math.pi / 2 + (s - 5.0) / 2.0
        poses.append((2.5 + 2.2 * math.cos(a), 2.2 * math.sin(a), a + math.pi / 2))
    c = corner_offsets(samples_along(poses), st)
    # Tangent to the lane centre (a left turn): on the inside the rear corner, on the shorter
    # lever, is the one furthest left, 2.2 - hypot(2.2 - 0.087, 0.066); on the outside the front
    # corner swings out furthest, hypot(2.2 + 0.087, 0.237) - 2.2.
    assert c['left_m'] == pytest.approx(2.2 - math.hypot(2.2 - ROVER_HALF_WIDTH_M, ROVER_REAR_M), abs=2e-4)
    assert c['right_m'] == pytest.approx(math.hypot(2.2 + ROVER_HALF_WIDTH_M, ROVER_FRONT_M) - 2.2, abs=2e-4)
    assert c['n'] == 3


def test_corner_offset_verdicts(write_scenario):
    st = stretch_of(write_scenario)
    path = [(-2.5 + s, -2.2 + (0.35 if 2.0 <= s <= 2.5 else 0.0), 0.0) for s in [1.0 + 0.1 * i for i in range(26)]]
    inp = JudgeInput(samples=samples_along(path), t0=0.0, t1=2.0)
    v = judge({'corner_offset': [st]}, inp)
    assert [x.key for x in v] == ['corner_offset loop/forward s 0.5..4.5 left',
                                  'corner_offset loop/forward s 0.5..4.5 right']
    assert [x.passed for x in v] == [False, True]
    assert v[0].measured == pytest.approx(0.437, abs=1e-9)
    assert 'beyond the left line' in v[0].note
    d = v[0].as_dict()
    assert d['beyond_left_line_from_s'] == pytest.approx(2.0) and d['left_line_face_m'] == pytest.approx(0.19)
    # The same drive against the pass's limits (the oncoming lane's edge line) passes.
    wide = stretch_of(write_scenario, '{lane: {road: loop, lane: forward}, from_s: 0.5, to_s: 4.5, left_max_m: 0.57}')
    assert all(x.passed for x in judge({'corner_offset': [wide]}, inp))


def test_corner_offset_in_a_run(tmp_path):
    # The runner judges corner_offset on the true pose: a drive along the loop's south straight
    # on the forward lane centre (the fake rover drives straight to its goal).
    story = [{'act': 'drive', 'action': {'acquire_position': {'course': {'x': -0.5, 'y': -2.2, 'yaw_deg': 0.0}}},
              'timeout_s': 60.0,
              'expect': {'goal': 'succeeded',
                         'corner_offset': {'lane': {'road': 'loop', 'lane': 'forward'}, 'from_s': 0.2, 'to_s': 2.5,
                                           'left_max_m': 0.19, 'right_max_m': 0.19}}}]
    sc = scenario(tmp_path, 'any', story=story, init={'course': {'x': -2.0, 'y': -2.2, 'yaw_deg': 0.0}})
    sim = FakeSim(x=-2.0, y=-2.2)
    runner, sim, rover, world, lines = make_runner(sc, sim=sim)

    class SouthLane:
        def locate(self, x, y, yaw=None):
            return {'piece': 'loop_f', 'section': 'straight', 'offset': y + 2.2, 'distance': abs(y + 2.2)}

    runner.lanes = SouthLane()
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    v = {x['key']: x for x in r['acts'][0]['verdicts']}
    left = v['corner_offset loop/forward s 0.2..2.5 left']
    assert left['measured'] == pytest.approx(ROVER_HALF_WIDTH_M, abs=1e-3)
    assert left['n'] > 10 and left['beyond_left_line_m'] == 0.0
    # The result with the new verdict writes and prints as every result does.
    report.write_json(r, str(tmp_path / 'result.json'))
    assert 'corner_offset loop/forward s 0.2..2.5 left' in report.table(r)

