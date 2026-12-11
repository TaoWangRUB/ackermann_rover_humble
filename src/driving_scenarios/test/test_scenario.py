"""Scenario files: the package's files load; every kind of format error is refused with the
file and the key named; positions resolve to the poses course_map.geometry gives."""

import glob
import math
import os

import pytest

from conftest import COURSE_DIR, SCENARIO_DIR
from driving_scenarios.scenario import (AT_ONCE, Condition, ParamRef, ScenarioError, course_layout, load_scenario,
                                        resolve_scenario, scenario_names)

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


def refused(write_scenario, text, *needles, name='test_scenario'):
    with pytest.raises(ScenarioError) as e:
        load(write_scenario, text, name)
    msg = str(e.value)
    assert f'{name}.yaml' in msg, msg
    for n in needles:
        assert n in msg, msg
    return msg


def place_pose(name):
    _, lay = course_layout(HALL)
    return next(p.pose for p in lay.places if p.name == name)


# -- the package's scenarios ---------------------------------------------------

PACKAGE_FILES = sorted(glob.glob(os.path.join(SCENARIO_DIR, '*.yaml')))


LANE_BORROW_SCENARIOS = ('both_lanes_blocked', 'both_lanes_blocked_then_clear', 'no_pass_in_junction', 'no_pass_near_goal', 'oncoming_box_during_pass',
                         'pass_box_at_lane_edge', 'pass_box_on_arc', 'pass_box_on_right_curve', 'pass_box_on_straight')
# The rover must not pass: following, braking ahead, crossing walkers.
NO_BORROW_SCENARIOS = ('box_ahead_brakes', 'crossing_box_behind_parked', 'crossing_box_nearside', 'follow_slow_box')
ON_THE_HALF_CIRCLE = ('box_ahead_brakes', 'box_appears_after_curve', 'crossing_box_behind_parked',
                      'crossing_box_nearside', 'follow_slow_box')
# The regression set at the real rover's 0.30 m/s; every other scenario drives at the simulator's speed.
ROVER_SPEED_SCENARIOS = ('drive_and_stop', 'goal_refused_unconfirmed', 'lane_keep_lap', 'stop_for_box',
                         'stop_for_box_abort', 'stop_on_cancel')


def test_the_scenarios_are_there():
    assert [os.path.basename(f)[:-5] for f in PACKAGE_FILES] == [
        'both_lanes_blocked', 'both_lanes_blocked_then_clear', 'box_ahead_brakes', 'box_appears_after_curve',
        'crossing_box_behind_parked',
        'crossing_box_nearside', 'drive_and_stop', 'follow_slow_box', 'goal_refused_unconfirmed', 'lane_keep_lap',
        'low_object_in_lane', 'no_pass_in_junction', 'no_pass_near_goal', 'oncoming_box_during_pass', 'park_nose_in',
        'park_parallel', 'pass_box_at_lane_edge', 'pass_box_on_arc', 'pass_box_on_right_curve', 'pass_box_on_straight',
        'stop_for_box', 'stop_for_box_abort', 'stop_on_cancel']
    assert scenario_names(SCENARIO_DIR) == [os.path.basename(f)[:-5] for f in PACKAGE_FILES]


@pytest.mark.parametrize('path', PACKAGE_FILES, ids=os.path.basename)
def test_package_scenario_loads(path):
    sc = load_scenario(path, course_dir=COURSE_DIR)
    assert sc.name == os.path.basename(path)[:-5]
    assert sc.course == 'hall'
    assert sc.session.lane_controller == 'frenet'
    # The six older ones are the regression set at the rover's 0.30 m/s, where their limits are
    # set; the lane-borrow scenarios and every new one drive at the simulator's speed (2.0 m/s,
    # the general case).
    assert sc.session.speed_profile == ('rover' if sc.name in ROVER_SPEED_SCENARIOS else 'sim')
    # These need the rover to come round the east half circle at speed: they start on it, where
    # the outer lane is the only route to their goals (test_routes.py).
    assert sc.init.position.place == ('check_one_b' if sc.name in ON_THE_HALF_CIRCLE else 'start')
    # The lane-borrow scenarios need a session with lane borrowing, the following and crossing
    # ones a session without; the others any.
    assert sc.session.lane_borrow == ('true' if sc.name in LANE_BORROW_SCENARIOS else
                                      'false' if sc.name in NO_BORROW_SCENARIOS else 'any')
    if sc.name in LANE_BORROW_SCENARIOS:
        assert sc.entities and all(a.expect.get('corner_offset') for a in sc.story)
    for act in sc.story:
        if act.action.kind == 'acquire_position':
            assert act.timeout_s is not None


@pytest.mark.parametrize('path', PACKAGE_FILES, ids=os.path.basename)
def test_every_limit_says_where_it_comes_from(path):
    """Each line that sets a limit carries a comment, or the comment block just above it does."""
    limit_keys = ('along_m:', 'across_m:', 'yaw_deg:', 'max_m:', 'p95_m:', 'backward_m:', 'moved_m:',
                  'tilt_deg:', 'min_clearance_m:', 'error_code:', 'reason_contains:', 'duration_s:',
                  'decel_mps2:', 'latency_s:', 'stop:', 'left_max_m:', 'right_max_m:', 'from_s:', 'to_s:')
    lines = open(path).read().splitlines()
    for i, line in enumerate(lines):
        s = line.strip()
        if not s.startswith(limit_keys) or s.startswith(('yaw_deg: 0.0', 'error: ')):
            continue
        if 'expect' not in ''.join(lines[max(0, i - 30):i]):
            continue   # not a verdict (e.g. a set_position error)
        above = lines[i - 1].strip() if i else ''
        assert '#' in line or above.startswith('#'), f'{os.path.basename(path)}:{i + 1}: {s} has no origin'


def test_scenario_names_resolve(tmp_path):
    assert resolve_scenario('lane_keep_lap', SCENARIO_DIR).endswith('lane_keep_lap.yaml')
    with pytest.raises(ScenarioError, match='no scenario of that name'):
        resolve_scenario('no_such', SCENARIO_DIR)


# -- positions -----------------------------------------------------------------

def test_place_resolves_to_the_geometry_pose(write_scenario):
    sc = load(write_scenario, BASE)
    assert (sc.init.position.pose.x, sc.init.position.pose.y, sc.init.position.pose.yaw) == place_pose('start')
    target = sc.story[0].action.position.pose
    assert (target.x, target.y, target.yaw) == place_pose('goal_bays')


@pytest.mark.parametrize('lane,place', [
    ('{road: loop, lane: forward, s: 0.2}', 'start'),
    ('{road: loop, lane: forward, s: 15.0, offset: 0.0}', 'goal_bays'),
    ('{road: loop, lane: backward, s: 8.1416}', 'goal_east'),
    ('{road: cross, lane: forward, s: 2.5}', 'stop_J2'),
])
def test_lane_position_equals_the_place_at_the_same_lane_position(write_scenario, lane, place):
    sc = load(write_scenario, BASE.replace('{place: goal_bays}', f'{{lane: {lane}}}'))
    p = sc.story[0].action.position.pose
    assert (p.x, p.y, p.yaw) == pytest.approx(place_pose(place), abs=1e-9)


def test_lane_offset_is_left_of_the_lane_direction(write_scenario):
    sc = load(write_scenario, BASE.replace('{place: goal_bays}',
                                           '{lane: {road: loop, lane: forward, s: 1.0, offset: 0.05}}'))
    p = sc.story[0].action.position.pose
    # The bottom straight runs in +x at y = -2.0; the forward lane centre is at y = -2.2.
    assert (p.x, p.y, p.yaw) == pytest.approx((-1.5, -2.15, 0.0), abs=1e-9)


def test_course_position(write_scenario):
    sc = load(write_scenario, BASE.replace('{place: goal_bays}', '{course: {x: 1.0, y: -2.0, yaw_deg: 90}}'))
    p = sc.story[0].action.position.pose
    assert (p.x, p.y, p.yaw) == pytest.approx((1.0, -2.0, math.pi / 2))


# -- format errors (file and key named) ---------------------------------------

def test_unknown_top_key(write_scenario):
    refused(write_scenario, BASE + 'speed: 3\n', 'speed', 'unknown key')


def test_unknown_act_key(write_scenario):
    refused(write_scenario, BASE + '    speed: 3\n', 'story[0] (act drive).speed', 'unknown key')


def test_unknown_expect_key(write_scenario):
    refused(write_scenario, BASE + '    expect: {smoothness: 1}\n', 'story[0] (act drive).expect.smoothness')


def test_unknown_place(write_scenario):
    refused(write_scenario, BASE.replace('goal_bays', 'goal_moon'), 'story[0] (act drive).action.acquire_position'
            '.place', "unknown place 'goal_moon'", 'goal_bays')


def test_unknown_place_in_init(write_scenario):
    refused(write_scenario, BASE.replace('{place: start}', '{place: nowhere}'), 'init.position.place')


def test_missing_timeout(write_scenario):
    refused(write_scenario, BASE.replace('    timeout_s: 100\n', ''), 'story[0] (act drive).timeout_s',
            'needs timeout_s')


def test_missing_timeout_with_own_stop_trigger(write_scenario):
    text = BASE + '  - act: hold\n    action: {wait: 2}\n    stop_trigger: [[{elapsed: 1}]]\n'
    refused(write_scenario, text, 'story[1] (act hold).timeout_s')


@pytest.mark.parametrize('trigger,key', [
    ('{goal: done}', 'stop_trigger'),                     # not a list of groups
    ('[{goal: done}]', 'stop_trigger[0]'),                # a group that is not a list
    ('[[]]', 'stop_trigger[0]'),                          # an empty group
    ('[]', 'stop_trigger'),                               # no group
    ('[[{goal: done, stand_still: 1}]]', 'stop_trigger[0][0]'),   # two conditions in one mapping
    ('[[{speed: 1}]]', 'stop_trigger[0][0].speed'),       # unknown condition
    ('[[{goal: finished}]]', 'stop_trigger[0][0].goal'),  # unknown goal result
    ('[[{stand_still: -1}]]', 'stop_trigger[0][0].stand_still'),
    ('[[{position_state: lost}]]', 'stop_trigger[0][0].position_state'),
])
def test_bad_trigger_shape(write_scenario, trigger, key):
    refused(write_scenario, BASE + f'    stop_trigger: {trigger}\n', f'story[0] (act drive).{key}')


def test_goal_condition_needs_a_goal(write_scenario):
    text = BASE + '  - act: hold\n    action: {wait: 2}\n    stop_trigger: [[{goal: done}]]\n    timeout_s: 5\n'
    refused(write_scenario, text, 'story[1] (act hold).stop_trigger[0][0].goal', 'acquire_position')


EVENT = ('    events:\n      - event: stop_now\n        start_trigger: [[{traveled_distance: 1}]]\n'
         '        action: cancel_goal\n    expect:\n')


def test_unknown_event_in_stop_distance(write_scenario):
    text = BASE + EVENT + '      stop_distance: {after: stop_later, decel_mps2: 2.5, latency_s: 0.3}\n'
    refused(write_scenario, text, 'story[0] (act drive).expect.stop_distance.after', "unknown event 'stop_later'",
            'stop_now')


def test_event_in_stop_distance_resolves(write_scenario):
    text = BASE + EVENT + '      stop_distance: {after: stop_now, decel_mps2: 2.5, latency_s: 0.3}\n'
    sc = load(write_scenario, text)
    assert sc.story[0].events[0].name == 'stop_now'
    assert sc.story[0].events[0].start_trigger == ((Condition('traveled_distance', 1.0),),)
    assert sc.story[0].expect['stop_distance'] == {'after': 'stop_now', 'decel_mps2': 2.5, 'latency_s': 0.3}
    assert sc.parameters == []


def test_stop_distance_limit_from_stack_parameters(write_scenario):
    text = BASE + EVENT + ('      stop_distance:\n        after: stop_now\n'
                           '        decel_mps2: velocity_smoother/max_decel[0]\n'
                           '        latency_s: /controller_server/FollowLane.speed_latency_s\n')
    sc = load(write_scenario, text)
    spec = sc.story[0].expect['stop_distance']
    assert spec['decel_mps2'] == ParamRef('velocity_smoother', 'max_decel', 0)
    assert spec['latency_s'] == ParamRef('controller_server', 'FollowLane.speed_latency_s')
    assert [p.text() for p in sc.parameters] == ['velocity_smoother/max_decel[0]',
                                                 'controller_server/FollowLane.speed_latency_s']


@pytest.mark.parametrize('spec,needles', [
    ('{after: stop_now, max_m: 0.3}', ['stop_distance.max_m', 'unknown key']),
    ('{after: stop_now, decel_mps2: 2.5}', ['stop_distance.latency_s', 'missing']),
    ('{after: stop_now, decel_mps2: max_decel, latency_s: 0.3}', ['stop_distance.decel_mps2', 'node/name']),
    ('{after: stop_now, decel_mps2: 0, latency_s: 0.3}', ['stop_distance.decel_mps2', 'above 0']),
])
def test_stop_distance_format(write_scenario, spec, needles):
    refused(write_scenario, BASE + EVENT + f'      stop_distance: {spec}\n', *needles)


def test_clearance_at_needs_an_event_and_entities(write_scenario):
    refused(write_scenario, BASE + EVENT + '      clearance_at: {event: stop_later, max_m: 0.15}\n',
            'clearance_at.event', "unknown event 'stop_later'")
    refused(write_scenario, BASE + EVENT + '      clearance_at: {event: stop_now, max_m: 0.15}\n',
            'clearance_at', 'needs entities')


@pytest.mark.parametrize('fmt', ['2', '"1"', 'true', '0'])
def test_wrong_format(write_scenario, fmt):
    refused(write_scenario, BASE.replace('format: 1', f'format: {fmt}'), 'format', 'expected 1')


def test_missing_format(write_scenario):
    refused(write_scenario, BASE.replace('format: 1\n', ''), 'format: missing')


def test_name_must_be_the_file_name(write_scenario):
    refused(write_scenario, BASE, 'name', "'test_scenario' must be the file name", name='other_name')


def test_key_given_twice(write_scenario):
    refused(write_scenario, BASE + 'course: hall\n', 'given twice')


def test_unknown_course(write_scenario):
    refused(write_scenario, BASE.replace('course: hall', 'course: moon'), 'course', "no course 'moon'")


def test_act_verdict_in_the_story_expect(write_scenario):
    refused(write_scenario, BASE + 'expect: {goal: succeeded}\n', 'expect.goal', 'belongs in the expect of an act')


def test_error_code_needs_goal(write_scenario):
    refused(write_scenario, BASE + '    expect: {error_code: 91}\n', 'expect.error_code', 'goes with goal')


def test_stop_error_needs_a_goal_act(write_scenario):
    text = BASE + '  - act: hold\n    action: {wait: 2}\n    expect: {stop_error: {along_m: 0.1}}\n'
    refused(write_scenario, text, 'story[1] (act hold).expect.stop_error', 'acquire_position')


def test_unknown_action(write_scenario):
    refused(write_scenario, BASE.replace('{acquire_position: {place: goal_bays}}', '{teleport: {place: goal_bays}}'),
            'story[0] (act drive).action.teleport', 'unknown action')


def test_event_cannot_drive(write_scenario):
    text = BASE + ('    events:\n      - event: elsewhere\n        start_trigger: [[{elapsed: 1}]]\n'
                   '        action: {acquire_position: {place: start}}\n')
    refused(write_scenario, text, 'events[0].action.acquire_position', 'not allowed here')


def test_lane_position_off_the_lanes(write_scenario):
    refused(write_scenario, BASE.replace('{place: goal_bays}', '{lane: {road: cross, lane: forward, s: 0.2}}'),
            'acquire_position.lane', 'outside the lanes')
    refused(write_scenario, BASE.replace('{place: goal_bays}',
                                         '{lane: {road: loop, lane: forward, s: 1.0, offset: 0.3}}'),
            'acquire_position.lane', 'leaves the lane')
    refused(write_scenario, BASE.replace('{place: goal_bays}', '{lane: {road: ring, lane: forward, s: 1.0}}'),
            'acquire_position.lane.road', "unknown road 'ring'")
    refused(write_scenario, BASE.replace('{place: goal_bays}', '{lane: {road: loop, lane: left, s: 1.0}}'),
            'acquire_position.lane.lane')


def test_default_stop_triggers(write_scenario):
    text = BASE + ('  - act: hold\n    action: {wait: 2.5}\n'
                   '  - act: reset\n    action: {set_position: {position: {place: start}}}\n')
    sc = load(write_scenario, text)
    assert sc.story[0].stop_trigger == ((Condition('goal', 'done'), Condition('stand_still', 1.0)),)
    assert sc.story[1].stop_trigger == ((Condition('elapsed', 2.5),),)
    assert sc.story[2].stop_trigger == AT_ONCE
    assert sc.uses_set_position


def test_set_position_error(write_scenario):
    text = BASE + ('  - act: reset\n    action:\n      set_position:\n        position: {place: start}\n'
                   '        error: {along_m: 0.1, yaw_deg: 40}\n        sigma_yaw_deg: 5\n')
    a = load(write_scenario, text).story[1].action
    assert a.error == pytest.approx((0.1, 0.0, math.radians(40)))
    assert a.sigma_yaw_deg == 5.0 and a.sigma_xy_m is None


def test_session_needs(write_scenario):
    sc = load(write_scenario, BASE + 'session: {lane_controller: mppi, course_markers: off}\n')
    assert (sc.session.lane_controller, sc.session.course_markers) == ('mppi', 'off')
    refused(write_scenario, BASE + 'session: {lane_controller: dwb}\n', 'session.lane_controller')


def test_speed_profile(write_scenario):
    assert load(write_scenario, BASE).session.speed_profile == 'any'
    for v in ('rover', 'sim', 'any'):
        assert load(write_scenario, BASE + f'session: {{speed_profile: {v}}}\n').session.speed_profile == v
    refused(write_scenario, BASE + 'session: {speed_profile: fast}\n', 'session.speed_profile')
