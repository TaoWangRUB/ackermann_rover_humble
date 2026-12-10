"""Boxes on the course: their format, their pose, their SDF, and the runner adding and
removing them whatever happens."""

import math
import os
import signal
import threading
import xml.etree.ElementTree as ET

import pytest
import yaml

from conftest import COURSE_DIR
from course_map.lane_deviation import compose
from driving_scenarios.entities import box_sdf, world_pose
from driving_scenarios.scenario import ScenarioError, load_scenario
from fakes import FakeRover, FakeSim, make_runner


def course(x, y=0.0, yaw_deg=0.0):
    return {'course': {'x': x, 'y': y, 'yaw_deg': yaw_deg}}


def box(eid='box1', position=None, size=(0.2, 0.2, 0.3), **extra):
    e = {'id': eid, 'box': {'length_m': size[0], 'width_m': size[1], 'height_m': size[2]},
         'position': position or course(1.0, 0.5)}
    e.update(extra)
    return e


def scenario_file(tmp_path, entities, story=None, expect=None, init=None):
    d = {'format': 1, 'name': 'test_scenario', 'description': 'a test', 'course': 'hall',
         'entities': entities, 'init': init or {'position': course(0.0)},
         'story': story or [{'act': 'drive', 'action': {'acquire_position': course(2.0)}, 'timeout_s': 60,
                             'expect': {'goal': 'succeeded'}}]}
    if expect is not None:
        d['expect'] = expect
    p = tmp_path / 'test_scenario.yaml'
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return str(p)


def load(tmp_path, entities, **kw):
    return load_scenario(scenario_file(tmp_path, entities, **kw), course_dir=COURSE_DIR)


# -- format -------------------------------------------------------------------------------------

@pytest.mark.parametrize('entities,needles', [
    ([box(colour='red')], ['entities[0]', 'colour']),
    ([box(), box()], ['entities[1].id', "'box1' is used twice"]),
    ([box(added='later')], ['entities[0].added', 'later']),
    ([box(size=(0.2, 0.0, 0.3))], ['entities[0].box.width_m']),
    ([{'id': 'box1', 'position': course(1.0)}], ['entities[0]', 'box']),
    ([box(position={'lane': {'road': 'loop', 'lane': 'forward', 's': 999.0}})], ['entities[0].position']),
    ({'id': 'box1'}, ['entities', 'list']),
])
def test_entity_format_errors(tmp_path, entities, needles):
    with pytest.raises(ScenarioError) as e:
        load(tmp_path, entities)
    for n in needles:
        assert n in str(e.value), str(e.value)


def test_unknown_entity_in_an_action(tmp_path):
    story = [{'act': 'drive', 'action': {'acquire_position': course(2.0)}, 'timeout_s': 60,
              'events': [{'event': 'take', 'start_trigger': [[{'elapsed': 1.0}]],
                          'action': {'delete_entity': 'box9'}}]}]
    with pytest.raises(ScenarioError) as e:
        load(tmp_path, [box()], story=story)
    assert "unknown entity 'box9' (entities: box1)" in str(e.value)


def test_min_clearance_needs_entities(tmp_path):
    with pytest.raises(ScenarioError) as e:
        load(tmp_path, None, expect={'min_clearance_m': 0.05})
    assert 'needs entities' in str(e.value)


FORWARD = {'stop': [[{'traveled_distance': 2.0}, {'stand_still': 1.0}]], 'max_m': 0.02}


def drive_act(expect):
    return [{'act': 'drive', 'action': {'acquire_position': course(2.0)}, 'timeout_s': 60, 'expect': expect}]


def test_forward_after_stop_format(tmp_path):
    sc = load(tmp_path, [box()], story=drive_act({'forward_after_stop': FORWARD}))
    spec = sc.story[0].expect['forward_after_stop']
    assert spec['max_m'] == 0.02
    assert [[(c.kind, c.value) for c in g] for g in spec['stop']] == [[('traveled_distance', 2.0),
                                                                       ('stand_still', 1.0)]]
    for expect, story, needles in (
            ({'forward_after_stop': FORWARD}, None, ['expect.forward_after_stop', 'act verdict']),
            (None, drive_act({'forward_after_stop': {'max_m': 0.02}}), ['forward_after_stop.stop', 'missing']),
            (None, drive_act({'forward_after_stop': {**FORWARD, 'stop': [[{'speed': 0.0}]]}}),
             ['forward_after_stop.stop[0][0].speed', 'unknown condition']),
            (None, drive_act({'forward_after_stop': {**FORWARD, 'max_m': -0.1}}), ['forward_after_stop.max_m'])):
        with pytest.raises(ScenarioError) as e:
            load(tmp_path, [box()], story=story, expect=expect)
        for n in needles:
            assert n in str(e.value), str(e.value)
    with pytest.raises(ScenarioError) as e:
        load(tmp_path, None, story=drive_act({'forward_after_stop': FORWARD}))
    assert 'forward_after_stop' in str(e.value) and 'needs entities' in str(e.value)


# -- pose and SDF ----------------------------------------------------------------------------------

def test_box_pose_from_a_lane_position(tmp_path):
    # The hall's place start is loop forward s 0.2: a box there has the place's pose.
    sc = load(tmp_path, [box(position={'lane': {'road': 'loop', 'lane': 'forward', 's': 0.2}})])
    start = load(tmp_path, [], init={'position': {'place': 'start'}}).init.position.pose
    e = sc.entities[0]
    assert (e.pose.x, e.pose.y, e.pose.yaw) == pytest.approx((start.x, start.y, start.yaw))
    assert e.model_name == 'scenario_box1' and e.added == 'init'


def test_box_yaw_turns_against_the_position_heading(tmp_path):
    sc = load(tmp_path, [box('a', position={'lane': {'road': 'loop', 'lane': 'forward', 's': 0.2}}, yaw_deg=90.0),
                         box('b', position=course(1.0, 0.5, 30.0), yaw_deg=15.0)])
    a, b = sc.entities
    lane_yaw = a.position.pose.yaw
    assert a.pose.yaw == pytest.approx(math.atan2(math.sin(lane_yaw + math.pi / 2), math.cos(lane_yaw + math.pi / 2)))
    assert math.degrees(b.pose.yaw) == pytest.approx(45.0)


def test_box_sdf(tmp_path):
    sc = load(tmp_path, [box(position=course(1.0, 0.5, 30.0), size=(0.4, 0.2, 0.3))])
    e = sc.entities[0]
    wp = (1.5, -1.0, math.radians(20.0))
    x, y, yaw = world_pose(e, wp)
    assert (x, y, yaw) == pytest.approx(compose(wp, (1.0, 0.5, math.radians(30.0))))
    model = ET.fromstring(box_sdf(e, wp)).find('model')
    assert model.get('name') == 'scenario_box1'
    assert model.find('static').text == 'true'
    pose = [float(v) for v in model.find('pose').text.split()]
    assert pose == pytest.approx([x, y, 0.0, 0.0, 0.0, yaw], abs=1e-4)
    for part in ('collision', 'visual'):
        el = model.find(f'link/{part}')
        assert [float(v) for v in el.find('geometry/box/size').text.split()] == pytest.approx([0.4, 0.2, 0.3])
        # The box stands on the floor: its centre is half its height up.
        assert [float(v) for v in el.find('pose').text.split()] == pytest.approx([0, 0, 0.15, 0, 0, 0])


# -- the runner adds and removes boxes ------------------------------------------------------------

def test_boxes_are_spawned_and_removed_and_clearance_is_measured(tmp_path):
    # A box beside the path: clearance 0.5 - 0.1 (half the box) - 0.087 (half the rover).
    sc = load(tmp_path, [box()], expect={'min_clearance_m': 0.30})
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    v = r['story']['verdicts'][0]
    assert v['key'] == 'min_clearance_m' and v['measured'] == pytest.approx(0.313, abs=1e-4)
    assert world.spawned == ['scenario_box1']
    assert world.removed == ['scenario_box1']
    assert sim.boxes == {} and r['end']['boxes_left'] == []


def _fail(sim, rover):
    rover.stop_short_m = 0.20


def _exception(sim, rover):
    rover.raise_in_estimate_at = 101.0


def _signal(sim, rover):
    sim.at(101.0, lambda: os.kill(os.getpid(), signal.SIGINT))


def _timeout(sim, rover):
    sim.speed = 0.05


@pytest.mark.parametrize('how,verdict', [(_fail, 'FAIL'), (_exception, 'ABORTED'), (_signal, 'ABORTED'),
                                         (_timeout, 'ABORTED')])
def test_boxes_are_removed_whatever_happened(tmp_path, how, verdict):
    if how is _signal and threading.current_thread() is not threading.main_thread():
        pytest.skip('signal handlers need the main thread')
    story = [{'act': 'drive', 'action': {'acquire_position': course(2.0)}, 'timeout_s': 10,
              'expect': {'stop_error': {'along_m': 0.10}}}]
    sc = load(tmp_path, [box()], story=story)
    sim = FakeSim()
    rover = FakeRover(sim)
    how(sim, rover)
    runner, sim, rover, world, lines = make_runner(sc, sim=sim, rover=rover)
    r = runner.run()
    assert r['verdict'] == verdict, r['reason']
    assert world.removed == ['scenario_box1']
    assert sim.boxes == {}
    assert not rover.armed


def test_delete_entity_event(tmp_path):
    story = [{'act': 'drive', 'action': {'acquire_position': course(2.0)}, 'timeout_s': 60,
              'events': [{'event': 'take_it', 'start_trigger': [[{'traveled_distance': 1.0}]],
                          'action': {'delete_entity': 'box1'}}]}]
    sc = load(tmp_path, [box(position=course(2.6))], story=story)
    runner, sim, rover, world, lines = make_runner(sc)
    seen = []
    sim.at(101.0, lambda: seen.append(dict(sim.boxes)))
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert 'scenario_box1' in seen[0]
    fired = r['acts'][0]['events'][0]['fired_t']
    assert fired is not None
    assert world.removed == ['scenario_box1']        # once, by the event; nothing left at the end
    assert r['end']['boxes_left'] == []
    # Samples after the event no longer carry the box.
    assert all('box1' not in s.entities for s in runner.samples if s.t > fired + 0.1)


def test_clearance_where_the_rover_stood_before_the_box(tmp_path):
    # The fake stops 0.03 m short of x 2.0: front at 2.207, the box's near face at 2.4.
    story = [{'act': 'drive', 'action': {'acquire_position': course(2.0)}, 'timeout_s': 60,
              'events': [{'event': 'box_taken_away',
                          'start_trigger': [[{'traveled_distance': 1.5}, {'stand_still': 1.0}]],
                          'action': {'delete_entity': 'box1'}}],
              'expect': {'goal': 'succeeded', 'min_clearance_m': 0.15,
                         'clearance_at': {'event': 'box_taken_away', 'max_m': 0.25},
                         'forward_after_stop': {'stop': [[{'traveled_distance': 1.5}, {'stand_still': 1.0}]],
                                                'max_m': 0.02}}}]
    sc = load(tmp_path, [box(position=course(2.5))], story=story)
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    v = {x['key']: x for x in r['acts'][0]['verdicts']}
    # The first stop is where the box event fired: same trigger, same sample.
    assert v['forward_after_stop']['measured'] == 0.0
    assert v['forward_after_stop']['stop_x'] == pytest.approx(1.97, abs=1e-3)
    assert v['forward_after_stop']['stop_t'] == pytest.approx(r['acts'][0]['events'][0]['fired_t'])
    assert v['clearance at box_taken_away']['measured'] == pytest.approx(0.193, abs=1e-4)
    assert v['min_clearance_m']['measured'] == pytest.approx(0.193, abs=1e-4)
    assert r['acts'][0]['report']['events']['box_taken_away']['clearance_m'] == pytest.approx(0.193, abs=1e-4)
    assert world.removed == ['scenario_box1']


def test_add_entity_event(tmp_path):
    story = [{'act': 'drive', 'action': {'acquire_position': course(2.0)}, 'timeout_s': 60,
              'events': [{'event': 'put_it', 'start_trigger': [[{'traveled_distance': 0.5}]],
                          'action': {'add_entity': 'box1'}}]}]
    sc = load(tmp_path, [box(added='never')], story=story)
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert world.spawned == ['scenario_box1']
    assert world.removed == ['scenario_box1']
    fired = r['acts'][0]['events'][0]['fired_t']
    assert not any('box1' in s.entities for s in runner.samples if s.t < fired)


def test_leftover_box_of_an_earlier_run_is_removed_first(tmp_path):
    sc = load(tmp_path, [box()])
    sim = FakeSim()
    sim.boxes['scenario_old'] = (5.0, 5.0, 0.0)
    runner, sim, rover, world, lines = make_runner(sc, sim=sim)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert world.removed == ['scenario_old', 'scenario_box1']
    assert any('removing scenario_old, left in Gazebo by an earlier run' in ln for ln in lines)


def test_box_on_the_rover_is_not_run(tmp_path):
    sc = load(tmp_path, [box(position=course(0.1))])
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert 'box1 would stand on the rover' in r['reason']
    assert world.spawned == [] and rover.arm_commands == 0


def test_refused_spawn_is_not_run(tmp_path):
    sc = load(tmp_path, [box()])
    runner, sim, rover, world, lines = make_runner(sc)
    world.fail_spawn = True
    r = runner.run()
    assert r['verdict'] == 'NOT RUN'
    assert r['reason'] == 'could not add box1: create refused'
    assert rover.arm_commands == 0
    assert r['end']['boxes_left'] == []


# -- the world's services, asked from a child process ---------------------------------------

class _Req:
    def SerializeToString(self):
        return b'request'


def test_world_request_reads_the_child_answer(monkeypatch):
    import subprocess
    from driving_scenarios import truth
    calls = []

    def run(args, **kw):
        calls.append((args, kw))
        return subprocess.CompletedProcess(args, 0, stdout=answers.pop(0), stderr=b'')

    monkeypatch.setattr(truth.subprocess, 'run', run)
    answers = [b'ANSWER true\n', b'ANSWER false\n', b'ANSWER none\n', b'Traceback ...\n']
    got = [truth.GazeboWorld._request('create', '/world/w/create', _Req(), 5000) for _ in range(4)]
    assert got == [True, False, None, None]
    args, kw = calls[0]
    assert args[-3:] == ['create', '/world/w/create', '5000'] and kw['input'] == b'request'

    def hang(args, **kw):
        raise subprocess.TimeoutExpired(args, kw['timeout'])

    monkeypatch.setattr(truth.subprocess, 'run', hang)
    assert truth.GazeboWorld._request('remove', '/world/w/remove', _Req(), 5000) is None


def test_world_spawn_and_remove_say_why(monkeypatch):
    from driving_scenarios import truth
    from driving_scenarios.scenario import load_scenario as _load
    answers = []
    monkeypatch.setattr(truth.GazeboWorld, '_request', staticmethod(lambda *a: answers.pop(0)))
    w = truth.GazeboWorld('warehouse', (0.0, 0.0, 0.0))
    sc = _load(os.path.join(os.path.dirname(__file__), '..', 'scenarios', 'stop_for_box.yaml'),
               course_dir=COURSE_DIR)
    answers[:] = [True, None, False]
    w.spawn(sc.entities[0])
    with pytest.raises(truth.WorldError, match='did not answer'):
        w.spawn(sc.entities[0])
    with pytest.raises(truth.WorldError, match='answered false'):
        w.remove('scenario_box1')
