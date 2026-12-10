"""Moving boxes (move_entity), their safety stop before the rover, light boxes (static: false),
and one sample per pose message."""

import math
import xml.etree.ElementTree as ET

import pytest
import yaml

from conftest import COURSE_DIR
from driving_scenarios import judges, report
from driving_scenarios.entities import box_sdf
from driving_scenarios.runner import MOVE_HALT_M, MOVE_PERIOD_S, Runner
from driving_scenarios.scenario import ScenarioError, load_scenario
from driving_scenarios.truth import TruthState
from fakes import FakeRover, FakeSim, FakeTruth, make_runner


def course(x, y=0.0, yaw_deg=0.0):
    return {'course': {'x': x, 'y': y, 'yaw_deg': yaw_deg}}


def lane(s, lane_='forward', offset=0.0):
    return {'lane': {'road': 'loop', 'lane': lane_, 's': s, 'offset': offset}}


def box(eid='box1', position=None, size=(0.2, 0.2, 0.3), **extra):
    e = {'id': eid, 'box': {'length_m': size[0], 'width_m': size[1], 'height_m': size[2]},
         'position': position or course(1.0, 1.0)}
    e.update(extra)
    return e


def move(entity='box1', path=None, speed=0.5, **extra):
    m = {'entity': entity, 'path': [course(3.0, 1.0)] if path is None else path, 'speed_mps': speed}
    m.update(extra)
    return {'move_entity': m}


def watch(action, seconds=6.0, trigger=None, extra_events=()):
    return [{'act': 'watch', 'action': {'wait': seconds},
             'events': [{'event': 'go', 'start_trigger': trigger or [[{'elapsed': 0.0}]], 'action': action},
                        *extra_events]}]


def load(tmp_path, entities, story, expect=None, init=None):
    d = {'format': 1, 'name': 'test_scenario', 'description': 'a test', 'course': 'hall',
         'entities': entities, 'init': init or {'position': course(0.0)}, 'story': story}
    if expect is not None:
        d['expect'] = expect
    p = tmp_path / 'test_scenario.yaml'
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return load_scenario(str(p), course_dir=COURSE_DIR)


def refused(tmp_path, entities, story, *needles):
    with pytest.raises(ScenarioError) as e:
        load(tmp_path, entities, story)
    for n in needles:
        assert n in str(e.value), str(e.value)


# -- format -------------------------------------------------------------------------------------

def test_move_entity_format(tmp_path):
    sc = load(tmp_path, [box()], watch(move(path=[course(2.0, 1.0), course(2.0, 2.0)], stop_decel_mps2=3.0)))
    a = sc.story[0].events[0].action
    assert a.kind == 'move_entity' and a.entity == 'box1'
    m = a.move
    assert [p[:2] for p in m.points] == pytest.approx([(1.0, 1.0), (2.0, 1.0), (2.0, 2.0)])
    # Heading of motion: along the leg that starts at each point, the last as the leg before.
    assert [p[2] for p in m.points] == pytest.approx([0.0, math.pi / 2, math.pi / 2])
    assert m.speed_mps == 0.5 and m.stop_decel_mps2 == 3.0 and m.length_m == pytest.approx(2.0)
    assert 'move_entity box1 2.00 m at 0.5 m/s' in a.text()


@pytest.mark.parametrize('action,needles', [
    (move(entity='box9'), ["unknown entity 'box9'"]),
    (move(path=[]), ['move_entity.path', 'list of positions']),
    (move(speed=0.0), ['move_entity.speed_mps', 'above 0']),
    (move(stop_decel_mps2=-1.0), ['move_entity.stop_decel_mps2']),
    (move(colour='red'), ['move_entity.colour', 'unknown key']),
    (move(path=[course(1.0, 1.0)]), ['does not leave where box1 is']),
    ({'move_entity': {'entity': 'box1', 'speed_mps': 0.5}}, ['move_entity.path', 'missing']),
])
def test_move_entity_format_errors(tmp_path, action, needles):
    refused(tmp_path, [box()], watch(action), *needles)


def test_move_entity_is_an_event_action(tmp_path):
    story = [{'act': 'push', 'action': move()}]
    refused(tmp_path, [box()], story, 'story[0] (act push).action.move_entity', 'not allowed here')


def test_a_lane_leg_follows_the_lane(tmp_path):
    # East half circle: road s 5 .. 11.283 around (2.5, 0); forward lane radius 2.2, backward 1.8.
    sc = load(tmp_path, [box(position=lane(6.0)), box('b2', position=lane(10.0, 'backward'))],
              watch(move(path=[lane(10.0)]), extra_events=[
                  {'event': 'go2', 'start_trigger': [[{'elapsed': 0.0}]],
                   'action': move('b2', path=[lane(6.0, 'backward', offset=0.1)])}]))
    fwd = sc.story[0].events[0].action.move
    assert len(fwd.points) == 81                     # every 0.05 m of road station
    assert all(math.hypot(x - 2.5, y) == pytest.approx(2.2, abs=1e-6) for x, y, _ in fwd.points)
    assert fwd.length_m == pytest.approx(2.2 * 2.0, rel=1e-3)   # 4 m of road s: 2 rad
    # The heading of motion is the lane's (counter-clockwise on the outer lane).
    x, y, h = fwd.points[40]
    assert (math.cos(h) * -y + math.sin(h) * (x - 2.5)) / 2.2 == pytest.approx(1.0, abs=1e-3)
    back = sc.story[0].events[1].action.move
    # Against the backward lane's road stations is its travel direction; the offset goes over
    # evenly (left of the backward lane, driven clockwise here, is away from the curve's centre).
    r = [math.hypot(x - 2.5, y) for x, y, _ in back.points]
    assert r[0] == pytest.approx(1.8, abs=1e-6) and r[-1] == pytest.approx(1.9, abs=1e-6)
    assert r[40] == pytest.approx(1.85, abs=1e-6)


def test_other_legs_are_straight(tmp_path):
    # A lane position to a lane position of the other lane, and a lane position to a place.
    sc = load(tmp_path, [box(position=lane(6.0))],
              watch(move(path=[lane(7.0, 'backward'), {'place': 'goal_bays'}])))
    m = sc.story[0].events[0].action.move
    assert len(m.points) == 3


def test_a_second_move_starts_where_the_first_ends(tmp_path):
    sc = load(tmp_path, [box()], watch(move(path=[course(2.0, 1.0)]), extra_events=[
        {'event': 'go2', 'start_trigger': [[{'elapsed': 3.0}]], 'action': move(path=[course(2.0, 2.0)])}]))
    m2 = sc.story[0].events[1].action.move
    assert [p[:2] for p in m2.points] == pytest.approx([(2.0, 1.0), (2.0, 2.0)])


def test_entity_keys_keep_yaw_static_mass(tmp_path):
    sc = load(tmp_path, [box(keep_yaw=True), box('light', position=course(1.0, -1.0), static=False, mass_kg=0.5)],
              [{'act': 'pause', 'action': {'wait': 1.0}}])
    b, light = sc.entities
    assert b.keep_yaw and b.static and b.mass_kg is None
    assert not light.keep_yaw and not light.static and light.mass_kg == 0.5
    for extra, needles in (({'keep_yaw': 'yes'}, ['keep_yaw', 'true or false']),
                           ({'static': False}, ['mass_kg', 'needs its mass']),
                           ({'mass_kg': 1.0}, ['mass_kg', 'static: false']),
                           ({'static': False, 'mass_kg': 0.0}, ['mass_kg', 'above 0'])):
        refused(tmp_path, [box(**extra)], [{'act': 'pause', 'action': {'wait': 1.0}}], *needles)


def test_light_box_sdf(tmp_path):
    sc = load(tmp_path, [box(static=False, mass_kg=0.5, size=(0.3, 0.3, 0.08))],
              [{'act': 'pause', 'action': {'wait': 1.0}}])
    model = ET.fromstring(box_sdf(sc.entities[0], (0.0, 0.0, 0.0))).find('model')
    assert model.find('static').text == 'false'
    inertial = model.find('link/inertial')
    assert float(inertial.find('mass').text) == 0.5
    # A solid box: m (b^2 + c^2) / 12.
    assert float(inertial.find('inertia/ixx').text) == pytest.approx(0.5 * (0.09 + 0.0064) / 12, rel=1e-5)
    assert float(inertial.find('inertia/izz').text) == pytest.approx(0.5 * 0.18 / 12, rel=1e-5)
    static = load(tmp_path, [box()], [{'act': 'pause', 'action': {'wait': 1.0}}])
    assert ET.fromstring(box_sdf(static.entities[0], (0.0, 0.0, 0.0))).find('model/link/inertial') is None


# -- the runner moves the box ---------------------------------------------------------------------

def test_box_moves_at_its_speed_in_sim_time(tmp_path):
    sc = load(tmp_path, [box()], watch(move()))
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    rec = r['moves'][0]
    t0 = rec['start_t']
    assert rec['halts'] == [] and rec['length_m'] == pytest.approx(2.0)
    # 2 m at 0.5 m/s: 4 s, a pose every MOVE_PERIOD_S (the poll is 0.01 s).
    assert rec['end_t'] - t0 == pytest.approx(4.0, abs=0.02)
    ts = [m[0] for m in world.moves]
    assert all(MOVE_PERIOD_S - 1e-6 <= b - a <= MOVE_PERIOD_S + 0.011 for a, b in zip(ts, ts[1:]))
    for t, name, x, y, yaw in world.moves[:-1]:
        assert name == 'scenario_box1' and y == pytest.approx(1.0) and yaw == pytest.approx(0.0)
        assert x == pytest.approx(1.0 + 0.5 * (t - t0), abs=1e-6)
    assert world.moves[-1][2:4] == pytest.approx((3.0, 1.0))
    # It stays where it stopped; the samples carry its true pose.
    assert runner.samples[-1].entities['box1'][:2] == pytest.approx((3.0, 1.0))
    assert r['end']['pose_requests'] == {}       # the fake world has no answer counts
    assert any('box1 moves 2.00 m at 0.5 m/s' in ln for ln in lines)


def test_box_brakes_to_stand_at_the_last_point(tmp_path):
    sc = load(tmp_path, [box()], watch(move(stop_decel_mps2=1.0)))
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    rec = r['moves'][0]
    t0 = rec['start_t']
    # Braking from 0.5 m/s at 1.0 m/s^2 takes 0.5 s and 0.125 m: at 0.5 m/s up to 1.875 m (3.75 s).
    assert rec['end_t'] - t0 == pytest.approx(4.25, abs=0.02)
    for t, _, x, _, _ in world.moves:
        tau = t - t0
        want = 1.0 + (0.5 * tau if tau <= 3.75 else 1.875 + 0.5 * (tau - 3.75) - 0.5 * (tau - 3.75) ** 2)
        assert x == pytest.approx(min(want, 3.0), abs=1e-6)
    assert world.moves[-1][2] == pytest.approx(3.0)


def test_move_distance_profile():
    # Too short to reach the speed's braking distance: brakes from the start, stands at the end.
    d, done = Runner.move_distance(0.1, 0.05, 1.5, 3.0)
    assert d <= 0.05 + 1e-12
    assert Runner.move_distance(10.0, 0.05, 1.5, 3.0) == (pytest.approx(0.05), True)
    assert Runner.move_distance(1.0, 2.0, 0.5, None) == (pytest.approx(0.5), False)
    assert Runner.move_distance(4.0, 2.0, 0.5, None) == (pytest.approx(2.0), True)


def test_walker_keeps_its_yaw(tmp_path):
    sc = load(tmp_path, [box(keep_yaw=True, position=course(1.0, 1.0, 30.0))],
              watch(move(path=[course(1.0, 2.0)], speed=0.15)))
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert all(m[4] == pytest.approx(math.radians(30.0)) for m in world.moves)


def test_move_needs_the_box_in_the_world(tmp_path):
    sc = load(tmp_path, [box(added='never')], watch(move()))
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'ABORTED'
    assert 'move_entity box1: the box is not in the world' in r['reason']


def test_delete_ends_the_move(tmp_path):
    sc = load(tmp_path, [box()], watch(move(), extra_events=[
        {'event': 'take', 'start_trigger': [[{'elapsed': 1.0}]], 'action': {'delete_entity': 'box1'}}]))
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert world.removed == ['scenario_box1']
    assert max(m[0] for m in world.moves) <= r['acts'][0]['events'][1]['fired_t'] + 1e-9
    assert r['moves'][0]['end_t'] is None


# -- safety stop: a moving box never drives into the rover ---------------------------------------

def test_box_halts_before_the_rover_and_goes_on(tmp_path):
    # The rover drives along y = 0 from x 0 to 3 at 0.5 m/s; a box crosses its track at x 1.0
    # from y -0.5 at 0.2 m/s. It reaches the rover's side while the rover is beside it, halts,
    # and goes on behind the rover once the rover has passed.
    story = [{'act': 'drive', 'action': {'acquire_position': course(3.0)}, 'timeout_s': 60,
              'events': [{'event': 'go', 'start_trigger': [[{'elapsed': 0.0}]],
                          'action': move(path=[course(1.0, 0.8)], speed=0.2)}]},
             {'act': 'look', 'action': {'wait': 5.0}}]
    sc = load(tmp_path, [box(position=course(1.0, -0.5))], story, expect={'min_clearance_m': 0.0})
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    rec = r['moves'][0]
    assert len(rec['halts']) == 1
    h = rec['halts'][0]
    assert h['clearance_m'] <= MOVE_HALT_M and h['until'] is not None and h['until'] > h['t']
    assert rec['end_t'] is not None and runner.samples[-1].entities['box1'][:2] == pytest.approx((1.0, 0.8))
    # The true clearance never fell to the halt distance.
    measured = [c for c in runner.clearances if c is not None]
    assert min(measured) > MOVE_HALT_M
    # While it halted it did not move; it went on once the rover's rear had passed x 1.1.
    assert not any(h['t'] < m[0] < h['until'] for m in world.moves)
    rear_x = [s.x - judges.ROVER_REAR_M for s in runner.samples if abs(s.t - h['until']) < 0.03]
    assert rear_x and min(rear_x) > 1.1 - 0.03
    assert any('box1 halts' in ln for ln in lines) and any('box1 goes on' in ln for ln in lines)
    assert 'box1 halted 1 time so as not to drive into the rover' in report.table(r)


def test_box_on_a_collision_course_stays_halted(tmp_path):
    # The rover stands; the box's path runs through it: it halts and stays halted.
    sc = load(tmp_path, [box(position=course(1.5, 0.0))], watch(move(path=[course(-1.0, 0.0)])),
              expect={'min_clearance_m': MOVE_HALT_M})
    runner, sim, rover, world, lines = make_runner(sc)
    r = runner.run()
    rec = r['moves'][0]
    assert len(rec['halts']) == 1 and rec['halts'][0]['until'] is None and rec['end_t'] is None
    # The box stands just beyond the halt distance from the rover's front (0.237 m).
    x = runner.samples[-1].entities['box1'][0]
    assert 0.237 + 0.1 + MOVE_HALT_M < x <= 0.237 + 0.1 + MOVE_HALT_M + 0.5 * (MOVE_PERIOD_S + 0.01) + 1e-9
    assert r['verdict'] == 'PASS', r['reason']


# -- one sample per pose message -------------------------------------------------------------------

class SlowFeedTruth(FakeTruth):
    """Pose messages every 0.025 s of sim time, stamped as Gazebo stamps them (sec + nsec), while
    the runner polls every 0.005 s: most ticks see the same message again."""

    def __init__(self, sim):
        super().__init__(sim)
        self.msg = None

    def latest(self):
        ns = (int(round(self.sim.t * 1e9)) // 25_000_000) * 25_000_000
        if self.msg is None or self.msg[0] != ns:
            st = super().latest()       # the poll falls on the message's time: its pose is the message's
            t = ns // 1_000_000_000 + (ns % 1_000_000_000) * 1e-9
            self.msg = (ns, TruthState(sim_t=t, wall_t=st.wall_t, x=st.x, y=st.y, yaw=st.yaw, roll=st.roll,
                                       pitch=st.pitch, names=st.names, entities=st.entities))
        return self.msg[1]


def test_one_sample_per_time_stamp(tmp_path):
    # The rover drives at a constant 0.5 m/s, starting at sim t 138.0 so that time stamps such as
    # 138.35 (138.35 / 0.05 = 2766.9999999999995) come up; two acts, so an act start is in it.
    story = [{'act': 'first', 'action': {'acquire_position': course(1.0)}, 'timeout_s': 60},
             {'act': 'second', 'action': {'acquire_position': course(2.0)}, 'timeout_s': 60}]
    sc = load(tmp_path, [], story)
    sim = FakeSim()
    sim.t = 138.0
    rover = FakeRover(sim)
    from driving_scenarios.runner import Runner as R
    from fakes import ENVIRON, SESSION, FakeLanes, FakeWorld
    runner = R(sc, rover, SlowFeedTruth(sim), FakeWorld(sim), FakeLanes(), dict(SESSION), dict(ENVIRON),
               sleep=sim.sleep, monotonic=sim.monotonic, poll_s=0.005, log=lambda _: None)
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    ts = [s.t for s in runner.samples]
    assert all(b > a for a, b in zip(ts, ts[1:])), [a for a, b in zip(ts, ts[1:]) if b <= a][:5]
    # While the rover drives (between its first and last motion in an act) no speed comes from a
    # zero time step: every sample of a drive at 0.5 m/s says 0.5 m/s.
    for act in ('first', 'second'):
        s = [x for x in runner.samples if x.act == act]
        moving = [i for i, x in enumerate(s) if x.speed > 0.0]
        inner = s[moving[0] + 1:moving[-1]]
        assert inner and all(x.speed == pytest.approx(0.5, abs=0.02) for x in inner)
