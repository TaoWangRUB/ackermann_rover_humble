"""The scenario files' assumptions about the rover's route: the route a lane goal takes (the
course's route graph, searched as Nav2's ComputeRoute does: nearest node to the rover, shortest
way in driving direction, nearest node to the goal) must be long enough for every
traveled_distance condition, and must pass what a file has the rover meet (a box in its lane, a
crossing walker, a car it follows) before an event that depends on it fires.

The simulator showed on 2026-12-10 what breaks otherwise: from the start place the route to the
top straight west of J2 goes through the cross road, not round the east half circle, so a car
driving the loop and the rover parted at J1 and triggers timed on the half circle never fired."""

import glob
import math
import os

import pytest

from conftest import COURSE_DIR, SCENARIO_DIR
from driving_scenarios.scenario import load_scenario
from route_check import Routes, densify, distance_to, station

# Entities the rover must meet on its route: a box in its lane, or a walker crossing it (its
# position or a point of its move_entity path within ON_ROUTE_M of the route).
ON_ROUTE = {
    'box_ahead_brakes': ['car'],
    'both_lanes_blocked_then_clear': ['box_own'],
    'box_appears_after_curve': ['box1'],
    'crossing_box_behind_parked': ['walker'],
    'crossing_box_nearside': ['walker'],
    'follow_slow_box': ['car'],
    'low_object_in_lane': ['low_box'],
    'oncoming_box_during_pass': ['box1'],
    'pass_box_at_lane_edge': ['box1'],
    'pass_box_on_arc': ['box1'],
    'pass_box_on_right_curve': ['box1'],
    'pass_box_on_straight': ['box1'],
    'stop_for_box': ['box1'],
}
# Cars the rover drives behind: they start ahead of it on its route and drive along it, leaving
# it at most FOLLOW_OFF_M before their path ends (the turn into a bay).
FOLLOWS = {'box_ahead_brakes': 'car', 'follow_slow_box': 'car'}
ON_ROUTE_M = 0.25        # a box 0.15 m off the lane's centre still blocks it (pass_box_at_lane_edge)
FOLLOW_OFF_M = 1.0

FILES = sorted(glob.glob(os.path.join(SCENARIO_DIR, '*.yaml')))
_ROUTES = {}


def routes(sc):
    if sc.course_file not in _ROUTES:
        _ROUTES[sc.course_file] = Routes(sc.layout)
    return _ROUTES[sc.course_file]


def act_routes(sc):
    """(act, route length, pieces, points) for each acquire_position act, from where the rover
    stands then (the init position, then the previous act's target)."""
    out = []
    here = sc.init.position.pose
    for act in sc.story:
        if act.action.kind != 'acquire_position':
            continue
        to = act.action.position.pose
        length, pieces, pts = routes(sc).route(here.x, here.y, to.x, to.y)
        out.append((act, length, pieces, pts))
        here = to
    return out


def traveled(trigger):
    return [c.value for group in trigger for c in group if c.kind == 'traveled_distance']


def move_points(sc, eid):
    """The entity's position and the points of its moves (in file order)."""
    e = sc.entity(eid)
    pts = [(e.pose.x, e.pose.y)]
    for act in sc.story:
        for ev in act.events:
            if ev.action.kind == 'move_entity' and ev.action.entity == eid:
                pts += densify([p[:2] for p in ev.action.move.points])
    return pts


@pytest.mark.parametrize('path', FILES, ids=os.path.basename)
def test_triggers_fit_the_route(path):
    sc = load_scenario(path, course_dir=COURSE_DIR)
    for act, length, pieces, pts in act_routes(sc):
        assert math.isfinite(length), f'{sc.name}: no route to {act.action.position.label}'
        where = f'{sc.name} act {act.name} (route {" -> ".join(pieces)}, {length:.2f} m)'
        conds = traveled(act.stop_trigger)
        if 'forward_after_stop' in act.expect:
            conds += traveled(act.expect['forward_after_stop']['stop'])
        for ev in act.events:
            for d in traveled(ev.start_trigger):
                assert d < length, f'{where}: event {ev.name} at {d:g} m of path, beyond the route'
                eid = ev.action.entity
                if ev.action.kind in ('move_entity', 'add_entity') and eid in ON_ROUTE.get(sc.name, []):
                    # The event must fire before the rover reaches what it sets going.
                    meet = min(station(pts, x, y) for x, y in move_points(sc, eid)
                               if distance_to(pts, x, y) <= ON_ROUTE_M)
                    assert d < meet, (f'{where}: event {ev.name} at {d:g} m of path, but the rover meets '
                                      f'{eid} at {meet:.2f} m')
        for d in conds:
            assert d < length, f'{where}: a condition at {d:g} m of path, beyond the route'


@pytest.mark.parametrize('name', sorted(ON_ROUTE))
def test_the_rover_meets_what_the_file_puts_in_its_way(name):
    sc = load_scenario(os.path.join(SCENARIO_DIR, name + '.yaml'), course_dir=COURSE_DIR)
    rts = act_routes(sc)
    for eid in ON_ROUTE[name]:
        gap = min(distance_to(pts, x, y) for _, _, _, pts in rts for x, y in move_points(sc, eid))
        assert gap <= ON_ROUTE_M, (f'{name}: {eid} is {gap:.2f} m from the rover\'s route '
                                   f'({"; ".join(" -> ".join(p) for _, _, p, _ in rts)})')


@pytest.mark.parametrize('name', sorted(FOLLOWS))
def test_the_rover_drives_behind_the_car(name):
    sc = load_scenario(os.path.join(SCENARIO_DIR, name + '.yaml'), course_dir=COURSE_DIR)
    (act, length, pieces, pts), = act_routes(sc)
    car = FOLLOWS[name]
    path = move_points(sc, car)
    e = sc.entity(car)
    assert station(pts, e.pose.x, e.pose.y) > 0.5, f'{name}: {car} does not start ahead of the rover'
    on = [distance_to(pts, x, y) <= ON_ROUTE_M for x, y in path]
    first_off = on.index(False) if False in on else len(on)
    assert all(not o for o in on[first_off:]), f'{name}: {car} leaves the rover\'s route and comes back'
    left = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[first_off - 1:], path[first_off:]))
    assert left <= FOLLOW_OFF_M, (f'{name}: {car} leaves the rover\'s route ({" -> ".join(pieces)}) '
                                  f'{left:.2f} m before its path ends')
