"""Course format 2: roads, junctions, lanes, paint, bays, places; hall world, textures, preview."""

import importlib
import json
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
HALL = os.path.join(PKG, 'config', 'courses', 'hall.yaml')
DEMO = os.path.join(HERE, 'fixtures', 'demo.yaml')
# The repo's default world: the shell of the hall world.
SHELL = os.path.normpath(os.path.join(PKG, '..', 'description_robot', 'worlds', 'warehouse.sdf'))

from course_map import generate as gen  # noqa: E402
from course_map import geometry as geo  # noqa: E402
from course_map.course import CourseError, load_course, parse_course  # noqa: E402

W = 0.40   # default lane width
R = 0.50   # default corner radius


def hall_dict():
    with open(HALL, encoding='utf-8') as f:
        return yaml.safe_load(f)


def build(d):
    return geo.build(parse_course(d))


@pytest.fixture(scope='module')
def hall():
    return geo.build(load_course(HALL))


@pytest.fixture(scope='module')
def generated(tmp_path_factory):
    pytest.importorskip('cv2')
    out = tmp_path_factory.mktemp('hall')
    files = gen.generate(HALL, str(out), SHELL)
    return out, files


# ---------------------------------------------------------------------------
# Small courses for the junction construction
# ---------------------------------------------------------------------------

def t_course(xc=0.7, side_end='end', through_dir=+1, **junction):
    """Through road along x (y = 0), side road centre line x = xc arriving from +y (worked example)."""
    if through_dir > 0:
        through = {'id': 'main', 'start': {'x': -3.0, 'y': 0.0, 'yaw_deg': 0.0},
                   'pieces': [{'kind': 'straight', 'length_m': 6.0}]}
    else:
        through = {'id': 'main', 'start': {'x': 3.0, 'y': 0.0, 'yaw_deg': 180.0},
                   'pieces': [{'kind': 'straight', 'length_m': 6.0}]}
    if side_end == 'end':
        side = {'id': 'side', 'start': {'x': xc, 'y': 3.0, 'yaw_deg': -90.0},
                'pieces': [{'kind': 'straight', 'length_m': 3.0}]}
    else:
        side = {'id': 'side', 'start': {'x': xc, 'y': 0.0, 'yaw_deg': 90.0},
                'pieces': [{'kind': 'straight', 'length_m': 3.0}]}
    j = {'id': 'T', 'through': 'main', 'side': 'side', 'side_end': side_end}
    j.update(junction)
    return {'format': 2, 'name': 't', 'frame_id': 'course',
            'markers': {'dictionary': 'DICT_APRILTAG_36h11', 'size_m': 0.2,
                        'list': [{'id': 1, 'x': -2.0, 'y': 1.5, 'z': 0.25, 'facing_deg': 0.0}]},
            'roads': [through, side], 'junctions': [j]}


def arc_of(piece):
    """(centre x, centre y, radius, start (x, y), end (x, y)) of a one-arc connector."""
    (s,) = piece.segs
    cx, cy = s.x - math.sin(s.h) / s.k, s.y + math.cos(s.h) / s.k
    ex, ey, _ = s.end()
    return cx, cy, 1.0 / abs(s.k), (s.x, s.y), (ex, ey)


EXAMPLE = {
    # connector: centre, radius, start, end  (worked example of the brief, xc added)
    'side_right': ((-0.9, 0.9), 0.7, (-0.2, 0.9), (-0.9, 0.2)),
    'side_left': ((0.9, 0.9), 1.1, (-0.2, 0.9), (0.9, -0.2)),
    'through_right': ((0.9, 0.9), 0.7, (0.9, 0.2), (0.2, 0.9)),
    'through_left': ((-0.9, 0.9), 1.1, (-0.9, -0.2), (0.2, 0.9)),
}


@pytest.mark.parametrize('side_end', ['end', 'start'])
@pytest.mark.parametrize('through_dir', [+1, -1])
def test_junction_worked_example(side_end, through_dir):
    xc = 0.7
    lay = build(t_course(xc, side_end, through_dir))
    cons = {p.id.split('/')[1]: p for p in lay.pieces if p.kind == 'connector'}
    assert sorted(cons) == sorted(EXAMPLE)
    for name, ((cx, cy), rad, a, b) in EXAMPLE.items():
        gx, gy, gr, ga, gb = arc_of(cons[name])
        assert (gx, gy) == pytest.approx((xc + cx, cy), abs=1e-9), name
        assert gr == pytest.approx(rad, abs=1e-9), name
        assert ga == pytest.approx((xc + a[0], a[1]), abs=1e-9), name
        assert gb == pytest.approx((xc + b[0], b[1]), abs=1e-9), name
        assert cons[name].turn == name.split('_')[1]
        assert cons[name].length == pytest.approx(rad * math.pi / 2.0)
    j = lay.junctions[0]
    # Lanes of the through road split at +-(w + r) from the side road's centre line.
    split_x = sorted(lay.refs['main'].pose(s)[0] for s in j.split)
    assert split_x == pytest.approx([xc - 0.9, xc + 0.9])
    xs = sorted({round(x, 9) for p in lay.pieces if p.road == 'main'
                 for x in (p.segs[0].x, p.segs[-1].end()[0])})
    assert xs == pytest.approx([-3.0, xc - 0.9, xc + 0.9, 3.0])
    # The side road's lanes end on the mouth line y = w + r.
    side_ys = {round(y, 9) for p in lay.pieces if p.road == 'side' for y in (p.segs[0].y, p.segs[-1].end()[1])}
    assert side_ys == {0.9, 3.0}
    # Fillets of radius r into the side road's edge lines, centres (xc -+ 0.9, 0.9).
    corners = [p for p in lay.paint if p.type == 'corner']
    got = sorted((round(arc_of(p)[0], 9), round(arc_of(p)[1], 9), round(arc_of(p)[2], 9)) for p in corners)
    assert [v for t in got for v in t] == pytest.approx([xc - 0.9, 0.9, R, xc + 0.9, 0.9, R])
    # Through road's edge line on the side road's side is open across the mouth, the far one is not.
    near_edges = [p for p in lay.paint if p.owner == 'main' and p.type == 'edge'
                  and abs(p.segs[0].y - W) < 1e-9]
    assert sorted(round(x, 9) for p in near_edges for x in (p.segs[0].x, p.segs[-1].end()[0])) == \
        pytest.approx(sorted([-3.0, xc - 0.9, xc + 0.9, 3.0]))
    far_edges = [p for p in lay.paint if p.owner == 'main' and p.type == 'edge' and abs(p.segs[0].y + W) < 1e-9]
    assert len(far_edges) == 1
    # Stop line on the approach lane (x = xc - 0.2, heading -y), at the mouth line, centre line to edge line.
    (stop,) = [p for p in lay.paint if p.type == 'stop']
    (sl,) = lay.stop_lines
    approach = lay.piece(sl.lane)
    ax, ay, ah = approach.segs[-1].end()
    assert (ax, ay) == pytest.approx((xc - 0.2, 0.9)) and math.cos(ah + math.pi / 2) == pytest.approx(1.0)
    pts = geo.sample(stop.segs)
    assert {round(y, 9) for _, y, _ in pts} == {round(0.9 + 0.02, 9)}
    assert min(x for x, _, _ in pts) == pytest.approx(xc - W + 0.01)
    assert max(x for x, _, _ in pts) == pytest.approx(xc - 0.01)
    assert sl.s_lane == pytest.approx(approach.length - 0.02)


def test_junction_tangent_to_lanes():
    lay = build(t_course())
    for p in lay.pieces:
        ex, ey, eh = p.segs[-1].end()
        for q in p.successors:
            sx, sy, sh = lay.piece(q).segs[0].at(0.0)
            assert math.hypot(ex - sx, ey - sy) < 1e-9 and abs(geo.wrap(eh - sh)) < 1e-9, (p.id, q)
    cons = [p for p in lay.pieces if p.kind == 'connector']
    assert all(len(c.successors) == 1 and len(c.predecessors) == 1 for c in cons)


# ---------------------------------------------------------------------------
# Hall course
# ---------------------------------------------------------------------------

def test_hall_course_loads():
    c = load_course(HALL)
    assert c.format == 2 and c.frame_id == 'course'
    assert [r.id for r in c.roads] == ['loop', 'cross']
    p = c.sim_world_pose
    assert p.x != 0.0 and p.y != 0.0 and p.yaw != 0.0   # course, world and map all differ
    assert c.hall is not None and c.hall.seed is not None


def test_loop_closes(hall):
    road = load_course(HALL).road('loop')
    ref = hall.refs['loop']
    x, y, h = ref.segs[-1].end()
    assert math.hypot(x - road.start.x, y - road.start.y) < 0.001
    assert abs(math.degrees(geo.wrap(h - road.start.yaw))) < 0.01
    assert ref.length == pytest.approx(10.0 + 4.0 * math.pi)


def test_lane_offsets(hall):
    # Right-hand traffic: forward lane right of the centre line (outer on the counter-clockwise loop).
    for p in hall.pieces:
        if p.kind != 'lane' or p.road != 'loop':
            continue
        d = -W / 2.0 if p.direction == 'forward' else W / 2.0
        for x, y, h in geo.sample(p.segs, 0.1):
            if abs(x) <= 2.5:     # straights
                assert abs(y) == pytest.approx(2.0 - d, abs=1e-9)      # forward outer, backward inner
                assert math.cos(h) == pytest.approx((1.0 if y < 0 else -1.0) * (1 if d < 0 else -1), abs=1e-9)
            else:                 # half circles, centre (+-2.5, 0), centre line radius 2.0
                cx = 2.5 if x > 0 else -2.5
                assert math.hypot(x - cx, y) == pytest.approx(2.0 - d, abs=1e-9)
    start = next(p for p in hall.places if p.name == 'start')
    assert start.pose == pytest.approx((-2.3, -2.2, 0.0))
    assert start.lane == 'loop/F0'


def test_hall_junctions(hall):
    assert [j.id for j in hall.junctions] == ['J1', 'J2']
    for j in hall.junctions:
        cons = [p for p in hall.pieces if p.kind == 'connector' and p.junction == j.id]
        assert len(cons) == 4
        assert sorted(round(c.min_radius, 6) for c in cons) == [R + W / 2, R + W / 2, R + 1.5 * W, R + 1.5 * W]
        # Junction zones x = 0.1 .. 1.9 on both straights.
        xs = sorted(hall.refs['loop'].pose(s)[0] for s in j.split)
        assert xs == pytest.approx([0.1, 1.9])
    stops = {s.junction: hall.piece(s.lane) for s in hall.stop_lines}
    # Bottom: lane x 0.6 .. 1.0 heading -y; top: lane x 1.0 .. 1.4 heading +y.
    x, _, h = stops['J1'].segs[-1].end()
    assert x == pytest.approx(0.8) and math.sin(h) == pytest.approx(-1.0)
    x, _, h = stops['J2'].segs[-1].end()
    assert x == pytest.approx(1.2) and math.sin(h) == pytest.approx(1.0)


def test_lane_graph(hall):
    ids = {p.id for p in hall.pieces}
    succ = {p.id: p.successors for p in hall.pieces}
    for p in hall.pieces:
        assert p.successors, f'{p.id} has no successor'
        assert p.predecessors, f'{p.id} has no predecessor'
        assert set(p.successors) <= ids
        ex, ey, eh = p.segs[-1].end()
        for q in p.successors:
            sx, sy, sh = hall.piece(q).segs[0].at(0.0)
            assert math.hypot(ex - sx, ey - sy) < 1e-9 and abs(geo.wrap(eh - sh)) < 1e-9
        if p.kind == 'lane':
            assert hall.piece(p.opposite).opposite == p.id
    for a in ids:      # every piece reaches every other
        seen, todo = {a}, [a]
        while todo:
            for n in succ[todo.pop()]:
                if n not in seen:
                    seen.add(n)
                    todo.append(n)
        assert seen == ids, f'from {a} not reachable: {sorted(ids - seen)}'


def test_minimum_radius(hall):
    assert min(p.min_radius for p in hall.pieces) >= geo.MIN_RADIUS_M
    assert geo.MIN_RADIUS_M == pytest.approx(0.585)
    d = hall_dict()
    d['roads'][0]['pieces'][1]['radius_m'] = 0.7
    with pytest.raises(CourseError, match=r'road loop.*inner lane radius of 0.500 m'):
        build(d)
    with pytest.raises(CourseError, match=r'connector T/side_right: radius 0.500 m is below'):
        build(t_course(corner_radius_m=0.3))


def test_hall_clearance(hall):
    assert hall.stats['min_clearance_to_walls_m'] >= geo.CLEARANCE_M
    assert hall.stats['min_clearance_to_objects_m'] >= geo.CLEARANCE_M
    d = hall_dict()
    d['sim']['hall']['x_max'] = 5.1
    d['sim']['hall']['objects'] = [o for o in d['sim']['hall']['objects'] if o['x'] < 4.5]
    with pytest.raises(CourseError, match='from a wall of the hall'):
        build(d)
    d = hall_dict()
    d['sim']['hall']['objects'][0].update(x=-2.5, y=1.5)
    with pytest.raises(CourseError, match='from hall object pillar_w'):
        build(d)


def test_bays(hall):
    bays = {b.id: b for b in hall.bays}
    assert sorted(bays) == ['A1', 'A2', 'A3', 'P1', 'P2']
    for b in hall.bays:
        xs, ys = [x for x, _ in b.polygon], [y for _, y in b.polygon]
        along, across = max(xs) - min(xs), max(ys) - min(ys)
        assert (along, across) == pytest.approx((0.38, 0.55) if b.kind == 'perpendicular' else (0.65, 0.32))
        assert min(ys) == pytest.approx(2.0 + W)          # outside the top straight's edge line
        assert max(xs) <= 0.1 + 1e-9                       # west of the junction zone
        # Parked: the rover's footprint inside the bay with margin.
        x, y, yaw = b.parked
        c, s = math.cos(yaw), math.sin(yaw)
        for fx, fy in ((geo.ROVER_FRONT_M, geo.ROVER_HALF_WIDTH_M), (geo.ROVER_FRONT_M, -geo.ROVER_HALF_WIDTH_M),
                       (-geo.ROVER_REAR_M, geo.ROVER_HALF_WIDTH_M), (-geo.ROVER_REAR_M, -geo.ROVER_HALF_WIDTH_M)):
            px, py = x + c * fx - s * fy, y + s * fx + c * fy
            assert geo._poly_signed_dist(px, py, b.polygon) < -geo.BAY_MIN_MARGIN_M
        expect = math.pi / 2 if b.kind == 'perpendicular' else math.pi
        assert abs(geo.wrap(yaw - expect)) < 1e-9
    # No bay overlaps a lane: every lane centre point at least w/2 away from every bay.
    for p, x, y in geo._lane_samples(hall):
        for b in hall.bays:
            assert geo._poly_signed_dist(x, y, b.polygon) >= W / 2 - 1e-9
    # The edge line along the bays is dashed 0.10 / 0.10 (stretched to fit).
    dashes = [p for p in hall.paint if p.type == 'edge_dashed']
    assert dashes and all(0.09 < geo.chain_length(p.segs) < 0.11 for p in dashes)


@pytest.mark.parametrize('change, message', [
    ({'s': 12.5}, 'overlap the mouth of junction J2'),         # into the junction zone, but on the left side
    ({'s': 9.0}, 'must lie on one straight piece'),
    ({'width': 0.30, 'kind': 'perpendicular'}, 'too small for the rover'),
    ({'depth': 0.2}, 'too small for the rover'),
])
def test_bad_bays(change, message):
    d = hall_dict()
    d['parking'][0].update(change)
    if 'mouth' in message:
        d['parking'][0]['side'] = 'left'
    with pytest.raises(CourseError, match=message):
        build(d)


def test_bays_do_not_overlap_lanes_checked():
    d = hall_dict()
    # A second road under the parallel bays.
    d['roads'].append({'id': 'extra', 'start': {'x': -1.0, 'y': 2.75, 'yaw_deg': 0.0},
                       'pieces': [{'kind': 'straight', 'length_m': 0.8}]})
    with pytest.raises(CourseError, match=r'bay P\d overlaps lane extra/'):
        build(d)


def test_places(hall):
    pl = {p.name: p for p in hall.places}
    assert set(pl) >= {'start', 'park_P1', 'park_P2', 'park_A1', 'park_A2', 'park_A3'}
    goals = [n for n in pl if n.startswith('goal_')]
    assert 2 <= len(goals) <= 3
    for b in hall.bays:
        assert pl[f'park_{b.id}'].pose == b.parked
    east = pl['goal_east']
    assert east.pose == pytest.approx((4.3, 0.0, -math.pi / 2), abs=1e-4)   # inner lane of the east half circle
    cross = pl['goal_cross']
    assert cross.pose == pytest.approx((1.2, 0.0, math.pi / 2))
    assert cross.lane == 'cross/F0' and cross.s_lane == pytest.approx(2.0 - 0.9)
    # Absolute poses and lateral offsets (left of the travel direction).
    d = hall_dict()
    d['places'] += [{'name': 'here', 'x': 1.0, 'y': -0.5, 'yaw_deg': 45.0},
                    {'name': 'left', 'road': 'loop', 'lane': 'backward', 's': 1.0, 'offset': 0.1}]
    pl = {p.name: p for p in build(d).places}
    assert pl['here'].pose == pytest.approx((1.0, -0.5, math.pi / 4)) and pl['here'].lane is None
    assert pl['left'].pose == pytest.approx((-1.5, -1.9, math.pi))   # backward lane y = -1.8, left of -x is -y


@pytest.mark.parametrize('place, message', [
    ({'name': 'p', 'road': 'loop', 'lane': 'forward', 's': 30.0}, 'outside the lanes of road loop'),
    ({'name': 'p', 'road': 'cross', 'lane': 'forward', 's': 0.5}, 'outside the lanes of road cross'),
    ({'name': 'p', 'road': 'loop', 'lane': 'forward', 's': 1.0, 'offset': 0.3}, 'leaves the lane'),
    ({'name': 'p', 'road': 'loop', 'lane': 'up', 's': 1.0}, 'forward or backward'),
    ({'name': 'p', 'bay': 'Z9'}, 'no bay'),
    ({'name': 'start', 'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0}, 'appears twice'),
    ({'name': 'p'}, 'give road'),
])
def test_bad_places(place, message):
    d = hall_dict()
    d['places'].append(place)
    with pytest.raises(CourseError, match=message):
        build(d)


def test_markers_from_start(hall):
    """From start, two markers at least 0.5 m apart are in view within 1.0 to 1.5 m."""
    c = load_course(HALL)
    start = next(p for p in hall.places if p.name == 'start').pose
    seen = geo.visible_markers(c, *start)
    near = [(i, d) for i, d in seen if 1.0 <= d <= 1.5]
    assert len(near) >= 2, seen
    assert geo.localisable(c, near)
    assert len({m.id for m in c.markers}) == len(c.markers) and len(c.markers) >= 10


def test_sim_start():
    assert load_course(HALL).sim_start == 'start'
    d = hall_dict()
    del d['sim']['start']
    assert parse_course(d).sim_start is None
    for value, message in (('nowhere', 'is not one of the places'), (5, 'expected a place name')):
        d = hall_dict()
        d['sim']['start'] = value
        with pytest.raises(CourseError, match=message):
            parse_course(d)
    with open(DEMO) as f:
        d = yaml.safe_load(f)
    d['sim']['start'] = 'start'
    with pytest.raises(CourseError, match='unknown keys'):
        parse_course(d)


def test_check_places(hall):
    """The places of the simulation check see what hall.yaml says they see, also 5 cm and 4 deg off."""
    c = load_course(HALL)
    pl = {p.name: p.pose for p in hall.places}
    for name, ids in (('check_blind', []), ('check_one_a', [18]), ('check_one_b', [4])):
        x, y, yaw = pl[name]
        for dd in (-0.05, 0.0, 0.05):
            for dyaw in (-4.0, 0.0, 4.0):
                h = yaw + math.radians(dyaw)
                seen = geo.visible_markers(c, x + dd * math.cos(h), y + dd * math.sin(h), h)
                assert [i for i, _ in seen] == ids, (name, dd, dyaw, seen)
    # stop_J2: on the lane of J2's stop line, at most 0.8 m before its middle.
    stop = next(s for s in hall.stop_lines if s.junction == 'J2')
    x, y, yaw = pl['stop_J2']
    sx, sy, _ = geo.chain_at(hall.piece(stop.lane).segs, stop.s_lane)
    ahead = (sx - x) * math.cos(yaw) + (sy - y) * math.sin(yaw)
    assert 0.3 <= ahead <= 0.8


def test_marker_on_road_refused():
    d = hall_dict()
    d['markers']['list'][0].update(x=-1.0, y=-2.2)
    with pytest.raises(CourseError, match='marker 1: .* on or next to lane loop/F0'):
        build(d)


def test_marker_plate():
    """Plate = black square plus 2 cells of white margin all round; all of it stays off the road."""
    from course_map.course import marker_cells, marker_plate_m
    c = load_course(HALL)
    assert marker_cells('DICT_APRILTAG_36h11') == 8 and marker_cells('DICT_4X4_50') == 6
    assert marker_plate_m(c) == pytest.approx(0.30)      # 0.20 m square, 0.05 m margin
    # 0.12 m beyond the road surface (outer edge y = -2.41): the centre is far
    # enough; along the edge the plate is too, across it the plate reaches over.
    d = hall_dict()
    d['markers']['list'][0].update(x=-0.95, y=-2.53, facing_deg=90.0)
    build(d)
    d['markers']['list'][0].update(facing_deg=0.0)
    with pytest.raises(CourseError, match=r'marker 1: its plate \(0.300 m wide\) reaches over lane'):
        build(d)


@pytest.mark.parametrize('mutate, message', [
    (lambda d: d.update(format=3), 'format must be one of'),
    (lambda d: d.update(lanes=[]), 'unknown keys'),
    (lambda d: d.pop('roads'), 'format 2 needs roads'),
    (lambda d: d['roads'][0]['pieces'][0].update(kind='spiral'), r'road loop.pieces\[0\]: kind must be'),
    (lambda d: d['roads'][0]['pieces'][1].update(angle_deg=0.0), 'non-zero'),
    (lambda d: d['roads'][0]['pieces'][0].update(length_m=4.9), r'road loop: closed, but its end is 100.0 mm'),
    (lambda d: d['roads'][1].update(id='loop'), 'road loop: id appears twice'),
    (lambda d: d['roads'][1].update(id='1x'), 'not a valid id'),
    (lambda d: d['junctions'][0].update(through='nope'), r'junction J1.through: no road'),
    (lambda d: d['junctions'][1].update(side_end='start'), 'the start of road cross is in more than one'),
    (lambda d: d['roads'][1]['start'].update(yaw_deg=89.5), r'junction J1: side road cross meets loop at 89.5'),
    (lambda d: d['roads'][1]['start'].update(x=2.0), r'junction J1: too close to the ends of loop.pieces\[0\]'),
    (lambda d: d['roads'][1]['start'].update(y=-1.9), r'junction J1: the start of side road cross is not on'),
    (lambda d: (d['roads'][1]['start'].update(x=3.5, y=-1.732050808), d['roads'][1]['start'].update(yaw_deg=120)),
     'on an arc piece'),
    (lambda d: d['style'].update(colour='red') if 'style' in d else d.update(style={'edge_colour': 'pink'}),
     'unknown colour'),
    (lambda d: d['sim']['hall']['objects'][0].update(kind='tree'), 'pillar or crate'),
    (lambda d: d['sim']['hall'].update(rooms=1), 'unknown keys'),
    (lambda d: d['parking'][0].update(road='nope'), 'parking P.road: no road'),
])
def test_bad_course(mutate, message):
    d = hall_dict()
    mutate(d)
    with pytest.raises(CourseError, match=message):
        build(d)


def test_format1_still_loads(tmp_path):
    c = load_course(DEMO)
    assert c.format == 1 and c.roads == [] and c.hall is None
    out = gen.generate(DEMO, str(tmp_path))
    assert 'lane_map' not in out and 'preview' not in out
    d = yaml.safe_load(open(DEMO))
    d['roads'] = []
    with pytest.raises(CourseError, match='unknown keys'):
        parse_course(d)                          # format 1 knows no roads


# ---------------------------------------------------------------------------
# Lane map
# ---------------------------------------------------------------------------

def test_lane_map_needs_no_opencv_or_numpy(tmp_path, monkeypatch):
    """The rover makes the lane map: no cv2, no numpy."""
    monkeypatch.setitem(sys.modules, 'cv2', None)
    monkeypatch.setitem(sys.modules, 'numpy', None)
    importlib.reload(gen)
    try:
        out = gen.generate(HALL, str(tmp_path))
        assert os.path.exists(out['lane_map']) and 'world' not in out and 'preview' not in out
    finally:
        monkeypatch.undo()
        importlib.reload(gen)


def test_lane_map_content(tmp_path):
    out = gen.generate(HALL, str(tmp_path))
    m = json.load(open(out['lane_map']))
    assert m['frame_id'] == 'course' and m['course'] == 'hall'
    kinds = [p['kind'] for p in m['pieces']]
    assert kinds.count('lane') == 12 and kinds.count('connector') == 8
    ids = {p['id'] for p in m['pieces']}
    for p in m['pieces']:
        assert set(p['successors']) <= ids and set(p['predecessors']) <= ids
        assert p['width'] == W
        pts = p['centre']
        gaps = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
        assert max(gaps) <= geo.SAMPLE_M + 1e-4
        assert sum(gaps) == pytest.approx(p['length'], abs=1e-3)
        # Chord error against the analytic arc: midpoints of the chords within 1 mm.
        for s in p['segments']:
            if s['type'] == 'arc':
                k = s['curvature']
                x, y, h = s['start']
                cx, cy = x - math.sin(h) / k, y + math.cos(h) / k
                for a, b in zip(pts, pts[1:]):
                    mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
                    if abs(math.hypot(a[0] - cx, a[1] - cy) - 1 / abs(k)) < 2e-4:
                        assert abs(math.hypot(mx - cx, my - cy) - 1 / abs(k)) <= 0.001
    for ln in m['lines']:
        assert ln['colour'] in ('white', 'yellow', 'red') and ln['width'] > 0 and len(ln['points']) >= 2
        assert max(math.dist(a, b) for a, b in zip(ln['points'], ln['points'][1:])) <= geo.SAMPLE_M + 1e-4
    centre = [ln for ln in m['lines'] if ln['type'] == 'centre']
    assert all(0.19 <= ln['length'] <= 0.21 for ln in centre if ln['owner'] == 'loop')   # each dash its own piece
    assert len(m['stop_lines']) == 2 and all(s['lane'] in ids for s in m['stop_lines'])
    assert len(m['bays']) == 5 and all(len(b['polygon']) == 4 for b in m['bays'])
    assert {p['name'] for p in m['places']} >= {'start', 'park_A1'}
    assert len(m['markers']['list']) == len(load_course(HALL).markers)
    assert len(m['hall']['objects']) == len(load_course(HALL).hall.objects)


def test_lane_map_deterministic(tmp_path):
    a = gen.generate(HALL, str(tmp_path / 'a'))
    b = gen.generate(HALL, str(tmp_path / 'b'))
    assert open(a['lane_map'], 'rb').read() == open(b['lane_map'], 'rb').read()


# ---------------------------------------------------------------------------
# Hall world, textures, preview (OpenCV)
# ---------------------------------------------------------------------------

def _floor(out):
    import cv2
    img = cv2.imread(str(out / 'floor.png'), cv2.IMREAD_COLOR)
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


def test_texture_against_lane_map(generated, hall):
    from course_map import hall as hallmod
    out, files = generated
    img = _floor(out).astype(int)
    grid = hallmod.FloorGrid(load_course(HALL).hall)
    assert img.shape[:2] == (grid.h, grid.w)
    assert grid.ppm_x == pytest.approx(250.0, rel=1e-3) and grid.ppm_y == pytest.approx(250.0, rel=1e-3)
    # Every sampled point of every painted line (away from its ends) has the line's colour.
    n = 0
    for p in hall.paint:
        L = geo.chain_length(p.segs)
        t = 0.01
        while t <= L - 0.01 + 1e-9:
            x, y, _ = geo.chain_at(p.segs, t)
            r, c = grid.pixel(x, y)
            assert max(abs(img[r, c] - p.rgb)) <= 8, (p.id, t, img[r, c].tolist(), p.rgb)
            n += 1
            t += 0.01
    assert n > 5000
    # Lane centres away from stop lines are floor: grey, darker than any paint.
    stops = [geo.sample(p.segs) for p in hall.paint if p.type == 'stop']
    m = 0
    for p in hall.pieces:
        if p.kind != 'lane':
            continue
        for x, y, _ in geo.sample(p.segs, 0.05):
            if any(math.hypot(x - sx, y - sy) < 0.1 for pts in stops for sx, sy, _ in pts):
                continue
            r, c = grid.pixel(x, y)
            px = img[r, c]
            assert px.max() - px.min() <= 12 and px.max() <= 160, (p.id, x, y, px.tolist())
            m += 1
    assert m > 500
    # White at least twice the floor's luminance.
    floor = img[(img.max(-1) - img.min(-1) <= 12) & (img.max(-1) <= 160)]
    white = load_course(HALL).style.edge_colour
    assert hallmod.luminance(white) >= 2.0 * hallmod.luminance(floor.mean(0))
    luma = lambda c: 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]   # noqa: E731
    assert luma(white) >= 2.0 * luma(floor.mean(0))


def test_world_sdf(generated):
    out, files = generated
    root = ET.parse(files['world']).getroot()
    shell = ET.parse(SHELL).getroot().find('world')
    world = root.find('world')
    assert world.get('name') == 'warehouse' == shell.get('name')
    assert world.find('.//include') is None
    plugins = lambda w: sorted((p.get('filename'), p.get('name')) for p in w.findall('plugin'))   # noqa: E731
    assert plugins(world) == plugins(shell)
    for tag in ('physics', 'spherical_coordinates', 'light'):
        assert len(world.findall(tag)) == len(shell.findall(tag)) >= 1
    assert all(lt.find('cast_shadows').text == 'false' for lt in world.findall('light'))
    models = {m.get('name'): m for m in world.findall('model')}
    hall_m = models['course_hall']
    cols = {c.get('name'): c for c in hall_m.iter('collision')}
    assert cols['floor_collision'].find('geometry/plane') is not None
    for w in ('south', 'east', 'north', 'west'):
        assert cols[f'wall_{w}_collision'].find('geometry/box') is not None
    # SDFormat wants unique names among a link's children.
    for link in world.iter('link'):
        names = [e.get('name') for e in link if e.get('name')]
        assert len(names) == len(set(names))
    c = load_course(HALL)
    for o in c.hall.objects:
        assert models[f'course_object_{o.id}'].find('link/collision/geometry/box') is not None
    assert sum(n.startswith('course_marker_') for n in models) == len(c.markers)
    x, y, z, _, _, yaw = map(float, hall_m.find('pose').text.split())
    assert (x, y, yaw) == pytest.approx((c.sim_world_pose.x, c.sim_world_pose.y, c.sim_world_pose.yaw), abs=1e-6)
    # Everything the world refers to is beside it.
    for el in list(world.iter('uri')) + list(world.iter('albedo_map')):
        assert os.path.isfile(os.path.join(os.path.dirname(files['world']), el.text)), el.text


def test_meshes_cover_hall(generated):
    out, _ = generated
    h = load_course(HALL).hall
    vs = [tuple(map(float, ln.split()[1:])) for ln in open(out / 'floor.obj') if ln.startswith('v ')]
    assert sorted({v[0] for v in vs}) == [h.x_min, h.x_max] and sorted({v[1] for v in vs}) == [h.y_min, h.y_max]
    for name in ('south', 'east', 'north', 'west'):
        lines = open(out / f'wall_{name}.obj').read().split('\n')
        assert sum(ln.startswith('f ') for ln in lines) == 1 and sum(ln.startswith('vt ') for ln in lines) == 4


def test_generated_files_deterministic(generated, tmp_path):
    out, files = generated
    again = gen.generate(HALL, str(tmp_path), SHELL)
    names = sorted(os.listdir(out))
    assert names == sorted(os.listdir(tmp_path))
    for n in names:
        if n.endswith('.yaml'):
            continue     # the header names the absolute course path, same here, but keep it out of the bytes check
        assert open(out / n, 'rb').read() == open(tmp_path / n, 'rb').read(), n
    assert set(again) == set(files)


def test_preview(generated):
    import cv2
    out, files = generated
    img = cv2.imread(files['preview'])
    assert 1500 <= img.shape[1] <= 1700 and img.shape[0] > 900


def test_course_gen_cli(tmp_path):
    exe = os.path.join(PKG, 'scripts', 'course_gen')
    env = dict(os.environ, PYTHONPATH=PKG + os.pathsep + os.environ.get('PYTHONPATH', ''))
    r = subprocess.run([sys.executable, exe, HALL, '--out-dir', str(tmp_path / 'o')], env=env,
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert 'lane_map:' in r.stdout and os.path.exists(tmp_path / 'o' / 'lane_map.json')
    bad = tmp_path / 'bad.yaml'
    d = hall_dict()
    d['junctions'][0]['through'] = 'nope'
    bad.write_text(yaml.safe_dump(d))
    r = subprocess.run([sys.executable, exe, str(bad), '--out-dir', str(tmp_path / 'b')], env=env,
                       capture_output=True, text=True)
    assert r.returncode == 1 and 'junction J1.through: no road' in r.stderr
