"""The semantic map: the course as outlines (course_map.semantic_map) and the
parameters course_localizer reads them from."""

import importlib
import math
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
HALL = os.path.join(PKG, 'config', 'courses', 'hall.yaml')
DEMO = os.path.join(HERE, 'fixtures', 'demo.yaml')   # format 1: markers only

from course_map import generate as gen  # noqa: E402
from course_map import geometry as geo  # noqa: E402
from course_map import semantic_map as sm  # noqa: E402
from course_map.course import load_course, marker_plate_m  # noqa: E402

TOL = sm.THIN_TOL_M


@pytest.fixture(scope='module')
def hall():
    c = load_course(HALL)
    lay = geo.build(c)
    lm = geo.lane_map(lay)
    return c, lm, sm.course_outlines(c, lay)


def of(outlines, kind):
    return [o for o in outlines if o.kind == kind]


def dist_to_polyline(p, pts):
    return min(sm._seg_dist(p, a, b) for a, b in zip(pts, pts[1:]))


# ---------------------------------------------------------------------------
# Thinning
# ---------------------------------------------------------------------------

def test_thin_keeps_ends_and_drops_points_on_a_straight_line():
    pts = [(0.02 * k, 0.0) for k in range(51)]
    assert sm.thin(pts) == [(0.0, 0.0), (1.0, 0.0)]
    assert sm.thin(pts[:2]) == pts[:2]


def test_thin_keeps_corners_and_closed_outlines():
    square = [(0, 0), (0.5, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
    out = sm.thin(square)
    assert out == [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]


def test_thin_keeps_what_is_beyond_the_tolerance():
    pts = [(0.0, 0.0), (0.5, 0.004), (1.0, 0.0)]       # 4 mm off: dropped
    assert len(sm.thin(pts)) == 2
    pts = [(0.0, 0.0), (0.5, 0.006), (1.0, 0.0)]       # 6 mm off: kept
    assert len(sm.thin(pts)) == 3


def test_thinning_error_is_at_most_5_mm_against_the_lane_map(hall):
    _, lm, outlines = hall
    originals = [ln['points'] for ln in lm['lines']] + [p['centre'] for p in lm['pieces']]
    thinned = of(outlines, 'line') + of(outlines, 'stop_line') + of(outlines, 'lane_centre') \
        + of(outlines, 'junction_path')
    # Same order inside each kind as in the lane map.
    by_kind = {k: iter(of(outlines, k)) for k in ('line', 'stop_line', 'lane_centre', 'junction_path')}
    pairs = []
    for ln in lm['lines']:
        pairs.append((ln['points'], next(by_kind[sm.LINE_KINDS[ln['type']]])))
    for p in lm['pieces']:
        pairs.append((p['centre'], next(by_kind['lane_centre' if p['kind'] == 'lane' else 'junction_path'])))
    assert len(pairs) == len(thinned) == len(originals)
    worst = 0.0
    before = after = 0
    for orig, o in pairs:
        orig = [tuple(p) for p in orig]
        assert o.points[0] == orig[0] and o.points[-1] == orig[-1]
        assert set(o.points) <= set(orig)
        for p in orig:
            worst = max(worst, dist_to_polyline(p, o.points))
        before += len(orig)
        after += len(o.points)
    assert worst <= TOL + 1e-12
    assert after < before / 5          # 0.02 m sampling, mostly straight
    print(f'thinning: {before} -> {after} points, worst error {worst * 1000:.2f} mm')


# ---------------------------------------------------------------------------
# The hall course
# ---------------------------------------------------------------------------

def test_every_kind_for_the_hall(hall):
    c, lm, outlines = hall
    assert [k for k in sm.KINDS if of(outlines, k)] == list(sm.KINDS)
    # In drawing order.
    order = [sm.KINDS.index(o.kind) for o in outlines]
    assert order == sorted(order)
    assert len(of(outlines, 'floor')) == 1
    assert len(of(outlines, 'obstacle')) == len(c.hall.objects)
    assert len(of(outlines, 'bay')) == len(lm['bays'])
    assert len(of(outlines, 'line')) == sum(ln['type'] != 'stop' for ln in lm['lines'])
    assert len(of(outlines, 'stop_line')) == sum(ln['type'] == 'stop' for ln in lm['lines']) == 2
    assert len(of(outlines, 'lane_centre')) == sum(p['kind'] == 'lane' for p in lm['pieces'])
    assert len(of(outlines, 'junction_path')) == sum(p['kind'] == 'connector' for p in lm['pieces'])
    assert len(of(outlines, 'marker')) == len(c.markers)
    assert len(of(outlines, 'place')) == len(c.places)
    assert all(len(o.points) >= 2 for o in outlines)
    n, pts = len(outlines), sum(len(o.points) for o in outlines)
    # About 160 outlines and 700 points (measured: 163 and 716).
    assert 140 <= n <= 190 and 600 <= pts <= 800, (n, pts)


def test_areas_are_closed(hall):
    c, lm, outlines = hall
    for o in of(outlines, 'floor') + of(outlines, 'obstacle') + of(outlines, 'bay'):
        assert o.closed and len(o.points) == 5, (o.kind, o.label)
    for o in of(outlines, 'marker') + of(outlines, 'place'):
        assert not o.closed and len(o.points) == 2
    (floor,) = of(outlines, 'floor')
    h = c.hall
    assert floor.label == c.name == 'hall'
    assert {p[0] for p in floor.points} == {h.x_min, h.x_max}
    assert {p[1] for p in floor.points} == {h.y_min, h.y_max}
    bays = {b['id']: b for b in lm['bays']}
    for o in of(outlines, 'bay'):
        assert o.points[:4] == [tuple(p) for p in bays[o.label]['polygon']]
    objs = {ob['id']: ob for ob in lm['hall']['objects']}
    for o in of(outlines, 'obstacle'):
        assert o.points[:4] == [tuple(p) for p in objs[o.label]['polygon']]


def test_lines_keep_their_paint(hall):
    c, lm, outlines = hall
    painted = [ln for ln in lm['lines'] if ln['type'] != 'stop']
    for ln, o in zip(painted, of(outlines, 'line')):
        r, g, b = ln['rgb']
        assert o.rgb == (r << 16) | (g << 8) | b
        assert o.width == ln['width'] > 0
        assert o.label == ''
    st = c.style
    for o in of(outlines, 'stop_line'):
        r, g, b = st.stop_colour
        assert o.rgb == (r << 16) | (g << 8) | b
        assert o.width == pytest.approx(st.stop_width_m)
    # Every dash its own outline: the loop's centre line alone has dozens.
    assert sum(1 for ln in painted if ln['type'] == 'centre') > 30


def test_labels(hall):
    c, lm, outlines = hall
    assert [o.label for o in of(outlines, 'lane_centre')] == [p['id'] for p in lm['pieces'] if p['kind'] == 'lane']
    assert [o.label for o in of(outlines, 'junction_path')] == \
        [p['id'] for p in lm['pieces'] if p['kind'] == 'connector']
    assert [o.label for o in of(outlines, 'bay')] == [b['id'] for b in lm['bays']]
    assert [o.label for o in of(outlines, 'obstacle')] == [ob.id for ob in c.hall.objects]
    assert [o.label for o in of(outlines, 'marker')] == [str(m.id) for m in sorted(c.markers, key=lambda m: m.id)]
    assert [o.label for o in of(outlines, 'place')] == [p.name for p in c.places]


def test_marker_plate_is_centred_and_as_wide_as_the_plate(hall):
    c, _, outlines = hall
    plate = marker_plate_m(c)
    assert plate == pytest.approx(0.2 * (1 + 4 / 8))   # AprilTag 36h11: 8 cells, 2 cells margin each side
    by_id = {str(m.id): m for m in c.markers}
    for o in of(outlines, 'marker'):
        m = by_id[o.label]
        (ax, ay), (bx, by) = o.points
        assert ((ax + bx) / 2, (ay + by) / 2) == pytest.approx((m.x, m.y), abs=1e-4)
        assert math.hypot(bx - ax, by - ay) == pytest.approx(plate, abs=1e-6)
        # Across the facing direction (the plate stands across it).
        assert (bx - ax) * math.cos(m.facing) + (by - ay) * math.sin(m.facing) == pytest.approx(0.0, abs=1e-5)


def test_place_tick_is_0_25_m_along_its_yaw(hall):
    _, lm, outlines = hall
    for p, o in zip(lm['places'], of(outlines, 'place')):
        (x0, y0), (x1, y1) = o.points
        assert (x0, y0) == (p['x'], p['y'])
        assert math.hypot(x1 - x0, y1 - y0) == pytest.approx(sm.PLACE_TICK_M)
        assert math.atan2(y1 - y0, x1 - x0) == pytest.approx(geo.wrap(p['yaw']), abs=1e-9)


def test_unpainted_kinds_have_a_colour_and_a_width(hall):
    _, _, outlines = hall
    for o in outlines:
        assert 0 <= o.rgb <= 0xFFFFFF
        assert o.width > 0          # RViz draws no line of width 0
        if o.kind in sm.UNPAINTED_STYLE:
            assert (o.rgb, o.width) == sm.UNPAINTED_STYLE[o.kind]


# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------

def test_params_hold_every_outline(hall):
    _, _, outlines = hall
    p = sm.semantic_map_params(outlines)
    n = len(outlines)
    assert all(len(p[k]) == n for k in ('semantic_kinds', 'semantic_labels', 'semantic_rgb', 'semantic_widths',
                                         'semantic_point_counts'))
    assert sum(p['semantic_point_counts']) * 2 == len(p['semantic_xy'])
    # One type per list (the ROS parameter parser refuses mixed lists).
    assert all(isinstance(v, str) for v in p['semantic_labels'])
    assert all(isinstance(v, int) and not isinstance(v, bool) for v in p['semantic_rgb'] + p['semantic_point_counts'])
    assert all(isinstance(v, float) for v in p['semantic_widths'] + p['semantic_xy'])
    # Back from the flat arrays: the same outlines.
    it = iter(p['semantic_xy'])
    for i, o in enumerate(outlines):
        pts = [(next(it), next(it)) for _ in range(p['semantic_point_counts'][i])]
        assert (p['semantic_kinds'][i], p['semantic_labels'][i], p['semantic_rgb'][i], p['semantic_widths'][i],
                pts) == (o.kind, o.label, o.rgb, o.width, o.points)


def test_params_file_keeps_number_labels_strings(tmp_path):
    out = gen.generate(HALL, str(tmp_path))
    text = open(out['localizer_params'], encoding='utf-8').read()
    assert '"17"' in text
    loc = yaml.safe_load(text)['/**']['ros__parameters']
    assert all(isinstance(v, str) for v in loc['semantic_labels'])
    assert '17' in loc['semantic_labels'] and '' in loc['semantic_labels']
    assert all(isinstance(v, float) for v in loc['semantic_xy'] + loc['semantic_widths'])
    assert len(loc['semantic_kinds']) == len(sm.course_outlines(load_course(HALL), geo.build(load_course(HALL))))
    # The marker positions are still there for the localiser.
    assert loc['marker_ids'] == sorted(m.id for m in load_course(HALL).markers)


def test_format1_course_gives_its_markers(tmp_path):
    c = load_course(DEMO)
    outlines = sm.course_outlines(c)
    assert [o.kind for o in outlines] == ['marker'] * len(c.markers)
    plate = marker_plate_m(c)
    for o, m in zip(outlines, sorted(c.markers, key=lambda m: m.id)):
        assert o.label == str(m.id)
        (ax, ay), (bx, by) = o.points
        assert ((ax + bx) / 2, (ay + by) / 2) == pytest.approx((m.x, m.y))
        assert math.hypot(bx - ax, by - ay) == pytest.approx(plate)
    out = gen.generate(DEMO, str(tmp_path))
    loc = yaml.safe_load(open(out['localizer_params']))['/**']['ros__parameters']
    assert loc['semantic_kinds'] == ['marker'] * len(c.markers)
    assert loc['semantic_point_counts'] == [2] * len(c.markers)


def test_no_outlines_no_parameters():
    assert sm.semantic_map_params([]) == {}
    # And so no empty list in the file (the ROS parameter parser refuses it).
    text = gen.ros_params_yaml('/**', sm.semantic_map_params([]))
    assert '[]' not in text


def test_outline_with_one_point_is_refused():
    with pytest.raises(ValueError, match='at least 2'):
        sm.semantic_map_params([sm.Outline('line', '', 0xFFFFFF, 0.02, [(0.0, 0.0)])])


def test_semantic_map_needs_no_opencv_or_numpy(monkeypatch):
    """The rover makes the semantic map: no cv2, no numpy."""
    monkeypatch.setitem(sys.modules, 'cv2', None)
    monkeypatch.setitem(sys.modules, 'numpy', None)
    importlib.reload(sm)
    try:
        c = load_course(HALL)
        assert len(sm.course_outlines(c, geo.build(c))) > 100
    finally:
        monkeypatch.undo()
        importlib.reload(sm)
