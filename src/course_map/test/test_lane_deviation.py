"""course_map.lane_deviation: which lane a pose is on, the sideways offset and the section type."""

import math
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
HALL = os.path.join(HERE, '..', 'config', 'courses', 'hall.yaml')

from course_map import geometry as geo  # noqa: E402
from course_map import lane_deviation as ld  # noqa: E402
from course_map.course import load_course  # noqa: E402


@pytest.fixture(scope='module')
def model():
    return ld.LaneModel(geo.lane_map(geo.build(load_course(HALL))))


def test_on_centre_line_straight(model):
    r = model.locate(-1.0, -2.2, 0.0)
    assert r['piece'] == 'loop/F0' and r['section'] == 'straight'
    assert r['offset'] == pytest.approx(0.0, abs=1e-6)


def test_offset_sign_left_positive(model):
    assert model.locate(-1.0, -2.15, 0.0)['offset'] == pytest.approx(0.05, abs=1e-6)    # left of +x is +y
    assert model.locate(-1.0, -2.27, 0.0)['offset'] == pytest.approx(-0.07, abs=1e-6)


def test_opposite_lane_not_taken_for_this_one(model):
    """Heading back along F0's centre line: the vehicle is 0.4 m off the lane it heads along."""
    r = model.locate(-1.0, -2.2, math.pi)
    assert r['piece'] == 'loop/B0' and r['offset'] == pytest.approx(0.4, abs=1e-6)


def test_curve(model):
    # loop/F2 turns round the east end (centre (2.5, 0) ... lane arc from (1.9... see lane map); a point on the arc
    f2 = next(p for p in model.pieces if p.id == 'loop/F4')
    k = max(range(len(f2.pts)), key=lambda i: f2.curvature[min(i, len(f2.curvature) - 1)])
    x, y = f2.pts[k]
    r = model.locate(x, y, f2.heading[min(k, len(f2.heading) - 1)])
    assert r['section'] == 'curve' and r['piece'] == 'loop/F4'


def test_junction_connector(model):
    c = next(p for p in model.pieces if p.id == 'J1/through_left')
    x, y = c.pts[len(c.pts) // 2]
    r = model.locate(x, y, c.heading[len(c.heading) // 2])
    assert r['piece'] == 'J1/through_left' and r['section'] == 'junction'


def test_summarise_and_percentile():
    s = ld.summarise({'straight': [0.0, -0.1, 0.1, 0.2], 'curve': []})
    assert s['straight']['n'] == 4 and s['straight']['max'] == pytest.approx(0.2)
    assert s['straight']['mean'] == pytest.approx(0.1)
    assert ld.percentile([1, 2, 3, 4, 5], 0.95) == pytest.approx(4.8)
    assert s['curve']['n'] == 0
