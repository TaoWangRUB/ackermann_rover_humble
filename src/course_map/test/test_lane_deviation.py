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


def test_stop_error_along_and_across_the_goal_heading():
    # Goal heading +y (90 deg): 3 cm past it and 2 cm to its left (-x), heading 5 deg more.
    along, across, dyaw = ld.stop_error(1.2 - 0.02, 0.03, math.radians(95.0), 1.2, 0.0, math.radians(90.0))
    assert along == pytest.approx(0.03, abs=1e-9)
    assert across == pytest.approx(0.02, abs=1e-9)
    assert math.degrees(dyaw) == pytest.approx(5.0, abs=1e-9)
    # Short of the goal and to its right; the heading difference wraps.
    along, across, dyaw = ld.stop_error(-1.0, 2.25, math.radians(-178.0), -0.95, 2.2, math.radians(180.0))
    assert along == pytest.approx(0.05, abs=1e-9)     # heading -x: x smaller is past
    assert across == pytest.approx(-0.05, abs=1e-9)   # +y is right of -x
    assert math.degrees(dyaw) == pytest.approx(2.0, abs=1e-9)


def test_compose_and_to_frame_are_inverse():
    frame = (1.5, -1.0, math.radians(20.0))
    pose = (0.4, 0.3, math.radians(-30.0))
    x, y, yaw = ld.compose(frame, pose)
    back = ld.to_frame(frame, x, y, yaw)
    assert back == pytest.approx(pose, abs=1e-12)


def test_link_offset_moves_the_measured_point():
    # A link 0.1 m ahead of the model frame: with the model at (2, 1) heading +y it is at (2, 1.1).
    x, y, yaw = ld.compose((2.0, 1.0, math.pi / 2), (0.1, 0.0, 0.0))
    assert (x, y) == pytest.approx((2.0, 1.1), abs=1e-12)
    assert yaw == pytest.approx(math.pi / 2)
    # Zero offset: the model pose itself.
    assert ld.compose((2.0, 1.0, 0.3), (0.0, 0.0, 0.0)) == pytest.approx((2.0, 1.0, 0.3))
