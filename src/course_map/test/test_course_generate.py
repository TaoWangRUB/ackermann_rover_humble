"""Course file and generator: settings, localiser parameters, simulation world."""

import importlib
import math
import os
import re
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO = os.path.join(HERE, 'fixtures', 'demo.yaml')  # format 1: markers added to the warehouse world

from course_map import course as course_mod  # noqa: E402
from course_map import generate as gen  # noqa: E402
from course_map.course import CourseError, load_course, parse_course  # noqa: E402


def minimal(**over):
    d = {
        'format': 1, 'name': 't', 'frame_id': 'course',
        'sim': {'world_pose': {'x': 1.0, 'y': -2.0, 'yaw_deg': 90.0}},
        'markers': {'dictionary': 'DICT_APRILTAG_36h11', 'size_m': 0.2, 'max_range_m': 1.5,
                    'list': [{'id': 3, 'x': 1.0, 'y': 0.0, 'z': 0.3, 'facing_deg': 180.0},
                             {'id': 1, 'x': 1.0, 'y': 1.0, 'z': 0.3, 'facing_deg': 180.0}]},
    }
    d.update(over)
    return d


def test_demo_course_loads():
    c = load_course(DEMO)
    assert c.frame_id == 'course'
    assert len(c.markers) >= 2
    # The demo puts the course frame away from the world origin on purpose.
    p = c.sim_world_pose
    assert p is not None and p.x != 0.0 and p.y != 0.0 and p.yaw != 0.0


def test_rtabmap_params():
    c = parse_course(minimal())
    p = gen.rtabmap_params(c)
    assert p['RGBD/MarkerDetection'] == 'true'
    assert p['Marker/Dictionary'] == '20'  # RTAB-Map's number for DICT_APRILTAG_36h11
    assert float(p['Marker/Length']) == 0.2
    assert float(p['Marker/MaxRange']) == 1.5
    assert p['Marker/VarianceOrientationIgnored'] == 'true'
    assert p['Marker/CornerRefinementMethod'] == '0'
    # Landmarks stay in RTAB-Map's graph (its default): ignoring them makes
    # them vanish from /labels at every re-optimisation.
    assert 'Optimizer/LandmarksIgnored' not in p
    assert all(isinstance(v, str) for v in p.values())
    # RTAB-Map's priors would shift its map frame; the course never sets them.
    assert 'Marker/Priors' not in p and 'Optimizer/PriorsIgnored' not in p


def test_dictionary_numbers_match_rtabmap():
    names = [n for n, _ in course_mod.DICTIONARIES]
    assert names.index('DICT_4X4_50') == 0
    assert names.index('DICT_ARUCO_ORIGINAL') == 16
    assert names.index('DICT_APRILTAG_36h11') == 20


def test_default_max_range_scales_with_size():
    d = minimal()
    del d['markers']['max_range_m']
    c = parse_course(d)
    assert c.max_range_m == pytest.approx(0.2 * course_mod.DEFAULT_RANGE_PER_SIZE)


def test_localizer_params_sorted_by_id():
    p = gen.localizer_params(parse_course(minimal()))
    assert p['marker_ids'] == [1, 3]
    assert p['marker_x'] == [1.0, 1.0]
    assert p['marker_y'] == [1.0, 0.0]
    assert p['course_frame'] == 'course'


def test_param_files_are_valid_ros_yaml(tmp_path):
    out = gen.generate(DEMO, str(tmp_path))
    rt = yaml.safe_load(open(out['rtabmap_params']))
    params = rt['/**']['ros__parameters']
    assert params['RGBD/MarkerDetection'] == 'true'
    assert isinstance(params['Marker/Length'], str)  # !!str keeps RTAB-Map's strings strings
    loc = yaml.safe_load(open(out['localizer_params']))['/**']['ros__parameters']
    c = load_course(DEMO)
    assert loc['marker_ids'] == sorted(m.id for m in c.markers)
    assert 'world' not in out


def test_settings_need_no_opencv(tmp_path, monkeypatch):
    """The rover generates the settings; it must not need cv2 for that."""
    monkeypatch.setitem(sys.modules, 'cv2', None)  # any "import cv2" now fails
    importlib.reload(gen)
    out = gen.generate(DEMO, str(tmp_path))
    assert os.path.exists(out['rtabmap_params']) and os.path.exists(out['localizer_params'])
    with pytest.raises(ImportError):
        gen.marker_bits('DICT_APRILTAG_36h11', 1)


@pytest.mark.parametrize('change, message', [
    ({'format': 2}, 'format'),
    ({'lanes': []}, 'lanes'),
    ({'colour': 'red'}, 'unknown keys'),
])
def test_bad_course_top_level(change, message):
    with pytest.raises(CourseError, match=message):
        parse_course(minimal(**change))


@pytest.mark.parametrize('marker, message', [
    ({'id': 0}, 'outside'),
    ({'id': 587}, 'outside'),     # DICT_APRILTAG_36h11 has ids 0..586
    ({'id': 1}, 'twice'),
    ({'id': 2, 'z': 0.05}, 'too low'),
    ({'id': 2, 'facing': 0}, 'unknown keys'),
])
def test_bad_markers(marker, message):
    d = minimal()
    m = dict(d['markers']['list'][0])
    m.update(marker)
    d['markers']['list'][0] = m
    with pytest.raises(CourseError, match=message):
        parse_course(d)


def test_bad_dictionary():
    d = minimal()
    d['markers']['dictionary'] = 'DICT_FOO'
    with pytest.raises(CourseError, match='dictionary'):
        parse_course(d)


def test_world_needs_sim_pose():
    d = minimal()
    del d['sim']
    with pytest.raises(ValueError, match='world_pose'):
        gen.marker_world_poses(parse_course(d))


def test_marker_world_poses():
    # Course frame at (1, -2) turned by 90 deg: course (1, 0) is world (1, -1),
    # facing 180 deg in the course is 270 deg in the world.
    poses = dict((p[0], p[1:]) for p in gen.marker_world_poses(parse_course(minimal())))
    x, y, z, f = poses[3]
    assert (x, y, z) == pytest.approx((1.0, -1.0, 0.3))
    assert math.atan2(math.sin(f), math.cos(f)) == pytest.approx(-math.pi / 2)


BASE = '<?xml version="1.0"?>\n<sdf version="1.9">\n  <world name="warehouse">\n  </world>\n</sdf>\n'


def test_sim_world():
    cv2 = pytest.importorskip('cv2')
    c = parse_course(minimal())
    w = gen.sim_world(c, BASE)
    assert '<world name="warehouse">' in w
    assert w.count('<model name="course_marker_') == 2
    assert w.rstrip().endswith('</sdf>')
    # One black box per black cell of the pattern (border included).
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    cells = d.markerSize + 2
    img = cv2.aruco.drawMarker(d, 3, cells) if hasattr(cv2.aruco, 'drawMarker') \
        else cv2.aruco.generateImageMarker(d, 3, cells)
    black = int((img == 0).sum())
    model3 = re.search(r'<model name="course_marker_3">.*?</model>', w).group(0)
    assert model3.count('<visual name="c') == black
    # White plate: two cells of margin around the black square (0.2 m, 8 cells).
    plate = re.search(r'<visual name="plate">.*?<size>([\d.]+) ([\d.]+) ([\d.]+)</size>', model3)
    assert float(plate.group(2)) == pytest.approx(0.2 * (1 + 4 / cells), abs=1e-4)
    # The pattern reads back as marker 3: rebuild the image from the boxes.
    bits = gen.marker_bits('DICT_APRILTAG_36h11', 3)
    assert [[not b for b in row] for row in bits] == [[v == 0 for v in row] for row in img.tolist()]


def test_generate_world(tmp_path):
    pytest.importorskip('cv2')
    base = tmp_path / 'base.sdf'
    base.write_text(BASE)
    out = gen.generate(DEMO, str(tmp_path / 'out'), str(base))
    assert open(out['world']).read().count('<model name="course_marker_') == len(load_course(DEMO).markers)


@pytest.mark.parametrize('args, expected', [
    ('-s -r /a/warehouse.sdf', '-s -r /tmp/c.sdf'),
    ('-r /a/b.world -v 4', '-r /tmp/c.sdf -v 4'),
    ('-s -r', '-s -r /tmp/c.sdf'),
])
def test_replace_world_arg(args, expected):
    assert gen.replace_world_arg(args, '/tmp/c.sdf') == expected


def test_two_worlds_refused():
    with pytest.raises(ValueError, match='more than one'):
        gen.replace_world_arg('a.sdf b.sdf', '/tmp/c.sdf')


def test_survey_error_test_setting():
    """course_marker_survey_error: '<sigma_m>[,<seed>]', each marker shifted by
    its own normal error, the same for the same seed, off when empty."""
    assert gen.parse_survey_error('') is None
    assert gen.parse_survey_error('  ') is None
    assert gen.parse_survey_error('0.03') == (0.03, 1)
    assert gen.parse_survey_error('0.03,7') == (0.03, 7)
    for bad in ('x', '0.03,7,1', '-0.1', ',3'):
        with pytest.raises(ValueError):
            gen.parse_survey_error(bad)
    c = parse_course(minimal(), 'test.yaml')
    p = gen.localizer_params(c)
    a = gen.survey_error(p, 0.03, 7)
    b = gen.survey_error(p, 0.03, 7)
    assert a == b
    assert gen.survey_error(p, 0.03, 8)['marker_x'] != a['marker_x']
    assert sorted(a['shifts']) == sorted(p['marker_ids'])
    for i, mid in enumerate(p['marker_ids']):
        dx, dy = a['shifts'][mid]
        assert a['marker_x'][i] == pytest.approx(p['marker_x'][i] + dx)
        assert a['marker_y'][i] == pytest.approx(p['marker_y'][i] + dy)
        assert abs(dx) < 0.03 * 5 and abs(dy) < 0.03 * 5
    # sigma 0 leaves the markers where they are; the input is not changed.
    z = gen.survey_error(p, 0.0, 7)
    assert z['marker_x'] == p['marker_x'] and z['marker_y'] == p['marker_y']
    # Over many markers the spread is about sigma.
    many = {'marker_ids': list(range(1, 2001)), 'marker_x': [0.0] * 2000, 'marker_y': [0.0] * 2000}
    s = gen.survey_error(many, 0.03, 3)
    rms = math.sqrt(sum(v * v for v in s['marker_x'] + s['marker_y']) / 4000)
    assert rms == pytest.approx(0.03, rel=0.1)
