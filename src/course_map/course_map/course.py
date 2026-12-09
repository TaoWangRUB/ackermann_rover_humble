"""Course file: load and check it.

A course is fixed to the hall and has its own frame (``course``). Format 1
holds the markers; ``lanes`` is reserved for a later format and refused now,
so that a file written for a later version is not half understood.

    format: 1
    name: demo
    frame_id: course
    sim:                      # optional, simulation only
      world_pose: {x: 1.0, y: -0.5, yaw_deg: 20.0}   # course frame in the Gazebo world
    markers:
      dictionary: DICT_APRILTAG_36h11   # OpenCV aruco name
      size_m: 0.20                      # side of the black square
      max_range_m: 2.0                  # optional, RTAB-Map Marker/MaxRange (default 10 x size_m)
      list:
        - {id: 1, x: 2.0, y: 0.0, z: 0.25, facing_deg: 180}

x, y, z: centre of the marker's printed face in the course frame (z = height
above the floor). facing_deg: direction the face looks at (yaw of its outward
normal) in the course frame; the face is vertical.

Format 2 is format 1 plus the road layout (roads, junctions, parking,
places), its paint style and, for the simulation, a hall:

    format: 2
    name: hall
    frame_id: course
    style: {lane_width_m: 0.40, ...}          # optional, see Style for all keys
    sim:
      world_pose: {x: 1.5, y: -1.0, yaw_deg: 20.0}
      start: start                             # optional: place the simulated rover starts at
      hall:                                    # optional: a generated hall world
        x_min: -5.9, x_max: 5.9, y_min: -3.45, y_max: 4.0   # inner wall faces
        seed: 7
        objects: [{id: pillar_1, kind: pillar, x: 0, y: 0, size: [0.3, 0.3, 2.0]}]
    markers: {...}                             # as format 1
    roads:
      - id: loop
        start: {x: -2.5, y: -2.0, yaw_deg: 0.0}
        closed: true
        pieces:
          - {kind: straight, length_m: 5.0}
          - {kind: arc, radius_m: 2.0, angle_deg: 180.0}     # left positive
    junctions:
      - {id: J1, through: loop, side: cross, side_end: start, corner_radius_m: 0.5}
    parking:
      - {id: A, road: loop, side: right, s: 15.0, kind: perpendicular, count: 3, width: 0.38, depth: 0.55}
    places:
      - {name: start, road: loop, lane: forward, s: 0.2}             # on a lane
      - {name: park_A1, bay: A1}                                     # in a bay
      - {name: corner, x: 1.0, y: 2.0, yaw_deg: 90.0}                # absolute

A road is a centre line (start pose, then straight and arc pieces) with one
lane per direction; right-hand traffic: the lane for travel along the centre
line ("forward") lies on its right. Stations s are measured along the centre
line, for both lanes (as OpenDRIVE's reference line). The geometry itself is
built and checked in course_map.geometry.

No ROS and no OpenCV here: this module also runs on the rover.
"""

import math
import re
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import yaml

FORMAT = 1
FORMATS = (1, 2)

# OpenCV aruco predefined dictionaries in the order of RTAB-Map's
# Marker/Dictionary (= cv::aruco::PREDEFINED_DICTIONARY_NAME): name -> number of ids.
DICTIONARIES = [
    ('DICT_4X4_50', 50), ('DICT_4X4_100', 100), ('DICT_4X4_250', 250), ('DICT_4X4_1000', 1000),
    ('DICT_5X5_50', 50), ('DICT_5X5_100', 100), ('DICT_5X5_250', 250), ('DICT_5X5_1000', 1000),
    ('DICT_6X6_50', 50), ('DICT_6X6_100', 100), ('DICT_6X6_250', 250), ('DICT_6X6_1000', 1000),
    ('DICT_7X7_50', 50), ('DICT_7X7_100', 100), ('DICT_7X7_250', 250), ('DICT_7X7_1000', 1000),
    ('DICT_ARUCO_ORIGINAL', 1024),
    ('DICT_APRILTAG_16h5', 30), ('DICT_APRILTAG_25h9', 35),
    ('DICT_APRILTAG_36h10', 2320), ('DICT_APRILTAG_36h11', 587),
]

# Without max_range_m in the file: this many metres of range per metre of
# marker side. Measured in simulation (design.md, D4): landmark positions
# within about 2 cm up to 2.0 m for 0.20 m markers and 1.5 m for 0.15 m,
# 10 cm and more beyond.
DEFAULT_RANGE_PER_SIZE = 10.0

# White margin all round the black square of a marker, in cells of its
# pattern: at least 2 (0.25 x the side of the black square for AprilTag
# 36h11, 5 cm for a 0.20 m marker). With 1 cell, OpenCV 4.6 (RTAB-Map's in
# the dev container; the rover's is older still) drops the black square as
# "too close" to the outline of the white plate whenever the plate stands in
# front of something darker, and keeps the outline, which decodes to nothing
# (marker 1 of the hall course at its start, measured 2026-12-09). Holds for
# printed markers too.
MARKER_MARGIN_CELLS = 2


def marker_cells(dictionary: str) -> int:
    """Cells across a marker of the dictionary, black border included (no OpenCV)."""
    m = re.match(r'DICT_(\d)X\d_\d+$', dictionary)
    if m:
        return int(m.group(1)) + 2
    bits = {'DICT_ARUCO_ORIGINAL': 5, 'DICT_APRILTAG_16h5': 4, 'DICT_APRILTAG_25h9': 5,
            'DICT_APRILTAG_36h10': 6, 'DICT_APRILTAG_36h11': 6}
    return bits[dictionary] + 2


def marker_plate_m(course: 'Course') -> float:
    """Side of a marker's white plate: the black square plus the margin all round."""
    return course.size_m * (1.0 + 2.0 * MARKER_MARGIN_CELLS / marker_cells(course.dictionary))


class CourseError(ValueError):
    """The course file is not valid."""


@dataclass
class Pose2:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0  # rad

    def apply(self, x: float, y: float):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * x - s * y + self.x, s * x + c * y + self.y


@dataclass
class Marker:
    id: int
    x: float
    y: float
    z: float
    facing: float  # rad, course frame


# Paint colours by name (sRGB 0..255). A colour in the course file is one of
# these names or a list [r, g, b].
COLOURS = {
    'white': (235, 235, 230),
    'yellow': (235, 190, 30),
    'red': (215, 45, 40),
    'blue': (40, 90, 210),
    'green': (40, 160, 70),
    'orange': (240, 130, 30),
}


@dataclass
class Style:
    """Paint and lane defaults of a course (all settable under ``style``)."""
    lane_width_m: float = 0.40        # centre line to edge line (line centres)
    line_width_m: float = 0.02        # edge, centre, bay lines
    edge_colour: Tuple[int, int, int] = COLOURS['white']
    centre_colour: Tuple[int, int, int] = COLOURS['yellow']
    centre_dash_m: float = 0.20
    centre_gap_m: float = 0.20
    stop_colour: Tuple[int, int, int] = COLOURS['red']
    stop_width_m: float = 0.04
    bay_colour: Tuple[int, int, int] = COLOURS['white']
    bay_edge_dash_m: float = 0.10     # the edge line is dashed along bays
    bay_edge_gap_m: float = 0.10
    corner_radius_m: float = 0.50     # T-junction edge corner radius (default for junctions)

    def colour_name(self, rgb) -> str:
        for k, v in COLOURS.items():
            if tuple(v) == tuple(rgb):
                return k
        return 'rgb(%d,%d,%d)' % tuple(rgb)


@dataclass
class Piece:
    kind: str            # 'straight' or 'arc'
    length: float        # along the centre line (m)
    radius: float = 0.0  # arc only (m)
    angle: float = 0.0   # arc only (rad), left positive


@dataclass
class Road:
    id: str
    start: Pose2
    pieces: List[Piece]
    closed: bool = False


@dataclass
class Junction:
    id: str
    through: str
    side: str
    side_end: str        # 'start' or 'end' of the side road
    corner_radius: float


@dataclass
class ParkingGroup:
    id: str
    road: str
    side: str            # 'right' or 'left' of the road's direction
    s: float             # station of the first bay's start; the bays follow in +s
    kind: str            # 'perpendicular' or 'parallel'
    count: int
    width: float         # along the road (m)
    depth: float         # across the road (m)


@dataclass
class Place:
    name: str
    kind: str                     # 'lane', 'bay' or 'pose'
    road: str = ''
    lane: str = ''                # 'forward' or 'backward'
    s: float = 0.0
    offset: float = 0.0           # left of the lane's travel direction (m)
    bay: str = ''
    pose: Optional[Pose2] = None  # 'pose' places


@dataclass
class HallObject:
    id: str
    kind: str                     # 'pillar' or 'crate'
    x: float
    y: float
    yaw: float
    size: Tuple[float, float, float]


@dataclass
class Hall:
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    wall_height_m: float = 2.0
    wall_thickness_m: float = 0.10
    seed: int = 1
    floor_px_per_m: float = 250.0
    wall_px_per_m: float = 200.0
    shadows: bool = False
    objects: List[HallObject] = field(default_factory=list)


@dataclass
class Course:
    name: str
    frame_id: str
    dictionary: str
    size_m: float
    max_range_m: float
    markers: List[Marker] = field(default_factory=list)
    sim_world_pose: Optional[Pose2] = None
    path: str = ''
    format: int = 1
    style: Style = field(default_factory=Style)
    roads: List[Road] = field(default_factory=list)
    junctions: List[Junction] = field(default_factory=list)
    parking: List[ParkingGroup] = field(default_factory=list)
    places: List[Place] = field(default_factory=list)
    hall: Optional[Hall] = None
    sim_start: Optional[str] = None   # place name (format 2)

    @property
    def dictionary_index(self) -> int:
        return [n for n, _ in DICTIONARIES].index(self.dictionary)

    def road(self, rid: str) -> Road:
        for r in self.roads:
            if r.id == rid:
                return r
        raise KeyError(rid)

    def place(self, name: str) -> 'Place':
        for p in self.places:
            if p.name == name:
                return p
        raise KeyError(name)


def _number(value, what):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise CourseError(f'{what}: expected a number, got {value!r}')
    return float(value)


def _only_keys(d, allowed, what):
    if not isinstance(d, dict):
        raise CourseError(f'{what}: expected a mapping')
    extra = set(d) - set(allowed)
    if extra:
        raise CourseError(f'{what}: unknown keys {sorted(extra)} (allowed: {sorted(allowed)})')


FORMAT2_KEYS = {'style', 'roads', 'junctions', 'parking', 'places'}


def parse_course(data, path='') -> Course:
    """Check a loaded course document and return it as a Course."""
    fmt = data.get('format') if isinstance(data, dict) else None
    if isinstance(data, dict) and fmt not in FORMATS:
        raise CourseError(f'course: format must be one of {list(FORMATS)}, got {fmt!r}')
    if fmt == 2:
        _only_keys(data, {'format', 'name', 'frame_id', 'sim', 'markers'} | FORMAT2_KEYS, 'course')
        if 'roads' not in data:
            raise CourseError('course: format 2 needs roads (a course with markers only is format 1)')
    else:
        _only_keys(data, {'format', 'name', 'frame_id', 'sim', 'markers', 'lanes'}, 'course')
    if 'lanes' in data:
        raise CourseError('course: lanes are reserved for a later format and not supported in format 1')
    name = str(data.get('name') or '')
    if not name:
        raise CourseError('course: name is missing')
    frame_id = str(data.get('frame_id', 'course'))

    sim_pose = None
    hall_data = None
    sim_start = None
    if 'sim' in data:
        _only_keys(data['sim'], {'world_pose', 'start', 'hall'} if fmt == 2 else {'world_pose'}, 'sim')
        hall_data = data['sim'].get('hall')
        sim_start = data['sim'].get('start')
        if sim_start is not None and (not isinstance(sim_start, str) or not sim_start):
            raise CourseError(f'sim.start: expected a place name, got {sim_start!r}')
        wp = data['sim'].get('world_pose')
        if wp is not None:
            _only_keys(wp, {'x', 'y', 'yaw_deg'}, 'sim.world_pose')
            sim_pose = Pose2(_number(wp.get('x', 0.0), 'sim.world_pose.x'),
                             _number(wp.get('y', 0.0), 'sim.world_pose.y'),
                             math.radians(_number(wp.get('yaw_deg', 0.0), 'sim.world_pose.yaw_deg')))

    m = data.get('markers')
    if m is None:
        raise CourseError('course: markers are missing')
    _only_keys(m, {'dictionary', 'size_m', 'max_range_m', 'list'}, 'markers')
    names = dict(DICTIONARIES)
    dictionary = m.get('dictionary')
    if dictionary not in names:
        raise CourseError(f'markers.dictionary: {dictionary!r} is not one of {sorted(names)}')
    size = _number(m.get('size_m'), 'markers.size_m')
    if size <= 0.0:
        raise CourseError('markers.size_m must be > 0')
    max_range = _number(m.get('max_range_m', size * DEFAULT_RANGE_PER_SIZE), 'markers.max_range_m')
    if max_range <= 0.0:
        raise CourseError('markers.max_range_m must be > 0')

    items = m.get('list')
    if not isinstance(items, list) or not items:
        raise CourseError('markers.list: expected a non-empty list')
    markers, seen = [], set()
    for i, it in enumerate(items):
        what = f'markers.list[{i}]'
        _only_keys(it, {'id', 'x', 'y', 'z', 'facing_deg'}, what)
        mid = it.get('id')
        if isinstance(mid, bool) or not isinstance(mid, int):
            raise CourseError(f'{what}.id: expected an integer')
        # RTAB-Map stores a marker as landmark -id, so 0 cannot be used.
        if mid <= 0 or mid >= names[dictionary]:
            raise CourseError(f'{what}.id: {mid} is outside 1..{names[dictionary] - 1} of {dictionary}')
        if mid in seen:
            raise CourseError(f'{what}.id: {mid} appears twice')
        seen.add(mid)
        for k in ('x', 'y', 'z', 'facing_deg'):
            if k not in it:
                raise CourseError(f'{what}.{k} is missing')
        z = _number(it['z'], f'{what}.z')
        if z < size / 2.0:
            raise CourseError(f'{what}.z: centre {z} m is too low for a {size} m marker')
        markers.append(Marker(mid, _number(it['x'], f'{what}.x'), _number(it['y'], f'{what}.y'), z,
                              math.radians(_number(it['facing_deg'], f'{what}.facing_deg'))))
    course = Course(name, frame_id, dictionary, size, max_range, markers, sim_pose, path)
    if fmt == 2:
        course.format = 2
        course.style = _parse_style(data.get('style', {}))
        course.roads = _parse_roads(data.get('roads'))
        course.junctions = _parse_junctions(data.get('junctions', []), course)
        course.parking = _parse_parking(data.get('parking', []), course)
        course.places = _parse_places(data.get('places', []), course)
        if hall_data is not None:
            course.hall = _parse_hall(hall_data)
        if sim_start is not None:
            if sim_start not in [p.name for p in course.places]:
                raise CourseError(f'sim.start: {sim_start!r} is not one of the places')
            course.sim_start = sim_start
    return course


# ---------------------------------------------------------------------------
# Format 2 sections. Only form and references are checked here; the geometry
# (closure, junctions, radii, clearances) is checked in course_map.geometry.
# ---------------------------------------------------------------------------

_ID = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')


def _ident(value, what):
    if not isinstance(value, str) or not _ID.match(value):
        raise CourseError(f'{what}: {value!r} is not a valid id (letter, then letters, digits, _)')
    return value


def _positive(value, what):
    v = _number(value, what)
    if v <= 0.0:
        raise CourseError(f'{what}: must be > 0, got {v}')
    return v


def _colour(value, what):
    if isinstance(value, str):
        if value not in COLOURS:
            raise CourseError(f'{what}: unknown colour {value!r} (names: {sorted(COLOURS)}, or [r, g, b])')
        return COLOURS[value]
    if (isinstance(value, list) and len(value) == 3
            and all(isinstance(c, int) and not isinstance(c, bool) and 0 <= c <= 255 for c in value)):
        return tuple(value)
    raise CourseError(f'{what}: expected a colour name or [r, g, b] with 0..255, got {value!r}')


def _pose(d, what):
    _only_keys(d, {'x', 'y', 'yaw_deg'}, what)
    for k in ('x', 'y', 'yaw_deg'):
        if k not in d:
            raise CourseError(f'{what}.{k} is missing')
    return Pose2(_number(d['x'], f'{what}.x'), _number(d['y'], f'{what}.y'),
                 math.radians(_number(d['yaw_deg'], f'{what}.yaw_deg')))


def _list(value, what, allow_empty=True):
    if not isinstance(value, list) or (not allow_empty and not value):
        raise CourseError(f'{what}: expected a {"" if allow_empty else "non-empty "}list')
    return value


def _parse_style(d) -> Style:
    st = Style()
    _only_keys(d, set(st.__dataclass_fields__), 'style')
    for k, v in d.items():
        if k.endswith('_colour'):
            setattr(st, k, _colour(v, f'style.{k}'))
        else:
            setattr(st, k, _positive(v, f'style.{k}'))
    if st.line_width_m >= st.lane_width_m / 2.0:
        raise CourseError(f'style: line_width_m {st.line_width_m} is too wide for lane_width_m {st.lane_width_m}')
    return st


def _parse_roads(items) -> List[Road]:
    roads, seen = [], set()
    for i, it in enumerate(_list(items, 'roads', allow_empty=False)):
        what = f'roads[{i}]'
        _only_keys(it, {'id', 'start', 'closed', 'pieces'}, what)
        rid = _ident(it.get('id'), f'{what}.id')
        what = f'road {rid}'
        if rid in seen:
            raise CourseError(f'{what}: id appears twice')
        seen.add(rid)
        if 'start' not in it:
            raise CourseError(f'{what}: start is missing')
        start = _pose(it['start'], f'{what}.start')
        closed = it.get('closed', False)
        if not isinstance(closed, bool):
            raise CourseError(f'{what}.closed: expected true or false')
        pieces = []
        for j, p in enumerate(_list(it.get('pieces'), f'{what}.pieces', allow_empty=False)):
            pw = f'{what}.pieces[{j}]'
            if not isinstance(p, dict) or p.get('kind') not in ('straight', 'arc'):
                raise CourseError(f'{pw}: kind must be straight or arc')
            if p['kind'] == 'straight':
                _only_keys(p, {'kind', 'length_m'}, pw)
                pieces.append(Piece('straight', _positive(p.get('length_m'), f'{pw}.length_m')))
            else:
                _only_keys(p, {'kind', 'radius_m', 'angle_deg'}, pw)
                radius = _positive(p.get('radius_m'), f'{pw}.radius_m')
                angle = math.radians(_number(p.get('angle_deg'), f'{pw}.angle_deg'))
                if angle == 0.0 or abs(angle) > 2.0 * math.pi:
                    raise CourseError(f'{pw}.angle_deg: must be non-zero and within +-360')
                pieces.append(Piece('arc', radius * abs(angle), radius, angle))
        roads.append(Road(rid, start, pieces, closed))
    return roads


def _parse_junctions(items, course) -> List[Junction]:
    out, seen = [], set()
    roads = {r.id for r in course.roads}
    for i, it in enumerate(_list(items, 'junctions')):
        what = f'junctions[{i}]'
        _only_keys(it, {'id', 'through', 'side', 'side_end', 'corner_radius_m'}, what)
        jid = _ident(it.get('id'), f'{what}.id')
        what = f'junction {jid}'
        if jid in seen:
            raise CourseError(f'{what}: id appears twice')
        seen.add(jid)
        for k in ('through', 'side'):
            if it.get(k) not in roads:
                raise CourseError(f'{what}.{k}: no road {it.get(k)!r}')
        if it['through'] == it['side']:
            raise CourseError(f'{what}: through and side road are the same road')
        if it.get('side_end') not in ('start', 'end'):
            raise CourseError(f'{what}.side_end: must be start or end')
        r = _positive(it.get('corner_radius_m', course.style.corner_radius_m), f'{what}.corner_radius_m')
        out.append(Junction(jid, it['through'], it['side'], it['side_end'], r))
    ends = [(j.side, j.side_end) for j in out]
    for e in set(ends):
        if ends.count(e) > 1:
            raise CourseError(f'junctions: the {e[1]} of road {e[0]} is in more than one junction')
    return out


def _parse_parking(items, course) -> List[ParkingGroup]:
    out, seen = [], set()
    roads = {r.id for r in course.roads}
    for i, it in enumerate(_list(items, 'parking')):
        what = f'parking[{i}]'
        _only_keys(it, {'id', 'road', 'side', 's', 'kind', 'count', 'width', 'depth'}, what)
        gid = _ident(it.get('id'), f'{what}.id')
        what = f'parking {gid}'
        if gid in seen:
            raise CourseError(f'{what}: id appears twice')
        seen.add(gid)
        if it.get('road') not in roads:
            raise CourseError(f'{what}.road: no road {it.get("road")!r}')
        if it.get('side') not in ('right', 'left'):
            raise CourseError(f'{what}.side: must be right or left')
        if it.get('kind') not in ('perpendicular', 'parallel'):
            raise CourseError(f'{what}.kind: must be perpendicular or parallel')
        count = it.get('count')
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise CourseError(f'{what}.count: expected an integer >= 1')
        out.append(ParkingGroup(gid, it['road'], it['side'], _number(it.get('s'), f'{what}.s'), it['kind'],
                                count, _positive(it.get('width'), f'{what}.width'),
                                _positive(it.get('depth'), f'{what}.depth')))
    return out


def bay_ids(group: ParkingGroup) -> List[str]:
    return [f'{group.id}{k + 1}' for k in range(group.count)]


def _parse_places(items, course) -> List[Place]:
    out, seen = [], set()
    roads = {r.id for r in course.roads}
    bays = {b for g in course.parking for b in bay_ids(g)}
    for i, it in enumerate(_list(items, 'places')):
        what = f'places[{i}]'
        if not isinstance(it, dict):
            raise CourseError(f'{what}: expected a mapping')
        name = _ident(it.get('name'), f'{what}.name')
        what = f'place {name}'
        if name in seen:
            raise CourseError(f'{what}: name appears twice')
        seen.add(name)
        if 'road' in it:
            _only_keys(it, {'name', 'road', 'lane', 's', 'offset'}, what)
            if it['road'] not in roads:
                raise CourseError(f'{what}.road: no road {it["road"]!r}')
            if it.get('lane') not in ('forward', 'backward'):
                raise CourseError(f'{what}.lane: must be forward or backward')
            out.append(Place(name, 'lane', road=it['road'], lane=it['lane'], s=_number(it.get('s'), f'{what}.s'),
                             offset=_number(it.get('offset', 0.0), f'{what}.offset')))
        elif 'bay' in it:
            _only_keys(it, {'name', 'bay'}, what)
            if it['bay'] not in bays:
                raise CourseError(f'{what}.bay: no bay {it["bay"]!r} (bays: {sorted(bays)})')
            out.append(Place(name, 'bay', bay=it['bay']))
        elif 'x' in it:
            out.append(Place(name, 'pose', pose=_pose({k: v for k, v in it.items() if k != 'name'}, what)))
        else:
            raise CourseError(f'{what}: give road + lane + s, or bay, or x + y + yaw_deg')
    return out


def _parse_hall(d) -> Hall:
    what = 'sim.hall'
    _only_keys(d, {'x_min', 'x_max', 'y_min', 'y_max', 'wall_height_m', 'wall_thickness_m', 'seed',
                   'floor_px_per_m', 'wall_px_per_m', 'shadows', 'objects'}, what)
    for k in ('x_min', 'x_max', 'y_min', 'y_max'):
        if k not in d:
            raise CourseError(f'{what}.{k} is missing')
    h = Hall(*(_number(d[k], f'{what}.{k}') for k in ('x_min', 'x_max', 'y_min', 'y_max')))
    if h.x_max - h.x_min < 1.0 or h.y_max - h.y_min < 1.0:
        raise CourseError(f'{what}: the hall must be at least 1 m in x and y')
    for k in ('wall_height_m', 'wall_thickness_m', 'floor_px_per_m', 'wall_px_per_m'):
        if k in d:
            setattr(h, k, _positive(d[k], f'{what}.{k}'))
    if 'seed' in d:
        if isinstance(d['seed'], bool) or not isinstance(d['seed'], int) or d['seed'] < 0:
            raise CourseError(f'{what}.seed: expected an integer >= 0')
        h.seed = d['seed']
    if 'shadows' in d:
        if not isinstance(d['shadows'], bool):
            raise CourseError(f'{what}.shadows: expected true or false')
        h.shadows = d['shadows']
    seen = set()
    for i, it in enumerate(_list(d.get('objects', []), f'{what}.objects')):
        ow = f'{what}.objects[{i}]'
        _only_keys(it, {'id', 'kind', 'x', 'y', 'yaw_deg', 'size'}, ow)
        oid = _ident(it.get('id'), f'{ow}.id')
        ow = f'hall object {oid}'
        if oid in seen:
            raise CourseError(f'{ow}: id appears twice')
        seen.add(oid)
        if it.get('kind') not in ('pillar', 'crate'):
            raise CourseError(f'{ow}.kind: must be pillar or crate')
        size = it.get('size')
        if not isinstance(size, list) or len(size) != 3:
            raise CourseError(f'{ow}.size: expected [x, y, z] in metres')
        size = tuple(_positive(v, f'{ow}.size') for v in size)
        h.objects.append(HallObject(oid, it['kind'], _number(it.get('x'), f'{ow}.x'),
                                    _number(it.get('y'), f'{ow}.y'),
                                    math.radians(_number(it.get('yaw_deg', 0.0), f'{ow}.yaw_deg')), size))
    return h


def load_course(path: str) -> Course:
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    try:
        return parse_course(data, path)
    except CourseError as e:
        raise CourseError(f'{path}: {e}') from None
