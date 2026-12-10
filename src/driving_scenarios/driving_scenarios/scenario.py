"""Scenario files (format 1): load one, check it and resolve its positions to poses.

One scenario = one YAML file. It uses OpenSCENARIO's names where a concept matches
(Init, Story, Act, Event, StartTrigger, StopTrigger, ConditionGroup, AcquirePositionAction,
StandStillCondition, TraveledDistanceCondition, LanePosition, WorldPosition, AddEntityAction,
DeleteEntityAction, FollowTrajectoryAction, BoundingBox); it is not OpenSCENARIO XML. The mapping is in the
package README.

Every error names the file and the key and is raised before anything moves. Positions are
resolved with course_map: a named place and a lane position give the same base_link pose
as course_map.geometry gives for the course's own places.
"""

import math
import os
import re
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import yaml

FORMAT = 1

GOAL_RESULTS = ('succeeded', 'aborted', 'canceled', 'done')
EXPECT_GOAL_RESULTS = ('succeeded', 'aborted', 'canceled')
POSITION_STATES = ('confirmed', 'unconfirmed', 'unknown')
LANE_CONTROLLERS = ('any', 'frenet', 'mppi')
COURSE_MARKERS = ('any', 'on', 'off')
# rover: lane goals at the real rover's 0.30 m/s; sim: the simulator's profile (up to 2.0 m/s)
SPEED_PROFILES = ('any', 'rover', 'sim')
# true: FollowLane may pass a blocked lane through the oncoming lane (start_sim_session.sh
# --lane-borrow); false: it keeps to its lane (the default of every session)
LANE_BORROW = ('any', 'true', 'false')

ACTIONS = ('acquire_position', 'wait', 'cancel_goal', 'set_position', 'add_entity', 'delete_entity', 'move_entity')
# An act's action is what the rover does (move_entity moves a box, so it is an event's).
ACT_ACTIONS = ('acquire_position', 'wait', 'cancel_goal', 'set_position', 'add_entity', 'delete_entity')
# An event changes something while its act runs; it does not drive or wait itself.
EVENT_ACTIONS = ('cancel_goal', 'set_position', 'add_entity', 'delete_entity', 'move_entity')
CONDITIONS = ('stand_still', 'traveled_distance', 'elapsed', 'goal', 'position_state')

TOP_KEYS = ('format', 'name', 'description', 'course', 'session', 'init', 'story', 'expect', 'entities')
ACT_KEYS = ('act', 'action', 'timeout_s', 'expect', 'events', 'stop_trigger')
EVENT_KEYS = ('event', 'start_trigger', 'action')
INIT_KEYS = ('position', 'tolerance', 'otherwise', 'timeout_s')
TOLERANCE_KEYS = ('along_m', 'across_m', 'yaw_deg')
ENTITY_KEYS = ('id', 'box', 'position', 'yaw_deg', 'added', 'keep_yaw', 'static', 'mass_kg')
MOVE_KEYS = ('entity', 'path', 'speed_mps', 'stop_decel_mps2')
BOX_KEYS = ('length_m', 'width_m', 'height_m')

# Verdict keys (expect). Act only: they need the act's goal or target.
EXPECT_KEYS = ('goal', 'error_code', 'reason_contains', 'stop_error', 'lane_deviation', 'backward_m',
               'moved_m', 'stop_distance', 'position_state', 'estimate_error', 'duration_s', 'tilt_deg',
               'min_clearance_m', 'clearance_at', 'forward_after_stop', 'corner_offset')
ACT_ONLY_EXPECT = ('goal', 'error_code', 'reason_contains', 'stop_error')

# init defaults: where base_link must stand before the story (along and across the place's
# heading, and the heading difference). Lead's own rule: about half a lane width along,
# the across room of a parked rover on the straight, 10 deg.
INIT_TOLERANCE = {'along_m': 0.20, 'across_m': 0.06, 'yaw_deg': 10.0}
# Longest drive to the init position (sim s): the loop is 22.6 m, 75 s at the lane
# controller's lowest driving speed (FollowLane min_speed_mps 0.30 m/s), four times that.
INIT_TIMEOUT_S = 300.0

ENTITY_PREFIX = 'scenario_'

# corner_offset: the named lane's centre line is sampled this often along the road (m of road
# station); on the hall's 2.0 m half circles the chord leaves the arc by under 0.2 mm.
STRETCH_STEP_M = 0.05
# corner_offset counts a sample only while base_link is this near the named lane's centre:
# farther than the runner's lane guard lets base_link go on a two-lane road (0.30 m beyond the
# oncoming lane's centre, 0.70 m from the own lane's), nearer than any other road of the hall.
STRETCH_REACH_M = 1.0


class ScenarioError(ValueError):
    """A scenario file is not valid; the message names the file and the key."""


@dataclass(frozen=True)
class Pose:
    """A base_link pose in the course frame (x, y in m, yaw in rad)."""
    x: float
    y: float
    yaw: float

    def text(self) -> str:
        return f'({self.x:.3f}, {self.y:.3f}, {math.degrees(self.yaw):.1f} deg)'


@dataclass
class Position:
    kind: str                     # 'place', 'lane' or 'course'
    pose: Pose
    label: str                    # plain words for reports
    place: Optional[str] = None   # the place's name (kind 'place')
    lane: Optional[Tuple[str, str, float, float]] = None   # kind 'lane': road, lane, s, offset


@dataclass(frozen=True)
class Condition:
    kind: str                     # one of CONDITIONS
    value: Any                    # seconds or metres, or a goal result / position state

    def text(self) -> str:
        unit = {'stand_still': ' s', 'traveled_distance': ' m', 'elapsed': ' s'}.get(self.kind, '')
        return f'{self.kind} {self.value}{unit}'


# A trigger: true when any of its groups is true; a group is true when all of its
# conditions are true. AT_ONCE (one empty group) is true at once.
Trigger = Tuple[Tuple[Condition, ...], ...]
AT_ONCE: Trigger = ((),)


def trigger_text(trigger: Trigger) -> str:
    if trigger == AT_ONCE:
        return 'at once'
    return ' or '.join('(' + ' and '.join(c.text() for c in g) + ')' for g in trigger)


@dataclass(frozen=True)
class ParamRef:
    """A stack parameter a limit is taken from at run time: node/name, or node/name[index]
    for one element of a list parameter. The size of the value is used (Nav2 writes
    decelerations as negative numbers)."""
    node: str                     # without the leading /, e.g. velocity_smoother
    name: str                     # e.g. max_decel or FollowLane.max_decel_mps2
    index: Optional[int] = None

    @property
    def key(self) -> str:
        return f'{self.node}/{self.name}'

    def text(self) -> str:
        return self.key + ('' if self.index is None else f'[{self.index}]')


_PARAM_REF = re.compile(r'^/?(?P<node>[A-Za-z_][A-Za-z0-9_/]*)/(?P<name>[A-Za-z_][A-Za-z0-9_.]*)'
                        r'(?:\[(?P<index>[0-9]+)\])?$')


@dataclass
class Action:
    kind: str                                   # one of ACTIONS
    position: Optional[Position] = None         # acquire_position, set_position
    seconds: Optional[float] = None             # wait
    error: Tuple[float, float, float] = (0.0, 0.0, 0.0)   # set_position: along m, across m, yaw rad
    sigma_xy_m: Optional[float] = None          # set_position; None = the localizer's default
    sigma_yaw_deg: Optional[float] = None
    entity: Optional[str] = None                # add_entity, delete_entity, move_entity
    move: Optional['Move'] = None               # move_entity

    def text(self) -> str:
        if self.kind == 'acquire_position':
            return f'acquire_position {self.position.label}'
        if self.kind == 'wait':
            return f'wait {self.seconds:g} s'
        if self.kind == 'set_position':
            t = f'set_position {self.position.label}'
            if any(self.error):
                t += (f' error along {self.error[0]:+.2f} m across {self.error[1]:+.2f} m '
                      f'yaw {math.degrees(self.error[2]):+.1f} deg')
            return t
        if self.kind in ('add_entity', 'delete_entity'):
            return f'{self.kind} {self.entity}'
        if self.kind == 'move_entity':
            m = self.move
            return (f'move_entity {self.entity} {m.length_m:.2f} m at {m.speed_mps:g} m/s to '
                    f'{m.labels[-1]}' + (f', braking at {m.stop_decel_mps2:g} m/s^2' if m.stop_decel_mps2 else ''))
        return self.kind


@dataclass
class Move:
    """move_entity (OpenSCENARIO FollowTrajectoryAction with a polyline and a SpeedAction): the
    box's path as a polyline from the position it starts at (course frame: x, y and the
    heading of motion), its speed and, optionally, the deceleration it brakes at to stand at the
    last point."""
    points: Tuple[Tuple[float, float, float], ...] = field(repr=False)
    labels: Tuple[str, ...]                     # the path's positions in plain words
    speed_mps: float
    stop_decel_mps2: Optional[float] = None

    @property
    def length_m(self) -> float:
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(self.points, self.points[1:]))


@dataclass
class Event:
    name: str
    start_trigger: Trigger
    action: Action


@dataclass
class Act:
    name: str
    action: Action
    stop_trigger: Trigger
    stop_trigger_given: bool
    timeout_s: Optional[float]
    events: List[Event]
    expect: Dict[str, Any]


@dataclass
class Entity:
    """A box on the course (OpenSCENARIO MiscObject, category obstacle)."""
    id: str
    length_m: float
    width_m: float
    height_m: float
    position: Position
    yaw_deg: float
    pose: Pose                    # centre of the footprint and heading, course frame
    added: str                    # 'init' (before the story) or 'never' (only by add_entity)
    keep_yaw: bool = False        # move_entity: keep the heading (a walker) instead of turning with the path
    static: bool = True           # False: a light box the rover can push (mass_kg)
    mass_kg: Optional[float] = None

    @property
    def model_name(self) -> str:
        return ENTITY_PREFIX + self.id


@dataclass
class Init:
    position: Position
    along_m: float = INIT_TOLERANCE['along_m']
    across_m: float = INIT_TOLERANCE['across_m']
    yaw_deg: float = INIT_TOLERANCE['yaw_deg']
    otherwise: str = 'drive'      # drive: navigate there first (not judged); fail: NOT RUN
    timeout_s: float = INIT_TIMEOUT_S


@dataclass
class SessionNeeds:
    lane_controller: str = 'any'
    course_markers: str = 'any'
    speed_profile: str = 'any'
    lane_borrow: str = 'any'


@dataclass(frozen=True)
class LaneStretch:
    """A stretch of one lane, for corner_offset: the lane's centre line from road station
    from_s to to_s as a polyline (x, y, road s) in the course frame, in the lane's travel
    direction, and the limits on how far the rover's outline corners get from it."""
    road: str
    lane: str                     # forward or backward
    from_s: float
    to_s: float
    left_max_m: Optional[float]   # largest corner offset left of the lane centre (towards its left line)
    right_max_m: Optional[float]  # ... right of it, as a positive number
    left_line_face_m: float       # inner face of the line on the lane's left, from the lane centre
    points: Tuple[Tuple[float, float, float], ...] = field(repr=False, default=())

    @property
    def label(self) -> str:
        return f'{self.road}/{self.lane} s {self.from_s:g}..{self.to_s:g}'


@dataclass
class Scenario:
    path: str
    name: str
    description: str
    course: str
    course_file: str
    session: SessionNeeds
    init: Init
    story: List[Act]
    expect: Dict[str, Any]
    entities: List[Entity]
    course_obj: Any = field(repr=False, default=None)    # course_map.course.Course
    layout: Any = field(repr=False, default=None)        # course_map.geometry.Layout

    def entity(self, eid: str) -> Entity:
        for e in self.entities:
            if e.id == eid:
                return e
        raise KeyError(eid)

    @property
    def parameters(self) -> List[ParamRef]:
        """The stack parameters the scenario's limits are taken from."""
        out: List[ParamRef] = []
        for expect in [a.expect for a in self.story] + [self.expect]:
            for spec in expect.values():
                if isinstance(spec, dict):
                    out += [v for v in spec.values() if isinstance(v, ParamRef) and v not in out]
        return out

    @property
    def uses_set_position(self) -> bool:
        return any(a.action.kind == 'set_position' or any(e.action.kind == 'set_position' for e in a.events)
                   for a in self.story)


# ---------------------------------------------------------------------------
# Course lookup (the same as robot_bringup's course:=NAME) and layout cache
# ---------------------------------------------------------------------------

def default_course_dir() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('course_map'), 'config', 'courses')


_LAYOUTS: Dict[Tuple[str, float], Tuple[Any, Any]] = {}


def course_layout(course_file: str):
    """(Course, Layout) of a course file, built once per file version (the hall takes ~1.5 s)."""
    from course_map.course import load_course
    from course_map.geometry import build
    key = (os.path.realpath(course_file), os.path.getmtime(course_file))
    if key not in _LAYOUTS:
        course = load_course(course_file)
        _LAYOUTS[key] = (course, build(course))
    return _LAYOUTS[key]


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------

class _UniqueKeyLoader(yaml.SafeLoader):
    """SafeLoader that refuses a key given twice in one mapping (YAML keeps the last silently)."""


def _no_duplicates(loader, node, deep=False):
    keys = set()
    for k, _ in node.value:
        key = loader.construct_object(k, deep=deep)
        if key in keys:
            raise yaml.constructor.ConstructorError(None, None, f'key {key!r} given twice', k.start_mark)
        keys.add(key)
    return loader.construct_mapping(node, deep)


_UniqueKeyLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _no_duplicates)


class _Ctx:
    """Error reporting with the file name and the key path."""

    def __init__(self, path: str):
        self.path = path

    def fail(self, key: str, msg: str):
        raise ScenarioError(f'{self.path}: {key}: {msg}' if key else f'{self.path}: {msg}')


def _mapping(ctx, key, value, allowed, required=()):
    if not isinstance(value, dict):
        ctx.fail(key, f'expected a mapping, got {value!r}')
    for k in value:
        if k not in allowed:
            ctx.fail(f'{key}.{k}' if key else str(k), f'unknown key (allowed: {", ".join(allowed)})')
    for k in required:
        if k not in value:
            ctx.fail(f'{key}.{k}' if key else k, 'missing')
    return value


def _number(ctx, key, value, minimum=None, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        ctx.fail(key, f'expected a number, got {value!r}')
    v = float(value)
    if positive and v <= 0.0:
        ctx.fail(key, f'must be above 0, got {value!r}')
    if minimum is not None and v < minimum:
        ctx.fail(key, f'must be at least {minimum:g}, got {value!r}')
    return v


def _number_or_param(ctx, key, value, positive=True):
    """A limit's input: a number, or a stack parameter read at run time ('node/name' or
    'node/name[i]')."""
    if isinstance(value, str):
        m = _PARAM_REF.match(value.strip())
        if not m:
            ctx.fail(key, f'{value!r}: a number or a stack parameter as node/name or node/name[index], '
                          'e.g. velocity_smoother/max_decel[0]')
        return ParamRef(m['node'], m['name'], None if m['index'] is None else int(m['index']))
    return _number(ctx, key, value, positive=positive)


def _text(ctx, key, value, choices=None):
    if not isinstance(value, str) or not value.strip():
        ctx.fail(key, f'expected a text, got {value!r}')
    if choices is not None and value not in choices:
        ctx.fail(key, f'{value!r} is not one of {", ".join(choices)}')
    return value


def _flag(ctx, key, value):
    if not isinstance(value, bool):
        ctx.fail(key, f'expected true or false, got {value!r}')
    return value


def _ident(ctx, key, value):
    _text(ctx, key, value)
    if not value.replace('_', 'a').isalnum() or not value[0].isalpha():
        ctx.fail(key, f'{value!r}: letters, digits and _ only, starting with a letter')
    return value


def load_scenario(path: str, course_dir: Optional[str] = None) -> Scenario:
    """Load and check a scenario file. course_dir: where course files are looked up by name
    (default: course_map's installed courses)."""
    ctx = _Ctx(path)
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.load(f, Loader=_UniqueKeyLoader)
    except OSError as e:
        ctx.fail('', f'cannot read: {e}')
    except yaml.YAMLError as e:
        ctx.fail('', f'not valid YAML: {e}')
    _mapping(ctx, '', data, TOP_KEYS, required=('format', 'name', 'description', 'course', 'init', 'story'))

    fmt = data['format']
    if isinstance(fmt, bool) or fmt != FORMAT:
        ctx.fail('format', f'expected {FORMAT}, got {fmt!r} (this runner reads format {FORMAT})')
    name = _ident(ctx, 'name', data['name'])
    stem = os.path.splitext(os.path.basename(path))[0]
    if name != stem:
        ctx.fail('name', f'{name!r} must be the file name without .yaml ({stem!r})')
    description = ' '.join(_text(ctx, 'description', data['description']).split())

    course_name = _ident(ctx, 'course', data['course'])
    cdir = course_dir if course_dir is not None else default_course_dir()
    course_file = os.path.join(cdir, course_name + '.yaml')
    if not os.path.isfile(course_file):
        known = sorted(os.path.splitext(f)[0] for f in os.listdir(cdir) if f.endswith('.yaml')) \
            if os.path.isdir(cdir) else []
        ctx.fail('course', f'no course {course_name!r} in {cdir} (courses: {", ".join(known)})')
    course, layout = course_layout(course_file)
    if not course.places or not course.roads:
        ctx.fail('course', f'course {course_name} has no lanes and places (it needs a format 2 course)')

    session = SessionNeeds()
    if 'session' in data:
        s = _mapping(ctx, 'session', data['session'],
                     ('lane_controller', 'course_markers', 'speed_profile', 'lane_borrow'))
        if 'lane_controller' in s:
            session.lane_controller = _text(ctx, 'session.lane_controller', s['lane_controller'],
                                            LANE_CONTROLLERS)
        if 'course_markers' in s:
            v = s['course_markers']
            # YAML reads a bare on/off as true/false.
            v = {True: 'on', False: 'off'}.get(v, v) if isinstance(v, bool) else v
            session.course_markers = _text(ctx, 'session.course_markers', v, COURSE_MARKERS)
        if 'speed_profile' in s:
            session.speed_profile = _text(ctx, 'session.speed_profile', s['speed_profile'], SPEED_PROFILES)
        if 'lane_borrow' in s:
            v = s['lane_borrow']
            # YAML reads a bare true/false (and on/off) as a bool.
            v = {True: 'true', False: 'false'}.get(v, v) if isinstance(v, bool) else v
            session.lane_borrow = _text(ctx, 'session.lane_borrow', v, LANE_BORROW)
            if session.lane_borrow == 'true' and session.lane_controller == 'mppi':
                ctx.fail('session.lane_borrow', 'lane borrowing is a mode of the frenet lane controller '
                                                '(lane_controller frenet or any)')

    resolver = _Resolver(ctx, course, layout)
    entities = _entities(ctx, data.get('entities', []), resolver)
    # Where each box is as the file goes on (its position, then the end of each move_entity).
    entity_ids = {e.id: e.position for e in entities}
    init = _init(ctx, data['init'], resolver)

    story_data = data['story']
    if not isinstance(story_data, list) or not story_data:
        ctx.fail('story', 'expected a list of acts (at least one)')
    acts: List[Act] = []
    event_names: Dict[str, str] = {}
    for i, a in enumerate(story_data):
        act = _act(ctx, f'story[{i}]', a, resolver, entity_ids, event_names)
        if any(x.name == act.name for x in acts):
            ctx.fail(f'story[{i}].act', f'act name {act.name!r} is used twice')
        acts.append(act)
    for i, act in enumerate(acts):
        _check_expect_refs(ctx, f'story[{i}] (act {act.name}).expect', act.expect, [e.name for e in act.events],
                           entities)

    story_expect = {}
    if 'expect' in data:
        story_expect = _expect(ctx, 'expect', data['expect'], act=None, resolver=resolver)
        _check_expect_refs(ctx, 'expect', story_expect, list(event_names), entities)

    return Scenario(path=os.path.abspath(path), name=name, description=description, course=course_name,
                    course_file=course_file, session=session, init=init, story=acts, expect=story_expect,
                    entities=entities, course_obj=course, layout=layout)


# ---------------------------------------------------------------------------
# Positions
# ---------------------------------------------------------------------------

class _Resolver:
    def __init__(self, ctx, course, layout):
        self.ctx = ctx
        self.course = course
        self.layout = layout
        self.places = {p.name: p for p in layout.places}

    def position(self, key, value) -> Position:
        ctx = self.ctx
        if not isinstance(value, dict) or len(value) != 1:
            ctx.fail(key, 'expected one of {place: NAME}, {lane: {road, lane, s, offset}}, '
                          f'{{course: {{x, y, yaw_deg}}}}; got {value!r}')
        kind, v = next(iter(value.items()))
        if kind == 'place':
            name = _text(ctx, f'{key}.place', v)
            if name not in self.places:
                ctx.fail(f'{key}.place', f'unknown place {name!r} of course {self.course.name} '
                                         f'(places: {", ".join(sorted(self.places))})')
            x, y, yaw = self.places[name].pose
            return Position('place', Pose(x, y, yaw), f'place {name}', place=name)
        if kind == 'lane':
            return self._lane(f'{key}.lane', v)
        if kind == 'course':
            _mapping(ctx, f'{key}.course', v, ('x', 'y', 'yaw_deg'), required=('x', 'y', 'yaw_deg'))
            x = _number(ctx, f'{key}.course.x', v['x'])
            y = _number(ctx, f'{key}.course.y', v['y'])
            yd = _number(ctx, f'{key}.course.yaw_deg', v['yaw_deg'])
            yaw = math.atan2(math.sin(math.radians(yd)), math.cos(math.radians(yd)))
            return Position('course', Pose(x, y, yaw), f'course ({x:.2f}, {y:.2f}, {yd:.1f} deg)')
        ctx.fail(f'{key}.{kind}', 'unknown position kind (place, lane or course)')

    def stretch(self, key, v) -> LaneStretch:
        """corner_offset: {lane: {road, lane}, from_s, to_s, left_max_m, right_max_m} (one or
        both limits). The lane's centre line between the two road stations is sampled with
        the function that resolves lane positions, so it is the same line."""
        ctx = self.ctx
        _mapping(ctx, key, v, ('lane', 'from_s', 'to_s', 'left_max_m', 'right_max_m'),
                 required=('lane', 'from_s', 'to_s'))
        _mapping(ctx, f'{key}.lane', v['lane'], ('road', 'lane'), required=('road', 'lane'))
        road = _text(ctx, f'{key}.lane.road', v['lane']['road'])
        roads = [r.id for r in self.course.roads]
        if road not in roads:
            ctx.fail(f'{key}.lane.road', f'unknown road {road!r} (roads: {", ".join(roads)})')
        lane = _text(ctx, f'{key}.lane.lane', v['lane']['lane'], ('forward', 'backward'))
        a = _number(ctx, f'{key}.from_s', v['from_s'])
        b = _number(ctx, f'{key}.to_s', v['to_s'])
        lo, hi = self.layout.lane_ranges[road]
        if not lo - 1e-9 <= a < b <= hi + 1e-9:
            ctx.fail(key, f'from_s {a:g} and to_s {b:g} must lie on the lanes of road {road} '
                          f'({lo:.3f} to {hi:.3f}) with from_s before to_s')
        if 'left_max_m' not in v and 'right_max_m' not in v:
            ctx.fail(key, 'give left_max_m, right_max_m or both')
        left = _number(ctx, f'{key}.left_max_m', v['left_max_m'], minimum=0.0) if 'left_max_m' in v else None
        right = _number(ctx, f'{key}.right_max_m', v['right_max_m'], minimum=0.0) if 'right_max_m' in v else None
        st = self.course.style
        n = max(1, int(math.ceil((b - a) / STRETCH_STEP_M - 1e-9)))
        ss = [a + (b - a) * i / n for i in range(n + 1)]
        if lane == 'backward':
            ss.reverse()      # in the lane's travel direction
        pts = []
        for s in ss:
            pose = self._lane(key, {'road': road, 'lane': lane, 's': s}).pose
            pts.append((pose.x, pose.y, s))
        face = st.lane_width_m / 2.0 - st.line_width_m / 2.0
        return LaneStretch(road, lane, a, b, left, right, face, tuple(pts))

    def _lane(self, key, v) -> Position:
        """LanePosition: road, lane (forward/backward), s along the road's centre line, offset
        sideways from the lane centre (left of the lane's travel direction positive)."""
        from course_map.course import CourseError, Place
        from course_map import geometry
        ctx = self.ctx
        _mapping(ctx, key, v, ('road', 'lane', 's', 'offset'), required=('road', 'lane', 's'))
        road = _text(ctx, f'{key}.road', v['road'])
        roads = [r.id for r in self.course.roads]
        if road not in roads:
            ctx.fail(f'{key}.road', f'unknown road {road!r} (roads: {", ".join(roads)})')
        lane = _text(ctx, f'{key}.lane', v['lane'], ('forward', 'backward'))
        s = _number(ctx, f'{key}.s', v['s'])
        offset = _number(ctx, f'{key}.offset', v.get('offset', 0.0))
        p = Place(name=f'lane {road}/{lane} s {s:g}', kind='lane', road=road, lane=lane, s=s, offset=offset)
        lay = self.layout
        try:
            # The function course_map.geometry resolves the course's own places with, so a lane
            # position gives exactly the pose of a place at the same lane, s and offset.
            rp = geometry._place(p, self.course, lay.refs, lay.lane_ranges, lay.pieces, lay.bays,
                                 self.course.style.lane_width_m)
        except (CourseError, StopIteration) as e:
            ctx.fail(key, f'not on a lane of course {self.course.name}: {e}')
        label = f'lane {road}/{lane} s {s:g}' + (f' offset {offset:+.2f}' if offset else '')
        return Position('lane', Pose(*rp.pose), label, lane=(road, lane, s, offset))

    def leg(self, key, a: Position, b: Position) -> List[Tuple[float, float]]:
        """The points of one leg of a move_entity path after a: along the lane when a and b are
        lane positions of the same lane (every STRETCH_STEP_M of road station, the offset going
        over evenly), else straight to b."""
        if a.lane is None or b.lane is None or a.lane[:2] != b.lane[:2]:
            return [(b.pose.x, b.pose.y)]
        road, lane, s0, o0 = a.lane
        _, _, s1, o1 = b.lane
        n = max(1, int(math.ceil(abs(s1 - s0) / STRETCH_STEP_M - 1e-9)))
        out = []
        for i in range(1, n + 1):
            f = i / n
            p = self._lane(key, {'road': road, 'lane': lane, 's': s0 + (s1 - s0) * f, 'offset': o0 + (o1 - o0) * f})
            out.append((p.pose.x, p.pose.y))
        return out


# ---------------------------------------------------------------------------
# Conditions and triggers
# ---------------------------------------------------------------------------

def _condition(ctx, key, value, has_goal) -> Condition:
    if not isinstance(value, dict) or len(value) != 1:
        ctx.fail(key, f'a condition is a mapping with one key ({", ".join(CONDITIONS)}), got {value!r}')
    kind, v = next(iter(value.items()))
    if kind not in CONDITIONS:
        ctx.fail(f'{key}.{kind}', f'unknown condition (conditions: {", ".join(CONDITIONS)})')
    if kind in ('stand_still', 'traveled_distance', 'elapsed'):
        return Condition(kind, _number(ctx, f'{key}.{kind}', v, minimum=0.0))
    if kind == 'goal':
        if not has_goal:
            ctx.fail(f'{key}.goal', 'a goal condition needs an act whose action is acquire_position')
        return Condition(kind, _text(ctx, f'{key}.goal', v, GOAL_RESULTS))
    return Condition(kind, _text(ctx, f'{key}.position_state', v, POSITION_STATES))


def _trigger(ctx, key, value, has_goal) -> Trigger:
    shape = 'a trigger is a list of condition groups, each a list of conditions, ' \
            'e.g. [[{goal: done}, {stand_still: 1.0}]]'
    if not isinstance(value, list) or not value:
        ctx.fail(key, f'{shape}; got {value!r}')
    groups = []
    for i, g in enumerate(value):
        if not isinstance(g, list) or not g:
            ctx.fail(f'{key}[{i}]', f'{shape}; got {g!r}')
        groups.append(tuple(_condition(ctx, f'{key}[{i}][{j}]', c, has_goal) for j, c in enumerate(g)))
    return tuple(groups)


def default_stop_trigger(action: Action) -> Trigger:
    """OpenSCENARIO's acts end on their stop trigger; ours default by action."""
    if action.kind == 'acquire_position':
        return ((Condition('goal', 'done'), Condition('stand_still', 1.0)),)
    if action.kind == 'wait':
        return ((Condition('elapsed', action.seconds),),)
    return AT_ONCE


# ---------------------------------------------------------------------------
# Actions, events, acts
# ---------------------------------------------------------------------------

def _action(ctx, key, value, resolver, entity_ids, allowed) -> Action:
    if isinstance(value, str):
        if value != 'cancel_goal':
            ctx.fail(key, f'{value!r}: only cancel_goal is written without arguments '
                          f'(actions: {", ".join(allowed)})')
        kind, v = 'cancel_goal', None
    elif isinstance(value, dict) and len(value) == 1:
        kind, v = next(iter(value.items()))
    else:
        ctx.fail(key, f'expected one action ({", ".join(allowed)}), got {value!r}')
    if kind not in ACTIONS:
        ctx.fail(f'{key}.{kind}', f'unknown action (actions: {", ".join(allowed)})')
    if kind not in allowed:
        ctx.fail(f'{key}.{kind}', f'not allowed here (here: {", ".join(allowed)})')
    k = f'{key}.{kind}'
    if kind == 'acquire_position':
        return Action(kind, position=resolver.position(k, v))
    if kind == 'wait':
        return Action(kind, seconds=_number(ctx, k, v, positive=True))
    if kind == 'cancel_goal':
        if v not in (None, {}):
            ctx.fail(k, 'takes no arguments')
        return Action(kind)
    if kind in ('add_entity', 'delete_entity'):
        eid = _text(ctx, k, v)
        if eid not in entity_ids:
            ctx.fail(k, f'unknown entity {eid!r} (entities: {", ".join(entity_ids) or "none"})')
        return Action(kind, entity=eid)
    if kind == 'move_entity':
        return _move(ctx, k, v, resolver, entity_ids)
    # set_position
    _mapping(ctx, k, v, ('position', 'error', 'sigma_xy_m', 'sigma_yaw_deg'), required=('position',))
    pos = resolver.position(f'{k}.position', v['position'])
    err = (0.0, 0.0, 0.0)
    if 'error' in v:
        e = _mapping(ctx, f'{k}.error', v['error'], TOLERANCE_KEYS)
        err = (_number(ctx, f'{k}.error.along_m', e.get('along_m', 0.0)),
               _number(ctx, f'{k}.error.across_m', e.get('across_m', 0.0)),
               math.radians(_number(ctx, f'{k}.error.yaw_deg', e.get('yaw_deg', 0.0))))
    sxy = _number(ctx, f'{k}.sigma_xy_m', v['sigma_xy_m'], positive=True) if 'sigma_xy_m' in v else None
    syaw = _number(ctx, f'{k}.sigma_yaw_deg', v['sigma_yaw_deg'], positive=True) if 'sigma_yaw_deg' in v else None
    return Action(kind, position=pos, error=err, sigma_xy_m=sxy, sigma_yaw_deg=syaw)


def _move(ctx, k, v, resolver, entity_at) -> Action:
    """move_entity: {entity, path: [<position>, ...], speed_mps, stop_decel_mps2 (optional)}. The
    path starts where the box is: its file position, or the end of its move before this one in
    the file (entity_at, updated here)."""
    _mapping(ctx, k, v, MOVE_KEYS, required=('entity', 'path', 'speed_mps'))
    eid = _text(ctx, f'{k}.entity', v['entity'])
    if eid not in entity_at:
        ctx.fail(f'{k}.entity', f'unknown entity {eid!r} (entities: {", ".join(entity_at) or "none"})')
    if not isinstance(v['path'], list) or not v['path']:
        ctx.fail(f'{k}.path', 'expected a list of positions (at least one)')
    speed = _number(ctx, f'{k}.speed_mps', v['speed_mps'], positive=True)
    decel = _number(ctx, f'{k}.stop_decel_mps2', v['stop_decel_mps2'], positive=True) \
        if 'stop_decel_mps2' in v else None
    here = entity_at[eid]
    xy = [(here.pose.x, here.pose.y)]
    labels = []
    for i, pv in enumerate(v['path']):
        pos = resolver.position(f'{k}.path[{i}]', pv)
        xy += resolver.leg(f'{k}.path[{i}]', here, pos)
        labels.append(pos.label)
        here = pos
    xy = [p for i, p in enumerate(xy) if i == 0 or math.hypot(p[0] - xy[i - 1][0], p[1] - xy[i - 1][1]) > 1e-9]
    if len(xy) < 2:
        ctx.fail(f'{k}.path', f'the path does not leave where {eid} is ({entity_at[eid].label})')
    entity_at[eid] = here
    # Heading of motion at each point: along the leg that starts there (the last: the leg before).
    heads = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(xy, xy[1:])]
    heads.append(heads[-1])
    move = Move(tuple((x, y, h) for (x, y), h in zip(xy, heads)), tuple(labels), speed, decel)
    return Action('move_entity', entity=eid, move=move)


def _act(ctx, key, value, resolver, entity_ids, event_names) -> Act:
    if not isinstance(value, dict):
        ctx.fail(key, f'expected an act (a mapping with act, action, ...), got {value!r}')
    if 'act' in value:
        key = f'{key} (act {_ident(ctx, f"{key}.act", value["act"])})'
    _mapping(ctx, key, value, ACT_KEYS, required=('act', 'action'))
    name = value['act']
    action = _action(ctx, f'{key}.action', value['action'], resolver, entity_ids, ACT_ACTIONS)
    has_goal = action.kind == 'acquire_position'

    events = []
    if 'events' in value:
        if not isinstance(value['events'], list):
            ctx.fail(f'{key}.events', 'expected a list of events')
        for i, ev in enumerate(value['events']):
            ek = f'{key}.events[{i}]'
            _mapping(ctx, ek, ev, EVENT_KEYS, required=('event', 'start_trigger', 'action'))
            ename = _ident(ctx, f'{ek}.event', ev['event'])
            if ename in event_names:
                ctx.fail(f'{ek}.event', f'event name {ename!r} is used twice (also in act {event_names[ename]})')
            event_names[ename] = name
            trig = _trigger(ctx, f'{ek}.start_trigger', ev['start_trigger'], has_goal)
            eact = _action(ctx, f'{ek}.action', ev['action'], resolver, entity_ids, EVENT_ACTIONS)
            events.append(Event(ename, trig, eact))

    given = 'stop_trigger' in value
    stop = _trigger(ctx, f'{key}.stop_trigger', value['stop_trigger'], has_goal) if given \
        else default_stop_trigger(action)

    timeout = None
    if 'timeout_s' in value:
        timeout = _number(ctx, f'{key}.timeout_s', value['timeout_s'], positive=True)
    elif has_goal:
        ctx.fail(f'{key}.timeout_s', 'missing: an acquire_position act needs timeout_s (sim seconds)')
    elif given:
        ctx.fail(f'{key}.timeout_s', 'missing: an act with its own stop_trigger needs timeout_s (sim seconds)')

    expect = _expect(ctx, f'{key}.expect', value.get('expect', {}), act=action, resolver=resolver)
    return Act(name, action, stop, given, timeout, events, expect)


# ---------------------------------------------------------------------------
# Verdicts (expect)
# ---------------------------------------------------------------------------

def _limits(ctx, key, value, keys, required=()):
    _mapping(ctx, key, value, keys, required=required)
    if not value:
        ctx.fail(key, f'give at least one of {", ".join(keys)}')
    return {k: _number(ctx, f'{key}.{k}', v, minimum=0.0) for k, v in value.items()}


def _expect(ctx, key, value, act: Optional[Action], resolver=None) -> Dict[str, Any]:
    if value is None:
        value = {}
    _mapping(ctx, key, value, EXPECT_KEYS)
    out: Dict[str, Any] = {}
    for k, v in value.items():
        kk = f'{key}.{k}'
        if k in ACT_ONLY_EXPECT:
            if act is None:
                ctx.fail(kk, 'an act verdict: it belongs in the expect of an act')
            if act.kind != 'acquire_position':
                ctx.fail(kk, 'needs an act whose action is acquire_position (the goal and its target)')
        if k == 'goal':
            out[k] = _text(ctx, kk, v, EXPECT_GOAL_RESULTS)
        elif k == 'error_code':
            if isinstance(v, bool) or not isinstance(v, int) or v < 0:
                ctx.fail(kk, f'expected a whole number, got {v!r}')
            out[k] = v
        elif k == 'reason_contains':
            out[k] = _text(ctx, kk, v)
        elif k == 'stop_error':
            out[k] = _limits(ctx, kk, v, TOLERANCE_KEYS)
        elif k == 'lane_deviation':
            out[k] = _limits(ctx, kk, v, ('max_m', 'p95_m'))
        elif k == 'estimate_error':
            out[k] = _limits(ctx, kk, v, ('along_p95_m', 'across_p95_m'))
        elif k == 'stop_distance':
            # Limit = v^2 / (2 * decel_mps2) + v * latency_s, v = the true speed at the event.
            keys = ('after', 'decel_mps2', 'latency_s')
            _mapping(ctx, kk, v, keys, required=keys)
            out[k] = {'after': _ident(ctx, f'{kk}.after', v['after']),
                      'decel_mps2': _number_or_param(ctx, f'{kk}.decel_mps2', v['decel_mps2']),
                      'latency_s': _number_or_param(ctx, f'{kk}.latency_s', v['latency_s'])}
        elif k == 'clearance_at':
            _mapping(ctx, kk, v, ('event', 'max_m'), required=('event', 'max_m'))
            out[k] = {'event': _ident(ctx, f'{kk}.event', v['event']),
                      'max_m': _number(ctx, f'{kk}.max_m', v['max_m'])}
        elif k == 'forward_after_stop':
            # The first stop is a trigger counted within the act, so it is an act verdict.
            if act is None:
                ctx.fail(kk, 'an act verdict: it belongs in the expect of an act')
            _mapping(ctx, kk, v, ('stop', 'max_m'), required=('stop', 'max_m'))
            out[k] = {'stop': _trigger(ctx, f'{kk}.stop', v['stop'], act.kind == 'acquire_position'),
                      'max_m': _number(ctx, f'{kk}.max_m', v['max_m'], minimum=0.0)}
        elif k == 'position_state':
            out[k] = _text(ctx, kk, v, POSITION_STATES)
        elif k == 'min_clearance_m':
            out[k] = _number(ctx, kk, v)
        elif k == 'corner_offset':
            # One stretch, or a list of stretches (each judged on its own).
            items = v if isinstance(v, list) else [v]
            if not items:
                ctx.fail(kk, 'expected a stretch or a list of stretches')
            out[k] = [resolver.stretch(f'{kk}[{i}]' if isinstance(v, list) else kk, item)
                      for i, item in enumerate(items)]
        elif k == 'duration_s':
            out[k] = _number(ctx, kk, v, positive=True)
        else:   # backward_m, moved_m, tilt_deg
            out[k] = _number(ctx, kk, v, minimum=0.0)
    for k in ('error_code', 'reason_contains'):
        if k in out and 'goal' not in out:
            ctx.fail(f'{key}.{k}', 'goes with goal: (the result it describes)')
    return out


def _check_expect_refs(ctx, key, expect, events, entities):
    for k, ref in (('stop_distance', 'after'), ('clearance_at', 'event')):
        if k in expect:
            ev = expect[k][ref]
            if ev not in events:
                ctx.fail(f'{key}.{k}.{ref}', f'unknown event {ev!r} (events here: {", ".join(events) or "none"})')
    for k in ('min_clearance_m', 'clearance_at', 'forward_after_stop'):
        if k in expect and not entities:
            ctx.fail(f'{key}.{k}', 'needs entities (there is no box to measure the clearance to)')


# ---------------------------------------------------------------------------
# init and entities
# ---------------------------------------------------------------------------

def _init(ctx, value, resolver) -> Init:
    _mapping(ctx, 'init', value, INIT_KEYS, required=('position',))
    init = Init(position=resolver.position('init.position', value['position']))
    if 'tolerance' in value:
        t = _mapping(ctx, 'init.tolerance', value['tolerance'], TOLERANCE_KEYS)
        for k, v in t.items():
            setattr(init, k, _number(ctx, f'init.tolerance.{k}', v, positive=True))
    if 'otherwise' in value:
        init.otherwise = _text(ctx, 'init.otherwise', value['otherwise'], ('drive', 'fail'))
    if 'timeout_s' in value:
        init.timeout_s = _number(ctx, 'init.timeout_s', value['timeout_s'], positive=True)
    return init


def _entities(ctx, value, resolver) -> List[Entity]:
    if value is None:
        return []
    if not isinstance(value, list):
        ctx.fail('entities', 'expected a list of entities')
    out: List[Entity] = []
    for i, e in enumerate(value):
        key = f'entities[{i}]'
        _mapping(ctx, key, e, ENTITY_KEYS, required=('id', 'box', 'position'))
        eid = _ident(ctx, f'{key}.id', e['id'])
        if any(x.id == eid for x in out):
            ctx.fail(f'{key}.id', f'entity id {eid!r} is used twice')
        box = _mapping(ctx, f'{key}.box', e['box'], BOX_KEYS, required=BOX_KEYS)
        size = [_number(ctx, f'{key}.box.{k}', box[k], positive=True) for k in BOX_KEYS]
        pos = resolver.position(f'{key}.position', e['position'])
        yaw_deg = _number(ctx, f'{key}.yaw_deg', e.get('yaw_deg', 0.0))
        added = _text(ctx, f'{key}.added', e.get('added', 'init'), ('init', 'never'))
        keep_yaw = _flag(ctx, f'{key}.keep_yaw', e.get('keep_yaw', False))
        static = _flag(ctx, f'{key}.static', e.get('static', True))
        mass = None
        if not static:
            if 'mass_kg' not in e:
                ctx.fail(f'{key}.mass_kg', 'missing: a box with static: false needs its mass')
            mass = _number(ctx, f'{key}.mass_kg', e['mass_kg'], positive=True)
        elif 'mass_kg' in e:
            ctx.fail(f'{key}.mass_kg', 'only for a box with static: false (a static box does not move)')
        # yaw_deg turns the box against the position's heading (a lane position: the lane's).
        yaw = pos.pose.yaw + math.radians(yaw_deg)
        pose = Pose(pos.pose.x, pos.pose.y, math.atan2(math.sin(yaw), math.cos(yaw)))
        out.append(Entity(eid, size[0], size[1], size[2], pos, yaw_deg, pose, added, keep_yaw, static, mass))
    return out


# ---------------------------------------------------------------------------
# Scenario files of the package
# ---------------------------------------------------------------------------

def installed_scenario_dir() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('driving_scenarios'), 'scenarios')


def scenario_names(directory: Optional[str] = None) -> List[str]:
    d = directory or installed_scenario_dir()
    return sorted(os.path.splitext(f)[0] for f in os.listdir(d) if f.endswith('.yaml'))


def resolve_scenario(name_or_path: str, directory: Optional[str] = None) -> str:
    """A file path as it is, or a scenario name of the package."""
    if os.path.isfile(name_or_path):
        return os.path.abspath(name_or_path)
    if os.sep not in name_or_path:
        d = directory or installed_scenario_dir()
        p = os.path.join(d, name_or_path if name_or_path.endswith('.yaml') else name_or_path + '.yaml')
        if os.path.isfile(p):
            return p
        raise ScenarioError(f'{name_or_path}: no such file and no scenario of that name in {d} '
                            f'(scenarios: {", ".join(scenario_names(d))})')
    raise ScenarioError(f'{name_or_path}: no such file')
