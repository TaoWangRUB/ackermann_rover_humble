"""Road geometry of a format-2 course: lanes, junction connectors, paint, bays, places.

Built from the course file (course_map.course) and checked; the result is the
lane map (``lane_map.json``), the same structure OpenDRIVE has (reference
line, lanes beside it, junction connectors), in the course frame, metres.

Conventions
-----------
* A road's centre line is a chain of segments (straight or arc). Station s
  runs along it. Lateral offset d is positive to the left of the centre
  line's direction.
* Right-hand traffic: the "forward" lane (travel along +s) has its centre at
  d = -w/2, the "backward" lane at d = +w/2. Edge lines are centred at
  d = +-w, the centre line at d = 0 (w = lane width, between line centres).
* T-junction (local frame of the junction: origin where the side road's
  centre line meets the through road's, +y towards the side road, +x so
  that the through lane next to the side road travels along -x):
  mouth line y = w + r; the through lanes are split at x = +-(w + r);
  right turns have radius r + w/2, left turns r + 3w/2 on the lane centre;
  corner fillets of radius r with centres (+-(w + r), w + r).

Pure Python (math only): this module also runs on the rover.
"""

import json
import math
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from .course import Course, CourseError, bay_ids, marker_plate_m

# Polylines: at most this far between points. On the smallest radius here
# (0.5 m corner fillet) the chord error is 0.02^2 / (8 * 0.5) = 0.1 mm.
SAMPLE_M = 0.02

# Rover, from src/description_robot/models/ackermann_rover/ackermann_rover.urdf
# (base_link = rear axle centre, 0.0385 m above the floor at rest):
#  front: base collision box .3 long centred at wheel_base/2 = 0.087 -> 0.237
#  rear:  base visual mesh (BaseReduced.dae, scaled as in the URDF) -> -0.066
#  sides: wheel outer faces at +-wheel_separation/2 = +-0.087 (wheels sit inside)
ROVER_FRONT_M = 0.237
ROVER_REAR_M = 0.066
ROVER_HALF_WIDTH_M = 0.087
ROVER_LENGTH_M = ROVER_FRONT_M + ROVER_REAR_M     # 0.303
ROVER_WIDTH_M = 2.0 * ROVER_HALF_WIDTH_M          # 0.174
# Footprint centre ahead of base_link: a parked rover is centred in its bay.
ROVER_CENTRE_AHEAD_M = (ROVER_FRONT_M - ROVER_REAR_M) / 2.0
BAY_MIN_MARGIN_M = 0.03   # each side, rover footprint inside the bay

# Nav2's minimum turning radius for the rover is 0.45 m; lanes and connectors
# keep 1.3 times that.
MIN_TURN_RADIUS_M = 0.45
MIN_RADIUS_M = 1.3 * MIN_TURN_RADIUS_M
CLEARANCE_M = 0.30        # road surface and bays to walls and objects
MARKER_GAP_M = 0.10       # marker centre beyond road surface, bays, objects, walls
PLATE_GAP_M = 0.02        # every point of a marker's plate beyond road surface, bays, objects, walls

# Colour camera (gz rgbd sensor on d435i_link): base_link -> D435i mount
# (0.187, 0, 0.17) + mount -> d435i_link (0.0106, 0.0175, 0.0125).
CAMERA_X_M = 0.198
CAMERA_Y_M = 0.0175
CAMERA_Z_M = 0.221        # above the floor
CAMERA_HFOV = 1.39626
CAMERA_W_PX = 640
CAMERA_H_PX = 480
VIEW_MARGIN_PX = 5
MAX_VIEW_ANGLE = math.radians(60.0)   # between the marker's normal and the ray to the camera

JUNCTION_END_MARGIN_M = 0.10   # split stations this far inside the straight piece
PERPENDICULAR_TOL = math.radians(0.1)
ON_LINE_TOL_M = 0.001
CLOSE_POS_TOL_M = 0.001
CLOSE_YAW_TOL = math.radians(0.01)
LINK_POS_TOL_M = 0.002
LINK_YAW_TOL = math.radians(0.15)
MIN_DASH_M = 0.03              # shorter remnants of a dash pattern are not painted


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------
# Segments
# ---------------------------------------------------------------------------

@dataclass
class Seg:
    """Straight (k = 0) or arc (curvature k, left positive) from a start pose."""
    x: float
    y: float
    h: float
    length: float
    k: float = 0.0

    def at(self, t: float, d: float = 0.0) -> Tuple[float, float, float]:
        h = self.h + self.k * t
        if abs(self.k) < 1e-12:
            x = self.x + t * math.cos(self.h)
            y = self.y + t * math.sin(self.h)
        else:
            x = self.x + (math.sin(h) - math.sin(self.h)) / self.k
            y = self.y - (math.cos(h) - math.cos(self.h)) / self.k
        return x - d * math.sin(h), y + d * math.cos(h), h

    def end(self) -> Tuple[float, float, float]:
        return self.at(self.length)

    def sub(self, t0: float, t1: float, d: float = 0.0) -> 'Seg':
        """The part [t0, t1] of this segment, moved by d to the left."""
        f = 1.0 - self.k * d
        if f <= 0.0:
            raise ValueError('offset beyond the centre of curvature')
        x, y, h = self.at(t0, d)
        return Seg(x, y, h, (t1 - t0) * f, self.k / f)

    def reversed(self) -> 'Seg':
        x, y, h = self.end()
        return Seg(x, y, h + math.pi, self.length, -self.k)

    @property
    def radius(self) -> float:
        return math.inf if abs(self.k) < 1e-12 else 1.0 / abs(self.k)

    def as_dict(self) -> dict:
        x, y, h = self.x, self.y, wrap(self.h)
        d = {'type': 'line' if abs(self.k) < 1e-12 else 'arc', 'start': [r4(x), r4(y), r6(h)],
             'length': r4(self.length)}
        if d['type'] == 'arc':
            d['curvature'] = r6(self.k)
        return d


def sample(segs: List[Seg], spacing: float = SAMPLE_M) -> List[Tuple[float, float, float]]:
    """Points (x, y, heading) along a chain, at most `spacing` apart, ends included."""
    pts = []
    for i, s in enumerate(segs):
        n = max(1, int(math.ceil(s.length / spacing - 1e-9)))
        for j in range(0 if i == 0 else 1, n + 1):
            pts.append(s.at(s.length * j / n))
    return pts


def chain_length(segs: List[Seg]) -> float:
    return sum(s.length for s in segs)


def chain_at(segs: List[Seg], t: float, d: float = 0.0) -> Tuple[float, float, float]:
    for s in segs:
        if t <= s.length + 1e-12:
            return s.at(max(0.0, t), d)
        t -= s.length
    return segs[-1].at(segs[-1].length, d)


def r4(v: float) -> float:
    return round(v, 4) + 0.0


def r6(v: float) -> float:
    return round(v, 6) + 0.0


# ---------------------------------------------------------------------------
# Road centre lines
# ---------------------------------------------------------------------------

class RefLine:
    """A road's centre line: segments with their start stations."""

    def __init__(self, road):
        self.road = road
        self.segs: List[Seg] = []
        self.s0: List[float] = []
        x, y, h = road.start.x, road.start.y, road.start.yaw
        s = 0.0
        for p in road.pieces:
            k = 0.0 if p.kind == 'straight' else math.copysign(1.0 / p.radius, p.angle)
            seg = Seg(x, y, h, p.length, k)
            self.segs.append(seg)
            self.s0.append(s)
            s += p.length
            x, y, h = seg.end()
        self.length = s

    def index(self, s: float) -> int:
        for i in range(len(self.segs) - 1, -1, -1):
            if s >= self.s0[i] - 1e-12:
                return i
        return 0

    def pose(self, s: float, d: float = 0.0) -> Tuple[float, float, float]:
        i = self.index(min(max(s, 0.0), self.length))
        return self.segs[i].at(min(s - self.s0[i], self.segs[i].length), d)

    def sub(self, a: float, b: float, d: float = 0.0) -> List[Seg]:
        """The centre line between stations a < b, moved by d to the left."""
        out = []
        for seg, s0 in zip(self.segs, self.s0):
            t0, t1 = max(a, s0) - s0, min(b, s0 + seg.length) - s0
            if t1 - t0 > 1e-9:
                out.append(seg.sub(t0, t1, d))
        return out

    def piece_range(self, i: int) -> Tuple[float, float]:
        return self.s0[i], self.s0[i] + self.segs[i].length


# ---------------------------------------------------------------------------
# Results
# ---------------------------------------------------------------------------

@dataclass
class LanePiece:
    id: str
    kind: str                   # 'lane' or 'connector'
    segs: List[Seg]
    width: float
    road: Optional[str] = None
    direction: Optional[str] = None   # lanes: 'forward' / 'backward'
    s_start: Optional[float] = None   # lanes: road stations covered (s_start < s_end)
    s_end: Optional[float] = None
    junction: Optional[str] = None
    turn: Optional[str] = None        # connectors: 'right' / 'left'
    successors: List[str] = field(default_factory=list)
    predecessors: List[str] = field(default_factory=list)
    opposite: Optional[str] = None

    @property
    def length(self) -> float:
        return chain_length(self.segs)

    @property
    def min_radius(self) -> float:
        return min(s.radius for s in self.segs)


@dataclass
class Paint:
    id: str
    type: str          # centre, edge, edge_dashed, corner, stop, bay
    rgb: Tuple[int, int, int]
    width: float
    segs: List[Seg]
    owner: str         # road, junction or parking group


@dataclass
class StopLine:
    id: str            # = paint id
    junction: str
    lane: str          # approach lane piece
    s_lane: float      # station of the line's centre along that piece
    s_road: float      # the same on the side road's centre line


@dataclass
class Bay:
    id: str
    group: str
    kind: str
    road: str
    side: str
    polygon: List[Tuple[float, float]]
    parked: Tuple[float, float, float]   # base_link pose when parked


@dataclass
class JunctionGeo:
    id: str
    through: str
    side_road: str
    side_end: str
    side: str                   # side of the through road the side road is on
    corner_radius: float
    point: Tuple[float, float]  # where the centre lines meet
    s_through: float
    split: Tuple[float, float]  # through-road stations of the lane splits
    s_mouth: float              # side-road station of the mouth line
    origin: Tuple[float, float, float]   # local frame: x, y, yaw of local +x
    connectors: List[str] = field(default_factory=list)


@dataclass
class ResolvedPlace:
    name: str
    kind: str
    pose: Tuple[float, float, float]
    lane: Optional[str] = None
    s_lane: Optional[float] = None
    bay: Optional[str] = None


@dataclass
class Layout:
    course: Course
    refs: Dict[str, RefLine]
    lane_ranges: Dict[str, Tuple[float, float]]
    junctions: List[JunctionGeo]
    pieces: List[LanePiece]
    paint: List[Paint]
    stop_lines: List[StopLine]
    bays: List[Bay]
    places: List[ResolvedPlace]
    stats: Dict[str, float]

    def piece(self, pid: str) -> LanePiece:
        for p in self.pieces:
            if p.id == pid:
                return p
        raise KeyError(pid)


# ---------------------------------------------------------------------------
# Build
# ---------------------------------------------------------------------------

def build(course: Course) -> Layout:
    """Build and check the road layout of a format-2 course."""
    if course.format != 2:
        raise CourseError('course: a road layout needs format 2')
    st = course.style
    w, lw = st.lane_width_m, st.line_width_m
    refs = {r.id: RefLine(r) for r in course.roads}
    for r in course.roads:
        _check_road(r, refs[r.id], w, lw)

    junctions = [_junction(j, refs, w) for j in course.junctions]
    _check_junction_overlap(junctions, refs)

    lane_ranges = {}
    for r in course.roads:
        a, b = 0.0, refs[r.id].length
        for j in junctions:
            if j.side_road == r.id:
                if j.side_end == 'start':
                    a = j.s_mouth
                else:
                    b = j.s_mouth
        if b - a < 0.1:
            raise CourseError(f'road {r.id}: no lane left between its junctions ({b - a:.3f} m)')
        lane_ranges[r.id] = (a, b)

    pieces = []
    for r in course.roads:
        pieces += _lanes(r, refs[r.id], lane_ranges[r.id], junctions, w)
    for j in junctions:
        cons = _connectors(j, w)
        j.connectors = [c.id for c in cons]
        pieces += cons
    _link(pieces)
    _check_radius(pieces)

    bays = []
    for g in course.parking:
        bays += _bays(g, refs[g.road], junctions, w)
    paint, stops = _paint(course, refs, lane_ranges, junctions, pieces, w, lw)
    places = [_place(p, course, refs, lane_ranges, pieces, bays, w) for p in course.places]

    lay = Layout(course, refs, lane_ranges, junctions, pieces, paint, stops, bays, places, {})
    _check_bays(lay, w)
    lay.stats.update(_check_hall(lay, w))
    _check_markers(lay, w, lw)
    return lay


def _check_road(r, ref: RefLine, w, lw):
    what = f'road {r.id}'
    for i, (p, seg) in enumerate(zip(r.pieces, ref.segs)):
        if p.kind == 'arc':
            inner = p.radius - w / 2.0
            if inner < MIN_RADIUS_M - 1e-9:
                raise CourseError(f'{what}.pieces[{i}]: arc radius {p.radius} m gives an inner lane radius of '
                                  f'{inner:.3f} m, below the minimum {MIN_RADIUS_M:.3f} m')
    if r.closed:
        x, y, h = ref.segs[-1].end()
        dp = math.hypot(x - r.start.x, y - r.start.y)
        dh = abs(wrap(h - r.start.yaw))
        if dp > CLOSE_POS_TOL_M or dh > CLOSE_YAW_TOL:
            raise CourseError(f'{what}: closed, but its end is {dp * 1000:.1f} mm and {math.degrees(dh):.3f} deg '
                              f'from its start (allowed {CLOSE_POS_TOL_M * 1000:.0f} mm, '
                              f'{math.degrees(CLOSE_YAW_TOL):.2f} deg)')


def _junction(j, refs, w) -> JunctionGeo:
    what = f'junction {j.id}'
    r = j.corner_radius
    T, S = refs[j.through], refs[j.side]
    if S.road.closed:
        raise CourseError(f'{what}: side road {j.side} is closed and has no end')
    if j.side_end == 'start':
        px, py, ph = S.pose(0.0)
        h_in = ph
        end_piece = 0
    else:
        px, py, ph = S.pose(S.length)
        h_in = ph + math.pi
        end_piece = len(S.segs) - 1
    # The side road's end must lie on a straight piece of the through road.
    best = (math.inf, None)
    for i, seg in enumerate(T.segs):
        if abs(seg.k) < 1e-12:
            dx, dy = px - seg.x, py - seg.y
            t = dx * math.cos(seg.h) + dy * math.sin(seg.h)
            lat = -dx * math.sin(seg.h) + dy * math.cos(seg.h)
            tc = min(max(t, 0.0), seg.length)
            dist = math.hypot(lat, t - tc)
        else:
            cx, cy = seg.x - math.sin(seg.h) / seg.k, seg.y + math.cos(seg.h) / seg.k
            ang = math.atan2(py - cy, px - cx)
            a0 = math.atan2(seg.y - cy, seg.x - cx)
            sweep = seg.k * seg.length
            rel = wrap(ang - a0) if sweep > 0 else -wrap(ang - a0)
            rel = rel % (2.0 * math.pi)
            if rel <= abs(sweep) + 1e-9:
                dist = abs(math.hypot(px - cx, py - cy) - seg.radius)
            else:
                dist = math.inf
            t = rel * seg.radius
        if dist < best[0]:
            best = (dist, i, t)
    if best[1] is None or best[0] > ON_LINE_TOL_M:
        raise CourseError(f'{what}: the {j.side_end} of side road {j.side} is not on the centre line of '
                          f'{j.through} ({best[0] * 1000:.1f} mm away, allowed {ON_LINE_TOL_M * 1000:.0f} mm)')
    _, i, t = best
    seg = T.segs[i]
    if abs(seg.k) > 1e-12:
        raise CourseError(f'{what}: side road {j.side} meets {j.through} on an arc piece (pieces[{i}]); '
                          f'a T-junction needs a straight piece')
    ang = wrap(h_in - seg.h)
    if abs(abs(ang) - math.pi / 2.0) > PERPENDICULAR_TOL:
        raise CourseError(f'{what}: side road {j.side} meets {j.through} at {abs(math.degrees(ang)):.3f} deg, '
                          f'needs 90 +- {math.degrees(PERPENDICULAR_TOL):.1f} deg')
    s_j = T.s0[i] + t
    p0, p1 = T.piece_range(i)
    half = w + r
    if s_j - half < p0 + JUNCTION_END_MARGIN_M - 1e-9 or s_j + half > p1 - JUNCTION_END_MARGIN_M + 1e-9:
        raise CourseError(f'{what}: too close to the ends of {j.through}.pieces[{i}] (straight from s={p0:.3f} '
                          f'to {p1:.3f}): the lanes split at s={s_j - half:.3f} and {s_j + half:.3f}, which must lie '
                          f'at least {JUNCTION_END_MARGIN_M} m inside it')
    sseg = S.segs[end_piece]
    if abs(sseg.k) > 1e-12 or sseg.length < half + JUNCTION_END_MARGIN_M - 1e-9:
        raise CourseError(f'{what}: side road {j.side} must end in a straight piece at least '
                          f'{half + JUNCTION_END_MARGIN_M:.3f} m long at its {j.side_end} (w + r + '
                          f'{JUNCTION_END_MARGIN_M})')
    side = 'left' if ang > 0 else 'right'
    ox, oy, _ = T.pose(s_j)
    ny = seg.h + (math.pi / 2.0 if side == 'left' else -math.pi / 2.0)   # towards the side road
    yaw_x = ny - math.pi / 2.0
    s_mouth = half if j.side_end == 'start' else S.length - half
    return JunctionGeo(j.id, j.through, j.side, j.side_end, side, r, (ox, oy), s_j, (s_j - half, s_j + half),
                       s_mouth, (ox, oy, yaw_x))


def _check_junction_overlap(junctions, refs):
    for a in junctions:
        for b in junctions:
            if a.id < b.id and a.through == b.through and a.split[0] < b.split[1] and b.split[0] < a.split[1]:
                raise CourseError(f'junction {a.id} and junction {b.id} overlap on road {a.through}')
    for a in junctions:
        for b in junctions:
            if a.side_road == b.through and a.id != b.id:
                lo, hi = sorted((a.s_mouth, 0.0 if a.side_end == 'start' else refs[a.side_road].length))
                if b.split[0] < hi and lo < b.split[1]:
                    raise CourseError(f'junction {b.id} lies inside the mouth of junction {a.id}')


def _local(j: JunctionGeo, lx, ly, lh=0.0):
    ox, oy, yaw = j.origin
    c, s = math.cos(yaw), math.sin(yaw)
    return ox + c * lx - s * ly, oy + s * lx + c * ly, yaw + lh


def _local_seg(j, lx, ly, lh, length, k) -> Seg:
    x, y, h = _local(j, lx, ly, lh)
    return Seg(x, y, h, length, k)


def _lanes(road, ref: RefLine, rng, junctions, w) -> List[LanePiece]:
    a, b = rng
    cuts = {a, b}
    if road.closed:
        cuts.add(0.0)
    for j in junctions:
        if j.through == road.id:
            cuts.update(j.split)
    cuts = sorted(c for c in cuts if a - 1e-9 <= c <= b + 1e-9)
    out = []
    for k, (s0, s1) in enumerate(zip(cuts[:-1], cuts[1:])):
        jn = next((j.id for j in junctions if j.through == road.id
                   and j.split[0] - 1e-9 <= s0 and s1 <= j.split[1] + 1e-9), None)
        fwd = LanePiece(f'{road.id}/F{k}', 'lane', ref.sub(s0, s1, -w / 2.0), w, road.id, 'forward', s0, s1, jn)
        bwd_segs = [s.reversed() for s in reversed(ref.sub(s0, s1, w / 2.0))]
        bwd = LanePiece(f'{road.id}/B{k}', 'lane', bwd_segs, w, road.id, 'backward', s0, s1, jn)
        fwd.opposite, bwd.opposite = bwd.id, fwd.id
        out += [fwd, bwd]
    return out


def _connectors(j: JunctionGeo, w) -> List[LanePiece]:
    r = j.corner_radius
    m = w + r
    rr, rl = r + w / 2.0, r + 1.5 * w
    q = math.pi / 2.0
    defs = [
        # id, start (local x, y, heading), curvature, radius
        ('side_right', (-w / 2.0, m, -q), -1.0 / rr, rr, 'right'),
        ('side_left', (-w / 2.0, m, -q), 1.0 / rl, rl, 'left'),
        ('through_right', (m, w / 2.0, math.pi), -1.0 / rr, rr, 'right'),
        ('through_left', (-m, -w / 2.0, 0.0), 1.0 / rl, rl, 'left'),
    ]
    out = []
    for name, (lx, ly, lh), k, rad, turn in defs:
        seg = _local_seg(j, lx, ly, lh, rad * q, k)
        out.append(LanePiece(f'{j.id}/{name}', 'connector', [seg], w, junction=j.id, turn=turn))
    return out


def _link(pieces: List[LanePiece]):
    starts = [(p, p.segs[0].at(0.0)) for p in pieces]
    for p in pieces:
        ex, ey, eh = p.segs[-1].end()
        for q, (sx, sy, sh) in starts:
            if math.hypot(ex - sx, ey - sy) <= LINK_POS_TOL_M and abs(wrap(eh - sh)) <= LINK_YAW_TOL:
                p.successors.append(q.id)
                q.predecessors.append(p.id)


def _check_radius(pieces):
    for p in pieces:
        if p.min_radius < MIN_RADIUS_M - 1e-9:
            raise CourseError(f'{p.kind} {p.id}: radius {p.min_radius:.3f} m is below the minimum '
                              f'{MIN_RADIUS_M:.3f} m (1.3 x the rover\'s {MIN_TURN_RADIUS_M} m)')


# ---------------------------------------------------------------------------
# Bays
# ---------------------------------------------------------------------------

def _bays(g, ref: RefLine, junctions, w) -> List[Bay]:
    what = f'parking {g.id}'
    s_end = g.s + g.count * g.width
    i = ref.index(g.s + 1e-9)
    p0, p1 = ref.piece_range(i)
    if abs(ref.segs[i].k) > 1e-12 or g.s < p0 - 1e-9 or s_end > p1 + 1e-9:
        raise CourseError(f'{what}: the bays (s={g.s:.3f} to {s_end:.3f}) must lie on one straight piece of '
                          f'{g.road}')
    if g.kind == 'perpendicular':
        need_w, need_d = ROVER_WIDTH_M, ROVER_LENGTH_M
    else:
        need_w, need_d = ROVER_LENGTH_M, ROVER_WIDTH_M
    m2 = 2.0 * BAY_MIN_MARGIN_M
    if g.width < need_w + m2 - 1e-9 or g.depth < need_d + m2 - 1e-9:
        raise CourseError(f'{what}: {g.kind} bays of {g.width} x {g.depth} m are too small for the rover '
                          f'({ROVER_LENGTH_M:.3f} x {ROVER_WIDTH_M:.3f} m) with {BAY_MIN_MARGIN_M} m margin; need at '
                          f'least {need_w + m2:.3f} along and {need_d + m2:.3f} m across')
    for j in junctions:
        if j.through == g.road and j.side == g.side and g.s < j.split[1] and j.split[0] < s_end:
            raise CourseError(f'{what}: the bays overlap the mouth of junction {j.id}')
    sign = -1.0 if g.side == 'right' else 1.0
    out = []
    for k, bid in enumerate(bay_ids(g)):
        s0, s1 = g.s + k * g.width, g.s + (k + 1) * g.width
        poly = [ref.pose(s0, sign * w)[:2], ref.pose(s1, sign * w)[:2],
                ref.pose(s1, sign * (w + g.depth))[:2], ref.pose(s0, sign * (w + g.depth))[:2]]
        cx, cy, h = ref.pose((s0 + s1) / 2.0, sign * (w + g.depth / 2.0))
        if g.kind == 'perpendicular':
            yaw = h + sign * math.pi / 2.0          # nose in, away from the road
        else:
            yaw = h if g.side == 'right' else h + math.pi   # along the lane next to it
        px = cx - ROVER_CENTRE_AHEAD_M * math.cos(yaw)
        py = cy - ROVER_CENTRE_AHEAD_M * math.sin(yaw)
        out.append(Bay(bid, g.id, g.kind, g.road, g.side, poly, (px, py, wrap(yaw))))
    return out


# ---------------------------------------------------------------------------
# Paint
# ---------------------------------------------------------------------------

def _dashes(u0, u1, dash, gap, mode):
    """Dash intervals on [u0, u1]. mode: 'open' (pattern from u0, cut at u1),
    'closed' (whole periods, stretched to fit), 'fit' (dash at both ends, stretched)."""
    L = u1 - u0
    if mode == 'closed':
        n = max(1, round(L / (dash + gap)))
        f = L / (n * (dash + gap))
        return [(u0 + i * (dash + gap) * f, u0 + (i * (dash + gap) + dash) * f) for i in range(n)]
    if mode == 'fit':
        n = max(1, round((L + gap) / (dash + gap)))
        f = L / (n * dash + (n - 1) * gap)
        return [(u0 + i * (dash + gap) * f, u0 + (i * (dash + gap) + dash) * f) for i in range(n)]
    out, s = [], u0
    while s < u1 - 1e-9:
        e = min(s + dash, u1)
        if e - s >= MIN_DASH_M:
            out.append((s, e))
        s += dash + gap
    return out


def _subtract(intervals, cut):
    out = []
    for a, b in intervals:
        c0, c1 = cut
        if c1 <= a or c0 >= b:
            out.append((a, b))
            continue
        if c0 > a:
            out.append((a, c0))
        if c1 < b:
            out.append((c1, b))
    return [(a, b) for a, b in out if b - a > 1e-6]


def _paint(course, refs, lane_ranges, junctions, pieces, w, lw):
    st = course.style
    paint: List[Paint] = []
    stops: List[StopLine] = []
    for r in course.roads:
        ref = refs[r.id]
        a, b = lane_ranges[r.id]
        # Centre line, dashed.
        mode = 'closed' if r.closed else 'open'
        for k, (u0, u1) in enumerate(_dashes(a, b, st.centre_dash_m, st.centre_gap_m, mode)):
            paint.append(Paint(f'{r.id}/centre/{k}', 'centre', st.centre_colour, lw, ref.sub(u0, u1, 0.0), r.id))
        # Edge lines: open at junction mouths on that side, dashed along bays.
        for side, d in (('right', -w), ('left', w)):
            solid = [(a, b)]
            for j in junctions:
                if j.through == r.id and j.side == side:
                    solid = _subtract(solid, j.split)
            runs = []    # bay groups side by side make one dashed run
            for g in sorted((g for g in course.parking if g.road == r.id and g.side == side), key=lambda g: g.s):
                rng = (g.s, g.s + g.count * g.width)
                solid = _subtract(solid, rng)
                if runs and rng[0] <= runs[-1][1] + 1e-6:
                    runs[-1] = (runs[-1][0], max(runs[-1][1], rng[1]))
                else:
                    runs.append(rng)
            dashed = []
            for u0, u1 in runs:
                dashed += _dashes(u0, u1, st.bay_edge_dash_m, st.bay_edge_gap_m, 'fit')
            for k, (u0, u1) in enumerate(solid):
                paint.append(Paint(f'{r.id}/edge_{side}/{k}', 'edge', st.edge_colour, lw, ref.sub(u0, u1, d), r.id))
            for k, (u0, u1) in enumerate(sorted(dashed)):
                paint.append(Paint(f'{r.id}/edge_{side}_dashed/{k}', 'edge_dashed', st.edge_colour, lw,
                                   ref.sub(u0, u1, d), r.id))
    for j in junctions:
        rad = j.corner_radius
        m = w + rad
        q = math.pi / 2.0
        # Fillets from the through road's edge line (y = w) into the side road's (x = -+w).
        paint.append(Paint(f'{j.id}/corner_a', 'corner', st.edge_colour, lw,
                           [_local_seg(j, -m, w, 0.0, rad * q, 1.0 / rad)], j.id))
        paint.append(Paint(f'{j.id}/corner_b', 'corner', st.edge_colour, lw,
                           [_local_seg(j, w, m, -q, rad * q, 1.0 / rad)], j.id))
        # Stop line across the approach lane (x in [-w, 0]), on the side road's side of the mouth
        # line, between the inner edges of the edge line and the centre line.
        sw = st.stop_width_m
        x0, x1 = -w + lw / 2.0, -lw / 2.0
        seg = _local_seg(j, x0, m + sw / 2.0, 0.0, x1 - x0, 0.0)
        pid = f'{j.id}/stop'
        paint.append(Paint(pid, 'stop', st.stop_colour, sw, [seg], j.id))
        approach = _approach_lane(j, pieces)
        stops.append(StopLine(pid, j.id, approach.id, approach.length - sw / 2.0,
                              j.s_mouth + (sw / 2.0 if j.side_end == 'start' else -sw / 2.0)))
    for g in course.parking:
        ref = refs[g.road]
        sign = -1.0 if g.side == 'right' else 1.0
        for k in range(g.count + 1):
            s = g.s + k * g.width
            x0, y0, _ = ref.pose(s, sign * w)
            x1, y1, _ = ref.pose(s, sign * (w + g.depth))
            paint.append(Paint(f'{g.id}/line/{k}', 'bay', st.bay_colour, lw,
                               [Seg(x0, y0, math.atan2(y1 - y0, x1 - x0), math.hypot(x1 - x0, y1 - y0))], g.id))
        paint.append(Paint(f'{g.id}/back', 'bay', st.bay_colour, lw,
                           ref.sub(g.s, g.s + g.count * g.width, sign * (w + g.depth)), g.id))
    return paint, stops


def _approach_lane(j: JunctionGeo, pieces) -> LanePiece:
    """The side road's lane that ends at the mouth line."""
    for p in pieces:
        if p.kind == 'lane' and p.road == j.side_road:
            if j.side_end == 'start' and p.direction == 'backward' and abs(p.s_start - j.s_mouth) < 1e-9:
                return p
            if j.side_end == 'end' and p.direction == 'forward' and abs(p.s_end - j.s_mouth) < 1e-9:
                return p
    raise CourseError(f'junction {j.id}: no approach lane found')


# ---------------------------------------------------------------------------
# Places
# ---------------------------------------------------------------------------

def _place(p, course, refs, lane_ranges, pieces, bays, w) -> ResolvedPlace:
    what = f'place {p.name}'
    if p.kind == 'pose':
        return ResolvedPlace(p.name, 'pose', (p.pose.x, p.pose.y, wrap(p.pose.yaw)))
    if p.kind == 'bay':
        b = next(b for b in bays if b.id == p.bay)
        return ResolvedPlace(p.name, 'bay', b.parked, bay=b.id)
    a, b = lane_ranges[p.road]
    if not a <= p.s <= b:
        raise CourseError(f'{what}: s={p.s} is outside the lanes of road {p.road} (s from {a:.3f} to {b:.3f})')
    if abs(p.offset) > w / 2.0:
        raise CourseError(f'{what}: offset {p.offset} m leaves the lane (at most {w / 2.0} m)')
    fwd = p.lane == 'forward'
    x, y, h = refs[p.road].pose(p.s, -w / 2.0 + p.offset if fwd else w / 2.0 - p.offset)
    yaw = h if fwd else h + math.pi
    piece = next(q for q in pieces if q.kind == 'lane' and q.road == p.road and q.direction == p.lane
                 and q.s_start - 1e-9 <= p.s <= q.s_end + 1e-9)
    # Station along the piece in its travel direction (the lane centre, so it differs from the
    # road station on arcs).
    rs = piece.s_start if fwd else piece.s_end
    s_lane = chain_length(refs[p.road].sub(min(rs, p.s), max(rs, p.s), -w / 2.0 if fwd else w / 2.0))
    return ResolvedPlace(p.name, 'lane', (x, y, wrap(yaw)), lane=piece.id, s_lane=s_lane)


# ---------------------------------------------------------------------------
# Checks: bays, hall clearance, markers
# ---------------------------------------------------------------------------

def _poly_signed_dist(px, py, poly):
    """Distance from a point to a convex polygon, negative inside."""
    inside = True
    best = math.inf
    n = len(poly)
    area = sum(poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1] for i in range(n))
    for i in range(n):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        t = max(0.0, min(1.0, ((px - ax) * ex + (py - ay) * ey) / L2))
        best = min(best, math.hypot(px - ax - t * ex, py - ay - t * ey))
        cr = ex * (py - ay) - ey * (px - ax)
        if (cr < 0) if area > 0 else (cr > 0):
            inside = False
    return -best if inside else best


def _polys_overlap(p, q, tol=1e-6):
    for poly in (p, q):
        n = len(poly)
        for i in range(n):
            (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
            nx, ny = -(by - ay), bx - ax
            L = math.hypot(nx, ny)
            nx, ny = nx / L, ny / L
            pa = [nx * x + ny * y for x, y in p]
            qa = [nx * x + ny * y for x, y in q]
            if min(pa) >= max(qa) - tol or min(qa) >= max(pa) - tol:
                return False
    return True


def object_polygon(o) -> List[Tuple[float, float]]:
    c, s = math.cos(o.yaw), math.sin(o.yaw)
    hx, hy = o.size[0] / 2.0, o.size[1] / 2.0
    return [(o.x + c * x - s * y, o.y + s * x + c * y) for x, y in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


def _lane_samples(lay: Layout):
    for p in lay.pieces:
        for x, y, _ in sample(p.segs):
            yield p, x, y


def _check_bays(lay: Layout, w):
    for i, b in enumerate(lay.bays):
        for c in lay.bays[i + 1:]:
            if _polys_overlap(b.polygon, c.polygon):
                raise CourseError(f'bay {b.id} and bay {c.id} overlap')
    for p, x, y in _lane_samples(lay):
        for b in lay.bays:
            dist = _poly_signed_dist(x, y, b.polygon)
            if dist < w / 2.0 - 1e-6:
                raise CourseError(f'bay {b.id} overlaps {p.kind} {p.id} (lane centre {dist:.3f} m from the bay, '
                                  f'needs {w / 2.0} m)')


def _check_hall(lay: Layout, w) -> Dict[str, float]:
    h = lay.course.hall
    if h is None:
        return {}
    objs = [(o.id, object_polygon(o)) for o in h.objects]
    for o, poly in objs:
        for x, y in poly:
            if not (h.x_min < x < h.x_max and h.y_min < y < h.y_max):
                raise CourseError(f'hall object {o} is not inside the hall')
    items = []   # (name, half width, points)
    for p in lay.pieces:
        items.append((f'{p.kind} {p.id}', w / 2.0, [(x, y) for x, y, _ in sample(p.segs)]))
    for p in lay.paint:
        items.append((f'line {p.id}', p.width / 2.0, [(x, y) for x, y, _ in sample(p.segs)]))
    for b in lay.bays:
        pts = []
        for i in range(4):
            (ax, ay), (bx, by) = b.polygon[i], b.polygon[(i + 1) % 4]
            n = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / SAMPLE_M)))
            pts += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n)]
        items.append((f'bay {b.id}', 0.0, pts))
    wall_min, obj_min = math.inf, math.inf
    for name, half, pts in items:
        for x, y in pts:
            dw = min(x - h.x_min, h.x_max - x, y - h.y_min, h.y_max - y) - half
            wall_min = min(wall_min, dw)
            if dw < CLEARANCE_M - 1e-9:
                raise CourseError(f'{name}: {dw:.3f} m from a wall of the hall at ({x:.3f}, {y:.3f}), '
                                  f'needs {CLEARANCE_M} m')
            for o, poly in objs:
                do = _poly_signed_dist(x, y, poly) - half
                obj_min = min(obj_min, do)
                if do < CLEARANCE_M - 1e-9:
                    raise CourseError(f'{name}: {do:.3f} m from hall object {o} at ({x:.3f}, {y:.3f}), '
                                      f'needs {CLEARANCE_M} m')
    return {'min_clearance_to_walls_m': wall_min, 'min_clearance_to_objects_m': obj_min}


def _plate_points(m, half, n=10):
    """Top view of a marker's plate: points along it (it stands across its facing direction)."""
    tx, ty = -math.sin(m.facing), math.cos(m.facing)
    return [(m.x + t * tx, m.y + t * ty) for t in (half * (2.0 * k / n - 1.0) for k in range(n + 1))]


def _check_markers(lay: Layout, w, lw):
    c = lay.course
    road_half = w / 2.0 + lw / 2.0   # from a lane centre to the outer edge of its edge line
    half = marker_plate_m(c) / 2.0
    lane_pts = list(_lane_samples(lay))
    for m in c.markers:
        what = f'marker {m.id}'
        for p, x, y in lane_pts:
            if math.hypot(m.x - x, m.y - y) < road_half + MARKER_GAP_M - 1e-9:
                raise CourseError(f'{what}: at ({m.x}, {m.y}) it is on or next to {p.kind} {p.id}; keep it '
                                  f'{MARKER_GAP_M} m outside the road')
        for b in lay.bays:
            if _poly_signed_dist(m.x, m.y, b.polygon) < MARKER_GAP_M - 1e-9:
                raise CourseError(f'{what}: in or next to bay {b.id}')
        if c.hall is not None:
            h = c.hall
            if min(m.x - h.x_min, h.x_max - m.x, m.y - h.y_min, h.y_max - m.y) < MARKER_GAP_M - 1e-9:
                raise CourseError(f'{what}: not inside the hall ({MARKER_GAP_M} m from the walls)')
            for o in h.objects:
                if _poly_signed_dist(m.x, m.y, object_polygon(o)) < MARKER_GAP_M - 1e-9:
                    raise CourseError(f'{what}: in or next to hall object {o.id}')

        # The whole plate (black square plus white margin) stays off the road
        # surface, the bays, the walls and the objects.
        for px_, py_ in _plate_points(m, half):
            for p, x, y in lane_pts:
                if math.hypot(px_ - x, py_ - y) < road_half + PLATE_GAP_M - 1e-9:
                    raise CourseError(f'{what}: its plate ({2 * half:.3f} m wide) reaches over {p.kind} {p.id} '
                                      f'or within {PLATE_GAP_M} m of it')
            for b in lay.bays:
                if _poly_signed_dist(px_, py_, b.polygon) < PLATE_GAP_M - 1e-9:
                    raise CourseError(f'{what}: its plate reaches over bay {b.id} or within {PLATE_GAP_M} m of it')
            if c.hall is not None:
                h = c.hall
                if min(px_ - h.x_min, h.x_max - px_, py_ - h.y_min, h.y_max - py_) < PLATE_GAP_M - 1e-9:
                    raise CourseError(f'{what}: its plate reaches into a wall')
                for o in h.objects:
                    if _poly_signed_dist(px_, py_, object_polygon(o)) < PLATE_GAP_M - 1e-9:
                        raise CourseError(f'{what}: its plate reaches into hall object {o.id}')


# ---------------------------------------------------------------------------
# Marker visibility (design aid and tests; same camera as the simulated rover)
# ---------------------------------------------------------------------------

def camera_pose(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * CAMERA_X_M - s * CAMERA_Y_M, y + s * CAMERA_X_M + c * CAMERA_Y_M, yaw


def _segments_cross(p1, p2, q1, q2):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = orient(q1, q2, p1), orient(q1, q2, p2)
    d3, d4 = orient(p1, p2, q1), orient(p1, p2, q2)
    return d1 * d2 < 0 and d3 * d4 < 0


def visible_markers(course: Course, x: float, y: float, yaw: float) -> List[Tuple[int, float]]:
    """Markers the rover's camera sees from base_link pose (x, y, yaw): [(id, distance)].

    Visible: within max_range_m of the camera, all four corners of the black
    square inside the 640x480 image with VIEW_MARGIN_PX to spare (pinhole,
    level camera), seen from the front at most MAX_VIEW_ANGLE off the
    marker's normal, and the line of sight not blocked by a hall object.
    """
    cx, cy, cyaw = camera_pose(x, y, yaw)
    f = (CAMERA_W_PX / 2.0) / math.tan(CAMERA_HFOV / 2.0)
    objs = [object_polygon(o) for o in course.hall.objects] if course.hall else []
    out = []
    c, s = math.cos(cyaw), math.sin(cyaw)
    half = course.size_m / 2.0
    for m in course.markers:
        dx, dy, dz = m.x - cx, m.y - cy, m.z - CAMERA_Z_M
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist > course.max_range_m:
            continue
        nx, ny = math.cos(m.facing), math.sin(m.facing)
        cos_view = (-dx * nx - dy * ny) / math.hypot(dx, dy)
        if cos_view < math.cos(MAX_VIEW_ANGLE):
            continue
        tx, ty = -ny, nx
        ok = True
        for a, b in ((half, half), (half, -half), (-half, half), (-half, -half)):
            px, py, pz = m.x + a * tx - cx, m.y + a * ty - cy, m.z + b - CAMERA_Z_M
            fwd, left = c * px + s * py, -s * px + c * py
            if fwd < 0.05:
                ok = False
                break
            u = CAMERA_W_PX / 2.0 - f * left / fwd
            v = CAMERA_H_PX / 2.0 - f * pz / fwd
            if not (VIEW_MARGIN_PX <= u <= CAMERA_W_PX - VIEW_MARGIN_PX
                    and VIEW_MARGIN_PX <= v <= CAMERA_H_PX - VIEW_MARGIN_PX):
                ok = False
                break
        if not ok:
            continue
        for poly in objs:
            if any(_segments_cross((cx, cy), (m.x, m.y), poly[i], poly[(i + 1) % 4]) for i in range(4)):
                ok = False
                break
        if ok:
            out.append((m.id, dist))
    return out


def localisable(course: Course, seen: List[Tuple[int, float]], min_baseline: float = 0.5) -> bool:
    """At least two of the seen markers at least min_baseline apart (course_localizer's default)."""
    pos = {m.id: (m.x, m.y) for m in course.markers}
    ids = [i for i, _ in seen]
    return any(math.dist(pos[a], pos[b]) >= min_baseline for k, a in enumerate(ids) for b in ids[k + 1:])


# ---------------------------------------------------------------------------
# Lane map (JSON)
# ---------------------------------------------------------------------------

LANE_MAP_FORMAT = 1


def _pts(segs):
    return [[r4(x), r4(y)] for x, y, _ in sample(segs)]


def lane_map(lay: Layout) -> dict:
    c = lay.course
    st = c.style
    pieces = []
    for p in lay.pieces:
        pieces.append({
            'id': p.id, 'kind': p.kind, 'road': p.road, 'direction': p.direction, 'junction': p.junction,
            'turn': p.turn, 's_start': None if p.s_start is None else r4(p.s_start),
            's_end': None if p.s_end is None else r4(p.s_end),
            'width': r4(p.width), 'length': r4(p.length),
            'min_radius': None if math.isinf(p.min_radius) else r4(p.min_radius),
            'predecessors': sorted(p.predecessors), 'successors': sorted(p.successors), 'opposite': p.opposite,
            'segments': [s.as_dict() for s in p.segs], 'centre': _pts(p.segs)})
    lines = [{'id': p.id, 'type': p.type, 'colour': st.colour_name(p.rgb), 'rgb': list(p.rgb),
              'width': r4(p.width), 'owner': p.owner, 'length': r4(chain_length(p.segs)), 'points': _pts(p.segs)}
             for p in lay.paint]
    out = {
        'format': LANE_MAP_FORMAT,
        'generator': 'course_map',
        'course': c.name,
        'frame_id': c.frame_id,
        'units': 'metres, radians (yaw from +x, counter-clockwise)',
        'conventions': 'right-hand traffic; forward lane on the right of the road centre line; '
                       'stations s along the road centre line; polylines at most %.2f m apart' % SAMPLE_M,
        'style': {'lane_width': st.lane_width_m, 'line_width': st.line_width_m,
                  'centre_dash': st.centre_dash_m, 'centre_gap': st.centre_gap_m, 'stop_width': st.stop_width_m,
                  'bay_edge_dash': st.bay_edge_dash_m, 'bay_edge_gap': st.bay_edge_gap_m},
        'roads': [{'id': r.id, 'closed': r.closed, 'length': r4(lay.refs[r.id].length),
                   'lane_s': [r4(v) for v in lay.lane_ranges[r.id]],
                   'segments': [s.as_dict() for s in lay.refs[r.id].segs]} for r in c.roads],
        'junctions': [{'id': j.id, 'type': 'T', 'through': j.through, 'side_road': j.side_road,
                       'side_end': j.side_end, 'side': j.side, 'corner_radius': r4(j.corner_radius),
                       'point': [r4(j.point[0]), r4(j.point[1])], 's_through': r4(j.s_through),
                       'split_s': [r4(v) for v in j.split], 'mouth_s': r4(j.s_mouth),
                       'connectors': j.connectors} for j in lay.junctions],
        'pieces': pieces,
        'lines': lines,
        'stop_lines': [{'id': s.id, 'junction': s.junction, 'lane': s.lane, 's_lane': r4(s.s_lane),
                        's_road': r4(s.s_road), 'width': r4(c.style.stop_width_m)} for s in lay.stop_lines],
        'bays': [{'id': b.id, 'group': b.group, 'kind': b.kind, 'road': b.road, 'side': b.side,
                  'polygon': [[r4(x), r4(y)] for x, y in b.polygon],
                  'parked_pose': {'x': r4(b.parked[0]), 'y': r4(b.parked[1]), 'yaw': r6(b.parked[2])}}
                 for b in lay.bays],
        'places': [{'name': p.name, 'kind': p.kind, 'x': r4(p.pose[0]), 'y': r4(p.pose[1]), 'yaw': r6(p.pose[2]),
                    'lane': p.lane, 's_lane': None if p.s_lane is None else r4(p.s_lane), 'bay': p.bay}
                   for p in lay.places],
        'markers': {'dictionary': c.dictionary, 'size': c.size_m, 'max_range': c.max_range_m,
                    'list': [{'id': m.id, 'x': r4(m.x), 'y': r4(m.y), 'z': r4(m.z), 'facing': r6(wrap(m.facing))}
                             for m in sorted(c.markers, key=lambda m: m.id)]},
    }
    if c.hall is not None:
        h = c.hall
        out['hall'] = {'x_min': h.x_min, 'x_max': h.x_max, 'y_min': h.y_min, 'y_max': h.y_max,
                       'wall_height': h.wall_height_m, 'wall_thickness': h.wall_thickness_m,
                       'objects': [{'id': o.id, 'kind': o.kind, 'x': r4(o.x), 'y': r4(o.y), 'yaw': r6(o.yaw),
                                    'size': [r4(v) for v in o.size],
                                    'polygon': [[r4(x), r4(y)] for x, y in object_polygon(o)]}
                                   for o in h.objects]}
    return out


_NUM_LIST = re.compile(r'\[\s*(-?[\d.e+-]+(?:,\s*-?[\d.e+-]+)*)\s*\]')
_PAIR_LIST = re.compile(r'\[\s*(\[[^\[\]]*\](?:,\s*\[[^\[\]]*\])*)\s*\]')
_STR_LIST = re.compile(r'\[\s*("[^"]*"(?:,\s*"[^"]*")*)\s*\]')


def dumps(obj: dict) -> str:
    """JSON with an indented structure but numbers and point lists on one line."""
    s = json.dumps(obj, indent=1, ensure_ascii=True)
    s = _NUM_LIST.sub(lambda m: '[' + ', '.join(v.strip() for v in m.group(1).split(',')) + ']', s)
    s = _PAIR_LIST.sub(lambda m: '[' + ', '.join(re.sub(r'\s+', '', v) for v in
                                                 re.findall(r'\[[^\[\]]*\]', m.group(1))) + ']', s)
    s = _STR_LIST.sub(lambda m: '[' + ', '.join(re.findall(r'"[^"]*"', m.group(1))) + ']', s)
    return s + '\n'
