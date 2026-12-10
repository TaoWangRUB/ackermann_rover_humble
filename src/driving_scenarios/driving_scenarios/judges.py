"""Verdicts on recorded samples (pure, no ROS).

Every distance is taken at base_link (the rear axle centre, the Gazebo model frame of the
rover) from Gazebo's true pose in the course frame, along and across a heading: base_link's
own, or for a stop the target's. A verdict gives the measured value, the limit and PASS or
FAIL; values that are always reported (estimate error, lane deviation per section,
clearance per Nav2 recovery) come with them.

New verdicts go into VERDICTS: a function (expect value, JudgeInput) -> list of Verdict.
"""

import math
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from course_map.geometry import ROVER_FRONT_M, ROVER_HALF_WIDTH_M, ROVER_REAR_M
from course_map.lane_deviation import percentile, stop_error as _stop_error, summarise

from .scenario import STRETCH_REACH_M, LaneStretch, ParamRef, Pose, Trigger, trigger_text
from .triggers import STAND_STILL_SPEED_MPS, Snapshot, StandStillClock, trigger_true

# Lane deviation counts samples faster than this, as scripts/lane_deviation.py of course_map
# does: a rover that stands or creeps says nothing about how it keeps its lane.
MOVING_SPEED_MPS = 0.05

# Goal states that end a goal (rover.GoalState.done), as a goal condition sees them.
GOAL_DONE = ('succeeded', 'aborted', 'canceled', 'rejected', 'lost')


@dataclass
class Sample:
    t: float                  # sim s
    x: float                  # base_link, course frame, Gazebo's true pose
    y: float
    yaw: float                # rad
    roll: float               # rad
    pitch: float              # rad
    speed: float              # m/s over the step from the previous sample
    step: float               # m of path since the previous sample (0 below the stand-still speed)
    forward: float            # m of that path along base_link's heading (negative: backward)
    act: str = ''
    piece: Optional[str] = None
    section: Optional[str] = None        # straight / curve / junction
    offset: Optional[float] = None       # from the centre of the lane it is on, left positive
    state: Optional[str] = None          # the localizer's position state
    est_along: Optional[float] = None    # stack's base_link minus the true one, along the true heading
    est_across: Optional[float] = None   # ... and across it, left positive
    goal: Optional[str] = None           # status of the act's goal at that time
    recoveries: Optional[int] = None     # Nav2's number_of_recoveries for the act's goal
    entities: Dict[str, Tuple[float, float, float]] = field(default_factory=dict)  # id -> true pose


@dataclass
class Verdict:
    key: str
    measured: Any
    limit: str                # as printed, e.g. '<= 0.089' or '= succeeded'
    passed: bool
    note: str = ''
    extra: Dict[str, Any] = field(default_factory=dict)   # inputs of a computed limit

    def as_dict(self) -> Dict[str, Any]:
        m = round(self.measured, 4) if isinstance(self.measured, float) else self.measured
        out = {'key': self.key, 'measured': m, 'limit': self.limit,
               'result': 'PASS' if self.passed else 'FAIL', 'note': self.note}
        out.update({k: round(v, 4) if isinstance(v, float) else v for k, v in self.extra.items()})
        return out

    def measured_text(self) -> str:
        if isinstance(self.measured, float):
            return f'{self.measured:+.3f}' if self.key.startswith(('stop_error', 'estimate')) \
                else f'{self.measured:.3f}'
        return '-' if self.measured is None else str(self.measured)


@dataclass
class JudgeInput:
    samples: Sequence[Sample]            # of the act (or the story)
    t0: float                            # sim s at its start
    t1: float                            # sim s at its end
    target: Optional[Pose] = None        # the act's acquire_position target
    goal: Optional[Dict[str, Any]] = None   # {'status', 'error_code', 'error_msg'} of the act's goal
    events: Dict[str, float] = field(default_factory=dict)   # event -> sim s it fired
    boxes: Dict[str, Tuple[float, float]] = field(default_factory=dict)   # entity -> (length, width)
    event_speeds: Dict[str, float] = field(default_factory=dict)   # event -> true speed then (m/s)
    params: Dict[str, Any] = field(default_factory=dict)   # 'node/name' -> stack parameter value


# ---------------------------------------------------------------------------
# Measures
# ---------------------------------------------------------------------------

def stop_error(s: Sample, target: Pose) -> Tuple[float, float, float]:
    """(along, across, heading difference) of base_link against the target: along the target's
    heading (+ past it), across it (+ left of it), rover yaw - target yaw."""
    return _stop_error(s.x, s.y, s.yaw, target.x, target.y, target.yaw)


def lane_deviation(samples: Sequence[Sample]) -> Dict[str, Any]:
    """Distance of base_link from the centre of the lane or connector it is on, samples while
    moving faster than MOVING_SPEED_MPS: all, and per section (straight, curve, junction)."""
    devs: Dict[str, List[float]] = {}
    for s in samples:
        if s.speed > MOVING_SPEED_MPS and s.offset is not None:
            devs.setdefault(s.section or 'unknown', []).append(s.offset)
    allv = [abs(v) for vs in devs.values() for v in vs]
    out: Dict[str, Any] = {'n': len(allv)}
    if allv:
        out.update(mean_m=sum(allv) / len(allv), p95_m=percentile(allv, 0.95), max_m=max(allv))
    out['sections'] = summarise(devs)
    return out


def travelled_m(samples: Sequence[Sample]) -> float:
    return sum(s.step for s in samples)


def backward_m(samples: Sequence[Sample]) -> Tuple[float, Optional[float]]:
    """Longest path driven against base_link's heading (one stretch: it ends when the rover
    drives forward; standing does not end it) and the sim time that stretch began."""
    longest, cur, start, longest_start = 0.0, 0.0, None, None
    for s in samples:
        if s.step <= 0.0:
            continue
        if s.forward < 0.0:
            if cur == 0.0:
                start = s.t
            cur += s.step
            if cur > longest:
                longest, longest_start = cur, start
        else:
            cur = 0.0
    return longest, longest_start


def moved_m(samples: Sequence[Sample]) -> float:
    """Largest distance of base_link from where it stood at the first sample."""
    if not samples:
        return 0.0
    x0, y0 = samples[0].x, samples[0].y
    return max(math.hypot(s.x - x0, s.y - y0) for s in samples)


def stop_distance(samples: Sequence[Sample], t_event: float) -> Tuple[float, Optional[float]]:
    """Path driven after the event until the rover stands (true speed below the stand-still
    speed), and the sim time it stood (None: it did not stand before the samples end)."""
    path = 0.0
    for s in samples:
        if s.t <= t_event:
            continue
        if s.speed < STAND_STILL_SPEED_MPS:
            return path, s.t
        path += s.step
    return path, None


def stop_limit(v: float, decel: float, latency: float) -> float:
    """Distance to stand from speed v: the latency at v, then a constant deceleration."""
    return v * v / (2.0 * decel) + v * latency


def resolve_limit(value: Any, params: Dict[str, Any]) -> Tuple[Optional[float], str]:
    """A limit's input: a number, or the size of a stack parameter read at run time.
    Returns (value or None when the parameter was not read, how it was found)."""
    if isinstance(value, ParamRef):
        v = params.get(value.key)
        if value.index is not None:
            v = v[value.index] if isinstance(v, (list, tuple)) and len(v) > value.index else None
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            return None, f'{value.text()} not read'
        return abs(float(v)), f'{value.text()} = {v:g}'
    return float(value), f'{value:g}'


def sample_at(samples: Sequence[Sample], t: float) -> Optional[Sample]:
    """The last sample at or before sim time t."""
    best = None
    for s in samples:
        if s.t > t + 1e-9:
            break
        best = s
    return best


def first_motion_after(samples: Sequence[Sample], t: float) -> Optional[float]:
    """Sim seconds from t until the rover moves (true speed at the stand-still speed or more)."""
    for s in samples:
        if s.t > t and s.speed >= STAND_STILL_SPEED_MPS:
            return s.t - t
    return None


def first_sample_where(samples: Sequence[Sample], t0: float, trigger: Trigger) -> Optional[Sample]:
    """The first sample of an act at which a trigger holds, its conditions counted as the
    runner counts them for the act's events: path and stand-still clock from the act's start
    (sim time t0), the goal's end state and the localizer state as each sample recorded them."""
    still = StandStillClock(t0)
    travelled = 0.0
    for s in samples:
        if s.t <= t0:
            continue
        travelled += s.step
        snap = Snapshot(elapsed_s=s.t - t0, traveled_m=travelled, still_s=still.update(s.t, s.speed),
                        goal=s.goal if s.goal in GOAL_DONE else None, position_state=s.state)
        if trigger_true(trigger, snap):
            return s
    return None


def forward_after_stop(samples: Sequence[Sample], t0: float, stop: Trigger,
                       boxes: Dict[str, Tuple[float, float]]) -> Optional[Dict[str, Any]]:
    """How far base_link got ahead of the place of the first stop while a box was there.

    The first stop is the first sample at which the trigger `stop` holds; ahead is along the
    heading the rover stood with. Samples after the stop count while a box is in them (once
    the box is gone the rover may drive on). Backing up is allowed: only a position ahead of
    the stop counts, 0 when the rover never got past it. None: the trigger never held."""
    st = first_sample_where(samples, t0, stop)
    if st is None:
        return None
    c, s_ = math.cos(st.yaw), math.sin(st.yaw)
    out = {'value_m': 0.0, 't': st.t, 'x': st.x, 'y': st.y, 'stop_t': st.t, 'stop_x': st.x, 'stop_y': st.y,
           'box_at_stop': any(e in boxes for e in st.entities), 'counted': 0}
    for s in samples:
        if s.t <= st.t or not any(e in boxes for e in s.entities):
            continue
        out['counted'] += 1
        ahead = (s.x - st.x) * c + (s.y - st.y) * s_
        if ahead > out['value_m']:
            out.update(value_m=ahead, t=s.t, x=s.x, y=s.y)
    return out


def position_states(samples: Sequence[Sample]) -> Dict[str, int]:
    out: Dict[str, int] = {}
    for s in samples:
        k = s.state or 'no status'
        out[k] = out.get(k, 0) + 1
    return out


def estimate_error(samples: Sequence[Sample]) -> Dict[str, Any]:
    along = [abs(s.est_along) for s in samples if s.est_along is not None]
    across = [abs(s.est_across) for s in samples if s.est_across is not None]
    out: Dict[str, Any] = {'n': len(along)}
    if along:
        out.update(along_p95_m=percentile(along, 0.95), along_max_m=max(along),
                   across_p95_m=percentile(across, 0.95), across_max_m=max(across))
    return out


def tilt_deg(samples: Sequence[Sample]) -> Tuple[float, Optional[float]]:
    """Largest roll or pitch (deg) and its sim time."""
    best, at = 0.0, None
    for s in samples:
        v = math.degrees(max(abs(s.roll), abs(s.pitch)))
        if at is None or v > best:
            best, at = v, s.t
    return best, at


# ---------------------------------------------------------------------------
# Clearance between the rover's outline and a box
# ---------------------------------------------------------------------------

def _rect(x, y, yaw, front, rear, half_width):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = ((front, half_width), (-rear, half_width), (-rear, -half_width), (front, -half_width))
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def rover_outline(x: float, y: float, yaw: float):
    """The rover's outer rectangle from base_link (course_map.geometry's rover size)."""
    return _rect(x, y, yaw, ROVER_FRONT_M, ROVER_REAR_M, ROVER_HALF_WIDTH_M)


def box_outline(x: float, y: float, yaw: float, length: float, width: float):
    """A box footprint: length along its heading, centred on (x, y)."""
    return _rect(x, y, yaw, length / 2.0, length / 2.0, width / 2.0)


def _point_segment(px, py, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]
    L2 = ex * ex + ey * ey
    t = 0.0 if L2 == 0.0 else max(0.0, min(1.0, ((px - a[0]) * ex + (py - a[1]) * ey) / L2))
    return math.hypot(px - a[0] - t * ex, py - a[1] - t * ey)


def polygon_distance(p, q) -> float:
    """Distance between two convex polygons; when they overlap, minus the depth of the overlap
    (the smallest push along an edge normal that separates them). Touching gives 0."""
    overlap = math.inf
    for poly in (p, q):
        n = len(poly)
        for i in range(n):
            (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
            nx, ny = -(by - ay), bx - ax
            L = math.hypot(nx, ny)
            if L == 0.0:
                continue
            nx, ny = nx / L, ny / L
            pa = [nx * x + ny * y for x, y in p]
            qa = [nx * x + ny * y for x, y in q]
            overlap = min(overlap, min(max(pa), max(qa)) - max(min(pa), min(qa)))
    if overlap > 0.0:
        return -overlap
    # Separated (or touching): the nearest points are a corner of one and an edge of the other.
    best = math.inf
    for a, b in ((p, q), (q, p)):
        for px, py in a:
            for i in range(len(b)):
                best = min(best, _point_segment(px, py, b[i], b[(i + 1) % len(b)]))
    return best


def clearance(s: Sample, boxes: Dict[str, Tuple[float, float]]) -> Optional[Tuple[float, str]]:
    """(smallest distance, entity) between the rover outline and the boxes in a sample."""
    best = None
    rv = None
    for eid, pose in s.entities.items():
        if eid not in boxes:
            continue
        rv = rv or rover_outline(s.x, s.y, s.yaw)
        d = polygon_distance(rv, box_outline(pose[0], pose[1], pose[2], *boxes[eid]))
        if best is None or d < best[0]:
            best = (d, eid)
    return best


def min_clearance(samples: Sequence[Sample], boxes: Dict[str, Tuple[float, float]]) -> Optional[Dict[str, Any]]:
    """The smallest clearance over the samples: value (m, <= 0 is contact), entity, where."""
    best = None
    for s in samples:
        c = clearance(s, boxes)
        if c is not None and (best is None or c[0] < best['value_m']):
            best = {'value_m': c[0], 'entity': c[1], 't': s.t, 'x': s.x, 'y': s.y,
                    'yaw_deg': math.degrees(s.yaw)}
    return best


def clearance_by_recovery(samples: Sequence[Sample], boxes) -> List[Dict[str, Any]]:
    """Smallest clearance while Nav2's recovery count had each value: the clearance before
    the first recovery and after each one (each recovery is followed by a retry)."""
    out: Dict[int, Dict[str, Any]] = {}
    for s in samples:
        if s.recoveries is None:
            continue
        c = clearance(s, boxes)
        if c is None:
            continue
        cur = out.get(s.recoveries)
        if cur is None or c[0] < cur['min_clearance_m']:
            out[s.recoveries] = {'recoveries': s.recoveries, 'min_clearance_m': c[0], 'entity': c[1],
                                 't': s.t, 'x': s.x, 'y': s.y}
    return [out[k] for k in sorted(out)]


# ---------------------------------------------------------------------------
# The rover's outline against a named lane (corner_offset)
# ---------------------------------------------------------------------------

def _project(pts, x, y) -> Tuple[float, float, float, bool]:
    """Nearest point of a polyline [(x, y, s)] to (x, y): (distance, signed offset left of
    the polyline's direction, s there, whether the point lies past one of the polyline's ends).
    The offset is taken across the nearest segment's line, so a point just past an end still
    gets its sideways offset."""
    best = None
    last = len(pts) - 2
    for i, ((ax, ay, as_), (bx, by, bs)) in enumerate(zip(pts, pts[1:])):
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        u = 0.0 if L2 == 0.0 else ((x - ax) * ex + (y - ay) * ey) / L2
        uc = min(1.0, max(0.0, u))
        d = math.hypot(x - ax - uc * ex, y - ay - uc * ey)
        if best is None or d < best[0]:
            off = 0.0 if L2 == 0.0 else (ex * (y - ay) - ey * (x - ax)) / math.sqrt(L2)
            past = (i == 0 and u < 0.0) or (i == last and u > 1.0)
            best = (d, off, as_ + uc * (bs - as_), past)
    return best


def corner_offsets(samples: Sequence[Sample], stretch: LaneStretch) -> Dict[str, Any]:
    """How far the corners of the rover's outline got from a named lane's centre, over the
    samples whose base_link is on the stretch (its nearest point on the lane's centre line lies
    between from_s and to_s, and it is within STRETCH_REACH_M of it). Offsets are across the
    lane, left of its travel direction positive: 'left_m' is the largest offset of any corner
    to the left, 'right_m' the largest to the right (as a positive number). Also reported: the
    path driven while a corner was beyond the inner face of the line on the lane's left (on a
    two-lane road the centre line) and the road stations of the first and last such sample."""
    pts = stretch.points
    out: Dict[str, Any] = {'n': 0, 'far': 0, 'left_m': None, 'right_m': None,
                           'beyond_left_line_m': 0.0, 'beyond_left_line_from_s': None,
                           'beyond_left_line_to_s': None}
    for s in samples:
        p = _project(pts, s.x, s.y)
        if p[3]:
            continue          # base_link before or after the stretch
        if p[0] > STRETCH_REACH_M:
            out['far'] += 1
            continue
        out['n'] += 1
        offs = [_project(pts, cx, cy)[1] for cx, cy in rover_outline(s.x, s.y, s.yaw)]
        left, right = max(offs), -min(offs)
        if out['left_m'] is None or left > out['left_m']:
            out.update(left_m=left, left_t=s.t, left_s=p[2])
        if out['right_m'] is None or right > out['right_m']:
            out.update(right_m=right, right_t=s.t, right_s=p[2])
        if left > stretch.left_line_face_m:
            out['beyond_left_line_m'] += s.step
            if out['beyond_left_line_from_s'] is None:
                out['beyond_left_line_from_s'] = p[2]
            out['beyond_left_line_to_s'] = p[2]
    return out


# ---------------------------------------------------------------------------
# Verdicts
# ---------------------------------------------------------------------------

def _le(key, value, limit, unit='', note=''):
    if value is None:
        return Verdict(key, None, f'<= {limit:g}{unit}', False, note or 'not measured')
    return Verdict(key, value, f'<= {limit:g}{unit}', value <= limit + 1e-12, note)


def _v_goal(want, inp: JudgeInput):
    status = (inp.goal or {}).get('status') or 'no result'
    return [Verdict('goal', status, f'= {want}', status == want)]


def _v_error_code(want, inp: JudgeInput):
    code = (inp.goal or {}).get('error_code')
    return [Verdict('error_code', code, f'= {want}', code == want)]


def _v_reason(want, inp: JudgeInput):
    msg = (inp.goal or {}).get('error_msg') or ''
    short = msg if len(msg) <= 60 else msg[:57] + '...'
    return [Verdict('reason_contains', repr(short), f'contains {want!r}', want in msg)]


def _v_stop_error(limits, inp: JudgeInput):
    if not inp.samples or inp.target is None:
        return [Verdict(f'stop_error.{k}', None, f'|x| <= {v:g}', False, 'no samples') for k, v in limits.items()]
    along, across, dyaw = stop_error(inp.samples[-1], inp.target)
    values = {'along_m': along, 'across_m': across, 'yaw_deg': math.degrees(dyaw)}
    return [Verdict(f'stop_error.{k}', values[k], f'|x| <= {v:g}', abs(values[k]) <= v + 1e-12)
            for k, v in limits.items()]


def _v_lane_deviation(limits, inp: JudgeInput):
    d = lane_deviation(inp.samples)
    out = []
    for k, v in limits.items():
        note = '' if d['n'] else 'no samples while moving'
        out.append(_le(f'lane_deviation.{k}', d.get(k), v, note=note))
    return out


def _v_backward(limit, inp: JudgeInput):
    v, t = backward_m(inp.samples)
    return [_le('backward_m', v, limit, note='' if t is None else f'from sim {t:.1f} s')]


def _v_moved(limit, inp: JudgeInput):
    return [_le('moved_m', moved_m(inp.samples), limit)]


def _v_stop_distance(spec, inp: JudgeInput):
    """Path from the event until the rover stands, against v^2 / (2 decel) + v latency with v
    the true speed at the event."""
    ev = spec['after']
    key = f'stop_distance after {ev}'
    formula = 'v^2/(2 decel) + v latency'
    if ev not in inp.events:
        return [Verdict(key, None, f'<= {formula}', False, f'event {ev} did not fire')]
    path, stood = stop_distance(inp.samples, inp.events[ev])
    v = inp.event_speeds.get(ev)
    decel, dtext = resolve_limit(spec['decel_mps2'], inp.params)
    lat, ltext = resolve_limit(spec['latency_s'], inp.params)
    if v is None or decel is None or lat is None or decel <= 0.0:
        why = [t for t in (dtext, ltext) if 'not read' in t] or ['no speed at the event']
        if decel is not None and decel <= 0.0:
            why = [f'deceleration {dtext} is not above 0']
        return [Verdict(key, path, f'<= {formula}', False, '; '.join(why))]
    limit = stop_limit(v, decel, lat)
    extra = {'speed_mps': v, 'limit_m': limit, 'decel_mps2': decel, 'latency_s': lat,
             # the latency this stop would have needed (with the same deceleration)
             'latency_used_s': (path - v * v / (2.0 * decel)) / v if v > 0.0 else None}
    note = f'v {v:.3f} m/s at the event; {v:.3f}^2/(2*{decel:g}) + {v:.3f}*{lat:g} ({dtext}; latency {ltext})'
    if stood is None:
        return [Verdict(key, path, f'<= {limit:.3f}', False, note + '; the rover did not stand before the act ended',
                        extra)]
    return [Verdict(key, path, f'<= {limit:.3f}', path <= limit + 1e-12,
                    note + f'; stood {stood - inp.events[ev]:.1f} s after the event', extra)]


def _v_clearance_at(spec, inp: JudgeInput):
    """Clearance to the nearest box in the sample at which an event fired (with stand_still
    in the event's trigger: the clearance of the rover's stop)."""
    ev = spec['event']
    key = f'clearance at {ev}'
    if ev not in inp.events:
        return [Verdict(key, None, f'<= {spec["max_m"]:g}', False, f'event {ev} did not fire')]
    s = sample_at(inp.samples, inp.events[ev])
    c = clearance(s, inp.boxes) if s is not None else None
    if c is None:
        return [Verdict(key, None, f'<= {spec["max_m"]:g}', False, 'no box in the sample at the event')]
    moving = '' if s.speed < STAND_STILL_SPEED_MPS else f'; the rover moved at {s.speed:.2f} m/s'
    return [Verdict(key, c[0], f'<= {spec["max_m"]:g}', c[0] <= spec['max_m'] + 1e-12,
                    f'{c[1]} at sim {s.t:.1f} s, base_link ({s.x:.2f}, {s.y:.2f}){moving}')]


def _v_position_state(want, inp: JudgeInput):
    states = position_states(inp.samples)
    n = sum(states.values())
    good = states.get(want, 0)
    others = ', '.join(f'{k} {v}' for k, v in sorted(states.items()) if k != want)
    return [Verdict('position_state', f'{good} of {n} samples {want}', f'all {want}', n > 0 and good == n,
                    others and f'others: {others}')]


def _v_estimate(limits, inp: JudgeInput):
    e = estimate_error(inp.samples)
    return [_le(f'estimate_error.{k}', e.get(k), v, note='' if e['n'] else 'no estimate (TF course -> base_link)')
            for k, v in limits.items()]


def _v_duration(limit, inp: JudgeInput):
    return [_le('duration_s', inp.t1 - inp.t0, limit)]


def _v_tilt(limit, inp: JudgeInput):
    v, t = tilt_deg(inp.samples)
    return [_le('tilt_deg', v if t is not None else None, limit)]


def _v_clearance(limit, inp: JudgeInput):
    c = min_clearance(inp.samples, inp.boxes)
    if c is None:
        return [Verdict('min_clearance_m', None, f'>= {limit:g}', False, 'no box in the samples')]
    note = f'{c["entity"]} at sim {c["t"]:.1f} s, base_link ({c["x"]:.2f}, {c["y"]:.2f})'
    return [Verdict('min_clearance_m', c['value_m'], f'>= {limit:g}', c['value_m'] >= limit - 1e-12, note)]


def _v_forward_after_stop(spec, inp: JudgeInput):
    """Largest distance base_link got ahead of the place of the first stop while a box was
    there (a recovery may back up; driving on towards the box past that place may not)."""
    key, limit = 'forward_after_stop', spec['max_m']
    f = forward_after_stop(inp.samples, inp.t0, spec['stop'], inp.boxes)
    if f is None:
        return [Verdict(key, None, f'<= {limit:g}', False,
                        f'no first stop: the trigger {trigger_text(spec["stop"])} did not hold')]
    note = f'first stop at sim {f["stop_t"]:.1f} s, base_link ({f["stop_x"]:.2f}, {f["stop_y"]:.2f})'
    if not f['box_at_stop']:
        note += ', with no box in the world'
    if f['value_m'] > 0.0:
        note += f'; farthest ahead at sim {f["t"]:.1f} s'
    if not f['counted']:
        note += '; no sample with a box after the stop'
    return [Verdict(key, f['value_m'], f'<= {limit:g}', f['value_m'] <= limit + 1e-12, note,
                    {'stop_t': f['stop_t'], 'stop_x': f['stop_x'], 'stop_y': f['stop_y']})]


def _v_corner_offset(stretches, inp: JudgeInput):
    """The rover's outline corners against a named lane's centre, per stretch: the largest
    offset to the left and to the right, each against its limit."""
    out = []
    for st in stretches:
        c = corner_offsets(inp.samples, st)
        extra = {k: c[k] for k in ('n', 'beyond_left_line_m', 'beyond_left_line_from_s', 'beyond_left_line_to_s')}
        extra['left_line_face_m'] = st.left_line_face_m
        beyond = ''
        if c['beyond_left_line_m'] > 0.0 or c['beyond_left_line_from_s'] is not None:
            beyond = (f'; beyond the left line\'s face ({st.left_line_face_m:.3f} m) for '
                      f'{c["beyond_left_line_m"]:.2f} m of path, road s {c["beyond_left_line_from_s"]:.2f} to '
                      f'{c["beyond_left_line_to_s"]:.2f}')
        for side, limit in (('left', st.left_max_m), ('right', st.right_max_m)):
            if limit is None:
                continue
            key = f'corner_offset {st.label} {side}'
            if not c['n']:
                why = 'no sample on the stretch' + (f' ({c["far"]} farther than {STRETCH_REACH_M:g} m from the lane)'
                                                    if c['far'] else '')
                out.append(Verdict(key, None, f'<= {limit:g}', False, why, extra))
                continue
            v = c[f'{side}_m']
            note = f'at sim {c[side + "_t"]:.1f} s, road s {c[side + "_s"]:.2f}; {c["n"]} samples' + beyond
            out.append(Verdict(key, v, f'<= {limit:g}', v <= limit + 1e-12, note, extra))
    return out


VERDICTS: Dict[str, Callable[[Any, JudgeInput], List[Verdict]]] = {
    'goal': _v_goal,
    'error_code': _v_error_code,
    'reason_contains': _v_reason,
    'stop_error': _v_stop_error,
    'lane_deviation': _v_lane_deviation,
    'backward_m': _v_backward,
    'moved_m': _v_moved,
    'stop_distance': _v_stop_distance,
    'position_state': _v_position_state,
    'estimate_error': _v_estimate,
    'duration_s': _v_duration,
    'tilt_deg': _v_tilt,
    'min_clearance_m': _v_clearance,
    'clearance_at': _v_clearance_at,
    'forward_after_stop': _v_forward_after_stop,
    'corner_offset': _v_corner_offset,
}


def judge(expect: Dict[str, Any], inp: JudgeInput) -> List[Verdict]:
    out: List[Verdict] = []
    for key, spec in expect.items():
        out += VERDICTS[key](spec, inp)
    return out


def report(inp: JudgeInput) -> Dict[str, Any]:
    """The values reported for every act and the story, judged or not."""
    r: Dict[str, Any] = {'duration_s': inp.t1 - inp.t0, 'samples': len(inp.samples),
                         'travelled_m': travelled_m(inp.samples), 'moved_m': moved_m(inp.samples)}
    b, bt = backward_m(inp.samples)
    r['backward_m'] = b
    tilt, _ = tilt_deg(inp.samples)
    r['tilt_deg'] = tilt
    r['lane_deviation'] = lane_deviation(inp.samples)
    r['estimate_error'] = estimate_error(inp.samples)
    r['position_states'] = position_states(inp.samples)
    if inp.target is not None and inp.samples:
        along, across, dyaw = stop_error(inp.samples[-1], inp.target)
        r['stop_error'] = {'along_m': along, 'across_m': across, 'yaw_deg': math.degrees(dyaw),
                           'target': [inp.target.x, inp.target.y, math.degrees(inp.target.yaw)]}
    if inp.boxes:
        r['min_clearance'] = min_clearance(inp.samples, inp.boxes)
        r['clearance_by_recovery'] = clearance_by_recovery(inp.samples, inp.boxes)
    if inp.events:
        r['events'] = {}
        for ev, t in inp.events.items():
            path, stood = stop_distance(inp.samples, t)
            r['events'][ev] = {'fired_t': t, 'speed_mps': inp.event_speeds.get(ev), 'stop_distance_m': path,
                               'stood_after_s': None if stood is None else stood - t,
                               'first_motion_after_s': first_motion_after(inp.samples, t)}
            if inp.boxes:
                s = sample_at(inp.samples, t)
                c = clearance(s, inp.boxes) if s is not None else None
                r['events'][ev]['clearance_m'] = None if c is None else c[0]
    return r
