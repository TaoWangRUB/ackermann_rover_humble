"""How far a vehicle is from the lane centre, per kind of road section.

Pure Python on the lane map (course_map.geometry.lane_map, or lane_map.json):
for a pose in the course frame, find the lane or junction connector the
vehicle is on (nearest centre line among those it is heading along, so the
opposite lane is not taken for it), and the sideways distance to that centre
line. Each sample is classed as straight, curve or junction. Also where a pose
stopped relative to a goal (along and across the goal heading).
scripts/lane_deviation.py feeds it Gazebo's true pose of the rover's base_link
(the rear axle centre).
"""

import math
from typing import Dict, List, Optional, Tuple

CURVE_CURVATURE = 0.15    # 1/m: a centre line bending more than this is a curve
HEADING_WINDOW_M = 0.10   # distance either side of a point for the local heading change
MAX_HEADING_DIFF = math.pi / 2   # a piece counts only if the vehicle heads along it within this angle


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class Piece:
    def __init__(self, piece: dict):
        self.id = piece['id']
        self.kind = piece['kind']
        self.pts: List[Tuple[float, float]] = [(float(x), float(y)) for x, y in piece['centre']]
        self.heading = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(self.pts, self.pts[1:])]
        self.s = [0.0]
        for a, b in zip(self.pts, self.pts[1:]):
            self.s.append(self.s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        self.curvature = [self._curvature(i) for i in range(len(self.heading))]

    def _curvature(self, i: int) -> float:
        lo, hi = i, i
        while lo > 0 and self.s[i] - self.s[lo] < HEADING_WINDOW_M:
            lo -= 1
        while hi < len(self.heading) - 1 and self.s[hi] - self.s[i] < HEADING_WINDOW_M:
            hi += 1
        ds = self.s[hi + 1] - self.s[lo]
        return abs(_wrap(self.heading[hi] - self.heading[lo])) / ds if ds > 0 else 0.0

    def project(self, x: float, y: float) -> Tuple[float, int, float]:
        """(distance, segment index, signed sideways offset: left of travel positive)."""
        best = (1e18, 0, 0.0)
        for i, (a, b) in enumerate(zip(self.pts, self.pts[1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 == 0 else min(max(((x - a[0]) * dx + (y - a[1]) * dy) / L2, 0.0), 1.0)
            px, py = a[0] + t * dx, a[1] + t * dy
            d = math.hypot(x - px, y - py)
            if d < best[0]:
                cross = dx * (y - a[1]) - dy * (x - a[0])
                best = (d, i, math.copysign(d, cross))
        return best


class LaneModel:
    def __init__(self, lane_map: dict):
        self.pieces = [Piece(p) for p in lane_map['pieces']]

    def locate(self, x: float, y: float, yaw: Optional[float] = None) -> Optional[Dict]:
        """The piece the pose is on: nearest centre line whose direction is within 90 degrees of
        yaw (any, if yaw is None). {'piece', 'section', 'offset', 'distance'}; section is
        'straight', 'curve' or 'junction'; offset is signed (left of the driving direction positive)."""
        best = None
        for p in self.pieces:
            d, i, off = p.project(x, y)
            if yaw is not None and abs(_wrap(yaw - p.heading[i])) > MAX_HEADING_DIFF:
                continue
            if best is None or d < best[0]:
                best = (d, p, i, off)
        if best is None:
            return None
        d, p, i, off = best
        if p.kind == 'connector':
            section = 'junction'
        else:
            section = 'curve' if p.curvature[i] > CURVE_CURVATURE else 'straight'
        return {'piece': p.id, 'section': section, 'offset': off, 'distance': d}


def compose(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """Planar pose b given in frame a, in a's parent frame: (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], _wrap(a[2] + b[2])


def to_frame(frame: Tuple[float, float, float], x: float, y: float, yaw: float) -> Tuple[float, float, float]:
    """Pose (x, y, yaw) of the parent frame, in frame (frame = its pose in the parent)."""
    dx, dy = x - frame[0], y - frame[1]
    c, s = math.cos(frame[2]), math.sin(frame[2])
    return c * dx + s * dy, -s * dx + c * dy, _wrap(yaw - frame[2])


def stop_error(x: float, y: float, yaw: float, gx: float, gy: float, gyaw: float) -> Tuple[float, float, float]:
    """Where a pose stopped relative to a goal pose: (along, across, yaw difference).

    along = distance past the goal along the goal heading (negative: short of it), across =
    sideways from the goal, left of its heading positive, yaw difference = yaw - goal yaw in
    (-pi, pi]. Both poses in the same frame (the course frame here).
    """
    return to_frame((gx, gy, gyaw), x, y, yaw)


def percentile(values: List[float], q: float) -> float:
    v = sorted(values)
    if not v:
        return float('nan')
    k = (len(v) - 1) * q
    lo = int(math.floor(k))
    hi = min(lo + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def summarise(samples: Dict[str, List[float]]) -> Dict[str, Dict[str, float]]:
    """{section: absolute deviations (m)} -> {section: n, mean, p95, max}."""
    out = {}
    for section, devs in samples.items():
        a = [abs(v) for v in devs]
        out[section] = {'n': len(a), 'mean': sum(a) / len(a) if a else float('nan'),
                        'p95': percentile(a, 0.95), 'max': max(a) if a else float('nan')}
    return out
