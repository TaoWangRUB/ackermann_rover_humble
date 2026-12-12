"""The course as outlines seen from above: the semantic map of a map display.

One outline per painted line (each dash on its own: what is drawn is what is
painted), stop line, lane centre, junction path, parking bay, the hall's
floor and objects, marker plate and named place, in the course frame. Built
from the lane map (course_map.geometry.lane_map) or, for a course without
roads (format 1), from its markers alone.

course_localizer publishes the outlines as a visualization_msgs/MarkerArray
(include/course_map/semantic_markers.hpp, which also states the marker
rules); rover_monitor's ego_probe sends them to the Control Center's ego
view. They reach the node as flat arrays in course_localizer.yaml
(semantic_map_params).

Pure Python (math only): this module also runs on the rover.
"""

import math
from dataclasses import dataclass
from typing import Dict, List, Sequence, Tuple

from .course import MARKER_MARGIN_CELLS, Course, marker_cells

# Polylines are thinned (Douglas-Peucker) to at most this far from the lane
# map's points: a 1 cm line stays within half its width.
THIN_TOL_M = 0.005
# A place is drawn as its position and a point this far ahead along its yaw.
PLACE_TICK_M = 0.25

# Painted line types of the lane map and the kind they get.
LINE_KINDS = {'centre': 'line', 'edge': 'line', 'edge_dashed': 'line', 'corner': 'line', 'bay': 'line',
              'stop': 'stop_line'}

# Colour (0xRRGGBB) and drawing width (m) of the kinds that are not paint.
# They only matter where nothing else is known about the kind (RViz); a
# page draws these kinds in its own style. RViz needs a width above 0 to
# draw a line at all.
UNPAINTED_STYLE = {
    'floor': (0x9E9E9E, 0.03),
    'obstacle': (0xA1662F, 0.02),
    'bay': (0x4FC3F7, 0.01),
    'lane_centre': (0x3C78D8, 0.01),
    'junction_path': (0x9C5BD6, 0.01),
    'marker': (0x00BCD4, 0.02),
    'place': (0xFF9800, 0.02),
}

# Drawing order: the floor first, places last.
KINDS = ('floor', 'obstacle', 'bay', 'line', 'stop_line', 'lane_centre', 'junction_path', 'marker', 'place')

Point = Tuple[float, float]


@dataclass
class Outline:
    kind: str
    label: str
    rgb: int            # 0xRRGGBB
    width: float        # m
    points: List[Point]

    @property
    def closed(self) -> bool:
        return len(self.points) >= 4 and self.points[0] == self.points[-1]


def _seg_dist(p: Point, a: Point, b: Point) -> float:
    """Distance from p to the segment a-b."""
    ex, ey = b[0] - a[0], b[1] - a[1]
    L2 = ex * ex + ey * ey
    if L2 <= 1e-18:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / L2))
    return math.hypot(p[0] - a[0] - t * ex, p[1] - a[1] - t * ey)


def thin(points: Sequence[Point], tol: float = THIN_TOL_M) -> List[Point]:
    """Douglas-Peucker: the fewest of the points such that every point lies
    within tol of the thinned polyline. Ends are kept; a closed outline (last
    point = first) stays closed."""
    pts = [(float(x), float(y)) for x, y in points]
    if len(pts) <= 2:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        best, k_best = -1.0, -1
        for k in range(i + 1, j):
            d = _seg_dist(pts[k], pts[i], pts[j])
            if d > best:
                best, k_best = d, k
        if k_best >= 0 and best > tol:
            keep[k_best] = True
            stack += [(i, k_best), (k_best, j)]
    return [p for p, k in zip(pts, keep) if k]


def _closed(poly: Sequence[Sequence[float]]) -> List[Point]:
    pts = [(float(x), float(y)) for x, y in poly]
    return pts + [pts[0]]


def _rgb(c: Sequence[int]) -> int:
    r, g, b = (int(v) for v in c)
    return (r << 16) | (g << 8) | b


def _unpainted(kind: str, label: str, points: List[Point]) -> Outline:
    rgb, width = UNPAINTED_STYLE[kind]
    return Outline(kind, label, rgb, width, points)


def marker_plate_width(dictionary: str, size: float) -> float:
    """Side of a marker's plate (black square plus white margin), as the generator builds it."""
    return size * (1.0 + 2.0 * MARKER_MARGIN_CELLS / marker_cells(dictionary))


def outlines_from_lane_map(lane_map: dict) -> List[Outline]:
    """The outlines of a lane map (course_map.geometry.lane_map), in drawing
    order (KINDS). Sections the map does not have give no outlines, so a dict
    with just 'course' and 'markers' (a course without roads) works too."""
    by_kind: Dict[str, List[Outline]] = {k: [] for k in KINDS}
    hall = lane_map.get('hall')
    if hall is not None:
        x0, x1, y0, y1 = (float(hall[k]) for k in ('x_min', 'x_max', 'y_min', 'y_max'))
        by_kind['floor'].append(_unpainted('floor', str(lane_map.get('course', '')),
                                           _closed([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])))
        for o in hall.get('objects', []):
            by_kind['obstacle'].append(_unpainted('obstacle', o['id'], _closed(o['polygon'])))
    for b in lane_map.get('bays', []):
        by_kind['bay'].append(_unpainted('bay', b['id'], _closed(b['polygon'])))
    for ln in lane_map.get('lines', []):
        kind = LINE_KINDS.get(ln['type'])
        if kind is None:
            raise ValueError(f'lane map: line {ln.get("id")!r} has unknown type {ln["type"]!r}')
        by_kind[kind].append(Outline(kind, '', _rgb(ln['rgb']), float(ln['width']), thin(ln['points'])))
    for p in lane_map.get('pieces', []):
        kind = {'lane': 'lane_centre', 'connector': 'junction_path'}[p['kind']]
        by_kind[kind].append(_unpainted(kind, p['id'], thin(p['centre'])))
    markers = lane_map.get('markers')
    if markers:
        half = marker_plate_width(markers['dictionary'], float(markers['size'])) / 2.0
        for m in markers['list']:
            # The plate stands across its facing direction.
            tx, ty = -math.sin(m['facing']), math.cos(m['facing'])
            x, y = float(m['x']), float(m['y'])
            by_kind['marker'].append(_unpainted('marker', str(m['id']),
                                                [(x - half * tx, y - half * ty), (x + half * tx, y + half * ty)]))
    for p in lane_map.get('places', []):
        x, y, yaw = float(p['x']), float(p['y']), float(p['yaw'])
        by_kind['place'].append(_unpainted('place', p['name'], [
            (x, y), (x + PLACE_TICK_M * math.cos(yaw), y + PLACE_TICK_M * math.sin(yaw))]))
    return [o for k in KINDS for o in by_kind[k]]


def course_outlines(course: Course, layout=None) -> List[Outline]:
    """The outlines of a course: from its lane map when it has roads (layout
    from course_map.geometry.build), else its markers alone."""
    if layout is not None:
        from .geometry import lane_map
        return outlines_from_lane_map(lane_map(layout))
    return outlines_from_lane_map({
        'course': course.name,
        'markers': {'dictionary': course.dictionary, 'size': course.size_m,
                    'list': [{'id': m.id, 'x': m.x, 'y': m.y, 'facing': m.facing}
                             for m in sorted(course.markers, key=lambda m: m.id)]}})


def semantic_map_params(outlines: List[Outline]) -> Dict[str, object]:
    """course_localizer parameters for the outlines: one entry per outline in
    each of semantic_kinds, semantic_labels (strings, also "17"),
    semantic_rgb (0xRRGGBB), semantic_widths (m) and semantic_point_counts,
    and all points in one semantic_xy (x0, y0, x1, y1, ...). No outlines: no
    parameters (a ROS parameter file cannot hold an empty list)."""
    if not outlines:
        return {}
    for o in outlines:
        if len(o.points) < 2:
            raise ValueError(f'outline {o.kind} {o.label!r}: needs at least 2 points')
    return {
        'semantic_kinds': [o.kind for o in outlines],
        'semantic_labels': [str(o.label) for o in outlines],
        'semantic_rgb': [int(o.rgb) for o in outlines],
        'semantic_widths': [float(o.width) for o in outlines],
        'semantic_point_counts': [len(o.points) for o in outlines],
        'semantic_xy': [float(v) for o in outlines for p in o.points for v in p],
    }
