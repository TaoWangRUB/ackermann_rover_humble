"""Route graph for Nav2's route server, made from the lane map.

Nodes lie along the centre line of every lane and junction connector in the
driving direction, at most NODE_SPACING_M apart; consecutive nodes are joined
by directed edges. Where a piece ends and its successors begin there is one
shared node, so a route can only follow the traffic direction. Edges and
nodes are in the course frame (the route server's route_frame is the course
frame, so the route moves with the course placement).

Needs neither ROS nor numpy: it works on the dict of course_map.geometry.lane_map
(or the lane_map.json read back).
"""

import json
import math
from typing import Dict, List, Tuple

NODE_SPACING_M = 0.25   # largest distance between two nodes of a piece
JOIN_TOLERANCE_M = 0.02  # a piece must end this close to where its successor starts


class RouteGraphError(ValueError):
    pass


def _resample(poly: List[List[float]], max_step: float) -> List[Tuple[float, float]]:
    """Points along the polyline, first and last included, equally spaced by
    arc length with a step of at most max_step."""
    seg = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poly, poly[1:])]
    total = sum(seg)
    n = max(1, math.ceil(total / max_step - 1e-9))
    out = [(float(poly[0][0]), float(poly[0][1]))]
    i, acc = 0, 0.0
    for k in range(1, n):
        target = total * k / n
        while i < len(seg) - 1 and acc + seg[i] < target:
            acc += seg[i]
            i += 1
        t = 0.0 if seg[i] == 0 else (target - acc) / seg[i]
        t = min(max(t, 0.0), 1.0)
        a, b = poly[i], poly[i + 1]
        out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    out.append((float(poly[-1][0]), float(poly[-1][1])))
    return out


class _Joiner:
    """Union-find over piece ends: 'piece:start' and 'piece:end' that are the same place."""

    def __init__(self):
        self.parent = {}

    def find(self, a):
        self.parent.setdefault(a, a)
        while self.parent[a] != a:
            self.parent[a] = self.parent[self.parent[a]]
            a = self.parent[a]
        return a

    def union(self, a, b):
        self.parent[self.find(a)] = self.find(b)


def route_graph(lane_map: dict, max_step: float = NODE_SPACING_M) -> dict:
    """GeoJSON (as a dict) for nav2_route's GeoJsonGraphFileLoader.

    Node ids and edge ids count from 0. Edge properties carry the piece id
    ('piece'), its kind and the piece's index along it, for people reading the
    file; the route server ignores them.
    """
    frame = lane_map['frame_id']
    pieces = {p['id']: p for p in lane_map['pieces']}
    if not pieces:
        raise RouteGraphError('lane map has no pieces')
    joiner = _Joiner()
    for p in pieces.values():
        joiner.find(p['id'] + ':start')
        joiner.find(p['id'] + ':end')
        for s in p['successors']:
            if s not in pieces:
                raise RouteGraphError(f'{p["id"]}: unknown successor {s}')
            a, b = p['centre'][-1], pieces[s]['centre'][0]
            d = math.hypot(a[0] - b[0], a[1] - b[1])
            if d > JOIN_TOLERANCE_M:
                raise RouteGraphError(f'{p["id"]} ends {d:.3f} m from the start of its successor {s}')
            joiner.union(p['id'] + ':end', s + ':start')

    node_of: Dict[str, int] = {}     # joined end -> node id
    coords: List[Tuple[float, float]] = []

    def node(key, xy):
        root = joiner.find(key)
        if root not in node_of:
            node_of[root] = len(coords)
            coords.append(xy)
        return node_of[root]

    edges = []   # (start, end, piece id, kind, index)
    for pid in sorted(pieces):
        p = pieces[pid]
        pts = _resample(p['centre'], max_step)
        ids = []
        for k, xy in enumerate(pts):
            if k == 0:
                ids.append(node(pid + ':start', xy))
            elif k == len(pts) - 1:
                ids.append(node(pid + ':end', xy))
            else:
                ids.append(len(coords))
                coords.append(xy)
        for k, (a, b) in enumerate(zip(ids, ids[1:])):
            edges.append((a, b, pid, p['kind'], k))

    feats = []
    for i, (x, y) in enumerate(coords):
        feats.append({'type': 'Feature', 'properties': {'id': i, 'frame': frame},
                      'geometry': {'type': 'Point', 'coordinates': [round(x, 4), round(y, 4)]}})
    for i, (a, b, pid, kind, k) in enumerate(edges):
        feats.append({'type': 'Feature',
                      'properties': {'id': len(coords) + i, 'startid': a, 'endid': b,
                                     'metadata': {'piece': pid, 'kind': kind, 'index': k}},
                      'geometry': {'type': 'MultiLineString',
                                   'coordinates': [[list(map(lambda v: round(v, 4), coords[a])),
                                                    list(map(lambda v: round(v, 4), coords[b]))]]}})
    return {'type': 'FeatureCollection', 'name': 'route_graph_' + str(lane_map.get('course', '')),
            'generator': 'course_map', 'features': feats}


def dumps(graph: dict) -> str:
    """One feature per line (readable, small diffs)."""
    head = {k: v for k, v in graph.items() if k != 'features'}
    s = json.dumps(head)[:-1]
    s += ', "features": [\n' + ',\n'.join(json.dumps(f, separators=(', ', ': ')) for f in graph['features'])
    return s + '\n]}\n'
