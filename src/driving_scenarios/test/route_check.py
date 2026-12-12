"""The route a lane goal takes, for the tests: the course's route graph (course_map's
route_graph.py, the graph Nav2's route server loads) searched as ComputeRoute does it: from the
graph node nearest the rover to the node nearest the goal, the shortest way along the directed
edges (driving direction). Pure Python, no ROS."""

import heapq
import math
from typing import Dict, List, Sequence, Tuple

from course_map.geometry import lane_map
from course_map.route_graph import route_graph

Point = Tuple[float, float]


class Routes:
    def __init__(self, layout):
        graph = route_graph(lane_map(layout))
        self.nodes: Dict[int, Point] = {}
        self.adj: Dict[int, List[Tuple[int, float, str]]] = {}
        for f in graph['features']:
            if f['geometry']['type'] == 'Point':
                self.nodes[f['properties']['id']] = tuple(f['geometry']['coordinates'])
        for f in graph['features']:
            if f['geometry']['type'] != 'Point':
                a, b = f['properties']['startid'], f['properties']['endid']
                (ax, ay), (bx, by) = self.nodes[a], self.nodes[b]
                self.adj.setdefault(a, []).append((b, math.hypot(bx - ax, by - ay), f['properties']['metadata']['piece']))

    def nearest(self, x: float, y: float) -> int:
        return min(self.nodes, key=lambda k: math.hypot(self.nodes[k][0] - x, self.nodes[k][1] - y))

    def route(self, x0: float, y0: float, x1: float, y1: float) -> Tuple[float, List[str], List[Point]]:
        """(length, pieces in order, node points) of the shortest route; length inf without one."""
        a, b = self.nearest(x0, y0), self.nearest(x1, y1)
        dist, prev, q = {a: 0.0}, {}, [(0.0, a)]
        while q:
            d, u = heapq.heappop(q)
            if u == b:
                break
            if d > dist[u]:
                continue
            for w, length, piece in self.adj.get(u, []):
                if d + length < dist.get(w, math.inf):
                    dist[w], prev[w] = d + length, (u, piece)
                    heapq.heappush(q, (d + length, w))
        if b not in dist:
            return math.inf, [], []
        nodes, pieces = [b], []
        while nodes[-1] != a:
            u, piece = prev[nodes[-1]]
            if not pieces or pieces[-1] != piece:
                pieces.append(piece)
            nodes.append(u)
        nodes.reverse()
        pieces.reverse()
        return dist[b], pieces, [self.nodes[n] for n in nodes]


def distance_to(points: Sequence[Point], x: float, y: float) -> float:
    """Distance from (x, y) to the polyline."""
    best = math.inf
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        t = 0.0 if L2 == 0.0 else max(0.0, min(1.0, ((x - ax) * ex + (y - ay) * ey) / L2))
        best = min(best, math.hypot(x - ax - t * ex, y - ay - t * ey))
    return best


def station(points: Sequence[Point], x: float, y: float) -> float:
    """Path length along the polyline to the point nearest (x, y)."""
    best, best_s, s = math.inf, 0.0, 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        ex, ey = bx - ax, by - ay
        L = math.hypot(ex, ey)
        t = 0.0 if L == 0.0 else max(0.0, min(1.0, ((x - ax) * ex + (y - ay) * ey) / (L * L)))
        d = math.hypot(x - ax - t * ex, y - ay - t * ey)
        if d < best:
            best, best_s = d, s + t * L
        s += L
    return best_s


def densify(points: Sequence[Point], step: float = 0.05) -> List[Point]:
    out = [points[0]]
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        n = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / step)))
        out += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(1, n + 1)]
    return out
