#!/usr/bin/env python3
"""Inputs of the marker-free start study (study_lane_start.cpp), no ROS:

  study_lane_start_prep.py <course.yaml> <out_dir>

writes into out_dir the generator's files (course_localizer.yaml,
lane_map.json, route_graph.geojson) and

* paint.txt: the painted lines as laid (lane map polylines), one per line:
  `paint n x1 y1 ... xn yn` (paint 0 white, 1 yellow, 2 red);
* poses.txt: one true pose per route graph node (and the place `start`):
  `id kind x y yaw piece`, kind = start, junction (a connector or the
  through lane inside a junction zone), approach (the last 1.5 m of a lane
  before a junction), bays (within 0.5 m of a parking bay), arc, straight;
* places.txt: `name x y yaw` of every place on a lane;
* route_<name>.txt: a drive along the lane centre lines through the piece
  graph (shortest by length), `x y yaw stop` every ~2 cm (stop = 1 at a goal):
  main = start -> goal_cross -> goal_east -> goal_bays,
  back = goal_bays -> start (the remembered case drives on from the end of main).
"""
import heapq
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from course_map.generate import generate  # noqa: E402


def poly_s(poly, x, y):
    """Arc length of the point of the polyline nearest (x, y), and that distance."""
    best = (1e18, 0.0)
    acc = 0.0
    for (ax, ay), (bx, by) in zip(poly, poly[1:]):
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        L = math.sqrt(L2)
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * ex + (y - ay) * ey) / L2))
        d = math.hypot(x - ax - t * ex, y - ay - t * ey)
        if d < best[0]:
            best = (d, acc + t * L)
        acc += L
    return best[1], best[0]


def poly_len(poly):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poly, poly[1:]))


def on_arc(piece, s):
    acc = 0.0
    for seg in piece['segments']:
        if acc <= s <= acc + seg['length'] + 1e-9:
            return seg['type'] == 'arc'
        acc += seg['length']
    return piece['segments'][-1]['type'] == 'arc'


def dist_to_polygon(poly, x, y):
    inside = False
    n = len(poly)
    for i in range(n):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
    if inside:
        return 0.0
    d = 1e18
    for i in range(n):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * ex + (y - ay) * ey) / L2))
        d = min(d, math.hypot(x - ax - t * ex, y - ay - t * ey))
    return d


def main():
    course, out = sys.argv[1], sys.argv[2]
    files = generate(course, out, None, False)
    lanes = json.load(open(files['lane_map']))
    graph = json.load(open(files['route_graph']))
    pieces = {p['id']: p for p in lanes['pieces']}
    junction_piece = {pid for pid, p in pieces.items() if p['kind'] == 'connector' or p['junction']}

    nodes = {}
    out_edges, in_edges = {}, {}
    for f in graph['features']:
        pr = f['properties']
        if f['geometry']['type'] == 'Point':
            nodes[pr['id']] = tuple(f['geometry']['coordinates'])
        else:
            out_edges.setdefault(pr['startid'], []).append((pr['endid'], pr['metadata']['piece']))
            in_edges.setdefault(pr['endid'], []).append((pr['startid'], pr['metadata']['piece']))

    rows = []
    places = {p['name']: p for p in lanes['places']}
    st = places['start']
    rows.append(('start', 'start', st['x'], st['y'], st['yaw'], st['lane']))
    for nid in sorted(nodes):
        x, y = nodes[nid]
        if nid in out_edges:
            nb, piece = sorted(out_edges[nid], key=lambda e: e[1])[0]
            bx, by = nodes[nb]
            yaw = math.atan2(by - y, bx - x)
        else:
            na, piece = sorted(in_edges[nid], key=lambda e: e[1])[0]
            ax, ay = nodes[na]
            yaw = math.atan2(y - ay, x - ax)
        p = pieces[piece]
        s, _ = poly_s(p['centre'], x, y)
        length = poly_len(p['centre'])
        if piece in junction_piece:
            kind = 'junction'
        elif any(succ in junction_piece for succ in p['successors']) and length - s <= 1.5:
            kind = 'approach'
        elif min(dist_to_polygon(b['polygon'], x, y) for b in lanes['bays']) <= 0.5:
            kind = 'bays'
        elif on_arc(p, s):
            kind = 'arc'
        else:
            kind = 'straight'
        rows.append((str(nid), kind, x, y, yaw, piece))
    with open(os.path.join(out, 'poses.txt'), 'w') as f:
        for r in rows:
            f.write('%s %s %.5f %.5f %.6f %s\n' % r)
    # The paint as laid (the lane map's polylines, points at most 2 cm apart):
    # what the camera sees. The matcher's map is the semantic map, thinned to
    # 5 mm (course_map.semantic_map.THIN_TOL_M), as in the node.
    paint = {'white': 0, 'yellow': 1, 'red': 2}
    with open(os.path.join(out, 'paint.txt'), 'w') as f:
        for ln in lanes['lines']:
            pts = ln['points']
            f.write('%d %d %s\n' % (paint[ln['colour']], len(pts), ' '.join('%.5f %.5f' % (x, y) for x, y in pts)))
    with open(os.path.join(out, 'places.txt'), 'w') as f:
        for p in lanes['places']:
            f.write('%s %.5f %.5f %.6f\n' % (p['name'], p['x'], p['y'], p['yaw']))

    def piece_path(a, b):
        """Shortest piece sequence from piece a to piece b (lengths)."""
        dist, prev = {a: 0.0}, {}
        heap = [(0.0, a)]
        while heap:
            d, u = heapq.heappop(heap)
            if u == b and d > 0:
                break
            if d > dist.get(u, 1e18):
                continue
            for v in pieces[u]['successors']:
                nd = d + poly_len(pieces[u]['centre'])
                if nd < dist.get(v, 1e18):
                    dist[v], prev[v] = nd, u
                    heapq.heappush(heap, (nd, v))
        path, u = [b], b
        while u != a:
            u = prev[u]
            path.append(u)
        return path[::-1]

    def cut(poly, s0, s1):
        """Polyline between arc lengths s0 and s1."""
        out_pts, acc = [], 0.0
        for (ax, ay), (bx, by) in zip(poly, poly[1:]):
            L = math.hypot(bx - ax, by - ay)
            if acc + L >= s0 and acc <= s1 and L > 0:
                for t in (max(0.0, (s0 - acc) / L), min(1.0, (s1 - acc) / L)):
                    pt = (ax + t * (bx - ax), ay + t * (by - ay))
                    if not out_pts or math.hypot(pt[0] - out_pts[-1][0], pt[1] - out_pts[-1][1]) > 1e-6:
                        out_pts.append(pt)
            acc += L
        return out_pts

    def route(names):
        pts, stops = [], []
        for a, b in zip(names, names[1:]):
            pa, pb = places[a], places[b]
            sa, _ = poly_s(pieces[pa['lane']]['centre'], pa['x'], pa['y'])
            sb, _ = poly_s(pieces[pb['lane']]['centre'], pb['x'], pb['y'])
            if pa['lane'] == pb['lane'] and sb > sa:
                seq = [pa['lane']]
            else:
                seq = piece_path(pa['lane'], pb['lane'])
            for i, pid in enumerate(seq):
                c = pieces[pid]['centre']
                s0 = sa if i == 0 else 0.0
                s1 = sb if i == len(seq) - 1 else poly_len(c)
                for pt in cut(c, s0, s1):
                    if not pts or math.hypot(pt[0] - pts[-1][0], pt[1] - pts[-1][1]) > 1e-6:
                        pts.append(pt)
            stops.append(len(pts) - 1)
        rows = []
        for i, (x, y) in enumerate(pts):
            j = min(i + 1, len(pts) - 1)
            k = max(i - 1, 0)
            yaw = math.atan2(pts[j][1] - pts[k][1], pts[j][0] - pts[k][0])
            rows.append((x, y, yaw, 1 if i in stops else 0))
        return rows

    for name, seq in (('main', ['start', 'goal_cross', 'goal_east', 'goal_bays']),
                      ('back', ['goal_bays', 'start'])):
        with open(os.path.join(out, 'route_%s.txt' % name), 'w') as f:
            for r in route(seq):
                f.write('%.5f %.5f %.6f %d\n' % r)
    # Carried rover, case "another straight": the top straight's lane heading
    # +x (loop/B4, y = 1.8) from x = -2.3 on for 5 m (into J2).
    seq, pts = ['loop/B4', 'loop/B3'], []
    s0, _ = poly_s(pieces['loop/B4']['centre'], -2.3, 1.8)
    for i, pid in enumerate(seq):
        c = pieces[pid]['centre']
        for pt in cut(c, s0 if i == 0 else 0.0, poly_len(c)):
            if not pts or math.hypot(pt[0] - pts[-1][0], pt[1] - pts[-1][1]) > 1e-6:
                pts.append(pt)
    with open(os.path.join(out, 'route_carried.txt'), 'w') as f:
        acc = 0.0
        for i, (x, y) in enumerate(pts):
            j, k = min(i + 1, len(pts) - 1), max(i - 1, 0)
            if i:
                acc += math.hypot(x - pts[i - 1][0], y - pts[i - 1][1])
            if acc > 5.0:
                break
            f.write('%.5f %.5f %.6f %d\n' % (x, y, math.atan2(pts[j][1] - pts[k][1], pts[j][0] - pts[k][0]), 0))
    counts = {}
    for r in rows:
        counts[r[1]] = counts.get(r[1], 0) + 1
    print('poses by kind:', counts)


if __name__ == '__main__':
    main()
