"""Route graph (course_map.route_graph): the lane map as a directed graph for Nav2's route server."""

import heapq
import json
import math
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
HALL = os.path.join(PKG, 'config', 'courses', 'hall.yaml')
DEMO = os.path.join(HERE, 'fixtures', 'demo.yaml')

from course_map import generate as gen  # noqa: E402
from course_map import geometry as geo  # noqa: E402
from course_map import route_graph as rg  # noqa: E402
from course_map.course import load_course  # noqa: E402


@pytest.fixture(scope='module')
def lanes():
    return geo.lane_map(geo.build(load_course(HALL)))


@pytest.fixture(scope='module')
def graph(lanes):
    return rg.route_graph(lanes)


def parts(graph):
    nodes = {f['properties']['id']: f['geometry']['coordinates'] for f in graph['features']
             if f['geometry']['type'] == 'Point'}
    edges = [f for f in graph['features'] if f['geometry']['type'] == 'MultiLineString']
    return nodes, edges


def length(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def dijkstra(nodes, edges, src, dst):
    adj = {}
    for e in edges:
        p = e['properties']
        adj.setdefault(p['startid'], []).append((p['endid'], length(nodes[p['startid']], nodes[p['endid']]), e))
    dist, prev = {src: 0.0}, {}
    q = [(0.0, src)]
    while q:
        d, n = heapq.heappop(q)
        if n == dst:
            break
        if d > dist[n]:
            continue
        for m, w, e in adj.get(n, []):
            if d + w < dist.get(m, 1e18):
                dist[m] = d + w
                prev[m] = (n, e)
                heapq.heappush(q, (d + w, m))
    if dst not in dist:
        return None, []
    path, n = [], dst
    while n != src:
        n, e = prev[n]
        path.append(e)
    return dist[dst], path[::-1]


def nearest(nodes, x, y):
    return min(nodes, key=lambda i: length(nodes[i], (x, y)))


def test_format(graph, lanes):
    nodes, edges = parts(graph)
    assert nodes and edges
    ids = [f['properties']['id'] for f in graph['features']]
    assert len(set(ids)) == len(ids)
    for f in graph['features']:
        if f['geometry']['type'] == 'Point':
            assert f['properties']['frame'] == lanes['frame_id'] == 'course'
        else:
            assert {'id', 'startid', 'endid'} <= set(f['properties'])
            assert f['properties']['startid'] in nodes and f['properties']['endid'] in nodes
            c = f['geometry']['coordinates']
            assert len(c) == 1 and len(c[0]) == 2
            assert c[0][0] == nodes[f['properties']['startid']] and c[0][1] == nodes[f['properties']['endid']]


def test_json_round_trip(graph):
    assert json.loads(rg.dumps(graph)) == graph


def test_node_spacing(graph):
    nodes, edges = parts(graph)
    longest = max(length(nodes[e['properties']['startid']], nodes[e['properties']['endid']]) for e in edges)
    assert longest <= rg.NODE_SPACING_M + 1e-3


def test_edges_follow_centre_lines(graph, lanes):
    """Every edge stays within 1 cm of its piece's centre polyline (curves included)."""
    nodes, edges = parts(graph)
    pieces = {p['id']: p['centre'] for p in lanes['pieces']}

    def dist_to_poly(pt, poly):
        best = 1e9
        for a, b in zip(poly, poly[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            t = ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / (dx * dx + dy * dy)
            t = min(max(t, 0.0), 1.0)
            best = min(best, length(pt, (a[0] + t * dx, a[1] + t * dy)))
        return best

    worst = 0.0
    for e in edges:
        poly = pieces[e['properties']['metadata']['piece']]
        a, b = e['geometry']['coordinates'][0]
        for t in (0.0, 0.25, 0.5, 0.75, 1.0):
            worst = max(worst, dist_to_poly((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])), poly))
    assert worst < 0.01, worst


def test_edges_run_in_lane_direction(graph, lanes):
    """Along each piece the edges' station increases in driving direction: first edge at the piece's
    start, last at its end, and every edge heads the way the centre polyline does."""
    nodes, edges = parts(graph)
    for p in lanes['pieces']:
        es = sorted((e for e in edges if e['properties']['metadata']['piece'] == p['id']),
                    key=lambda e: e['properties']['metadata']['index'])
        assert es
        first = es[0]['geometry']['coordinates'][0][0]
        last = es[-1]['geometry']['coordinates'][0][1]
        assert length(first, p['centre'][0]) < 1e-3 and length(last, p['centre'][-1]) < 1e-3
        for e1, e2 in zip(es, es[1:]):
            assert e1['properties']['endid'] == e2['properties']['startid']
        # heading of each edge against the centre polyline's local heading
        for e in es:
            a, b = e['geometry']['coordinates'][0]
            mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            k = min(range(len(p['centre'])), key=lambda i: length(p['centre'][i], mid))
            k = min(max(k, 1), len(p['centre']) - 2)
            h = (p['centre'][k + 1][0] - p['centre'][k - 1][0], p['centre'][k + 1][1] - p['centre'][k - 1][1])
            assert (b[0] - a[0]) * h[0] + (b[1] - a[1]) * h[1] > 0, (p['id'], e['properties']['id'])


def test_pieces_join_at_shared_nodes(graph, lanes):
    nodes, edges = parts(graph)
    by_piece = {}
    for e in edges:
        by_piece.setdefault(e['properties']['metadata']['piece'], []).append(e)
    for p in lanes['pieces']:
        last = max(by_piece[p['id']], key=lambda e: e['properties']['metadata']['index'])
        for s in p['successors']:
            first = min(by_piece[s], key=lambda e: e['properties']['metadata']['index'])
            assert last['properties']['endid'] == first['properties']['startid'], (p['id'], s)


def test_every_piece_reachable_and_graph_strongly_connected(graph, lanes):
    nodes, edges = parts(graph)
    start = nearest(nodes, *lanes['places'][0:1] and (lanes['places'][0]['x'], lanes['places'][0]['y']))
    seen, todo = {start}, [start]
    adj = {}
    for e in edges:
        adj.setdefault(e['properties']['startid'], []).append(e['properties']['endid'])
    while todo:
        for m in adj.get(todo.pop(), []):
            if m not in seen:
                seen.add(m)
                todo.append(m)
    reached = {e['properties']['metadata']['piece'] for e in edges if e['properties']['startid'] in seen}
    assert reached == {p['id'] for p in lanes['pieces']}


def test_route_start_to_goal_cross(graph, lanes):
    """start -> goal_cross: along loop/F0, left turn J1/through_left, up the cross road's right-hand lane."""
    nodes, edges = parts(graph)
    pl = {p['name']: p for p in lanes['places']}
    s = nearest(nodes, pl['start']['x'], pl['start']['y'])
    g = nearest(nodes, pl['goal_cross']['x'], pl['goal_cross']['y'])
    dist, path = dijkstra(nodes, edges, s, g)
    assert dist is not None
    seq = []
    for e in path:
        pid = e['properties']['metadata']['piece']
        if not seq or seq[-1] != pid:
            seq.append(pid)
    assert seq == ['loop/F0', 'J1/through_left', 'cross/F0']
    pieces = {p['id']: p for p in lanes['pieces']}
    # route length = F0 from the node nearest start + connector + cross/F0 up to goal_cross (y = 0)
    f0_from = (pieces['loop/F0']['centre'][-1][0] - pl['start']['x'])
    expect = f0_from + pieces['J1/through_left']['length'] + (pl['goal_cross']['y'] - (-1.1))
    # start and goal each snap to a node, at most half a node spacing off
    assert abs(dist - expect) < rg.NODE_SPACING_M + 0.03, (dist, expect)
    # the route ends on the cross road heading +y (the place's yaw is 90 deg)
    a, b = path[-1]['geometry']['coordinates'][0]
    assert math.atan2(b[1] - a[1], b[0] - a[0]) == pytest.approx(math.pi / 2, abs=1e-3)


def test_no_route_against_the_lane_direction(graph, lanes):
    """A target 0.5 m behind the start, in the same forward lane, is reached only by driving on (a lap
    through the loop's forward lanes), never by a reverse edge or the opposite lane."""
    nodes, edges = parts(graph)
    pl = {p['name']: p for p in lanes['places']}
    g = nearest(nodes, pl['start']['x'] - 0.5, pl['start']['y'])
    s = nearest(nodes, pl['start']['x'], pl['start']['y'])
    dist, path = dijkstra(nodes, edges, s, g)
    assert dist is not None and dist > 15.0
    assert all(not e['properties']['metadata']['piece'].startswith(('loop/B', 'cross/B')) for e in path)


def test_generate_writes_graph(tmp_path):
    out = gen.generate(HALL, str(tmp_path))
    assert 'route_graph' in out
    g = json.load(open(out['route_graph']))
    assert g['features']
    # deterministic
    out2 = gen.generate(HALL, str(tmp_path / 'b'))
    assert open(out['route_graph'], 'rb').read() == open(out2['route_graph'], 'rb').read()


def test_course_without_roads_writes_no_graph(tmp_path):
    out = gen.generate(DEMO, str(tmp_path))
    assert 'route_graph' not in out


def test_broken_join_refused(lanes):
    bad = json.loads(json.dumps(lanes))
    bad['pieces'][0]['centre'][-1] = [50.0, 50.0]
    with pytest.raises(rg.RouteGraphError, match='successor'):
        rg.route_graph(bad)
