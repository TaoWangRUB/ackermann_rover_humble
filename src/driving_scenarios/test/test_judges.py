"""Verdicts on hand-made samples with known answers."""

import math

import pytest

from driving_scenarios import judges
from driving_scenarios.judges import JudgeInput, Sample
from driving_scenarios.scenario import Condition, ParamRef, Pose


def S(t, x, y, yaw=0.0, speed=0.0, step=0.0, forward=0.0, **kw):
    return Sample(t=t, x=x, y=y, yaw=yaw, roll=kw.pop('roll', 0.0), pitch=kw.pop('pitch', 0.0), speed=speed,
                  step=step, forward=forward, **kw)


def drive(points, dt=0.05, t0=0.0):
    """Samples along a list of (x, y, yaw) with speed and path from the previous point."""
    out = []
    for i, (x, y, yaw) in enumerate(points):
        if i == 0:
            out.append(S(t0, x, y, yaw))
            continue
        px, py, pyaw = points[i - 1]
        d = math.hypot(x - px, y - py)
        sp = d / dt
        moving = sp >= 0.01
        out.append(S(t0 + i * dt, x, y, yaw, speed=sp, step=d if moving else 0.0,
                     forward=((x - px) * math.cos(pyaw) + (y - py) * math.sin(pyaw)) if moving else 0.0))
    return out


# -- stop error ------------------------------------------------------------------

def test_stop_error_signs_for_a_target_heading_north():
    target = Pose(1.0, 2.0, math.pi / 2)        # heading +y
    # 0.05 m past the target (further north), 0.02 m left of its heading (west), turned 3 deg left.
    s = S(0.0, 1.0 - 0.02, 2.0 + 0.05, math.pi / 2 + math.radians(3))
    along, across, dyaw = judges.stop_error(s, target)
    assert along == pytest.approx(0.05)
    assert across == pytest.approx(0.02)
    assert math.degrees(dyaw) == pytest.approx(3.0)
    # Short of the target and right of it: both negative.
    along, across, _ = judges.stop_error(S(0.0, 1.03, 1.96, math.pi / 2), target)
    assert (along, across) == pytest.approx((-0.04, -0.03))


def test_stop_error_verdict():
    target = Pose(0.0, 0.0, math.pi)            # heading -x
    s = S(0.0, 0.04, 0.01, math.pi)              # 0.04 short, 0.01 right of the heading
    vs = judges.judge({'stop_error': {'along_m': 0.10, 'across_m': 0.005, 'yaw_deg': 20}},
                      JudgeInput(samples=[s], t0=0.0, t1=1.0, target=target))
    assert [(v.key, v.passed) for v in vs] == [('stop_error.along_m', True), ('stop_error.across_m', False),
                                                ('stop_error.yaw_deg', True)]
    assert vs[0].measured == pytest.approx(-0.04)
    assert vs[1].measured == pytest.approx(-0.01)


# -- lane deviation ------------------------------------------------------------------

def test_lane_deviation_percentiles_and_moving_filter():
    samples = []
    for i, off in enumerate([0.0, 0.01, 0.02, 0.03, 0.04, -0.05, 0.06, 0.07, 0.08, -0.09, 0.10]):
        samples.append(S(i * 0.05, 0.0, off, speed=0.2, offset=off, section='straight' if i < 6 else 'curve'))
    # Standing and creeping samples do not count, whatever their offset.
    samples.append(S(1.0, 0.0, 0.5, speed=0.0, offset=0.5, section='straight'))
    samples.append(S(1.05, 0.0, 0.5, speed=0.05, offset=0.5, section='straight'))
    d = judges.lane_deviation(samples)
    assert d['n'] == 11
    assert d['max_m'] == pytest.approx(0.10)
    # Absolute values 0 .. 0.10 in steps of 0.01: the 95 % point lies between 0.09 and 0.10.
    assert d['p95_m'] == pytest.approx(0.095)
    assert d['sections']['straight']['n'] == 6 and d['sections']['curve']['n'] == 5
    assert d['sections']['curve']['max'] == pytest.approx(0.10)
    vs = judges.judge({'lane_deviation': {'max_m': 0.089, 'p95_m': 0.096}}, JudgeInput(samples, 0.0, 1.0))
    assert [(v.key, v.passed) for v in vs] == [('lane_deviation.max_m', False), ('lane_deviation.p95_m', True)]


def test_lane_deviation_without_motion_fails():
    vs = judges.judge({'lane_deviation': {'max_m': 0.089}}, JudgeInput([S(0, 0, 0)], 0.0, 1.0))
    assert not vs[0].passed and 'no samples while moving' in vs[0].note


# -- backward, moved, stop distance ------------------------------------------------------

def test_backward_m():
    pts = [(0.0, 0.0, 0.0), (0.05, 0, 0), (0.10, 0, 0),                # forward 0.10
           (0.06, 0, 0), (0.02, 0, 0),                                 # back 0.08
           (0.02, 0, 0), (0.02, 0, 0),                                 # standing (does not end it)
           (-0.01, 0, 0),                                              # back 0.03 more: 0.11
           (0.04, 0, 0),                                               # forward: the stretch ends
           (0.02, 0, 0)]                                               # back 0.02
    longest, start = judges.backward_m(drive(pts))
    assert longest == pytest.approx(0.11)
    assert start == pytest.approx(0.15)
    vs = judges.judge({'backward_m': 0.02}, JudgeInput(drive(pts), 0.0, 1.0))
    assert not vs[0].passed


def test_backward_follows_the_heading_not_the_x_axis():
    # Heading -x, driving in -x: forward, not backward.
    pts = [(0.0, 0.0, math.pi), (-0.05, 0.0, math.pi), (-0.10, 0.0, math.pi)]
    assert judges.backward_m(drive(pts))[0] == 0.0


def test_moved_m():
    pts = [(0.0, 0.0, 0.0), (0.003, 0.004, 0.0), (0.0, 0.0, 0.0)]
    assert judges.moved_m(drive(pts)) == pytest.approx(0.005)
    vs = judges.judge({'moved_m': 0.01}, JudgeInput(drive(pts), 0.0, 1.0))
    assert vs[0].passed


def test_stop_distance():
    pts = [(0.0, 0, 0), (0.015, 0, 0), (0.03, 0, 0), (0.045, 0, 0), (0.055, 0, 0), (0.06, 0, 0),
           (0.0602, 0, 0), (0.0602, 0, 0)]
    samples = drive(pts)
    # Event at the second sample (t 0.05, x 0.015): path to x 0.06, where the speed falls below 0.01 m/s.
    path, stood = judges.stop_distance(samples, 0.05)
    assert path == pytest.approx(0.045)
    assert stood == pytest.approx(0.30)
    # Never stands: no stop distance.
    assert judges.stop_distance(drive([(0, 0, 0), (0.02, 0, 0), (0.04, 0, 0)]), 0.0)[1] is None


def test_stop_distance_verdict_from_the_speed_at_the_event():
    samples = drive([(0.0, 0, 0), (0.015, 0, 0), (0.03, 0, 0), (0.045, 0, 0), (0.055, 0, 0), (0.06, 0, 0),
                     (0.0602, 0, 0), (0.0602, 0, 0)])
    params = {'velocity_smoother/max_decel': [-2.5, 0.0, -3.2]}
    inp = JudgeInput(samples, 0.0, 1.0, events={'stop': 0.05}, event_speeds={'stop': 0.3}, params=params)
    # 0.3^2 / (2 * 2.5) = 0.018 m without latency: the 0.045 m path is too long.
    v = judges.judge({'stop_distance': {'after': 'stop', 'decel_mps2': 2.5, 'latency_s': 0.0}}, inp)[0]
    assert v.key == 'stop_distance after stop' and not v.passed
    assert v.measured == pytest.approx(0.045) and v.limit == '<= 0.018'
    # The deceleration from the stack's parameter (its size), plus 0.1 s at 0.3 m/s: 0.048 m.
    v = judges.judge({'stop_distance': {'after': 'stop', 'decel_mps2': ParamRef('velocity_smoother', 'max_decel', 0),
                                        'latency_s': 0.1}}, inp)[0]
    assert v.passed and v.limit == '<= 0.048'
    d = v.as_dict()
    assert d['speed_mps'] == 0.3 and d['limit_m'] == pytest.approx(0.048) and d['decel_mps2'] == 2.5
    assert d['latency_used_s'] == pytest.approx((0.045 - 0.018) / 0.3)
    assert 'velocity_smoother/max_decel[0] = -2.5' in v.note and 'after the event' in v.note
    # A parameter that was not read fails the verdict and says so.
    v = judges.judge({'stop_distance': {'after': 'stop', 'decel_mps2': ParamRef('velocity_smoother', 'max_decel', 5),
                                        'latency_s': 0.1}}, inp)[0]
    assert not v.passed and 'velocity_smoother/max_decel[5] not read' in v.note
    # The event did not fire.
    v = judges.judge({'stop_distance': {'after': 'stop', 'decel_mps2': 2.5, 'latency_s': 0.1}},
                     JudgeInput(samples, 0.0, 1.0))[0]
    assert not v.passed and 'did not fire' in v.note


def test_resolve_limit():
    params = {'a/b': [-2.5, 1.0], 'a/c': 0.15, 'a/d': 'text', 'a/e': None}
    assert judges.resolve_limit(0.3, params) == (0.3, '0.3')
    assert judges.resolve_limit(ParamRef('a', 'b', 0), params) == (2.5, 'a/b[0] = -2.5')
    assert judges.resolve_limit(ParamRef('a', 'c'), params) == (0.15, 'a/c = 0.15')
    for ref in (ParamRef('a', 'b'), ParamRef('a', 'd'), ParamRef('a', 'e'), ParamRef('a', 'x'), ParamRef('a', 'c', 0)):
        assert judges.resolve_limit(ref, params)[0] is None
    assert judges.stop_limit(2.0, 2.5, 0.5) == pytest.approx(0.8 + 1.0)


def test_first_motion_after():
    pts = [(0, 0, 0)] * 5 + [(0.01, 0, 0), (0.03, 0, 0)]
    assert judges.first_motion_after(drive(pts), 0.05) == pytest.approx(0.20)


# -- position state, estimate, duration, tilt ----------------------------------------------

def test_position_state():
    samples = [S(i, 0, 0, state='confirmed') for i in range(5)]
    assert judges.judge({'position_state': 'confirmed'}, JudgeInput(samples, 0, 5))[0].passed
    samples.append(S(5, 0, 0, state='unconfirmed'))
    v = judges.judge({'position_state': 'confirmed'}, JudgeInput(samples, 0, 6))[0]
    assert not v.passed and v.measured == '5 of 6 samples confirmed' and 'unconfirmed 1' in v.note


def test_estimate_error():
    samples = [S(i, 0, 0, est_along=0.01 * i, est_across=-0.002 * i) for i in range(11)]
    e = judges.estimate_error(samples)
    assert e['along_p95_m'] == pytest.approx(0.095)
    assert e['across_max_m'] == pytest.approx(0.02)
    vs = judges.judge({'estimate_error': {'along_p95_m': 0.05}}, JudgeInput(samples, 0, 1))
    assert not vs[0].passed


def test_duration_and_tilt():
    samples = [S(0, 0, 0, roll=math.radians(2)), S(1, 0, 0, pitch=math.radians(-6))]
    vs = judges.judge({'duration_s': 30, 'tilt_deg': 5}, JudgeInput(samples, 10.0, 25.0))
    assert vs[0].measured == pytest.approx(15.0) and vs[0].passed
    assert vs[1].measured == pytest.approx(6.0) and not vs[1].passed


# -- clearance between the rover's outline and a box -------------------------------------------
# Rover outline from base_link: front 0.237, rear 0.066, half width 0.087.

def test_clearance_box_straight_ahead():
    s = S(0, 0.0, 0.0, 0.0, entities={'b': (1.0, 0.0, 0.0)})
    d, eid = judges.clearance(s, {'b': (0.2, 0.2)})
    assert eid == 'b'
    assert d == pytest.approx(1.0 - 0.1 - 0.237)


def test_clearance_box_beside():
    s = S(0, 0.0, 0.0, 0.0, entities={'b': (0.0, 0.5, 0.0)})
    assert judges.clearance(s, {'b': (0.2, 0.2)})[0] == pytest.approx(0.5 - 0.1 - 0.087)


def test_clearance_rotated_box_corner():
    # A box turned 45 deg ahead of the rover: its corner points at the rover's front edge.
    half_diag = 0.1 * math.sqrt(2.0)
    s = S(0, 0.0, 0.0, 0.0, entities={'b': (0.237 + 0.05 + half_diag, 0.0, math.pi / 4)})
    assert judges.clearance(s, {'b': (0.2, 0.2)})[0] == pytest.approx(0.05)


def test_clearance_rotated_rover():
    # The rover heading +y; a box ahead of it (north) and one behind (south).
    s = S(0, 0.0, 0.0, math.pi / 2, entities={'n': (0.0, 0.6, 0.0), 's': (0.0, -0.4, 0.0)})
    d, eid = judges.clearance(s, {'n': (0.2, 0.2), 's': (0.2, 0.2)})
    assert eid == 's'
    assert d == pytest.approx(0.4 - 0.1 - 0.066)


def test_clearance_touching_is_zero():
    s = S(0, 0.0, 0.0, 0.0, entities={'b': (0.237 + 0.1, 0.0, 0.0)})
    assert judges.clearance(s, {'b': (0.2, 0.2)})[0] == pytest.approx(0.0, abs=1e-12)


def test_clearance_overlap_is_negative():
    # The box reaches 0.03 m into the rover's front.
    s = S(0, 0.0, 0.0, 0.0, entities={'b': (0.237 + 0.1 - 0.03, 0.0, 0.0)})
    assert judges.clearance(s, {'b': (0.2, 0.2)})[0] == pytest.approx(-0.03)


def test_clearance_at_an_event():
    samples = [S(0, 0.0, 0, speed=0.3, entities={'b': (1.0, 0, 0)}),
               S(1, 0.56, 0, speed=0.0, entities={'b': (1.0, 0, 0)}),
               S(2, 0.56, 0, speed=0.0, entities={})]
    boxes = {'b': (0.2, 0.2)}
    inp = JudgeInput(samples, 0, 2, events={'gone': 1.0}, boxes=boxes)
    v = judges.judge({'clearance_at': {'event': 'gone', 'max_m': 0.15}}, inp)[0]
    assert v.key == 'clearance at gone' and v.passed
    assert v.measured == pytest.approx(1.0 - 0.1 - 0.237 - 0.56)
    assert 'moved' not in v.note
    v = judges.judge({'clearance_at': {'event': 'gone', 'max_m': 0.05}}, inp)[0]
    assert not v.passed
    # At an event in a sample without the box: no value.
    v = judges.judge({'clearance_at': {'event': 'gone', 'max_m': 0.15}},
                     JudgeInput(samples, 0, 2, events={'gone': 2.0}, boxes=boxes))[0]
    assert not v.passed and 'no box' in v.note
    r = judges.report(JudgeInput(samples, 0, 2, events={'gone': 1.0}, boxes=boxes, event_speeds={'gone': 0.0}))
    assert r['events']['gone']['clearance_m'] == pytest.approx(0.103)
    assert r['events']['gone']['speed_mps'] == 0.0


def test_min_clearance_and_by_recovery():
    samples = [S(0, 0.0, 0, entities={'b': (1.0, 0, 0)}, recoveries=0),
               S(1, 0.5, 0, entities={'b': (1.0, 0, 0)}, recoveries=0),
               S(2, 0.3, 0, entities={'b': (1.0, 0, 0)}, recoveries=1),
               S(3, 0.55, 0, entities={'b': (1.0, 0, 0)}, recoveries=1),
               S(4, 0.4, 0, entities={'b': (1.0, 0, 0)}, recoveries=2)]
    boxes = {'b': (0.2, 0.2)}
    c = judges.min_clearance(samples, boxes)
    assert c['value_m'] == pytest.approx(1.0 - 0.1 - 0.237 - 0.55) and c['t'] == 3
    per = judges.clearance_by_recovery(samples, boxes)
    assert [p['recoveries'] for p in per] == [0, 1, 2]
    assert [p['min_clearance_m'] for p in per] == pytest.approx([0.163, 0.113, 0.263])
    v = judges.judge({'min_clearance_m': 0.05}, JudgeInput(samples, 0, 4, boxes=boxes))[0]
    assert v.passed and v.measured == pytest.approx(0.113)


# -- forward movement after the first stop before a box --------------------------------------------

def line(a, b, n, axis=0):
    """n points from a (exclusive) to b along x (axis 0) or y (axis 1), heading that axis."""
    yaw = 0.0 if axis == 0 else math.pi / 2
    pts = [a + (b - a) * (i + 1) / n for i in range(n)]
    return [(p, 0.0, yaw) if axis == 0 else (0.0, p, yaw) for p in pts]


def stand(p, n, axis=0):
    yaw = 0.0 if axis == 0 else math.pi / 2
    return [(p, 0.0, yaw) if axis == 0 else (0.0, p, yaw)] * n


def with_box(samples, box=(1.0, 0.0, 0.0)):
    for s in samples:
        s.entities = {'b': box}
    return samples


BOX = {'b': (0.2, 0.2)}
FIRST_STOP = ((Condition('traveled_distance', 0.3), Condition('stand_still', 1.0)),)


def forward_verdict(samples, max_m=0.02, stop=FIRST_STOP):
    return judges.judge({'forward_after_stop': {'stop': stop, 'max_m': max_m}},
                        JudgeInput(samples, 0.0, samples[-1].t, boxes=BOX))[0]


def test_forward_after_stop_allows_backing_up_but_not_passing_the_stop():
    # Stands 2 s at the start, drives 0.5 m, stops 2 s (the first stop: at 1 s standing), backs
    # up 0.3 m as a recovery, stands, drives on to 0.03 m past the stop; then the box is taken
    # away and the rover drives on: that does not count.
    pts = (stand(0.0, 40) + line(0.0, 0.5, 50) + stand(0.5, 40) + line(0.5, 0.2, 30) + stand(0.2, 20)
           + line(0.2, 0.53, 33))
    samples = with_box(drive(pts))
    after = drive(pts[-1:] + line(0.53, 0.9, 37), t0=samples[-1].t)[1:]
    f = judges.forward_after_stop(samples + after, 0.0, FIRST_STOP, BOX)
    # Last moving sample at 4.45 s: the first stop is 1 s later (one sample later at most).
    assert f['stop_x'] == pytest.approx(0.5) and 5.45 - 1e-9 <= f['stop_t'] <= 5.5 + 1e-9
    assert f['value_m'] == pytest.approx(0.03) and f['x'] == pytest.approx(0.53)
    v = forward_verdict(samples + after)
    assert v.key == 'forward_after_stop' and not v.passed and v.measured == pytest.approx(0.03)
    assert 'first stop at sim' in v.note and v.extra['stop_x'] == pytest.approx(0.5)
    # The same drive that stops again 0.01 m past the first stop passes.
    pts_ok = pts[:-33] + line(0.2, 0.51, 31)
    v = forward_verdict(with_box(drive(pts_ok)))
    assert v.passed and v.measured == pytest.approx(0.01)


def test_forward_after_stop_takes_the_stop_after_the_path():
    # A 2 s pause after 0.1 m is not the first stop (the trigger asks for 0.3 m of path); the
    # stop at 0.5 m is, and the rover stays there.
    pts = line(0.0, 0.1, 10) + stand(0.1, 40) + line(0.1, 0.5, 40) + stand(0.5, 60)
    f = judges.forward_after_stop(with_box(drive(pts)), 0.0, FIRST_STOP, BOX)
    assert f['stop_x'] == pytest.approx(0.5) and f['value_m'] == 0.0
    assert forward_verdict(with_box(drive(pts))).passed


def test_forward_after_stop_is_along_the_heading_it_stood_with():
    # Heading +y: 0.05 m sideways (x) is not ahead; 0.03 m along +y is.
    pts = line(0.0, 0.5, 50, axis=1) + stand(0.5, 40, axis=1)
    samples = drive(pts)
    t = samples[-1].t
    samples += [S(t + 0.05, 0.05, 0.5, math.pi / 2, speed=1.0, step=0.05),
                S(t + 0.10, 0.05, 0.53, math.pi / 2, speed=0.6, step=0.03, forward=0.03)]
    f = judges.forward_after_stop(with_box(samples, (0.0, 1.0, 0.0)), 0.0, FIRST_STOP, BOX)
    assert f['value_m'] == pytest.approx(0.03) and f['x'] == pytest.approx(0.05)


def test_forward_after_stop_without_a_stop_fails():
    pts = stand(0.0, 40) + line(0.0, 0.25, 25) + stand(0.25, 40)     # only 0.25 m of path
    v = forward_verdict(with_box(drive(pts)))
    assert not v.passed and v.measured is None and 'no first stop' in v.note
    # The first stop with no box in the world: judged, and said.
    v = forward_verdict(drive(line(0.0, 0.5, 50) + stand(0.5, 40)))
    assert v.passed and 'with no box in the world' in v.note and 'no sample with a box' in v.note


def test_first_sample_where_counts_within_the_act():
    # Standing before the act's start does not count (t0 = 2.0), as for the act's events.
    pts = stand(0.0, 80)
    samples = drive(pts)
    s = judges.first_sample_where(samples, 2.0, ((Condition('stand_still', 1.0),),))
    assert s.t == pytest.approx(3.0)
    s = judges.first_sample_where(samples, 2.0, ((Condition('elapsed', 0.5),),))
    assert s.t == pytest.approx(2.5)
    samples[-1].goal = 'aborted'
    s = judges.first_sample_where(samples, 0.0, ((Condition('goal', 'done'),),))
    assert s is samples[-1]


# -- goal verdicts ---------------------------------------------------------------------------------

def test_goal_verdicts():
    goal = {'status': 'aborted', 'error_code': 91, 'error_msg': 'course position unconfirmed: lane goals ...'}
    vs = judges.judge({'goal': 'aborted', 'error_code': 91, 'reason_contains': 'course position unconfirmed'},
                      JudgeInput([], 0, 1, goal=goal))
    assert all(v.passed for v in vs)
    vs = judges.judge({'goal': 'succeeded', 'error_code': 105}, JudgeInput([], 0, 1, goal=goal))
    assert [v.passed for v in vs] == [False, False]
    vs = judges.judge({'goal': 'succeeded'}, JudgeInput([], 0, 1, goal=None))
    assert not vs[0].passed and vs[0].measured == 'no result'
