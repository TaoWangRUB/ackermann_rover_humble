#!/usr/bin/env python3
"""Measure how far the rover really is from the lane centre.

Samples Gazebo's true pose of the rover, converts it to the course frame (the
course's sim.world_pose), finds the lane or junction connector the rover is
on in the session's lane map and prints, per section type (straight, curve,
junction), the mean, 95 % and maximum sideways deviation from the lane centre.

Needs the Gazebo Python bindings (gz.transport13, gz.msgs10), i.e. run it in
the container with the session's Gazebo environment:

  docker exec -e GZ_PARTITION=sim_session_78 -e GZ_IP=127.0.0.1 jazzy_slam_x86_64 bash -lc \\
    'source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; \\
     python3 /workspace/src/course_map/scripts/lane_deviation.py --seconds 60'

  --lane-map FILE   lane_map.json of the session (default: the newest
                    /tmp/course_map-*/*/lane_map.json, where robot_bringup writes it)
  --seconds N       stop after N seconds (default: until Ctrl-C / SIGTERM)
  --course FILE     course file: placement from its sim.world_pose (default placement
                    of the hall course: x 1.5, y -1.0, yaw 20 deg)
  --world-pose X Y YAW_DEG   the placement given directly
  --all             count samples at standstill too (default: only while moving, > 0.05 m/s)
  --cc URL          also compare the Control Center's estimated course position
                    (GET /api/ego, semanticMapPose) with the true pose
  --csv FILE        write every sample: time, course x y yaw, piece, section, offset, estimate error

Prints one table at the end and a line "RESULT {json}".
"""
import argparse
import glob
import json
import math
import os
import signal
import sys
import threading
import time
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from course_map.lane_deviation import LaneModel, percentile, summarise  # noqa: E402

MIN_SPEED = 0.05   # m/s


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def to_course(wp, x, y, yaw):
    wx, wy, wyaw = wp
    dx, dy = x - wx, y - wy
    c, s = math.cos(-wyaw), math.sin(-wyaw)
    return c * dx - s * dy, s * dx + c * dy, math.atan2(math.sin(yaw - wyaw), math.cos(yaw - wyaw))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--lane-map')
    ap.add_argument('--seconds', type=float)
    ap.add_argument('--course')
    ap.add_argument('--world-pose', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    ap.add_argument('--world', default='warehouse')
    ap.add_argument('--model', default='ackermann')
    ap.add_argument('--hz', type=float, default=10.0)
    ap.add_argument('--all', action='store_true')
    ap.add_argument('--cc')
    ap.add_argument('--csv')
    a = ap.parse_args()

    path = a.lane_map
    if not path:
        found = sorted(glob.glob('/tmp/course_map-*/*/lane_map.json'), key=os.path.getmtime)
        if not found:
            sys.exit('no lane map found: give --lane-map')
        path = found[-1]
    lane_map = json.load(open(path))
    model = LaneModel(lane_map)
    if a.world_pose:
        wp = (a.world_pose[0], a.world_pose[1], math.radians(a.world_pose[2]))
    elif a.course:
        from course_map.course import load_course
        p = load_course(a.course).sim_world_pose
        wp = (p.x, p.y, p.yaw)
    else:
        wp = (1.5, -1.0, math.radians(20.0))
    print(f'lane map {path}; course at world ({wp[0]:.3f}, {wp[1]:.3f}, {math.degrees(wp[2]):.1f} deg)', flush=True)

    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode

    lock = threading.Lock()
    latest = {}

    def on_pose(msg):
        for p in msg.pose:
            if p.name == a.model:
                with lock:
                    latest.update(x=p.position.x, y=p.position.y, yaw=quat_yaw(p.orientation),
                                  sim_t=msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9)
                return

    node = GzNode()
    node.subscribe(Pose_V, f'/world/{a.world}/pose/info', on_pose)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())

    devs = {}
    est_err = []
    csv = open(a.csv, 'w') if a.csv else None
    if csv:
        csv.write('sim_t,x,y,yaw,piece,section,offset,estimate_error\n')
    prev = None
    n_all = n_off = 0
    path_len = 0.0
    t_end = time.time() + a.seconds if a.seconds else None
    while not stop.is_set() and (t_end is None or time.time() < t_end):
        time.sleep(1.0 / a.hz)
        with lock:
            p = dict(latest)
        if not p:
            continue
        cx, cy, cyaw = to_course(wp, p['x'], p['y'], p['yaw'])
        speed = 0.0
        if prev is not None and p['sim_t'] > prev['sim_t']:
            speed = math.hypot(cx - prev['cx'], cy - prev['cy']) / (p['sim_t'] - prev['sim_t'])
            path_len += math.hypot(cx - prev['cx'], cy - prev['cy'])
        prev = {'cx': cx, 'cy': cy, 'sim_t': p['sim_t']}
        n_all += 1
        if speed < MIN_SPEED and not a.all:
            continue
        loc = model.locate(cx, cy, cyaw)
        if loc is None:
            n_off += 1
            continue
        devs.setdefault(loc['section'], []).append(loc['offset'])
        err = None
        if a.cc:
            try:
                with urllib.request.urlopen(a.cc + '/api/ego', timeout=1) as r:
                    e = json.load(r).get('semanticMapPose') or {}
                if e.get('valid'):
                    err = math.hypot(e['x'] - cx, e['y'] - cy)
                    est_err.append(err)
            except Exception:  # noqa: BLE001
                pass
        if csv:
            csv.write(f"{p['sim_t']:.2f},{cx:.4f},{cy:.4f},{cyaw:.4f},{loc['piece']},{loc['section']},"
                      f"{loc['offset']:.4f},{'' if err is None else format(err, '.4f')}\n")
    if csv:
        csv.close()

    summ = summarise(devs)
    allv = [abs(v) for v in sum(devs.values(), [])]
    out = {'lane_map': path, 'samples': n_all, 'counted': len(allv), 'travelled_m': round(path_len, 2),
           'sections': {k: {m: (round(v, 4) if isinstance(v, float) else v) for m, v in s.items()}
                        for k, s in summ.items()}}
    if allv:
        out['all'] = {'n': len(allv), 'mean': round(sum(allv) / len(allv), 4),
                      'p95': round(percentile(allv, 0.95), 4), 'max': round(max(allv), 4)}
    if est_err:
        out['estimate_error'] = {'n': len(est_err), 'mean': round(sum(est_err) / len(est_err), 4),
                                 'p95': round(percentile(est_err, 0.95), 4), 'max': round(max(est_err), 4)}
    print(f'{"section":10s} {"n":>6s} {"mean m":>8s} {"95 % m":>8s} {"max m":>8s}')
    for k in ('straight', 'curve', 'junction'):
        if k in summ:
            s = summ[k]
            print(f'{k:10s} {s["n"]:6d} {s["mean"]:8.3f} {s["p95"]:8.3f} {s["max"]:8.3f}')
    if 'all' in out:
        s = out['all']
        print(f'{"all":10s} {s["n"]:6d} {s["mean"]:8.3f} {s["p95"]:8.3f} {s["max"]:8.3f}')
    if est_err:
        s = out['estimate_error']
        print(f'estimated position vs true (CC semanticMapPose): n {s["n"]} mean {s["mean"]:.3f} '
              f'95 % {s["p95"]:.3f} max {s["max"]:.3f} m')
    if n_off:
        print(f'{n_off} samples matched no lane (heading across every piece)')
    print('RESULT', json.dumps(out), flush=True)


if __name__ == '__main__':
    main()
