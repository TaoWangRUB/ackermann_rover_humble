#!/usr/bin/env python3
"""Measure how far the rover really is from the lane centre, and where it stopped.

Samples Gazebo's true pose of the rover's base_link, the rear axle centre (the
point the controllers steer and the goal checkers test; in the rover model it
is the model frame, so the model's pose; the script reads the link's offset in
the model from pose/info once and applies it if it is not zero), converts it
to the course frame (the course's sim.world_pose), finds the lane or junction
connector the rover is on in the session's lane map and prints, per section
type (straight, curve, junction), the mean, 95 % and maximum sideways
deviation of base_link from the lane centre. With --goal it also prints where
base_link stopped relative to the goal: along and across the goal heading and
the heading difference, from the last pose when the script ends.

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
  --goal X Y YAW_DEG   goal pose in the course frame: print the stop error at the end
                    (stop_error_along_m: past the goal positive; stop_error_across_m: left
                    of the goal heading positive; stop_error_yaw_deg: rover - goal)
  --base-link NAME  link whose pose is measured (default: <model>/base_link)

Prints one table at the end and a line "RESULT {json}" (pose: base_link's).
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
from course_map.lane_deviation import (  # noqa: E402
    LaneModel, compose, percentile, stop_error, summarise, to_frame)

MIN_SPEED = 0.05   # m/s


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def to_course(wp, x, y, yaw):
    return to_frame(wp, x, y, yaw)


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
    ap.add_argument('--goal', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    ap.add_argument('--base-link')
    a = ap.parse_args()
    base_link_name = a.base_link or f'{a.model}/base_link'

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
    # base_link in the model frame, from the link's entry in pose/info (links are given
    # relative to their model); read once.
    link = {'offset': None, 'messages': 0}

    def on_pose(msg):
        model_pose = None
        for p in msg.pose:
            if p.name == a.model:
                model_pose = (p.position.x, p.position.y, quat_yaw(p.orientation))
            elif link['offset'] is None and p.name == base_link_name:
                with lock:
                    link['offset'] = (p.position.x, p.position.y, quat_yaw(p.orientation))
        with lock:
            link['messages'] += 1
        if model_pose is None:
            return
        with lock:
            latest.update(model=model_pose, sim_t=msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9)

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
    def base_in_course(p):
        """base_link's course pose from a sample (the model pose, with the link offset if any)."""
        off = link['offset']
        x, y, yaw = compose(p['model'], off) if off is not None else p['model']
        return to_course(wp, x, y, yaw)

    while not stop.is_set() and (t_end is None or time.time() < t_end):
        time.sleep(1.0 / a.hz)
        with lock:
            p = dict(latest)
        if not p:
            continue
        cx, cy, cyaw = base_in_course(p)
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
    off = link['offset']
    out = {'pose': 'base_link (rear axle centre)', 'base_link': base_link_name,
           'base_link_offset': None if off is None else [round(off[0], 4), round(off[1], 4),
                                                         round(math.degrees(off[2]), 3)],
           'lane_map': path, 'samples': n_all, 'counted': len(allv), 'travelled_m': round(path_len, 2),
           'sections': {k: {m: (round(v, 4) if isinstance(v, float) else v) for m, v in s.items()}
                        for k, s in summ.items()}}
    if off is None:
        print(f'{base_link_name} not in pose/info ({link["messages"]} messages): the model pose is '
              'taken (the rover model frame is base_link)', flush=True)
    elif any(abs(v) > 1e-6 for v in off):
        print(f'{base_link_name} is offset in the model by ({off[0]:.4f}, {off[1]:.4f}, '
              f'{math.degrees(off[2]):.2f} deg): applied', flush=True)
    if a.goal:
        with lock:
            p = dict(latest)
        if p:
            sx, sy, syaw = base_in_course(p)
            gx, gy, gyaw = a.goal[0], a.goal[1], math.radians(a.goal[2])
            along, across, dyaw = stop_error(sx, sy, syaw, gx, gy, gyaw)
            out.update(goal=[gx, gy, a.goal[2]], stop_pose=[round(sx, 4), round(sy, 4), round(math.degrees(syaw), 2)],
                       stop_error_along_m=round(along, 4), stop_error_across_m=round(across, 4),
                       stop_error_yaw_deg=round(math.degrees(dyaw), 2))
            print(f'stop at course ({sx:.3f}, {sy:.3f}, {math.degrees(syaw):.1f} deg) vs goal ({gx:.3f}, '
                  f'{gy:.3f}, {a.goal[2]:.1f} deg): along {along:+.3f} m (past the goal +), across '
                  f'{across:+.3f} m (left +), heading {math.degrees(dyaw):+.1f} deg', flush=True)
        else:
            print('no pose received: no stop error', flush=True)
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
