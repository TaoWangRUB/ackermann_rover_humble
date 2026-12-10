#!/usr/bin/env python3
"""Recording for study_lane_start real / realgrid / realframe (openspec add-marker-free-course-start).

study_real_prep.py RECORDER.jsonl DUMP.txt OUT_DIR

RECORDER.jsonl: a simulator session's recorder lines (Gazebo pose of the rover in the course frame "g",
TF odom -> base_link "o", localizer status "loc"); DUMP.txt: lane_marking_localizer's frame_dump_file of
the same session. Writes OUT_DIR/frames.txt (the dump), odom.txt, truth.txt ("t x y yaw"), states.txt
("t position" at each logged change), meta.txt ("t_prior T": the first /course_localizer/pose or status
with a position, whichever is earlier).
"""
import json
import os
import shutil
import sys


def main():
    rec, dump, out = sys.argv[1], sys.argv[2], sys.argv[3]
    os.makedirs(out, exist_ok=True)
    shutil.copyfile(dump, os.path.join(out, 'frames.txt'))
    odom, truth, states = [], [], []
    last_pos, t_prior, t_cp = None, None, None
    with open(rec) as f:
        for line in f:
            if not line.strip():
                continue
            r = json.loads(line)
            k = r.get('k')
            if k == 'o':
                odom.append((r['t'], *r['p'][:3]))
            elif k == 'g':
                truth.append((r['t'], *r['p'][:3]))
            elif k == 'cp':
                t_cp = r['t'] if t_cp is None else min(t_cp, r['t'])
            elif k == 'loc' and r.get('t') is not None:
                pos = next((x.split('=', 1)[1] for x in r['s'].split(';') if x.startswith('position=')), None)
                if pos and pos != last_pos:
                    states.append((r['t'], pos))
                    last_pos = pos
                    if t_prior is None and pos != 'unknown':
                        t_prior = r['t']
    if t_cp is not None:   # the first /course_localizer/pose: the tick that set the prior
        t_prior = t_cp if t_prior is None else min(t_prior, t_cp)
    odom.sort()
    truth.sort()
    for name, rows in (('odom.txt', odom), ('truth.txt', truth)):
        with open(os.path.join(out, name), 'w') as f:
            for t, x, y, yaw in rows:
                f.write(f'{t:.6f} {x:.6f} {y:.6f} {yaw:.7f}\n')
    with open(os.path.join(out, 'states.txt'), 'w') as f:
        for t, p in states:
            f.write(f'{t:.3f} {p}\n')
    with open(os.path.join(out, 'meta.txt'), 'w') as f:
        if t_prior is not None:
            f.write(f't_prior {t_prior:.4f}\n')
    print(f'{out}: odometry {len(odom)}, truth {len(truth)}, states {len(states)}, t_prior {t_prior}')


if __name__ == '__main__':
    main()
