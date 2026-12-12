"""run_scenario: run one driving scenario in the running simulator session.

  ros2 run driving_scenarios run_scenario NAME|FILE [--result-dir DIR] [--session-env FILE]
  ros2 run driving_scenarios run_scenario --list
  ros2 run driving_scenarios run_scenario --describe NAME|FILE

Runs in the container with the session's environment (ROS_DOMAIN_ID, GZ_PARTITION, GZ_IP;
scripts/run_scenario.sh on the host sets it up and starts a session when none runs). The
session's options come from the session.env that scripts/start_sim_session.sh writes once
the session is ready (in the container: /tmp/sim_session_<domain>/session.env).

Exit code: 0 PASS, 1 FAIL, 2 ABORTED, 3 NOT RUN. The result (result.json, samples.csv) goes
to --result-dir, default /tmp/driving_scenarios/<name>_<date>_<time>/.
"""

import argparse
import json
import math
import os
import shlex
import subprocess
import sys
from datetime import datetime
from typing import Any, Dict, List, Optional

from . import evidence as px4_evidence
from . import report
from .runner import DRIVE_MODES, VERDICT_CODES, Runner, drive_mode_of, session_misfits
from .scenario import Scenario, ScenarioError, load_scenario, resolve_scenario, scenario_names

RESULT_BASE = '/tmp/driving_scenarios'


def say(line: str) -> None:
    """Print a line. If the output has gone away (the terminal or the docker client that
    showed it ended: broken pipe), the rest goes to /dev/null: a print must not stop a run
    in its clean-up (cancel, disarm, result file)."""
    try:
        print(line, flush=True)
    except OSError:
        try:
            os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        except OSError:
            pass


def read_session_env(path: str) -> Dict[str, str]:
    """KEY=VALUE lines as start_sim_session.sh writes them (values shell-quoted)."""
    out: Dict[str, str] = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#') or '=' not in line:
                continue
            k, _, v = line.partition('=')
            try:
                parts = shlex.split(v)
            except ValueError:
                parts = [v]
            out[k.strip()] = parts[0] if parts else ''
    return out


def session_gone(env: Dict[str, str]) -> Optional[str]:
    """Why the session of a session.env does not run any more (None: it runs)."""
    pid, name = env.get('LAUNCH_PID', ''), env.get('SESSION_NAME', '')
    if not pid.isdigit():
        return 'it names no LAUNCH_PID'
    try:
        with open(f'/proc/{pid}/environ', 'rb') as f:
            environ = f.read().split(b'\0')
    except OSError:
        return f'its simulation (launch pid {pid}) has ended'
    if f'SIM_SESSION={name}'.encode() not in environ:
        return f'pid {pid} is not the simulation of {name} any more'
    return None


def lane_map_difference(sc: Scenario, path: str) -> Optional[str]:
    """The session's lane map against the scenario's course: the places must be the same."""
    with open(path, encoding='utf-8') as f:
        theirs = {p['name']: (p['x'], p['y'], p['yaw']) for p in json.load(f).get('places', [])}
    diff = []
    for p in sc.layout.places:
        t = theirs.get(p.name)
        if t is None or math.hypot(t[0] - p.pose[0], t[1] - p.pose[1]) > 2e-3 or \
                abs(math.atan2(math.sin(t[2] - p.pose[2]), math.cos(t[2] - p.pose[2]))) > 1e-3:
            diff.append(p.name)
    if diff:
        return (f"the session's course differs from {sc.course_file} (places {', '.join(diff[:6])}): "
                'restart the session after building course_map')
    return None


def git_state() -> Dict[str, Any]:
    """Commit of the workspace this package was built from (symlink install: the source tree)."""
    d = os.path.dirname(os.path.realpath(__file__))
    try:
        head = subprocess.run(['git', '-C', d, 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=5)
        if head.returncode != 0:
            return {'git_commit': 'unknown', 'git_note': head.stderr.strip()[:200]}
        dirty = subprocess.run(['git', '-C', d, 'status', '--porcelain', '--untracked-files=no'],
                               capture_output=True, text=True, timeout=10)
        return {'git_commit': head.stdout.strip(), 'git_dirty': bool(dirty.stdout.strip())}
    except (OSError, subprocess.SubprocessError) as e:
        return {'git_commit': 'unknown', 'git_note': str(e)[:200]}


def _now() -> str:
    return datetime.now().strftime('%Y-%m-%d %H:%M:%S')


def finish(result: Dict[str, Any], result_dir: str, runner: Optional[Runner] = None) -> int:
    """Write result.json and samples.csv, print the table, where the result is and END."""
    os.makedirs(result_dir, exist_ok=True)
    if runner is not None and runner.samples:
        report.write_csv(runner.samples, runner.clearances, os.path.join(result_dir, 'samples.csv'))
        result['samples_csv'] = os.path.join(result_dir, 'samples.csv')
    result['result_dir'] = result_dir
    report.write_json(result, os.path.join(result_dir, 'result.json'))
    if result.get('acts') or (result.get('story') or {}).get('verdicts'):
        say(report.table(result))
    verdict = result['verdict']
    say(f'VERDICT {verdict}' + (f': {result["reason"]}' if result.get('reason') else ''))
    say(f'RESULT_DIR {result_dir}')
    say(f'END scenario {result["scenario"]} {verdict} {_now()}')
    return VERDICT_CODES[verdict]


def _not_run(name: str, reason: str, result_dir: str, extra: Optional[Dict[str, Any]] = None) -> int:
    say(f'START scenario {name} {_now()}')
    say(f'NOT RUN: {reason}')
    result = {'scenario': name, 'verdict': 'NOT RUN', 'reason': reason, 'exit_code': VERDICT_CODES['NOT RUN'],
              'started': datetime.now().astimezone().isoformat(timespec='seconds'), **(extra or {})}
    return finish(result, result_dir)


def describe(sc: Scenario) -> List[str]:
    """What run_scenario.sh needs to start a fitting session (shell assignments)."""
    init_place = sc.init.position.place or ''
    start = init_place or (sc.course_obj.sim_start or '')
    lines = {'SCENARIO_NAME': sc.name, 'SCENARIO_COURSE': sc.course, 'SCENARIO_INIT_PLACE': init_place,
             'SCENARIO_START_PLACE': start, 'SCENARIO_LANE_CONTROLLER': sc.session.lane_controller,
             'SCENARIO_COURSE_MARKERS': sc.session.course_markers,
             'SCENARIO_SPEED_PROFILE': sc.session.speed_profile,
             'SCENARIO_LANE_BORROW': sc.session.lane_borrow}
    return [f'{k}={shlex.quote(v)}' for k, v in lines.items()]


def main(argv=None) -> int:
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass
    ap = argparse.ArgumentParser(prog='run_scenario', description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scenario', nargs='?', help='a scenario name of this package or a scenario file')
    ap.add_argument('--result-dir', help=f'where the result goes (default {RESULT_BASE}/<name>_<date>_<time>)')
    ap.add_argument('--session-env', help='session.env of the running session '
                                          '(default /tmp/sim_session_<ROS_DOMAIN_ID>/session.env)')
    ap.add_argument('--list', action='store_true', help="print this package's scenario names")
    ap.add_argument('--describe', action='store_true',
                    help='print what the scenario needs from a session (shell lines); no ROS')
    a = ap.parse_args(argv)

    if a.list:
        print('\n'.join(scenario_names()))
        return 0
    if not a.scenario:
        ap.error('give a scenario name or file')
    stem = os.path.splitext(os.path.basename(a.scenario))[0]
    result_dir = a.result_dir or os.path.join(RESULT_BASE, f'{stem}_{datetime.now().strftime("%Y%m%d_%H%M%S")}')
    try:
        sc = load_scenario(resolve_scenario(a.scenario))
    except ScenarioError as e:
        if a.describe:
            print(f'ERROR {e}', file=sys.stderr)
            return VERDICT_CODES['NOT RUN']
        return _not_run(stem, str(e), result_dir)
    if a.describe:
        print('\n'.join(describe(sc)))
        return 0

    meta = {**git_state(), 'runner_pid': os.getpid()}
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    env_path = a.session_env or f'/tmp/sim_session_{domain or "78"}/session.env'
    if not os.path.isfile(env_path):
        return _not_run(sc.name, f'no session.env at {env_path}: start the session with scripts/start_sim_session.sh '
                                 '(or run scripts/run_scenario.sh, which starts one)', result_dir, meta)
    session = read_session_env(env_path)
    # Every result names the session's PX4 drive mode, also one that is not run.
    mode = drive_mode_of(session)
    meta.update(drive_mode=mode, drive_mode_name=DRIVE_MODES.get(mode, {}).get('name', mode))
    gone = session_gone(session)
    if gone:
        return _not_run(sc.name, f'no running session: {env_path} is stale ({gone})', result_dir, meta)
    misfit = session_misfits(sc, session, dict(os.environ))
    if misfit:
        return _not_run(sc.name, 'the session does not fit the scenario: ' + '; '.join(misfit), result_dir,
                        {**meta, 'session': session})
    lane_map_file = session.get('LANE_MAP', '')
    if lane_map_file and os.path.isfile(lane_map_file):
        diff = lane_map_difference(sc, lane_map_file)
        if diff:
            return _not_run(sc.name, diff, result_dir, {**meta, 'session': session})
        meta['lane_map_check'] = f'same places as {lane_map_file}'
    else:
        meta['lane_map_check'] = f'not compared (no lane map file {lane_map_file!r})'

    # Only now the ROS and Gazebo sides (both need the session's environment).
    from course_map.geometry import lane_map
    from course_map.lane_deviation import LaneModel
    from .rover import RosRover
    from .truth import GazeboTruth, GazeboWorld

    world = session.get('WORLD', 'warehouse')
    wp = sc.course_obj.sim_world_pose
    course_in_world = (wp.x, wp.y, wp.yaw) if wp is not None else (0.0, 0.0, 0.0)
    lanes = LaneModel(lane_map(sc.layout))
    truth = GazeboTruth(world, course_in_world)
    gz_world = GazeboWorld(world, course_in_world)
    rover = RosRover()
    session_name = session.get('SESSION_NAME') or os.environ.get('SIM_SESSION', '')
    runner = Runner(sc, rover, truth, gz_world, lanes, session, dict(os.environ), meta=meta, log=say,
                    evidence=lambda kind: px4_evidence.collect(result_dir, session_name))
    try:
        result = runner.run()
    finally:
        rover.close()
        truth.close()
    result['pose_link_offset'] = truth.link_offset
    return finish(result, result_dir, runner)


if __name__ == '__main__':
    sys.exit(main())
