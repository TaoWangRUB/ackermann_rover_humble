"""The command line side: session.env as start_sim_session.sh writes it, whether the session it
names still runs, what --describe tells run_scenario.sh, output that goes away mid-run."""

import os
import shlex
import subprocess
import sys
import time

from conftest import COURSE_DIR, PACKAGE, REPO, SCENARIO_DIR
from driving_scenarios import cli
from driving_scenarios.scenario import load_scenario


def test_session_env_written_by_bash_reads_back(tmp_path):
    # start_sim_session.sh writes KEY=<printf %q value>; the runner must read the same values.
    values = {'COURSE': 'src/course_map/config/courses/hall.yaml', 'START_POSE_ERROR': '0.10,0.08,8',
              'LANE_FRAME_DUMP': '', 'COURSE_START': 'place:start', 'ODD': "it's a b;c"}
    script = ''.join(f'printf "%s=%q\\n" {k} {shlex.quote(v)}\n' for k, v in values.items())
    out = subprocess.run(['bash', '-c', script], capture_output=True, text=True, check=True).stdout
    p = tmp_path / 'session.env'
    p.write_text('# Options of the simulator session\n' + out)
    assert cli.read_session_env(str(p)) == values


def test_session_env_speed_profile_reads_back(tmp_path):
    # The speed profile line as start_sim_session.sh writes it, for both profiles it starts.
    for profile in ('sim', 'rover'):
        out = subprocess.run(['bash', '-c', f'printf "%s=%q\\n" SPEED_PROFILE {profile}'],
                             capture_output=True, text=True, check=True).stdout
        p = tmp_path / f'session_{profile}.env'
        p.write_text('# Options of the simulator session\n' + out)
        assert cli.read_session_env(str(p)) == {'SPEED_PROFILE': profile}


def test_describe_gives_the_speed_profile(write_scenario):
    # run_scenario.sh starts the session by SCENARIO_SPEED_PROFILE: rover with --rover-speed,
    # sim and any with the start script's default (the simulator's profile).
    for profile in ('sim', 'rover', 'any'):
        path = write_scenario(f"""\
            format: 1
            name: profile_{profile}
            description: a test
            course: hall
            session: {{speed_profile: {profile}}}
            init:
              position: {{place: start}}
            story:
              - act: wait
                action: {{wait: 1.0}}
            """, name=f'profile_{profile}')
        assert f'SCENARIO_SPEED_PROFILE={profile}' in cli.describe(load_scenario(path, course_dir=COURSE_DIR))


def test_session_gone():
    assert 'names no LAUNCH_PID' in cli.session_gone({})
    p = subprocess.Popen(['sleep', '30'], env=dict(os.environ, SIM_SESSION='sim_session_test'))
    try:
        # Until the child has exec'd, /proc shows the parent's environment.
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            with open(f'/proc/{p.pid}/cmdline', 'rb') as f:
                if f.read().startswith(b'sleep'):
                    break
            time.sleep(0.01)
        env = {'LAUNCH_PID': str(p.pid), 'SESSION_NAME': 'sim_session_test'}
        assert cli.session_gone(env) is None
        assert 'is not the simulation of sim_session_other' in cli.session_gone(
            dict(env, SESSION_NAME='sim_session_other'))
    finally:
        p.terminate()
        p.wait()
    assert 'has ended' in cli.session_gone(env)


def load(name):
    return load_scenario(os.path.join(SCENARIO_DIR, name + '.yaml'), course_dir=COURSE_DIR)


def test_describe_says_what_a_session_needs():
    assert cli.describe(load('goal_refused_unconfirmed')) == [
        'SCENARIO_NAME=goal_refused_unconfirmed', 'SCENARIO_COURSE=hall', 'SCENARIO_INIT_PLACE=start',
        'SCENARIO_START_PLACE=start', 'SCENARIO_LANE_CONTROLLER=frenet', 'SCENARIO_COURSE_MARKERS=off',
        'SCENARIO_SPEED_PROFILE=rover', 'SCENARIO_LANE_BORROW=any']
    assert 'SCENARIO_COURSE_MARKERS=any' in cli.describe(load('lane_keep_lap'))


def test_describe_without_an_init_place(write_scenario):
    # An init that is a lane position: no init place; the session starts at the course's start.
    path = write_scenario("""\
        format: 1
        name: lane_init
        description: a test
        course: hall
        init:
          position: {lane: {road: loop, lane: forward, s: 1.0}}
        story:
          - act: wait
            action: {wait: 1.0}
        """, name='lane_init')
    lines = cli.describe(load_scenario(path, course_dir=COURSE_DIR))
    assert "SCENARIO_INIT_PLACE=''" in lines and 'SCENARIO_START_PLACE=start' in lines


def test_say_survives_output_that_went_away():
    code = ('import sys\nfrom driving_scenarios.cli import say\n'
            'for i in range(3):\n    say("x" * 100000)\n'
            'print("done", file=sys.stderr)\n')
    env = dict(os.environ, PYTHONPATH=PACKAGE + os.pathsep + os.environ.get('PYTHONPATH', ''))
    p = subprocess.Popen([sys.executable, '-c', code], stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    p.stdout.close()
    _, err = p.communicate(timeout=60)
    assert p.returncode == 0, err
    assert b'done' in err


# -- run_scenario.sh --all after a scenario PX4 could not run ---------------------------------

def run_px4_policy(calls: str, **env) -> str:
    """The PX4 failure policy block of run_scenario.sh, with the session commands stubbed."""
    text = open(os.path.join(REPO, 'scripts', 'run_scenario.sh')).read()
    block = text[text.index('# ── PX4 failure policy'):text.index('# ── end of the PX4 failure policy')]
    script = (block + 'log() { echo "LOG $*"; }\n'
              'stop_session() { echo STOP; return "${STOP_RC:-0}"; }\n'
              'start_session() { echo START; return "${START_RC:-0}"; }\n'
              'START_FAILED=false\n' + calls +
              '\necho "STATE failures=${PX4_FAILURES} stop=${PX4_STOP} start_failed=${START_FAILED}"\n')
    return subprocess.run(['bash', '-c', script], capture_output=True, text=True, check=True,
                          env=dict(os.environ, **env)).stdout


def test_first_px4_failure_restarts_the_session_and_a_second_stops_the_run():
    out = run_px4_policy('after_px4_failure health stop_for_box true\n'
                         'after_px4_failure arming stop_for_box_abort true')
    assert out.splitlines() == [
        'LOG PX4 failure (health) in stop_for_box: restarting the session', 'STOP', 'START',
        'LOG PX4 failure: session restarted',
        'LOG a second PX4 failure (arming, stop_for_box_abort) in this run: no further scenario; '
        'the session stays up for a look',
        'STATE failures=2 stop=true start_failed=false']


def test_px4_failure_in_the_last_scenario_leaves_the_session_as_it_is():
    out = run_px4_policy('after_px4_failure drive stop_on_cancel false')
    assert 'STOP' not in out.split() and 'START' not in out.split()
    assert 'no scenario follows' in out
    assert out.splitlines()[-1] == 'STATE failures=1 stop=false start_failed=false'


def test_a_restart_that_fails_starts_nothing_more():
    out = run_px4_policy('after_px4_failure health stop_for_box true', START_RC='1')
    assert 'LOG PX4 failure: the session could not be restarted' in out
    assert out.splitlines()[-1] == 'STATE failures=1 stop=false start_failed=true'


# -- run_scenario.sh: the thread backtrace as the container's root ---------------------------

def run_root_backtrace(tmp_path, result, gdb_output='Thread 1 (Thread 0x7f (LWP 4242) "px4"):\n#0 poll ()\n',
                       pid='4242') -> str:
    """root_backtrace of run_scenario.sh on a result folder, with gdb and the PID lookup stubbed."""
    import json
    (tmp_path / 'result.json').write_text(json.dumps(result))
    text = open(os.path.join(REPO, 'scripts', 'run_scenario.sh')).read()
    block = text[text.index('# ── PX4 failure policy'):text.index('# ── end of the PX4 failure policy')]
    script = (block + 'log() { echo "LOG $*"; }\nNAME=sim_session_77\n'
              f'session_px4_pid() {{ echo {pid}; }}\n'
              'root_gdb_bt() { echo "GDB $1" >&2; printf "%s" "${GDB_OUT}"; }\n'
              f'root_backtrace {tmp_path}\n')
    return subprocess.run(['bash', '-c', script], capture_output=True, text=True, check=True,
                          env=dict(os.environ, GDB_OUT=gdb_output)).stdout


REFUSED = {'px4_failure': {'kind': 'drive'},
           'px4_evidence': {'backtrace': {'file': 'px4_threads_bt.txt', 'pid': 4242,
                                          'error': 'ptrace not permitted as the container user'}}}


def test_a_refused_backtrace_is_taken_as_the_container_root(tmp_path):
    out = run_root_backtrace(tmp_path, REFUSED)
    assert "thread backtrace taken as the container's root" in out
    text = (tmp_path / 'px4_threads_bt_root.txt').read_text()
    assert 'GDB 4242' in text and 'Thread 1' in text


def test_no_root_backtrace_when_the_runner_has_one_or_px4_was_not_the_reason(tmp_path):
    ok = {'px4_failure': {'kind': 'health'}, 'px4_evidence': {'backtrace': {'file': 'px4_threads_bt.txt', 'pid': 1}}}
    for result in (ok, {'verdict': 'PASS'}, {'px4_failure': {'kind': 'arming'}}):
        assert run_root_backtrace(tmp_path, result) == ''
        assert not (tmp_path / 'px4_threads_bt_root.txt').exists()


def test_a_root_backtrace_that_fails_is_said(tmp_path):
    out = run_root_backtrace(tmp_path, REFUSED, gdb_output='ptrace: Operation not permitted.\n')
    assert 'failed too' in out
    assert run_root_backtrace(tmp_path, dict(REFUSED, px4_evidence={'error': 'boom'}), pid='') \
        == 'LOG PX4 evidence: no px4 process of session sim_session_77: no thread backtrace\n'
