"""The PX4 drive mode of a session (start_sim_session.sh --drive-mode speed_rate|manual): the
start script's option, launch lines and session.env; the runner records the mode with every
result and reads the parameters of the mode that runs; the report names it."""

import json
import os
import subprocess

import pytest
import yaml

from conftest import COURSE_DIR, REPO, SCENARIO_DIR
from driving_scenarios import cli, report
from driving_scenarios.runner import DRIVE_MODES, STACK_PARAMETERS, drive_mode_of, stack_parameters
from driving_scenarios.scenario import load_scenario
from fakes import SESSION, FakeSim, make_runner

START = os.path.join(REPO, 'scripts', 'start_sim_session.sh')
RUN = os.path.join(REPO, 'scripts', 'run_scenario.sh')


def text(path):
    return open(path, encoding='utf-8').read()


def between(t, first, last, include_last=True):
    a = t.index(first)
    b = t.index(last, a)
    return t[a:b + (len(last) if include_last else 0)]


def bash(script):
    return subprocess.run(['bash', '-c', script], capture_output=True, text=True)


# -- start_sim_session.sh ------------------------------------------------------------------

def run_options(*args):
    block = between(text(START), 'COURSE="hall"\n', 'NAME="sim_session_${DOMAIN}"', include_last=False)
    return bash('set -euo pipefail\nset -- ' + ' '.join(args) + '\n' + block +
                'echo "DRIVE_MODE=${DRIVE_MODE}"\n')


def test_start_option_drive_mode():
    r = run_options()
    assert r.returncode == 0, r.stderr
    assert 'DRIVE_MODE=speed_rate' in r.stdout          # the user's rule of 2026-12-11
    for given in ('manual', 'speed_rate'):
        for args in (('--drive-mode', given), (f'--drive-mode={given}',)):
            r = run_options(*args)
            assert r.returncode == 0, r.stderr
            assert f'DRIVE_MODE={given}' in r.stdout
    for wrong in ('speed_steering', 'all', 'Manual'):
        r = run_options('--drive-mode', wrong)
        assert r.returncode == 2 and '--drive-mode must be speed_rate or manual' in r.stderr
    r = run_options('--drive-mode')
    assert r.returncode == 2 and '--drive-mode needs a value' in r.stderr


def mode_block(mode, speed='sim'):
    """The drive mode's variables and the px4_bringup launch line for a mode and speed profile."""
    t = text(START)
    names = between(t, '# Drive mode (see the header): the px4_bringup node', '\nfi\n')
    px4 = between(t, 'PX4B_CMD="ros2 launch px4_bringup', '\nfi\n')
    script = (f'DRIVE_MODE={mode} SPEED_PROFILE={speed} DRIVE_CALIBRATION_FILE=/cal.yaml\n'
              + names + '\n' + px4 + '\necho "$PX4B_CMD"\necho "NODE=$MODE_NODE NAME=$MODE_NAME"\n')
    r = bash(script)
    assert r.returncode == 0, r.stderr
    return r.stdout.splitlines()


@pytest.mark.parametrize('mode, node, name', [
    ('speed_rate', '/rover_speed_rate_mode', 'Rover Speed Rate'),
    ('manual', '/rover_manual_mode', 'RoverManual'),
])
def test_start_px4_bringup_line(mode, node, name):
    for speed in ('sim', 'rover'):
        cmd, names = mode_block(mode, speed)
        assert f' mode_type:={mode} ' in cmd
        assert 'reversible_drive:=true auto_activate:=true' in cmd
        # RoverManual's drive calibration only in manual mode with the simulator's profile.
        assert ('drive_calibration:=/cal.yaml' in cmd) == (mode == 'manual' and speed == 'sim')
        assert names == f'NODE={node} NAME={name}'
    # The mode names are the ones the mode nodes register (px4_bringup's mains).
    main = 'rover_speed_rate_main.cpp' if mode == 'speed_rate' else 'rover_manual_main.cpp'
    assert f'kModeName[] = "{name}"' in text(os.path.join(REPO, 'src', 'px4_bringup', 'src', main))
    assert DRIVE_MODES[mode]['name'] == name


def test_start_gives_nav2_and_the_monitor_the_mode():
    t = text(START)
    launch = between(t, 'SIM_CMD="ros2 launch robot_bringup', "SIM_CMD+=\" 'gazebo_args:=${GAZEBO_ARGS}'\"")
    monitor = between(t, 'MON_CMD="ros2 launch rover_monitor', 'new_window monitor', include_last=False)
    for mode in ('speed_rate', 'manual'):
        out = bash(f'DRIVE_MODE={mode} LANE_CONTROLLER=frenet LANE_BORROW=false SPEED_PROFILE=sim '
                   'COURSE_ARGS="course:=hall" CT_DIR=/tmp/x GAZEBO_ARGS="-s" NAV2_SPEED_FILE=f\n'
                   + launch + '\n' + monitor
                   + '\necho "$SIM_CMD"\necho "$MON_CMD"\n')
        assert out.returncode == 0, out.stderr
        sim_cmd, mon_cmd = out.stdout.splitlines()
        assert f' drive_mode:={mode}' in sim_cmd
        assert f' drive_mode:={mode}' in mon_cmd
    # The drive nodes stage 7 waits for take the mode's node.
    assert ',${MODE_NODE},' in between(t, 'DRIVE_NODES="', 'DRIVE_NODES+=",/telemetry_publisher"')
    assert '/rover_manual_mode,' not in between(t, 'DRIVE_NODES="', 'DRIVE_NODES+=",/telemetry_publisher"')


def test_start_writes_the_drive_mode_to_session_env(tmp_path):
    block = between(text(START), 'SESSION_ENV_TEXT="$(', '\n)"\n')
    for mode in ('speed_rate', 'manual'):
        r = bash(f'NAME=sim_session_72 T0=$(date +%s) DRIVE_MODE={mode}\n' + block +
                 '\nprintf "%s\\n" "${SESSION_ENV_TEXT}"\n')
        assert r.returncode == 0, r.stderr
        p = tmp_path / 'session.env'
        p.write_text(r.stdout)
        env = cli.read_session_env(str(p))
        assert env['DRIVE_MODE'] == mode
        assert drive_mode_of(env) == mode


def test_run_scenario_names_the_drive_mode():
    t = text(RUN)
    assert '(drive mode ${SESS_DRIVE_MODE:-manual})' in t


# -- the runner and its result -------------------------------------------------------------

def scenario(tmp_path):
    d = {'format': 1, 'name': 'test_scenario', 'description': 'a test', 'course': 'hall',
         'session': {'lane_controller': 'frenet', 'course_markers': 'any'},
         'init': {'position': {'course': {'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0}}},
         'story': [{'act': 'drive', 'action': {'acquire_position': {'course': {'x': 2.0, 'y': 0.0, 'yaw_deg': 0.0}}},
                    'timeout_s': 60.0, 'expect': {'goal': 'succeeded'}}],
         'expect': {'tilt_deg': 5.0}}
    p = tmp_path / 'test_scenario.yaml'
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return load_scenario(str(p), course_dir=COURSE_DIR)


def test_drive_mode_of_a_session():
    assert drive_mode_of({}) == 'manual'           # written before DRIVE_MODE existed: RoverManual
    assert drive_mode_of({'DRIVE_MODE': ''}) == 'manual'
    assert drive_mode_of({'DRIVE_MODE': 'speed_rate'}) == 'speed_rate'
    assert stack_parameters('manual') == STACK_PARAMETERS + DRIVE_MODES['manual']['parameters']
    assert stack_parameters('speed_rate') == STACK_PARAMETERS + DRIVE_MODES['speed_rate']['parameters']
    assert stack_parameters('other') == STACK_PARAMETERS
    assert not any(k.startswith('rover_') for k in STACK_PARAMETERS)


def test_a_speed_rate_run_names_its_mode_and_reads_its_node(tmp_path):
    runner, sim, rover, world, lines = make_runner(scenario(tmp_path), session=dict(SESSION, DRIVE_MODE='speed_rate'))
    rover.params.update({'rover_speed_rate_mode/max_yaw_rate': 1.5, 'rover_speed_rate_mode/cmd_vel_timeout': 2.0,
                         # RoverManual's values, were they there, do not count in this mode.
                         'rover_manual_mode/bidirectional_esc': True,
                         'rover_manual_mode/reversible_esc.speed_deadband': 0.2})
    r = runner.run()
    assert r['verdict'] == 'PASS', r['reason']
    assert r['drive_mode'] == 'speed_rate'
    assert r['drive_mode_name'] == 'Rover Speed Rate'
    assert r['session']['DRIVE_MODE'] == 'speed_rate'
    sp = r['stack_parameters']
    assert sp['rover_speed_rate_mode'] == {'max_yaw_rate': 1.5, 'cmd_vel_timeout': 2.0}
    assert 'rover_manual_mode' not in sp
    assert r['drive_watch']['min_cmd_mps'] == 0.1    # no dead band in PX4's speed loop
    assert '(drive mode Rover Speed Rate, speed_rate)' in lines[0]
    table = report.table(r)
    assert 'drive mode: Rover Speed Rate (speed_rate)' in table
    assert 'Rover Speed Rate max_yaw_rate 1.5' in table
    assert 'RoverManual' not in table


def test_a_session_without_a_mode_ran_rover_manual(tmp_path):
    runner, sim, rover, world, lines = make_runner(scenario(tmp_path), sim=FakeSim())
    rover.params.update({'rover_manual_mode/max_speed': 2.31, 'rover_manual_mode/bidirectional_esc': True,
                         'rover_manual_mode/reversible_esc.speed_deadband': 0.05})
    r = runner.run()
    assert r['drive_mode'] == 'manual' and r['drive_mode_name'] == 'RoverManual'
    assert 'rover_speed_rate_mode' not in r['stack_parameters']
    assert r['stack_parameters']['rover_manual_mode']['max_speed'] == 2.31
    assert 'drive mode: RoverManual (manual)' in report.table(r)


def test_stack_text_per_mode():
    params = {'rover_manual_mode/max_speed': 2.31, 'rover_speed_rate_mode/max_yaw_rate': 1.5}
    assert report.stack_text(params).endswith('| RoverManual max_speed 2.31')     # as before
    assert report.stack_text(params, 'manual').endswith('| RoverManual max_speed 2.31')
    assert report.stack_text(params, 'speed_rate').endswith('| Rover Speed Rate max_yaw_rate 1.5')
    assert report.stack_text(params, 'other').endswith('| drive mode other')
    # An old result (no drive_mode) is shown as the RoverManual run it was.
    old = {'stack_parameters': {'rover_manual_mode': {'max_speed': 2.31}}}
    assert 'RoverManual max_speed 2.31' in report.table(old)


def test_a_not_run_result_names_the_mode(tmp_path):
    env = tmp_path / 'session.env'
    env.write_text('DRIVE_MODE=speed_rate\nSESSION_NAME=sim_session_72\nLAUNCH_PID=\n')
    out = tmp_path / 'result'
    code = cli.main([os.path.join(SCENARIO_DIR, 'drive_and_stop.yaml'), '--result-dir', str(out),
                     '--session-env', str(env)])
    assert code == 3
    r = json.load(open(out / 'result.json'))
    assert r['verdict'] == 'NOT RUN' and 'names no LAUNCH_PID' in r['reason']
    assert r['drive_mode'] == 'speed_rate' and r['drive_mode_name'] == 'Rover Speed Rate'
