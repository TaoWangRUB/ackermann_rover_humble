"""The ego view's command parameters (rover_monitor.yaml ego.cmd_*) against the drive and FollowLane.

ego_probe sends the yaw rate the drive makes of /cmd_vel's steering command
(ego_command.hpp). Its numbers are written in rover_monitor.yaml; this test fails
when they differ from where the drive and the lane controller get theirs:

- wheel angle per unit: FollowLane steering_per_angular_command in every parameter file of
  ackermann_nav2_bringup that sets it (nav2_params_follow_lane.yaml, speed profiles);
- full lock: RoverManual's max_steering_rate (px4_bringup: a config file that sets it, else the
  node's default) and the collision monitor adapter's max_steering_command (nav2_params.yaml);
- wheelbase: FollowLane wheel_base_m and the URDF's wheel_base;
- mirror while reversing: monitor.launch.py's reversible_drive default against what the rover
  units, the simulator session and robot_bringup give px4_bringup.

No ROS graph: the files are read from this source tree. Skipped when the package is checked out
without its siblings.
"""

import importlib.util
import os
import re

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
SRC = os.path.dirname(PKG)
REPO = os.path.dirname(SRC)

NAV2_CONFIG = os.path.join(SRC, 'ackermann_nav2_bringup', 'config')
PX4_BRINGUP = os.path.join(SRC, 'px4_bringup')
URDF = os.path.join(SRC, 'description_robot', 'models', 'ackermann_rover', 'ackermann_rover.urdf')
UNITS = os.path.join(REPO, 'scripts', 'systemd', 'units')
SIM_SESSION = os.path.join(REPO, 'scripts', 'start_sim_session.sh')
JETSON_SESSION = os.path.join(REPO, 'scripts', 'start_jetson_session.sh')
ROBOT_BRINGUP = os.path.join(SRC, 'robot_bringup', 'launch', 'robot_bringup.launch.py')

pytestmark = pytest.mark.skipif(
    not all(os.path.isdir(p) for p in (NAV2_CONFIG, PX4_BRINGUP)),
    reason='ackermann_nav2_bringup / px4_bringup not beside rover_monitor')


def _yaml(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


def _text(path):
    with open(path) as f:
        return f.read()


def _find(data, key):
    """Every value of `key` anywhere in a parsed YAML tree."""
    found = []
    if isinstance(data, dict):
        for k, v in data.items():
            if k == key:
                found.append(v)
            found += _find(v, key)
    elif isinstance(data, list):
        for v in data:
            found += _find(v, key)
    return found


def _ego():
    params = _yaml(os.path.join(PKG, 'config', 'rover_monitor.yaml'))['/**']['ros__parameters']
    return params['ego']


def _launch_module():
    spec = importlib.util.spec_from_file_location(
        'monitor_launch', os.path.join(PKG, 'launch', 'monitor.launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _follow_lanes():
    """{file name: FollowLane parameters} of every ackermann_nav2_bringup file that has some."""
    out = {}
    for name in sorted(os.listdir(NAV2_CONFIG)):
        if not name.endswith('.yaml'):
            continue
        for block in _find(_yaml(os.path.join(NAV2_CONFIG, name)), 'FollowLane'):
            if isinstance(block, dict):
                out[name] = block
    return out


def test_the_conversion_is_on():
    ego = _ego()
    assert ego['cmd_angular_is_steering'] is True
    # FollowLane, the lane controller, sends steering commands.
    lanes = _follow_lanes()
    assert lanes['nav2_params_follow_lane.yaml']['angular_output'] == 'steering'


def test_steering_per_command_is_follow_lanes():
    ego = _ego()
    lanes = _follow_lanes()
    assert 'nav2_params_follow_lane.yaml' in lanes
    setting = {name: block['steering_per_angular_command']
               for name, block in lanes.items() if 'steering_per_angular_command' in block}
    assert setting, lanes
    for name, value in setting.items():
        assert float(value) == ego['cmd_steering_per_command'], name


def test_wheelbase_is_follow_lanes_and_the_urdfs():
    ego = _ego()
    for name, block in _follow_lanes().items():
        if 'wheel_base_m' in block:
            assert float(block['wheel_base_m']) == ego['cmd_wheel_base_m'], name
    match = re.search(r'<xacro:property\s+name="wheel_base"\s+value="([0-9.]+)"', _text(URDF))
    assert match, URDF
    assert float(match.group(1)) == ego['cmd_wheel_base_m']


def _rover_manual_max_steering_rate():
    """RoverManual's max_steering_rate: from a px4_bringup config file, else the default."""
    values = []
    config = os.path.join(PX4_BRINGUP, 'config')
    for name in sorted(os.listdir(config)):
        if name.endswith('.yaml'):
            for node in _find(_yaml(os.path.join(config, name)), 'rover_manual_mode'):
                params = (node or {}).get('ros__parameters') or {}
                if 'max_steering_rate' in params:
                    values.append(float(params['max_steering_rate']))
    header = _text(os.path.join(PX4_BRINGUP, 'include', 'px4_bringup', 'rover_manual_mode.hpp'))
    default = re.search(r'declare_parameter\(\s*"max_steering_rate"\s*,\s*([0-9.]+)\s*\)', header)
    assert default, 'no max_steering_rate default in rover_manual_mode.hpp'
    return values or [float(default.group(1))]


def test_full_lock_is_the_drives():
    ego = _ego()
    for value in _rover_manual_max_steering_rate():
        assert value == ego['cmd_max_steering_command']
    adapter = _find(_yaml(os.path.join(NAV2_CONFIG, 'nav2_params.yaml')),
                    'monitor_steering_adapter')
    assert adapter
    assert adapter[0]['ros__parameters']['max_steering_command'] == \
        ego['cmd_max_steering_command']


def _unit_default(unit, variable):
    match = re.search(r'^Environment=.*\b' + variable + r'=(\S+)',
                      _text(os.path.join(UNITS, unit)), re.M)
    assert match, (unit, variable)
    return match.group(1)


def test_launch_sets_the_mirror_from_reversible_drive():
    module = _launch_module()
    assert module.ego_command_overrides('true') == {'ego.cmd_mirror_when_reversing': True}
    assert module.ego_command_overrides('False') == {'ego.cmd_mirror_when_reversing': False}
    with pytest.raises(RuntimeError):
        module.ego_command_overrides('yes')
    # The file's value is the default's.
    assert _ego()['cmd_mirror_when_reversing'] == (module.REVERSIBLE_DRIVE_DEFAULT == 'true')


def test_mirror_default_is_every_deployments_drive():
    default = _launch_module().REVERSIBLE_DRIVE_DEFAULT
    # Rover units: px4_bringup and the monitor get the same variable, with the same default.
    assert _unit_default('rover-px4-bringup.service.in', 'ROVER_REVERSIBLE_DRIVE') == default
    assert _unit_default('rover-monitor.service.in', 'ROVER_REVERSIBLE_DRIVE') == default
    monitor_unit = _text(os.path.join(UNITS, 'rover-monitor.service.in'))
    assert 'reversible_drive:=${ROVER_REVERSIBLE_DRIVE}' in monitor_unit
    # Simulator session: px4_bringup's reversible_drive; the monitor gets the same or the default.
    sim = _text(SIM_SESSION)
    px4 = re.findall(r'^PX4B_CMD\+?=.*reversible_drive:=(\w+)', sim, re.M)
    assert px4 == [default]
    monitor = re.findall(r'^MON_CMD\+?=.*reversible_drive:=(\w+)', sim, re.M)
    assert monitor in ([], [default])
    # Jetson tmux session: always the reversible drive, the monitor without the argument.
    assert re.search(r'^REVERSIBLE_DRIVE=true$', _text(JETSON_SESSION), re.M)
    assert default == 'true'
    # robot_bringup hands its reversible_drive to the monitor it includes.
    bringup = _text(ROBOT_BRINGUP)
    include = bringup[bringup.index('rover_monitor_launch = IncludeLaunchDescription'):]
    include = include[:include.index('ld = LaunchDescription')]
    assert "'reversible_drive': reversible_drive" in include


@pytest.mark.parametrize('reversible', ['true', 'false'])
def test_launch_hands_the_mirror_to_ego_probe(reversible):
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    from launch_ros.descriptions import ComposableNode

    module = _launch_module()
    context = LaunchContext()
    arguments = {
        'use_sim_time': 'false', 'enable_telemetry': 'true', 'publisher_config_file': '',
        'broker_host': '', 'depth_camera': 'd435i', 'tracking_camera': 't265',
        'tracking_expect_stream': 'false', 'use_gazebo': 'false', 'bench_mode': 'false',
        'reversible_drive': reversible, 'drive_mode': 'manual',
    }
    for name, value in arguments.items():
        context.launch_configurations[name] = value
    container = module._build_container(context)[-1]
    nodes = container._ComposableNodeContainer__composable_node_descriptions
    probe = [n for n in nodes if isinstance(n, ComposableNode)
             and n.node_name and ''.join(getattr(s, 'text', '') for s in n.node_name) == 'ego_probe']
    assert len(probe) == 1
    # The launch normalises parameter dicts: keys are substitution tuples.
    given = {}
    for entry in probe[0].parameters:
        if isinstance(entry, dict):
            for key, value in entry.items():
                given[perform_substitutions(context, list(key))] = value
    assert given['ego.cmd_mirror_when_reversing'] is (reversible == 'true')


# -- the drive mode (drive_mode: manual = RoverManual, speed_rate = PX4 Rover Speed Rate) ------

def _mode_name_of(main_cpp):
    match = re.search(r'kModeName\[\]\s*=\s*"([^"]+)"', _text(os.path.join(PX4_BRINGUP, 'src', main_cpp)))
    assert match, main_cpp
    return match.group(1)


def test_drive_modes_are_px4_bringups():
    module = _launch_module()
    # The names the mode nodes register with PX4 and report on /px4_modes/drive_mode_status.
    assert module.DRIVE_MODES['manual']['name'] == _mode_name_of('rover_manual_main.cpp')
    assert module.DRIVE_MODES['speed_rate']['name'] == _mode_name_of('rover_speed_rate_main.cpp')
    assert module.drive_mode_overrides('manual') == (
        {'readiness.drive_mode_name': 'RoverManual'}, {'ego.cmd_angular_is_steering': True})
    assert module.drive_mode_overrides(' Speed_Rate ') == (
        {'readiness.drive_mode_name': 'Rover Speed Rate'}, {'ego.cmd_angular_is_steering': False})
    with pytest.raises(RuntimeError):
        module.drive_mode_overrides('speed_steering')


def test_the_files_values_are_the_default_modes():
    # rover_monitor.yaml holds the rover's mode (manual); the launch default is the same.
    module = _launch_module()
    assert module.DRIVE_MODE_DEFAULT == 'manual'
    params = _yaml(os.path.join(PKG, 'config', 'rover_monitor.yaml'))['/**']['ros__parameters']
    readiness, ego = module.drive_mode_overrides(module.DRIVE_MODE_DEFAULT)
    assert params['readiness']['drive_mode_name'] == readiness['readiness.drive_mode_name']
    assert _ego()['cmd_angular_is_steering'] is ego['ego.cmd_angular_is_steering']


def test_sim_session_gives_the_monitor_px4_bringups_mode():
    # The simulator session starts the monitor and px4_bringup with the same drive mode variable.
    sim = _text(SIM_SESSION)
    assert re.findall(r'^PX4B_CMD\+?=.*mode_type:=\$\{DRIVE_MODE\}', sim, re.M)
    assert re.findall(r'^MON_CMD\+?=.*drive_mode:=\$\{DRIVE_MODE\}', sim, re.M)


@pytest.mark.parametrize('mode', ['manual', 'speed_rate'])
def test_launch_hands_the_mode_to_the_verdict_and_ego_probe(mode):
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    from launch_ros.descriptions import ComposableNode

    module = _launch_module()
    context = LaunchContext()
    arguments = {
        'use_sim_time': 'false', 'enable_telemetry': 'true', 'publisher_config_file': '',
        'broker_host': '', 'depth_camera': 'd435i', 'tracking_camera': 't265',
        'tracking_expect_stream': 'false', 'use_gazebo': 'false', 'bench_mode': 'false',
        'reversible_drive': 'true', 'drive_mode': mode,
    }
    for name, value in arguments.items():
        context.launch_configurations[name] = value
    container = module._build_container(context)[-1]
    nodes = container._ComposableNodeContainer__composable_node_descriptions

    def given(node_name):
        found = [n for n in nodes if isinstance(n, ComposableNode) and n.node_name and
                 ''.join(getattr(s, 'text', '') for s in n.node_name) == node_name]
        assert len(found) == 1, node_name
        out = {}
        for entry in found[0].parameters:
            if isinstance(entry, dict):
                for key, value in entry.items():
                    out[perform_substitutions(context, list(key))] = value
        return out

    # A string value comes back as substitutions of its YAML text, a bool as it is.
    value = given('monitor_aggregator')['readiness.drive_mode_name']
    if not isinstance(value, str):
        value = perform_substitutions(context, list(value))
    assert yaml.safe_load(value) == module.DRIVE_MODES[mode]['name']
    ego = given('ego_probe')
    assert ego['ego.cmd_angular_is_steering'] is (mode == 'manual')
    assert ego['ego.cmd_mirror_when_reversing'] is True
