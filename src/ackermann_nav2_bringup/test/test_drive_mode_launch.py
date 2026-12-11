"""The drive mode argument of nav2_bringup.launch.py (drive_mode: manual or speed_rate).

No ROS graph: launch_setup is called on a launch context (helpers of test_speed_params_launch.py
and test_monitor_steering_launch.py) and the nodes it returns are read back. drive_mode manual,
the default, is what the rover has always had: FollowLane sends RoverManual's steering commands
and the collision monitor runs behind the steering adapter. drive_mode speed_rate (PX4's Rover
Speed Rate, the simulator session) makes FollowLane send a yaw rate and runs the monitor without
the adapter, which would read that yaw rate as a steering command; nothing else changes.
"""

import importlib.util
import os

import pytest
from launch.utilities import perform_substitutions

HERE = os.path.dirname(os.path.abspath(__file__))


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


helpers = _load('speed_params_helpers_drive', os.path.join(HERE, 'test_speed_params_launch.py'))
chains = _load('monitor_chain_helpers_drive', os.path.join(HERE, 'test_monitor_steering_launch.py'))
launch_module = helpers.launch_module

ADAPTER = 'monitor_steering_adapter'
ON_LANES = {'reversible_drive': 'true', 'route_graph': '/nonexistent/route_graph.geojson'}
FREE = {'reversible_drive': 'true'}
SIM = dict(ON_LANES, speed_params=helpers.SIM_SPEED_FILE)


def _same(value):
    # The lane trees are copied to a new temporary directory for every launch.
    return '<tree copy>' if 'ackermann_nav2_bringup-follow_lane-' in str(value) else value


def _normalised(found):
    return {name: (count, {k: _same(v) for k, v in merged.items()})
            for name, (count, merged) in found.items()}


def test_drive_mode_defaults_to_manual():
    arg = next(a for a in launch_module.ARGUMENTS if a.name == 'drive_mode')
    assert perform_substitutions(helpers._context({}), arg.default_value) == 'manual'
    assert list(arg.choices) == ['manual', 'speed_rate']
    assert launch_module.DRIVE_MODES == ('manual', 'speed_rate')


@pytest.mark.parametrize('arguments', [FREE, ON_LANES, SIM], ids=['free', 'lanes', 'sim_speed'])
def test_manual_is_what_the_rover_had(arguments):
    # Giving drive_mode:=manual changes nothing against not giving it.
    assert _normalised(helpers.nodes(dict(arguments, drive_mode='manual'))) == \
        _normalised(helpers.nodes(arguments))
    found = helpers.nodes(arguments)
    assert ADAPTER in found
    if 'route_graph' in arguments:
        assert found['controller_server'][1]['FollowLane.angular_output'] == 'steering'


@pytest.mark.parametrize('arguments', [ON_LANES, SIM], ids=['lanes', 'sim_speed'])
def test_speed_rate_follow_lane_sends_a_yaw_rate(arguments):
    controller = helpers.nodes(dict(arguments, drive_mode='speed_rate'))['controller_server'][1]
    assert controller['FollowLane.angular_output'] == 'yaw_rate'
    # The overlay's other values stay (wheel base, steering scale: unused with a yaw rate).
    assert controller['FollowLane.wheel_base_m'] == 0.174
    assert controller['FollowLane.lane_borrow'] is False


def test_speed_rate_with_lane_borrow_keeps_both():
    controller = helpers.nodes(dict(ON_LANES, drive_mode='speed_rate', lane_borrow='true'))
    params = controller['controller_server'][1]
    assert params['FollowLane.angular_output'] == 'yaw_rate'
    assert params['FollowLane.lane_borrow'] is True


@pytest.mark.parametrize('arguments', [FREE, ON_LANES, SIM, dict(FREE, use_composition='True')],
                         ids=['free', 'lanes', 'sim_speed', 'composed'])
def test_speed_rate_runs_the_monitor_without_the_adapter(arguments):
    found = helpers.nodes(dict(arguments, drive_mode='speed_rate'))
    assert ADAPTER not in found
    assert chains.chain(chains.command_edges(dict(arguments, drive_mode='speed_rate'))) == [
        'cmd_vel_nav', 'velocity_smoother', 'cmd_vel_smoothed', 'collision_monitor', 'cmd_vel']
    # The monitor gets the parameters it has with monitor_speed_only:=false (its own topics).
    off = helpers.nodes(dict(arguments, monitor_speed_only='false'))
    assert found['collision_monitor'] == off['collision_monitor']
    assert found['collision_monitor'][1]['cmd_vel_in_topic'] == 'cmd_vel_smoothed'
    assert found['collision_monitor'][1]['cmd_vel_out_topic'] == 'cmd_vel'


@pytest.mark.parametrize('arguments', [FREE, ON_LANES, SIM], ids=['free', 'lanes', 'sim_speed'])
def test_speed_rate_changes_nothing_else(arguments):
    manual = _normalised(helpers.nodes(dict(arguments, monitor_speed_only='false')))
    rate = _normalised(helpers.nodes(dict(arguments, drive_mode='speed_rate')))
    assert set(rate) == set(manual)
    for name in rate:
        if name == 'controller_server' and 'route_graph' in arguments:
            changed = {k for k in rate[name][1] if rate[name][1][k] != manual[name][1].get(k)}
            assert changed == {'FollowLane.angular_output'}
            continue
        assert rate[name] == manual[name], name


def test_speed_rate_refuses_the_adapter():
    with pytest.raises(RuntimeError, match='monitor_speed_only:=true needs drive_mode:=manual'):
        helpers.nodes(dict(FREE, drive_mode='speed_rate', monitor_speed_only='true'))


@pytest.mark.parametrize('value, mode, expected', [
    ('auto', 'manual', True), ('auto', 'speed_rate', False),
    ('true', 'manual', True), ('false', 'manual', False),
    ('false', 'speed_rate', False), (' TRUE ', 'manual', True),
])
def test_resolve_monitor_speed_only(value, mode, expected):
    assert launch_module.resolve_monitor_speed_only(value, mode) is expected


@pytest.mark.parametrize('value, mode', [('true', 'speed_rate'), ('yes', 'manual'), ('auto', 'rate')])
def test_resolve_monitor_speed_only_refuses(value, mode):
    with pytest.raises(RuntimeError):
        launch_module.resolve_monitor_speed_only(value, mode)
