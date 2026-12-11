"""The collision monitor's steering adapter in nav2_bringup.launch.py (monitor_speed_only).

No ROS graph: launch_setup is called on a launch context (helpers of test_speed_params_launch.py)
and the command chain is followed through the nodes it returns, by their parameters and
remappings. With the adapter (default) the chain from cmd_vel_smoothed to cmd_vel runs through
the adapter, the monitor and the adapter again; with monitor_speed_only:=false it is the old
chain, in both the composed and the non-composed variant.
"""

import importlib.util
import os

import pytest
import yaml
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.dirname(HERE)


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


helpers = _load('speed_params_helpers', os.path.join(HERE, 'test_speed_params_launch.py'))
launch_module = helpers.launch_module
FOLLOW_LANE_FILE = os.path.join(PKG_DIR, 'config', 'nav2_params_follow_lane.yaml')

ADAPTER = 'monitor_steering_adapter'
VARIANTS = [
    {'reversible_drive': 'true', 'use_composition': 'False'},
    {'reversible_drive': 'true', 'use_composition': 'True'},
    {'reversible_drive': 'false', 'use_composition': 'False'},
    {'reversible_drive': 'true', 'route_graph': '/nonexistent/route_graph.geojson'},
]
IDS = ['separate', 'composed', 'forward_only', 'lanes']


def _remap(remappings, topic):
    for src, dst in remappings:
        if src == topic:
            return dst
    return topic


def _text(context, value):
    return value if isinstance(value, str) else perform_substitutions(context, list(value))


def _remappings(context, entity):
    raw = entity._Node__remappings if isinstance(entity, Node) else entity.remappings
    return [(_text(context, src), _text(context, dst)) for src, dst in (raw or [])]


def command_edges(arguments):
    """[(node, topic in, topic out)] of the velocity command chain after the controller."""
    context = helpers._context(arguments)
    params = helpers.nodes(arguments)
    edges = []
    for entity in helpers._walk(context, launch_module.launch_setup(context)):
        if not isinstance(entity, (Node, helpers.ComposableNode)):
            continue
        name = helpers._node_name(context, entity)
        if name not in ('velocity_smoother', 'collision_monitor', ADAPTER):
            continue
        remap = _remappings(context, entity)
        p = params[name][1]
        if name == 'velocity_smoother':   # Nav2: subscribes cmd_vel, publishes cmd_vel_smoothed
            edges.append((name, _remap(remap, 'cmd_vel'), _remap(remap, 'cmd_vel_smoothed')))
        elif name == 'collision_monitor':
            edges.append((name, _remap(remap, p['cmd_vel_in_topic']),
                          _remap(remap, p['cmd_vel_out_topic'])))
        else:
            edges.append((name, _remap(remap, p['command_in_topic']),
                          _remap(remap, p['monitor_in_topic'])))
            edges.append((name, _remap(remap, p['monitor_out_topic']),
                          _remap(remap, p['command_out_topic'])))
    return edges


def chain(edges, start='cmd_vel_nav'):
    """Follow the chain from start; every topic must have exactly one reader among the nodes."""
    path = [start]
    topic = start
    while True:
        readers = [e for e in edges if e[1] == topic]
        if not readers:
            return path
        assert len(readers) == 1, (topic, readers)
        topic = readers[0][2]
        assert topic not in path, ('loop', path, topic)
        path += [readers[0][0], topic]


def test_on_by_default():
    # auto: the adapter runs with the default drive mode (manual, RoverManual), as before.
    arg = next(a for a in launch_module.ARGUMENTS if a.name == 'monitor_speed_only')
    assert perform_substitutions(helpers._context({}), arg.default_value) == 'auto'
    assert launch_module.resolve_monitor_speed_only('auto', 'manual') is True
    assert ADAPTER in helpers.nodes({'reversible_drive': 'true'})


@pytest.mark.parametrize('arguments', VARIANTS, ids=IDS)
def test_adapter_closes_the_chain(arguments):
    edges = command_edges(arguments)
    assert chain(edges) == [
        'cmd_vel_nav', 'velocity_smoother', 'cmd_vel_smoothed',
        ADAPTER, 'cmd_vel_monitor_in', 'collision_monitor', 'cmd_vel_monitor_out',
        ADAPTER, 'cmd_vel']
    # cmd_vel has one writer among these nodes: the adapter.
    assert [e[0] for e in edges if e[2] == 'cmd_vel'] == [ADAPTER]


@pytest.mark.parametrize('arguments', VARIANTS, ids=IDS)
def test_switched_off_is_the_old_chain(arguments):
    off = dict(arguments, monitor_speed_only='false')
    assert ADAPTER not in helpers.nodes(off)
    assert chain(command_edges(off)) == [
        'cmd_vel_nav', 'velocity_smoother', 'cmd_vel_smoothed', 'collision_monitor', 'cmd_vel']
    # The monitor gets exactly the parameters it had before the adapter existed.
    with_adapter = helpers.nodes(arguments)['collision_monitor']
    without = helpers.nodes(off)['collision_monitor']
    assert without[0] == with_adapter[0] - 1
    changed = {k for k in with_adapter[1] if with_adapter[1][k] != without[1].get(k)}
    assert changed == {'cmd_vel_in_topic', 'cmd_vel_out_topic'}


@pytest.mark.parametrize('arguments', VARIANTS, ids=IDS)
def test_adapter_has_follow_lanes_geometry(arguments):
    with open(FOLLOW_LANE_FILE) as f:
        follow_lane = yaml.safe_load(f)['controller_server']['ros__parameters']['FollowLane']
    adapter = helpers.nodes(arguments)[ADAPTER][1]
    assert adapter['wheel_base_m'] == follow_lane['wheel_base_m'] == 0.174
    assert adapter['steering_per_command'] == follow_lane['steering_per_angular_command'] == 0.36
    assert adapter['mirror_when_reversing'] == (arguments['reversible_drive'] == 'true')
    # From nav2_params.yaml: RoverManual's full lock and the steering timeout.
    assert adapter['max_steering_command'] == 1.0
    assert adapter['steering_timeout_s'] == 0.5


def test_speed_profile_geometry_wins(tmp_path):
    profile = tmp_path / 'speed.yaml'
    profile.write_text(yaml.safe_dump({'controller_server': {'ros__parameters': {
        'FollowLane': {'steering_per_angular_command': 0.4}}}}))
    adapter = helpers.nodes({'reversible_drive': 'true', 'speed_params': str(profile)})[ADAPTER][1]
    assert adapter['steering_per_command'] == 0.4
    assert adapter['wheel_base_m'] == 0.174
    # The simulator's profile does not change the geometry.
    sim = helpers.nodes({'reversible_drive': 'true', 'speed_params': helpers.SIM_SPEED_FILE})
    assert sim[ADAPTER][1]['steering_per_command'] == 0.36


def test_custom_monitor_topics_are_followed(tmp_path):
    # A parameter file with other monitor topics: the adapter takes them over.
    with open(os.path.join(PKG_DIR, 'config', 'nav2_params.yaml')) as f:
        data = yaml.safe_load(f)
    data['collision_monitor']['ros__parameters']['cmd_vel_in_topic'] = 'cmd_in_x'
    data['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] = 'cmd_out_x'
    path = tmp_path / 'params.yaml'
    path.write_text(yaml.safe_dump(data))
    adapter_params, monitor_topics = launch_module.monitor_steering_params(
        str(path), FOLLOW_LANE_FILE, '', True)
    assert adapter_params['command_in_topic'] == 'cmd_in_x'
    assert adapter_params['command_out_topic'] == 'cmd_out_x'
    assert monitor_topics == {'cmd_vel_in_topic': 'cmd_vel_monitor_in',
                              'cmd_vel_out_topic': 'cmd_vel_monitor_out'}
