"""The blind-zone hold in nav2_bringup.launch.py and the parameter files (fix-blind-zone-hold).

No ROS graph: launch_setup is called on a launch context (helpers of test_speed_params_launch.py).
The node runs in every variant; both costmaps take its output as a marking-only source beside
/scan, the collision monitor as a second scan source; /scan's own sources are unchanged.
"""

import importlib.util
import os

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.dirname(HERE)
PARAM_FILES = ['nav2_params.yaml', 'nav2_params_rpp.yaml']


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


helpers = _load('speed_params_helpers_hold', os.path.join(HERE, 'test_speed_params_launch.py'))

HOLD = 'blind_zone_hold'
VARIANTS = [
    {'reversible_drive': 'true', 'use_composition': 'False'},
    {'reversible_drive': 'true', 'use_composition': 'True'},
    {'reversible_drive': 'false', 'use_composition': 'False'},
    {'reversible_drive': 'true', 'route_graph': '/nonexistent/route_graph.geojson'},
    {'reversible_drive': 'true', 'controller': 'rpp'},
    {'reversible_drive': 'true', 'monitor_speed_only': 'false'},
    {'reversible_drive': 'true', 'speed_params': helpers.SIM_SPEED_FILE},
]
IDS = ['separate', 'composed', 'forward_only', 'lanes', 'rpp', 'monitor_scales', 'sim_speed']


def _file(name):
    with open(os.path.join(PKG_DIR, 'config', name)) as f:
        return yaml.safe_load(f)


def _sources(layer):
    return layer['observation_sources'].split()


@pytest.mark.parametrize('arguments', VARIANTS, ids=IDS)
def test_the_hold_runs_in_every_profile(arguments):
    nodes = helpers.nodes(arguments)
    assert HOLD in nodes
    params = nodes[HOLD][1]
    assert params['enabled'] is True
    assert params['input_topic'] == '/scan'
    assert params['output_topic'] == '/scan_blind_zone_hold'
    assert params['near_distance_m'] == 0.40
    assert params['start_window_s'] == 0.20
    assert params['join_gap_deg'] == 0.5
    assert params['hold_timeout_s'] == 30.0
    # The monitor gets the second source from the same file in every variant.
    monitor = nodes['collision_monitor'][1]
    assert monitor['observation_sources'] == ['scan', 'blind_zone_hold']
    assert monitor['blind_zone_hold.topic'] == 'scan_blind_zone_hold'


@pytest.mark.parametrize('name', PARAM_FILES)
def test_both_costmaps_take_the_held_scan_marking_only(name):
    data = _file(name)
    output = data[HOLD]['ros__parameters']['output_topic']
    for costmap in ('local_costmap', 'global_costmap'):
        layer = data[costmap][costmap]['ros__parameters']['obstacle_layer']
        assert _sources(layer) == ['scan', 'blind_zone_hold']
        held = layer['blind_zone_hold']
        assert held['topic'] == output
        assert held['data_type'] == 'LaserScan'
        assert held['marking'] is True and held['clearing'] is False
        # /scan's source is what it was: marks and clears.
        scan = layer['scan']
        assert scan['topic'] == '/scan' and scan['marking'] is True and scan['clearing'] is True
        # A held range (at most near_distance_m / cos 40 deg) is within the marking range.
        assert held['obstacle_max_range'] >= 0.6


@pytest.mark.parametrize('name', PARAM_FILES)
def test_the_monitor_takes_the_held_scan_and_stops_without_it(name):
    data = _file(name)
    monitor = data['collision_monitor']['ros__parameters']
    output = data[HOLD]['ros__parameters']['output_topic']
    assert monitor['observation_sources'] == ['scan', 'blind_zone_hold']
    held = monitor['blind_zone_hold']
    assert held['type'] == 'scan' and held['enabled'] is True
    assert held['topic'].lstrip('/') == output.lstrip('/')
    assert monitor['scan']['topic'] == 'scan'
    # A non-zero source_timeout: a source without fresh data makes the monitor stop the rover
    # (nav2_collision_monitor CollisionMonitor::process, "invalid source"), so a dead hold node
    # stops the rover after this time instead of silently dropping the held bearings.
    assert monitor['source_timeout'] == 5.0


@pytest.mark.parametrize('name', PARAM_FILES)
def test_the_hold_reads_the_scan_the_costmaps_read(name):
    data = _file(name)
    hold = data[HOLD]['ros__parameters']
    local = data['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']
    assert hold['input_topic'] == local['scan']['topic'] == '/scan'


def test_the_switch_comes_from_the_parameter_file(tmp_path):
    data = _file('nav2_params.yaml')
    data[HOLD]['ros__parameters']['enabled'] = False
    path = tmp_path / 'params.yaml'
    path.write_text(yaml.safe_dump(data))
    nodes = helpers.nodes({'reversible_drive': 'true', 'params_file': str(path)})
    assert nodes[HOLD][1]['enabled'] is False
    # Switched off, the node still runs (it publishes an empty hold for the monitor's source).
    assert nodes['collision_monitor'][1]['observation_sources'] == ['scan', 'blind_zone_hold']
