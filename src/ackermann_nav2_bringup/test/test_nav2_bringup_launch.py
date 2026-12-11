"""Lane-goal settings of nav2_bringup.launch.py and the lane trees they run.

No ROS graph: the launch file is imported as a module, its helpers are called on the
package's own files and on small parameter files written here.
"""

import glob
import importlib.util
import json
import os
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COURSE_MAP_DIR = os.path.join(os.path.dirname(PKG_DIR), 'course_map')
TREE_DIR = os.path.join(PKG_DIR, 'behavior_trees')
LANE_TREES = [os.path.join(TREE_DIR, f'navigate_to_pose_on_lanes_{d}.xml')
              for d in ('forward_only', 'reversible')]


def _load_launch_module():
    path = os.path.join(PKG_DIR, 'launch', 'nav2_bringup.launch.py')
    spec = importlib.util.spec_from_file_location('nav2_bringup_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


launch_module = _load_launch_module()


def _write_yaml(tmp_path, data):
    path = tmp_path / 'params.yaml'
    path.write_text(yaml.safe_dump(data))
    return str(path)


def test_lane_controller_defaults_to_frenet():
    arg = next(a for a in launch_module.ARGUMENTS if a.name == 'lane_controller')
    assert arg.default_value[0].text == 'frenet'
    assert sorted(arg.choices) == ['frenet', 'mppi']


def test_lane_params_extend_the_package_parameter_file():
    params = launch_module.lane_bt_navigator_params(
        os.path.join(PKG_DIR, 'config', 'nav2_params.yaml'))
    assert params == {
        'plugin_lib_names': ['ackermann_lane_goal_bt_nodes'],
        'error_code_names': ['compute_path_error_code', 'follow_path_error_code',
                             'course_position_error_code'],
        'navigate_to_pose.plugin': 'ackermann_nav2_bringup::NavigateToPoseWithErrorMsg',
        'route_frame': 'course',
    }


@pytest.mark.parametrize('name', ['nav2_params.yaml', 'nav2_params_rpp.yaml'])
def test_lane_trees_get_the_route_servers_frame(name):
    path = os.path.join(PKG_DIR, 'config', name)
    with open(path) as f:
        route_server = yaml.safe_load(f)['route_server']['ros__parameters']
    params = launch_module.lane_bt_navigator_params(path)
    assert params['route_frame'] == route_server['route_frame'] == 'course'


@pytest.mark.parametrize('name', ['nav2_params.yaml', 'nav2_params_rpp.yaml'])
def test_local_costmap_takes_the_scan_with_a_flat_layer(name):
    """/scan is one plane. A VoxelLayer keeps a mark made at another height level for ever (the
    level scan plane never crosses it), so an obstacle that has gone keeps blocking the lane
    (openspec change fix-local-costmap-stale-obstacles); the flat ObstacleLayer clears every cell
    a ray crosses."""
    with open(os.path.join(PKG_DIR, 'config', name)) as f:
        costmap = yaml.safe_load(f)['local_costmap']['local_costmap']['ros__parameters']
    layers = {p: costmap[p] for p in costmap['plugins']}
    assert 'nav2_costmap_2d::VoxelLayer' not in [layer['plugin'] for layer in layers.values()]
    with_scan = {p: layer for p, layer in layers.items() if layer.get('observation_sources')}
    assert [layer['plugin'] for layer in with_scan.values()] == ['nav2_costmap_2d::ObstacleLayer']
    for layer in with_scan.values():
        # /scan's source; the layer also takes the blind-zone hold's marking-only scan
        # (test_blind_zone_hold_launch.py).
        source = layer['scan']
        assert 'scan' in layer['observation_sources'].split()
        assert source['topic'] == '/scan' and source['data_type'] == 'LaserScan'
        assert source['marking'] is True and source['clearing'] is True
        # A ray clears at least as far as it marks.
        assert source['raytrace_max_range'] >= source['obstacle_max_range']


def test_no_route_frame_without_one_in_the_file(tmp_path):
    path = _write_yaml(tmp_path, {'bt_navigator': {'ros__parameters': {'global_frame': 'map'}},
                                  'route_server': {'ros__parameters': {'base_frame': 'b'}}})
    assert 'route_frame' not in launch_module.lane_bt_navigator_params(path)
    path = _write_yaml(tmp_path, {'rover': {'route_server': {'ros__parameters': {
        'route_frame': 'lanes'}}}})
    assert launch_module.lane_bt_navigator_params(path)['route_frame'] == 'lanes'


def test_lane_params_keep_what_the_file_sets(tmp_path):
    path = _write_yaml(tmp_path, {'rover': {'bt_navigator': {'ros__parameters': {
        'plugin_lib_names': ['my_bt_nodes'],
        'error_code_names': ['follow_path_error_code', 'course_position_error_code'],
    }}}})
    params = launch_module.lane_bt_navigator_params(path)
    assert params['plugin_lib_names'] == ['my_bt_nodes', 'ackermann_lane_goal_bt_nodes']
    assert params['error_code_names'] == ['follow_path_error_code',
                                          'course_position_error_code']


def test_lane_params_without_error_code_names_use_nav2s_default(tmp_path):
    path = _write_yaml(tmp_path, {'bt_navigator': {'ros__parameters': {'global_frame': 'map'}}})
    params = launch_module.lane_bt_navigator_params(path)
    assert params['error_code_names'] == ['compute_path_error_code', 'follow_path_error_code',
                                          'course_position_error_code']


def _lane_tree_parts(path):
    root = ET.parse(path).getroot()
    tree = root.find('BehaviorTree')
    (top,) = list(tree)
    return root, top


@pytest.mark.parametrize('path', LANE_TREES, ids=os.path.basename)
def test_lane_tree_is_guarded_and_follows_the_path_ending_at_the_goal(path):
    root, top = _lane_tree_parts(path)
    # The guard is ticked first on every tick and halts the rest when it fails.
    assert top.tag == 'ReactiveSequence'
    guard, rest = list(top)
    assert guard.tag == 'CoursePositionConfirmed'
    assert guard.get('error_code_id') == '{course_position_error_code}'
    assert guard.get('error_msg') == '{course_position_error_msg}'
    assert guard.get('status_topic') == '/course_localizer/status'
    assert rest.tag == 'RecoveryNode'
    # Everything that drives or recovers sits below the guard.
    assert not [n for n in root.iter('CoursePositionConfirmed') if n is not guard]
    for tag in ('ComputeRoute', 'EndPathAtGoal', 'FollowPath', 'Wait'):
        assert list(rest.iter(tag)), tag
    # No lane recovery clears a costmap: an obstacle closer than the depth camera's minimum
    # range, or beside the rover, is in the local costmap from memory alone.
    for tag in ('ClearEntireCostmap', 'ClearCostmapExceptRegion', 'ClearCostmapAroundRobot',
                'ClearCostmapAroundPose'):
        assert not list(root.iter(tag)), tag
    # The route goes through EndPathAtGoal to FollowPath.
    (route,) = list(rest.iter('ComputeRoute'))
    (end,) = list(rest.iter('EndPathAtGoal'))
    (follow,) = list(rest.iter('FollowPath'))
    assert end.get('input_path') == route.get('path') == '{route_path}'
    assert end.get('output_path') == follow.get('path') == '{path}'
    assert end.get('topic_name') == 'lane_plan'
    # Both get the goal held in the route's frame (the navigator's route_frame), converted
    # before them in the same sequence.
    (hold,) = list(rest.iter('HoldGoalInFrame'))
    assert hold.get('input_goal') == '{goal}'
    assert hold.get('frame') == '{route_frame}'
    assert end.get('goal') == route.get('goal') == hold.get('output_goal') == '{route_goal}'
    (sequence,) = [s for s in rest.iter('Sequence') if route in list(s)]
    assert list(sequence)[:3] == [hold, route, end]
    # All three are refreshed only when the goal changes.
    (updated,) = list(rest.iter('GoalUpdatedController'))
    assert all(n in list(updated.iter()) for n in (hold, route, end))


def _shape(element):
    """Tag, attributes and children, without text and layout."""
    return (element.tag, dict(element.attrib), [_shape(c) for c in element])


def test_lane_trees_differ_only_by_backup():
    forward = ET.parse(LANE_TREES[0]).getroot().find('BehaviorTree')
    reversible = ET.parse(LANE_TREES[1]).getroot().find('BehaviorTree')
    backups = list(reversible.iter('BackUp'))
    assert len(backups) == 1
    for parent in reversible.iter():
        if backups[0] in list(parent):
            parent.remove(backups[0])
            break
    assert _shape(reversible) == _shape(forward)


@pytest.mark.parametrize('path', LANE_TREES, ids=os.path.basename)
def test_frenet_copies_keep_the_guard_and_the_path_end(path):
    through = os.path.join(TREE_DIR, 'navigate_through_poses_forward_only.xml')
    lane_copy, (through_copy,) = launch_module._trees_for_follow_lane(path, [through])
    try:
        _, top = _lane_tree_parts(lane_copy)
        assert top.tag == 'ReactiveSequence'
        assert list(top)[0].tag == 'CoursePositionConfirmed'
        (end,) = list(top.iter('EndPathAtGoal'))
        (follow,) = list(top.iter('FollowPath'))
        (selector,) = list(top.iter('ControllerSelector'))
        assert end.get('output_path') == follow.get('path') == '{path}'
        assert follow.get('goal_checker_id') == 'lane_goal_checker'
        assert follow.get('progress_checker_id') == 'lane_progress_checker'
        assert selector.get('default_controller') == 'FollowLane'
        assert follow.get('controller_id') == selector.get('selected_controller')
        through_follow = list(ET.parse(through_copy).getroot().iter('FollowPath'))
        assert through_follow
        assert all(n.get('goal_checker_id') == 'general_goal_checker' for n in through_follow)
        assert all(n.get('progress_checker_id') == 'progress_checker' for n in through_follow)
    finally:
        shutil.rmtree(os.path.dirname(lane_copy))


def _hall_route_graph(out_dir):
    """The hall course's lane map and route graph, generated by course_map from this tree."""
    sys.path.insert(0, COURSE_MAP_DIR)
    try:
        from course_map import generate
    finally:
        sys.path.remove(COURSE_MAP_DIR)
    out = generate.generate(os.path.join(COURSE_MAP_DIR, 'config', 'courses', 'hall.yaml'),
                            str(out_dir))
    return out['route_graph']


def _inside(polygon, x, y):
    inside = False
    n = len(polygon)
    for i in range(n):
        (x1, y1), (x2, y2) = polygon[i], polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def test_borrow_params_from_the_hall_lane_map(tmp_path):
    params, note = launch_module.follow_lane_borrow_params(_hall_route_graph(tmp_path))
    assert params['FollowLane.lane_width_m'] == 0.4
    assert params['FollowLane.line_width_m'] == 0.02
    assert params['FollowLane.oncoming_lane_side'] == 'left'
    assert params['FollowLane.no_borrow_zones_frame'] == 'course'
    zones = json.loads(params['FollowLane.no_borrow_zones'])
    # J1 and J2: the through road, the side road's mouth and four connectors each.
    assert len(zones) == 12
    assert '12 no-borrow zones (2 junctions)' in note

    def in_zone(x, y):
        return any(_inside(z, x, y) for z in zones)

    # Through road between the split stations (x 0.1 .. 1.9), both lanes, at J1 (y -2) and J2
    # (y 2); the side road from each junction to its mouth line (0.9 m), both lanes.
    for x in (0.15, 1.0, 1.85):
        for y in (-2.2, -1.8, 1.8, 2.2):
            assert in_zone(x, y), (x, y)
    for x in (0.8, 1.2):
        for y in (-1.3, 1.3):
            assert in_zone(x, y), (x, y)
    # Every connector's middle.
    lanes = json.loads((tmp_path / 'lane_map.json').read_text())
    for piece in lanes['pieces']:
        if piece['kind'] == 'connector':
            x, y = piece['centre'][len(piece['centre']) // 2]
            assert in_zone(x, y), piece['id']
    # Not on the straights west of the junctions, the half circles, the cross road's middle.
    for x, y in ((-1.0, -2.2), (-1.0, -1.8), (-1.0, 2.2), (4.7, 0.0), (4.3, 0.0), (-4.7, 0.0),
                 (1.2, 0.0), (0.8, 0.0)):
        assert not in_zone(x, y), (x, y)


def test_no_borrow_params_without_a_lane_map(tmp_path):
    params, note = launch_module.follow_lane_borrow_params(str(tmp_path / 'route_graph.geojson'))
    assert params == {}
    assert 'no lane map' in note


def test_overlay_keeps_lane_borrow_off():
    with open(os.path.join(PKG_DIR, 'config', 'nav2_params_follow_lane.yaml')) as f:
        data = yaml.safe_load(f)
    assert data['controller_server']['ros__parameters']['FollowLane']['lane_borrow'] is False


def test_lane_borrow_argument_is_off_by_default():
    arg = next(a for a in launch_module.ARGUMENTS if a.name == 'lane_borrow')
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    assert perform_substitutions(LaunchContext(), arg.default_value) == 'false'


def _controller_server(entities):
    from launch.actions import GroupAction
    for e in entities:
        if isinstance(e, GroupAction):
            found = _controller_server(e.get_sub_entities())
            if found is not None:
                return found
        elif getattr(e, 'node_executable', None) == 'controller_server':
            return e
    return None


def _overlay_lane_borrow(context, parameters):
    """FollowLane.lane_borrow in the overlay file the launch gives the controller (the second
    parameter source, as RewrittenYaml wrote it)."""
    from launch_ros.utilities import evaluate_parameters
    path = evaluate_parameters(context, parameters[1:2])[0]
    with open(str(path)) as f:
        data = yaml.safe_load(f)
    return data['controller_server']['ros__parameters']['FollowLane']['lane_borrow']


@pytest.mark.parametrize('with_course,lane_borrow', [(True, 'true'), (True, 'false'),
                                                     (False, 'true')],
                         ids=['course, borrow on', 'course, borrow off', 'no course'])
def test_launch_gives_follow_lane_the_course_only_with_lanes(tmp_path, monkeypatch, with_course,
                                                              lane_borrow):
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    from launch_ros.utilities import evaluate_parameters
    monkeypatch.setattr(launch_module, 'get_package_share_directory', lambda pkg: PKG_DIR)
    context = LaunchContext()
    for arg in launch_module.ARGUMENTS:
        context.launch_configurations[arg.name] = perform_substitutions(context, arg.default_value)
    route_graph = _hall_route_graph(tmp_path) if with_course else ''
    context.launch_configurations['route_graph'] = route_graph
    context.launch_configurations['lane_borrow'] = lane_borrow
    before = set(glob.glob(os.path.join(tempfile.gettempdir(),
                                        'ackermann_nav2_bringup-follow_lane-*')))
    try:
        actions = launch_module.launch_setup(context)
    finally:
        for d in set(glob.glob(os.path.join(tempfile.gettempdir(),
                                            'ackermann_nav2_bringup-follow_lane-*'))) - before:
            shutil.rmtree(d)
    node = _controller_server(actions)
    assert node is not None
    parameters = node._Node__parameters
    if with_course:
        notes = [perform_substitutions(context, a.msg) for a in actions
                 if type(a).__name__ == 'LogInfo']
        if lane_borrow == 'true':
            # nav2_params.yaml, the FollowLane overlay, lane_borrow with the lane map's geometry
            # and zones.
            assert len(parameters) == 3
            given = [p for p in evaluate_parameters(context, parameters[2:])
                     if isinstance(p, dict)]
            assert len(given) == 1
            assert given[0]['FollowLane.lane_borrow'] is True
            assert given[0]['FollowLane.no_borrow_zones_frame'] == 'course'
            assert any('12 no-borrow zones' in n for n in notes), notes
            # The overlay itself says true: the controller's own entry in a parameter file wins
            # over the dictionary (a '/**' file), so the dictionary alone left it false in the
            # simulator.
            assert _overlay_lane_borrow(context, parameters) is True
            # And the dictionary carries nothing else that a parameter file sets for FollowLane.
            for config in ('nav2_params.yaml', 'nav2_params_follow_lane.yaml',
                           'nav2_params_sim_speed.yaml'):
                with open(os.path.join(PKG_DIR, 'config', config)) as f:
                    in_file = (((yaml.safe_load(f) or {}).get('controller_server') or {})
                               .get('ros__parameters') or {}).get('FollowLane') or {}
                clash = {k for k in given[0] if k.split('.', 1)[1] in in_file} - \
                    {'FollowLane.lane_borrow'}
                assert not clash, (config, clash)
        else:
            # Only nav2_params.yaml and the overlay (lane_borrow false there), as before lane
            # borrowing existed.
            assert len(parameters) == 2
            assert any('lane_borrow:=false' in n for n in notes), notes
            assert _overlay_lane_borrow(context, parameters) is False
    else:
        assert len(parameters) == 1


def test_follow_lane_overlay_progress_checkers():
    """The FollowLane overlay adds the lane trees' progress checker (D19) beside Nav2's own,
    which keeps its plugin and its numbers (nav2_params.yaml); the lane one has the same numbers."""
    with open(os.path.join(PKG_DIR, 'config', 'nav2_params_follow_lane.yaml')) as f:
        overlay = yaml.safe_load(f)['controller_server']['ros__parameters']
    with open(os.path.join(PKG_DIR, 'config', 'nav2_params.yaml')) as f:
        base = yaml.safe_load(f)['controller_server']['ros__parameters']
    assert overlay['progress_checker_plugins'] == ['progress_checker', 'lane_progress_checker']
    assert 'progress_checker' not in overlay
    assert base['progress_checker']['plugin'] == 'nav2_controller::SimpleProgressChecker'
    lane = overlay['lane_progress_checker']
    assert lane['plugin'] == 'frenet_pursuit_controller::LaneWaitProgressChecker'
    for key in ('required_movement_radius', 'movement_time_allowance'):
        assert lane[key] == base['progress_checker'][key]
