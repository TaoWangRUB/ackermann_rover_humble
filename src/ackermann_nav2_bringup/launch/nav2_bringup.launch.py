"""Ackermann-specific Nav2 bringup.

This launch file inlines the core functionality of Nav2's
`navigation_launch.py` while preserving the Clearpath ackermann-specific
namespacing and scan remappings.
"""

import os

# Copyright 2022 Clearpath Robotics, Inc.
# Copyright (c) 2018 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import (
    LoadComposableNodes,
    Node,
    PushRosNamespace,
    SetParameter,
    SetRemap,
)
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml


# The drive modes (px4_bringup mode_type) and what /cmd_vel's angular.z means to each:
# manual = RoverManual, a steering command (the rover boots it); speed_rate = PX4's Rover Speed
# Rate, a yaw rate PX4 closes (the simulator session's default since 2026-12-11).
DRIVE_MODES = ('manual', 'speed_rate')


def resolve_monitor_speed_only(value, drive_mode):
    """monitor_speed_only for a drive mode: auto = the adapter with manual only.

    The adapter reads angular.z as a steering command and puts it back unchanged after the
    monitor: with yaw-rate commands it would keep the yaw rate while the monitor lowers the speed,
    a tighter curve than commanded. The monitor itself scales speed and yaw rate by the same
    ratio (nav2_collision_monitor Velocity::operator*), which keeps the curvature of a yaw-rate
    command, and its approach projection reads angular.z as the yaw rate it is.
    """
    value = str(value).strip().lower()
    if drive_mode not in DRIVE_MODES:
        raise RuntimeError(f"drive_mode:='{drive_mode}' is not one of {', '.join(DRIVE_MODES)}")
    if value == 'auto':
        return drive_mode == 'manual'
    if value not in ('true', 'false'):
        raise RuntimeError(f"monitor_speed_only:='{value}' is not auto, true or false")
    if value == 'true' and drive_mode != 'manual':
        raise RuntimeError(
            f'monitor_speed_only:=true needs drive_mode:=manual: with drive_mode:={drive_mode} '
            "angular.z is a yaw rate, and the steering adapter would keep it while the monitor "
            'lowers the speed (a tighter curve than commanded)')
    return value == 'true'


ARGUMENTS = [
    DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        choices=['true', 'false'],
        description='Use sim time',
    ),
    DeclareLaunchArgument(
        'enable_stamped_cmd_vel',
        default_value='true',
        choices=['true', 'false'],
        description='Whether to use stamped cmd_vel messages',
    ),
    DeclareLaunchArgument(
        'controller',
        default_value='mppi',
        choices=['mppi', 'rpp'],
        description='Path controller: mppi (sampling-based) or rpp (Regulated Pure Pursuit, lightweight)',
    ),
    DeclareLaunchArgument(
        'params_file',
        default_value='',  # resolved from 'controller' arg if empty
        description='Full path to the ROS2 parameters file to use for all launched nodes',
    ),
    DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace',
    ),
    DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the nav2 stack',
    ),
    DeclareLaunchArgument(
        'use_composition',
        default_value='False',
        description='Use composed bringup if True',
    ),
    DeclareLaunchArgument(
        'container_name',
        default_value='nav2_container',
        description=(
            'The name of the container that nodes will load in if use composition'
        ),
    ),
    DeclareLaunchArgument(
        'use_respawn',
        default_value='False',
        description=(
            'Whether to respawn if a node crashes. Applied when composition is disabled.'
        ),
    ),
    DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Log level',
    ),
    DeclareLaunchArgument(
        'reversible_drive',
        default_value='false',
        choices=['true', 'false'],
        description=(
            'Allow reverse driving. '
            'false = unidirectional ESC: vx_min=0, min_velocity x=0. '
            'true  = bidirectional ESC: reverse-capable planner/controller.'
        ),
    ),
    DeclareLaunchArgument(
        'bt_xml',
        default_value='',
        description=(
            'Behavior Tree XML for NavigateToPose. Empty = this package\'s '
            'tree for reversible_drive (behavior_trees/: no Spin; BackUp only '
            'when reversible)'
        ),
    ),
    DeclareLaunchArgument(
        'route_graph',
        default_value='',
        description=(
            'GeoJSON route graph for the route server (course_map writes '
            'route_graph.geojson beside the lane map). Empty = no route '
            'server and the free-space planner. Set = the route server runs '
            'and, unless bt_xml is given, NavigateToPose uses this package\'s '
            'navigate_to_pose_on_lanes_* tree: drive along the lanes'
        ),
    ),
    DeclareLaunchArgument(
        'lane_controller',
        default_value='frenet',
        choices=['mppi', 'frenet'],
        description=(
            'Controller of the lane trees (only with route_graph; without one it changes '
            'nothing). frenet (default) = FollowLane (frenet_pursuit_controller, '
            'config/nav2_params_follow_lane.yaml) with its own tight goal checker; the '
            'free-space trees keep FollowPath. mppi = the lane trees use FollowPath (the '
            'controller argument) like the free-space trees'
        ),
    ),
    DeclareLaunchArgument(
        'lane_borrow',
        default_value='false',
        choices=['true', 'false'],
        description=(
            'FollowLane passes a box that blocks its lane through the oncoming lane, only as far '
            'as needed (only with lane_controller:=frenet and a route_graph whose lane map gives '
            'the lane geometry and the junction zones). Off by default'
        ),
    ),
    DeclareLaunchArgument(
        'navigate_through_poses_bt',
        default_value='',
        description=(
            'Behavior Tree XML for NavigateThroughPoses. Empty = this '
            'package\'s tree for reversible_drive'
        ),
    ),
    DeclareLaunchArgument(
        'speed_params',
        default_value='',
        description=(
            'Speed profile: a parameter file loaded last for the controller server and the '
            'velocity smoother, after params_file, the FollowLane file and the drive limits of '
            'reversible_drive, so its values win. Empty (default) = none: the rover keeps the '
            'values of those files. The simulator session gives config/nav2_params_sim_speed.yaml'
        ),
    ),
    DeclareLaunchArgument(
        'drive_mode',
        default_value='manual',
        choices=list(DRIVE_MODES),
        description=(
            "What the drive does with /cmd_vel's angular.z (px4_bringup mode_type). manual "
            "(default, the rover's RoverManual): a steering command, a wheel angle per unit "
            'whatever the speed; FollowLane sends steering commands (nav2_params_follow_lane.yaml) '
            'and the collision monitor runs behind the steering adapter. speed_rate (PX4 Rover '
            'Speed Rate, the simulator session): a yaw rate, closed by PX4; FollowLane sends a '
            'yaw rate (angular_output yaw_rate) and the monitor, which scales speed and yaw '
            'rate by the same ratio, keeps the commanded curvature without the adapter'
        ),
    ),
    DeclareLaunchArgument(
        'monitor_speed_only',
        default_value='auto',
        choices=['auto', 'true', 'false'],
        description=(
            'auto (default): true with drive_mode manual, false with drive_mode speed_rate. '
            'true: the collision monitor limits the speed only. The steering adapter '
            '(monitor_steering_adapter) gives it the true yaw rate of the steering command '
            '(cmd_vel_smoothed -> cmd_vel_monitor_in) and passes the steering command on '
            "unchanged with the monitor's speed (cmd_vel_monitor_out -> cmd_vel); only for "
            'drive_mode manual. false: the monitor reads cmd_vel_smoothed and writes cmd_vel '
            'itself, scaling the angular command with the speed'
        ),
    ),
]


# Lane goals (route_graph set): the BT node library of the lane trees, the NavigateToPose
# navigator that puts the reason of a failed goal into the result's error_msg, and the
# blackboard error code of the course position guard (CoursePositionConfirmed).
LANE_GOAL_BT_PLUGIN_LIB = 'ackermann_lane_goal_bt_nodes'
LANE_GOAL_NAVIGATOR = 'ackermann_nav2_bringup::NavigateToPoseWithErrorMsg'
COURSE_POSITION_ERROR_CODE = 'course_position_error_code'
# Nav2's own default when the parameter file names none.
NAV2_DEFAULT_ERROR_CODE_NAMES = ['compute_path_error_code', 'follow_path_error_code']


def lane_bt_navigator_params(params_file):
    """bt_navigator parameters added for lane goals, on top of the parameter file.

    plugin_lib_names gets the lane tree nodes, error_code_names the course position guard's
    code (the lowest non-zero code of these names becomes the result's error_code), and
    navigate_to_pose the navigator that also fills error_msg. Lists the file already sets are
    kept and extended, not replaced. route_frame is the route server's route_frame from the
    same file (left out when the file sets none): the navigator puts it on the blackboard, where
    the lane trees hold the goal in that frame (HoldGoalInFrame), so the frame's name is written
    in one place only.
    """
    import yaml

    with open(params_file, 'r') as f:
        data = yaml.safe_load(f) or {}

    def find_node_params(d, node):
        if not isinstance(d, dict):
            return {}
        if isinstance(d.get(node), dict):
            return d[node].get('ros__parameters') or {}
        for v in d.values():   # under a namespace key
            found = find_node_params(v, node)
            if found:
                return found
        return {}

    current = find_node_params(data, 'bt_navigator')
    route_frame = find_node_params(data, 'route_server').get('route_frame')
    plugins = list(current.get('plugin_lib_names') or [])
    codes = list(current.get('error_code_names') or NAV2_DEFAULT_ERROR_CODE_NAMES)
    if LANE_GOAL_BT_PLUGIN_LIB not in plugins:
        plugins.append(LANE_GOAL_BT_PLUGIN_LIB)
    if COURSE_POSITION_ERROR_CODE not in codes:
        codes.append(COURSE_POSITION_ERROR_CODE)
    params = {
        'plugin_lib_names': plugins,
        'error_code_names': codes,
        'navigate_to_pose.plugin': LANE_GOAL_NAVIGATOR,
    }
    if route_frame:
        params['route_frame'] = str(route_frame)
    return params


# The collision monitor's steering adapter (monitor_speed_only): the topics between it and the
# monitor. The adapter's outer topics are the monitor's own from the parameter file.
MONITOR_IN_TOPIC = 'cmd_vel_monitor_in'
MONITOR_OUT_TOPIC = 'cmd_vel_monitor_out'
FOLLOW_LANE_PARAMS = 'nav2_params_follow_lane.yaml'
# The blind-zone hold (openspec change fix-blind-zone-hold): started in every profile; its
# parameters, the costmaps' and the monitor's source for its output are in the parameter file.
BLIND_ZONE_HOLD = 'blind_zone_hold'


def _find_node_params(data, node):
    """ros__parameters of node in a parameter file's data, also under a namespace key."""
    if not isinstance(data, dict):
        return {}
    if isinstance(data.get(node), dict):
        return data[node].get('ros__parameters') or {}
    for value in data.values():
        found = _find_node_params(value, node)
        if found:
            return found
    return {}


def _read_yaml(path):
    import yaml
    with open(path, 'r') as f:
        return yaml.safe_load(f) or {}


def monitor_steering_params(params_file, follow_lane_file, speed_params_file, reversible):
    """Parameters of the steering adapter and the collision monitor's topics.

    Returns (adapter parameters, collision monitor parameters). The steering geometry is
    FollowLane's (wheel_base_m, steering_per_angular_command from the FollowLane file, the speed
    profile's if it sets them): the numbers stay written in one place. The steering is mirrored
    while reversing exactly when the drive reverses (reversible_drive = RoverManual's
    bidirectional_esc). The adapter reads the monitor's input topic and writes its output topic
    (cmd_vel_in_topic / cmd_vel_out_topic of params_file, Nav2's defaults if unset); the monitor
    is moved onto the two topics between them.
    """
    monitor = _find_node_params(_read_yaml(params_file), 'collision_monitor')
    follow_lane = (_find_node_params(_read_yaml(follow_lane_file), 'controller_server')
                   .get('FollowLane') or {})
    if speed_params_file:
        follow_lane = dict(follow_lane, **(
            _find_node_params(_read_yaml(speed_params_file), 'controller_server')
            .get('FollowLane') or {}))
    for key in ('wheel_base_m', 'steering_per_angular_command'):
        if key not in follow_lane:
            raise RuntimeError(f'monitor_speed_only: no FollowLane.{key} in {follow_lane_file}')
    adapter = {
        'wheel_base_m': float(follow_lane['wheel_base_m']),
        'steering_per_command': float(follow_lane['steering_per_angular_command']),
        'mirror_when_reversing': bool(reversible),
        'command_in_topic': str(monitor.get('cmd_vel_in_topic', 'cmd_vel_smoothed')),
        'monitor_in_topic': MONITOR_IN_TOPIC,
        'monitor_out_topic': MONITOR_OUT_TOPIC,
        'command_out_topic': str(monitor.get('cmd_vel_out_topic', 'cmd_vel')),
    }
    monitor_topics = {
        'cmd_vel_in_topic': MONITOR_IN_TOPIC,
        'cmd_vel_out_topic': MONITOR_OUT_TOPIC,
    }
    return adapter, monitor_topics


def _pose_on_segment(seg, u):
    """Pose (x, y, heading) at arc length u on a lane map segment (line or arc)."""
    import math

    x0, y0, h0 = seg['start']
    k = seg.get('curvature') or 0.0
    if abs(k) < 1e-12:
        return x0 + u * math.cos(h0), y0 + u * math.sin(h0), h0
    h = h0 + k * u
    return x0 + (math.sin(h) - math.sin(h0)) / k, y0 - (math.cos(h) - math.cos(h0)) / k, h


def _pose_on_chain(segments, s):
    """Pose at station s along a chain of segments (clamped to its ends)."""
    for seg in segments[:-1]:
        if s <= seg['length']:
            return _pose_on_segment(seg, max(0.0, s))
        s -= seg['length']
    return _pose_on_segment(segments[-1], min(max(0.0, s), segments[-1]['length']))


def _band(segments, s_from, s_to, half_width, closed_length=None, step=0.05):
    """Polygon [[x, y], ...] of the band +-half_width around the chain from s_from to s_to.

    closed_length: length of a closed road (stations wrap around)."""
    import math

    if s_to < s_from:
        if closed_length:
            s_to += closed_length   # across the closed road's start
        else:
            s_from, s_to = s_to, s_from
    n = max(1, int(math.ceil((s_to - s_from) / step - 1e-9)))
    left, right = [], []
    for i in range(n + 1):
        s = s_from + (s_to - s_from) * i / n
        if closed_length:
            s %= closed_length
        x, y, h = _pose_on_chain(segments, s)
        left.append([round(x - half_width * math.sin(h), 4), round(y + half_width * math.cos(h), 4)])
        right.append([round(x + half_width * math.sin(h), 4), round(y - half_width * math.cos(h), 4)])
    return left + right[::-1]


def follow_lane_borrow_params(route_graph):
    """FollowLane's lane borrowing parameters from the lane map beside the route graph.

    course_map writes lane_map.json beside route_graph.geojson. From it: the lane and line
    width, the side of the oncoming lane (a lane against its opposite lane), and the zones where
    the rover must not use the oncoming lane, as polygons in the lane map's frame: at each
    junction the through road between its split stations (both lanes), the side road from the
    junction to its mouth line (both lanes) and every connector (its own width). The plugin
    widens them along its path (borrow_zone_margin_m). Returns (parameters, note); without a
    usable lane map the parameters are empty and FollowLane keeps to its own lane.
    """
    import json
    import math

    lane_map_file = os.path.join(os.path.dirname(route_graph), 'lane_map.json')
    if not os.path.isfile(lane_map_file):
        return {}, (f'FollowLane: no lane map beside the route graph ({lane_map_file}): it does '
                    'not pass blocked lanes through the oncoming lane')
    with open(lane_map_file, 'r', encoding='utf-8') as f:
        lanes = json.load(f)
    style = lanes.get('style') or {}
    lane_width = float(style.get('lane_width') or 0.0)
    line_width = float(style.get('line_width') or 0.0)
    frame = lanes.get('frame_id') or ''
    pieces = {p['id']: p for p in lanes.get('pieces', [])}
    roads = {r['id']: r for r in lanes.get('roads', [])}

    # The oncoming lane's side: where a lane's opposite lies, seen along the lane.
    sides = set()
    for p in pieces.values():
        opposite = pieces.get(p.get('opposite') or '')
        if p.get('kind') != 'lane' or opposite is None or not p.get('segments'):
            continue
        x, y, h = _pose_on_segment(p['segments'][0], 0.0)
        qx, qy = min(opposite['centre'], key=lambda q: (q[0] - x) ** 2 + (q[1] - y) ** 2)
        sides.add('left' if math.cos(h) * (qy - y) - math.sin(h) * (qx - x) > 0.0 else 'right')
    if lane_width <= 0.0 or not frame or len(sides) != 1:
        return {}, (f'FollowLane: the lane map {lane_map_file} gives no lane width, frame or one '
                    f'side for the oncoming lanes ({sorted(sides)}): it does not pass blocked '
                    'lanes through the oncoming lane')

    zones = []
    for j in lanes.get('junctions', []):
        through = roads[j['through']]
        zones.append(_band(through['segments'], j['split_s'][0], j['split_s'][1], lane_width,
                           through['length'] if through.get('closed') else None))
        side = roads[j['side_road']]
        s_junction = 0.0 if j['side_end'] == 'start' else side['length']
        zones.append(_band(side['segments'], s_junction, j['mouth_s'], lane_width))
        for cid in j.get('connectors', []):
            c = pieces[cid]
            zones.append(_band(c['segments'], 0.0, c['length'], 0.5 * c['width']))
    params = {
        'FollowLane.lane_width_m': lane_width,
        'FollowLane.line_width_m': line_width,
        'FollowLane.oncoming_lane_side': sides.pop(),
        'FollowLane.no_borrow_zones': json.dumps(zones, separators=(',', ':')),
        'FollowLane.no_borrow_zones_frame': frame,
    }
    return params, (f'FollowLane: lane {lane_width} m, oncoming lane on the '
                    f'{params["FollowLane.oncoming_lane_side"]}, {len(zones)} no-borrow zones '
                    f'({len(lanes.get("junctions", []))} junctions) in frame {frame} from '
                    f'{lane_map_file}')


def _trees_for_follow_lane(nav_to_pose_xml, other_xmls):
    """Copies of the behaviour trees for lane_controller:=frenet, in a new temporary directory.

    The controller server then has two goal checkers and two progress checkers, so every
    FollowPath node must name one of each. In the lane tree the ControllerSelector's default
    becomes FollowLane and FollowPath gets lane_goal_checker and lane_progress_checker (Nav2's
    progress check that counts FollowLane's wait before a blocked lane as progress, up to its
    borrow_wait_limit_s: the change add-lane-borrow-pass, design D19); FollowPath nodes of the
    other trees get general_goal_checker and Nav2's own progress_checker, as before. The
    package's tree files stay the single source; a tree that does not have the expected nodes
    stops the launch instead of running with the wrong controller.
    Returns (nav_to_pose copy, [copies of other_xmls]).
    """
    import tempfile
    import xml.etree.ElementTree as ET

    out_dir = tempfile.mkdtemp(prefix='ackermann_nav2_bringup-follow_lane-')

    def rewrite(src, lane):
        tree = ET.parse(src)
        follow = list(tree.getroot().iter('FollowPath'))
        if not follow:
            raise RuntimeError(f'lane_controller:=frenet: no FollowPath node in {src}')
        for node in follow:
            if node.get('goal_checker_id') or node.get('progress_checker_id'):
                raise RuntimeError(
                    f'lane_controller:=frenet: {src} already names a goal or progress checker')
            node.set('goal_checker_id', 'lane_goal_checker' if lane else 'general_goal_checker')
            node.set('progress_checker_id',
                     'lane_progress_checker' if lane else 'progress_checker')
        if lane:
            selectors = list(tree.getroot().iter('ControllerSelector'))
            if len(selectors) != 1 or selectors[0].get('default_controller') != 'FollowPath' or \
                    any(n.get('controller_id') != selectors[0].get('selected_controller')
                        for n in follow):
                raise RuntimeError(
                    f'lane_controller:=frenet: {src} does not select its controller with one '
                    'ControllerSelector (default FollowPath) feeding every FollowPath')
            selectors[0].set('default_controller', 'FollowLane')
        dst = os.path.join(out_dir, os.path.basename(src))
        tree.write(dst, encoding='unicode')
        return dst

    return rewrite(nav_to_pose_xml, True), [rewrite(x, False) for x in other_xmls]


def launch_setup(context, *args, **kwargs):
    # Launch configurations
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_stamped_cmd_vel = LaunchConfiguration('enable_stamped_cmd_vel')
    autostart = LaunchConfiguration('autostart')
    # Resolve params_file from controller arg if not explicitly set
    controller_type = LaunchConfiguration('controller').perform(context)
    params_file_str = LaunchConfiguration('params_file').perform(context)
    if not params_file_str:
        params_filename = 'nav2_params_rpp.yaml' if controller_type == 'rpp' else 'nav2_params.yaml'
        params_file_str = os.path.join(
            get_package_share_directory('ackermann_nav2_bringup'),
            'config',
            params_filename,
        )
    params_file = params_file_str
    use_composition = LaunchConfiguration('use_composition')
    container_name = LaunchConfiguration('container_name')
    container_name_full = (namespace, '/', container_name)
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    is_reversible = LaunchConfiguration('reversible_drive').perform(context).lower() == 'true'
    # Nav2's default trees recover with Spin, which an Ackermann rover cannot
    # do (see the comment in the XML files).
    drive = 'reversible' if is_reversible else 'forward_only'
    bt_dir = os.path.join(
        get_package_share_directory('ackermann_nav2_bringup'), 'behavior_trees')
    route_graph = LaunchConfiguration('route_graph').perform(context).strip()
    on_lanes = bool(route_graph)
    if on_lanes and LaunchConfiguration('use_composition').perform(context).lower() == 'true':
        raise RuntimeError('route_graph is not supported with use_composition:=true')
    bt_xml = (
        LaunchConfiguration('bt_xml').perform(context)
        or os.path.join(
            bt_dir,
            f'navigate_to_pose_on_lanes_{drive}.xml' if on_lanes else f'navigate_to_pose_{drive}.xml')
    )
    navigate_through_poses_bt = (
        LaunchConfiguration('navigate_through_poses_bt').perform(context)
        or os.path.join(bt_dir, f'navigate_through_poses_{drive}.xml')
    )
    # Lane controller: FollowLane (frenet, default) for the lane tree, only with lanes. mppi
    # keeps FollowPath in the lane trees too.
    lane_controller = LaunchConfiguration('lane_controller').perform(context)
    follow_lane = lane_controller == 'frenet' and on_lanes
    follow_lane_info = []
    if lane_controller == 'frenet' and not on_lanes:
        follow_lane_info.append(LogInfo(
            msg=f'lane_controller:=frenet only drives lane goals; no route_graph (no lanes), '
                f'so every goal drives with FollowPath (controller:={controller_type})'))
    if follow_lane:
        if LaunchConfiguration('bt_xml').perform(context):
            raise RuntimeError('lane_controller:=frenet needs the package\'s lane tree; '
                               'bt_xml is set')
        bt_xml, (navigate_through_poses_bt,) = _trees_for_follow_lane(
            bt_xml, [navigate_through_poses_bt])
        follow_lane_info.append(LogInfo(
            msg=f'lane_controller:=frenet: the lane tree drives with FollowLane, '
                f'lane_goal_checker and lane_progress_checker ({bt_xml}); free space keeps '
                f'FollowPath and progress_checker'))
    # Reverse driving, when the ESC allows it (real rover, 2026-12-04): slow
    # and only where the path needs it; forward stays preferred. RoverManual
    # drives every command from 0.05 m/s up at the ESC's slowest setting
    # (1600 us forward / 1400 us reverse, about 0.3 m/s), so a higher limit
    # would only add throttle the small test area has no room for.
    reverse_speed_limit = 0.3   # m/s, magnitude
    forward_speed_limit = 0.5   # m/s, reversible mode only

    # Minimal set for CPU-constrained platforms (Xavier NX = 6 cores).
    # Removed: smoother_server (SmacPlannerHybrid has built-in smoothing),
    #          route_server (only with route_graph: a course with lanes),
    #          waypoint_follower (single-goal navigation only),
    #          docking_server (no dock configured).
    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'bt_navigator',
    ]
    if on_lanes:
        lifecycle_nodes.append('route_server')

    # Map fully qualified names to relative ones so the node's namespace can be
    # prepended. Also remap odom to the EKF output /odometry/filtered to match
    # the ackermann stack.
    remappings = [
        ('/tf', 'tf'),
        ('/tf_static', 'tf_static'),
        ('odom', '/t265/odom_base'), #/odometry/filtered
    ]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        'autostart': autostart,
        #'use_sim_time': use_sim_time,
        #'enable_stamped_cmd_vel': enable_stamped_cmd_vel,
        'vx_min': str(-reverse_speed_limit) if is_reversible else '0.0',
        # Planner motion model: Reeds-Shepp allows reverse arcs (bidirectional),
        # Dubin is forward-only arcs. Must match reversible_drive setting.
        'motion_model_for_search': 'REEDS_SHEPP' if is_reversible else 'DUBIN',
        # min_velocity is a float[] — RewrittenYaml only handles scalars, so it is
        # injected directly on the velocity_smoother node below.
    }
    # Forward is preferred in both modes: a reverse segment costs twice as
    # much to the planner (Nav2's default). Reversible mode used 1.05, which
    # made reverse nearly free.
    param_substitutions['planner_server.ros__parameters.GridBased.reverse_penalty'] = '2.0'
    if controller_type == 'mppi':
        # Forward-only mode keeps the strong forward preference. Reversible
        # mode lets the Reeds-Shepp path decide when reverse is useful; the
        # planner charges reverse twice (reverse_penalty above), so forward
        # stays preferred without MPPI dithering around zero velocity.
        param_substitutions[
            'controller_server.ros__parameters.FollowPath.PreferForwardCritic.cost_weight'
        ] = '0.0' if is_reversible else '10.0'
        # PathAlignCritic (use_path_orientations, offset_from_furthest) comes
        # from the YAML in both drive modes. Overrides that stood here since
        # 2026-04 (false / 40 forward-only, true / 20 reversible) silently
        # undid the YAML's values: in the sim on 2026-12-04 the forward-only
        # rover then left the planned path 1.1-1.5 m before the goal.
        if is_reversible:
            param_substitutions[
                'controller_server.ros__parameters.FollowPath.vx_max'
            ] = str(forward_speed_limit)
    elif controller_type == 'rpp':
        param_substitutions[
            'controller_server.ros__parameters.FollowPath.allow_reversing'
        ] = 'true' if is_reversible else 'false'
    min_velocity_override = {
        'min_velocity': (
            [-reverse_speed_limit, 0.0, -2.0] if is_reversible else [0.0, 0.0, -2.0]
        ),
    }
    if is_reversible:
        min_velocity_override['max_velocity'] = [forward_speed_limit, 0.0, 2.0]

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    # The speed profile goes last (see the speed_params argument). Without one the parameter
    # lists are the ones the rover has always had.
    speed_params_file = LaunchConfiguration('speed_params').perform(context).strip()
    speed_params = []
    if speed_params_file:
        if not os.path.isfile(speed_params_file):
            raise RuntimeError(f'speed_params: no such file: {speed_params_file}')
        speed_params.append(ParameterFile(
            RewrittenYaml(
                source_file=speed_params_file,
                root_key=namespace,
                param_rewrites={},
                convert_types=True,
            ),
            allow_substs=True,
        ))
        # The drive limits above reach the smoother as a dictionary, which launch_ros writes to
        # a parameter file keyed '/velocity_smoother'; the YAML files key it 'velocity_smoother'.
        # rclcpp applies the keys that match a node in the order they first appear, so that
        # dictionary wins over every YAML file whatever the list order. The profile's values for
        # the same parameters therefore go into the dictionary itself.
        import yaml
        with open(speed_params_file) as f:
            profile = yaml.safe_load(f) or {}
        smoother_profile = (profile.get('velocity_smoother') or {}).get('ros__parameters') or {}
        for key in list(min_velocity_override):
            if key in smoother_profile:
                min_velocity_override[key] = list(smoother_profile[key])

    # The drive mode: what angular.z means downstream (see DRIVE_MODES).
    drive_mode = LaunchConfiguration('drive_mode').perform(context).strip().lower()
    monitor_speed_only = resolve_monitor_speed_only(
        LaunchConfiguration('monitor_speed_only').perform(context), drive_mode)

    controller_params = [configured_params]
    if follow_lane:
        borrow_on = LaunchConfiguration('lane_borrow').perform(context) == 'true'
        # lane_borrow and angular_output are set in the overlay itself. The dictionary below
        # reaches the controller as a parameter file keyed '/**' (its Node action has no name),
        # and the node's own entry in a parameter file wins over that: with the dictionary alone
        # the overlay's false stayed (seen in the simulator on 2026-12-10). The dictionary
        # carries only parameters no file sets. With drive_mode speed_rate FollowLane sends a
        # yaw rate (v x curvature) instead of RoverManual's steering command.
        overlay_rewrites = {}
        if borrow_on:
            overlay_rewrites['lane_borrow'] = 'true'
        if drive_mode == 'speed_rate':
            overlay_rewrites['angular_output'] = 'yaw_rate'
        controller_params.append(ParameterFile(
            RewrittenYaml(
                source_file=os.path.join(
                    get_package_share_directory('ackermann_nav2_bringup'),
                    'config', 'nav2_params_follow_lane.yaml'),
                root_key=namespace,
                param_rewrites=overlay_rewrites,
                convert_types=True,
            ),
            allow_substs=True,
        ))
        # Lane borrowing when the launch argument asks for it, with the course's lane geometry
        # and no-borrow zones. Without it the controller gets no parameter beyond the overlay's
        # (which keeps lane_borrow false), the same parameters as before lane borrowing existed.
        if borrow_on:
            borrow_params, borrow_note = follow_lane_borrow_params(route_graph)
            controller_params.append({'FollowLane.lane_borrow': True, **borrow_params})
            follow_lane_info.append(LogInfo(msg=borrow_note))
        else:
            follow_lane_info.append(LogInfo(
                msg='FollowLane: lane_borrow:=false, it keeps to its lane and stops before a box '
                'that blocks it'))

    controller_params += speed_params

    # The collision monitor limits the speed only (monitor_speed_only, resolved above for the
    # drive mode): the adapter around it.
    monitor_params = [configured_params]
    adapter_params = []
    if monitor_speed_only:
        adapter_dict, monitor_topics = monitor_steering_params(
            params_file,
            os.path.join(get_package_share_directory('ackermann_nav2_bringup'), 'config',
                         FOLLOW_LANE_PARAMS),
            speed_params_file, is_reversible)
        # A dictionary goes after the files and wins over them (see the smoother above).
        monitor_params.append(monitor_topics)
        adapter_params = [configured_params, adapter_dict]
    smoother_params = [configured_params, min_velocity_override] + speed_params

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1'
    )

    # Lane goals: the lane trees' BT nodes (course position guard, goal held in the route's
    # frame, path ending at the goal), the navigator that reports why a goal failed, and the
    # route server's frame for the trees.
    lane_navigator_params = lane_bt_navigator_params(params_file) if on_lanes else {}

    # Drive along the lanes: the route server and the relay that keeps the
    # followed path visible to the Control Center (scripts/route_plan_relay.py).
    route_nodes = []
    if on_lanes:
        route_nodes = [
            Node(
                package='nav2_route',
                executable='route_server',
                name='route_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params, {'graph_filepath': route_graph}],
                arguments=['--ros-args', '--log-level', log_level],
                # The route server publishes its path once per request on 'plan'
                # like the planner server; kept off /plan, because the lane trees
                # follow that path cut or extended at the goal (EndPathAtGoal),
                # published on lane_plan, which the relay republishes on /plan.
                remappings=remappings + [('plan', 'route_plan')],
            ),
            Node(
                package='ackermann_nav2_bringup',
                executable='route_plan_relay.py',
                name='route_plan_relay',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time, 'in_topic': 'lane_plan'}],
            ),
        ]

    load_nodes = GroupAction(
        condition=IfCondition(PythonExpression(['not ', use_composition])),
        actions=[
            SetParameter('use_sim_time', use_sim_time),
            SetParameter('enable_stamped_cmd_vel', enable_stamped_cmd_vel),
            Node(
                package='nav2_controller',
                executable='controller_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=controller_params,
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params, {
                    'default_nav_to_pose_bt_xml': bt_xml,
                    'default_nav_through_poses_bt_xml': navigate_through_poses_bt,
                }, lane_navigator_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=smoother_params,
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_collision_monitor',
                executable='collision_monitor',
                name='collision_monitor',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=monitor_params,
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
        ] + ([
            Node(
                package='ackermann_nav2_bringup',
                executable='monitor_steering_adapter',
                name='monitor_steering_adapter',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=adapter_params,
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
        ] if monitor_speed_only else []) + [
            # The blind-zone hold (every profile; the parameter file's blind_zone_hold section,
            # enabled = the switch): an extra obstacle source for both costmaps and the monitor.
            Node(
                package='ackermann_nav2_bringup',
                executable='blind_zone_hold',
                name=BLIND_ZONE_HOLD,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[{'autostart': autostart}, {'node_names': lifecycle_nodes}],
            ),
        ] + route_nodes,
    )

    load_composable_nodes = GroupAction(
        condition=IfCondition(use_composition),
        actions=[
            SetParameter('use_sim_time', use_sim_time),
            SetParameter('enable_stamped_cmd_vel', enable_stamped_cmd_vel),
            LoadComposableNodes(
                target_container=container_name_full,
                composable_node_descriptions=[
                    ComposableNode(
                        package='nav2_controller',
                        plugin='nav2_controller::ControllerServer',
                        name='controller_server',
                        parameters=controller_params,
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                    ),
                    ComposableNode(
                        package='nav2_planner',
                        plugin='nav2_planner::PlannerServer',
                        name='planner_server',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_behaviors',
                        plugin='behavior_server::BehaviorServer',
                        name='behavior_server',
                        parameters=[configured_params],
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                    ),
                    ComposableNode(
                        package='nav2_bt_navigator',
                        plugin='nav2_bt_navigator::BtNavigator',
                        name='bt_navigator',
                        parameters=[configured_params, {
                            'default_nav_to_pose_bt_xml': bt_xml,
                            'default_nav_through_poses_bt_xml': navigate_through_poses_bt,
                        }],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_velocity_smoother',
                        plugin='nav2_velocity_smoother::VelocitySmoother',
                        name='velocity_smoother',
                        parameters=smoother_params,
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                    ),
                    ComposableNode(
                        package='nav2_collision_monitor',
                        plugin='nav2_collision_monitor::CollisionMonitor',
                        name='collision_monitor',
                        parameters=monitor_params,
                        remappings=remappings,
                    ),
                ] + ([
                    ComposableNode(
                        package='ackermann_nav2_bringup',
                        plugin='ackermann_nav2_bringup::MonitorSteeringAdapter',
                        name='monitor_steering_adapter',
                        parameters=adapter_params,
                        remappings=remappings,
                    ),
                ] if monitor_speed_only else []) + [
                    ComposableNode(
                        package='ackermann_nav2_bringup',
                        plugin='ackermann_nav2_bringup::BlindZoneHoldNode',
                        name=BLIND_ZONE_HOLD,
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_lifecycle_manager',
                        plugin='nav2_lifecycle_manager::LifecycleManager',
                        name='lifecycle_manager_navigation',
                        parameters=[
                            {'autostart': autostart, 'node_names': lifecycle_nodes}
                        ],
                    ),
                ],
            ),
        ],
    )

    # Ackermann-specific namespace and scan topic remappings
    namespace_str = namespace.perform(context)
    if namespace_str and not namespace_str.startswith('/'):
        namespace_str = '/' + namespace_str

    ackermann_group = GroupAction([
        PushRosNamespace(namespace),
        SetRemap(namespace_str + '/global_costmap/scan', namespace_str + '/scan'),
        SetRemap(namespace_str + '/local_costmap/scan', namespace_str + '/scan'),
        load_nodes,
        load_composable_nodes,
    ])

    drive_note = (
        f'reversible: {-reverse_speed_limit} to {forward_speed_limit} m/s'
        if is_reversible else 'forward only'
    )
    mode_note = ('drive mode speed_rate: angular.z is a yaw rate (PX4 Rover Speed Rate)'
                 + ('; FollowLane angular_output yaw_rate' if follow_lane else '')
                 if drive_mode == 'speed_rate' else
                 'drive mode manual: angular.z is a steering command (RoverManual)')
    log_drive = LogInfo(msg=(
        f'Nav2 drive: {drive_note}; {mode_note}; trees {bt_xml}, {navigate_through_poses_bt}'
        + (f'; route server on {route_graph}' if on_lanes else '')
        + (f'; speed profile {speed_params_file}' if speed_params_file else '')
        + ('; collision monitor limits the speed only (monitor_steering_adapter)'
           if monitor_speed_only else '; collision monitor scales speed and steering')
        + '; blind-zone hold on /scan_blind_zone_hold (blind_zone_hold, switch: its enabled)'
    ))

    return [stdout_linebuf_envvar, log_drive] + follow_lane_info + [ackermann_group]


def generate_launch_description():
    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
