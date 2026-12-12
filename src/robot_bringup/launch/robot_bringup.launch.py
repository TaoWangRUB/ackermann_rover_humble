#!/usr/bin/env python3
"""Bring-up launch that composes Gazebo (or real hardware) and RTAB-Map for the rover.

Modes
-----
Simulation (default, L515):
  ros2 launch robot_bringup robot_bringup.launch.py

Simulation with D435i:
  ros2 launch robot_bringup robot_bringup.launch.py depth_camera:=d435i

Hardware — L515 (default):
  ros2 launch robot_bringup robot_bringup.launch.py \\
      use_gazebo:=false use_sim_time:=false rtabmap:=true

Hardware — D435i + T265:
  ros2 launch robot_bringup robot_bringup.launch.py \\
      use_gazebo:=false use_sim_time:=false \\
      depth_camera:=d435i hw_enable_t265:=true rtabmap:=true

Hardware — D435i + VINS-Fusion:
  ros2 launch robot_bringup robot_bringup.launch.py \\
      use_gazebo:=false use_sim_time:=false \\
      depth_camera:=d435i use_vins_odom:=true rtabmap:=true

Hardware — D435i + cuVSLAM:
  ros2 launch robot_bringup robot_bringup.launch.py \\
      use_gazebo:=false use_sim_time:=false \\
      depth_camera:=d435i use_cuvslam_odom:=true rtabmap:=true

Position on a course map from markers, in the course's hall (simulation;
the rover starts at the course's start place):
  ros2 launch robot_bringup robot_bringup.launch.py \\
      depth_camera:=d435i rtabmap:=true course:=hall

  With a course that has painted lines, the lines the camera sees correct
  that position (lane_marking_localizer; lane_markings:=false = markers only).
"""

import math
import os
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument(
        'use_gazebo',
        default_value='true',
        choices=['true', 'false'],
        description=(
            'true  — Gazebo simulation: sensors come from the sim bridge. '
            'false — Hardware mode: sensors come from realsense_camera_bringup; '
            'also set use_sim_time:=false.'
        ),
    ),
    DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        choices=['true', 'false'],
        description='Use the Gazebo simulation clock. Set to false with use_gazebo:=false.'
    ),
    DeclareLaunchArgument(
        'gazebo_args',
        default_value=TextSubstitution(
            text=f"-r {os.path.join(get_package_share_directory('description_robot'), 'worlds', 'warehouse.sdf')}"
        ),
        description='Arguments passed to gz sim (e.g., "-v 4 -r custom.world").'
    ),
    DeclareLaunchArgument(
        'robot_name',
            default_value='ackermann',
        description='Name of the Gazebo entity and TF prefix.'
    ),
    DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Optional ROS namespace applied to spawned nodes.'
    ),
    DeclareLaunchArgument('x', default_value='0.0', description='Initial X position in meters.'),
    DeclareLaunchArgument('y', default_value='0.0', description='Initial Y position in meters.'),
    DeclareLaunchArgument('z', default_value='0.1', description='Initial Z position in meters.'),
    DeclareLaunchArgument('yaw', default_value='0.0',
                          description='Initial heading in radians (0 = facing +x).'),
    DeclareLaunchArgument(
        'vision',
        default_value='true',
        choices=['true', 'false'],
        description='Use RGB-D visual odometry (true) or fall back to ICP (false).'
    ),
    DeclareLaunchArgument(
        'localization',
        default_value='false',
        choices=['true', 'false'],
        description='Launch RTAB-Map in localization-only mode.'
    ),
    DeclareLaunchArgument(
        'delete_db_on_start',
        default_value='false',
        choices=['true', 'false'],
        description='Wipe the RTAB-Map database at startup (mapping mode only; '
                    'forced off when localization:=true).'
    ),
    DeclareLaunchArgument(
        'rtabmap',
        default_value='false',
        choices=['true', 'false'],
        description='Launch RTAB-Map once Gazebo is running.'
    ),
    DeclareLaunchArgument(
        'rtabmap_viz',
        default_value='false',
        choices=['true', 'false'],
        description='Start rtabmap_viz for monitoring.'
    ),
    DeclareLaunchArgument(
        'rtabmap_vis_estimation_type', default_value='1',
        description='Loop verification estimator: 0=3D-3D, 1=PnP, 2=2D-2D epipolar.'),
    DeclareLaunchArgument(
        'rtabmap_vis_max_depth', default_value='0',
        description='Max depth [m] for loop verification keypoints. 0 = no limit.'),
    DeclareLaunchArgument(
        'rtabmap_vis_min_inliers', default_value='10',
        description='Minimum visual inliers required to accept a loop closure.'),
    DeclareLaunchArgument(
        'rtabmap_kp_detector_strategy', default_value='6',
        description='BoW feature detector: 0=SURF, 2=ORB, 6=GFTT/BRIEF, 8=GFTT/BRISK, 9=KAZE.'),
    DeclareLaunchArgument(
        'jetson_profile', default_value='false',
        choices=['true', 'false'],
        description='Apply RTAB-Map Jetson-Xavier constrained-CPU profile '
                    '(see rtabmap_bringup/config/jetson_profile.yaml). '
                    'Auto-applied by start_jetson_session.sh.'),
    DeclareLaunchArgument(
        'nav2',
        default_value='false',
        choices=['true', 'false'],
        description='Launch the Nav2 stack once localization is running.'
    ),
    DeclareLaunchArgument(
        'nav2_controller',
        default_value='mppi',
        choices=['mppi', 'rpp'],
        description='Nav2 path controller: mppi (sampling-based) or rpp (Regulated Pure Pursuit, lightweight).'
    ),
    DeclareLaunchArgument(
        'lane_controller',
        default_value='frenet',
        choices=['mppi', 'frenet'],
        description='Controller of the lane trees with a course that has lanes (no effect '
                    'without one): frenet (default; FollowLane, Frenet planner + pure pursuit) '
                    'or mppi (as nav2_controller).'
    ),
    DeclareLaunchArgument(
        'lane_borrow',
        default_value='false',
        choices=['true', 'false'],
        description='FollowLane passes a box that blocks its lane through the oncoming lane '
                    '(lane_controller:=frenet with a course that has lanes); off by default.'
    ),
    DeclareLaunchArgument(
        'nav2_params_file',
        default_value=TextSubstitution(
            text=os.path.join(
                get_package_share_directory('ackermann_nav2_bringup'), 'config', 'nav2_params.yaml'
            )
        ),
        description='Parameter file used to configure Nav2 components.'
    ),
    DeclareLaunchArgument(
        'nav2_speed_params',
        default_value='',
        description='Speed profile for Nav2 (ackermann_nav2_bringup speed_params): a parameter '
                    'file loaded last for the controller server and the velocity smoother. '
                    'Empty (default) = none, the rover\'s values. The simulator session gives '
                    'ackermann_nav2_bringup/config/nav2_params_sim_speed.yaml.'
    ),
    # Empty = ackermann_nav2_bringup picks its own tree for reversible_drive
    # (no Spin, which an Ackermann rover cannot do; BackUp only when
    # reversible). Nav2's default trees recover with Spin.
    DeclareLaunchArgument(
        'nav2_bt_xml',
        default_value='',
        description='Behavior Tree XML file for NavigateToPose (empty = the rover\'s tree).'
    ),
    DeclareLaunchArgument(
        'nav2_through_poses_bt',
        default_value='',
        description='Behavior Tree XML file for NavigateThroughPoses (empty = the rover\'s tree).'
    ),
    DeclareLaunchArgument(
        'rviz_config',
        default_value=TextSubstitution(
            text=os.path.join(
                get_package_share_directory('robot_bringup'),
                'rviz',
                'robot.rviz'
            )
        ),
        description='RViz configuration file to load at startup.'
    ),
    DeclareLaunchArgument(
        'rviz',
        default_value='true',
        choices=['true', 'false'],
        description='When true, start rviz2 with the configured view.'
    ),
    DeclareLaunchArgument(
        'enable_px4_sitl',
        default_value='false',
        choices=['true', 'false'],
        description='Enable PX4 SITL mode (disables ros2_control, enables PX4 joint plugins).'
    ),
    DeclareLaunchArgument(
        'px4_mode_type',
        default_value='speed_steering',
        description='PX4 bridge mode: trajectory, speed_steering, speed_attitude, or manual.'
    ),
    DeclareLaunchArgument(
        'drive_mode',
        default_value='manual',
        choices=['manual', 'speed_rate'],
        description=(
            'The PX4 drive mode px4_bringup runs (its mode_type), for Nav2 (ackermann_nav2_bringup '
            'drive_mode) and the monitor: manual (default, RoverManual, the rover) = angular.z '
            'is a steering command; speed_rate (PX4 Rover Speed Rate, the simulator session) = '
            'a yaw rate. px4_bringup itself is started separately.'
        ),
    ),
    DeclareLaunchArgument(
        'reversible_drive',
        default_value='false',
        choices=['true', 'false'],
        description=(
            'Bidirectional ESC: true = allow reverse (vx_min<0, throttle [-1,1]); '
            'false = unidirectional (vx_min=0, throttle [0,1]).'
        ),
    ),
    # -----------------------------------------------------------------------
    # Depth camera selection — applies to both simulation and hardware.
    # Drives: which camera node is launched (HW), Gazebo bridge topics (sim),
    # URDF TF frames, and all RTAB-Map topic subscriptions.
    # -----------------------------------------------------------------------
    DeclareLaunchArgument(
        'depth_camera',
        default_value='l515',
        description=(
            'Name of the depth camera used for RTAB-Map (e.g. l515, d435i). '
            'Controls which topics are bridged in sim and which node is started in HW.'
        ),
    ),
    DeclareLaunchArgument(
        'lidar',
        default_value='none',
        description=(
            'Lidar on the real rover: none or rplidar. rplidar adds its frame rplidar_link '
            '(mount in the URDF) to the robot description of the hardware path, for the optional '
            'driver of rover-lidar.service (/rplidar/scan). Not used by SLAM or Nav2, which take '
            '/scan from the depth camera. The simulation has its own lidar (gazebo_bringup).'
        ),
    ),
    DeclareLaunchArgument(
        'scan_frame',
        default_value='auto',
        description=(
            'frame_id of /scan, which depthimage_to_laserscan makes from the depth image (used by '
            'the local and global costmaps, collision_monitor and RTAB-Map): the level body frame '
            'of the camera that took the depth image (origin at the camera, x forward). auto: in '
            'simulation <depth_camera>_depth_frame (the Gazebo depth sensor stamps its images '
            '<depth_camera>_depth_optical_frame, whose parent in the URDF is that frame); on the '
            'rover <depth_camera>_color_frame (realsense_camera_node publishes the depth aligned to '
            'colour, stamped <camera_name>_color_optical_frame, and camera_name is depth_camera; '
            'the URDF has <depth_camera>_color_frame as its parent). Any other value is used as '
            'given, e.g. ackermann/base_link for the old labelling.'
        ),
    ),
    DeclareLaunchArgument(
        'hw_enable_t265',
        default_value='false',
        choices=['true', 'false'],
        description='[HW mode] Enable T265 tracking camera and odom_tf_relay.',
    ),
    DeclareLaunchArgument(
        'use_t265_odom',
        default_value='false',
        choices=['true', 'false'],
        description='Use T265 as odometry source (skip RTAB-Map VO/ICP). '
                    'Requires hw_enable_t265:=true. In simulation this is the '
                    'default when no other odometry source is selected.',
    ),
    DeclareLaunchArgument(
        'use_vins_odom',
        default_value='false',
        choices=['true', 'false'],
        description='Use VINS-Fusion odometry sourced from the T265 fisheye cameras and IMU.',
    ),
    DeclareLaunchArgument(
        'use_cuvslam_odom',
        default_value='false',
        choices=['true', 'false'],
        description='Use cuVSLAM odometry sourced from the T265 fisheye cameras and IMU.',
    ),
    DeclareLaunchArgument(
        'use_rgbd_odom',
        default_value='false',
        choices=['true', 'false'],
        description='Use cuVSLAM odometry sourced from the depth camera.',
    ),
    DeclareLaunchArgument(
        'rover_monitor',
        default_value='false',
        choices=['true', 'false'],
        description='Launch the rover_monitor health monitoring system.',
    ),
    # Hardware mode only. The systemd units (scripts/systemd/units) start each
    # part on its own, in dependency order: the robot description first, then the
    # cameras one at a time, then RTAB-Map and Nav2 without starting them again.
    DeclareLaunchArgument(
        'hw_cameras',
        default_value='true',
        choices=['true', 'false'],
        description='Hardware mode: start the RealSense cameras (and the T265 odom relay).',
    ),
    DeclareLaunchArgument(
        'hw_base',
        default_value='true',
        choices=['true', 'false'],
        description='Hardware mode: start robot_state_publisher and cmd_vel_joint_relay.',
    ),
    # Course map (course_map package). Empty = off: no node, no parameter
    # changes. A name is looked up in course_map/config/courses/<name>.yaml.
    DeclareLaunchArgument(
        'course',
        default_value='',
        description='Course file (path or name in course_map/config/courses) for the '
                    'position on the course map from markers. Empty = off. Needs rtabmap:=true. '
                    'In simulation: a course with a hall (sim.hall) starts its generated hall in place '
                    'of the world in gazebo_args (whose physics, plugins and light it keeps); otherwise '
                    'the markers are added to the world in gazebo_args.',
    ),
    DeclareLaunchArgument(
        'start',
        default_value='',
        description='Simulation with a course: the place (course places) the rover starts at; '
                    'empty = the course\'s sim.start (x, y, yaw when it has none); none = x, y, yaw. '
                    'Without a course it does nothing.',
    ),
    DeclareLaunchArgument(
        'lane_markings',
        default_value='true',
        choices=['true', 'false'],
        description='With a course that has painted lines: correct the course position with the '
                    'lines the colour camera sees (lane_marking_localizer; course_localizer fuses its '
                    'poses with the marker fit). false = the marker fit alone, as before.',
    ),
    DeclareLaunchArgument(
        'course_marker_survey_error',
        default_value='',
        description='TEST SETTING, empty = off. "<sigma_m>[,<seed>]": course_localizer gets every known '
                    'marker position shifted by its own normal error (sigma_m per axis, fixed by seed, '
                    'default 1) while the simulated world keeps the true markers, as with markers '
                    'measured with a tape on a real floor.',
    ),
    DeclareLaunchArgument(
        'course_markers_first_only',
        default_value='false',
        choices=['true', 'false'],
        description='TEST SETTING, needs lane_markings: only the first valid marker fit counts (it '
                    'starts course_localizer\'s filter); after it odometry and painted lines alone carry '
                    'the course position (course_localizer test_ignore_marker_fits_after_first).',
    ),
    # Start without markers (course_map change add-marker-free-course-start).
    DeclareLaunchArgument(
        'course_start',
        default_value='markers',
        description='With a course: where the first course position comes from. markers = the marker '
                    'fit (as before); place:<name> = a place of the course; pose:<x>,<y>,<yaw_deg> in the '
                    'course frame; remembered = course_pose_file; auto = remembered if valid, else markers '
                    'if in use. Such a position is unconfirmed until the painted lines back it.',
    ),
    DeclareLaunchArgument(
        'course_markers',
        default_value='true',
        choices=['true', 'false'],
        description='With a course: false = no marker detection (RTAB-Map gets no marker parameters, so '
                    'no tag landmarks) and course_localizer ignores landmarks (use_markers false).',
    ),
    DeclareLaunchArgument(
        'course_pose_file',
        default_value='',
        description='Remembered course position (course_localizer pose_file: written when confirmed and '
                    'standing still, and at shutdown). Empty = off, but with course_start remembered or '
                    'auto ~/.ros/course_map/<course>.pose.yaml.',
    ),
    DeclareLaunchArgument(
        'course_start_sigma',
        default_value='',
        description='"<xy_m>,<yaw_deg>": sigmas of a place, pose or initial-pose start (empty = 0.10,10).',
    ),
    DeclareLaunchArgument(
        'course_start_error',
        default_value='',
        description='TEST SETTING, empty = off. "<along_m>,<across_m>,<yaw_deg>" added to the start '
                    'position (a rover put down carelessly; course_localizer test_start_error).',
    ),
    DeclareLaunchArgument(
        'lane_frame_dump',
        default_value='',
        description='DIAGNOSIS, empty = off. A path (in the container): lane_marking_localizer appends every '
                    'processed frame (points, prior, uncertainty, result) to it (frame_dump_file), for the '
                    'offline replay of real frames.',
    ),
    DeclareLaunchArgument(
        'sim_odom_drift',
        default_value='',
        description='TEST SETTING, simulation only, empty = off. "<scale>,<yaw_deg_per_m>" (e.g. '
                    '1.02,0.3): the simulated T265 odometry (sim_t265_odom_relay) drifts as a VIO does, '
                    'too long by scale along the path and turning yaw_deg_per_m more per metre driven; '
                    'TF odom -> base_link, /t265/odom_base and so PX4\'s vision odometry all get it.',
    ),
    DeclareLaunchArgument(
        'sim_odom_origin',
        default_value='auto',
        choices=['auto', 'start', 'world'],
        description='Simulation: where the T265 odometry starts. start = at zero, like the real '
                    'T265; world = at the rover\'s Gazebo world pose (as before); auto = start with '
                    'a course, world without.',
    ),
]

DEFAULT_WORLD = os.path.join(get_package_share_directory('description_robot'), 'worlds', 'warehouse.sdf')
EMPTY_RTABMAP_PARAMS = os.path.join(
    get_package_share_directory('rtabmap_bringup'), 'config', 'empty_overrides.yaml')


def _resolve_course(value: str) -> str:
    if os.path.isfile(value):
        return os.path.abspath(value)
    if os.sep not in value:
        name = value if value.endswith('.yaml') else value + '.yaml'
        path = os.path.join(get_package_share_directory('course_map'), 'config', 'courses', name)
        if os.path.isfile(path):
            return path
    raise RuntimeError(f'course:={value}: no such file and no course of that name in course_map')


def _course_dir() -> str:
    """A fresh directory for this launch's course files.

    One directory per launch under <tmp>/course_map-<uid>, named after the
    launch's pid. It is removed when the launch shuts down; those of launches
    that ended without that (killed) are removed by the next launch.
    """
    base = os.path.join(tempfile.gettempdir(), f'course_map-{os.getuid()}')
    os.makedirs(base, exist_ok=True)
    for name in os.listdir(base):
        pid = name.split('-', 1)[0]
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            os.kill(int(pid), 0)
        except ProcessLookupError:
            shutil.rmtree(os.path.join(base, name), ignore_errors=True)
        except PermissionError:
            pass
    return tempfile.mkdtemp(prefix=f'{os.getpid()}-', dir=base)


def _start_pose(course_path, files, start_arg):
    """(place name, Gazebo world x, y, yaw) the rover starts at, or None for x, y, yaw."""
    if start_arg == 'none':
        return None
    from course_map.course import load_course

    course = load_course(course_path)
    name = start_arg or course.sim_start
    if not name:
        return None
    if 'lane_map' not in files:
        raise RuntimeError(f'start:={name}: course {course.name} has no places (format 1)')
    import json
    with open(files['lane_map'], encoding='utf-8') as f:
        places = {p['name']: p for p in json.load(f)['places']}
    if name not in places:
        raise RuntimeError(f'start:={name}: no such place in course {course.name} '
                           f'(places: {", ".join(sorted(places))})')
    p = places[name]
    wp = course.sim_world_pose
    wx, wy, wyaw = (wp.x, wp.y, wp.yaw) if wp is not None else (0.0, 0.0, 0.0)
    c, s = math.cos(wyaw), math.sin(wyaw)
    yaw = math.atan2(math.sin(p['yaw'] + wyaw), math.cos(p['yaw'] + wyaw))
    return name, wx + c * p['x'] - s * p['y'], wy + s * p['x'] + c * p['y'], yaw


def _course_start(context, course_path, files):
    """course_start, course_markers, course_pose_file, course_start_sigma and
    course_start_error as course_localizer parameters ({} = as before)."""
    from course_map.course import load_course

    start = LaunchConfiguration('course_start').perform(context).strip() or 'markers'
    pose_file = LaunchConfiguration('course_pose_file').perform(context).strip()
    p = {}
    if LaunchConfiguration('course_markers').perform(context) != 'true':
        p['use_markers'] = False
    mode, _, arg = start.partition(':')

    def numbers(text, n, what):
        try:
            v = [float(x) for x in text.split(',')]
        except ValueError:
            v = []
        if len(v) != n or not all(math.isfinite(x) for x in v):
            raise RuntimeError(f'{what}: expected {n} numbers separated by commas, got {text!r}')
        return v

    if mode == 'place':
        import json
        with open(files['lane_map'], encoding='utf-8') as f:
            places = {q['name']: q for q in json.load(f)['places']}
        if arg not in places:
            raise RuntimeError(f'course_start:={start}: no such place (places: {", ".join(sorted(places))})')
        q = places[arg]
        p.update(start_mode='place', start_place=arg, start_pose=[q['x'], q['y'], math.degrees(q['yaw'])])
    elif mode == 'pose':
        p.update(start_mode='pose', start_pose=numbers(arg, 3, f'course_start:={start}'))
    elif mode in ('remembered', 'auto'):
        p['start_mode'] = mode
        pose_file = pose_file or os.path.join(
            os.path.expanduser('~'), '.ros', 'course_map', f'{load_course(course_path).name}.pose.yaml')
    elif mode != 'markers' or arg:
        raise RuntimeError(f'course_start:={start}: markers, place:<name>, pose:<x>,<y>,<yaw_deg>, '
                           'remembered or auto')
    if pose_file:
        p['pose_file'] = pose_file
    sigma = LaunchConfiguration('course_start_sigma').perform(context).strip()
    if sigma:
        p['start_sigma_xy_m'], p['start_sigma_yaw_deg'] = numbers(sigma, 2, 'course_start_sigma')
    error = LaunchConfiguration('course_start_error').perform(context).strip()
    if error:
        p['test_start_error'] = numbers(error, 3, 'course_start_error')
    return p


def _course_setup(context):
    """course:=... generates the course files and starts the localiser.

    In simulation it also replaces the world in gazebo_args and sets the
    spawn pose from start (place). Without a course it only fills in the
    defaults that mean "off": the empty RTAB-Map stub and the sim odometry as
    before.
    """
    course_arg = LaunchConfiguration('course').perform(context).strip()
    origin = LaunchConfiguration('sim_odom_origin').perform(context)
    latch = origin == 'start' or (origin == 'auto' and bool(course_arg))
    actions = [SetLaunchConfiguration('sim_odom_latch_origin', 'true' if latch else 'false'),
               # Empty = no route server, the free-space planner (a course with
               # lanes sets it below).
               SetLaunchConfiguration('course_route_graph', '')]
    if not course_arg:
        actions.append(SetLaunchConfiguration('course_marker_params_file', EMPTY_RTABMAP_PARAMS))
        return actions

    from course_map.generate import generate, replace_world_arg, split_world_arg

    course_path = _resolve_course(course_arg)
    use_gazebo = LaunchConfiguration('use_gazebo').perform(context) == 'true'
    base_world = None
    if use_gazebo:
        gz_args = LaunchConfiguration('gazebo_args').perform(context)
        tokens, i = split_world_arg(gz_args)
        base_world = tokens[i] if i is not None else DEFAULT_WORLD
        if not os.path.isfile(base_world):
            raise RuntimeError(f'course: the markers need a world file, {base_world!r} is none')
    out_dir = _course_dir()
    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
        function=lambda _ctx: shutil.rmtree(out_dir, ignore_errors=True))])))
    files = generate(course_path, out_dir, base_world, preview=False)
    if use_gazebo:
        actions.append(SetLaunchConfiguration('gazebo_args', replace_world_arg(gz_args, files['world'])))
        start = _start_pose(course_path, files, LaunchConfiguration('start').perform(context).strip())
        if start is not None:
            name, sx, sy, syaw = start
            actions += [SetLaunchConfiguration('x', f'{sx:.4f}'), SetLaunchConfiguration('y', f'{sy:.4f}'),
                        SetLaunchConfiguration('yaw', f'{syaw:.6f}'),
                        LogInfo(msg=f'course: the rover starts at place {name}: Gazebo world '
                                    f'x {sx:.3f} y {sy:.3f} yaw {math.degrees(syaw):.1f} deg')]
    start_params = _course_start(context, course_path, files)
    marker_free = start_params.get('start_mode', 'markers') != 'markers' or 'use_markers' in start_params
    actions.append(SetLaunchConfiguration('course_marker_params_file', EMPTY_RTABMAP_PARAMS
                                          if 'use_markers' in start_params else files['rtabmap_params']))
    if 'route_graph' in files:
        # Nav2 then runs the route server and drives goals along the lanes
        # (nav2_bringup.launch.py route_graph; the user's nav2_bt_xml still wins).
        actions.append(SetLaunchConfiguration('course_route_graph', files['route_graph']))
        actions.append(LogInfo(msg=f'course: Nav2 drives along the lanes, route graph {files["route_graph"]}'))
    actions.append(LogInfo(msg=f'course: {course_path} -> {out_dir} '
                               f'(sim odometry starts at {"zero" if latch else "the world pose"})'))
    if LaunchConfiguration('rtabmap').perform(context) != 'true':
        actions.append(LogInfo(msg='course: rtabmap:=false, so no landmarks: the position stays unknown'))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    localizer_overrides = {'use_sim_time': use_sim_time, **start_params}
    if marker_free:
        actions.append(LogInfo(msg=f'course: start without markers: {start_params}'))

    # Test setting: known marker positions as measured with a tape.
    from course_map.generate import localizer_params, parse_survey_error, survey_error
    from course_map.course import load_course
    survey = parse_survey_error(LaunchConfiguration('course_marker_survey_error').perform(context))
    if survey is not None:
        sigma, seed = survey
        shifted = survey_error(localizer_params(load_course(course_path)), sigma, seed)
        localizer_overrides.update(marker_x=shifted['marker_x'], marker_y=shifted['marker_y'])
        actions.append(LogInfo(msg=f'course: TEST SETTING course_marker_survey_error sigma {sigma} m seed {seed}: '
                                   'course_localizer gets the markers shifted by ' + ', '.join(
                                       f'{mid}: ({dx:+.3f}, {dy:+.3f})' for mid, (dx, dy)
                                       in sorted(shifted['shifts'].items())) + ' m; the world keeps them true'))

    # Lane markings: with painted lines in the course and lane_markings:=true.
    lines = 0
    if 'lane_map' in files:
        import json
        with open(files['lane_map'], encoding='utf-8') as f:
            lines = len(json.load(f).get('lines', []))
    lane_on = LaunchConfiguration('lane_markings').perform(context) == 'true' and lines > 0
    if lane_on:
        depth_camera = LaunchConfiguration('depth_camera').perform(context)
        # The colour camera RTAB-Map uses (see its topics below).
        if use_gazebo:
            image_topic, info_topic = f'/{depth_camera}/image', f'/{depth_camera}/camera_info'
        else:
            image_topic, info_topic = f'{depth_camera}/color/image_raw', f'{depth_camera}/color/camera_info'
        localizer_overrides.update(lane_pose_topic='/lane_marking/pose', base_frame='ackermann/base_link')
        if marker_free:   # search as wide as the uncertainty; frames and ambiguity for the rules
            localizer_overrides.update(lane_status_topic='/lane_marking/status')
        if LaunchConfiguration('course_markers_first_only').perform(context) == 'true':
            localizer_overrides.update(test_ignore_marker_fits_after_first=True)
            actions.append(LogInfo(msg='course: TEST SETTING course_markers_first_only: after the first '
                                       'marker fit only odometry and lines'))
        actions.append(LogInfo(msg=f'course: {lines} painted lines; the lines seen on {image_topic} '
                                   'correct the course position (lane_markings:=false = markers only)'))
        actions.append(Node(
            package='course_map',
            executable='lane_marking_localizer',
            name='lane_marking_localizer',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'image_topic': image_topic,
                         'camera_info_topic': info_topic, 'base_frame': 'ackermann/base_link',
                         'course_frame': load_course(course_path).frame_id,
                         # Gazebo's camera_info has the principal point half a
                         # pixel off the ROS convention (measured: 0.13 deg yaw
                         # and 4 mm of floor error without this).
                         'pixel_offset_px': -0.5 if use_gazebo else 0.0,
                         'course_pose_topic': '/course_localizer/pose' if marker_free else '',
                         'frame_dump_file': LaunchConfiguration('lane_frame_dump').perform(context).strip()}],
        ))
    elif lines > 0 and not marker_free:
        actions.append(LogInfo(msg='course: lane_markings:=false, the course position from the markers alone'))
    if marker_free and not lane_on:
        why = 'lane_markings:=false' if lines > 0 else 'the course has no painted lines'
        if 'use_markers' in start_params:
            actions.append(LogInfo(msg=f'course: start without markers and without lane poses ({why}): the '
                                       'position can never be confirmed (it stays unconfirmed from the start '
                                       'prior and becomes unknown once its uncertainty passes the search window)'))
        else:
            actions.append(LogInfo(msg=f'course: no lane poses ({why}): only a marker fit can confirm the '
                                       'position'))
    actions.append(Node(
        package='course_map',
        executable='course_localizer',
        name='course_localizer',
        output='screen',
        parameters=[files['localizer_params'], localizer_overrides],
    ))
    return actions


def generate_launch_description() -> LaunchDescription:
    use_gazebo = LaunchConfiguration('use_gazebo')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gazebo_args = LaunchConfiguration('gazebo_args')
    robot_name = LaunchConfiguration('robot_name')
    namespace = LaunchConfiguration('namespace')
    x_pos = LaunchConfiguration('x')
    y_pos = LaunchConfiguration('y')
    z_pos = LaunchConfiguration('z')
    yaw_pos = LaunchConfiguration('yaw')
    vision = LaunchConfiguration('vision')
    localization = LaunchConfiguration('localization')
    rtabmap_enable = LaunchConfiguration('rtabmap')
    rtabmap_viz = LaunchConfiguration('rtabmap_viz')
    nav2_enable = LaunchConfiguration('nav2')
    nav2_controller = LaunchConfiguration('nav2_controller')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    nav2_bt_xml = LaunchConfiguration('nav2_bt_xml')
    nav2_through_bt = LaunchConfiguration('nav2_through_poses_bt')
    rviz_config = LaunchConfiguration('rviz_config')
    rviz_enable = LaunchConfiguration('rviz')
    enable_px4_sitl = LaunchConfiguration('enable_px4_sitl')
    px4_mode_type = LaunchConfiguration('px4_mode_type')
    reversible_drive = LaunchConfiguration('reversible_drive')
    depth_camera = LaunchConfiguration('depth_camera')
    hw_enable_t265 = LaunchConfiguration('hw_enable_t265')
    use_vins_odom = LaunchConfiguration('use_vins_odom')
    use_cuvslam_odom = LaunchConfiguration('use_cuvslam_odom')
    use_rgbd_odom = LaunchConfiguration('use_rgbd_odom')
    hw_base_condition = IfCondition(PythonExpression([
        '"true" if "', use_gazebo, '" != "true" and "',
        LaunchConfiguration('hw_base'), '" == "true" else "false"'
    ]))
    hw_cameras_condition = IfCondition(PythonExpression([
        '"true" if "', use_gazebo, '" != "true" and "',
        LaunchConfiguration('hw_cameras'), '" == "true" else "false"'
    ]))

    # The robot_localization EKF that published /odometry/filtered is gone
    # (2026-04), so with no odometry source selected nothing publishes the odom
    # topic or the odom -> base_link TF, and Nav2 never activates. In simulation,
    # fall back to the Gazebo T265 odometry, which Nav2 reads (/t265/odom_base)
    # in any case. Hardware keeps the explicit choice.
    use_t265_odom = PythonExpression([
        '"true" if "', LaunchConfiguration('use_t265_odom'), '" == "true"'
        ' or ("', use_gazebo, '" == "true"'
        ' and "', use_vins_odom, '" != "true"'
        ' and "', use_cuvslam_odom, '" != "true"'
        ' and "', use_rgbd_odom, '" != "true") else "false"'
    ])

    # Canonical odom topic — mirrors the priority logic in rtabmap_slam.launch.py.
    # Downstream readiness gates and VO bridge default use this single expression;
    # switching odom sources only requires changing launch flags, not hardcoded topics.
    odom_ready_topic = PythonExpression([
        '"/cuvslam_odom" if "', use_cuvslam_odom, '" == "true"'
        ' else ("/cuvslam_rgbd_odom" if "', use_rgbd_odom, '" == "true"'
        ' else ("/vins_odom" if "', use_vins_odom, '" == "true"'
        ' else ("/t265/odom_base" if "', use_t265_odom, '" == "true"'
        ' else "/odometry/filtered")))'
    ])

    robot_description_share = get_package_share_directory('description_robot')
    rtabmap_bringup_share = get_package_share_directory('rtabmap_bringup')
    nav2_bringup_share = get_package_share_directory('ackermann_nav2_bringup')
    realsense_bringup_share = get_package_share_directory('realsense_camera_bringup')
    vins_fusion_bringup_share = get_package_share_directory('vins_fusion_bringup')
    cuvslam_bringup_share = get_package_share_directory('cuvslam_bringup')
    xacro_file = os.path.join(
        robot_description_share, 'models', 'ackermann_rover', 'ackermann_rover.urdf'
    )

    enable_t265 = PythonExpression([
        '"true" if "',
        hw_enable_t265,
        '" == "true" or "',
        use_t265_odom,
        '" == "true" or "',
        use_vins_odom,
        '" == "true" or "',
        use_cuvslam_odom,
        '" == "true" else "false"'
    ])
    t265_enable_fisheye = PythonExpression([
        '"true" if "',
        use_vins_odom,
        '" == "true" or "',
        use_cuvslam_odom,
        '" == "true" else "false"'
    ])

    # -----------------------------------------------------------------------
    # Simulation path: Gazebo + bridge provides all sensor topics
    # -----------------------------------------------------------------------
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robot_description_share, 'launch', 'gazebo_bringup.launch.py')
        ),
        condition=IfCondition(use_gazebo),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'gz_args': gazebo_args,
            'robot_name': robot_name,
            'namespace': namespace,
            'x': x_pos,
            'y': y_pos,
            'z': z_pos,
            'yaw': yaw_pos,
            'enable_px4_sitl': enable_px4_sitl,
            'depth_camera': depth_camera,
            'enable_t265': enable_t265,
        }.items()
    )

    # -----------------------------------------------------------------------
    # Hardware path: real cameras + standalone robot_state_publisher
    # -----------------------------------------------------------------------

    # RSP publishes the TF tree (camera mounts, wheel kinematics) from the URDF.
    # In Gazebo mode this is started inside gazebo_bringup; here it runs standalone.
    #
    # In HW mode there are no wheel encoders connected to ROS.
    # cmd_vel_joint_relay derives /joint_states from /cmd_vel using inverse
    # Ackermann kinematics so robot_state_publisher can compute wheel TFs and
    # RViz can animate the URDF. C++ executable (was Python at 50 Hz costing
    # ~50% CPU on Jetson; rewritten in C++ + dropped to 10 Hz cuts ~95% off).
    hw_joint_state_publisher = Node(
        package='robot_bringup',
        executable='cmd_vel_joint_relay',
        output='screen',
        condition=hw_base_condition,
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_ns': robot_name,
            'publish_rate': 10.0,
        }],
    )

    hw_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        condition=hw_base_condition,
        parameters=[{
            'robot_description': Command([
                'xacro', ' ', xacro_file, ' ',
                'ns:=', robot_name, ' ',
                'enable_d435i:=', PythonExpression(['"true" if "', depth_camera, '" == "d435i" else "false"']), ' ',
                'enable_l515:=',  PythonExpression(['"true" if "', depth_camera, '" == "l515"  else "false"']), ' ',
                'enable_t265:=', enable_t265, ' ',
                'enable_rplidar:=',
                PythonExpression(['"true" if "', LaunchConfiguration('lidar'),
                                  '" == "rplidar" else "false"']), ' ',
                'enable_cubepilot:=true',
            ]),
            'use_sim_time': use_sim_time,
        }],
    )

    # Real RealSense cameras (D435i / L515 / T265 selected by hw_enable_* args).
    # The T265 odom_tf_relay is also started automatically when enable_t265:=true.
    # T265 performs a hardware_reset() on startup to clear stale Movidius VPU
    # state from previously killed sessions. D435i/L515 do NOT need hardware
    # reset — they work fine without it and reset actually makes them worse
    # (pipeline starts but on_frame callback never fires). When T265 is enabled,
    # depth cameras are delayed 20s so the T265 finishes its reset cycle first.
    hw_cameras_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(realsense_bringup_share, 'launch', 'realsense_camera.launch.py')
        ),
        condition=hw_cameras_condition,
        launch_arguments={
            'enable_d435i': PythonExpression(['"true" if "', depth_camera, '" == "d435i" else "false"']),
            'enable_l515':  PythonExpression(['"true" if "', depth_camera, '" == "l515"  else "false"']),
            'enable_t265':  enable_t265,
            't265_enable_fisheye': t265_enable_fisheye,
            't265_relay_publish_tf': use_t265_odom,
            # Only T265 needs hardware_reset (Movidius VPU freezes after kill).
            # D435i/L515 work fine without it — reset actually causes no-frame stall.
            't265_enable_hardware_reset': 'true',
            'd435i_enable_hardware_reset': 'false',
            'l515_enable_hardware_reset':  'false',
            # T265 reset + re-enumeration ≈ 13s. 20s delay gives safe margin.
            'd435i_startup_delay_s': PythonExpression(['"20.0" if "', enable_t265, '" == "true" else "0.0"']),
            'l515_startup_delay_s':  PythonExpression(['"20.0" if "', enable_t265, '" == "true" else "0.0"']),
        }.items(),
    )

    vins_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(vins_fusion_bringup_share, 'launch', 'vins_fusion.launch.py')
        ),
        condition=IfCondition(use_vins_odom),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
    )

    cuvslam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(cuvslam_bringup_share, 'launch', 'cuvslam.launch.py')
        ),
        condition=IfCondition(use_cuvslam_odom),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
    )

    cuvslam_rgbd_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(cuvslam_bringup_share, 'launch', 'cuvslam_rgbd.launch.py')
        ),
        condition=IfCondition(use_rgbd_odom),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
    )

    t265_sim_camera_info = Node(
        package='robot_bringup',
        executable='t265_sim_camera_info.py',
        output='screen',
        condition=IfCondition(PythonExpression([
            '"true" if "', use_gazebo, '" == "true" and "', enable_t265, '" == "true" else "false"'
        ])),
        parameters=[{
            'use_sim_time': use_sim_time,
        }],
    )

    sim_t265_odom_relay = Node(
        package='realsense_camera_bringup',
        executable='odom_tf_relay',
        name='sim_t265_odom_relay',
        output='screen',
        condition=IfCondition(PythonExpression([
            '"true" if "', use_gazebo, '" == "true" and "', use_t265_odom, '" == "true" else "false"'
        ])),
        parameters=[{
            'input_topic': '/t265/odom',
            'output_topic': '/t265/odom_base',
            'base_frame': 'ackermann/base_link',
            'output_frame': 'odom',
            'publish_tf': True,
            'use_sim_time': use_sim_time,
            'max_rate_hz': 30.0,
            # sim_odom_origin (set in _course_setup): start at zero like the real T265.
            'latch_origin_for_base_frame_input': LaunchConfiguration('sim_odom_latch_origin'),
            # TEST SETTING (empty = off): drift like a VIO, see the argument.
            'sim_odom_drift': LaunchConfiguration('sim_odom_drift'),
        }],
    )

    # -----------------------------------------------------------------------
    # RTAB-Map — topic names derived from depth_camera in both modes.
    #
    # Sim:  /{depth_camera}/image, /{depth_camera}/camera_info,
    #       /{depth_camera}/depth_image, /{depth_camera}/imu/raw
    # HW:   {depth_camera}/color/image_raw, {depth_camera}/color/camera_info,
    #       {depth_camera}/aligned_depth_to_color/image_raw, {depth_camera}/imu
    # -----------------------------------------------------------------------
    # NOTE: px4_bridge is NOT launched here; start it separately after XRCE-DDS:
    #   ros2 launch px4_bringup px4_bringup.launch.py mode_type:=speed_steering

    # /scan's frame (scan_frame argument): the level body frame of the camera that took the depth
    # image. Simulation: the Gazebo depth sensor stamps <depth_camera>_depth_optical_frame (URDF
    # optical_frame_id), parent <depth_camera>_depth_frame. Rover: realsense_camera_node stamps
    # the depth aligned to colour <camera_name>_color_optical_frame (camera_name = depth_camera,
    # as the topics above assume), parent <depth_camera>_color_frame in the URDF.
    scan_frame = PythonExpression([
        '("', depth_camera, '_depth_frame" if "', use_gazebo, '" == "true" else "',
        depth_camera, '_color_frame") if "', LaunchConfiguration('scan_frame'), '" == "auto" else "',
        LaunchConfiguration('scan_frame'), '"'
    ])

    rtabmap_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rtabmap_bringup_share, 'launch', 'rtabmap_slam.launch.py')
        ),
        condition=IfCondition(rtabmap_enable),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'vision': vision,
            'localization': localization,
            'delete_db_on_start': LaunchConfiguration('delete_db_on_start'),
            'rtabmap_viz': rtabmap_viz,
            'use_t265_odom': use_t265_odom,
            'use_vins_odom': use_vins_odom,
            'use_cuvslam_odom': use_cuvslam_odom,
            'use_rgbd_odom': use_rgbd_odom,
            'rgb_image_topic': PythonExpression([
                '"', depth_camera, '/color/image_raw"'
                ' if "', use_gazebo, '" == "false"'
                ' else "/', depth_camera, '/image"'
            ]),
            'rgb_camera_info_topic': PythonExpression([
                '"', depth_camera, '/color/camera_info"'
                ' if "', use_gazebo, '" == "false"'
                ' else "/', depth_camera, '/camera_info"'
            ]),
            'depth_image_topic': PythonExpression([
                '"', depth_camera, '/aligned_depth_to_color/image_raw"'
                ' if "', use_gazebo, '" == "false"'
                ' else "/', depth_camera, '/depth_image"'
            ]),
            'depth_camera_info_topic': PythonExpression([
                '"', depth_camera, '/aligned_depth_to_color/camera_info"'
                ' if "', use_gazebo, '" == "false"'
                ' else "/', depth_camera, '/camera_info"'
            ]),
            'imu_raw_topic': PythonExpression([
                '"', depth_camera, '/imu"'
                ' if "', use_gazebo, '" == "false"'
                ' else "/', depth_camera, '/imu/raw"'
            ]),
            'scan_frame':                  scan_frame,
            'rtabmap_vis_estimation_type': LaunchConfiguration('rtabmap_vis_estimation_type'),
            'rtabmap_vis_max_depth':       LaunchConfiguration('rtabmap_vis_max_depth'),
            'rtabmap_vis_min_inliers':     LaunchConfiguration('rtabmap_vis_min_inliers'),
            'rtabmap_kp_detector_strategy': LaunchConfiguration('rtabmap_kp_detector_strategy'),
            'jetson_profile':              LaunchConfiguration('jetson_profile'),
            # Empty stub without a course (set in _course_setup).
            'marker_params_file':          LaunchConfiguration('course_marker_params_file'),
        }.items()
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'nav2_bringup.launch.py')
        ),
        condition=IfCondition(nav2_enable),
        launch_arguments={
            'controller': nav2_controller,
            'params_file': nav2_params_file,
            'bt_xml': nav2_bt_xml,
            'navigate_through_poses_bt': nav2_through_bt,
            'route_graph': LaunchConfiguration('course_route_graph'),
            'reversible_drive': reversible_drive,
            'use_sim_time': use_sim_time,
            'lane_controller': LaunchConfiguration('lane_controller'),
            'speed_params': LaunchConfiguration('nav2_speed_params'),
            'lane_borrow': LaunchConfiguration('lane_borrow'),
            'drive_mode': LaunchConfiguration('drive_mode'),
        }.items()
    )

    from launch.actions import TimerAction, ExecuteProcess
    from launch.event_handlers import OnProcessExit

    # Only run the wait routine if Nav2 is requested
    wait_for_rtabmap = ExecuteProcess(
        condition=IfCondition(nav2_enable),
        cmd=[
            'bash', '-c',
            'ODOM_TOPIC="$1"; '
            'if [ "$0" == "true" ]; then '
            '  echo "Waiting for RTAB-Map topics and odometry ($ODOM_TOPIC)..."; '
            '  timeout 60 bash -lc "until ros2 topic list | grep -qx /rtabmap/info; do sleep 1; done" || true; '
            '  timeout 60 ros2 topic echo --once "$ODOM_TOPIC" nav_msgs/msg/Odometry > /dev/null || true; '
            '  sleep 3; '
            'else '
            '  echo "Waiting for odometry ($ODOM_TOPIC)..."; '
            '  timeout 60 ros2 topic echo --once "$ODOM_TOPIC" nav_msgs/msg/Odometry > /dev/null || true; '
            '  sleep 3; '
            'fi',
            LaunchConfiguration('rtabmap'),
            odom_ready_topic,
        ],
        output='screen'
    )

    nav2_delayed = RegisterEventHandler(
        condition=IfCondition(nav2_enable),
        event_handler=OnProcessExit(
            target_action=wait_for_rtabmap,
            on_exit=[LogInfo(msg="Spawning Nav2 Stack..."), nav2_launch]
        )
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz_enable),
    )

    from launch.actions import TimerAction
    rviz_delayed = TimerAction(
        period=5.0,
        actions=[rviz_node]
    )

    # --- Rover Monitor (optional) ---
    rover_monitor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rover_monitor'),
                'launch',
                'monitor.launch.py'
            )
        ),
        launch_arguments={'use_sim_time': use_sim_time,
                          'reversible_drive': reversible_drive,
                          'drive_mode': LaunchConfiguration('drive_mode')}.items(),
        condition=IfCondition(LaunchConfiguration('rover_monitor')),
    )

    ld = LaunchDescription(ARGUMENTS)
    # Course map first: it may replace the world in gazebo_args.
    ld.add_action(OpaqueFunction(function=_course_setup))
    # Simulation
    ld.add_action(gazebo_launch)
    # Hardware (mutually exclusive with Gazebo)
    ld.add_action(hw_joint_state_publisher)
    ld.add_action(hw_robot_state_publisher)
    ld.add_action(hw_cameras_launch)
    # Common
    ld.add_action(t265_sim_camera_info)
    ld.add_action(sim_t265_odom_relay)
    ld.add_action(vins_launch)
    ld.add_action(cuvslam_launch)
    ld.add_action(cuvslam_rgbd_launch)
    ld.add_action(LogInfo(condition=IfCondition(rtabmap_enable),
                          msg=['rtabmap: /scan from the depth image labelled with frame ', scan_frame]))
    ld.add_action(rtabmap_launch)
    ld.add_action(wait_for_rtabmap)
    ld.add_action(nav2_delayed)
    ld.add_action(rviz_delayed)
    ld.add_action(rover_monitor_launch)

    return ld
