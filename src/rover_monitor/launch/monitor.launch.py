import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


# The drive's reversible_drive (px4_bringup: RoverManual's bidirectional_esc).
# Every deployment runs the reversible drive (rover units, simulator session,
# Jetson session); test_ego_command_params.py checks they agree.
REVERSIBLE_DRIVE_DEFAULT = 'true'


def ego_command_overrides(reversible_drive):
    """ego_probe parameters that follow the launch: the drive mirrors the
    steering while reversing exactly when it is reversible. Anything but a
    clear "true" or "false" is refused, as px4_bringup does."""
    text = str(reversible_drive).strip().lower()
    if text not in ('true', 'false'):
        raise RuntimeError(
            "monitor.launch: reversible_drive:='{}' is neither true nor false".format(
                reversible_drive))
    return {'ego.cmd_mirror_when_reversing': text == 'true'}


# The drive modes (px4_bringup mode_type) the monitor knows: the PX4 mode name whose
# /px4_modes/drive_mode_status the readiness verdict follows, and whether /cmd_vel's angular.z
# is a steering command (RoverManual) or a yaw rate (PX4's Rover Speed Rate). manual is what the
# rover boots; the simulator session runs speed_rate.
DRIVE_MODES = {
    'manual': {'name': 'RoverManual', 'angular_is_steering': True},
    'speed_rate': {'name': 'Rover Speed Rate', 'angular_is_steering': False},
}
DRIVE_MODE_DEFAULT = 'manual'


def drive_mode_overrides(drive_mode):
    """Readiness and ego_probe parameters for the drive mode px4_bringup runs. Anything but a
    known mode is refused: a wrong name would leave the verdict without a drive mode."""
    text = str(drive_mode).strip().lower()
    if text not in DRIVE_MODES:
        raise RuntimeError(
            "monitor.launch: drive_mode:='{}' is not one of {}".format(
                drive_mode, ', '.join(DRIVE_MODES)))
    mode = DRIVE_MODES[text]
    return ({'readiness.drive_mode_name': mode['name']},
            {'ego.cmd_angular_is_steering': mode['angular_is_steering']})


def _build_container(context):
    """Build the composable container with resolved depth_camera prefix."""
    pkg_dir = get_package_share_directory('rover_monitor')
    config_file = os.path.join(pkg_dir, 'config', 'rover_monitor.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_telemetry = LaunchConfiguration('enable_telemetry')
    publisher_config_file = LaunchConfiguration('publisher_config_file')
    broker_host = LaunchConfiguration('broker_host').perform(context)

    depth_camera = LaunchConfiguration('depth_camera').perform(context)
    tracking_camera = LaunchConfiguration('tracking_camera').perform(context)
    tracking_expect_stream = LaunchConfiguration('tracking_expect_stream').perform(context)
    use_gazebo = LaunchConfiguration('use_gazebo').perform(context).lower() == 'true'

    # ros2 launch rejects an empty value ("tracking_camera:="), so 'none'
    # also disables the tracking probe.
    if tracking_camera.lower() == 'none':
        tracking_camera = ''

    # Bench mode turns the rover-side arming blockers (no drive battery, dark
    # room) into warnings. Anything but a clear "true" leaves it off, so a
    # typing mistake in the settings file cannot switch the blockers off.
    bench_mode_text = LaunchConfiguration('bench_mode').perform(context).strip().lower()
    bench_mode = bench_mode_text == 'true'
    notices = []
    if bench_mode_text not in ('true', 'false'):
        notices.append(LogInfo(
            msg="[monitor.launch] bench_mode:='{}' is neither true nor false: "
                "bench mode stays off".format(bench_mode_text)))
    elif bench_mode:
        notices.append(LogInfo(
            msg='[monitor.launch] BENCH MODE: a missing drive battery and a dark '
                'room do not block arming'))

    # The drive mode: which mode's status the verdict follows, what angular.z means.
    mode_readiness, mode_ego = drive_mode_overrides(
        LaunchConfiguration('drive_mode').perform(context))

    # The readiness verdict has to know which camera is which.
    readiness_overrides = {
        'readiness.bench_mode': bench_mode,
        'readiness.depth_camera_id': depth_camera,
        'readiness.tracking_camera_id': tracking_camera,
        **mode_readiness,
    }

    if use_gazebo:
        # Gazebo bridge names (description_robot/config/gz_ros_bridge.yaml),
        # the same ones robot_bringup feeds to RTAB-Map in simulation.
        cam_topic_overrides = {
            'probes.cam.camera_id': depth_camera,
            'probes.cam.color_topic': '/{}/image'.format(depth_camera),
            'probes.cam.depth_topic': '/{}/depth_image'.format(depth_camera),
            'probes.cam.imu_topic': '/{}/imu/raw'.format(depth_camera),
        }
    else:
        cam_topic_overrides = {
            'probes.cam.camera_id': depth_camera,
            'probes.cam.color_topic': '/{}/color/image_raw'.format(depth_camera),
            'probes.cam.depth_topic': '/{}/depth/image_rect_raw'.format(depth_camera),
            'probes.cam.imu_topic': '/{}/imu'.format(depth_camera),
        }

    tracking_topic_overrides = {
        'probes.cam.camera_id': tracking_camera,
        'probes.cam.color_topic': '/{}/fisheye1/image_raw'.format(tracking_camera),
        'probes.cam.depth_topic': '',
        'probes.cam.imu_topic': '/{}/imu'.format(tracking_camera),
        'probes.cam.odom_topic': '/{}/odom'.format(tracking_camera),
        'probes.cam.stream_required': tracking_expect_stream.lower() == 'true',
    }

    ego_overrides = dict(ego_command_overrides(
        LaunchConfiguration('reversible_drive').perform(context)), **mode_ego)

    telemetry_overrides = [{'use_sim_time': use_sim_time}]
    if broker_host:
        telemetry_overrides.append({'publisher.broker_host': broker_host})

    composable_nodes = [
        ComposableNode(
            package='rover_monitor',
            plugin='rover_monitor::CamProbe',
            name='cam_probe_depth',
            parameters=[
                config_file,
                {'use_sim_time': use_sim_time},
                cam_topic_overrides,
            ],
            extra_arguments=[
                {'use_intra_process_comms': True},
            ],
        ),
    ]

    if tracking_camera:
        composable_nodes.append(
            ComposableNode(
                package='rover_monitor',
                plugin='rover_monitor::CamProbe',
                name='cam_probe_tracking',
                parameters=[
                    config_file,
                    {'use_sim_time': use_sim_time},
                    tracking_topic_overrides,
                ],
                extra_arguments=[
                    {'use_intra_process_comms': True},
                ],
            ),
        )

    composable_nodes.extend([
        ComposableNode(
            package='rover_monitor',
            plugin='rover_monitor::Px4Probe',
            name='px4_probe',
            parameters=[
                config_file,
                {'use_sim_time': use_sim_time},
            ],
            extra_arguments=[
                {'use_intra_process_comms': True},
            ],
        ),
        ComposableNode(
            package='rover_monitor',
            plugin='rover_monitor::JetsonProbe',
            name='jetson_probe',
            parameters=[
                config_file,
                {'use_sim_time': use_sim_time},
            ],
            extra_arguments=[
                {'use_intra_process_comms': True},
            ],
        ),
        ComposableNode(
            package='rover_monitor',
            plugin='rover_monitor::Aggregator',
            name='monitor_aggregator',
            parameters=[
                config_file,
                {'use_sim_time': use_sim_time},
                readiness_overrides,
            ],
            extra_arguments=[
                {'use_intra_process_comms': True},
            ],
        ),
        # The ego view (rover/health/ego): only the telemetry publisher sends
        # it anywhere, so it runs with it.
        ComposableNode(
            package='rover_monitor',
            plugin='rover_monitor::EgoProbe',
            name='ego_probe',
            parameters=[
                config_file,
                {'use_sim_time': use_sim_time},
                ego_overrides,
            ],
            extra_arguments=[
                {'use_intra_process_comms': True},
            ],
            condition=IfCondition(enable_telemetry),
        ),
        ComposableNode(
            package='rover_monitor',
            plugin='rover_monitor::TelemetryPublisher',
            name='telemetry_publisher',
            parameters=[
                config_file,
                publisher_config_file,
                *telemetry_overrides,
            ],
            extra_arguments=[
                {'use_intra_process_comms': True},
            ],
            condition=IfCondition(enable_telemetry),
        ),
    ])

    return notices + [ComposableNodeContainer(
        name='monitor_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=composable_nodes,
        output='screen',
    )]


def generate_launch_description():
    pkg_dir = get_package_share_directory('rover_monitor')
    default_publisher_config = os.path.join(pkg_dir, 'config', 'publisher.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'),
        DeclareLaunchArgument(
            'enable_telemetry',
            default_value='true',
            description='Load TelemetryPublisher component (requires reachable MQTT broker)'),
        DeclareLaunchArgument(
            'publisher_config_file',
            default_value=default_publisher_config,
            description='TelemetryPublisher YAML config path'),
        DeclareLaunchArgument(
            'broker_host',
            default_value='',
            description='Optional MQTT broker host override for TelemetryPublisher'),
        DeclareLaunchArgument(
            'depth_camera',
            default_value='d435i',
            description='Depth camera name — sets cam topic prefix (d435i, l515)'),
        DeclareLaunchArgument(
            'tracking_camera',
            default_value='t265',
            description='Tracking camera name — sets cam topic prefix (t265). '
                        '"none" (or empty) disables the tracking probe.'),
        DeclareLaunchArgument(
            'tracking_expect_stream',
            default_value='false',
            description='Whether the tracking camera is expected to publish fisheye image frames.'),
        DeclareLaunchArgument(
            'use_gazebo',
            default_value='false',
            description='Probe the Gazebo bridge topic names for the depth camera '
                        '(/<cam>/image, /<cam>/depth_image, /<cam>/imu/raw).'),
        DeclareLaunchArgument(
            'bench_mode',
            default_value='false',
            description='Bench work: a missing drive battery and a dark room warn '
                        'instead of blocking arming (readiness.bench_mode). '
                        "PX4's own checks still apply."),
        DeclareLaunchArgument(
            'reversible_drive',
            default_value=REVERSIBLE_DRIVE_DEFAULT,
            choices=['true', 'false'],
            description='The drive is reversible (px4_bringup reversible_drive): the ego '
                        "view mirrors the command's steering while reversing, as "
                        'RoverManual does. Give the same value as to px4_bringup.'),
        DeclareLaunchArgument(
            'drive_mode',
            default_value=DRIVE_MODE_DEFAULT,
            choices=list(DRIVE_MODES),
            description='The drive mode px4_bringup runs (its mode_type): manual (default, '
                        "RoverManual, the rover's) or speed_rate (PX4 Rover Speed Rate, the "
                        'simulator session). The readiness verdict follows that mode\'s status; '
                        "the ego view reads /cmd_vel's angular.z as a steering command (manual) "
                        'or a yaw rate (speed_rate).'),
        OpaqueFunction(function=_build_container),
    ])
