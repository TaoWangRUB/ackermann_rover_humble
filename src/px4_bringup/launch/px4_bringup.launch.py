import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# auto_activate goes to one rover mode only: two modes that both select
# themselves would compete for PX4, and which one wins would be a matter of
# timing. The first launched mode of this list gets it.
AUTO_ACTIVATE_ORDER = ['manual', 'speed_steering', 'speed_attitude', 'speed_rate']


def auto_activate_expression(mode_name):
    # 'True' for the one launched rover mode that selects itself, else 'False'.
    return PythonExpression([
        "'", LaunchConfiguration('auto_activate'), "' == 'true' and '",
        mode_name, "' == next((m for m in ", str(AUTO_ACTIVATE_ORDER),
        " if '", LaunchConfiguration('mode_type'), "' == 'all' or m in '",
        LaunchConfiguration('mode_type'), "'.replace(' ', '').split(',')), '')",
    ])


def generate_launch_description():
    pkg_px4_bringup = get_package_share_directory('px4_bringup')
    config_file = os.path.join(pkg_px4_bringup, 'config', 'px4_bridge.yaml')

    # ── ESC type ──────────────────────────────────────────────────────────
    reversible_drive_arg = DeclareLaunchArgument(
        'reversible_drive',
        default_value='false',
        choices=['true', 'false'],
        description=(
            'Bidirectional ESC: true = throttle [-1,1], false = throttle [0,1]'
        ),
    )

    # ── Drive calibration ─────────────────────────────────────────────────
    drive_calibration_arg = DeclareLaunchArgument(
        'drive_calibration',
        default_value='',
        description=(
            'Parameter file loaded for rover_manual_mode after px4_bridge.yaml: the speed at '
            'full throttle and the throttle limits of another drive. Empty (default) = none, '
            "the real rover's values. The simulator session gives "
            'config/sim_drive_calibration.yaml'
        ),
    )

    # ── Mode selection ────────────────────────────────────────────────────
    enable_mode_node_arg = DeclareLaunchArgument(
        'enable_mode_node',
        default_value='true',
        description='Launch the PX4 custom mode node (set false for VO-bridge-only use)'
    )

    mode_type_arg = DeclareLaunchArgument(
        'mode_type',
        default_value='all',
        description=(
            "Which rover mode node(s) to launch. 'all' starts all four "
            '(speed_steering, speed_attitude, speed_rate, manual). Naming a '
            'specific mode (speed_steering, speed_attitude, speed_rate, '
            'manual) launches just that one. A comma-separated subset like '
            '"manual,speed_rate" launches only those rover modes — useful '
            'when the UART link '
            'cannot sustain the 4-way arming-check burst (see '
            'Auterion/px4-ros2-interface-lib#165). Set to "trajectory" to '
            'enable the offboard-trajectory node instead of rover modes.'
        ),
    )

    # ── Automatic drive mode ──────────────────────────────────────────────
    auto_activate_arg = DeclareLaunchArgument(
        'auto_activate',
        default_value='false',
        choices=['true', 'false'],
        description=(
            'true = the rover mode selects itself in PX4 while PX4 is disarmed '
            'and in Hold, so nobody has to activate it. It never arms. When '
            'several rover modes are launched only one of them does: manual '
            'if it is launched, else the first of speed_steering, '
            'speed_attitude, speed_rate.'
        ),
    )

    # ── VO bridge ─────────────────────────────────────────────────────────
    enable_vo_arg = DeclareLaunchArgument(
        'enable_vo_bridge',
        default_value='false',
        description='Launch the PX4 visual odometry bridge to feed VO into PX4 EKF2'
    )

    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        # T265 odometry: the default source in simulation and on the rover.
        # The EKF behind /odometry/filtered was removed in 2026-04.
        default_value='/t265/odom_base',
        description='Odometry topic for the VO bridge (ENU/FLU nav_msgs/Odometry)'
    )

    odom_frame_arg = DeclareLaunchArgument(
        'odom_frame',
        default_value='odom',
        description='TF frame for the odom reference (world ENU)'
    )

    base_frame_arg = DeclareLaunchArgument(
        'base_frame',
        default_value='cubepilot_link',
        description='TF frame for the IMU/flight controller (body FLU)'
    )

    # ── Odometry transport selection ──────────────────────────────────────
    odom_transport_arg = DeclareLaunchArgument(
        'odometry_transport',
        default_value='xrce',
        description="Transport for sending odometry to PX4: 'xrce' or 'mavlink'"
    )

    mav_device_arg = DeclareLaunchArgument(
        'mavlink_device',
        default_value='/dev/ttyACM0',
        description='MAVLink serial device for MAVLink bridge (mavlink transport)'
    )

    mav_baud_arg = DeclareLaunchArgument(
        'mavlink_baud',
        default_value='57600',
        description='Baud rate for MAVLink bridge'
    )

    mav_rate_arg = DeclareLaunchArgument(
        'mavlink_rate',
        default_value='20',
        description='Publish rate (Hz) for MAVLink bridge'
    )

    # ── Vehicle odometry bridge ───────────────────────────────────────────
    enable_vehicle_odometry_arg = DeclareLaunchArgument(
        'enable_vehicle_odometry',
        default_value='true',
        description=(
            'Launch the PX4 vehicle odometry bridge to convert '
            '/fmu/out/vehicle_odometry → /px4_vehicle_odom'
        ),
    )

    vehicle_odom_frame_arg = DeclareLaunchArgument(
        'vehicle_odom_frame',
        default_value='vehicle_odom',
        description='frame_id for the published vehicle odometry (ENU world-fixed)'
    )

    vehicle_odom_child_frame_arg = DeclareLaunchArgument(
        'vehicle_odom_child_frame',
        default_value='cubepilot_link',
        description=(
            'child_frame_id for the published vehicle odometry '
            '(matches URDF cubepilot_link)'
        ),
    )

    # ── VO bridge: XRCE transport ─────────────────────────────────────────
    vo_xrce_node = Node(
        package='px4_bringup',
        executable='px4_vision_odom_node',
        name='px4_vision_odom',
        output='screen',
        parameters=[{
            'odom_topic': LaunchConfiguration('odom_topic'),
            'odom_frame': LaunchConfiguration('odom_frame'),
            'base_frame': LaunchConfiguration('base_frame'),
        }],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('enable_vo_bridge'), "' == 'true'",
            " and '", LaunchConfiguration('odometry_transport'), "' == 'xrce'",
        ])),
    )

    # ── VO bridge: MAVLink transport ──────────────────────────────────────
    vo_mavlink_node = Node(
        package='px4_bringup',
        executable='px4_mavlink_vpe.py',
        name='px4_mavlink_vpe',
        output='screen',
        arguments=['--topic', LaunchConfiguration('odom_topic')],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('enable_vo_bridge'), "' == 'true'",
            " and '", LaunchConfiguration('odometry_transport'), "' == 'mavlink'",
        ])),
    )

    # ── Vehicle odometry bridge ───────────────────────────────────────────
    vehicle_odom_node = Node(
        package='px4_bringup',
        executable='px4_vehicle_odometry_node',
        name='px4_vehicle_odometry',
        output='screen',
        parameters=[{
            'frame_id':       LaunchConfiguration('vehicle_odom_frame'),
            'child_frame_id': LaunchConfiguration('vehicle_odom_child_frame'),
        }],
        condition=IfCondition(LaunchConfiguration('enable_vehicle_odometry')),
    )

    # ── Mode nodes (C++ custom modes via px4_ros2_interface_lib) ─────────
    trajectory_node = Node(
        package='px4_bringup',
        executable='offboard_trajectory_mode',
        name='offboard_trajectory_mode',
        output='screen',
        parameters=[config_file],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('enable_mode_node'), "' == 'true'",
            " and '", LaunchConfiguration('mode_type'), "' == 'trajectory'",
        ])),
    )

    # Each rover mode runs only when mode_type is 'all' or contains its name in
    # a comma-separated subset. Launching fewer modes avoids the simultaneous
    # arming-check-reply burst
    # that overflows narrow UART links (see issue #165 referenced above).
    def rover_mode_condition(mode_name):
        return IfCondition(PythonExpression([
            "'", LaunchConfiguration('enable_mode_node'), "' == 'true' and (",
            "'", LaunchConfiguration('mode_type'), "' == 'all' or '",
            mode_name, "' in '", LaunchConfiguration('mode_type'),
            "'.replace(' ', '').split(','))",
        ]))

    def auto_activate_param(mode_name):
        return {'auto_activate': ParameterValue(
            auto_activate_expression(mode_name), value_type=bool)}

    speed_steering_node = Node(
        package='px4_bringup',
        executable='rover_speed_steering_mode',
        name='rover_speed_steering_mode',
        output='screen',
        parameters=[config_file, auto_activate_param('speed_steering')],
        condition=rover_mode_condition('speed_steering'),
    )

    speed_attitude_node = Node(
        package='px4_bringup',
        executable='rover_speed_attitude_mode',
        name='rover_speed_attitude_mode',
        output='screen',
        parameters=[config_file, auto_activate_param('speed_attitude')],
        condition=rover_mode_condition('speed_attitude'),
    )

    speed_rate_node = Node(
        package='px4_bringup',
        executable='rover_speed_rate_mode',
        name='rover_speed_rate_mode',
        output='screen',
        parameters=[config_file, auto_activate_param('speed_rate')],
        condition=rover_mode_condition('speed_rate'),
    )

    # Without a drive_calibration file the node gets px4_bridge.yaml a second time, which
    # changes nothing: a parameter list cannot leave an entry out.
    drive_calibration_file = PythonExpression([
        "'", LaunchConfiguration('drive_calibration'), "'.strip() or '", config_file, "'"])

    manual_node = Node(
        package='px4_bringup',
        executable='rover_manual_mode',
        name='rover_manual_mode',
        output='screen',
        parameters=[
            config_file,
            drive_calibration_file,
            {'bidirectional_esc': ParameterValue(
                LaunchConfiguration('reversible_drive'), value_type=bool)},
            auto_activate_param('manual'),
        ],
        condition=rover_mode_condition('manual'),
    )

    return LaunchDescription([
        reversible_drive_arg,
        drive_calibration_arg,
        enable_mode_node_arg,
        mode_type_arg,
        auto_activate_arg,
        enable_vo_arg,
        odom_topic_arg,
        odom_frame_arg,
        base_frame_arg,
        odom_transport_arg,
        mav_device_arg,
        mav_baud_arg,
        mav_rate_arg,
        enable_vehicle_odometry_arg,
        vehicle_odom_frame_arg,
        vehicle_odom_child_frame_arg,
        LogInfo(msg='Launching PX4 bringup (mode + VO bridge)...'),
        LogInfo(
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('drive_calibration'), "'.strip() != ''"])),
            msg=['rover_manual_mode drive calibration: ',
                 LaunchConfiguration('drive_calibration')]),
        vo_xrce_node,
        vo_mavlink_node,
        vehicle_odom_node,
        trajectory_node,
        speed_steering_node,
        speed_attitude_node,
        speed_rate_node,
        manual_node,
    ])
