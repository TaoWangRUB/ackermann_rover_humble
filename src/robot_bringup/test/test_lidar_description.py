"""The optional lidar in the robot description of the hardware path (lidar:=none|rplidar).

lidar:=none, the default and what rover-base.service gives where ROVER_LIDAR is not set, must
leave the description exactly as before the argument existed (enable_rplidar:=false). With
lidar:=rplidar it gains the frame rplidar_link on ackermann/base_link and nothing else. xacro
is run as robot_state_publisher would get it; no node is started.
"""

import importlib.util
import os
import subprocess
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, RegisterEventHandler, TimerAction
from launch.substitutions import Command
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
LAUNCH_FILE = os.path.join(TEST_DIR, '..', 'launch', 'robot_bringup.launch.py')
BASE_UNIT = os.path.join(TEST_DIR, '..', '..', '..', 'scripts', 'systemd', 'units',
                         'rover-base.service.in')
# What rover-base.service gives robot_bringup (the hardware path).
BASE_ARGUMENTS = {
    'use_gazebo': 'false', 'use_sim_time': 'false', 'depth_camera': 'd435i',
    'hw_enable_t265': 'true', 'use_t265_odom': 'true', 'hw_cameras': 'false',
    'rtabmap': 'false', 'nav2': 'false', 'rviz': 'false',
}


def describe():
    spec = importlib.util.spec_from_file_location('robot_bringup_launch_lidar', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def walk(entities):
    for entity in entities:
        yield entity
        if isinstance(entity, GroupAction):
            yield from walk(entity.get_sub_entities())
        elif isinstance(entity, TimerAction):
            yield from walk(entity.actions)
        elif isinstance(entity, RegisterEventHandler):
            yield from walk(entity.event_handler.describe()[1])


def xacro_command(arguments):
    """The xacro command line robot_bringup gives the hardware robot_state_publisher."""
    description = describe()
    context = LaunchContext()
    for action in walk(description.entities):
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(
                context, action.default_value)
    context.launch_configurations.update(BASE_ARGUMENTS)
    context.launch_configurations.update(arguments)
    found = []
    for action in walk(description.entities):
        if not isinstance(action, Node):
            continue
        if perform_substitutions(context, normalize_to_list_of_substitutions(
                action.node_executable)) != 'robot_state_publisher':
            continue
        for params in action._Node__parameters:
            if not isinstance(params, dict):
                continue
            for key, value in params.items():
                key_text = perform_substitutions(context, normalize_to_list_of_substitutions(key))
                # Node keeps each value as a tuple of substitutions.
                values = value if isinstance(value, (list, tuple)) else (value,)
                if key_text == 'robot_description' and len(values) == 1 \
                        and isinstance(values[0], Command):
                    found.append(perform_substitutions(context, values[0].command))
    assert len(found) == 1, f'expected the one hardware robot_state_publisher, found {found}'
    return found[0]


def run_xacro(command):
    return subprocess.run(command.split(), check=True, stdout=subprocess.PIPE,
                          universal_newlines=True, timeout=60).stdout


def canonical(root):
    """The XML text of an element tree without the whitespace between elements."""
    for element in root.iter():
        if element.text is not None and not element.text.strip():
            element.text = None
        if element.tail is not None and not element.tail.strip():
            element.tail = None
    return ET.tostring(root, encoding='unicode')


def without_lidar(urdf):
    """The description with rplidar_link and its joint taken out."""
    root = ET.fromstring(urdf)
    for element in list(root):
        if element.tag == 'link' and element.get('name') == 'rplidar_link':
            root.remove(element)
        elif element.tag == 'joint' and element.find('child') is not None \
                and element.find('child').get('link') == 'rplidar_link':
            root.remove(element)
        elif element.tag == 'gazebo' and element.get('reference', '').startswith('rplidar_'):
            root.remove(element)
    return canonical(root)


def test_lidar_none_is_the_command_of_before():
    command = xacro_command({})
    assert command == xacro_command({'lidar': 'none'})
    # Before the argument the command ended with the literal 'enable_rplidar:=false '.
    assert command.endswith(' enable_t265:=true enable_rplidar:=false enable_cubepilot:=true')


def test_lidar_rplidar_switches_the_lidar_on():
    command = xacro_command({'lidar': 'rplidar'})
    assert command == xacro_command({}).replace('enable_rplidar:=false', 'enable_rplidar:=true')


def test_the_description_gains_rplidar_link_and_nothing_else():
    off = run_xacro(xacro_command({}))
    on = run_xacro(xacro_command({'lidar': 'rplidar'}))
    assert 'rplidar_link' not in off
    root = ET.fromstring(on)
    joints = [j for j in root.findall('joint')
              if j.find('child') is not None and j.find('child').get('link') == 'rplidar_link']
    assert len(joints) == 1
    assert joints[0].get('type') == 'fixed'
    assert joints[0].find('parent').get('link') == 'ackermann/base_link'
    assert [link.get('name') for link in root.findall('link')].count('rplidar_link') == 1
    assert without_lidar(on) == canonical(ET.fromstring(off))
    assert canonical(ET.fromstring(on)) != canonical(ET.fromstring(off))


def test_rover_base_unit_passes_the_setting_with_off_as_its_default():
    if not os.path.isfile(BASE_UNIT):
        return   # built outside the repository: nothing to check
    with open(BASE_UNIT) as f:
        text = f.read()
    assert 'lidar:=${ROVER_LIDAR}' in text
    assert 'Environment=ROVER_LIDAR=none' in text
    assert 'EnvironmentFile=-/etc/default/rover-stack' in text
