# Copyright 2026, Tao Wang. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""The parameters rover_manual_mode gets from px4_bringup.launch.py. Nothing is started."""

# With and without a drive_calibration file: the files the node would load are read back in
# order, a later one winning.

import importlib.util
import os

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import yaml

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
LAUNCH_FILE = os.path.join(TEST_DIR, '..', 'launch', 'px4_bringup.launch.py')
SIM_CALIBRATION = os.path.join(TEST_DIR, '..', 'config', 'sim_drive_calibration.yaml')


def describe():
    spec = importlib.util.spec_from_file_location('px4_bringup_launch_calibration', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def flatten(prefix, value, out):
    if isinstance(value, dict):
        for key, sub in value.items():
            flatten(f'{prefix}.{key}' if prefix else key, sub, out)
    else:
        out[prefix] = value


def manual_mode(arguments):
    """Return (parameter files in load order, merged parameters) of rover_manual_mode."""
    description = describe()
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(
                context, action.default_value)
    context.launch_configurations.update(arguments)
    for action in description.entities:
        # No public getter for the executable and parameters of a Node that has not run (as in
        # test_launch_auto_activate.py).
        if isinstance(action, Node) and action._Node__node_executable == 'rover_manual_mode':
            files, merged = [], {}
            for entry in evaluate_parameters(context, action._Node__parameters):
                if isinstance(entry, dict):
                    merged.update(entry)
                    continue
                path = str(entry[0] if isinstance(entry, tuple) else entry)
                files.append(os.path.basename(path))
                with open(path) as f:
                    data = yaml.safe_load(f) or {}
                flatten('', data.get('rover_manual_mode', {}).get('ros__parameters', {}), merged)
            return files, merged
    raise AssertionError('no rover_manual_mode node')


ROVER = {'mode_type': 'manual', 'reversible_drive': 'true', 'auto_activate': 'true'}


def test_drive_calibration_default_is_empty():
    argument = next(a for a in describe().entities
                    if isinstance(a, DeclareLaunchArgument) and a.name == 'drive_calibration')
    assert perform_substitutions(LaunchContext(), argument.default_value) == ''


def test_without_calibration_the_rover_keeps_its_values():
    files, params = manual_mode(ROVER)
    # px4_bridge.yaml twice: a parameter list cannot leave an entry out.
    assert files == ['px4_bridge.yaml', 'px4_bridge.yaml']
    assert 'max_speed' not in params   # the node's default, 2.0 m/s
    assert params['reversible_esc.min_throttle'] == 0.25
    assert params['reversible_esc.max_throttle_forward'] == 0.4
    assert params['reversible_esc.max_throttle_reverse'] == 0.3
    assert params['reversible_esc.speed_deadband'] == 0.05
    assert params['bidirectional_esc'] is True
    assert params['auto_activate'] is True


def test_a_blank_calibration_is_none():
    assert manual_mode(dict(ROVER, drive_calibration=' '))[1] == manual_mode(ROVER)[1]


def test_sim_calibration_comes_after_the_bridge_file():
    files, params = manual_mode(dict(ROVER, drive_calibration=SIM_CALIBRATION))
    assert files == ['px4_bridge.yaml', 'sim_drive_calibration.yaml']
    assert params['max_speed'] == 3.85
    assert params['reversible_esc.min_throttle'] == 0.0779
    assert params['reversible_esc.max_throttle_forward'] == 1.0
    assert params['reversible_esc.max_throttle_reverse'] == 0.0779
    assert params['reversible_esc.speed_deadband'] == 0.05
    # The launch arguments still decide these.
    assert params['bidirectional_esc'] is True
    assert params['auto_activate'] is True
    assert params['use_stamped'] is True
