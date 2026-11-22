# Copyright 2026, Tao Wang. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""Which rover mode gets auto_activate from px4_bringup.launch.py. Nothing is started."""

import importlib.util
import itertools
import os

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

LAUNCH_FILE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'launch', 'px4_bringup.launch.py')

ROVER_MODES = {
    'rover_manual_mode',
    'rover_speed_steering_mode',
    'rover_speed_attitude_mode',
    'rover_speed_rate_mode',
}


def describe():
    # A new description for every case: a substitution keeps the result of
    # its first evaluation, so a description cannot be evaluated twice.
    spec = importlib.util.spec_from_file_location('px4_bringup_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def declared_arguments(description):
    return {
        action.name: action
        for action in description.entities if isinstance(action, DeclareLaunchArgument)
    }


def rover_modes(arguments):
    """Return {executable: (launched, auto_activate)} for the rover mode nodes."""
    description = describe()
    context = LaunchContext()
    for name, argument in declared_arguments(description).items():
        context.launch_configurations[name] = perform_substitutions(
            context, argument.default_value)
    context.launch_configurations.update(arguments)

    modes = {}
    for action in description.entities:
        if not isinstance(action, Node):
            continue
        # launch_ros has no public getter for the executable and the
        # parameters of a Node that has not run. Should these names change,
        # the test fails instead of passing without looking.
        executable = action._Node__node_executable
        if executable not in ROVER_MODES:
            continue
        parameters = {}
        for entry in evaluate_parameters(context, action._Node__parameters):
            if isinstance(entry, dict):
                parameters.update(entry)
        modes[executable] = (action.condition.evaluate(context), parameters.get('auto_activate'))
    assert set(modes) == ROVER_MODES
    return modes


def selecting(modes):
    return [name for name, (launched, auto) in modes.items() if launched and auto is True]


def test_auto_activate_is_off_by_default():
    argument = declared_arguments(describe())['auto_activate']
    assert perform_substitutions(LaunchContext(), argument.default_value) == 'false'
    assert argument.choices == ['true', 'false']
    for launched, auto_activate in rover_modes({}).values():
        assert auto_activate is False


def test_nothing_selects_itself_unless_asked():
    for mode_type, enable_mode_node in itertools.product(
            ['all', 'manual', 'speed_steering', 'speed_rate,manual'], ['true', 'false']):
        modes = rover_modes({
            'auto_activate': 'false',
            'mode_type': mode_type,
            'enable_mode_node': enable_mode_node,
        })
        for launched, auto_activate in modes.values():
            assert auto_activate is False, mode_type


def test_exactly_one_launched_mode_selects_itself():
    # Two modes that both selected themselves would compete for PX4.
    expected = {
        'all': ['rover_manual_mode'],
        'manual': ['rover_manual_mode'],
        'speed_rate,manual': ['rover_manual_mode'],
        'speed_steering': ['rover_speed_steering_mode'],
        'speed_attitude': ['rover_speed_attitude_mode'],
        'speed_rate': ['rover_speed_rate_mode'],
        'speed_rate, speed_attitude': ['rover_speed_attitude_mode'],
        'trajectory': [],
    }
    for mode_type, names in expected.items():
        modes = rover_modes({'auto_activate': 'true', 'mode_type': mode_type})
        assert selecting(modes) == names, mode_type
        for launched, auto_activate in modes.values():
            assert isinstance(auto_activate, bool), mode_type


def test_no_mode_runs_without_mode_nodes():
    modes = rover_modes({'auto_activate': 'true', 'enable_mode_node': 'false'})
    assert not any(launched for launched, _ in modes.values())
