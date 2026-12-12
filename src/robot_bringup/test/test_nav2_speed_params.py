"""robot_bringup.launch.py hands nav2_speed_params to Nav2 as speed_params, empty unless given,
and the rover's boot units do not give it; the same for
drive_mode (manual unless given; Nav2 and the monitor get it). Nothing is started."""

import glob
import importlib.util
import os

from launch import LaunchContext
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            RegisterEventHandler, TimerAction)
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
LAUNCH_FILE = os.path.join(TEST_DIR, '..', 'launch', 'robot_bringup.launch.py')
UNIT_DIR = os.path.join(TEST_DIR, '..', '..', '..', 'scripts', 'systemd')
SIM_ONLY_ARGUMENTS = ('nav2_speed_params', 'speed_params', 'drive_calibration', '--fast-wheels')


def describe():
    spec = importlib.util.spec_from_file_location('robot_bringup_launch_speed', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def walk(entities):
    """Every action, also inside groups, timers and event handlers; included files stay shut."""
    for entity in entities:
        yield entity
        if isinstance(entity, GroupAction):
            yield from walk(entity.get_sub_entities())
        elif isinstance(entity, TimerAction):
            yield from walk(entity.actions)
        elif isinstance(entity, RegisterEventHandler):
            yield from walk(entity.event_handler.describe()[1])


def nav2_argument(arguments, wanted):
    """The value robot_bringup gives the Nav2 include for its argument `wanted`."""
    description = describe()
    context = LaunchContext()
    for action in walk(description.entities):
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(
                context, action.default_value)
    context.launch_configurations.update(arguments)
    for action in walk(description.entities):
        if not isinstance(action, IncludeLaunchDescription):
            continue
        # Before the include runs its source has no public location yet, only substitutions.
        # Should this name change, the test fails instead of passing without looking.
        location = perform_substitutions(
            context, action.launch_description_source._LaunchDescriptionSource__location)
        if os.path.basename(location) == 'nav2_bringup.launch.py':
            for name, value in action.launch_arguments:
                if perform_substitutions(context, normalize_to_list_of_substitutions(name)) == wanted:
                    return perform_substitutions(
                        context, normalize_to_list_of_substitutions(value))
            raise AssertionError(f'the nav2_bringup include has no argument {wanted}')
    raise AssertionError('no nav2_bringup include')


def test_nav2_gets_no_speed_profile_by_default():
    assert nav2_argument({}, 'speed_params') == ''


def test_nav2_gets_the_speed_profile_when_given():
    path = '/some/install/nav2_params_sim_speed.yaml'
    assert nav2_argument({'nav2_speed_params': path}, 'speed_params') == path


def test_the_rover_boot_units_do_not_give_a_speed_profile():
    units = glob.glob(os.path.join(UNIT_DIR, '**', '*'), recursive=True)
    units = [u for u in units if os.path.isfile(u)]
    if not units:
        return   # built outside the repository: nothing to check
    for unit in units:
        with open(unit, errors='replace') as f:
            text = f.read()
        for name in SIM_ONLY_ARGUMENTS:
            assert name not in text, f'{unit} gives {name}'


# -- the drive mode (drive_mode: manual = RoverManual, speed_rate = PX4 Rover Speed Rate) ------

def monitor_argument(arguments, wanted):
    """The value robot_bringup gives the rover_monitor include for its argument `wanted`."""
    description = describe()
    context = LaunchContext()
    for action in walk(description.entities):
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(
                context, action.default_value)
    context.launch_configurations.update(arguments)
    for action in walk(description.entities):
        if not isinstance(action, IncludeLaunchDescription):
            continue
        location = perform_substitutions(
            context, action.launch_description_source._LaunchDescriptionSource__location)
        if os.path.basename(location) == 'monitor.launch.py':
            for name, value in action.launch_arguments:
                if perform_substitutions(context, normalize_to_list_of_substitutions(name)) == wanted:
                    return perform_substitutions(
                        context, normalize_to_list_of_substitutions(value))
            raise AssertionError(f'the rover_monitor include has no argument {wanted}')
    raise AssertionError('no rover_monitor include')


def test_drive_mode_is_manual_by_default():
    argument = next(a for a in walk(describe().entities)
                    if isinstance(a, DeclareLaunchArgument) and a.name == 'drive_mode')
    assert perform_substitutions(LaunchContext(), argument.default_value) == 'manual'
    assert list(argument.choices) == ['manual', 'speed_rate']
    assert nav2_argument({}, 'drive_mode') == 'manual'
    assert monitor_argument({}, 'drive_mode') == 'manual'


def test_nav2_and_the_monitor_get_the_drive_mode_when_given():
    assert nav2_argument({'drive_mode': 'speed_rate'}, 'drive_mode') == 'speed_rate'
    assert monitor_argument({'drive_mode': 'speed_rate'}, 'drive_mode') == 'speed_rate'


def test_the_rover_boot_units_keep_rover_manual():
    units = glob.glob(os.path.join(UNIT_DIR, '**', '*'), recursive=True)
    units = [u for u in units if os.path.isfile(u)]
    if not units:
        return   # built outside the repository: nothing to check
    for unit in units:
        with open(unit, errors='replace') as f:
            text = f.read()
        assert 'drive_mode' not in text, f'{unit} gives a drive mode'
        assert 'speed_rate' not in text, unit
    px4 = [u for u in units if os.path.basename(u) == 'rover-px4-bringup.service.in']
    assert px4
    with open(px4[0]) as f:
        assert 'mode_type:=manual' in f.read()
