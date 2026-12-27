"""
Starts a SAS robot driver for a robot in a MuJoCo scene, simulated in the driver.

    ros2 launch sas_robot_driver_mujoco robot_launch.py model_path:=<scene.xml>

Arguments:
    model_path   The MJCF file of the scene (required).
    name         The name of the node, which is also the prefix of its topics (default: ur3e).
    config_file  The parameters of the robot (default: config/<name>.yaml of this package, e.g.,
                 config/ur3e.yaml or config/z1.yaml).
    headless     true to run without a window (default: false).
    gui          true to show the GUI of the window: panels, gizmos and simulation controls (default:
                 true).
    renderer     The renderer of the window: classic, or filament, for realistic images, which needs a GPU to be fast.
    shadows      true to draw shadows in the window.
    reflections  true to draw reflections in the window.
    client       true to also start the example of a client (scripts/joint_interface_example.py), which moves the robot
                 (default: false).

renderer, shadows and reflections are optional: without them, those of config_file are used, or else classic, false and
false.
"""
import signal

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_driver(context):
    name = LaunchConfiguration('name')
    config_file = LaunchConfiguration('config_file')
    model_path = LaunchConfiguration('model_path')
    headless = LaunchConfiguration('headless')
    gui = LaunchConfiguration('gui')
    parameters = {'model_path': model_path,
                  'headless': ParameterValue(headless, value_type=bool),
                  'gui': ParameterValue(gui, value_type=bool)}
    # Only if they are given, as they replace those of config_file
    for parameter, value_type in (('renderer', str), ('shadows', bool), ('reflections', bool)):
        value = LaunchConfiguration(parameter)
        if value.perform(context):
            parameters[parameter] = ParameterValue(value, value_type=value_type)

    driver = Node(
        output='screen',
        emulate_tty=True,
        package='sas_robot_driver_mujoco',
        executable='sas_robot_driver_mujoco_node',
        name=name,
        parameters=[config_file, parameters]
    )
    if not IfCondition(LaunchConfiguration('client')).evaluate(context):
        return [driver]

    # It waits for the driver, and it is stopped when the driver ends (e.g., its window is closed)
    client = Node(
        output='screen',
        emulate_tty=True,
        package='sas_robot_driver_mujoco',
        executable='joint_interface_example.py',
        parameters=[{'robot_name': name}]
    )
    stop_client = EmitEvent(event=SignalProcess(signal_number=signal.SIGINT, process_matcher=matches_action(client)))
    return [driver, client, RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=[stop_client]))]


def generate_launch_description():
    name = LaunchConfiguration('name')

    return LaunchDescription([
        DeclareLaunchArgument(
            'sigterm_timeout',
            default_value='30'
        ),
        DeclareLaunchArgument(
            'model_path',
            description='The MJCF file of the scene'
        ),
        DeclareLaunchArgument(
            'name',
            default_value='ur3e'
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([FindPackageShare('sas_robot_driver_mujoco'), 'config', [name, '.yaml']])
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true'
        ),
        DeclareLaunchArgument(
            'renderer',
            default_value=''
        ),
        DeclareLaunchArgument(
            'shadows',
            default_value=''
        ),
        DeclareLaunchArgument(
            'reflections',
            default_value=''
        ),
        DeclareLaunchArgument(
            'client',
            default_value='false'
        ),
        OpaqueFunction(function=launch_driver),
    ])
