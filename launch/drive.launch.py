"""The thruster stack: driver and command_mux, plus the velocity controller with controller:=true.

    ros2 launch mhseals_hardware drive.launch.py [use_sim_time:=true] [controller:=true] [config_file:=PATH]

Every node reads its topics from the config (topics:), so nothing is remapped here. The thruster pins, real
or a simulator's virtual board, are the vessel profile's pin map (astro tether); output_backend is gone and
refuses, so an old command line never drives pins it did not mean to. use_sim_time defaults to
$MHSEALS_SIM (a sim robot profile's astro.env), else false.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable
from launch_ros.actions import Node

PACKAGE = 'mhseals_hardware'
SIM_ENV = 'MHSEALS_SIM'   # true: this robot is a simulator, so the stack follows /clock


def nodes(context):
    arg = lambda name: context.launch_configurations[name]  # noqa: E731
    common = {'config_file': arg('config_file'),
              'use_sim_time': arg('use_sim_time').strip().lower() in ('true', '1')}
    if arg('output_backend'):
        raise RuntimeError(f"output_backend:={arg('output_backend')} is gone: the vessel profile's pin map "
                           'decides (the sim profile puts the thrusters on a virtual board); drop the argument')
    driver = dict(common)
    # The driver first, so it holds neutral before any command reaches it.
    started = [Node(package=PACKAGE, executable='thruster_pwm_node', output='screen',
                    parameters=[driver])]
    if arg('controller').lower() == 'true':
        started.append(Node(package=PACKAGE, executable='calibrated_velocity_controller',
                            output='screen', parameters=[common]))
    started.append(Node(package=PACKAGE, executable='command_mux', output='screen',
                        parameters=[common]))
    return started


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output_backend', default_value='',
                              description='gone (refuses): the pin map decides real or virtual pins'),
        DeclareLaunchArgument('use_sim_time',
                              default_value=EnvironmentVariable(SIM_ENV, default_value='false'),
                              description=f'follow /clock; default ${SIM_ENV}, else false'),
        DeclareLaunchArgument('controller', default_value='false',
                              description='true also starts calibrated_velocity_controller '
                                          '(topics.auto -> topics.effort)'),
        DeclareLaunchArgument('config_file', default_value='',
                              description='hardware YAML; empty = $MHSEALS_HARDWARE_CONFIG '
                                          'or ~/.config/mhseals/hardware.yaml'),
        OpaqueFunction(function=nodes),
    ])
