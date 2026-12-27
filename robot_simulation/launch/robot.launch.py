"""Robot, controllers and (hardware:=sim) the Gazebo world.

ros2 launch robot_simulation robot.launch.py hardware:=sim|mock|real tool:=vacuum gui:=true actor:=false
"""
import tempfile
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_simulation import world


def share(package):
    return Path(get_package_share_directory(package))


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    hardware, sim = arg('hardware'), arg('hardware') == 'sim'
    config = share('robot_simulation') / 'config'
    controllers = config / 'controllers.yaml'
    description = xacro.process_file(
        str(share('rail_arm_description') / 'urdf/rail_arm.urdf.xacro'),
        mappings={'hardware': hardware, 'tool': arg('tool'),
                  'hardware_params': '' if sim else str(share('robot_arm_hardware') / 'config/hardware.yaml'),
                  'controllers_file': str(controllers) if sim else ''}).toxml()
    clock = {'use_sim_time': sim}
    files = [str(controllers)] + ([] if sim else [str(config / 'controllers_hardware.yaml')])

    out = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[clock, {'robot_description': description}]),
        Node(package='controller_manager', executable='spawner', parameters=[clock],
             arguments=['joint_state_broadcaster', 'joint_trajectory_controller', '--controller-manager-timeout', '60']
             + [a for f in files for a in ('--param-file', f)]),
        Node(package='robot_simulation', executable='speed_scaler.py', output='screen',
             parameters=[str(config / 'simulation.yaml'), clock,
                         {'input_timeout': 0.3 if arg('safety') == 'true' else 0.0}]),
    ]
    if not sim:
        return out + [Node(package='controller_manager', executable='ros2_control_node', output='screen',
                           parameters=files)]

    with tempfile.NamedTemporaryFile('w', prefix='rail_station_', suffix='.sdf', delete=False) as f:
        f.write(world.build(person=arg('actor') == 'true', style=arg('world')))

    def gazebo(args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share('ros_gz_sim') / 'launch/gz_sim.launch.py')),
            launch_arguments={'gz_args': args, 'on_exit_shutdown': 'true'}.items())
    # Server and window apart: started together, the server can wait forever for the window to name the world
    windows = [gazebo('-g')] if arg('gui') == 'true' else []
    resources = {str(share(p).parent) for p in ('rail_arm_description', 'arm_station_description')}
    return [AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', r) for r in resources] + [
        AppendEnvironmentVariable(
            'GZ_SIM_SYSTEM_PLUGIN_PATH', str(Path(get_package_prefix('robot_simulation')) / 'lib/robot_simulation')),
        gazebo(f'-r {f.name} -s --headless-rendering'), *windows,
        Node(package='ros_gz_sim', executable='create', arguments=['-topic', 'robot_description', '-name', 'rail_arm']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/world/rail_station/control@ros_gz_interfaces/srv/ControlWorld'],
             parameters=[clock, {'config_file': str(config / 'bridge.yaml')}]),
        Node(package='robot_simulation', executable='vacuum_sim.py', output='screen',
             parameters=[str(config / 'simulation.yaml'), clock]),
    ] + out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='sim', choices=['sim', 'mock', 'real']),
        DeclareLaunchArgument('tool', default_value='vacuum', choices=['vacuum', 'gripper']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('actor', default_value='false', choices=['true', 'false'],
                              description='a person who walks up to the rail and leaves, on a loop'),
        DeclareLaunchArgument('world', default_value='station', choices=['station', 'warehouse'],
                              description='surroundings; the stations are the same'),
        DeclareLaunchArgument('safety', default_value='false', choices=['true', 'false'],
                              description='stop when /speed_scaling goes silent; for use with the safety monitor'),
        OpaqueFunction(function=setup),
    ])
