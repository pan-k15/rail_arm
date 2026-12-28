"""Robot, controllers and (hardware:=sim) the Gazebo world.

ros2 launch robot_simulation robot.launch.py hardware:=sim|mock|real tool:=vacuum gui:=true actor:=false

With several robots in one world, the bringup starts Gazebo once and includes this file per robot, in its namespace.
"""
import tempfile
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_simulation.config import for_robot


def share(package):
    return Path(get_package_share_directory(package))


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    hardware, sim, robot = arg('hardware'), arg('hardware') == 'sim', arg('robot')
    config = share('robot_simulation') / 'config'
    controllers, simulation = (for_robot(config / name, robot) for name in ('controllers.yaml', 'simulation.yaml'))
    description = xacro.process_file(
        str(share('rail_arm_description') / 'urdf/rail_arm.urdf.xacro'),
        mappings={'hardware': hardware, 'tool': arg('tool'), 'robot': robot,
                  'hardware_params': '' if sim else str(share('robot_arm_hardware') / 'config/hardware.yaml'),
                  'controllers_file': controllers if sim else ''}).toxml()
    clock = {'use_sim_time': sim}
    files = [controllers] + ([] if sim else [for_robot(config / 'controllers_hardware.yaml', robot)])

    out = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[clock, {'robot_description': description}]),
        Node(package='controller_manager', executable='spawner', parameters=[clock],
             arguments=['joint_state_broadcaster', 'joint_trajectory_controller', '--controller-manager-timeout', '60']
             + [a for f in files for a in ('--param-file', f)]),
        Node(package='robot_simulation', executable='speed_scaler.py', output='screen',
             parameters=[simulation, clock,
                         {'input_timeout': 0.3 if arg('safety') == 'true' else 0.0}]),
    ]
    if not sim:
        return out + [Node(package='controller_manager', executable='ros2_control_node', output='screen',
                           parameters=files)]

    with tempfile.NamedTemporaryFile('w', prefix='bridge_', suffix='.yaml', delete=False) as f:
        text = (config / 'bridge.yaml').read_text()
        f.write(text.replace('topic_name: /', f'topic_name: /{robot}/') if robot else text)
    gazebo = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share('robot_simulation') / 'launch/gazebo.launch.py')),
        launch_arguments={a: arg(a) for a in ('gui', 'actor', 'world')}.items())] if arg('gazebo') == 'true' else []
    return gazebo + [
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', robot or 'rail_arm', '-x', arg('x')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', parameters=[clock, {'config_file': f.name}]),
        Node(package='robot_simulation', executable='vacuum_sim.py', output='screen', parameters=[simulation, clock]),
    ] + out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='sim', choices=['sim', 'mock', 'real']),
        DeclareLaunchArgument('tool', default_value='vacuum', choices=['vacuum', 'gripper']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('actor', default_value='false', choices=['true', 'false'],
                              description='a person who walks up to the rail and leaves, on a loop'),
        DeclareLaunchArgument('world', default_value='station', choices=['station', 'warehouse', 'two_cells'],
                              description='surroundings; two_cells is a hall for two robots'),
        DeclareLaunchArgument('gazebo', default_value='true', choices=['true', 'false'], description='start Gazebo too'),
        DeclareLaunchArgument('robot', default_value='', description='namespace this file is included in, if any'),
        DeclareLaunchArgument('x', default_value='0.0', description='place of the cell in the world'),
        DeclareLaunchArgument('safety', default_value='false', choices=['true', 'false'],
                              description='stop when /speed_scaling goes silent; for use with the safety monitor'),
        OpaqueFunction(function=setup),
    ])
