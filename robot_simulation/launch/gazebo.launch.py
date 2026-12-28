"""The Gazebo world, without a robot. robot.launch.py and the bringup include it."""
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_simulation import world


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    with tempfile.NamedTemporaryFile('w', prefix='rail_station_', suffix='.sdf', delete=False) as f:
        f.write(world.build(person=arg('actor') == 'true', style=arg('world')))

    def gazebo(args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(get_package_share_directory('ros_gz_sim') + '/launch/gz_sim.launch.py'),
            launch_arguments={'gz_args': args, 'on_exit_shutdown': 'true'}.items())
    clock = 'clock_100hz' if arg('world') == 'two_cells' else 'clock'
    # Server and window apart: started together, the server can wait forever for the window to name the world
    windows = [gazebo('-g')] if arg('gui') == 'true' else []
    resources = {str(Path(get_package_share_directory(p)).parent)
                 for p in ('rail_arm_description', 'arm_station_description')}
    return [AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', r) for r in resources] + [
        AppendEnvironmentVariable(
            'GZ_SIM_SYSTEM_PLUGIN_PATH', str(Path(get_package_prefix('robot_simulation')) / 'lib/robot_simulation')),
        gazebo(f'-r {f.name} -s --headless-rendering'), *windows,
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='world_bridge',
             remappings=[('/clock_100hz', '/clock')],
             arguments=[f'/{clock}@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        '/world/rail_station/control@ros_gz_interfaces/srv/ControlWorld'])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('actor', default_value='false', choices=['true', 'false'],
                              description='a person who walks up to the rail and leaves, on a loop'),
        DeclareLaunchArgument('world', default_value='station', choices=['station', 'warehouse', 'two_cells'],
                              description='surroundings; two_cells is a hall for two robots'),
        OpaqueFunction(function=setup)])
