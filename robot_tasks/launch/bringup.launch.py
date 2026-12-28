"""Everything with one command, homing included.

ros2 launch robot_tasks bringup.launch.py tool:=vacuum hardware:=sim|mock|real rviz:=true tasks:=true api:=false actor:=false
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

from robot_simulation.config import for_robot, robots


def include(package, name, **args):
    path = Path(get_package_share_directory(package)) / 'launch' / name
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=args.items())


def robot_actions(arg, robot='', x=0.0):
    """Everything that belongs to one robot. robot: its namespace, empty if it is the only one."""
    hardware, sim, tool = arg('hardware'), arg('hardware') == 'sim', arg('tool')
    config = Path(get_package_share_directory('robot_tasks')) / 'config/tasks.yaml'
    params = [for_robot(config, robot), {'use_sim_time': sim}]

    def node(name, **extra):
        return Node(package='robot_tasks', executable=name, output='screen', parameters=params + [extra])
    out = [
        include('robot_simulation', 'robot.launch.py', hardware=hardware, tool=tool, gui=arg('gui'), actor=arg('actor'),
                world=arg('world'), robot=robot, x=str(x), gazebo='false' if robot else 'true',
                safety='true' if sim or hardware == 'real' else 'false'),
        include('robot_manipulation', 'move_group.launch.py', hardware=hardware, tool=tool,
                rviz='false' if robot else arg('rviz')),
        node('startup', hardware=hardware)]
    if sim:
        out.append(Node(package='robot_tasks', executable='sim_homing', output='screen', parameters=params[:1]))
    if hardware != 'mock':                      # the mock has no scanner and no light curtains
        out.append(node('safety_monitor', hardware=hardware, pause_world=not robot))
    if arg('commands') == 'true':
        out += [Node(package='robot_services', executable='robot_service_server', output='screen'),
                Node(package='robot_action', executable='robot_action_server', output='screen')]
    if arg('tasks') == 'true' and hardware != 'mock':
        out.append(node('rail_station_picker', tool=tool, weights=arg('weights'), hand_eye=arg('hand_eye'),
                        detector_device='cpu' if robot else ''))      # two detectors on the card need too much memory
        if arg('api') == 'true':
            out.append(node('mission_api'))
    return out


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    names, out = [], []
    if arg('world') == 'two_cells':
        if arg('hardware') != 'sim' or arg('api') == 'true':
            raise RuntimeError('world:=two_cells is for hardware:=sim and has no HTTP API')
        out.append(include('robot_simulation', 'gazebo.launch.py', gui=arg('gui'), actor=arg('actor'), world='two_cells'))
        for robot, place in robots().items():
            names.append(robot)
            out.append(GroupAction([
                PushRosNamespace(robot), SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static'),
                *robot_actions(arg, robot, place['x'])]))
    else:
        out += robot_actions(arg)
    if arg('dashboard') == 'true':
        out.append(Node(package='robot_dashboard', executable='dashboard', output='screen',
                        parameters=[{'robots': names}] if names else []))
    return out


def generate_launch_description():
    def flag(name, default, text):
        return DeclareLaunchArgument(name, default_value=default, choices=['true', 'false'], description=text)
    return LaunchDescription([
        DeclareLaunchArgument('tool', default_value='vacuum', choices=['vacuum', 'gripper']),
        DeclareLaunchArgument('hardware', default_value='sim', choices=['sim', 'mock', 'real']),
        DeclareLaunchArgument('world', default_value='station', choices=['station', 'warehouse', 'two_cells'],
                              description='surroundings; two_cells is a hall with two robots, arm1 and arm2'),
        DeclareLaunchArgument('weights', default_value='models/items.pt', description='detector, from train_detector.py'),
        DeclareLaunchArgument('hand_eye', default_value='', description='result file of the hand-eye calibration'),
        flag('rviz', 'true', 'RViz with the planning scene (not with world:=two_cells)'),
        flag('gui', 'true', 'the Gazebo window'),
        flag('tasks', 'true', 'the job server (not with hardware:=mock, which has no camera)'),
        flag('commands', 'true', 'the services /robot/get_state and /robot/check_pose and the action /robot/move'),
        flag('dashboard', 'false', 'the dashboard window'),
        flag('api', 'false', 'the HTTP job API (not with world:=two_cells)'),
        flag('actor', 'false', 'a person who walks up to the rail and leaves, on a loop'),
        OpaqueFunction(function=setup)])
