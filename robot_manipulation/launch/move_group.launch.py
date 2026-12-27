"""MoveIt, the rail interlock and the planning scene. Start robot_simulation robot.launch.py first."""
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    cfg = Path(get_package_share_directory('robot_manipulation')) / 'moveit_config'

    def load(name):
        return yaml.safe_load((cfg / name).read_text())
    clock = {'use_sim_time': arg('hardware') == 'sim'}
    urdf = xacro.process_file(
        str(Path(get_package_share_directory('rail_arm_description')) / 'urdf/rail_arm.urdf.xacro'),
        mappings={'hardware': arg('hardware'), 'tool': arg('tool')}).toxml()
    common = [
        clock, {'robot_description': urdf, 'robot_description_semantic': (cfg / 'rail_arm.srdf').read_text()},
        {'robot_description_kinematics': load('kinematics.yaml')},
        {'robot_description_planning': {**load('joint_limits.yaml'), **load('pilz_cartesian_limits.yaml')}}]
    rviz = [Node(package='rviz2', executable='rviz2', output='log', parameters=common,
                 arguments=['-d', str(cfg / 'moveit.rviz')])] if arg('rviz') == 'true' else []
    return rviz + [
        Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=common + [
            {'planning_pipelines': ['ompl', 'pilz'], 'default_planning_pipeline': 'ompl',
             'ompl': load('ompl_planning.yaml'), 'pilz': load('pilz_planning.yaml')},
            load('moveit_controllers.yaml'),
            {'publish_robot_description_semantic': True, 'publish_planning_scene': True, 'publish_geometry_updates': True,
             'publish_state_updates': True, 'publish_transforms_updates': True}]),
        Node(package='robot_manipulation', executable='rail_interlock.py', output='screen'),
        Node(package='robot_manipulation', executable='station_scene.py', output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='sim', choices=['sim', 'mock', 'real']),
        DeclareLaunchArgument('tool', default_value='vacuum', choices=['vacuum', 'gripper']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup)])
