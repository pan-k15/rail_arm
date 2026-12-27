"""Hand-eye calibration next to a running robot. The steps are in the README."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('out', default_value='hand_eye_result.yaml'),
        DeclareLaunchArgument('print_board', default_value='', description='write the board as a picture to this file'),
        DeclareLaunchArgument('view', default_value='true', choices=['true', 'false']),
        Node(package='robot_manipulation', executable='hand_eye.py', output='screen', parameters=[{
            'use_sim_time': ParameterValue(LaunchConfiguration('sim'), value_type=bool),
            'out': LaunchConfiguration('out'), 'print_board': LaunchConfiguration('print_board')}]),
        Node(package='rqt_image_view', executable='rqt_image_view', arguments=['/wrist_camera/image'],
             condition=IfCondition(LaunchConfiguration('view'))),
    ])
