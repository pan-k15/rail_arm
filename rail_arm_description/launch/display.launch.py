"""Show the full robot in RViz with joint sliders: ros2 launch rail_arm_description display.launch.py tool:=vacuum"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('rail_arm_description')
    urdf = Command(['xacro ', PathJoinSubstitution([share, 'urdf', 'rail_arm.urdf.xacro']),
                    ' tool:=', LaunchConfiguration('tool'), ' arm_yaw:=', LaunchConfiguration('arm_yaw')])
    return LaunchDescription([
        DeclareLaunchArgument('tool', default_value='vacuum', choices=['vacuum', 'gripper']),
        DeclareLaunchArgument('arm_yaw', default_value='1.5707963267948966',
                              description='Mounting yaw of the arm on the riser, rad'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'display.rviz'])]),
    ])
