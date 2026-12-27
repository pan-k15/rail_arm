cmake_minimum_required(VERSION 3.16)
project(robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  action/MoveRobot.action
  action/RailPick.action
  msg/RailHomingState.msg
  msg/VacuumState.msg
  srv/CheckPose.srv
  srv/GetRobotState.srv
  srv/StartRailHoming.srv
  DEPENDENCIES geometry_msgs std_msgs)

ament_export_dependencies(rosidl_default_runtime geometry_msgs std_msgs)
ament_package()
