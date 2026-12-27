cmake_minimum_required(VERSION 3.16)
project(robot_manipulation CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_eigen REQUIRED)

add_library(robot_manipulation_ik_plugin SHARED src/arm_ik.cpp src/ik_plugin.cpp)
target_include_directories(robot_manipulation_ik_plugin PUBLIC include)
target_link_libraries(robot_manipulation_ik_plugin PUBLIC Eigen3::Eigen)
ament_target_dependencies(robot_manipulation_ik_plugin PUBLIC geometry_msgs moveit_core moveit_msgs pluginlib rclcpp tf2_eigen)
pluginlib_export_plugin_description_file(moveit_core ik_plugin.xml)

install(TARGETS robot_manipulation_ik_plugin LIBRARY DESTINATION lib)
install(PROGRAMS
  scripts/hand_eye.py
  scripts/make_dataset.py
  scripts/pick_place.py
  scripts/rail_interlock.py
  scripts/reachability.py
  scripts/station_scene.py
  scripts/train_detector.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch moveit_config DESTINATION share/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_arm_ik test/test_arm_ik.cpp src/arm_ik.cpp)
  target_include_directories(test_arm_ik PRIVATE include)
  target_link_libraries(test_arm_ik Eigen3::Eigen)
  foreach(t hand_eye interlock lying perception)
    ament_add_pytest_test(test_${t} test/test_${t}.py)
  endforeach()
endif()

ament_package()
