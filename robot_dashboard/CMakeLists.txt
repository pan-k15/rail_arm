cmake_minimum_required(VERSION 3.16)
project(robot_dashboard CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc highgui)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml-cpp REQUIRED)

# CVUI is one header that has to be compiled once. SYSTEM: no warnings from code that is not ours
add_library(cvui STATIC src/cvui.cpp)
target_include_directories(cvui SYSTEM PUBLIC third_party/cvui)
target_link_libraries(cvui PUBLIC opencv_core opencv_imgproc opencv_highgui)

# What is shown and where; no ROS in here
add_library(view STATIC src/state.cpp src/view.cpp)
target_compile_options(view PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(view PUBLIC include)
target_link_libraries(view PUBLIC cvui yaml-cpp::yaml-cpp PRIVATE nlohmann_json::nlohmann_json)

add_executable(dashboard src/main.cpp src/robot_link.cpp)
target_compile_options(dashboard PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(dashboard view)
ament_target_dependencies(dashboard ament_index_cpp cv_bridge rclcpp rclcpp_action robot_interfaces sensor_msgs std_msgs
  std_srvs)
install(TARGETS dashboard DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dashboard test/test_dashboard.cpp ENV QT_QPA_PLATFORM=offscreen)
  target_link_libraries(test_dashboard view opencv_imgcodecs)
endif()

ament_package()
