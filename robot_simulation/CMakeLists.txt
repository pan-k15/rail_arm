cmake_minimum_required(VERSION 3.16)
project(robot_simulation CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-sim8 REQUIRED)

add_library(rail_arm_gz_plugins SHARED src/gz_plugins.cpp)
target_link_libraries(rail_arm_gz_plugins PRIVATE gz-plugin2::register gz-sim8::gz-sim8)

install(TARGETS rail_arm_gz_plugins LIBRARY DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/speed_scaler.py scripts/vacuum_sim.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_station test/test_station.py)
endif()

ament_package()
