cmake_minimum_required(VERSION 3.8)
project(whill_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)

add_library(whill_rotating_lidar SHARED
  src/rotating_lidar_system.cpp
)

set_target_properties(whill_rotating_lidar PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
)

target_link_libraries(whill_rotating_lidar
  PRIVATE
    ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::ignition-plugin1
)

install(
  TARGETS whill_rotating_lidar
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY config launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/ouster_lidar_emulator.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
