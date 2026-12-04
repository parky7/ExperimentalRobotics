cmake_minimum_required(VERSION 3.8)
project(motor_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(arduino_interface src/arduino_interface.cpp)
add_executable(drive_command_filter src/drive_command_filter.cpp)
add_executable(motion_command src/motion_command.cpp)

ament_target_dependencies(arduino_interface rclcpp rcl_interfaces std_msgs geometry_msgs)
ament_target_dependencies(drive_command_filter rclcpp rcl_interfaces geometry_msgs)
ament_target_dependencies(motion_command rclcpp std_msgs geometry_msgs)

install(TARGETS arduino_interface drive_command_filter motion_command DESTINATION lib/${PROJECT_NAME})

ament_package()
