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
find_package(sensor_msgs REQUIRED)

add_executable(arduino_interface src/arduino_interface.cpp)
add_executable(motion_command src/motion_command.cpp)

ament_target_dependencies(arduino_interface rclcpp rcl_interfaces std_msgs geometry_msgs sensor_msgs)
ament_target_dependencies(motion_command rclcpp std_msgs geometry_msgs)

install(TARGETS arduino_interface motion_command DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(uno_watchdog_test test/uno_watchdog_test.cpp)
  target_include_directories(uno_watchdog_test PRIVATE test/stubs)
  ament_add_gtest(wheel_mixer_test test/wheel_mixer_test.cpp)
  target_include_directories(wheel_mixer_test PRIVATE src)
  ament_add_gtest(motor_loop_test test/motor_loop_test.cpp)
  target_include_directories(motor_loop_test PRIVATE src)
endif()

ament_package()
