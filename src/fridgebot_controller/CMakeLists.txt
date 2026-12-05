cmake_minimum_required(VERSION 3.8)
project(fridgebot_controller)
find_package(ament_cmake REQUIRED)
find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
find_package(nav2_rotation_shim_controller REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/forward_pure_pursuit.cpp
  src/pose_timed_rotation_shim.cpp
  src/pose_timed_reverse_path.cpp)
ament_target_dependencies(${PROJECT_NAME} nav2_rotation_shim_controller nav2_core nav2_util
  nav2_regulated_pure_pursuit_controller pluginlib tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_core controller.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(heading_test test/heading_test.cpp)
  target_include_directories(heading_test PRIVATE src)
  ament_target_dependencies(heading_test nav2_core tf2_geometry_msgs tf2_ros)
  ament_add_gtest(reverse_alignment_test test/reverse_alignment_test.cpp)
  target_include_directories(reverse_alignment_test PRIVATE src)
endif()
ament_package()
