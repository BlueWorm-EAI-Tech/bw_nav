cmake_minimum_required(VERSION 3.8)
project(bw_minco_navigation)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(bw_interface REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(Eigen3 REQUIRED CONFIG)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)

add_library(bw_minco_controller SHARED
  src/minco_controller.cpp
  src/minco_trajectory.cpp
  src/esdf_grid.cpp
  src/differential_mpc.cpp)
target_compile_features(bw_minco_controller PRIVATE cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(bw_minco_controller PRIVATE -Wall -Wextra -Wpedantic)
endif()
ament_target_dependencies(bw_minco_controller PUBLIC
  builtin_interfaces bw_interface diagnostic_msgs geometry_msgs nav2_core nav2_costmap_2d
  nav_msgs pluginlib rclcpp rclcpp_lifecycle tf2 tf2_geometry_msgs tf2_ros)
target_link_libraries(bw_minco_controller PRIVATE Eigen3::Eigen Threads::Threads)
pluginlib_export_plugin_description_file(nav2_core minco_controller_plugin.xml)
install(TARGETS bw_minco_controller LIBRARY DESTINATION lib)

ament_package()
