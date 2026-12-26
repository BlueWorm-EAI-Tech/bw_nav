cmake_minimum_required(VERSION 3.8)
project(bw_nav_domain_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
# Prefer the system package. An unpacked Humble deb is also supported on
# offline robots without modifying their system-wide ROS installation.
get_filename_component(private_ros "${CMAKE_CURRENT_SOURCE_DIR}/../../../.nav-deps/root/opt/ros/humble" ABSOLUTE)
find_package(domain_bridge REQUIRED HINTS "${private_ros}")
if(domain_bridge_DIR MATCHES "[.]nav-deps/")
  configure_file(private_bridge.sh.in "${CMAKE_CURRENT_BINARY_DIR}/private_bridge.sh" @ONLY)
  ament_environment_hooks("${CMAKE_CURRENT_BINARY_DIR}/private_bridge.sh")
endif()
find_package(bw_serial REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(nav_domain_bridge src/nav_domain_bridge.cpp)
target_compile_features(nav_domain_bridge PRIVATE cxx_std_17)
ament_target_dependencies(nav_domain_bridge rclcpp bw_serial std_msgs sensor_msgs geometry_msgs)
target_link_libraries(nav_domain_bridge domain_bridge::domain_bridge_lib)
install(TARGETS nav_domain_bridge DESTINATION lib/${PROJECT_NAME})
ament_package()
