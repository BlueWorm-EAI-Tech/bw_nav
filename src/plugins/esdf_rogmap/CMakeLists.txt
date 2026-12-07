cmake_minimum_required(VERSION 3.16)
project(esdf_rogmap)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(fmt REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(rcl REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)

set(VENDOR ${CMAKE_CURRENT_SOURCE_DIR}/vendor/walker_rogmap)
add_library(rogmap_upstream STATIC
  ${VENDOR}/include/rog_map/rog_map_core/raycaster.cpp
  ${VENDOR}/src/rog_map/counter_map.cpp
  ${VENDOR}/src/rog_map/esdf_map.cpp
  ${VENDOR}/src/rog_map/esdf_utils.cpp
  ${VENDOR}/src/rog_map/inf_map.cpp
  ${VENDOR}/src/rog_map/prob_map.cpp
  ${VENDOR}/src/rog_map/sliding_map.cpp)
target_include_directories(rogmap_upstream SYSTEM PUBLIC ${VENDOR}/include ${PCL_INCLUDE_DIRS})
target_compile_definitions(rogmap_upstream PUBLIC ORIGIN_AT_CORNER USE_ROS2 ROOT_DIR="${VENDOR}/")
ament_target_dependencies(rogmap_upstream rclcpp nav2_util pcl_conversions)
target_link_libraries(rogmap_upstream Eigen3::Eigen fmt::fmt ${PCL_LIBRARIES})

add_library(mapping_core STATIC src/mapping_core.cpp)
target_include_directories(mapping_core PUBLIC src)
target_link_libraries(mapping_core PUBLIC rogmap_upstream)
target_compile_options(mapping_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(esdf_mapper src/mapper_node.cpp)
ament_target_dependencies(esdf_mapper rcl rclcpp geometry_msgs nav_msgs sensor_msgs tf2 tf2_ros)
target_link_libraries(esdf_mapper mapping_core)
target_compile_options(esdf_mapper PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS esdf_mapper DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(FILES ${VENDOR}/LICENSE.REPOSITORY ${VENDOR}/COPYING ${VENDOR}/COPYING.LESSER
  ${VENDOR}/UPSTREAM.md ${VENDOR}/UPSTREAM-BLOBS.txt ${VENDOR}/bw-origin-init.patch
  DESTINATION share/${PROJECT_NAME}/licenses)

add_library(esdf_forward_recovery_planner STATIC src/recovery/planner.cpp)
set_target_properties(esdf_forward_recovery_planner PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(esdf_forward_recovery_planner PUBLIC include)

add_library(esdf_forward_recovery_behavior SHARED src/recovery/behavior.cpp)
target_link_libraries(esdf_forward_recovery_behavior esdf_forward_recovery_planner)
ament_target_dependencies(esdf_forward_recovery_behavior geometry_msgs nav2_core nav2_msgs
  nav2_util nav_msgs pluginlib rclcpp rclcpp_action rclcpp_lifecycle tf2 tf2_ros)
pluginlib_export_plugin_description_file(nav2_core behavior_plugin.xml)

add_library(esdf_forward_recovery_bt_node SHARED src/recovery/bt_node.cpp)
target_compile_definitions(esdf_forward_recovery_bt_node PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(esdf_forward_recovery_bt_node behaviortree_cpp_v3 nav2_behavior_tree
  nav2_msgs nav2_util rclcpp rclcpp_action)

install(TARGETS esdf_forward_recovery_behavior esdf_forward_recovery_bt_node
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

install(FILES RECOVERY.md DESTINATION share/${PROJECT_NAME})

ament_package()
