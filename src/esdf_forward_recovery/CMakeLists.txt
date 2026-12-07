cmake_minimum_required(VERSION 3.8)
project(esdf_forward_recovery)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(esdf_forward_recovery_planner STATIC src/planner.cpp)
set_target_properties(esdf_forward_recovery_planner PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(esdf_forward_recovery_planner PUBLIC include)

add_library(esdf_forward_recovery_behavior SHARED src/behavior.cpp)
target_link_libraries(esdf_forward_recovery_behavior esdf_forward_recovery_planner)
ament_target_dependencies(esdf_forward_recovery_behavior geometry_msgs nav2_core nav2_msgs
  nav2_util nav_msgs pluginlib rclcpp rclcpp_action rclcpp_lifecycle tf2 tf2_ros)
pluginlib_export_plugin_description_file(nav2_core behavior_plugin.xml)

add_library(esdf_forward_recovery_bt_node SHARED src/bt_node.cpp)
target_compile_definitions(esdf_forward_recovery_bt_node PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(esdf_forward_recovery_bt_node behaviortree_cpp_v3 nav2_behavior_tree
  nav2_msgs nav2_util rclcpp rclcpp_action)

install(TARGETS esdf_forward_recovery_behavior esdf_forward_recovery_bt_node
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
