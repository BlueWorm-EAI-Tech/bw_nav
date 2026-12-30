cmake_minimum_required(VERSION 3.8)
project(bw_bt)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(bw_utils REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)

add_executable(bw_bt_node src/bw_bt_node.cpp)
target_compile_features(bw_bt_node PRIVATE cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(bw_bt_node PRIVATE -Wall -Wextra -Wpedantic)
endif()
ament_target_dependencies(bw_bt_node
  action_msgs ament_index_cpp behaviortree_cpp_v3 bw_utils nav2_msgs nav_msgs diagnostic_msgs
  rclcpp rclcpp_action std_msgs tf2 tf2_ros yaml_cpp_vendor)
target_link_libraries(bw_bt_node nlohmann_json::nlohmann_json)

install(TARGETS bw_bt_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config behavior_trees DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/patrol_host.py scripts/publish_map_snapshot.py DESTINATION lib/${PROJECT_NAME})

install(FILES scripts/patrol_maps.py scripts/route_engine.py scripts/navigation_health.py DESTINATION lib/${PROJECT_NAME})

ament_package()
