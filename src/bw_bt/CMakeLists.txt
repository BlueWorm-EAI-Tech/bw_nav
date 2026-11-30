cmake_minimum_required(VERSION 3.8)
project(bw_bt)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_to_server REQUIRED)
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
  action_msgs ament_index_cpp behaviortree_cpp_v3 nav2_msgs nav_to_server
  rclcpp rclcpp_action std_msgs tf2 tf2_ros yaml_cpp_vendor)

install(TARGETS bw_bt_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config behavior_trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(bw_bt_integration test/test_bw_bt_integration.py TIMEOUT 60)
endif()

ament_package()
