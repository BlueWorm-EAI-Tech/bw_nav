cmake_minimum_required(VERSION 3.5)
project(lidar_localization_ros2 VERSION 1.8.0)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0074 NEW)
endif()
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_CXX_FLAGS "-O2 -g ${CMAKE_CXX_FLAGS}")
endif()

find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(ament_cmake REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs  REQUIRED)
find_package(tf2_sensor_msgs  REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ndt_omp_ros2 REQUIRED)
# Optional. The ROS vendor package (ros-<distro>-small-gicp-vendor) installs
# small_gicp under its own prefix and adds that prefix to CMAKE_PREFIX_PATH.
find_package(small_gicp_vendor QUIET)
find_package(small_gicp QUIET CONFIG)
find_package(nav2_util QUIET)
find_package(bondcpp QUIET)
find_package(OpenMP)
# Optional: enables the compiled C++ BBS backend (bbs_cpp) for the global
# localization node. QUIET so a checkout without pybind11 still builds and the
# node falls back to the pure-Python search.
find_package(pybind11 QUIET)

if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

add_library(lidar_localization_component SHARED
  src/component_lifecycle.cpp
  src/component_parameters.cpp
  src/component_subscribers.cpp
  src/component_scan_preparation.cpp
  src/component_alignment.cpp
  src/component_local_reacquisition.cpp
  src/component_prediction_state.cpp
  src/component_pose_backend.cpp
  src/component_pose_publisher.cpp
  src/component_reinit_recovery.cpp
  src/component_diagnostics.cpp
  src/ndt_omp_instantiation.cpp
)
target_link_libraries(lidar_localization_component Eigen3::Eigen)

ament_target_dependencies(lidar_localization_component
  rclcpp
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  tf2_eigen
  diagnostic_msgs
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  pcl_conversions
  ndt_omp_ros2
)

if(small_gicp_FOUND)
  target_compile_definitions(lidar_localization_component PUBLIC LIDAR_LOCALIZATION_HAVE_SMALL_GICP=1)
  target_link_libraries(lidar_localization_component small_gicp::small_gicp)
  message(STATUS "small_gicp support enabled (SMALL_GICP, SMALL_VGICP)")
endif()

if(nav2_util_FOUND AND bondcpp_FOUND)
  target_compile_definitions(lidar_localization_component PUBLIC LIDAR_LOCALIZATION_HAVE_NAV2_BOND=1)
  ament_target_dependencies(lidar_localization_component nav2_util bondcpp)
  message(STATUS "Nav2 bond support enabled")
endif()

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${lifecycle_msgs_INCLUDE_DIRS}
  ${rclcpp_lifecycle_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS})

add_executable(lidar_localization_node src/lidar_localization_node.cpp)
target_link_libraries(lidar_localization_node
  lidar_localization_component
  ${PCL_LIBRARIES}
  ${rclcpp_lifecycle_LIBRARIES}
  ${std_msgs_LIBRARIES}
)

add_executable(relocalization_ndt_score_jobs src/relocalization_ndt_score_jobs.cpp)
ament_target_dependencies(relocalization_ndt_score_jobs
  ndt_omp_ros2
)
target_link_libraries(relocalization_ndt_score_jobs
  -Wl,--start-group
  ndt_omp_ros2::ndt_omp
  ${PCL_LIBRARIES}
  -Wl,--end-group
)
add_executable(generate_occupancy_map_from_pcd src/generate_occupancy_map_from_pcd.cpp)
target_include_directories(generate_occupancy_map_from_pcd PRIVATE include ${PCL_INCLUDE_DIRS})
target_link_libraries(generate_occupancy_map_from_pcd ${PCL_LIBRARIES})

link_directories(
  ${PCL_LIBRARY_DIRS}
)
add_definitions(${PCL_DEFINITIONS})

ament_export_libraries(lidar_localization_component)

install(TARGETS
  lidar_localization_node
  relocalization_ndt_score_jobs
  generate_occupancy_map_from_pcd
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS
  lidar_localization_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Keep the installed CLI surface grouped by purpose. The flat scripts directory
# and command names remain stable for ros2 run and downstream documentation.
set(LIDAR_LOCALIZATION_CONFIG_SCRIPTS
  scripts/check_lidar_localization_bringup.py
  scripts/check_mid360_legged_bringup.py
  scripts/create_lidar_localization_config.py
  scripts/localization_status_model.py
  scripts/localization_status_node.py
  scripts/quickstart.py
  scripts/quickstart_model.py
  scripts/send_nav2_goal.py
  scripts/startup_initialization_node.py
  scripts/watch_alignment.py
  scripts/watch_startup.py)

set(LIDAR_LOCALIZATION_DATA_SCRIPTS
  scripts/augment_pointcloud_intensity.py
  scripts/run_koide_public_bag.py
  scripts/tum_trajectory_to_pose_reference_csv.py
  scripts/tum_trajectory_to_pose_reference_csv_for_rosbag2.py)

set(LIDAR_LOCALIZATION_ROS_ADAPTER_SCRIPTS
  scripts/start_lifecycle_node.py
  scripts/publish_cmd_vel_odom.py
  scripts/publish_identity_odom.py
  scripts/publish_odom_from_localization.py
  scripts/publish_odom_from_twist.py
  scripts/publish_pose_from_odom.py
  scripts/relay_localization_inputs_with_current_stamp.py
  scripts/record_hdl_localization_outputs.py)

set(LIDAR_LOCALIZATION_RECOVERY_SCRIPTS
  scripts/g2_candidate_registration_rank_policy.py
  scripts/global_localization_node.py
  scripts/global_localization_query.py
  scripts/inject_koide_kidnap_initialpose.py
  scripts/make_bbs_relocalization_attempts.py
  scripts/make_route_grid_relocalization_attempts.py
  scripts/publish_relocalization_reset_commands.py
  scripts/reinitialization_supervisor_node.py
  scripts/reinitialization_supervisor_policy.py
  scripts/republish_initialpose_on_reinit.py)

install(PROGRAMS
  ${LIDAR_LOCALIZATION_CONFIG_SCRIPTS}
  ${LIDAR_LOCALIZATION_DATA_SCRIPTS}
  ${LIDAR_LOCALIZATION_ROS_ADAPTER_SCRIPTS}
  ${LIDAR_LOCALIZATION_RECOVERY_SCRIPTS}
  DESTINATION lib/${PROJECT_NAME})

# Shared pure-Python helper module imported by installed scripts and the
# runtime global-localization nodes from the same directory.
install(FILES
  scripts/relocalization_attempt_common.py
  scripts/koide_public_bag.py
  scripts/replay_session.py
  DESTINATION lib/${PROJECT_NAME})

install(FILES
  tools/readme_media/koide_outdoor_hard_02b_online.yaml
  tools/readme_media/koide_outdoor_hard_02b_online_rko.yaml
  tools/readme_media/koide_reliable_points_qos.yaml
  DESTINATION share/${PROJECT_NAME}/public_bag)

install(DIRECTORY
  scripts/lidar_localization_mid360
  DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

# Optional compiled BBS backend. Installed next to the Python scripts in
# lib/${PROJECT_NAME} so global_localization_node.py (which sys.path.inserts its
# own directory) can `import bbs_cpp`. Off the critical path: when pybind11 is
# absent the module simply is not built and the node uses the Python search.
# pybind11's new-tools pybind11_add_module() needs FindPython's
# python3_add_library, which is only defined when the Development.Module
# component is found (the top-level find_package above asks for Interpreter only).
find_package(Python3 QUIET COMPONENTS Interpreter Development.Module)
if(pybind11_FOUND AND Python3_Development.Module_FOUND)
  find_package(Threads REQUIRED)
  pybind11_add_module(bbs_cpp src/bbs_pybind.cpp)
  target_include_directories(bbs_cpp PRIVATE include)
  target_compile_features(bbs_cpp PRIVATE cxx_std_17)
  # bbs_parallel.hpp splits the yaw search across std::thread workers.
  target_link_libraries(bbs_cpp PRIVATE Threads::Threads)
  install(TARGETS bbs_cpp
    LIBRARY DESTINATION lib/${PROJECT_NAME})
  set(BBS_CPP_BACKEND_BUILT TRUE)
  message(STATUS "lidar_localization: building optional bbs_cpp pybind11 backend")

  pybind11_add_module(g2_ndt_score src/g2_ndt_score_pybind.cpp)
  target_compile_features(g2_ndt_score PRIVATE cxx_std_17)
  # ndt_omp_ros2 switched from ament_export_include_directories to exported
  # targets (buildfarm-ready humble HEAD), so ndt_omp_ros2_INCLUDE_DIRS is no
  # longer populated. Link the exported ndt_omp target when available so the
  # pclomp headers propagate under both export styles. pybind11_add_module uses
  # the keyword target_link_libraries signature, so ament_target_dependencies
  # (plain signature) must not be used here.
  if(TARGET ndt_omp_ros2::ndt_omp)
    target_link_libraries(g2_ndt_score PRIVATE ndt_omp_ros2::ndt_omp ${PCL_LIBRARIES})
  else()
    target_include_directories(g2_ndt_score PRIVATE
      include
      ${PCL_INCLUDE_DIRS}
      ${ndt_omp_ros2_INCLUDE_DIRS})
    target_link_libraries(g2_ndt_score PRIVATE
      ${ndt_omp_ros2_LIBRARIES}
      ${PCL_LIBRARIES})
  endif()
  install(TARGETS g2_ndt_score
    LIBRARY DESTINATION lib/${PROJECT_NAME})
  set(G2_NDT_SCORE_BUILT TRUE)
  message(STATUS "lidar_localization: building optional g2_ndt_score pybind11 backend")
else()
  message(STATUS "lidar_localization: pybind11/Python3 Development.Module not found; bbs_cpp backend disabled (Python fallback)")
endif()

install(DIRECTORY
  launch
  docs
  experiments
  param
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
