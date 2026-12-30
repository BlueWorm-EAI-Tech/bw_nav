import atexit
import fcntl
import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from bw_utils.dds_scope import launch_scope
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.actions import SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def _lock_mapping(context):
    # mapping.sh already holds the lock through reconstruction and map publication.
    # Direct ros2 launch invocations must also exclude navigation.
    fd = os.environ.get('BW_MAPPING_LOCK_FD')
    path = Path.home() / '.ros/bw_nav/navigation.lock'
    if fd is not None and os.path.samestat(os.fstat(int(fd)), path.stat()):
        fcntl.flock(int(fd), fcntl.LOCK_EX | fcntl.LOCK_NB)
        return
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from nav_domain_manager import lock_session
    atexit.register(lock_session().close)


def generate_launch_description():
    fast_lio_share = get_package_share_directory("fast_lio")
    livox_share = get_package_share_directory("livox_ros_driver2")
    integration_share = get_package_share_directory("bw_fastlio_nav2")
    workspace = next((p for p in Path(integration_share).resolve().parents
                      if (p / "src").is_dir() and (p / "install.sh").is_file()),
                     Path(integration_share).resolve().parents[3])
    save_directory = LaunchConfiguration("save_directory")
    rviz = LaunchConfiguration("rviz")
    obstacle_grid = LaunchConfiguration("obstacle_grid")
    use_sim_time = LaunchConfiguration("use_sim_time")
    config_path = LaunchConfiguration("config_path")
    config_file = LaunchConfiguration("config_file")

    # MID-360, MID-360S and MID-360L use separate driver launches and configs.
    # install.sh selects the detected model; without it the default stays 360S.
    livox_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(livox_share, "launch_ROS2", "msg_MID360l_launch.py")
        )
    )

    fast_lio = Node(
        package="fast_lio",
        executable="fastlio_mapping",
        name="laser_mapping",
        output="screen",
        parameters=[
            PathJoinSubstitution([config_path, config_file]),
            {
                "use_sim_time": use_sim_time,
                "preprocess.blind": 0.0,
                # Always save the map inside this workspace, even when the
                # process is started from another directory.
                "map_file_path": str(workspace / "maps" / "mid360_map.pcd"),
            },
        ],
    )

    pgo = Node(
        package="fastlio_lc_pgo",
        executable="pgo_node",
        name="laserPGO",
        output="screen",
        parameters=[
            {
                "use_sim_time": False,
                "save_directory": save_directory,
                "cloud_topic": "/cloud_registered_body",
                "odom_topic": "/Odometry",
                "map_frame": "camera_init",
                "keyframe_meter_gap": 0.5,
                "keyframe_deg_gap": 10.0,
                "sc_dist_thres": 0.3,
                "sc_max_radius": 50.0,
                "historyKeyframeSearchRadius": 5.0,
                "historyKeyframeSearchTimeDiff": 30.0,
                "historyKeyframeSearchNum": 25,
                "loopClosureFrequency": 2.0,
                "graphUpdateFrequency": 1.0,
                "graphUpdateTimes": 5,
                "loopNoiseScore": 0.1,
                "loopFitnessScoreThreshold": 0.3,
                "vizmapFrequency": 0.2,
                "vizPathFrequency": 5.0,
                "mapviz_filter_size": 0.2,
                "speedFactor": 1.0,
            }
        ],
    )

    live_ground_grid = Node(
        package="bw_fastlio_nav2",
        executable="laser_map_ground_grid",
        name="live_patchwork_ground_segmentation",
        output="screen",
        condition=IfCondition(obstacle_grid),
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "input_topic": "/cloud_registered_body",
                "grid_topic": "/obstacle_grid_live",
                "ground_topic": "/ground_points_live",
                "obstacle_topic": "/obstacle_points_live",
                "voxel_leaf_size": 0.05,
                # /cloud_registered_body is the FAST-LIO body/IMU frame;
                # measured lidar height ~0.34 m minus 0.04412 m extrinsic z.
                "sensor_height": 0.296,
                "num_iter": 3,
                "num_lpr": 20,
                "num_min_points": 10,
                "seed_threshold": 0.12,
                "distance_threshold": 0.08,
                "min_range": 0.05,
                "max_range": 15.0,
                "uprightness_threshold": 0.866,
                "enable_reflected_noise_removal": False,
                "obstacle_min_height": 0.10,
                "obstacle_max_height": 1.80,
                "outlier_radius": 0.20,
                "outlier_min_neighbors": 3,
                "resolution": 0.05,
                "min_obstacle_neighbors": 3,
                "min_update_period_sec": 0.10,
            }
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(integration_share, "rviz", "mid360_pgo.rviz")],
        condition=IfCondition(rviz),
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "save_directory",
                default_value=str(workspace / "maps/pgo_session"),
                description="PGO keyframes, pose graph and optimized map output directory.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start RViz with raw and PGO map displays.",
            ),
            DeclareLaunchArgument(
                "obstacle_grid",
                default_value="true",
                description="Run Patchwork++ on live body-frame scans for visualization.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation clock.",
            ),
            DeclareLaunchArgument(
                "config_path",
                default_value=os.path.join(fast_lio_share, "config"),
                description="FAST-LIO configuration directory.",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value="mid360.yaml",
                description="FAST-LIO configuration file.",
            ),
            OpaqueFunction(function=_lock_mapping),
            SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID') or '42'),
            *launch_scope(),
            livox_driver,
            TimerAction(period=3.0, actions=[fast_lio]),
            TimerAction(period=4.0, actions=[live_ground_grid]),
            TimerAction(period=5.0, actions=[pgo, rviz_node]),
        ]
    )
