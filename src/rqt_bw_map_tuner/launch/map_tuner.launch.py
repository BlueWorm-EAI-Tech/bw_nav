"""Bring up the map tuner node together with the rqt panel."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    input_path = LaunchConfiguration("input_path")
    output_prefix = LaunchConfiguration("output_prefix")
    return LaunchDescription([
        DeclareLaunchArgument(
            "input_path", default_value="",
            description="Path to the 3D consistent PCD map"),
        DeclareLaunchArgument(
            "output_prefix", default_value="",
            description="Prefix used by the Save button (without extension)"),
        Node(
            package="bw_fastlio_nav2",
            executable="map_tuner",
            name="map_tuner",
            output="screen",
            parameters=[{
                "input_path": ParameterValue(input_path, value_type=str),
                "output_prefix": ParameterValue(
                    output_prefix, value_type=str),
            }],
        ),
        ExecuteProcess(
            cmd=["rqt", "--force-discover", "-s",
                 "rqt_bw_map_tuner/MapTuner"],
            output="screen",
        ),
    ])
