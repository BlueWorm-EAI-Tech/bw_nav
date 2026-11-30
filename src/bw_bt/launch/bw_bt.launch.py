from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution([FindPackageShare('bw_bt'), 'config', 'bw_bt.yaml']),
            description='Path to the bw_bt YAML configuration',
        ),
        Node(
            package='bw_bt',
            executable='bw_bt_node',
            arguments=[LaunchConfiguration('config')],
            output='screen',
        ),
    ])
