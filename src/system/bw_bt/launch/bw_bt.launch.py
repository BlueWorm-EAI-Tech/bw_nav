from pathlib import Path
from bw_utils.dds_scope import launch_scope

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml


def resolve_robot_sn(config):
    values = yaml.safe_load(Path(config).read_text(encoding='utf-8'))
    override = values.get('robot_sn')
    if override not in (None, ''):
        return str(override)
    from bw_utils.sn_utils import get_robot_sn
    return get_robot_sn()


def launch_setup(context):
    config = LaunchConfiguration('config').perform(context)
    return [*launch_scope(bridge=True), Node(
        package='bw_bt',
        executable='bw_bt_node',
        arguments=[config, resolve_robot_sn(config)],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution([FindPackageShare('bw_bt'), 'config', 'bw_bt.yaml']),
            description='Path to the bw_bt YAML configuration',
        ),
        OpaqueFunction(function=launch_setup),
    ])
