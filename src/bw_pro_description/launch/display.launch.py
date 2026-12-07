from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


SUPPORTED_ROBOT_MODELS = ("pro_1_0", "pro_2_0")


def as_bool(value):
    return value.strip().lower() in {"1", "true", "yes", "on"}


def launch_robot(context, package_share):
    robot_model = LaunchConfiguration("robot_model").perform(context).lower()
    model_override = LaunchConfiguration("model").perform(context)

    if robot_model not in SUPPORTED_ROBOT_MODELS:
        raise ValueError(
            f"Unsupported robot model '{robot_model}'. Choose one of: "
            + ", ".join(SUPPORTED_ROBOT_MODELS)
        )

    if model_override:
        model = Path(model_override)
    elif robot_model == "pro_2_0" and not as_bool(
        LaunchConfiguration("use_high_resolution").perform(context)
    ):
        model = package_share / "urdf" / "pro_2_0_fast.urdf"
    else:
        model = package_share / "urdf" / f"{robot_model}.urdf"

    gui = LaunchConfiguration("gui")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config_override = LaunchConfiguration("rviz_config").perform(context)
    rviz_config = Path(
        rviz_config_override
        or package_share / "rviz" / f"{robot_model}.rviz"
    )
    robot_description = ParameterValue(
        Command(["xacro ", str(model)]),
        value_type=str,
    )

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            name="joint_state_publisher_gui",
            output="screen",
            condition=IfCondition(gui),
            arguments=[str(model)],
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            output="screen",
            condition=UnlessCondition(gui),
            arguments=[str(model)],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", str(rviz_config)],
            condition=IfCondition(use_rviz),
        ),
    ]


def generate_launch_description():
    package_share = Path(get_package_share_directory("bw_pro_description"))

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_model",
                default_value="pro_2_0",
                choices=list(SUPPORTED_ROBOT_MODELS),
                description="Pro robot model",
            ),
            DeclareLaunchArgument(
                "model",
                default_value="",
                description="Optional absolute URDF or Xacro path overriding robot_model",
            ),
            DeclareLaunchArgument(
                "use_high_resolution",
                default_value="false",
                description="Use the full-resolution pro_2_0 model",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Start the joint state publisher GUI",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz2",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value="",
                description="Optional RViz2 configuration overriding robot_model",
            ),
            OpaqueFunction(function=launch_robot, args=[package_share]),
        ]
    )
