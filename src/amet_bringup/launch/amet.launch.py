"""Launch the AMET pipeline from one of the tracked runtime profiles."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_nodes(context):
    profile = LaunchConfiguration("profile").perform(context)
    if profile not in {"mock", "sim", "vehicle"}:
        raise RuntimeError(f"unsupported AMET profile: {profile}")

    config = (
        Path(get_package_share_directory("amet_bringup"))
        / "config"
        / profile
        / "system.yaml"
    )
    if not config.is_file():
        raise RuntimeError(f"profile configuration not found: {config}")

    enable_motion = ParameterValue(
        LaunchConfiguration("enable_motion"), value_type=bool
    )
    mock_stop_after = ParameterValue(
        LaunchConfiguration("mock_stop_after_sec"), value_type=float
    )
    common_parameters = [str(config), {"enable_motion": enable_motion}]
    nodes = [
        Node(
            package="amet_perception",
            executable="perception_node",
            name="amet_perception",
            output="screen",
            parameters=[str(config)],
        ),
        Node(
            package="amet_lidar_perception",
            executable="lidar_obstacle_node",
            name="lidar_obstacle_detector",
            output="screen",
            parameters=[str(config)],
        ),
        Node(
            package="amet_planning_control",
            executable="control_node",
            name="amet_planning_control",
            output="screen",
            parameters=common_parameters,
        ),
    ]
    if profile == "mock":
        nodes.insert(
            0,
            Node(
                package="amet_bringup",
                executable="amet_mock_sensors",
                name="amet_mock_sensors",
                output="screen",
                parameters=[str(config), {"stop_after_sec": mock_stop_after}],
            ),
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "profile",
                default_value="sim",
                description="Runtime profile: mock, sim, or vehicle",
            ),
            DeclareLaunchArgument(
                "enable_motion",
                default_value="false",
                choices=["true", "false"],
                description="Explicit motion safety gate",
            ),
            DeclareLaunchArgument(
                "mock_stop_after_sec",
                default_value="0.0",
                description="Stop mock input after N seconds; zero means never",
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )
