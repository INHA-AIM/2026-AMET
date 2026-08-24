"""Launch camera BEV, lidar perception, and planning-control from one config."""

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
        / "system.yaml"
    )
    if not config.is_file():
        raise RuntimeError(f"integrated configuration not found: {config}")

    enable_motion = ParameterValue(
        LaunchConfiguration("enable_motion"), value_type=bool
    )
    mock_stop_after = ParameterValue(
        LaunchConfiguration("mock_stop_after_sec"), value_type=float
    )

    camera_nodes = [
        Node(
            package="amet_perception",
            executable="bev_node",
            name="amet_bev_sim_capture",
            output="screen",
            parameters=[str(config)],
        )
    ]
    if profile == "mock":
        # mock 은 센서를 흉내 내는 것이지 인지를 대신하는 게 아니다. 두 노드를 **함께**
        # 띄운다 — mock_sensors 가 카메라/스캔/odom/lane 을 내고, perception_node 가
        # 그걸 받아 `/amet/perception/state` 를 낸다.
        # 한때 교체로 바뀌면서 state 를 낼 노드가 사라져 mock_e2e 가 깨졌다
        # (2026-08-25: e2e_probe 가 `state=False` 로 잡았다).
        camera_nodes = [
            Node(
                package="amet_bringup",
                executable="amet_mock_sensors",
                name="amet_mock_sensors",
                output="screen",
                parameters=[str(config), {"stop_after_sec": mock_stop_after}],
            ),
            Node(
                package="amet_perception",
                executable="perception_node",
                name="amet_perception",
                output="screen",
                parameters=[str(config)],
            ),
        ]

    return [
        *camera_nodes,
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
            parameters=[str(config), {"enable_motion": enable_motion}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "profile",
                default_value="sim",
                choices=["mock", "sim", "vehicle"],
                description="Optional compatibility mode; all modes use config/system.yaml",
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
