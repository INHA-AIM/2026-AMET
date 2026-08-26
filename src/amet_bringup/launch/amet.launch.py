"""Launch camera BEV, lidar perception, and planning-control from one config."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _launch_nodes(context):
    profile = LaunchConfiguration("profile").perform(context)
    road_model_path = LaunchConfiguration("road_model_path").perform(context)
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
    start_timeout_sec = ParameterValue(
        LaunchConfiguration("start_timeout_sec"), value_type=float
    )
    mock_stop_after = ParameterValue(
        LaunchConfiguration("mock_stop_after_sec"), value_type=float
    )

    camera_nodes = [
        Node(
            package="amet_perception",
            executable="road_sem_node",
            name="amet_road_sem",
            output="screen",
            parameters=[
                str(config),
                str(
                    Path(get_package_share_directory("amet_bringup"))
                    / "config"
                    / profile
                    / "road_sem.yaml"
                ),
                {
                    "output_topic": "/amet/perception/planning_lane",
                    "model_path": road_model_path,
                },
            ],
        ),
        Node(
            package="amet_perception",
            executable="camera_pose_hold",
            name="camera_pose_hold",
            output="screen",
            parameters=[str(config)],
        ),
    ]
    if profile == "mock":
        camera_nodes = [
            Node(
                package="amet_bringup",
                executable="amet_mock_sensors",
                name="amet_mock_sensors",
                output="screen",
                parameters=[str(config), {"stop_after_sec": mock_stop_after}],
            )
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
            parameters=[
                str(config),
                {
                    "enable_motion": enable_motion,
                    "start_timeout_sec": start_timeout_sec,
                },
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            SetEnvironmentVariable("OMP_WAIT_POLICY", "passive"),
            DeclareLaunchArgument(
                "road_model_path",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("amet_bringup"),
                        "models",
                        "road_segmentation",
                        "real_mix_v1",
                        "best_ncnn_model",
                    ]
                ),
                description="NCNN road semantic model directory",
            ),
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
                "start_timeout_sec",
                default_value="-1.0",
                description=(
                    "Seconds to wait for a confirmed GREEN before motion. Default "
                    "-1 waits forever for GREEN and starts the moment it arrives on "
                    "the perception topic -- no time-based auto-start. 0 starts "
                    "immediately without checking the light. A positive value "
                    "starts on GREEN or after that many seconds, whichever comes "
                    "first (for testing without a working light)."
                ),
            ),
            DeclareLaunchArgument(
                "mock_stop_after_sec",
                default_value="0.0",
                description="Stop mock input after N seconds; zero means never",
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )
