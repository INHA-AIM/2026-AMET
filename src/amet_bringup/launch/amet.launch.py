"""Launch camera perception, lidar perception, and planning-control."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _launch_nodes(context):
    profile = LaunchConfiguration("profile").perform(context)
    road_source = LaunchConfiguration("road_source").perform(context)
    road_model_path = LaunchConfiguration("road_model_path").perform(context)
    detector_model_path = LaunchConfiguration("detector_model_path").perform(context)
    if profile not in {"mock", "sim", "vehicle"}:
        raise RuntimeError(f"unsupported AMET profile: {profile}")

    config = (
        Path(get_package_share_directory("amet_bringup"))
        / "config"
        / "system.yaml"
    )
    if not config.is_file():
        raise RuntimeError(f"integrated configuration not found: {config}")

    profile_config = config.parent / profile
    road_config = profile_config / "road_sem.yaml"
    detector_config = profile_config / "detector.yaml"
    enable_motion = ParameterValue(
        LaunchConfiguration("enable_motion"), value_type=bool
    )
    mock_stop_after = ParameterValue(
        LaunchConfiguration("mock_stop_after_sec"), value_type=float
    )

    if road_source == "sem":
        camera_nodes = [
            Node(
                package="amet_perception",
                executable="road_sem_node",
                name="amet_road_sem",
                output="screen",
                parameters=[
                    str(road_config),
                    str(config),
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
    else:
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

    detector_nodes = []
    if profile != "mock":
        detector_nodes.append(
            Node(
                package="amet_perception",
                executable="detector_node",
                name="amet_detector",
                output="screen",
                condition=IfCondition(LaunchConfiguration("enable_detector")),
                parameters=[
                    str(detector_config),
                    {
                        "model_path": detector_model_path,
                        "ncnn_threads": ParameterValue(
                            LaunchConfiguration("detector_threads"), value_type=int
                        ),
                    },
                ],
            )
        )

    return [
        *camera_nodes,
        *detector_nodes,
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
                "road_source",
                default_value="cv",
                choices=["cv", "sem"],
                description="Source for /amet/perception/planning_lane",
            ),
            DeclareLaunchArgument(
                "road_model_path",
                default_value=PathJoinSubstitution([
                    FindPackageShare("amet_bringup"),
                    "models", "road_segmentation", "real_mix_v1", "best_ncnn_model",
                ]),
                description="NCNN directory used by semantic road perception",
            ),
            DeclareLaunchArgument(
                "enable_detector",
                default_value="true",
                choices=["true", "false"],
                description="Run the camera object detector",
            ),
            DeclareLaunchArgument(
                "detector_model_path",
                default_value=PathJoinSubstitution([
                    FindPackageShare("amet_bringup"),
                    "models", "object_detection", "v15_refined", "best_ncnn_model",
                ]),
                description="NCNN directory used by the object detector",
            ),
            DeclareLaunchArgument(
                "detector_threads",
                default_value="2",
                description="NCNN worker threads for the object detector",
            ),
            DeclareLaunchArgument(
                "profile",
                default_value="sim",
                choices=["mock", "sim", "vehicle"],
                description="Configuration profile",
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
