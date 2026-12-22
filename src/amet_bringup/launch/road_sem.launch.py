"""Launch binary road Sem in a shadow-safe standalone process."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    profile = LaunchConfiguration("profile")
    parameters = PathJoinSubstitution(
        [FindPackageShare("amet_bringup"), "config", profile, "road_sem.yaml"]
    )
    return LaunchDescription([
        SetEnvironmentVariable("OMP_WAIT_POLICY", "passive"),
        DeclareLaunchArgument(
            "profile", default_value="vehicle", choices=["vehicle"]
        ),
        DeclareLaunchArgument(
            "model_path",
            default_value=PathJoinSubstitution([
                FindPackageShare("amet_bringup"),
                "models", "road_segmentation", "v4_real_mix", "best_ncnn_model",
            ]),
            description="YOLO26 semantic *_ncnn_model directory",
        ),
        DeclareLaunchArgument(
            "output_topic",
            default_value="/amet/perception/planning_lane_sem",
            description="Keep shadow topic until all activation gates pass",
        ),
        Node(
            package="amet_perception",
            executable="road_sem_node",
            name="amet_road_sem",
            output="screen",
            parameters=[
                parameters,
                {
                    "model_path": LaunchConfiguration("model_path"),
                    "output_topic": LaunchConfiguration("output_topic"),
                },
            ],
        ),
    ])
