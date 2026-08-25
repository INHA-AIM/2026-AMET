"""Run road_binary_v3 for visualization without publishing planning output."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    parameters = PathJoinSubstitution(
        [FindPackageShare("amet_bringup"), "config", "sim", "road_sem.yaml"]
    )
    return LaunchDescription([
        SetEnvironmentVariable("OMP_WAIT_POLICY", "passive"),
        DeclareLaunchArgument(
            "model_path",
            default_value="/runs/semantic/road_binary_v3/weights/best_ncnn_model",
            description="road_binary_v3 NCNN directory mounted read-only from workspace runs",
        ),
        Node(
            package="amet_perception",
            executable="road_sem_node",
            name="amet_road_sem_v3_validation",
            output="screen",
            parameters=[
                parameters,
                {
                    "model_path": LaunchConfiguration("model_path"),
                    "publish_planning_output": False,
                    "publish_corridor_output": False,
                    "cv_fallback_enabled": False,
                    "publish_debug_image": True,
                },
            ],
        ),
    ])
