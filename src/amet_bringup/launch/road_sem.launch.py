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
            "profile", default_value="sim", choices=["sim", "vehicle", "mock"]
        ),
        DeclareLaunchArgument("model_path", description="YOLO26 semantic *_ncnn_model directory"),
        DeclareLaunchArgument(
            "output_topic",
            default_value="/amet/perception/planning_lane_sem",
            description="Keep shadow topic until all activation gates pass",
        ),
        DeclareLaunchArgument(
            "corridor_topic",
            default_value="/amet/perception/road_corridor",
            description="Compact shadow corridor; never aliases the active legacy topic",
        ),
        DeclareLaunchArgument(
            "boundary_source",
            default_value="white",
            choices=["white", "semantic"],
            description="A/B source for the five legacy white_* path fields",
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
                    "boundary_source": LaunchConfiguration("boundary_source"),
                    "corridor_topic": LaunchConfiguration("corridor_topic"),
                },
            ],
        ),
    ])
