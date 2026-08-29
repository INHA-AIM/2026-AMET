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
        # 기본은 레포에 들어 있는 real_mix_v1 이다 (실차 40% + 시뮬 60% 혼합 학습).
        # 다른 모델을 쓰려면 model_path:=… 로 덮어쓴다. share 로 설치되므로
        # 실행 위치와 빌드 방식에 상관없이 풀린다.
        DeclareLaunchArgument(
            "model_path",
            default_value=PathJoinSubstitution([
                FindPackageShare("amet_bringup"),
                "models", "road_segmentation", "real_mix_v1", "best_ncnn_model",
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
