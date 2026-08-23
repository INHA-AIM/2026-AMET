"""검출기만 단독으로 띄운다 — 시뮬에서 동작·부하 확인용.

    # 시뮬 (내참이 실차와 다르다)
    ros2 launch amet_bringup detector.launch.py profile:=sim \
        model_path:=$PWD/data/exports/detect-cones_v9_ncnn_model

    # 실차
    ros2 launch amet_bringup detector.launch.py profile:=vehicle \
        model_path:=/opt/amet/detect-cones_v9_ncnn_model

무엇을 보나
-----------
* ``/amet/perception/state``   판제가 소비하는 계약 (콘 방위·거리, 신호등 색)
* ``/amet_detector/latency``   전처리/추론/후처리 시간 (5 초마다 JSON)
* ``/amet_detector/debug/compressed``  박스를 그린 이미지 (기본 켜짐)

부하가 궁금하면 latency 토픽만 봐도 된다. ``total_ms_median`` 이 66.7 을 넘으면
노드가 경고 로그를 낸다.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    profile = LaunchConfiguration("profile")
    model_path = LaunchConfiguration("model_path")
    debug_image = LaunchConfiguration("debug_image")

    params = PathJoinSubstitution(
        [FindPackageShare("amet_bringup"), "config", profile, "detector.yaml"]
    )

    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="sim",
                              choices=["sim", "vehicle", "mock"],
                              description="내참이 프로파일마다 다르다. 틀리면 거리·방위가 어긋난다"),
        DeclareLaunchArgument("model_path", description="NCNN 디렉터리 (*_ncnn_model 로 끝나야 함)"),
        DeclareLaunchArgument("debug_image", default_value="true",
                              description="박스를 그린 이미지를 발행할지"),
        Node(
            package="amet_perception",
            executable="detector_node",
            name="amet_detector",
            output="screen",
            parameters=[params, {
                "model_path": model_path,
                "publish_debug_image": debug_image,
            }],
        ),
    ])
