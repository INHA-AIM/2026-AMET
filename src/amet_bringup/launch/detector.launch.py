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
* ``/amet_detector/camera_obstacles``  LiDAR와 분리된 카메라 장애물 shadow 출력
* ``/amet_detector/latency``   전처리/추론/후처리 시간 (5 초마다 JSON)
* ``/amet_detector/debug/compressed``  박스를 그린 이미지 (기본 켜짐)

    # 부하 상황에서 스레드를 낮춰 볼 때 (기본 0 = 자동 감지)
    ros2 launch amet_bringup detector.launch.py profile:=vehicle \
        model_path:=/opt/amet/best_ncnn_model ncnn_threads:=2

부하가 궁금하면 latency 토픽만 봐도 된다. ``total_ms_median`` 이 66.7 을 넘으면
노드가 경고 로그를 낸다.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    profile = LaunchConfiguration("profile")
    model_path = LaunchConfiguration("model_path")
    debug_image = LaunchConfiguration("debug_image")
    ncnn_threads = LaunchConfiguration("ncnn_threads")

    params = PathJoinSubstitution(
        [FindPackageShare("amet_bringup"), "config", profile, "detector.yaml"]
    )

    return LaunchDescription([
        # **OpenMP 는 라이브러리 로드 시점에 이 값을 읽는다** — 프로세스가 시작된 뒤에는
        # 바꿀 수 없어서 여기서 설정한다. active(기본)면 유휴 스레드가 스핀하며 코어를
        # 먹어서, 스레드가 가용 코어보다 많을 때 320 ms vs 33 ms 로 벌어진다(s2-runbook 6.6).
        # 스레드 수를 정확히 맞추면 차이가 거의 없으므로(21.4 vs 22.5 ms) 손해 없는 안전망이다.
        DeclareLaunchArgument("omp_wait_policy", default_value="passive",
                              choices=["passive", "active"],
                              description="가용 코어를 예측할 수 없을 때의 안전망"),
        SetEnvironmentVariable("OMP_WAIT_POLICY", LaunchConfiguration("omp_wait_policy")),
        DeclareLaunchArgument("profile", default_value="sim",
                              choices=["sim", "vehicle", "mock"],
                              description="내참이 프로파일마다 다르다. 틀리면 거리·방위가 어긋난다"),
        DeclareLaunchArgument("model_path", description="NCNN 디렉터리 (*_ncnn_model 로 끝나야 함)"),
        DeclareLaunchArgument("debug_image", default_value="true",
                              description="박스를 그린 이미지를 발행할지"),
        # 프로파일 yaml 은 모두 0(자동)이다. 다른 노드가 코어를 점유하면 자동 감지가
        # 과대 추정하므로(s2-runbook §8.4) 실측 때 여기서 낮춘다.
        DeclareLaunchArgument("ncnn_threads", default_value="0",
                              description="0=자동. 부하 상황에서 3/2/1 로 낮춰 본다"),
        Node(
            package="amet_perception",
            executable="detector_node",
            name="amet_detector",
            output="screen",
            parameters=[params, {
                "model_path": model_path,
                "publish_debug_image": debug_image,
                "ncnn_threads": ParameterValue(ncnn_threads, value_type=int),
            }],
        ),
    ])
