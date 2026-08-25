"""Launch camera BEV, lidar perception, and planning-control from one config."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def _launch_nodes(context):
    profile = LaunchConfiguration("profile").perform(context)
    road_source = LaunchConfiguration("road_source").perform(context)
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
    mock_stop_after = ParameterValue(
        LaunchConfiguration("mock_stop_after_sec"), value_type=float
    )

    # road_source 로 **정확히 하나만** 띄운다. 둘 다 띄우면 같은 planning_lane 토픽에
    # 발행자가 둘 붙어 판제가 두 소스의 메시지를 번갈아 받는다 — 어느 쪽보다도 나쁘다.
    #
    #   cv  : bev_node (HSV 흰선·노란선). **기본값이고 지금까지의 동작 그대로다**
    #   sem : road_sem_node (학습 마스크). 같은 계약에 다섯 경로까지 채운다
    #
    # bev_node 는 planning_lane 말고 **/camera/tilt 도 발행**한다. sem 으로 바꾸면
    # 그게 사라지므로 camera_pose_hold 를 대신 띄운다 — 카메라 각도가 안 잡히면
    # 지면 투영과 BEV 가 통째로 어긋난다.
    if road_source == "sem":
        camera_nodes = [
            Node(
                package="amet_perception",
                executable="road_sem_node",
                name="amet_road_sem",
                output="screen",
                parameters=[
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
                "road_source",
                default_value="cv",
                choices=["cv", "sem"],
                description="planning_lane 을 낼 소스. 기본 cv 는 지금까지의 동작 그대로다",
            ),
            DeclareLaunchArgument(
                "road_model_path",
                default_value=PathJoinSubstitution([
                    FindPackageShare("amet_bringup"),
                    "models", "road_segmentation", "v4_real_mix", "best_ncnn_model",
                ]),
                description="road_source:=sem 일 때 쓸 NCNN 디렉터리",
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
                "mock_stop_after_sec",
                default_value="0.0",
                description="Stop mock input after N seconds; zero means never",
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )
