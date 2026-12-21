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
    traffic_light_source = LaunchConfiguration("traffic_light_source").perform(context)
    roi_preset = LaunchConfiguration("roi_preset").perform(context)
    hsv_preset = LaunchConfiguration("hsv_preset").perform(context)
    raw_start_camera_pose_hold = LaunchConfiguration(
        "start_camera_pose_hold"
    ).perform(context)
    if profile not in {"mock", "sim", "vehicle"}:
        raise RuntimeError(f"unsupported AMET profile: {profile}")
    if traffic_light_source not in {"off", "roi", "wontae"}:
        raise RuntimeError(f"unsupported traffic_light_source: {traffic_light_source}")
    if raw_start_camera_pose_hold not in {"true", "false"}:
        raise RuntimeError("start_camera_pose_hold must be true or false")
    start_camera_pose_hold = raw_start_camera_pose_hold == "true"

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

    # 판제 속도·회피 확인 파라미터는 시작 시 한 번만 읽고 콜백이 없어 ros2 param set이
    # 안 먹는다 — 트랙에서 속도를 바꾸려면 재실행해야 하므로 매번 config를 고치고
    # 재빌드하는 대신 여기서 바로 오버라이드한다. 값을 안 주면(기본 "") config/system.yaml
    # 값 그대로 쓴다.
    control_overrides = {}
    for name, cast in (
        ("cruise_speed_mps", float),
        ("corner_speed_mps", float),
        ("minimum_speed_mps", float),
        ("maximum_speed_mps", float),
        ("start_timeout_sec", float),
        ("test_creep_speed_mps", float),
        ("lane_loss_creep_speed_mps", float),
        ("corner_inside_ratio", float),
    ):
        raw = LaunchConfiguration(name).perform(context)
        if raw:
            control_overrides[name] = cast(raw)
    raw_controller_mode = LaunchConfiguration("controller_mode").perform(context)
    if raw_controller_mode:
        if raw_controller_mode not in {"stanley", "pure_pursuit"}:
            raise RuntimeError(
                "controller_mode must be stanley, pure_pursuit, or empty")
        control_overrides["controller_mode"] = raw_controller_mode
    raw_avoidance = LaunchConfiguration("enable_avoidance").perform(context)
    if raw_avoidance:
        if raw_avoidance not in {"true", "false"}:
            raise RuntimeError(
                f"enable_avoidance must be true/false or empty, got: {raw_avoidance}")
        control_overrides["enable_avoidance"] = raw_avoidance == "true"
    lidar_overrides = {}
    raw_camera_confirmation = LaunchConfiguration("require_camera_confirmation").perform(context)
    if raw_camera_confirmation:
        if raw_camera_confirmation not in {"true", "false"}:
            raise RuntimeError(
                f"require_camera_confirmation must be true/false or empty, got: "
                f"{raw_camera_confirmation}")
        lidar_overrides["require_camera_confirmation"] = raw_camera_confirmation == "true"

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
        road_config = config.parent / "sim" / "road_sem.yaml" if profile == "sim" else config
        if not road_config.is_file():
            raise RuntimeError(f"road configuration not found: {road_config}")
        camera_nodes = [
            Node(
                package="amet_perception",
                executable="road_sem_node",
                name="amet_road_sem",
                output="screen",
                parameters=[
                    str(road_config),
                    {
                        "output_topic": "/amet/perception/planning_lane",
                        "model_path": road_model_path,
                    },
                ],
            ),
        ]
        if start_camera_pose_hold:
            camera_nodes.append(Node(
                package="amet_perception",
                executable="camera_pose_hold",
                name="camera_pose_hold",
                output="screen",
                parameters=[str(config)],
            ))
    else:
        camera_nodes = [
            Node(
                package="amet_perception",
                executable="bev_node",
                name="amet_bev_sim_capture",
                output="screen",
                parameters=[str(config), {"bev_pitch_down_deg": 21.0 if profile == "vehicle" else 17.0}],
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

    # 출발선 GO 신호. wontae(원태)의 룰베 검출기를 기본으로 쓴다. roi(승현) 는
    # 폐기가 아니라 traffic_light_source:=roi 로 여전히 켤 수 있고, output
    # topic 이 기본 /traffic_light/green_flag 가 아니므로(비교용으로 분리)
    # 판제가 구독하는 이름으로 remap 한다.
    traffic_light_nodes = []
    if profile == "mock":
        traffic_light_source = "off"
    if traffic_light_source == "roi":
        traffic_light_nodes = [
            Node(
                package="amet_perception",
                executable="traffic_light_roi_node",
                name="traffic_light_roi",
                output="screen",
                remappings=[
                    ("/traffic_light/green_flag_roi", "/traffic_light/green_flag"),
                ],
                parameters=[{
                    "roi_preset": roi_preset,
                    "hsv_preset": hsv_preset,
                }],
            ),
        ]
    elif traffic_light_source == "wontae":
        traffic_light_nodes = [
            Node(
                package="amet_perception",
                executable="traffic_light_node",
                name="traffic_light_detector",
                output="screen",
            ),
        ]

    return [
        *camera_nodes,
        *traffic_light_nodes,
        Node(
            package="amet_lidar_perception",
            executable="lidar_obstacle_node",
            name="lidar_obstacle_detector",
            output="screen",
            parameters=[str(config), lidar_overrides],
        ),
        Node(
            package="amet_planning_control",
            executable="control_node",
            name="amet_planning_control",
            remappings=[("/cmd_vel", "/amet/mock/cmd_vel")] if profile == "mock" else [],
            output="screen",
            parameters=[str(config), {"enable_motion": enable_motion}, control_overrides],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "road_source",
                default_value="cv",
                choices=["cv", "sem"],
                description=(
                    "planning_lane 을 낼 소스. 기본 cv 는 지금까지의 동작 그대로이고, "
                    "sem 은 학습 마스크에서 다섯 경로까지 채운다"
                ),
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
                "traffic_light_source",
                default_value="wontae",
                choices=["off", "roi", "wontae"],
                description=(
                    "출발선 GO 신호 소스. wontae=원태의 룰베 검출기(기본), "
                    "roi=승현의 고정 ROI 검출기(green_flag_roi->green_flag로 "
                    "remap), off=신호등 노드 없이(start_timeout_sec:=0 과 "
                    "같이 쓰지 않으면 판제가 GO를 영원히 못 받는다)"
                ),
            ),
            DeclareLaunchArgument(
                "roi_preset", default_value="current",
                choices=["current", "wide", "wider"],
                description="traffic_light_source:=roi의 영상 ROI preset",
            ),
            DeclareLaunchArgument(
                "hsv_preset", default_value="measured",
                choices=["measured", "wontae"],
                description="traffic_light_source:=roi의 초록 HSV preset",
            ),
            DeclareLaunchArgument(
                "start_camera_pose_hold", default_value="true",
                choices=["true", "false"],
                description=(
                    "road_source:=sem에서 camera_pose_hold를 시작할지. 녹화 프로세스가 "
                    "이미 실행 중이면 false"
                ),
            ),
            DeclareLaunchArgument(
                "profile",
                default_value="sim",
                choices=["mock", "sim", "vehicle"],
                description="Select mock inputs, simulation camera or vehicle calibration",
            ),
            DeclareLaunchArgument(
                "enable_motion",
                default_value="false",
                choices=["true", "false"],
                description="Motion gate, disabled by default",
            ),
            DeclareLaunchArgument(
                "mock_stop_after_sec",
                default_value="0.0",
                description="Stop mock input after N seconds; zero means never",
            ),
            DeclareLaunchArgument(
                "cruise_speed_mps", default_value="",
                description="비우면 config/system.yaml 값 그대로. 트랙에서 속도만 바꿔 재실행할 때 씀",
            ),
            DeclareLaunchArgument(
                "corner_speed_mps", default_value="",
                description="비우면 config/system.yaml 값 그대로",
            ),
            DeclareLaunchArgument(
                "maximum_speed_mps", default_value="",
                description="비우면 config/system.yaml 값 그대로",
            ),
            DeclareLaunchArgument(
                "controller_mode", default_value="",
                choices=["", "stanley", "pure_pursuit"],
                description="비우면 config 값. 실제 /cmd_vel 제어기 선택",
            ),
            DeclareLaunchArgument(
                "corner_inside_ratio", default_value="",
                description="비우면 config 값. 0~1 코너 안쪽 차로 중심 블렌딩 비율",
            ),
            DeclareLaunchArgument(
                "require_camera_confirmation", default_value="",
                choices=["", "true", "false"],
                description=(
                    "비우면 config/system.yaml 값(true) 그대로. false로 주면 카메라 "
                    "검출기(detector.launch.py) 없이 LiDAR 단독 장애물 회피를 켠다 — "
                    "실환경에서 라바콘과 다른 물체를 구분 못 하니 빠른 테스트용으로만"
                ),
            ),
            DeclareLaunchArgument(
                "start_timeout_sec", default_value="",
                description=(
                    "신호등을 몇 초 기다릴지. 비우면 config 값(40, 40초 안에 초록이 "
                    "오면 그때, 안 오면 40초 뒤 자동 출발 — 인식 실패로 못 움직이는 "
                    "것보다 낫다는 판단). -1=초록이 latch 될 때까지 무한정, "
                    "0=신호등 보지 않고 즉시 출발(traffic_light_source:=off 와 함께)"
                ),
            ),
            DeclareLaunchArgument(
                "test_creep_speed_mps", default_value="",
                description=(
                    "**테스트 전용, 대회에서는 비워 둘 것.** 0보다 크면 출발 신호가 "
                    "열리자마자 차로 인지·장애물 검사를 건너뛰고 이 속도(m/s)로 "
                    "직진만 한다 — 원태 신호등 노드가 실제로 GO를 넘겨 바퀴를 "
                    "움직이는지 트랙 없이 확인할 때만 쓴다"
                ),
            ),
            DeclareLaunchArgument(
                "lane_loss_creep_speed_mps", default_value="",
                description=(
                    "주행 중 차로를 잃었을 때 마지막 조향을 유지할 저속(m/s). "
                    "비우면 config 값(0.10), 0이면 차로 상실 즉시 정지"
                ),
            ),
            DeclareLaunchArgument(
                "enable_avoidance", default_value="",
                choices=["", "true", "false"],
                description=(
                    "비우면 config 값(true). false로 주면 라이다가 무엇을 주든 항상 "
                    "중앙을 따르고 /obstacles 신선도도 요구하지 않는다 — 회피가 "
                    "의심스러울 때 인지·추종만 따로 시험한다"
                ),
            ),
            DeclareLaunchArgument(
                "minimum_speed_mps", default_value="",
                description=(
                    "코너·곡률 감속의 하한. 비우면 config 값(0.15). "
                    "0 이면 하한 없음"
                ),
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )
