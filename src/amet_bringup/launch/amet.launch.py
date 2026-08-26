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
    if profile not in {"mock", "sim", "vehicle"}:
        raise RuntimeError(f"unsupported AMET profile: {profile}")
    if traffic_light_source not in {"off", "roi", "wontae"}:
        raise RuntimeError(f"unsupported traffic_light_source: {traffic_light_source}")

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
        ("corner_inside_deg", float),
        ("lane_hold_scale", float),
        ("avoid_margin_m", float),
        ("corridor_max_curvature", float),
        ("corridor_memory_sec", float),
        ("speed_preview_time_sec", float),
        ("speed_obstacle_slow_distance_m", float),
        ("speed_blend_softness_mps", float),
        ("maximum_acceleration_mps2", float),
        ("maximum_deceleration_mps2", float),
    ):
        raw = LaunchConfiguration(name).perform(context)
        if raw:
            control_overrides[name] = cast(raw)
    raw_label = LaunchConfiguration("run_label").perform(context)
    if raw_label:
        control_overrides["run_label"] = raw_label
    raw_governor = LaunchConfiguration("enable_speed_governor").perform(context)
    if raw_governor:
        if raw_governor not in {"true", "false"}:
            raise RuntimeError(
                f"enable_speed_governor must be true/false or empty, got: {raw_governor}")
        control_overrides["enable_speed_governor"] = raw_governor == "true"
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
        ]
        # 녹화 스크립트가 이미 camera_pose_hold 를 띄웠으면 또 띄우지 않는다.
        # 둘이 뜨면 같은 이름의 노드가 둘이라 `ros2 param get /camera_pose_hold`
        # 가 어느 쪽을 읽는지 알 수 없고, 런치를 내릴 때 녹화 쪽 각도까지 같이
        # 사라진다. 값 자체는 둘이 같다(둘 다 -0.261799 rad, 실측 확인).
        if LaunchConfiguration("start_camera_pose_hold").perform(context) != "false":
            camera_nodes.append(
                Node(
                    package="amet_perception",
                    executable="camera_pose_hold",
                    name="camera_pose_hold",
                    output="screen",
                    parameters=[str(config)],
                ),
            )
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

    # 출발선 GO 신호. 08-25 bag 재생 비교에서는 roi(승현)를 기본으로 골랐었지만,
    # 08-26 대회 트랙 실차 테스트에서 roi가 실제로 안 됐다(확정 안 됨/오검) —
    # wontae(원태) 쪽으로 기본을 바꾼다. roi는 폐기가 아니라 traffic_light_source:=roi
    # 로 여전히 켤 수 있으니, 다음에 재검증되면 언제든 되돌릴 수 있다.
    traffic_light_nodes = []
    if traffic_light_source == "roi":
        traffic_light_nodes = [
            Node(
                package="amet_perception",
                executable="traffic_light_roi_node",
                name="traffic_light_roi",
                output="screen",
                parameters=[{"roi_preset": LaunchConfiguration("roi_preset"),
                             "hsv_preset": LaunchConfiguration("hsv_preset")}],
                remappings=[
                    ("/traffic_light/green_flag_roi", "/traffic_light/green_flag"),
                ],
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
                    "출발선 GO 신호 소스. wontae=원태의 룰베 검출기(기본 — "
                    "2026-08-26 실차에서 roi가 안 돼서 전환함), "
                    "roi=승현의 고정 ROI 검출기(green_flag_roi->green_flag로 "
                    "remap, 재검증 전까지 기본 아님), off=신호등 노드 없이 "
                    "(start_timeout_sec:=0 과 같이 쓰지 않으면 판제가 GO를 "
                    "영원히 못 받는다)"
                ),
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
                "test_creep_speed_mps", default_value="",
                description=(
                    "**테스트 전용, 대회에서는 비워 둘 것.** 0보다 크면 출발 신호가 "
                    "열리자마자 차로 인지·장애물 검사를 건너뛰고 이 속도(m/s)로 "
                    "직진만 한다 — 원태 신호등 노드가 실제로 GO를 넘겨 바퀴를 "
                    "움직이는지 트랙 없이 확인할 때만 쓴다"
                ),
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
                    "신호등을 몇 초 기다릴지. 비우면 config 값(-1, 초록까지 무한정). "
                    "-1=초록이 latch 될 때까지 무한정(대회 본주행, 기본), "
                    "0=신호등 보지 않고 즉시 출발(traffic_light_source:=off 와 함께), "
                    "5=5초 안에 초록이 오면 그때, 안 오면 5초 뒤 출발 — 인식 실패 시에도 "
                    "주행 시험을 계속하고 싶을 때만 명시적으로 준다"
                ),
            ),
            DeclareLaunchArgument(
                "corridor_max_curvature", default_value="",
                description=(
                    "코리도가 시사하는 곡률이 이보다 급하면(1/m) 인지 오류로 보고 "
                    "버린다. 비우면 config 값(2.022 = 차의 최대 곡률). 0 이면 검사를 "
                    "끈다 — 08-26 bag 에서 이 검사가 걸러내는 프레임이 7.8% 이고, "
                    "코리도가 직각처럼 꺾여 나오는 프레임의 100% 다"),
            ),
            DeclareLaunchArgument(
                "corridor_memory_sec", default_value="",
                description=(
                    "버린 코리도 자리를 직전 것으로 몇 초까지 메울지. 비우면 config "
                    "값(0.5). 0 이면 한 프레임만 쥔다. 시간 융합은 미리보기를 늘리지 "
                    "못한다 — 과거 관측점은 자차가 전진한 만큼 가까워진다. 이건 "
                    "튀는 프레임을 메우는 장치다"),
            ),
            DeclareLaunchArgument(
                "enable_speed_governor", default_value="",
                choices=["", "true", "false"],
                description=(
                    "동적 속도 조절기. 비우면 config 값(true). 곡률·가시거리·도로폭·"
                    "장애물을 소프트민으로 섞어 쉬운 곳에서는 maximum_speed_mps 까지 "
                    "올리고 어려운 곳에서 내린다. false 면 예전 규칙(조향 곡률만)"),
            ),
            DeclareLaunchArgument(
                "speed_preview_time_sec", default_value="",
                description="보이는 거리를 몇 초로 칠지. 비우면 config 값(2.0). 크면 보수적",
            ),
            DeclareLaunchArgument(
                "speed_obstacle_slow_distance_m", default_value="",
                description="이 거리 안의 콘에만 감속. 비우면 config 값(0.80)",
            ),
            DeclareLaunchArgument(
                "speed_blend_softness_mps", default_value="",
                description="소프트민의 부드러움. 비우면 config 값(0.10). 크면 뭉근하고 조금 느림",
            ),
            DeclareLaunchArgument(
                "maximum_acceleration_mps2", default_value="",
                description=(
                    "비우면 config 값(0.60). 08-26 bag 에서 명령 속도가 예전 한계 "
                    "0.25 에 27.4% 프레임 붙어 있었다 — 한계가 곧 랩타임이었다. "
                    "쉬운 구간을 살리려면 이 값이 커야 한다"),
            ),
            DeclareLaunchArgument(
                "maximum_deceleration_mps2", default_value="",
                description="비우면 config 값(0.90). 가속보다 크게 둔다 — 줄이는 쪽이 안전하다",
            ),
            DeclareLaunchArgument(
                "start_camera_pose_hold", default_value="true",
                choices=["true", "false"],
                description=(
                    "road_source:=sem 일 때 camera_pose_hold 를 띄울지. 녹화 "
                    "스크립트가 이미 띄웠으면 false — run.sh 가 자동으로 판단해서 "
                    "넘긴다. 둘이 뜨면 같은 이름의 노드가 둘이 된다"),
            ),
            DeclareLaunchArgument(
                "run_label", default_value="",
                description=(
                    "이번 주행이 무슨 설정이었는지 한 줄. /amet/run_config 로 "
                    "발행돼 bag 에 남는다 — 녹화를 띄워 둔 채 옵션만 바꿔 여러 번 "
                    "달릴 때 구간을 구분하는 유일한 방법이다"),
            ),
            DeclareLaunchArgument(
                "hsv_preset", default_value="measured",
                choices=["measured", "wontae"],
                description=(
                    "초록불 HSV 구간. measured=08-25 bag 실측(H 26~88 S>=150 V>=185), "
                    "wontae=원태가 손으로 딴 값(H 20~78 S>=152 V>=205). 둘 다 같은 "
                    "시각에 latch 하고, wontae 쪽이 조금 더 보수적이다"),
            ),
            DeclareLaunchArgument(
                "roi_preset", default_value="current",
                choices=["current", "wide", "wider"],
                description=(
                    "신호등을 찾는 창. current=08-25 실측 램프 위치에 맞춘 좁은 창"
                    "(기본, 오검 최소). 새 세팅에서 램프가 창을 벗어나 인식이 안 "
                    "되면 wide 로 넓힌다 — 넓히면 관중석과 형광 라바콘이 같이 "
                    "들어와 오검이 19 -> 48 프레임으로 는다"),
            ),
            DeclareLaunchArgument(
                "corner_inside_deg", default_value="",
                description=(
                    "코너에서 안쪽 선을 노리기 시작하는 코리도 방위각(도). 비우면 "
                    "config 값(20). 0 이면 항상 도로 중앙. 20 도를 넘으면 안쪽으로 "
                    "한 칸, 40 도를 넘으면 두 칸을 목표로 잡는다 — 바깥으로 밀린 뒤 "
                    "되돌리는 것보다 처음부터 안쪽에 붙는 편이 싸기 때문. "
                    "떨면 30 으로 올리거나 0 으로 꺼서 원인을 가른다"
                ),
            ),
            DeclareLaunchArgument(
                "lane_hold_scale", default_value="",
                description=(
                    "선을 바꿀 때 경유 칸에 머무는 시간의 배율. 비우면 config 값(1.0). "
                    "0 이면 경유 없이 곧바로 목표 칸으로 간다(이전 동작). 실제 점유 "
                    "시간은 속도에 반비례한다 — v=0.30 이면 1.75 s, v=0.60 이면 0.88 s"
                ),
            ),
            DeclareLaunchArgument(
                "avoid_margin_m", default_value="",
                description=(
                    "장애물을 확실히 비켜가려고 최소 여유에 더 얹는 값(m). 비우면 "
                    "config 값(0.06). 0 이면 문턱을 간신히 넘는 선도 통과로 쳐서 "
                    "중앙선을 유지한 채 콘을 스친다 — 실차에서 실제로 그랬다"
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
