"""3D 정답(콘/신호등 pose+size)을 카메라 이미지 픽셀로 투영한다 (ROS 비의존).

``src/amet_perception/amet_perception/opencv/bev.py`` 의 카메라 내부/외부 파라미터와
``ground_to_pixel`` 유도를 그대로 따르되, 두 가지를 일반화한다.

* bev.py 는 시뮬 설정과 같은 pitch 상수(``CAMERA_PITCH_DOWN_DEG = 15``)를 쓴다. 여기서는
  프레임마다 다를 수 있는 ``/joint_states`` 의 **실측 tilt 값**을 받는다 — 자동 라벨은
  그 순간의 실제 각도로 투영해야 정확하다.
* bev.py 는 지면(z=0) 위 점 하나만 투영한다. 여기서는 물체의 3D 바운딩박스 8개 꼭짓점을
  투영해서 2D bbox 를 얻는다.

좌표계
------
world       : 시뮬 월드 좌표 (평지, z-up).
vehicle base: base_footprint. +X 전방, +Y 좌측, +Z 상방. 차량 pose(x,y,yaw)로 world 에서 변환.
camera optical: +X 우측, +Y 하방, +Z 전방(광축). base 에서 tilt 로 변환.

pan 은 이 프로젝트에서 항상 0 으로 커맨드되고(``config/sim/system.yaml`` 의
``pan_right_deg: 0.0``), ``pan_joint_sign`` 도 아직 미확정이라 여기서는 pan 회전을
모델링하지 않는다. 실측 pan 이 0 에서 크게 벗어나면 호출자가 경고해야 한다
(``PAN_WARN_TOLERANCE_RAD`` 참고).
"""

import math

# ------------------------------------------------------------------
# 카메라 내부 파라미터 — opencv/bev.py 의 유도를 그대로 복제.
# (그 모듈은 ROS/cv2 를 최상단에서 import 해서, 상수만 쓰려고 거기서 가져오면
#  이 순수 로직 모듈에 불필요한 의존성이 딸려온다.)
# physicar-sim model.sdf: horizontal_fov = 1.7453 rad, width=480, height=360
# ------------------------------------------------------------------
IMAGE_WIDTH = 480
IMAGE_HEIGHT = 360
HFOV_RAD = 1.7453

FX = IMAGE_WIDTH / (2.0 * math.tan(HFOV_RAD / 2.0))
FY = FX  # Gazebo perspective camera, square pixel 가정
CX = IMAGE_WIDTH / 2.0
CY = IMAGE_HEIGHT / 2.0

# 카메라 마운트 (base_footprint 기준, m) — physicar model.sdf 의 운동학 체인 그대로.
#
#   base_footprint --(0.050, 0, 0.1195)--> camera_pan_joint
#                  --(0.025, 0, 0.013)---> camera_tilt_joint      <- 여기서 틸트 회전
#                  --(0.030, 0, 0.014)---> camera_link
#
# 광학 중심이 **틸트축에서 33 mm 떨어져 있어** 틸트하면 함께 호를 그린다. 각도만 돌리고
# 위치를 고정하면 틀린다 — 틸트 0deg 와 15deg 사이에서 높이가 8.1 mm 차이 난다.
CAMERA_TILT_PIVOT = (0.050 + 0.025, 0.0, 0.1195 + 0.013)
CAMERA_TILT_ARM = (0.030, 0.0, 0.014)

#: 기존 상수. 15deg 로 계산된 값이었다(2026-08-23 SDF 체인으로 검산, 오차 0.2 mm).
#: 지금은 :func:`camera_position_for_pitch` 가 각도별로 계산하므로 참고용으로만 남긴다.
CAMERA_POSITION = (0.107583, 0.0, 0.138362)


def camera_position_for_pitch(pitch_down_rad):
    """틸트 각도에 맞는 광학 중심 위치 ``(x, y, z)`` — base_footprint 기준.

    왜 함수인가: 예전에는 상수 하나였는데 **그 값은 틸트 15deg 로 계산된 것**이었다.
    우리 데이터가 전부 15deg 라 맞아떨어졌지만, 각도를 바꾸면 조용히 틀어진다
    (20deg 에서 3.0 mm, 0deg 에서 8.1 mm). 각도는 노드 파라미터로 바꿀 수 있으므로
    상수로 두면 언젠가 라벨이 이유 없이 나빠진다.
    """
    c, s = math.cos(pitch_down_rad), math.sin(pitch_down_rad)
    ax, _, az = CAMERA_TILT_ARM
    px, py, pz = CAMERA_TILT_PIVOT
    return (px + ax * c + az * s, py, pz - ax * s + az * c)

#: 실측 pan 이 이 값(rad)을 넘으면 투영이 부정확할 수 있다고 경고해야 한다.
PAN_WARN_TOLERANCE_RAD = math.radians(1.0)


def tilt_joint_to_pitch_down_rad(tilt_joint_rad):
    """``/joint_states`` 의 ``camera_tilt_joint`` 값을 카메라 pitch-down 각(rad)으로.

    시뮬 SDF 의 joint 축이 ``(0, -1, 0)`` 이라(``opencv/bev.py`` 주석 참고),
    joint 값 부호와 "아래로 숙인 각도" 부호가 반대다: ``pitch_down = -joint``.

    검증된 예 (``opencv/bev.py`` 주석, 2026-08-20 시뮬 실측 계열):
    joint ≈ -0.258631 rad → pitch_down ≈ +0.258631 rad (약 14.818deg 아래).
    """
    return -float(tilt_joint_rad)


def build_base_from_optical_axes(pitch_down_rad):
    """optical 좌표축(x/y/z axis)을 base 좌표로 표현한 3x3 행렬(행 우선 튜플의 튜플).

    ``opencv/bev.py`` 의 ``build_optical_to_base_rotation`` 과 동일한 유도.
    반환값은 열이 [x_axis, y_axis, z_axis] 인 회전행렬 R (base_from_optical),
    즉 ``point_base = R @ point_optical``.
    """
    c = math.cos(pitch_down_rad)
    s = math.sin(pitch_down_rad)

    # optical +X = base -Y (차량 우측)
    x_axis = (0.0, -1.0, 0.0)
    # optical +Y = 하방
    y_axis = (-s, 0.0, -c)
    # optical +Z = 전방(광축), pitch_down 만큼 아래로 기움
    z_axis = (c, 0.0, -s)

    # 행렬 R 의 열이 x_axis/y_axis/z_axis 이므로, 행 i 는 각 axis 의 i번째 성분.
    return (
        (x_axis[0], y_axis[0], z_axis[0]),
        (x_axis[1], y_axis[1], z_axis[1]),
        (x_axis[2], y_axis[2], z_axis[2]),
    )


def _mat_transpose_mul(rot, vec):
    """``rot.T @ vec`` (rot 은 3x3 튜플의 튜플, vec 은 길이 3 튜플)."""
    return (
        rot[0][0] * vec[0] + rot[1][0] * vec[1] + rot[2][0] * vec[2],
        rot[0][1] * vec[0] + rot[1][1] * vec[1] + rot[2][1] * vec[2],
        rot[0][2] * vec[0] + rot[1][2] * vec[1] + rot[2][2] * vec[2],
    )


def world_to_base(world_point, vehicle_pose):
    """world 좌표 점을 vehicle base_footprint 좌표로.

    Args:
        world_point: ``(x, y, z)``.
        vehicle_pose: ``(x, y, z, yaw)`` — world 기준 차량 pose.
    """
    wx, wy, wz = world_point
    vx, vy, vz, vyaw = vehicle_pose
    dx, dy, dz = wx - vx, wy - vy, wz - vz
    c, s = math.cos(vyaw), math.sin(vyaw)
    return (dx * c + dy * s, -dx * s + dy * c, dz)


def base_to_optical(base_point, pitch_down_rad):
    """base 좌표 점을 camera optical 좌표로."""
    rot = build_base_from_optical_axes(pitch_down_rad)
    cam = camera_position_for_pitch(pitch_down_rad)
    relative = (
        base_point[0] - cam[0],
        base_point[1] - cam[1],
        base_point[2] - cam[2],
    )
    return _mat_transpose_mul(rot, relative)


# 시뮬 카메라는 **이상적인 핀홀이 아니다.** model.sdf 의 <distortion> 블록:
#   k1=-0.045  k2=-0.0001  k3=0.001  p1=-0.0003  p2=-0.0001  center 0.5 0.5
# 이걸 빼먹으면 화면 중심에서 멀수록 라벨이 안쪽으로 밀린다 — 가장자리에서 14 px 다.
# (2026-08-23 실측으로 발견. 그 전까지 "왜곡 없는 핀홀"로 잘못 알고 있었다.)
K1, K2, K3 = -0.045, -0.0001, 0.001
P1, P2 = -0.0003, -0.0001

#: 왜곡 모델을 적용할 최대 정규화 반경. 이미지 모서리가 r=1.49 다
#: (hypot(240,180)/FX). 그 밖은 **외삽**이고, k3*r^6 항이 부호를 뒤집어
#: r=5 에서 radial=15.4 가 되어 **화면 밖 물체를 중앙으로 끌어당긴다.**
#: 가드 없이 돌렸다가 투영 박스가 41% 늘어난 적이 있다 (2026-08-23).
MAX_DISTORT_RADIUS = 2.0

#: SDF 계수를 그대로 쓰면 반경 오차의 **절반만** 사라진다(실측: 기울기 -0.060 -> -0.031,
#: 콘과 신호등이 독립적으로 같은 값). 실효 왜곡이 SDF 값의 약 2 배라는 뜻이다.
#: 원인(Gazebo 의 정규화 규약 등)은 미상이므로 **실측으로 보정한 배율**을 곱한다.
#: 1.0 이면 SDF 값 그대로. 근거는 docs/perception-training-runbook.md 16.
DISTORTION_GAIN = 2.07


def apply_lens_distortion(x, y):
    """정규화 좌표에 시뮬 렌즈 왜곡을 적용한다.

    **나누는 방향**이다 — Gazebo 의 왜곡 플러그인은 주변부를 바깥으로 확대한다.
    2026-08-23 에 신호등 하우징 1898 개로 세 모델을 대조해 정했다:

        그대로(핀홀)          오차 중앙값 10.63 px
        Brown 정방향 r*(1+..)            13.07 px   (더 나빠진다)
        Brown 역방향 r/(1+..)             7.84 px   <- 채택

    Args:
        x, y: ``z`` 로 나눈 정규화 이미지 좌표.

    Returns:
        왜곡이 반영된 ``(x, y)``.
    """
    r2 = x * x + y * y
    if r2 > MAX_DISTORT_RADIUS * MAX_DISTORT_RADIUS:
        # 이미지 훨씬 바깥이다. 모델을 외삽하면 안 되고, 어차피 뒤에서 잘린다.
        return (x, y)
    radial = 1.0 + DISTORTION_GAIN * (K1 * r2 + K2 * r2 * r2 + K3 * r2 * r2 * r2)
    if abs(radial) < 1e-9:      # 이론상 도달 불가. 0 나눗셈만 막는다.
        return (x, y)
    xd, yd = x / radial, y / radial
    # 접선 성분은 크기가 1/1000 수준이라 반경 보정 뒤에 더한다.
    xd += 2.0 * P1 * x * y + P2 * (r2 + 2.0 * x * x)
    yd += P1 * (r2 + 2.0 * y * y) + 2.0 * P2 * x * y
    return (xd, yd)


def optical_to_pixel(optical_point, distort=True, row_offset_px=0.0):
    """camera optical 좌표 점을 픽셀 ``(u, v)`` 로. 카메라 뒤에 있으면 ``None``.

    Args:
        distort: ``False`` 면 이상적인 핀홀로 투영한다(왜곡 도입 전 동작 재현용).
        row_offset_px: ``v`` 에 더할 보정량. **주점(CY) 보정과 같은 것**이다 —
            측정된 잔차가 거리와 무관하게 일정하면 pitch 가 아니라 이쪽이다.
            근거와 재측정 방법은 :data:`ROW_OFFSET_MEASURED_PX` 참고.
            기본 0 이라 검출기 라벨 경로는 그대로다.
    """
    x, y, z = optical_point
    if z <= 1e-6:
        return None
    xn, yn = x / z, y / z
    if distort:
        xn, yn = apply_lens_distortion(xn, yn)
    return (FX * xn + CX, FY * yn + CY + row_offset_px)


#: 투영이 렌더된 화면보다 **아래로** 치우친 양을 상쇄하는 행 보정(px).
#:
#: 2026-08-24 에 서로 독립인 두 가지로 쟀고 부호와 크기가 맞았다:
#:
#: 1. **콘 접지선** (관측 262 개). 콘 밑동은 z=0 의 정확한 정답이고 초록 마스크로
#:    깨끗이 분할된다 — 잔차 중앙값 -4.4 px.
#: 2. **흰 외곽 실선의 거리 표류** (관측 2363 개). 실선은 route.outer 에서 **미터
#:    단위로 일정한** 거리에 그려지므로, 보정이 맞으면 역투영한 실선의 횡방향 위치가
#:    **거리에 따라 움직이지 않는다.** 표류가 0 이 되는 지점이 왼쪽 가장자리 -7.3 px,
#:    오른쪽 -6.2 px 였다 → **-6.5 px** 채택.
#:
#: 2번의 "표류"를 보는 것이 핵심이다. 실선이 route.outer 에서 몇 cm 떨어져 그려지는지는
#: 모르지만, 그 미지수는 평균만 옮기고 **거리에 따른 변화에는 영향을 주지 않는다.**
#: 절대 오차만 보면 그 미지수에 가려 값이 안 나온다 — 이 보정을 한동안 확정하지 못했던
#: 이유가 그것이다.
#:
#: pitch 로 바꾸면 **+1.5~+2.0deg** 에 해당한다. 팀이 오버레이를 눈으로 보고 찾았던
#: ``+2deg`` 가 바로 이것이고, 방향과 크기 모두 맞았다.
#:
#: **그래도 pitch 노브는 쓰지 않는다.** ``camera_tilt_joint`` 는 15.181deg 로 분산
#: 1e-6 까지 측정되는 값이라 거기에 상수를 더하면 측정값을 거짓말하게 만들고, 틸트
#: 명령을 20deg 로 바꾸는 순간 보정이 같이 틀어진다. 주점 보정은 각도와 무관하게
#: 유지된다. 라벨이 쓰는 0.3~4 m 구간에서 두 방식의 차이는 0.8 px 미만이다.
#:
#: 재측정: ``tools/perception/dataset/measure_projection_offset.py``
ROW_OFFSET_MEASURED_PX = -6.5


def world_to_pixel(world_point, vehicle_pose, pitch_down_rad, row_offset_px=0.0):
    """world 좌표 점 하나를 픽셀로. 카메라 뒤에 있으면 ``None``."""
    base_point = world_to_base(world_point, vehicle_pose)
    optical_point = base_to_optical(base_point, pitch_down_rad)
    return optical_to_pixel(optical_point, row_offset_px=row_offset_px)


def apply_center_offset(pose, offset):
    """모델 원점 기준 ``pose`` 를 collision 박스 중심 pose 로 옮긴다.

    시뮬 API(``/sim/api/objects``)가 주는 pose 는 **모델 원점**이고, 라벨용 박스의 중심은
    SDF 의 ``<collision><pose>`` 만큼 떨어져 있다. 오프셋은 모델 좌표계 기준이므로 물체
    yaw 만큼 회전해서 더한다(roll/pitch=0 가정, 이 레포 전역 컨벤션).

    Args:
        pose: ``{"x","y","z","yaw"}``.
        offset: ``(dx, dy, dz)`` 모델 좌표계 오프셋. ``None`` 이나 전부 0 이면 그대로 둔다.

    Returns:
        dict: 보정된 pose 사본.
    """
    if not offset or not any(offset):
        return pose
    dx, dy, dz = offset
    yaw = pose.get("yaw", 0.0)
    c, s = math.cos(yaw), math.sin(yaw)
    moved = dict(pose)
    moved["x"] = pose["x"] + dx * c - dy * s
    moved["y"] = pose["y"] + dx * s + dy * c
    moved["z"] = pose["z"] + dz
    return moved


def object_box_corners_world(pose, size):
    """물체의 3D 바운딩박스 8개 꼭짓점을 world 좌표로.

    Args:
        pose: ``{"x","y","z","yaw"}`` (선택: ``"pitch"``) — 물체 중심의 world pose.
            ``pitch`` 는 물체 좌표계 y 축 회전이다 — 신호등 패널이 뒤로 10deg 기울어
            있어서 필요하다(``config/world/<id>/visual_geometry.json``).
            (``sim_truth_publisher`` 가 재발행하는 값 그대로. 콘은 ``current`` 를
            우선한다 — 밀렸을 수 있으므로 프레임마다 다시 읽어야 한다.)
        size: ``{"x","y","z"}`` — 물체의 전체 크기(폭/깊이/높이). ``pose`` 는 박스의
            **중심**이어야 한다. 시뮬 API 가 주는 pose 는 모델 원점이라 종류마다
            중심과 다를 수 있으므로, 호출 전에 :func:`apply_center_offset` 으로
            옮긴다 — 콘은 오프셋 0 이지만 **신호등은 +0.0707 m** 다(2026-08-22 SDF
            확인, ``config/world/<id>/collision_offsets.json``). 이 보정을 빼먹으면
            신호등 라벨이 박스 하나만큼 아래로 밀린다(실제로 발생했다).
    """
    hx, hy, hz = size["x"] / 2.0, size["y"] / 2.0, size["z"] / 2.0
    ox, oy, oz, yaw = pose["x"], pose["y"], pose["z"], pose["yaw"]
    c, s = math.cos(yaw), math.sin(yaw)
    # 신호등 패널은 뒤로 10deg 기울어 있다(SDF visual pitch). 콘은 0 이다.
    pitch = float(pose.get("pitch", 0.0))
    cp, sp = math.cos(pitch), math.sin(pitch)

    corners = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                lx, ly, lz = sx * hx, sy * hy, sz * hz
                # 물체 좌표계에서 pitch(y 축) 먼저, 그 다음 yaw(z 축).
                px = lx * cp + lz * sp
                pz = -lx * sp + lz * cp
                wx = ox + px * c - ly * s
                wy = oy + px * s + ly * c
                wz = oz + pz
                corners.append((wx, wy, wz))
    return corners


#: 원뿔 밑면을 몇 각형으로 근사할지. 16 이면 폭 오차가 반지름의 0.2% 미만이다.
CONE_BASE_SEGMENTS = 16


def cone_silhouette_world(pose, size, segments=CONE_BASE_SEGMENTS):
    """**원뿔**의 실루엣을 만드는 world 점들 — 밑면 원 + 꼭짓점.

    콘의 collision 은 0.18×0.18×0.38 **직육면체**지만 보이는 메쉬는 원뿔이다.
    8 꼭짓점을 투영하면 위쪽 모서리가 실루엣 밖으로 나가 박스가 넓어진다.
    2026-08-24 실측(틸트 15°):

        거리 0.8 m 정면    폭 1.44 배      0.8 m 측면 0.3 m   폭 **1.96 배**
        거리 1.5 m 측면    폭 1.44 배      3.0 m 측면 0.3 m   폭 1.21 배

    **측면 근거리가 가장 심한데 그게 정확히 회피 판단이 일어나는 상황이다.**
    신호등 패널(runbook §24)과 같은 구조의 문제이고 해법도 같다 — 보이는 형상을 투영한다.

    Args:
        pose: ``{"x","y","z","yaw"}`` — 밑면 **중심**의 world pose (``z`` 는 지면 높이).
            직육면체 경로와 달리 중심이 아니라 **바닥**이 기준이다.
        size: ``{"x","y","z"}`` — 밑면 지름과 높이. 반지름은 ``x/2``.

    Returns:
        list: ``(x, y, z)`` 점 목록 — 밑면 ``segments`` 개 + 꼭짓점 1 개.
    """
    # 밑판은 **정사각**이다(collision 과 같은 0.18×0.18). 원으로 모델링하면 대각선
    # 방향에서 1.41 배 좁아진다 — 2026-08-24 실측에서 렌더 대비 0.79 배로 과보정됐다.
    hx, hy = size["x"] / 2.0, size["y"] / 2.0
    ox, oy, oz, yaw = pose["x"], pose["y"], pose["z"], pose.get("yaw", 0.0)
    c, s_ = math.cos(yaw), math.sin(yaw)
    points = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            lx, ly = sx * hx, sy * hy
            points.append((ox + lx * c - ly * s_, oy + lx * s_ + ly * c, oz))
    # 원뿔 몸통: 위로 갈수록 좁아지므로 실루엣은 밑판과 꼭짓점으로 결정된다.
    points.append((ox, oy, oz + size["z"]))
    return points


def project_object_bbox(pose, size, vehicle_pose, pitch_down_rad, shape="box"):
    """물체를 이미지에 투영해 픽셀 bbox ``(u_min, v_min, u_max, v_max)`` 를 얻는다.

    카메라 앞(광축 기준 z>0)에 있는 꼭짓점만 사용한다. 물체 중심이 카메라 뒤에
    있으면(카메라를 등지고 있거나 시야 밖 후방) ``None`` — 부분적으로만 걸친 물체는
    보이는 꼭짓점만으로 근사한 bbox 를 만든다(정밀 클리핑 아님, S4 육안 검증 대상).

    Returns:
        ``(u_min, v_min, u_max, v_max)`` 또는 보이지 않으면 ``None``.

    Args:
        shape: ``"box"`` (기본) 또는 ``"cone"``. 콘은 collision 이 직육면체지만 보이는
            메쉬가 원뿔이라 8 꼭짓점을 쓰면 박스가 최대 **1.96 배** 넓어진다
            (:func:`cone_silhouette_world` 참고).
    """
    center_optical = base_to_optical(
        world_to_base((pose["x"], pose["y"], pose["z"]), vehicle_pose), pitch_down_rad
    )
    if center_optical[2] <= 1e-6:
        return None

    corners_world = (cone_silhouette_world(pose, size) if shape == "cone"
                     else object_box_corners_world(pose, size))
    pixels = []
    for corner in corners_world:
        base_point = world_to_base(corner, vehicle_pose)
        optical_point = base_to_optical(base_point, pitch_down_rad)
        pixel = optical_to_pixel(optical_point)
        if pixel is not None:
            pixels.append(pixel)

    if not pixels:
        return None

    us = [p[0] for p in pixels]
    vs = [p[1] for p in pixels]
    return (min(us), min(vs), max(us), max(vs))


def clip_bbox_to_image(bbox, image_width=IMAGE_WIDTH, image_height=IMAGE_HEIGHT):
    """bbox 를 이미지 경계로 자른다. 이미지 밖으로 완전히 벗어나면 ``None``."""
    u_min, v_min, u_max, v_max = bbox
    u_min = max(0.0, min(u_min, image_width))
    v_min = max(0.0, min(v_min, image_height))
    u_max = max(0.0, min(u_max, image_width))
    v_max = max(0.0, min(v_max, image_height))
    if u_max <= u_min or v_max <= v_min:
        return None
    return (u_min, v_min, u_max, v_max)


def bbox_to_yolo(bbox, image_width=IMAGE_WIDTH, image_height=IMAGE_HEIGHT):
    """픽셀 bbox 를 YOLO 형식(``x_center y_center width height``, 0~1 정규화)으로."""
    u_min, v_min, u_max, v_max = bbox
    x_center = (u_min + u_max) / 2.0 / image_width
    y_center = (v_min + v_max) / 2.0 / image_height
    width = (u_max - u_min) / image_width
    height = (v_max - v_min) / image_height
    return (x_center, y_center, width, height)
