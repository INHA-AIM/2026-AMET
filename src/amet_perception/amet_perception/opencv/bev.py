import math
import sys
import threading
import time
from array import array
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import List, Optional

import cv2
import numpy as np
import rclpy
from amet_msgs.msg import LanePoint as LanePointMessage
from amet_msgs.msg import PlanningLaneResult
from rclpy.node import Node
from rclpy.qos import (
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float64
from visualization_msgs.msg import MarkerArray


# ============================================================
# 0. PhysiCar simulator ROS input
# ============================================================

CAMERA_TOPIC = "/camera/image_raw/compressed"
CAMERA_TILT_TOPIC = "/camera/tilt"
CAMERA_TILT_COMMAND_DEG = -15.0
CAMERA_TILT_COMMAND_PERIOD_SEC = 5.0
CAMERA_SETTLE_SEC = 0.5
CAMERA_CAPTURE_TIMEOUT_SEC = 15.0

# 판단제어에는 인지 내부의 RANSAC 계수나 중심점 통계를 보내지 않는다.
# 아래 토픽은 주행에 필요한 최소 경로 정보만 전달한다.
PLANNING_LANE_TOPIC = "/amet/perception/planning_lane"

CAMERA_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
)

# 판단제어는 경로와 주행 가능 격자의 최신 결과만 사용한다.
# 과거 프레임을 쌓지 않되 최신 메시지는 신뢰성 있게 전달한다.
PLANNING_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
)


# ============================================================
# 1. PhysiCar SIM camera parameters
# ============================================================

IMAGE_WIDTH = 480
IMAGE_HEIGHT = 360

ROI_Y_START = 120


# ------------------------------------------------------------
# Intrinsic
#
# physicar-sim model.sdf:
#   horizontal_fov = 1.7453 rad
#   width  = 480
#   height = 360
# ------------------------------------------------------------

HFOV_RAD = 1.7453

FX = IMAGE_WIDTH / (
    2.0 * math.tan(HFOV_RAD / 2.0)
)

# Gazebo perspective camera, square pixel assumption
FY = FX

CX = IMAGE_WIDTH / 2.0
CY = IMAGE_HEIGHT / 2.0


# ============================================================
# 2. SIM physical camera pose
# ============================================================
#
# IMPORTANT
#
# Joint state:
#   camera_tilt_joint = -0.25863125485 rad
#
# But physicar SIM SDF joint axis:
#   axis = (0, -1, 0)
#
# Therefore effective camera rotation relative to +Y convention:
#
#   (-0.258631) * (-Y)
#      =
#   +0.258631 around +Y
#
# This means camera looks DOWN by about 14.818 deg.
#
# ------------------------------------------------------------
#
# SDF geometry:
#
# base_footprint -> pan joint
#   x = 0.050
#   z = 0.1195
#
# pan -> tilt
#   x = 0.025
#   z = 0.013
#
# tilt -> camera sensor
#   x = 0.030
#   z = 0.014
#
# After rotating final offset by actual joint angle:
#
# camera approximately:
#   x = 0.10758 m
#   z = 0.13836 m
#
# ============================================================


# 카메라 명령·관측 물리각은 약 15 deg 다(`camera_tilt_joint` 이 15.181 deg 로 분산
# 1e-6 까지 측정된다). 그런데 이 BEV 투영은 **17 deg 로 계산할 때 road 경계가 가장 잘
# 맞았다** — 팀 오버레이 검토 결과다.
#
# 즉 17 은 물리 실측값이 아니라 **미해결 카메라 모델 오차를 흡수한 경험적 유효각**이다.
# 같은 계열의 잔차가 물체 투영 쪽에도 남아 있다: 2026-08-24 자율주행 랩에서 자동 라벨
# 투영과 검출 박스 사이에 가로 ~6.6 px 상수 오프셋이 관측됐고, 카메라 지연을 늘려도
# 없어지지 않았다(`tools/perception/validate_sim.py` 의 거리 항목을 판정에서 뺀 이유).
#
# 실차에서 재보정할 때 이 값을 물리각으로 되돌리려면, road 자동 라벨의
# `ROAD_EFFECTIVE_PITCH_DOWN_DEG` 와 `camera_projection.ROW_OFFSET_MEASURED_PX`(-6.5)
# 를 **함께** 재봐야 한다. 셋 다 같은 오차를 서로 다른 자리에서 흡수하고 있다.
#
# 담당: 장원태(BEV). 2026-08-24 안승현 확인 후 15 -> 17.
CAMERA_PITCH_DOWN_DEG = 17

# 내부 계산용 radian
CAMERA_PITCH_DOWN_RAD = math.radians(
    CAMERA_PITCH_DOWN_DEG
)
CAMERA_X = 0.107583
CAMERA_Y = 0.0
CAMERA_Z = 0.138362


# ============================================================
# 3. HSV yellow threshold
# ============================================================
#
# 네가 튜너에서 정한 값
# ============================================================

YELLOW_LOW = np.array(
    [0, 76, 90],
    dtype=np.uint8
)

YELLOW_HIGH = np.array(
    [24, 255, 255],
    dtype=np.uint8
)

# 먼 점선은 원근 축소와 보간 때문에 노란색이 어두운 올리브색으로 변한다.
# 이 범위는 line1 검출에는 사용하지 않고, line1과 연결되는 line2 후보를
# 찾을 때만 제한적으로 사용한다.
DISTANT_YELLOW_LOW = np.array(
    [0, 45, 55],
    dtype=np.uint8
)

DISTANT_YELLOW_HIGH = np.array(
    [52, 255, 255],
    dtype=np.uint8
)

# 흰색 도로 경계. H는 전체 범위를 허용하고 채도가 낮으며
# 밝은 픽셀만 사용한다.
WHITE_LOW = np.array(
    [0, 0, 180],
    dtype=np.uint8
)
WHITE_HIGH = np.array(
    [179, 60, 255],
    dtype=np.uint8
)
WHITE_ROI_Y_START = 134
WHITE_MIN_COMPONENT_AREA = 40
WHITE_ROW_STEP_PX = 2
WHITE_MIN_FIT_POINTS = 6
WHITE_FIT_DISTANCE_THRESHOLD_M = 0.035
WHITE_MIN_FIT_SPAN_M = 0.08
WHITE_ROAD_CONTACT_DILATION_PX = 7
WHITE_SIDE_START_BAND_ROWS = 12
WHITE_SIDE_ROAD_SEARCH_PX = 12
WHITE_SIDE_MIN_ROAD_PIXELS = 3
WHITE_SIDE_DOMINANCE_RATIO = 1.5
WHITE_SIDE_CENTER_MARGIN_PX = 2.0
WHITE_MAX_PAIR_ANGLE_DEG = 15.0
WHITE_ROAD_WIDTH_TOLERANCE_M = 0.15
WHITE_MIN_PAIR_OVERLAP_M = 0.08
WHITE_LEFT_COLOR = (255, 255, 0)
WHITE_RIGHT_COLOR = (255, 0, 255)

# 흰선 바깥쪽 끝 사이의 전체 도로폭. 흰선 기반 도로 센터라인은
# 0.350m, 각 좌우 주행 중심선은 해당 흰선에서 0.175m 안쪽이다.
WHITE_ROAD_WIDTH_M = 0.700
WHITE_ROAD_HALF_WIDTH_M = WHITE_ROAD_WIDTH_M / 2.0
WHITE_ROAD_QUARTER_WIDTH_M = WHITE_ROAD_WIDTH_M / 4.0
WHITE_GEOMETRY_CENTER_COLOR = (0, 255, 255)
WHITE_GEOMETRY_LINE1_COLOR = (255, 128, 0)
WHITE_GEOMETRY_LINE2_COLOR = (0, 128, 255)
WHITE_ROAD_CONTACT_KERNEL = cv2.getStructuringElement(
    cv2.MORPH_ELLIPSE,
    (
        WHITE_ROAD_CONTACT_DILATION_PX,
        WHITE_ROAD_CONTACT_DILATION_PX
    )
)


# ============================================================
# 4. Metric BEV
# ============================================================
#
# X : vehicle forward
# Y : vehicle left
#
# BEV:
#   top    = far
#   bottom = near
#   left   = +Y
#   right  = -Y
#
# 1 pixel = 5 mm
# ============================================================

BEV_X_MIN = 0.15
BEV_X_MAX = 2.00

BEV_Y_MIN = -0.50
BEV_Y_MAX = 0.50

# 컬러 BEV는 디버그 화면이 켜졌을 때만 생성한다.
# visualization_mode=off이면 remap, JPEG 인코딩, 웹 전송을 모두
# 실행하지
# 않으므로 실제 인지 계산 속도를 측정할 수 있다.
BEV_RESOLUTION = 0.005
BEV_WIDTH = int(
    round(
        (BEV_Y_MAX - BEV_Y_MIN)
        / BEV_RESOLUTION
    )
)
BEV_HEIGHT = int(
    round(
        (BEV_X_MAX - BEV_X_MIN)
        / BEV_RESOLUTION
    )
)
WHITE_SAMPLED_BEV_ROWS = np.arange(
    0,
    BEV_HEIGHT,
    WHITE_ROW_STEP_PX,
    dtype=np.int32
)

# 판단제어에 보낼 주행 가능 격자는 시각화용 5mm BEV를
# 1cm로 줄여 전송량을 낮춘다.
DRIVABLE_RESOLUTION_M = 0.01
DRIVABLE_X_MIN_M = BEV_X_MIN
DRIVABLE_Y_MIN_M = BEV_Y_MIN
DRIVABLE_WIDTH = int(round(
    (BEV_X_MAX - BEV_X_MIN)
    / DRIVABLE_RESOLUTION_M
))
DRIVABLE_HEIGHT = int(round(
    (BEV_Y_MAX - BEV_Y_MIN)
    / DRIVABLE_RESOLUTION_M
))
DRIVABLE_MIN_COVERAGE = 0.5

VISUALIZATION_MODE_OFF = "off"
VISUALIZATION_MODE_GUI = "gui"
VISUALIZATION_SOURCE_CAMERA = "camera"
VISUALIZATION_SOURCE_PLANNING_DEBUG = "planning_debug"
PLANNING_DEBUG_TOPIC = "/amet/planning/debug_markers"
LEFT_BOUNDARY_MARKER_NAMESPACE = "00_road_edge_left"
RIGHT_BOUNDARY_MARKER_NAMESPACE = "00_road_edge_right"
REFERENCE_PATH_MARKER_NAMESPACE = "01_reference_perception"
LOOKAHEAD_TARGET_MARKER_NAMESPACE = "05_lookahead_target"
DRIVING_MODE_MARKER_NAMESPACE = "06_driving_mode"
SIM_PATH_VIEW_X_MIN = -0.25
SIM_PATH_VIEW_X_MAX = 4.00
SIM_PATH_VIEW_Y_MIN = -4.00
SIM_PATH_VIEW_Y_MAX = 4.00
SIM_PATH_VIEW_RESOLUTION = 0.02
SIM_PATH_VIEW_WIDTH = int(round(
    (SIM_PATH_VIEW_Y_MAX - SIM_PATH_VIEW_Y_MIN)
    / SIM_PATH_VIEW_RESOLUTION
))
SIM_PATH_VIEW_HEIGHT = int(round(
    (SIM_PATH_VIEW_X_MAX - SIM_PATH_VIEW_X_MIN)
    / SIM_PATH_VIEW_RESOLUTION
))
WEB_GUI_HOST = "0.0.0.0"
WEB_GUI_PORT = 5000
WEB_GUI_JPEG_QUALITY = 80

# 도로 튜너에서 확인한 RGB 범위. OpenCV 영상은 BGR 순서이므로
# make_connected_drivable_mask()에서 BGR 순서로 바꿔 사용한다.
ROAD_R_LOW = 0
ROAD_R_HIGH = 120
ROAD_G_LOW = 29
ROAD_G_HIGH = 85
ROAD_B_LOW = 0
ROAD_B_HIGH = 121

# 화면 하단의 넓은 사각형을 차량 앞 도로 seed로 사용한다.
# 중앙 한 픽셀만 사용하면 노란 점선이나 그림자 때문에 seed가
# 사라질 수 있어 영역으로 지정한다.
ROAD_SEED_X_MIN_RATIO = 0.25
ROAD_SEED_X_MAX_RATIO = 0.75
ROAD_SEED_Y_MIN_RATIO = 0.82
ROAD_MIN_COMPONENT_AREA = 200
ROAD_CONNECT_KERNEL_SIZE = 5
YELLOW_ROAD_CONTACT_KERNEL_SIZE = 5

# 원본 영상에서 통과한 얇은 연결부가 BEV 범위 밖으로 잘리면 떨어진
# 섬이 생길 수 있다. BEV에서도 차량 가까운 중앙으로부터 이 거리 안에
# 시작점이 없는 성분은 주행 가능 영역으로 인정하지 않는다.
ROAD_BEV_MIN_COMPONENT_AREA = 20
ROAD_BEV_MAX_SEED_DISTANCE_M = 0.25

# 2026-HMAAC의 largest_component_center()와 동일하게 가장 큰 contour가
# 이 면적보다 작으면 중심점을 무효로 처리한다.
DRIVABLE_CENTER_MIN_AREA_PX = 1000.0
DRIVABLE_CENTER_COLOR = (0, 0, 255)
_road_image_rows, _road_image_columns = np.ogrid[
    :IMAGE_HEIGHT,
    :IMAGE_WIDTH
]
ROAD_IMAGE_SEED_DISTANCE_SQUARED = (
    (_road_image_columns - IMAGE_WIDTH // 2) ** 2
    + (_road_image_rows - (IMAGE_HEIGHT - 1)) ** 2
).astype(np.float32)
ROAD_IMAGE_SEED_KERNEL = np.ones(
    (3, 3),
    dtype=np.uint8
)
_road_bev_rows, _road_bev_columns = np.ogrid[
    :BEV_HEIGHT,
    :BEV_WIDTH
]
ROAD_BEV_SEED_DISTANCE_SQUARED = (
    (_road_bev_columns - BEV_WIDTH // 2) ** 2
    + (_road_bev_rows - (BEV_HEIGHT - 1)) ** 2
).astype(np.float32)
ROAD_BEV_SEED_KERNEL = np.ones(
    (3, 3),
    dtype=np.uint8
)

ROAD_BGR_LOW = np.array(
    [ROAD_B_LOW, ROAD_G_LOW, ROAD_R_LOW],
    dtype=np.uint8
)
ROAD_BGR_HIGH = np.array(
    [ROAD_B_HIGH, ROAD_G_HIGH, ROAD_R_HIGH],
    dtype=np.uint8
)
ROAD_CONNECT_KERNEL = cv2.getStructuringElement(
    cv2.MORPH_ELLIPSE,
    (ROAD_CONNECT_KERNEL_SIZE, ROAD_CONNECT_KERNEL_SIZE)
)
YELLOW_ROAD_CONTACT_KERNEL = cv2.getStructuringElement(
    cv2.MORPH_ELLIPSE,
    (
        YELLOW_ROAD_CONTACT_KERNEL_SIZE,
        YELLOW_ROAD_CONTACT_KERNEL_SIZE
    )
)
BEV_VIEW_SEPARATOR = np.full(
    (BEV_HEIGHT, 4, 3),
    (40, 40, 40),
    dtype=np.uint8
)

# ============================================================
# 5. Connected Component parameters
# ============================================================

# 원본 영상에서는 먼 dash가 작으므로 너무 크게 잡으면 안 됨.
MIN_COMPONENT_AREA = 4
MAX_COMPONENT_AREA = 20000


# ============================================================
# 6. Line fitting and connectivity
# ============================================================

# centroid -> line 최대 거리
# 3 cm
RANSAC_DISTANCE_THRESHOLD = 0.03

MIN_LINE_INLIERS = 2

CORNER_MIN_ANGLE_DEG = 65.0

# 차량 가까운 점으로 주행 중인 중앙선을 먼저 고정한다.
PRIMARY_SEED_MAX_X_M = 0.75

# 가장 가까운 관측점과 비슷한 전방 거리에 있는 점만 시작점으로 삼는다.
# 이후 점들은 아래 최대 간격 안에서 실제로 이어져 있어야 한다.
PRIMARY_START_X_WINDOW_M = 0.12
PRIMARY_MAX_POINT_GAP_M = 0.35
PRIMARY_MIN_POINT_ADVANCE_M = 0.02
PRIMARY_MIN_SPAN_M = 0.12
# ㄱ자 도로의 코너 접근 중에는 화면의 정상 점선도 차량 전방 기준
# 약 70도까지 기울 수 있다. 완전한 횡방향(90도)만 막는다.
PRIMARY_MAX_HEADING_DEG = 85.0

# 두 번째 선은 실제 코너로 이어지는 충분한 관측이 있을 때만 사용한다.
MIN_SECOND_LINE_INLIERS = 3
MIN_SECOND_LINE_SPAN_M = 0.25
MAX_CORNER_ENDPOINT_GAP_M = 0.30
MAX_SECOND_LINE_POINT_GAP_M = 0.30
MIN_SECOND_POINTS_NEAR_CORNER = 2

# 완화 HSV에서 나온 점은 line1의 마지막 관측점 주변만 검사한다.
# 넓은 잔디 영역에서 생긴 먼 후보가 line2 경쟁에 들어오는 것을 줄인다.
SECOND_SEARCH_BEHIND_LINE1_M = 0.05
SECOND_SEARCH_AHEAD_LINE1_M = 0.50
SECOND_MASK_ROW_MARGIN_PX = 3

# 한 프레임의 우연한 정렬로 경로가 튀지 않도록 코너를 짧게 확인한다.
CORNER_CONFIRM_FRAMES = 2
CORNER_TRACK_DISTANCE_M = 0.15

PATH_STEP_M = 0.03


# ============================================================
# Structures
# ============================================================

@dataclass
class MetricPoint:
    x: float
    y: float


@dataclass
class LineModel:
    # a*x + b*y + c = 0
    a: float = 0.0
    b: float = 0.0
    c: float = 0.0

    inliers: list = None
    valid: bool = False

    def __post_init__(self):
        if self.inliers is None:
            self.inliers = []


@dataclass(frozen=True)
class FittedSegment:
    """Only the fitted values consumed by confidence and planning output."""

    heading_rad: float
    rmse_m: float


@dataclass(frozen=True)
class LaneResult:
    """ROS-independent perception result returned to planning/control."""

    valid: bool
    frame_sequence: int
    path: List[MetricPoint]
    has_corner: bool
    distance_to_corner_m: Optional[float]
    incoming_heading_rad: Optional[float]
    confidence: float
    raw_centroid_count: int
    accepted_centroid_count: int


@dataclass(frozen=True)
class WhitePathResult:
    """One validated white-boundary or derived path in vehicle metres."""

    valid: bool
    path: List[MetricPoint]
    heading_rad: Optional[float]


@dataclass(frozen=True)
class WhiteLaneResult:
    """Five synchronized paths derived from the current white boundaries."""

    left: WhitePathResult
    right: WhitePathResult
    center: WhitePathResult
    line1: WhitePathResult
    line2: WhitePathResult


def empty_white_path_result():
    return WhitePathResult(False, [], None)


def empty_white_lane_result():
    empty = empty_white_path_result()
    return WhiteLaneResult(empty, empty, empty, empty, empty)


def metric_points_to_ros(points):
    """Convert vehicle-frame metric points to the shared ROS point type."""

    ros_points = []
    for point in points:
        ros_point = LanePointMessage()
        ros_point.x = float(point.x)
        ros_point.y = float(point.y)
        ros_points.append(ros_point)
    return ros_points


def set_white_message_path(message, field_name, path_result):
    """Populate one valid/heading/path triplet on PlanningLaneResult."""

    setattr(message, f"{field_name}_valid", bool(path_result.valid))
    setattr(
        message,
        f"{field_name}_heading_rad",
        float(
            path_result.heading_rad
            if path_result.heading_rad is not None
            else 0.0
        )
    )
    setattr(
        message,
        f"{field_name}_path",
        metric_points_to_ros(path_result.path)
    )


def make_planning_lane_message(
    result,
    drivable_data,
    white_result=None
):
    """Convert an internal LaneResult to the minimal planning ROS contract.

    전달 좌표계:
      * path[i].x: 차량 전방 거리 [m]
      * path[i].y: 차량 왼쪽 거리 [m], 오른쪽은 음수
      * heading_rad: 차량 정면(+x) 기준 현재 진입 선분 각도 [rad]

    valid가 False이면 path와 heading_rad를 사용하면 안 된다.
    has_corner가 False이면 distance_to_corner_m를 사용하면 안 된다.
    """

    if white_result is None:
        # 기존 import API 호출자는 흰선 파이프라인을 넘기지 않아도
        # 메시지 형식 변경으로 중단되지 않으며 명시적인 무효값을 보낸다.
        white_result = empty_white_lane_result()

    message = PlanningLaneResult()
    message.valid = bool(result.valid)
    message.frame_sequence = int(result.frame_sequence)
    message.confidence = float(result.confidence)

    # path는 진입 선분부터 코너와 진출 선분까지 약 3cm 간격으로
    # 이어 붙인 차량 기준 미터 좌표 배열이다.
    message.path = metric_points_to_ros(result.path)

    message.heading_rad = float(
        result.incoming_heading_rad
        if result.incoming_heading_rad is not None
        else 0.0
    )
    message.has_corner = bool(result.has_corner)
    message.distance_to_corner_m = float(
        result.distance_to_corner_m
        if result.distance_to_corner_m is not None
        else 0.0
    )

    # path와 같은 frame_sequence에서 생성한 1cm 로컬 격자를
    # 같은 ROS 메시지에 넣어 판단제어에 동시에 전달한다.
    message.drivable_resolution_m = float(
        DRIVABLE_RESOLUTION_M
    )
    message.drivable_x_min_m = float(
        DRIVABLE_X_MIN_M
    )
    message.drivable_y_min_m = float(
        DRIVABLE_Y_MIN_M
    )
    message.drivable_width = int(
        DRIVABLE_WIDTH
    )
    message.drivable_height = int(
        DRIVABLE_HEIGHT
    )
    message.drivable_data = drivable_data

    # 흰 경계선 2개와 그로부터 만든 CENTER/LINE1/LINE2도 같은
    # frame_sequence에 넣는다. 각 valid가 False인 경로는 비어 있다.
    for field_name, path_result in (
        ("white_left", white_result.left),
        ("white_right", white_result.right),
        ("white_center", white_result.center),
        ("white_line1", white_result.line1),
        ("white_line2", white_result.line2)
    ):
        set_white_message_path(
            message,
            field_name,
            path_result
        )
    return message


class CornerTracker:
    """Confirm a geometrically valid corner across consecutive frames."""

    def __init__(self):
        self.last_candidate = None
        self.consecutive_frames = 0

    def update(self, candidate):
        if candidate is None:
            self.last_candidate = None
            self.consecutive_frames = 0
            return None

        if self.last_candidate is None:
            self.consecutive_frames = 1
        else:
            movement = math.hypot(
                candidate.x - self.last_candidate.x,
                candidate.y - self.last_candidate.y
            )

            if movement <= CORNER_TRACK_DISTANCE_M:
                self.consecutive_frames += 1
            else:
                self.consecutive_frames = 1

        self.last_candidate = candidate

        if self.consecutive_frames < CORNER_CONFIRM_FRAMES:
            return None

        return candidate


# ============================================================
# 7. Camera orientation
# ============================================================

def build_optical_to_base_rotation():
    """
    Camera optical coordinate:
        +X = right
        +Y = down
        +Z = forward

    Vehicle/base:
        +X = forward
        +Y = left
        +Z = up

    Camera is pitched downward by theta.
    """

    theta = CAMERA_PITCH_DOWN_RAD

    c = math.cos(theta)
    s = math.sin(theta)

    # Optical axes expressed in vehicle coordinates.

    # optical +X = vehicle right
    x_axis = np.array([
        0.0,
        -1.0,
        0.0
    ])

    # optical +Y = down
    y_axis = np.array([
        -s,
        0.0,
        -c
    ])

    # optical +Z = camera forward
    z_axis = np.array([
        c,
        0.0,
        -s
    ])

    return np.column_stack(
        (
            x_axis,
            y_axis,
            z_axis
        )
    )


R_BASE_FROM_OPTICAL = (
    build_optical_to_base_rotation()
)


CAMERA_POSITION = np.array(
    [
        CAMERA_X,
        CAMERA_Y,
        CAMERA_Z
    ],
    dtype=np.float64
)


# ============================================================
# 8. Metric BEV projection shared by planning output and debug GUI
# ============================================================

def ground_to_pixel(x, y):
    """Project one vehicle-frame ground point into the camera image."""

    point_base = np.array(
        [x, y, 0.0],
        dtype=np.float64
    )
    point_optical = (
        R_BASE_FROM_OPTICAL.T
        @ (point_base - CAMERA_POSITION)
    )

    if point_optical[2] <= 1e-6:
        return None

    u = (
        FX * point_optical[0]
        / point_optical[2]
        + CX
    )
    v = (
        FY * point_optical[1]
        / point_optical[2]
        + CY
    )
    return float(u), float(v)


def build_metric_bev_map():
    """Build the inverse-perspective map shared by output and GUI."""

    x_values = (
        BEV_X_MAX
        - (
            np.arange(BEV_HEIGHT, dtype=np.float64)
            + 0.5
        ) * BEV_RESOLUTION
    )
    y_values = (
        BEV_Y_MAX
        - (
            np.arange(BEV_WIDTH, dtype=np.float64)
            + 0.5
        ) * BEV_RESOLUTION
    )
    ground_points = np.empty(
        (BEV_HEIGHT, BEV_WIDTH, 3),
        dtype=np.float64
    )
    ground_points[:, :, 0] = x_values[:, None]
    ground_points[:, :, 1] = y_values[None, :]
    ground_points[:, :, 2] = 0.0

    # Each row vector performs the same operation as
    # R_BASE_FROM_OPTICAL.T @ (point - CAMERA_POSITION).
    optical_points = (
        ground_points - CAMERA_POSITION
    ) @ R_BASE_FROM_OPTICAL
    optical_depth = optical_points[:, :, 2]

    with np.errstate(divide="ignore", invalid="ignore"):
        image_u = (
            FX * optical_points[:, :, 0]
            / optical_depth
            + CX
        )
        image_v = (
            FY * optical_points[:, :, 1]
            / optical_depth
            + CY
        )

    valid = (
        (optical_depth > 1e-6)
        & (image_u >= 0.0)
        & (image_u < IMAGE_WIDTH)
        & (image_v >= 0.0)
        & (image_v < IMAGE_HEIGHT)
    )
    map_x = np.where(valid, image_u, -1.0).astype(np.float32)
    map_y = np.where(valid, image_v, -1.0).astype(np.float32)

    return map_x, map_y


def metric_to_bev_pixel(point):
    """Convert a vehicle-frame metric path point to a color-BEV pixel."""

    return (
        int(round(
            (BEV_Y_MAX - point.y)
            / BEV_RESOLUTION
        )),
        int(round(
            (BEV_X_MAX - point.x)
            / BEV_RESOLUTION
        ))
    )


def connected_labels_to_mask(
    labels,
    component_count,
    labels_to_keep
):
    """Convert selected connected-component labels to one uint8 mask."""

    if len(labels_to_keep) == 0:
        return np.zeros(labels.shape, dtype=np.uint8)

    # 카메라/BEV 마스크의 일반적인 성분 수에서는 OpenCV LUT가 NumPy의
    # int32 fancy indexing보다 훨씬 빠르다. 심한 노이즈로 256개를 넘는
    # 경우에는 기존 일반 경로로 안전하게 되돌아간다.
    if component_count <= 256:
        label_lut = np.zeros(256, dtype=np.uint8)
        label_lut[labels_to_keep] = 255
        return cv2.LUT(
            labels.astype(np.uint8),
            label_lut
        )

    keep_label = np.zeros(
        component_count,
        dtype=np.uint8
    )
    keep_label[labels_to_keep] = 255
    return keep_label[labels]


def components_touching_mask(component_mask, contact_mask):
    """Keep complete components that touch at least one contact pixel."""

    if (
        not cv2.countNonZero(component_mask)
        or not cv2.countNonZero(contact_mask)
    ):
        return np.zeros_like(component_mask)

    component_count, labels = cv2.connectedComponents(
        component_mask,
        connectivity=8
    )

    if component_count <= 1:
        return np.zeros_like(component_mask)

    # contact_mask 전체는 대부분 component label 0이다. 두 마스크가
    # 실제로 겹치는 작은 영역만 조회해 큰 임시 배열과 bincount를 피한다.
    overlap = cv2.bitwise_and(
        component_mask,
        contact_mask
    )
    touching_labels = np.unique(
        labels[overlap > 0]
    )
    touching_labels = touching_labels[
        touching_labels != 0
    ]
    if touching_labels.size == 0:
        return np.zeros_like(component_mask)

    return connected_labels_to_mask(
        labels,
        component_count,
        touching_labels
    )


def make_connected_drivable_mask(frame, yellow_mask=None):
    """Return road connected to the vehicle, plus yellow on that road."""

    road_candidate = cv2.inRange(
        frame,
        ROAD_BGR_LOW,
        ROAD_BGR_HIGH
    )

    # 필요한 경우에만 작은 그림자/압축 빈틈을 이어준다.
    road_candidate = cv2.morphologyEx(
        road_candidate,
        cv2.MORPH_CLOSE,
        ROAD_CONNECT_KERNEL,
        iterations=1
    )

    stable_road_seed = cv2.erode(
        road_candidate,
        ROAD_IMAGE_SEED_KERNEL,
        iterations=1
    )

    seed_x_min = int(
        round(frame.shape[1] * ROAD_SEED_X_MIN_RATIO)
    )
    seed_x_max = int(
        round(frame.shape[1] * ROAD_SEED_X_MAX_RATIO)
    )
    seed_y_min = int(
        round(frame.shape[0] * ROAD_SEED_Y_MIN_RATIO)
    )

    # 넓은 seed 사각형의 모든 성분을 유지하지 않고, 차량 하단 중앙에
    # 가장 가까운 안정된 도로 픽셀 하나에서 flood fill을 시작한다.
    seed_region = stable_road_seed[
        seed_y_min:frame.shape[0],
        seed_x_min:seed_x_max
    ]
    if not cv2.countNonZero(seed_region):
        return np.zeros(frame.shape[:2], dtype=np.uint8)

    seed_distance_view = ROAD_IMAGE_SEED_DISTANCE_SQUARED[
        seed_y_min:frame.shape[0],
        seed_x_min:seed_x_max
    ]
    _minimum, _maximum, nearest_seed, _maximum_location = (
        cv2.minMaxLoc(
            seed_distance_view,
            mask=seed_region
        )
    )
    seed_point = (
        nearest_seed[0] + seed_x_min,
        nearest_seed[1] + seed_y_min
    )
    flood_image = road_candidate.copy()
    component_area, _image, _mask, _rect = cv2.floodFill(
        flood_image,
        None,
        seedPoint=seed_point,
        newVal=128,
        loDiff=0,
        upDiff=0,
        flags=8
    )
    if component_area < ROAD_MIN_COMPONENT_AREA:
        return np.zeros(frame.shape[:2], dtype=np.uint8)
    connected_road = cv2.compare(
        flood_image,
        128,
        cv2.CMP_EQ
    )

    # 노란색 전체를 OR하면 잔디 위 차량까지 주행 영역이 된다.
    # 연결된 도로와 접촉한 노란 성분만 성분 전체를 합친다.
    if yellow_mask is None:
        hsv_roi = make_hsv_roi(frame)
        yellow_mask = make_roi_color_mask(
            hsv_roi,
            YELLOW_LOW,
            YELLOW_HIGH
        )
    road_contact = cv2.dilate(
        connected_road,
        YELLOW_ROAD_CONTACT_KERNEL,
        iterations=1
    )
    yellow_on_road = components_touching_mask(
        yellow_mask,
        road_contact
    )

    return cv2.bitwise_or(
        connected_road,
        yellow_on_road
    )


def make_drivable_bev(
    frame,
    map_x,
    map_y,
    yellow_mask=None
):
    """Project the connected original-image road mask onto metric BEV."""

    drivable_mask = make_connected_drivable_mask(
        frame,
        yellow_mask
    )
    drivable_bev = cv2.remap(
        drivable_mask,
        map_x,
        map_y,
        interpolation=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0
    )
    return keep_vehicle_connected_bev(
        drivable_bev
    )


def keep_vehicle_connected_bev(drivable_bev):
    """Remove BEV islands not connected near the vehicle centreline."""

    # 작은 점이나 한 픽셀 선이 차량에 가장 가깝다는 이유로 seed가 되지
    # 않도록 3x3 내부를 가진 안정된 영역에서 시작점을 고른다.
    stable_seed_mask = cv2.erode(
        drivable_bev,
        ROAD_BEV_SEED_KERNEL,
        iterations=1
    )
    if not cv2.countNonZero(stable_seed_mask):
        return np.zeros_like(drivable_bev)

    maximum_distance_px = (
        ROAD_BEV_MAX_SEED_DISTANCE_M
        / BEV_RESOLUTION
    )
    maximum_distance_squared = maximum_distance_px ** 2
    (
        selected_distance_squared,
        _maximum,
        seed_point,
        _maximum_location
    ) = cv2.minMaxLoc(
        ROAD_BEV_SEED_DISTANCE_SQUARED,
        mask=stable_seed_mask
    )
    if selected_distance_squared > maximum_distance_squared:
        return np.zeros_like(drivable_bev)

    flood_image = drivable_bev.copy()
    component_area, _image, _mask, _rect = cv2.floodFill(
        flood_image,
        None,
        seedPoint=seed_point,
        newVal=128,
        loDiff=0,
        upDiff=0,
        flags=8
    )
    if component_area < ROAD_BEV_MIN_COMPONENT_AREA:
        return np.zeros_like(drivable_bev)

    return cv2.compare(
        flood_image,
        128,
        cv2.CMP_EQ
    )


def largest_component_center(
    mask,
    minimum_area=DRIVABLE_CENTER_MIN_AREA_PX
):
    """Return ((column, row), area) for the largest filled component."""

    if mask.size == 0:
        return None, 0.0

    contours, _hierarchy = cv2.findContours(
        cv2.convertScaleAbs(mask),
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )
    if not contours:
        return None, 0.0

    contour = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(contour))
    moments = cv2.moments(contour)
    if area < minimum_area or moments["m00"] <= 0.0:
        return None, area

    center_column = float(moments["m10"] / moments["m00"])
    center_row = float(moments["m01"] / moments["m00"])

    # 오목한 contour의 면적 중심은 수학적으로 contour 밖에 생길 수
    # 있다. 중심 픽셀이 실제 성분 밖이면 가장 가까운 내부 픽셀로
    # 옮겨, 판단 및 디버그에 쓰는 점이 항상 주행 가능 영역 안에
    # 있도록 보장한다.
    rounded_column = int(round(center_column))
    rounded_row = int(round(center_row))
    inside_image = (
        0 <= rounded_column < mask.shape[1]
        and 0 <= rounded_row < mask.shape[0]
    )
    if not inside_image or mask[rounded_row, rounded_column] == 0:
        component_mask = np.zeros(mask.shape[:2], dtype=np.uint8)
        cv2.drawContours(
            component_mask,
            [contour],
            -1,
            255,
            cv2.FILLED
        )
        component_pixels = cv2.findNonZero(component_mask)
        if component_pixels is None:
            return None, area
        coordinates = component_pixels[:, 0, :].astype(np.float64)
        offsets = coordinates - np.array(
            [center_column, center_row],
            dtype=np.float64
        )
        nearest_index = int(np.argmin(np.einsum(
            "ij,ij->i",
            offsets,
            offsets
        )))
        center_column, center_row = coordinates[nearest_index]

    return (float(center_column), float(center_row)), area


def extract_drivable_center_path(drivable_bev):
    """Place the largest component's moment centre in metric BEV.

    2026-HMAAC의 ``largest_component_center()``처럼 contour moment로
    중심 열을 계산하고, 실제 위치에 표시하기 위해 중심 행도 함께 쓴다.
    반환값은 다점 궤적이 아니라 단일 조향 기준점이다.
    """

    if drivable_bev.shape != (BEV_HEIGHT, BEV_WIDTH):
        raise ValueError(
            "drivable_bev must match the metric BEV size"
        )

    center_pixel, _area = largest_component_center(
        drivable_bev
    )
    if center_pixel is None:
        return []
    center_column, center_row = center_pixel
    return [MetricPoint(
        BEV_X_MAX
        - (center_row + 0.5) * BEV_RESOLUTION,
        BEV_Y_MAX
        - (center_column + 0.5) * BEV_RESOLUTION
    )]


def make_planning_drivable_data(drivable_bev):
    """Convert debug-oriented BEV pixels to vehicle-frame 1cm grid data."""

    reduced_bev = cv2.resize(
        drivable_bev,
        (DRIVABLE_HEIGHT, DRIVABLE_WIDTH),
        interpolation=cv2.INTER_AREA
    )
    drivable = (
        reduced_bev
        >= int(round(255 * DRIVABLE_MIN_COVERAGE))
    )

    # BEV 영상은 위쪽이 먼 +x, 왼쪽이 +y이다.
    # 판단제어 격자는 x가 내부 열, y가 행이며 둘 다
    # 최솟값에서 시작하므로 두 축을 뒤집고 전치한다.
    vehicle_grid = np.flip(
        drivable,
        axis=(0, 1)
    ).T
    grid_values = np.where(
        vehicle_grid,
        0,
        100
    ).astype(np.int8)
    # rosidl_generator_py의 int8[] 필드가 직접 받는
    # array('b')로 만들어 18,500개 Python int 리스트 변환을 피한다.
    grid_data = array("b")
    grid_data.frombytes(
        grid_values.reshape(-1).tobytes()
    )
    return grid_data


def result_path_pixels(result):
    """Convert one metric result path to reusable BEV pixels."""

    path_pixels = []
    for point in result.path:
        pixel = metric_to_bev_pixel(point)
        if (
            0 <= pixel[0] < BEV_WIDTH
            and 0 <= pixel[1] < BEV_HEIGHT
        ):
            path_pixels.append(pixel)
    return np.asarray(
        path_pixels,
        dtype=np.int32
    )


def draw_result_path(
    bev_image,
    result=None,
    path_pixels=None
):
    """Draw one precomputed or metric vehicle-frame path."""

    if path_pixels is None:
        path_pixels = result_path_pixels(result)

    if len(path_pixels) >= 2:
        cv2.polylines(
            bev_image,
            [path_pixels],
            False,
            (0, 255, 0),
            2,
            cv2.LINE_AA
        )


def draw_drivable_center_path(bev_image, path):
    """Draw the largest drivable component's moment centre."""

    pixels = np.asarray(
        [metric_to_bev_pixel(point) for point in path],
        dtype=np.int32
    )
    if len(pixels) >= 2:
        cv2.polylines(
            bev_image,
            [pixels],
            False,
            DRIVABLE_CENTER_COLOR,
            2,
            cv2.LINE_AA
        )
    for pixel in pixels:
        cv2.circle(
            bev_image,
            tuple(pixel),
            6,
            DRIVABLE_CENTER_COLOR,
            -1,
            cv2.LINE_AA
        )


def fitted_line_segment(
    line,
    points,
    x_min=None,
    x_max=None
):
    """Return one fitted segment spanning the observed bottom-to-top range."""

    if not line.valid or len(points) < 2:
        return []

    if x_min is None:
        x_min = min(point.x for point in points)
    if x_max is None:
        x_max = max(point.x for point in points)
    if x_min > x_max:
        x_min, x_max = x_max, x_min

    # 일반적인 종방향 흰선은 x를 전방거리로 사용해 아래(가까운 x)와
    # 위(먼 x)의 두 끝점을 정확히 같은 관측 범위에 둔다.
    if abs(line.b) > 1e-8 and x_max - x_min > 1e-8:
        return [
            MetricPoint(
                x_min,
                -(line.a * x_min + line.c) / line.b
            ),
            MetricPoint(
                x_max,
                -(line.a * x_max + line.c) / line.b
            )
        ]

    # 횡방향에 가까워 같은 x 범위를 쓸 수 없는 경우에만 실제 관측점의
    # 선 방향 최소·최대 투영을 사용한다.
    direction = line_direction(line)
    projected = [
        project_point_to_line(point, line)
        for point in points
    ]
    projected.sort(
        key=lambda point: (
            point.x * direction[0]
            + point.y * direction[1]
        )
    )
    return [projected[0], projected[-1]]


def shift_white_boundary_inward(
    side,
    line,
    points,
    distance_m,
    segment=None
):
    """Return a parallel two-endpoint segment shifted toward road centre."""

    if not line.valid or len(points) < 2:
        return []

    if segment is None:
        segment = fitted_line_segment(
            line,
            points
        )
    if len(segment) != 2:
        return []

    # 정규화된 직선의 법선은 (a,b)다. 차량 좌표계에서 +y는 왼쪽이므로
    # 왼쪽 흰선은 법선의 y 성분이 음수가 되도록, 오른쪽 흰선은 양수가
    # 되도록 부호를 선택한다. 이 방식은 계수 (a,b,c)가 통째로 반전돼도
    # 같은 도로 안쪽 방향과 정확한 수직 이동거리를 유지한다.
    normal_length = math.hypot(
        line.a,
        line.b
    )
    if normal_length < 1e-8:
        return []
    normal_x = line.a / normal_length
    normal_y = line.b / normal_length
    desired_y_sign = -1.0 if side == "left" else 1.0

    # 횡방향에 가까워 법선 y 성분이 없는 선은 좌우 흰선으로부터 도로
    # 중심 방향을 정의할 수 없으므로 잘못된 CENTER를 만들지 않는다.
    if abs(normal_y) < 1e-8:
        return []
    direction_sign = (
        desired_y_sign
        if normal_y > 0.0
        else -desired_y_sign
    )
    shift_x = direction_sign * distance_m * normal_x
    shift_y = direction_sign * distance_m * normal_y

    return [
        MetricPoint(
            point.x + shift_x,
            point.y + shift_y
        )
        for point in segment
    ]


def line_y_at_x(line, x):
    """Return lateral position on a non-transverse metric line."""

    if not line.valid or abs(line.b) <= 1e-8:
        return None
    return -(
        line.a * x + line.c
    ) / line.b


def white_boundary_quality(points):
    """Prefer a long observed boundary that starts near the vehicle."""

    if len(points) < 2:
        return -float("inf")
    x_values = [point.x for point in points]
    return (
        max(x_values) - min(x_values)
        - 0.10 * min(x_values)
    )


def pair_white_centers(
    boundaries,
    center_points_by_side
):
    """Fuse two centre estimates only when they describe one road."""

    boundary_by_side = {
        side: (line, points)
        for side, line, points, _color in boundaries
    }
    if not all(
        side in boundary_by_side
        and center_points_by_side.get(side)
        for side in ("left", "right")
    ):
        return []

    left_line, left_points = boundary_by_side["left"]
    right_line, right_points = boundary_by_side["right"]
    if line_angle_deg(
        left_line,
        right_line
    ) > WHITE_MAX_PAIR_ANGLE_DEG:
        return []

    common_x_min = max(
        min(point.x for point in left_points),
        min(point.x for point in right_points)
    )
    common_x_max = min(
        max(point.x for point in left_points),
        max(point.x for point in right_points)
    )
    if (
        common_x_max - common_x_min
        < WHITE_MIN_PAIR_OVERLAP_M
    ):
        return []

    sample_x = 0.5 * (
        common_x_min + common_x_max
    )
    left_y = line_y_at_x(left_line, sample_x)
    right_y = line_y_at_x(right_line, sample_x)
    if left_y is None or right_y is None:
        return []
    measured_width = left_y - right_y
    if (
        measured_width <= 0.0
        or abs(
            measured_width - WHITE_ROAD_WIDTH_M
        ) > WHITE_ROAD_WIDTH_TOLERANCE_M
    ):
        return []

    left_center_line = refine_line(
        center_points_by_side["left"],
        [0, 1]
    )
    right_center_line = refine_line(
        center_points_by_side["right"],
        [0, 1]
    )
    endpoints = []
    for x in (common_x_min, common_x_max):
        left_center_y = line_y_at_x(
            left_center_line,
            x
        )
        right_center_y = line_y_at_x(
            right_center_line,
            x
        )
        if left_center_y is None or right_center_y is None:
            return []
        endpoints.append(MetricPoint(
            x,
            0.5 * (left_center_y + right_center_y)
        ))
    return endpoints


def make_white_path_result(segment):
    """Sample one two-endpoint metric segment from near to far."""

    if len(segment) != 2:
        return empty_white_path_result()

    start, end = sorted(
        segment,
        key=lambda point: math.hypot(point.x, point.y)
    )
    path = []
    append_segment(path, start, end, True)
    if len(path) < 2:
        return empty_white_path_result()

    return WhitePathResult(
        True,
        path,
        normalize_angle(math.atan2(
            end.y - start.y,
            end.x - start.x
        ))
    )


def build_white_lane_result(boundaries):
    """Build a coherent five-path result from detected white boundaries.

    Raw left/right boundaries remain available independently. Derived paths
    use both sides only after the pair checks pass; otherwise only the best
    side contributes CENTER and its corresponding LINE1/LINE2.
    """

    boundary_by_side = {
        side: (line, points)
        for side, line, points, _color in boundaries
    }
    boundary_segments = {
        side: fitted_line_segment(line, points)
        for side, (line, points) in boundary_by_side.items()
    }
    raw_paths = {
        side: make_white_path_result(segment)
        for side, segment in boundary_segments.items()
    }

    quarter_segments = {}
    center_segments = {}
    for side, (line, points) in boundary_by_side.items():
        quarter_segments[side] = shift_white_boundary_inward(
            side,
            line,
            points,
            WHITE_ROAD_QUARTER_WIDTH_M,
            boundary_segments[side]
        )
        center_segments[side] = shift_white_boundary_inward(
            side,
            line,
            points,
            WHITE_ROAD_HALF_WIDTH_M,
            boundary_segments[side]
        )

    center_segment = pair_white_centers(
        boundaries,
        center_segments
    )
    line1_segment = []
    line2_segment = []

    if center_segment:
        # 두 경계의 방향·폭·공통 관측 범위가 모두 맞는 경우에만
        # 양쪽 차로 중심을 동시에 유효 처리한다.
        line1_segment = quarter_segments.get("left", [])
        line2_segment = quarter_segments.get("right", [])
    else:
        usable_sides = [
            side
            for side, segment in center_segments.items()
            if len(segment) == 2
        ]
        if usable_sides:
            best_side = max(
                usable_sides,
                key=lambda side: white_boundary_quality(
                    boundary_by_side[side][1]
                )
            )
            center_segment = center_segments[best_side]
            if best_side == "left":
                line1_segment = quarter_segments.get("left", [])
            else:
                line2_segment = quarter_segments.get("right", [])

    return WhiteLaneResult(
        left=raw_paths.get("left", empty_white_path_result()),
        right=raw_paths.get("right", empty_white_path_result()),
        center=make_white_path_result(center_segment),
        line1=make_white_path_result(line1_segment),
        line2=make_white_path_result(line2_segment)
    )


def process_white_lanes(
    hsv_roi,
    map_x,
    white_map_y,
    drivable_bev
):
    """Detect and fit white paths once for ROS output and optional GUI."""

    white_mask = make_white_roi_mask(hsv_roi)
    white_bev = cv2.remap(
        white_mask,
        map_x,
        white_map_y,
        interpolation=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0
    )
    white_bev, component_data = filter_white_bev_by_drivable(
        white_bev,
        drivable_bev,
        return_component_data=True
    )
    boundaries = detect_white_boundaries(
        white_bev,
        component_data,
        drivable_bev
    )
    return white_bev, build_white_lane_result(boundaries)


def white_path_pixels(path_result):
    """Convert one white metric path once for reuse across GUI panels."""

    if not path_result.valid:
        return np.empty((0, 2), dtype=np.int32)
    return np.asarray(
        [metric_to_bev_pixel(point) for point in path_result.path],
        dtype=np.int32
    )


def draw_white_path_result(
    bev_image,
    path_result,
    color,
    path_pixels=None
):
    """Draw exactly the metric path that is exposed on the ROS topic."""

    if not path_result.valid:
        return
    if path_pixels is None:
        path_pixels = white_path_pixels(path_result)
    if len(path_pixels) >= 2:
        cv2.polylines(
            bev_image,
            [path_pixels],
            False,
            color,
            2,
            cv2.LINE_AA
        )


def draw_white_lane_geometry(
    bev_image,
    white_result,
    path_pixels_by_name=None
):
    """Draw the same five validated paths that are published to planning."""

    entries = (
        ("L-WHITE", white_result.left, WHITE_LEFT_COLOR),
        ("R-WHITE", white_result.right, WHITE_RIGHT_COLOR),
        ("CENTER", white_result.center, WHITE_GEOMETRY_CENTER_COLOR),
        ("LINE1", white_result.line1, WHITE_GEOMETRY_LINE1_COLOR),
        ("LINE2", white_result.line2, WHITE_GEOMETRY_LINE2_COLOR)
    )
    legend = []
    if path_pixels_by_name is None:
        path_pixels_by_name = {}
    for label, path_result, color in entries:
        if not path_result.valid:
            continue
        draw_white_path_result(
            bev_image,
            path_result,
            color,
            path_pixels_by_name.get(label)
        )
        legend.append((label, color))

    for index, (label, color) in enumerate(legend):
        cv2.putText(
            bev_image,
            label,
            (5, 15 + index * 15),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            color,
            1,
            cv2.LINE_AA
        )


def render_color_bev_path(
    frame,
    result,
    map_x,
    map_y,
    drivable_bev,
    drivable_center_path,
    white_bev,
    white_result
):
    """Render color result and drivable mask side by side for debugging."""

    color_bev = cv2.remap(
        frame,
        map_x,
        map_y,
        interpolation=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=(0, 0, 0)
    )
    # 왼쪽: 원본 컬러 BEV와 최종 노란 중앙 경로.
    # 가운데: 주행 가능 영역 이진 마스크와 그 중심 궤적만 표시한다.
    # 오른쪽: 흰색 이진 BEV와 토픽으로 전달하는 5개 흰선 경로.
    drivable_view = cv2.cvtColor(
        drivable_bev,
        cv2.COLOR_GRAY2BGR
    )

    white_geometry_view = cv2.cvtColor(
        white_bev,
        cv2.COLOR_GRAY2BGR
    )
    white_entries = (
        ("L-WHITE", white_result.left, WHITE_LEFT_COLOR),
        ("R-WHITE", white_result.right, WHITE_RIGHT_COLOR),
        ("CENTER", white_result.center, WHITE_GEOMETRY_CENTER_COLOR),
        ("LINE1", white_result.line1, WHITE_GEOMETRY_LINE1_COLOR),
        ("LINE2", white_result.line2, WHITE_GEOMETRY_LINE2_COLOR)
    )
    white_pixels = {
        name: white_path_pixels(path_result)
        for name, path_result, _color in white_entries
    }
    for name, path_result, color in white_entries[:2]:
        pixels = white_pixels[name]
        draw_white_path_result(
            color_bev,
            path_result,
            color,
            pixels
        )
    path_pixels = result_path_pixels(result)
    draw_result_path(
        color_bev,
        path_pixels=path_pixels
    )
    draw_drivable_center_path(
        drivable_view,
        drivable_center_path
    )
    cv2.putText(
        drivable_view,
        "DRIVABLE CENTER",
        (5, BEV_HEIGHT - 8),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.38,
        DRIVABLE_CENTER_COLOR,
        1,
        cv2.LINE_AA
    )
    draw_white_lane_geometry(
        white_geometry_view,
        white_result,
        white_pixels
    )

    return cv2.hconcat(
        [
            color_bev,
            BEV_VIEW_SEPARATOR,
            drivable_view,
            BEV_VIEW_SEPARATOR,
            white_geometry_view
        ]
    )


def sim_path_to_pixel(point):
    """Convert base_link metres to the wider simulator-path GUI viewport."""

    return (
        int(round(
            (SIM_PATH_VIEW_Y_MAX - point.y)
            / SIM_PATH_VIEW_RESOLUTION
        )),
        int(round(
            (SIM_PATH_VIEW_X_MAX - point.x)
            / SIM_PATH_VIEW_RESOLUTION
        ))
    )


def render_planning_reference_path(
    path,
    lookahead_target=None,
    driving_mode_label=None,
    left_boundary=None,
    right_boundary=None
):
    """Render road edges, derived centreline, LD waypoint, and drive mode."""

    image = np.full(
        (SIM_PATH_VIEW_HEIGHT, SIM_PATH_VIEW_WIDTH, 3),
        (24, 24, 24),
        dtype=np.uint8
    )

    # 25 cm grid: top is forward, left is vehicle-left, matching camera BEV.
    for x_m in np.arange(
        SIM_PATH_VIEW_X_MIN,
        SIM_PATH_VIEW_X_MAX + 0.001,
        0.25
    ):
        _column, row = sim_path_to_pixel(MetricPoint(float(x_m), 0.0))
        if 0 <= row < SIM_PATH_VIEW_HEIGHT:
            cv2.line(
                image,
                (0, row),
                (SIM_PATH_VIEW_WIDTH - 1, row),
                (48, 48, 48),
                1
            )
    for y_m in np.arange(
        SIM_PATH_VIEW_Y_MIN,
        SIM_PATH_VIEW_Y_MAX + 0.001,
        0.25
    ):
        column, _row = sim_path_to_pixel(
            MetricPoint(SIM_PATH_VIEW_X_MIN, float(y_m))
        )
        if 0 <= column < SIM_PATH_VIEW_WIDTH:
            cv2.line(
                image,
                (column, 0),
                (column, SIM_PATH_VIEW_HEIGHT - 1),
                (48, 48, 48),
                1
            )

    def path_pixels(metric_path):
        pixels = []
        for point in metric_path or []:
            if not math.isfinite(point.x) or not math.isfinite(point.y):
                continue
            column, row = sim_path_to_pixel(point)
            if (
                0 <= column < SIM_PATH_VIEW_WIDTH
                and 0 <= row < SIM_PATH_VIEW_HEIGHT
            ):
                pixels.append((column, row))
        return pixels

    for boundary, color in (
        (left_boundary, (255, 120, 40)),
        (right_boundary, (40, 200, 80))
    ):
        boundary_pixels = path_pixels(boundary)
        if len(boundary_pixels) >= 2:
            cv2.polylines(
                image,
                [np.asarray(boundary_pixels, dtype=np.int32)],
                False,
                color,
                2,
                cv2.LINE_AA
            )

    pixels = path_pixels(path)

    def perpendicular_distance(metric_point, metric_line):
        if metric_point is None or metric_line is None or len(metric_line) < 2:
            return None
        start = metric_line[0]
        end = metric_line[-1]
        dx = end.x - start.x
        dy = end.y - start.y
        length = math.hypot(dx, dy)
        if length <= 1.0e-6:
            return None
        return abs(
            dx * (start.y - metric_point.y)
            - (start.x - metric_point.x) * dy
        ) / length

    center_midpoint = path[len(path) // 2] if path else None
    edge_offsets = [
        (name, distance)
        for name, distance in (
            ("LEFT", perpendicular_distance(center_midpoint, left_boundary)),
            ("RIGHT", perpendicular_distance(center_midpoint, right_boundary))
        )
        if distance is not None
    ]
    derived_text = "CENTER SOURCE: WAITING FOR ROAD EDGE"
    if edge_offsets:
        source_name, source_offset = min(
            edge_offsets,
            key=lambda item: abs(item[1] - WHITE_ROAD_HALF_WIDTH_M)
        )
        derived_text = (
            f"CENTER FROM {source_name} EDGE: {source_offset:.3f} m "
            f"(target {WHITE_ROAD_HALF_WIDTH_M:.2f} m)"
        )

    if len(pixels) >= 2:
        cv2.polylines(
            image,
            [np.asarray(pixels, dtype=np.int32)],
            False,
            (0, 255, 255),
            3,
            cv2.LINE_AA
        )
        cv2.circle(image, pixels[-1], 4, (0, 80, 255), -1, cv2.LINE_AA)

    if (
        lookahead_target is not None
        and math.isfinite(lookahead_target.x)
        and math.isfinite(lookahead_target.y)
    ):
        target_column, target_row = sim_path_to_pixel(lookahead_target)
        if (
            0 <= target_column < SIM_PATH_VIEW_WIDTH
            and 0 <= target_row < SIM_PATH_VIEW_HEIGHT
        ):
            cross_radius = 7
            cv2.line(
                image,
                (target_column - cross_radius, target_row - cross_radius),
                (target_column + cross_radius, target_row + cross_radius),
                (255, 0, 255),
                3,
                cv2.LINE_AA
            )
            cv2.line(
                image,
                (target_column - cross_radius, target_row + cross_radius),
                (target_column + cross_radius, target_row - cross_radius),
                (255, 0, 255),
                3,
                cv2.LINE_AA
            )

    vehicle_x, vehicle_row = sim_path_to_pixel(MetricPoint(0.0, 0.0))
    cv2.fillConvexPoly(
        image,
        np.asarray(
            [
                (vehicle_x, vehicle_row - 11),
                (vehicle_x - 7, vehicle_row + 2),
                (vehicle_x + 7, vehicle_row + 2)
            ],
            dtype=np.int32
        ),
        (255, 180, 0),
        cv2.LINE_AA
    )
    cv2.putText(
        image,
        "X: ACTUAL LD WAYPOINT",
        (5, 64),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.35,
        (255, 0, 255),
        1,
        cv2.LINE_AA
    )
    if driving_mode_label:
        mode_text = str(driving_mode_label).upper()
        mode_color = (100, 255, 100)
        if "OBSTACLE" in mode_text:
            mode_color = (80, 80, 255)
        elif "R_CORNER" in mode_text:
            mode_color = (255, 220, 0)
        elif "CORNER" in mode_text:
            mode_color = (0, 165, 255)
        elif "S_CURVE" in mode_text:
            mode_color = (0, 220, 255)
        cv2.putText(
            image,
            mode_text,
            (5, 80),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            mode_color,
            1,
            cv2.LINE_AA
        )
    cv2.putText(
        image,
        "ROAD EDGES -> CENTER (+/- 0.35 m)",
        (5, 16),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.38,
        (230, 230, 230),
        1,
        cv2.LINE_AA
    )
    cv2.putText(
        image,
        derived_text,
        (5, 32),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.35,
        (210, 210, 210),
        1,
        cv2.LINE_AA
    )
    cv2.putText(
        image,
        f"BLUE:LEFT GREEN:RIGHT YELLOW:CENTER ({len(path)} pts)",
        (5, 48),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.35,
        (210, 210, 210),
        1,
        cv2.LINE_AA
    )
    return image


WEB_GUI_HTML = b"""<!doctype html>
<html lang=\"ko\">
<head>
  <meta charset=\"utf-8\">
  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">
  <title>AMET BEV</title>
  <style>
    html, body { margin: 0; width: 100%; height: 100%; background: #111; }
    body { display: flex; align-items: center; justify-content: center; }
    img { width: 100%; height: 100%; object-fit: contain; image-rendering: auto; }
  </style>
</head>
<body>
  <img id=\"bev\" alt=\"BEV frame waiting\">
  <script>
    const base = location.pathname.endsWith('/')
      ? location.pathname
      : location.pathname + '/';
    document.getElementById('bev').src = base + 'stream.mjpg';
  </script>
</body>
</html>
"""


class BevWebViewer:
    """Serve the latest debug BEV as an MJPEG stream for PhysiCar MYAPP."""

    def __init__(self, host=WEB_GUI_HOST, port=WEB_GUI_PORT):
        self._condition = threading.Condition()
        self._jpeg = None
        self._sequence = 0

        viewer = self

        class RequestHandler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.partition("?")[0]

                if path.endswith("/stream.mjpg"):
                    self._serve_stream()
                    return

                if path in ("/", "/myapp", "/myapp/"):
                    self._send_page_headers()
                    self.wfile.write(WEB_GUI_HTML)
                    return

                self.send_error(404)

            def do_HEAD(self):
                # BaseHTTPRequestHandler 는 HEAD 를 구현하지 않아 501 을 낸다.
                # `curl -sI` 같은 상태 점검이 그걸로 실패하므로 헤더만 돌려준다.
                path = self.path.partition("?")[0]

                if path.endswith("/stream.mjpg"):
                    self._send_stream_headers()
                    return

                if path in ("/", "/myapp", "/myapp/"):
                    self._send_page_headers()
                    return

                self.send_error(404)

            def _send_page_headers(self):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(WEB_GUI_HTML)))
                self.end_headers()

            def _send_stream_headers(self):
                self.send_response(200)
                self.send_header(
                    "Content-Type",
                    "multipart/x-mixed-replace; boundary=frame"
                )
                self.send_header("Cache-Control", "no-store")
                self.end_headers()

            def _serve_stream(self):
                self._send_stream_headers()

                last_sequence = -1
                try:
                    while True:
                        with viewer._condition:
                            frame_updated = viewer._condition.wait_for(
                                lambda: viewer._sequence != last_sequence,
                                timeout=1.0
                            )
                            if not frame_updated:
                                continue
                            jpeg = viewer._jpeg
                            last_sequence = viewer._sequence

                        if jpeg is None:
                            continue

                        self.wfile.write(b"--frame\r\n")
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(
                            f"Content-Length: {len(jpeg)}\r\n\r\n".encode()
                        )
                        self.wfile.write(jpeg)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, format_string, *args):
                # ROS 로그에 매 프레임 HTTP 접근 로그가 쌓이지 않게 한다.
                pass

        class ViewerHttpServer(ThreadingHTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        self._server = ViewerHttpServer((host, port), RequestHandler)
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            name="amet-bev-web-viewer",
            daemon=True
        )
        self._thread.start()

    def publish(self, image):
        success, encoded = cv2.imencode(
            ".jpg",
            image,
            [cv2.IMWRITE_JPEG_QUALITY, WEB_GUI_JPEG_QUALITY]
        )
        if not success:
            return False

        return self.publish_jpeg(encoded.tobytes())

    def publish_jpeg(self, jpeg):
        """Publish an already encoded JPEG without performing a second encode."""

        with self._condition:
            self._jpeg = bytes(jpeg)
            self._sequence += 1
            self._condition.notify_all()
        return True

    def close(self):
        self._server.shutdown()
        self._server.server_close()
        self._thread.join(timeout=1.0)


# ============================================================
# 9. Image pixel -> metric ground
# ============================================================

def pixel_to_ground(u, v):
    """
    Image pixel (u,v)
        -> normalized camera ray
        -> Z=0 ground intersection
        -> vehicle metric coordinate (X,Y)
    """

    x_normalized = (u - CX) / FX
    y_normalized = (v - CY) / FY

    # 중심점마다 길이 3 NumPy 배열과 행렬곱을 만들지 않고, 고정된
    # 회전행렬 원소로 같은 광선을 직접 계산한다.
    ray_base_x = (
        R_BASE_FROM_OPTICAL[0, 0] * x_normalized
        + R_BASE_FROM_OPTICAL[0, 1] * y_normalized
        + R_BASE_FROM_OPTICAL[0, 2]
    )
    ray_base_y = (
        R_BASE_FROM_OPTICAL[1, 0] * x_normalized
        + R_BASE_FROM_OPTICAL[1, 1] * y_normalized
        + R_BASE_FROM_OPTICAL[1, 2]
    )
    ray_base_z = (
        R_BASE_FROM_OPTICAL[2, 0] * x_normalized
        + R_BASE_FROM_OPTICAL[2, 1] * y_normalized
        + R_BASE_FROM_OPTICAL[2, 2]
    )

    # Ground intersection requires a downward ray.
    if ray_base_z >= -1e-8:
        return None

    scale = (
        -CAMERA_Z
        / ray_base_z
    )

    if scale <= 0:
        return None

    x = float(CAMERA_X + scale * ray_base_x)
    y = float(CAMERA_Y + scale * ray_base_y)

    if x <= 0:
        return None

    return MetricPoint(
        x=x,
        y=y
    )


# ============================================================
# 9. HSV yellow mask
# ============================================================

def make_hsv_roi(frame):
    """Convert the camera ROI once; individual masks are created lazily."""

    roi = frame[
        ROI_Y_START:IMAGE_HEIGHT,
        :
    ]
    return cv2.cvtColor(
        roi,
        cv2.COLOR_BGR2HSV
    )


def make_roi_color_mask(hsv_roi, lower, upper):
    """Place one HSV threshold result back in full camera coordinates."""

    full_mask = np.zeros(
        (
            IMAGE_HEIGHT,
            IMAGE_WIDTH
        ),
        dtype=np.uint8
    )
    full_mask[
        ROI_Y_START:,
        :
    ] = cv2.inRange(
        hsv_roi,
        lower,
        upper
    )
    return full_mask


# ============================================================
# 10. Connected Components
#
# IMPORTANT:
# 이제 BEV mask가 아니라 ORIGINAL mask에서 수행.
# ============================================================

def metric_x_range_to_image_rows(
    metric_x_min,
    metric_x_max
):
    """Return the small image-row band covering one ground-distance range."""

    projected_rows = []

    for x in (metric_x_min, metric_x_max):
        for y in (BEV_Y_MIN, BEV_Y_MAX):
            pixel = ground_to_pixel(x, y)
            if pixel is not None:
                projected_rows.append(pixel[1])

    if not projected_rows:
        return ROI_Y_START, IMAGE_HEIGHT

    row_start = max(
        ROI_Y_START,
        int(math.floor(min(projected_rows)))
        - SECOND_MASK_ROW_MARGIN_PX
    )
    row_end = min(
        IMAGE_HEIGHT,
        int(math.ceil(max(projected_rows)))
        + SECOND_MASK_ROW_MARGIN_PX
        + 1
    )
    return row_start, row_end


def extract_centroids_from_original(
    yellow_mask,
    metric_x_min=None,
    metric_x_max=None
):

    row_start = ROI_Y_START
    row_end = IMAGE_HEIGHT

    if (
        metric_x_min is not None
        and metric_x_max is not None
    ):
        row_start, row_end = (
            metric_x_range_to_image_rows(
                metric_x_min,
                metric_x_max
            )
        )

    if row_start >= row_end:
        return []

    mask_band = yellow_mask[
        row_start:row_end,
        :
    ]
    return extract_centroids_from_mask_band(
        mask_band,
        row_start,
        metric_x_min,
        metric_x_max
    )


def extract_centroids_from_hsv_range(
    hsv_roi,
    lower,
    upper,
    metric_x_min,
    metric_x_max
):
    """Threshold and analyze only the image rows needed for line2."""

    row_start, row_end = metric_x_range_to_image_rows(
        metric_x_min,
        metric_x_max
    )
    if row_start >= row_end:
        return []
    hsv_band = hsv_roi[
        row_start - ROI_Y_START:
        row_end - ROI_Y_START,
        :
    ]
    mask_band = cv2.inRange(
        hsv_band,
        lower,
        upper
    )
    return extract_centroids_from_mask_band(
        mask_band,
        row_start,
        metric_x_min,
        metric_x_max
    )


def extract_centroids_from_mask_band(
    mask_band,
    row_start,
    metric_x_min=None,
    metric_x_max=None
):
    """Convert connected-component centroids in one image band to metres."""

    (
        num_labels,
        labels,
        stats,
        centroids
    ) = cv2.connectedComponentsWithStats(
        mask_band,
        connectivity=8
    )

    detections = []

    for label in range(
        1,
        num_labels
    ):

        area = stats[
            label,
            cv2.CC_STAT_AREA
        ]

        if (
            area < MIN_COMPONENT_AREA
            or
            area > MAX_COMPONENT_AREA
        ):
            continue

        u, local_v = centroids[label]
        v = local_v + row_start

        # HSV ROI 밖 제외
        if v < ROI_Y_START:
            continue

        metric = pixel_to_ground(
            u,
            v
        )

        if metric is None:
            continue

        # BEV 관심 영역
        if not (
            BEV_X_MIN
            <= metric.x
            <= BEV_X_MAX
        ):
            continue

        if (
            metric_x_min is not None
            and metric.x < metric_x_min
        ):
            continue
        if (
            metric_x_max is not None
            and metric.x > metric_x_max
        ):
            continue

        if not (
            BEV_Y_MIN
            <= metric.y
            <= BEV_Y_MAX
        ):
            continue

        detections.append(metric)

    # ========================================================
    # 차량 가까운 순서로 먼저 정렬
    #
    # X가 작음 = 차량 가까움
    # ========================================================

    detections.sort(
        key=lambda point: point.x
    )

    return detections


# ============================================================
# 14. RANSAC utility
# ============================================================

def line_from_two_points(
    p1,
    p2
):

    dx = p2.x - p1.x
    dy = p2.y - p1.y

    length = math.hypot(
        dx,
        dy
    )

    if length < 1e-8:
        return LineModel()

    a = dy / length
    b = -dx / length

    c = -(
        a * p1.x
        + b * p1.y
    )

    return LineModel(
        a=a,
        b=b,
        c=c,
        valid=True
    )


def point_line_distance(
    point,
    line
):

    return abs(
        line.a * point.x
        + line.b * point.y
        + line.c
    )


def fit_line_xy(fit_points, inlier_indices=None):
    """Fit normalized ax+by+c=0 coefficients from one Nx2 array."""

    if len(fit_points) < 2:
        return LineModel()
    cv_points = np.asarray(
        fit_points,
        dtype=np.float32
    ).reshape(-1, 1, 2)
    vx, vy, x0, y0 = cv2.fitLine(
        cv_points,
        cv2.DIST_L2,
        0,
        0.01,
        0.01
    ).flatten()

    a = -float(vy)
    b = float(vx)
    norm = math.hypot(a, b)
    if norm < 1e-8:
        return LineModel()
    a /= norm
    b /= norm

    return LineModel(
        a=a,
        b=b,
        c=-(
            a * float(x0)
            + b * float(y0)
        ),
        inliers=(
            list(inlier_indices)
            if inlier_indices is not None
            else list(range(len(fit_points)))
        ),
        valid=True
    )


def refine_line(
    points,
    inlier_indices
):

    if len(inlier_indices) < 2:
        return LineModel()

    fit_points = np.asarray(
        [
            (
                points[i].x,
                points[i].y
            )
            for i in inlier_indices
        ],
        dtype=np.float64
    )
    return fit_line_xy(
        fit_points,
        inlier_indices
    )


def get_inlier_points(
    points,
    line
):

    if not line.valid:
        return []

    return [
        p
        for p in points
        if point_line_distance(
            p,
            line
        )
        < RANSAC_DISTANCE_THRESHOLD
    ]


def classify_white_component_side(
    labels,
    stats,
    label,
    drivable_bev
):
    """Classify one white component by the road beside its near end."""

    component_top = stats[label, cv2.CC_STAT_TOP]
    start_v = (
        component_top
        + stats[label, cv2.CC_STAT_HEIGHT]
        - 1
    )
    band_start_v = max(
        component_top,
        start_v - WHITE_SIDE_START_BAND_ROWS + 1
    )
    road_on_left = 0
    road_on_right = 0
    white_u_sum = 0.0
    white_pixel_count = 0

    # 검사 행이 최대 12개뿐이라 작은 NumPy 누적합 배열을 매번 만드는
    # 것보다 이 짧은 반복과 OpenCV 구간 합산이 실제 측정에서 더 빠르다.
    for bev_v in range(band_start_v, start_v + 1):
        component_u = np.flatnonzero(
            labels[bev_v] == label
        )
        if component_u.size == 0:
            continue

        left_u = int(component_u[0])
        right_u = int(component_u[-1])
        white_u_sum += float(np.sum(component_u))
        white_pixel_count += int(component_u.size)

        road_on_left += cv2.countNonZero(
            drivable_bev[
                bev_v,
                max(0, left_u - WHITE_SIDE_ROAD_SEARCH_PX):left_u
            ]
        )
        road_on_right += cv2.countNonZero(
            drivable_bev[
                bev_v,
                right_u + 1:min(
                    BEV_WIDTH,
                    right_u + 1 + WHITE_SIDE_ROAD_SEARCH_PX
                )
            ]
        )

    if white_pixel_count == 0:
        return None

    # 영상 왼쪽에 도로가 붙으면 도로의 오른쪽 흰선이고, 영상 오른쪽에
    # 도로가 붙으면 도로의 왼쪽 흰선이다.
    if (
        road_on_left >= WHITE_SIDE_MIN_ROAD_PIXELS
        and road_on_left
        > road_on_right * WHITE_SIDE_DOMINANCE_RATIO
    ):
        return "right"
    if (
        road_on_right >= WHITE_SIDE_MIN_ROAD_PIXELS
        and road_on_right
        > road_on_left * WHITE_SIDE_DOMINANCE_RATIO
    ):
        return "left"

    # 접촉량이 비슷하면 BEV 전체 중앙이 아니라 동일한 근거리 행 구간의
    # 주행 가능 영역 중심과 흰선 시작부 중심을 비교한다.
    road_band = drivable_bev[
        band_start_v:start_v + 1,
        :
    ]
    _road_v, road_u = np.nonzero(road_band)
    if road_u.size == 0:
        return None

    white_center_u = white_u_sum / white_pixel_count
    road_center_u = float(np.mean(road_u))
    if (
        white_center_u
        < road_center_u - WHITE_SIDE_CENTER_MARGIN_PX
    ):
        return "left"
    if (
        white_center_u
        > road_center_u + WHITE_SIDE_CENTER_MARGIN_PX
    ):
        return "right"
    return None


def extract_white_boundary_points(
    white_bev,
    side,
    component_data=None,
    component_sides=None
):
    """Extract the outer edge of the largest BEV white component per side."""

    if component_data is None:
        component_data = cv2.connectedComponentsWithStats(
            white_bev,
            connectivity=8
        )
    if len(component_data) == 4:
        component_count, labels, stats, _centroids = component_data
        allowed_labels = range(1, component_count)
    else:
        (
            component_count,
            labels,
            stats,
            _centroids,
            allowed_labels
        ) = component_data

    candidate_labels = []
    for label in allowed_labels:
        area = stats[label, cv2.CC_STAT_AREA]
        if area < WHITE_MIN_COMPONENT_AREA:
            continue

        if component_sides is not None:
            if component_sides.get(int(label)) != side:
                continue
            candidate_labels.append(label)
            continue

        # BEV 아래쪽이 차량과 가장 가까운 시작점이다. 코너에서 흰색
        # 성분이 옆으로 길게 꺾여도 전체 영역의 무게중심을 사용하지
        # 않고, 가장 가까운 행에 실제로 존재하는 픽셀의 중심으로
        # 왼쪽·오른쪽 흰선을 구분한다.
        start_v = (
            stats[label, cv2.CC_STAT_TOP]
            + stats[label, cv2.CC_STAT_HEIGHT]
            - 1
        )
        start_pixels_u = np.flatnonzero(
            labels[start_v] == label
        )
        if start_pixels_u.size == 0:
            continue
        start_u = float(np.mean(start_pixels_u))

        if side == "left" and start_u >= BEV_WIDTH / 2.0:
            continue
        if side == "right" and start_u < BEV_WIDTH / 2.0:
            continue
        candidate_labels.append(label)

    if not candidate_labels:
        return []

    selected_label = max(
        candidate_labels,
        key=lambda label: stats[
            label,
            cv2.CC_STAT_AREA
        ]
    )
    sampled_v = WHITE_SAMPLED_BEV_ROWS
    selected_rows = (
        labels[sampled_v] == selected_label
    )
    valid_rows = np.any(
        selected_rows,
        axis=1
    )
    if not np.any(valid_rows):
        return []

    # 각 행을 Python에서 flatnonzero로 반복하지 않고 전체 행의 첫/마지막
    # 픽셀을 한 번에 구한다. 왼쪽은 가장 왼쪽, 오른쪽은 가장 오른쪽인
    # 흰선 바깥 경계를 유지한다.
    if side == "left":
        boundary_u = np.argmax(
            selected_rows,
            axis=1
        )
    else:
        boundary_u = (
            BEV_WIDTH
            - 1
            - np.argmax(
                selected_rows[:, ::-1],
                axis=1
            )
        )

    valid_v = sampled_v[valid_rows]
    valid_u = boundary_u[valid_rows]
    metric_x = (
        BEV_X_MAX
        - valid_v * BEV_RESOLUTION
    )
    metric_y = (
        BEV_Y_MAX
        - valid_u * BEV_RESOLUTION
    )
    return [
        MetricPoint(float(x), float(y))
        for x, y in zip(metric_x, metric_y)
        if (
            BEV_X_MIN <= x <= BEV_X_MAX
            and BEV_Y_MIN <= y <= BEV_Y_MAX
        )
    ]


def fit_white_boundary(points):
    """Fit and trim one observed white road boundary in metric coordinates."""

    if len(points) < WHITE_MIN_FIT_POINTS:
        return LineModel(), []

    point_array = np.asarray(
        [(point.x, point.y) for point in points],
        dtype=np.float64
    )
    initial_line = fit_line_xy(
        point_array
    )
    if not initial_line.valid:
        return LineModel(), []

    initial_distances = np.abs(
        point_array[:, 0] * initial_line.a
        + point_array[:, 1] * initial_line.b
        + initial_line.c
    )
    inlier_indices = np.flatnonzero(
        initial_distances <= WHITE_FIT_DISTANCE_THRESHOLD_M
    )
    if len(inlier_indices) < WHITE_MIN_FIT_POINTS:
        return LineModel(), []
    inlier_array = point_array[inlier_indices]
    direction_x, direction_y = line_direction(initial_line)
    projected = (
        inlier_array[:, 0] * direction_x
        + inlier_array[:, 1] * direction_y
    )
    if float(np.ptp(projected)) < WHITE_MIN_FIT_SPAN_M:
        return LineModel(), []

    fitted_line = fit_line_xy(
        inlier_array
    )
    if not fitted_line.valid:
        return LineModel(), []

    final_distances = np.abs(
        inlier_array[:, 0] * fitted_line.a
        + inlier_array[:, 1] * fitted_line.b
        + fitted_line.c
    )
    final_local_indices = np.flatnonzero(
        final_distances <= WHITE_FIT_DISTANCE_THRESHOLD_M
    )
    if len(final_local_indices) < WHITE_MIN_FIT_POINTS:
        return LineModel(), []
    final_points = [
        points[int(inlier_indices[local_index])]
        for local_index in final_local_indices
    ]

    return fitted_line, final_points


def make_white_roi_mask(hsv_roi):
    """Create only the camera ROI white mask consumed by direct BEV remap."""

    white_mask = cv2.inRange(
        hsv_roi,
        WHITE_LOW,
        WHITE_HIGH
    )
    white_start_in_roi = max(
        0,
        WHITE_ROI_Y_START - ROI_Y_START
    )
    white_mask[:white_start_in_roi, :] = 0
    return white_mask


def filter_white_bev_by_drivable(
    white_bev,
    drivable_bev,
    return_component_data=False
):
    """Keep white components touching the vehicle-connected road area."""

    road_contact = cv2.dilate(
        drivable_bev,
        WHITE_ROAD_CONTACT_KERNEL,
        iterations=1
    )
    component_data = cv2.connectedComponentsWithStats(
        white_bev,
        connectivity=8
    )
    (
        component_count,
        labels,
        stats,
        centroids
    ) = component_data
    overlap = cv2.bitwise_and(
        white_bev,
        road_contact
    )
    touching_labels = np.unique(
        labels[overlap > 0]
    )
    touching_labels = touching_labels[
        touching_labels != 0
    ]
    filtered_white_bev = connected_labels_to_mask(
        labels,
        component_count,
        touching_labels
    )

    if not return_component_data:
        return filtered_white_bev
    return filtered_white_bev, (
        component_count,
        labels,
        stats,
        centroids,
        touching_labels
    )


def detect_white_boundaries(
    white_bev,
    component_data=None,
    drivable_bev=None
):
    """Return fitted left/right boundaries from the filtered BEV mask."""

    if component_data is None:
        component_data = cv2.connectedComponentsWithStats(
            white_bev,
            connectivity=8
        )
    component_sides = None
    if drivable_bev is not None:
        if len(component_data) == 4:
            (
                component_count,
                labels,
                stats,
                _centroids
            ) = component_data
            allowed_labels = range(1, component_count)
        else:
            (
                _component_count,
                labels,
                stats,
                _centroids,
                allowed_labels
            ) = component_data
        component_sides = {
            int(label): classify_white_component_side(
                labels,
                stats,
                int(label),
                drivable_bev
            )
            for label in allowed_labels
            if stats[int(label), cv2.CC_STAT_AREA]
            >= WHITE_MIN_COMPONENT_AREA
        }
    boundaries = []
    for side, color in (
        ("left", WHITE_LEFT_COLOR),
        ("right", WHITE_RIGHT_COLOR)
    ):
        points = extract_white_boundary_points(
            white_bev,
            side,
            component_data,
            component_sides
        )
        line, inliers = fit_white_boundary(
            points
        )
        if line.valid and inliers:
            boundaries.append(
                (side, line, inliers, color)
            )

    return boundaries


def build_primary_chain(points, start, second):
    """Follow one straight, gap-limited centroid chain from a near point."""

    dx = second.x - start.x
    dy = second.y - start.y
    gap = math.hypot(dx, dy)

    if (
        dx < PRIMARY_MIN_POINT_ADVANCE_M
        or gap > PRIMARY_MAX_POINT_GAP_M
    ):
        return []

    heading_deg = abs(
        math.degrees(
            math.atan2(dy, dx)
        )
    )
    if heading_deg > PRIMARY_MAX_HEADING_DEG:
        return []

    candidate = line_from_two_points(
        start,
        second
    )
    if not candidate.valid:
        return []

    direction_x = dx / gap
    direction_y = dy / gap
    ordered = []

    for point in points:
        along = (
            (point.x - start.x) * direction_x
            + (point.y - start.y) * direction_y
        )
        if along < -RANSAC_DISTANCE_THRESHOLD:
            continue
        if (
            point_line_distance(point, candidate)
            >= RANSAC_DISTANCE_THRESHOLD
        ):
            continue
        ordered.append((along, point))

    ordered.sort(key=lambda item: item[0])
    chain = [start]
    last = start
    last_along = 0.0

    for along, point in ordered:
        if point is start:
            continue
        if along <= last_along + 1e-6:
            continue

        point_gap = point_distance(last, point)
        if point_gap > PRIMARY_MAX_POINT_GAP_M:
            # 같은 무한 직선 위라도 중간 관측이 끊겼으면 도로 밖 물체로
            # 이어 붙이지 않는다.
            break

        chain.append(point)
        last = point
        last_along = along

    return chain


def select_continuous_primary_points(points):
    """Select the best line-shaped chain anchored at the nearest detections."""

    if len(points) < MIN_LINE_INLIERS:
        return []

    nearest_x = min(point.x for point in points)
    start_x_max = min(
        PRIMARY_SEED_MAX_X_M,
        nearest_x + PRIMARY_START_X_WINDOW_M
    )
    start_points = [
        point
        for point in points
        if point.x <= start_x_max
    ]

    # 차량 가까이에 실제 노란 점이 없으면 멀리 있는 차량이나 시설물만으로
    # 주행선을 새로 만들지 않는다.
    if not start_points:
        return []

    best_chain = []
    best_score = None

    for start in start_points:
        for second in points:
            if second is start:
                continue

            chain = build_primary_chain(
                points,
                start,
                second
            )
            if len(chain) < MIN_LINE_INLIERS:
                continue

            span = point_set_span(chain)
            if span < PRIMARY_MIN_SPAN_M:
                continue

            # 우선 더 많은 연속점을 사용하고, 같으면 더 긴 관측과 더 가까운
            # 시작점을 선택한다.
            score = (
                len(chain),
                span,
                -start.x
            )
            if best_score is None or score > best_score:
                best_score = score
                best_chain = chain

    return best_chain


def fit_primary_line(points):
    """Fit line1 only from a near-anchored, spatially continuous chain."""

    primary_points = select_continuous_primary_points(
        points
    )
    if len(primary_points) < MIN_LINE_INLIERS:
        return LineModel(), []

    line = refine_line(
        primary_points,
        list(range(len(primary_points)))
    )
    if not line.valid:
        return LineModel(), []

    return line, get_inlier_points(
        primary_points,
        line
    )


# ============================================================
# 15. Corner
# ============================================================

def line_direction(line):
    norm = math.hypot(
        line.a,
        line.b
    )
    if norm < 1e-8:
        return (0.0, 0.0)
    return (
        -line.b / norm,
        line.a / norm
    )


def line_angle_deg(
    line1,
    line2
):

    d1 = line_direction(
        line1
    )

    d2 = line_direction(
        line2
    )

    dot = abs(
        d1[0] * d2[0]
        + d1[1] * d2[1]
    )
    dot = max(0.0, min(1.0, dot))

    return math.degrees(
        math.acos(dot)
    )


def line_intersection(
    line1,
    line2
):

    det = (
        line1.a * line2.b
        - line2.a * line1.b
    )

    if abs(det) < 1e-8:
        return None

    x = (
        line1.b * line2.c
        - line2.b * line1.c
    ) / det

    y = (
        line1.c * line2.a
        - line2.c * line1.a
    ) / det

    return MetricPoint(
        float(x),
        float(y)
    )


def point_set_span(points, line=None):
    """Return point span, using O(n) projection for an existing fit line."""

    if len(points) < 2:
        return 0.0

    if line is not None and line.valid:
        direction_x, direction_y = line_direction(line)
        projected_min = float("inf")
        projected_max = -float("inf")
        for point in points:
            projected = (
                point.x * direction_x
                + point.y * direction_y
            )
            projected_min = min(projected_min, projected)
            projected_max = max(projected_max, projected)
        return projected_max - projected_min

    # 아직 선 모델이 없는 소수 노란점 체인은 기존의 정확한 2차원 최대
    # 거리를 유지한다.
    best = 0.0

    for i in range(len(points)):
        for j in range(i + 1, len(points)):
            best = max(
                best,
                math.hypot(
                    points[i].x - points[j].x,
                    points[i].y - points[j].y
                )
            )

    return best


def nearest_point_distance(reference, points):
    if not points:
        return float("inf")

    return min(
        math.hypot(
            reference.x - point.x,
            reference.y - point.y
        )
        for point in points
    )


def connected_corner_candidate(
    line1,
    line1_points,
    line2,
    line2_points
):
    """Accept line2 only when its measured segment connects to line1."""

    if not line1.valid or not line2.valid:
        return None

    if len(line2_points) < MIN_SECOND_LINE_INLIERS:
        return None

    if point_set_span(
        line2_points,
        line2
    ) < MIN_SECOND_LINE_SPAN_M:
        return None

    if line_angle_deg(line1, line2) < CORNER_MIN_ANGLE_DEG:
        return None

    corner = line_intersection(
        line1,
        line2
    )

    if corner is None:
        return None

    if not (
        BEV_X_MIN <= corner.x <= BEV_X_MAX
        and BEV_Y_MIN <= corner.y <= BEV_Y_MAX
    ):
        return None

    # 무한 직선끼리 교차하는 것만으로는 부족하다. 실제로 관측된 두 선분의
    # 끝이 교차점 가까이에 있어야 도로의 연속된 코너로 판단한다.
    if (
        nearest_point_distance(
            corner,
            line1_points
        ) > MAX_CORNER_ENDPOINT_GAP_M
    ):
        return None

    if (
        nearest_point_distance(
            corner,
            line2_points
        ) > MAX_CORNER_ENDPOINT_GAP_M
    ):
        return None

    ordered_line2 = sorted(
        line2_points,
        key=lambda point: math.hypot(
            point.x - corner.x,
            point.y - corner.y
        )
    )

    near_corner_count = sum(
        math.hypot(
            point.x - corner.x,
            point.y - corner.y
        ) <= MAX_CORNER_ENDPOINT_GAP_M
        for point in ordered_line2
    )

    # 교차점에 우연히 걸린 점 하나만으로는 연결된 선으로 인정하지 않는다.
    if near_corner_count < MIN_SECOND_POINTS_NEAR_CORNER:
        return None

    previous = corner

    for point in ordered_line2:
        gap = math.hypot(
            point.x - previous.x,
            point.y - previous.y
        )

        if gap > MAX_SECOND_LINE_POINT_GAP_M:
            return None

        previous = point

    return corner


def collect_second_line_chain(
    points,
    line,
    corner,
    direction
):
    """Collect one outward, gap-limited side of a line from its corner."""

    ordered = []

    for point in points:
        if (
            point_line_distance(point, line)
            >= RANSAC_DISTANCE_THRESHOLD
        ):
            continue

        along = (
            (point.x - corner.x) * direction[0]
            + (point.y - corner.y) * direction[1]
        )
        if along < -RANSAC_DISTANCE_THRESHOLD:
            continue

        ordered.append((along, point))

    ordered.sort(key=lambda item: item[0])
    chain = []
    previous = corner

    for _, point in ordered:
        gap = point_distance(previous, point)
        if gap > MAX_SECOND_LINE_POINT_GAP_M:
            # 교차점에서 시작한 연속 관측이 여기서 끊겼으므로, 같은 무한
            # 직선 위의 더 먼 잔디나 물체는 이어 붙이지 않는다.
            break

        chain.append(point)
        previous = point

    return chain


def fit_connected_second_line(
    points,
    line1,
    line1_points
):
    """Choose line2 from connected chains, not from the largest global fit."""

    if not line1.valid or not line1_points:
        return LineModel(), [], None

    line1_end_x = max(
        point.x
        for point in line1_points
    )
    search_x_min = (
        line1_end_x
        - SECOND_SEARCH_BEHIND_LINE1_M
    )
    search_x_max = min(
        BEV_X_MAX,
        line1_end_x
        + SECOND_SEARCH_AHEAD_LINE1_M
    )
    search_points = [
        point
        for point in points
        if (
            search_x_min <= point.x <= search_x_max
            and point_line_distance(point, line1)
            >= RANSAC_DISTANCE_THRESHOLD
        )
    ]

    if len(search_points) < MIN_SECOND_LINE_INLIERS:
        return LineModel(), [], None

    best_line = LineModel()
    best_points = []
    best_corner = None
    best_score = None
    tested_chains = set()

    for i in range(len(search_points)):
        for j in range(i + 1, len(search_points)):
            candidate = line_from_two_points(
                search_points[i],
                search_points[j]
            )
            if not candidate.valid:
                continue
            if (
                line_angle_deg(line1, candidate)
                < CORNER_MIN_ANGLE_DEG
            ):
                continue

            corner = line_intersection(
                line1,
                candidate
            )
            if corner is None:
                continue
            if not (
                BEV_X_MIN <= corner.x <= BEV_X_MAX
                and BEV_Y_MIN <= corner.y <= BEV_Y_MAX
            ):
                continue

            line1_gap = nearest_point_distance(
                corner,
                line1_points
            )
            if line1_gap > MAX_CORNER_ENDPOINT_GAP_M:
                continue

            base_direction = line_direction(candidate)

            # 교차점에서 나가는 두 방향을 따로 검사한다. 반대편에 있는
            # 잔디 점이 정상 진출 선분 사이에 끼어드는 것을 막는다.
            for direction_sign in (1.0, -1.0):
                direction = (
                    base_direction[0] * direction_sign,
                    base_direction[1] * direction_sign
                )
                chain = collect_second_line_chain(
                    search_points,
                    candidate,
                    corner,
                    direction
                )
                if len(chain) < MIN_SECOND_LINE_INLIERS:
                    continue

                chain_key = tuple(
                    sorted(id(point) for point in chain)
                )
                if chain_key in tested_chains:
                    continue
                tested_chains.add(chain_key)

                chain_span = point_set_span(
                    chain,
                    candidate
                )
                if chain_span < MIN_SECOND_LINE_SPAN_M:
                    continue

                refined = refine_line(
                    chain,
                    list(range(len(chain)))
                )
                if not refined.valid:
                    continue

                refined_corner = line_intersection(
                    line1,
                    refined
                )
                if refined_corner is None:
                    continue

                refined_chain = collect_second_line_chain(
                    search_points,
                    refined,
                    refined_corner,
                    direction
                )
                accepted_corner = connected_corner_candidate(
                    line1,
                    line1_points,
                    refined,
                    refined_chain
                )
                if accepted_corner is None:
                    continue

                line2_gap = nearest_point_distance(
                    accepted_corner,
                    refined_chain
                )
                accepted_line1_gap = nearest_point_distance(
                    accepted_corner,
                    line1_points
                )
                span = point_set_span(
                    refined_chain,
                    refined
                )
                score = (
                    len(refined_chain),
                    span,
                    -(accepted_line1_gap + line2_gap)
                )

                if best_score is None or score > best_score:
                    best_score = score
                    best_line = refined
                    best_points = refined_chain
                    best_corner = accepted_corner

    return best_line, best_points, best_corner


# ============================================================
# 16. Line projection/path
# ============================================================

def project_point_to_line(
    point,
    line
):

    d = (
        line.a * point.x
        + line.b * point.y
        + line.c
    )

    return MetricPoint(
        point.x - d * line.a,
        point.y - d * line.b
    )


def point_distance(
    p1,
    p2
):

    return math.hypot(
        p1.x - p2.x,
        p1.y - p2.y
    )


def normalize_angle(angle):
    """Normalize radians to [-pi, pi)."""

    return (
        angle + math.pi
    ) % (2.0 * math.pi) - math.pi


def make_fitted_segment(
    line,
    inlier_points,
    start,
    end
):
    if (
        not line.valid
        or not inlier_points
        or start is None
        or end is None
    ):
        return None

    squared_errors = [
        point_line_distance(
            point,
            line
        ) ** 2
        for point in inlier_points
    ]
    rmse = math.sqrt(
        sum(squared_errors)
        / len(squared_errors)
    )
    heading = math.atan2(
        end.y - start.y,
        end.x - start.x
    )

    return FittedSegment(
        heading_rad=normalize_angle(heading),
        rmse_m=rmse
    )


def path_distance_to_index(path, index):
    distance = 0.0

    for i in range(1, index + 1):
        distance += point_distance(
            path[i - 1],
            path[i]
        )

    return distance


def calculate_lane_confidence(
    raw_count,
    accepted_count,
    incoming,
    outgoing
):
    if incoming is None or raw_count <= 0:
        return 0.0

    inlier_ratio = min(
        1.0,
        accepted_count / raw_count
    )
    worst_rmse = incoming.rmse_m

    if outgoing is not None:
        worst_rmse = max(
            worst_rmse,
            outgoing.rmse_m
        )

    error_score = max(
        0.0,
        1.0
        - worst_rmse
        / RANSAC_DISTANCE_THRESHOLD
    )

    return min(
        1.0,
        max(
            0.0,
            0.6 * inlier_ratio
            + 0.4 * error_score
        )
    )


def nearest_projected_point(
    points,
    line
):

    best = None
    best_d = float("inf")

    for p in points:

        q = project_point_to_line(
            p,
            line
        )

        d = math.hypot(
            q.x,
            q.y
        )

        if d < best_d:
            best_d = d
            best = q

    return best


def farthest_projected_point(
    points,
    line,
    reference
):

    best = None
    best_d = -1

    for p in points:

        q = project_point_to_line(
            p,
            line
        )

        d = point_distance(
            q,
            reference
        )

        if d > best_d:
            best_d = d
            best = q

    return best


def append_segment(
    path,
    start,
    end,
    include_start=True
):

    length = point_distance(
        start,
        end
    )

    if length < 1e-8:
        return

    steps = max(
        1,
        int(
            math.ceil(
                length
                / PATH_STEP_M
            )
        )
    )

    for i in range(
        steps + 1
    ):

        if (
            not include_start
            and i == 0
        ):
            continue

        t = i / steps

        if i == steps:
            path.append(
                MetricPoint(
                    end.x,
                    end.y
                )
            )
        else:
            path.append(
                MetricPoint(
                    start.x
                    + t
                    * (end.x - start.x),

                    start.y
                    + t
                    * (end.y - start.y)
                )
            )


# ============================================================
# Main
# ============================================================

class SimulatorCameraCapture(Node):
    """Capture camera frames and optionally render controller debug output."""

    def __init__(self, node_name="amet_bev_sim_capture"):
        super().__init__(
            node_name
        )

        self.frame = None
        self.frame_sequence = 0
        self.tilt_sent = False
        self.camera_ready_at = float("inf")
        self.web_viewer = None
        self.visualization_source = str(
            self.declare_parameter(
                "visualization_source",
                VISUALIZATION_SOURCE_CAMERA
            ).value
        ).strip().lower()

        if self.visualization_source not in (
            VISUALIZATION_SOURCE_CAMERA,
            VISUALIZATION_SOURCE_PLANNING_DEBUG
        ):
            raise RuntimeError(
                "visualization_source must be 'camera' or 'planning_debug'"
            )

        if (
            self.visualization_source
            == VISUALIZATION_SOURCE_PLANNING_DEBUG
        ):
            self.planning_debug_topic = str(
                self.declare_parameter(
                    "planning_debug_topic",
                    PLANNING_DEBUG_TOPIC
                ).value
            )
            self.planning_debug_subscription = self.create_subscription(
                MarkerArray,
                self.planning_debug_topic,
                self.on_planning_debug,
                10
            )
            # Viewer-only mode must not command the camera or subscribe to its
            # frames. The semantic node remains the sole lane publisher.
            self.tilt_publisher = None
            self.image_subscription = None
            self.initial_tilt_timer = None
            self.tilt_timer = None
            return

        self.tilt_publisher = (
            self.create_publisher(
                Float64,
                CAMERA_TILT_TOPIC,
                1
            )
        )

        self.image_subscription = (
            self.create_subscription(
                CompressedImage,
                CAMERA_TOPIC,
                self.on_image,
                CAMERA_QOS
            )
        )

        # 최초 명령은 ROS discovery가 끝나는 즉시 보내고, 이후에는
        # 시뮬레이터의 피치 초기화를 막기 위해 낮은 주기로 재발행한다.
        self.initial_tilt_timer = (
            self.create_timer(
                0.1,
                self.publish_initial_tilt
            )
        )
        self.tilt_timer = (
            self.create_timer(
                CAMERA_TILT_COMMAND_PERIOD_SEC,
                self.publish_tilt
            )
        )

    def on_planning_debug(self, message):
        """Draw the controller reference path, actual LD target, and mode."""

        if self.web_viewer is None:
            return

        path = None
        left_boundary = None
        right_boundary = None
        lookahead_target = None
        driving_mode_label = None
        for marker in message.markers:
            if marker.ns not in (
                LEFT_BOUNDARY_MARKER_NAMESPACE,
                RIGHT_BOUNDARY_MARKER_NAMESPACE,
                REFERENCE_PATH_MARKER_NAMESPACE,
                LOOKAHEAD_TARGET_MARKER_NAMESPACE,
                DRIVING_MODE_MARKER_NAMESPACE
            ):
                continue
            if marker.header.frame_id != "base_link":
                self.get_logger().warning(
                    "Ignoring planning marker outside base_link: "
                    f"{marker.header.frame_id}"
                )
                return
            marker_path = [
                MetricPoint(float(point.x), float(point.y))
                for point in marker.points
            ]
            if marker.ns == LEFT_BOUNDARY_MARKER_NAMESPACE:
                left_boundary = marker_path
            elif marker.ns == RIGHT_BOUNDARY_MARKER_NAMESPACE:
                right_boundary = marker_path
            elif marker.ns == REFERENCE_PATH_MARKER_NAMESPACE:
                path = marker_path
            elif marker.ns == LOOKAHEAD_TARGET_MARKER_NAMESPACE and marker.points:
                point = marker.points[0]
                lookahead_target = MetricPoint(
                    float(point.x),
                    float(point.y)
                )
            elif marker.ns == DRIVING_MODE_MARKER_NAMESPACE:
                driving_mode_label = str(marker.text)

        if path is not None and len(path) >= 2:
            self.web_viewer.publish(
                render_planning_reference_path(
                    path,
                    lookahead_target,
                    driving_mode_label,
                    left_boundary,
                    right_boundary
                )
            )

    def publish_initial_tilt(self):

        if self.tilt_sent:
            self.initial_tilt_timer.cancel()
            return

        self.publish_tilt()
        if self.tilt_sent:
            self.initial_tilt_timer.cancel()

    def publish_tilt(self):
        # 생성자에서 바로 발행하면 ROS discovery 전에 유실될 수 있다.
        if (
            self.tilt_publisher
            .get_subscription_count()
            == 0
        ):
            return

        command = Float64()
        command.data = math.radians(
            CAMERA_TILT_COMMAND_DEG
        )

        self.tilt_publisher.publish(
            command
        )

        # 최초 명령에서만 카메라 안정화 시간을 적용한다. 이후 주기적인
        # 재발행 때문에 매번 영상 입력을 막아서는 안 된다.
        if self.tilt_sent:
            return

        self.tilt_sent = True
        self.camera_ready_at = (
            time.monotonic()
            + CAMERA_SETTLE_SEC
        )

        self.get_logger().info(
            "Publishing camera tilt continuously: "
            f"{CAMERA_TILT_COMMAND_DEG:.1f} deg "
            f"({command.data:.6f} rad), "
            f"period={CAMERA_TILT_COMMAND_PERIOD_SEC:.1f}s"
        )

    def on_image(self, message):

        if not self.tilt_sent:
            return

        if (
            time.monotonic()
            < self.camera_ready_at
        ):
            return

        encoded = np.frombuffer(
            message.data,
            dtype=np.uint8
        )

        frame = cv2.imdecode(
            encoded,
            cv2.IMREAD_COLOR
        )

        if frame is None:
            self.get_logger().warning(
                "Failed to decode simulator JPEG"
            )
            return

        # depth=1 QoS이므로 처리 속도보다 카메라가 빠르면 오래된 프레임은
        # 버리고 가장 최근 프레임을 처리한다.
        self.frame = frame
        self.frame_sequence += 1


def process_frame(
    frame,
    corner_tracker=None,
    frame_sequence=0,
    hsv_roi=None,
    yellow_mask=None
):
    """Run the yellow-centerline pipeline once for one camera frame."""

    if (
        frame.shape[1]
        != IMAGE_WIDTH
        or
        frame.shape[0]
        != IMAGE_HEIGHT
    ):
        raise RuntimeError(
            "Image must be exactly "
            f"{IMAGE_WIDTH}x{IMAGE_HEIGHT}"
        )

    # --------------------------------------
    # Yellow mask
    # --------------------------------------

    if hsv_roi is None:
        hsv_roi = make_hsv_roi(frame)
    if yellow_mask is None:
        yellow_mask = make_roi_color_mask(
            hsv_roi,
            YELLOW_LOW,
            YELLOW_HIGH
        )

    metric_points = (
        extract_centroids_from_original(
            yellow_mask
        )
    )

    # --------------------------------------
    # Near-anchored continuous line 1
    # --------------------------------------

    line1, line1_points = fit_primary_line(
        metric_points
    )

    if line1.valid and line1_points:
        line1_end_x = max(
            point.x
            for point in line1_points
        )
        distant_x_min = max(
            BEV_X_MIN,
            line1_end_x
            - SECOND_SEARCH_BEHIND_LINE1_M
        )
        distant_x_max = min(
            BEV_X_MAX,
            line1_end_x
            + SECOND_SEARCH_AHEAD_LINE1_M
        )
        distant_metric_points = extract_centroids_from_hsv_range(
            hsv_roi,
            DISTANT_YELLOW_LOW,
            DISTANT_YELLOW_HIGH,
            distant_x_min,
            distant_x_max
        )
    else:
        distant_metric_points = []

    # --------------------------------------
    # Relaxed-HSV, line1-connected line 2
    # --------------------------------------

    (
        line2,
        line2_points,
        corner_candidate
    ) = fit_connected_second_line(
        distant_metric_points,
        line1,
        line1_points
    )

    if corner_tracker is None:
        corner = corner_candidate
    else:
        corner = corner_tracker.update(
            corner_candidate
        )

    has_corner = corner is not None

    # 도로 밖 노란 면이 자체적으로 직선을 만들어도 중앙선과 연결되지
    # 않았다면 최종 경로에서 제외한다.
    if not has_corner:
        line2 = LineModel()
        line2_points = []

    # --------------------------------------
    # Path
    # --------------------------------------

    path = []
    corner_index = None
    incoming_line = LineModel()
    outgoing_line = LineModel()
    incoming_points = []
    outgoing_points = []
    incoming_start = None
    incoming_end = None
    outgoing_start = None
    outgoing_end = None

    if has_corner:

        near1 = (
            nearest_projected_point(
                line1_points,
                line1
            )
        )

        near2 = (
            nearest_projected_point(
                line2_points,
                line2
            )
        )

        d1 = math.hypot(
            near1.x,
            near1.y
        )

        d2 = math.hypot(
            near2.x,
            near2.y
        )

        if d1 <= d2:

            incoming_line = line1
            outgoing_line = line2

            incoming_points = (
                line1_points
            )

            outgoing_points = (
                line2_points
            )

        else:

            incoming_line = line2
            outgoing_line = line1

            incoming_points = (
                line2_points
            )

            outgoing_points = (
                line1_points
            )

        incoming_start = (
            nearest_projected_point(
                incoming_points,
                incoming_line
            )
        )

        incoming_end = corner
        outgoing_start = corner
        outgoing_end = (
            farthest_projected_point(
                outgoing_points,
                outgoing_line,
                corner
            )
        )

        append_segment(
            path,
            incoming_start,
            corner,
            True
        )

        corner_index = len(path) - 1

        append_segment(
            path,
            corner,
            outgoing_end,
            False
        )

    elif line1.valid:

        incoming_line = line1
        incoming_points = line1_points
        incoming_start = (
            nearest_projected_point(
                line1_points,
                line1
            )
        )

        incoming_end = (
            farthest_projected_point(
                line1_points,
                line1,
                incoming_start
            )
        )

        append_segment(
            path,
            incoming_start,
            incoming_end,
            True
        )

    incoming_segment = make_fitted_segment(
        incoming_line,
        incoming_points,
        incoming_start,
        incoming_end
    )
    outgoing_segment = make_fitted_segment(
        outgoing_line,
        outgoing_points,
        outgoing_start,
        outgoing_end
    )

    valid = (
        incoming_segment is not None
        and len(path) >= 2
    )
    accepted_centroid_count = (
        len(incoming_points)
        + len(outgoing_points)
    )
    confidence = calculate_lane_confidence(
        len(metric_points),
        accepted_centroid_count,
        incoming_segment,
        outgoing_segment
    )

    if corner_index is None:
        distance_to_corner = None
    else:
        distance_to_corner = path_distance_to_index(
            path,
            corner_index
        )

    if incoming_segment is None:
        incoming_heading = None
    else:
        incoming_heading = incoming_segment.heading_rad

    lane_result = LaneResult(
        valid=valid,
        frame_sequence=frame_sequence,
        path=path,
        has_corner=has_corner,
        distance_to_corner_m=distance_to_corner,
        incoming_heading_rad=incoming_heading,
        confidence=confidence,
        raw_centroid_count=len(metric_points),
        accepted_centroid_count=accepted_centroid_count
    )

    return lane_result


class YellowCenterlineDetector:
    """Stateful import API for consecutive BGR camera frames."""

    def __init__(self):
        self.corner_tracker = CornerTracker()
        self.frame_sequence = 0

    def process(
        self,
        frame,
        frame_sequence=None,
        hsv_roi=None,
        yellow_mask=None
    ):
        """Return LaneResult for planning/control."""

        if frame_sequence is None:
            self.frame_sequence += 1
        else:
            self.frame_sequence = int(frame_sequence)

        return process_frame(
            frame,
            self.corner_tracker,
            self.frame_sequence,
            hsv_roi,
            yellow_mask
        )


def consume_cli_visualization_mode():
    """Consume an optional ``off``/``gui`` positional argument before ROS."""

    if len(sys.argv) < 2:
        return VISUALIZATION_MODE_GUI

    requested_mode = sys.argv[1].strip().lower()
    if requested_mode not in (
        VISUALIZATION_MODE_OFF,
        VISUALIZATION_MODE_GUI
    ):
        # --ros-args 등 ROS 2 인자는 수정하지 않는다.
        return VISUALIZATION_MODE_GUI

    del sys.argv[1]
    return requested_mode


def main():
    cli_visualization_mode = consume_cli_visualization_mode()
    rclpy.init()
    node = SimulatorCameraCapture()
    # GUI가 planning debug를 표시하더라도 카메라 인지와 중심선 발행은
    # 중단하지 않는다. visualization_source는 화면에 그릴 소스만 선택한다.
    planning_lane_topic = None
    planning_lane_publisher = None
    if node.visualization_source == VISUALIZATION_SOURCE_CAMERA:
        planning_lane_topic = node.declare_parameter(
            "planning_lane_topic",
            PLANNING_LANE_TOPIC
        ).value
        planning_lane_publisher = node.create_publisher(
            PlanningLaneResult,
            planning_lane_topic,
            PLANNING_QOS
        )
    visualization_mode = str(
        node.declare_parameter(
            "visualization_mode",
            cli_visualization_mode
        ).value
    ).strip().lower()

    if visualization_mode not in (
        VISUALIZATION_MODE_OFF,
        VISUALIZATION_MODE_GUI
    ):
        raise RuntimeError(
            "visualization_mode must be 'off' or 'gui'"
        )

    show_gui = (
        visualization_mode == VISUALIZATION_MODE_GUI
    )
    bev_map_x, bev_map_y = build_metric_bev_map()
    # 흰 마스크는 ROI 높이만 만들기 때문에 원본 영상 기준 map_y를
    # ROI 기준으로 한 번만 옮겨 프레임마다 전체 마스크 생성을 피한다.
    white_bev_map_y = (
        bev_map_y - float(ROI_Y_START)
    ).astype(np.float32)
    web_viewer = None

    if show_gui:
        web_gui_port = int(
            node.declare_parameter(
                "web_gui_port",
                WEB_GUI_PORT
            ).value
        )
        try:
            web_viewer = BevWebViewer(
                WEB_GUI_HOST,
                web_gui_port
            )
        except OSError as error:
            raise RuntimeError(
                f"Cannot start BEV web GUI on port {web_gui_port}: "
                f"{error}"
            ) from error

    node.web_viewer = web_viewer
    if (
        node.visualization_source
        == VISUALIZATION_SOURCE_PLANNING_DEBUG
    ):
        if not show_gui:
            raise RuntimeError(
                "planning_debug visualization requires visualization_mode=gui"
            )
        node.get_logger().info(
            "Viewer-only mode: visualizing road edges and the controller's "
            f"base_link reference from {node.planning_debug_topic}; "
            f"web GUI=http://localhost:{web_gui_port}"
        )
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            node.get_logger().info("Ctrl+C detected")
        finally:
            web_viewer.close()
            node.destroy_node()
            rclpy.shutdown()
        return

    detector = YellowCenterlineDetector()
    deadline = time.monotonic() + CAMERA_CAPTURE_TIMEOUT_SEC
    last_sequence = 0
    processed_frames = 0
    report_started_at = time.monotonic()
    report_started_sequence = 0
    processing_time_total_sec = 0.0
    processing_time_max_sec = 0.0
    visualization_time_total_sec = 0.0

    node.get_logger().info(
        f"Waiting for {CAMERA_TOPIC}; "
        f"pitch model={CAMERA_PITCH_DOWN_DEG:.1f} deg; "
        f"planning output={planning_lane_topic}; "
        f"visualization={visualization_mode.upper()}"
    )

    if not show_gui:
        node.get_logger().info(
            "Timing mode: visualization calculations are disabled "
            "(no color remap/JPEG/web server)"
        )
    else:
        node.get_logger().info(
            "BEV web GUI is ready on port "
            f"{web_gui_port}; open PhysiCar MYAPP (/myapp/)"
        )

    try:
        while rclpy.ok():
            rclpy.spin_once(
                node,
                timeout_sec=0.01
            )

            if node.frame_sequence == last_sequence:
                if (
                    last_sequence == 0
                    and time.monotonic() >= deadline
                ):
                    if not node.tilt_sent:
                        raise RuntimeError(
                            "No subscriber found on "
                            f"{CAMERA_TILT_TOPIC}"
                        )
                    raise RuntimeError(
                        "No valid JPEG received from "
                        f"{CAMERA_TOPIC}"
                    )
                continue

            # spin_once와 처리가 같은 스레드에서 실행되고 콜백은
            # 기존 배열을 수정하지 않고 새 배열을 대입하므로 복사하지 않는다.
            frame = node.frame
            last_sequence = node.frame_sequence
            processing_started_at = time.perf_counter()
            hsv_roi = make_hsv_roi(frame)
            yellow_mask = make_roi_color_mask(
                hsv_roi,
                YELLOW_LOW,
                YELLOW_HIGH
            )
            result = detector.process(
                frame,
                last_sequence,
                hsv_roi,
                yellow_mask
            )
            drivable_bev = make_drivable_bev(
                frame,
                bev_map_x,
                bev_map_y,
                yellow_mask
            )
            drivable_center_path = extract_drivable_center_path(
                drivable_bev
            )
            # 흰선은 GUI 전용 정보가 아니다. 시각화 OFF에서도 계산해
            # 같은 프레임의 판단제어 메시지에 5개 경로를 포함한다.
            white_bev, white_result = process_white_lanes(
                hsv_roi,
                bev_map_x,
                white_bev_map_y,
                drivable_bev
            )
            drivable_data = make_planning_drivable_data(
                drivable_bev
            )
            planning_message = make_planning_lane_message(
                result,
                drivable_data,
                white_result
            )
            processing_time_sec = (
                time.perf_counter()
                - processing_started_at
            )
            processing_time_total_sec += processing_time_sec
            processing_time_max_sec = max(
                processing_time_max_sec,
                processing_time_sec
            )
            planning_lane_publisher.publish(
                planning_message
            )

            if (
                show_gui
                and node.visualization_source
                == VISUALIZATION_SOURCE_CAMERA
            ):
                visualization_started_at = time.perf_counter()
                color_bev = render_color_bev_path(
                    frame,
                    result,
                    bev_map_x,
                    bev_map_y,
                    drivable_bev,
                    drivable_center_path,
                    white_bev,
                    white_result
                )
                web_viewer.publish(color_bev)
                visualization_time_total_sec += (
                    time.perf_counter()
                    - visualization_started_at
                )

            processed_frames += 1

            now = time.monotonic()
            elapsed = now - report_started_at
            if elapsed >= 1.0:
                received_frames = max(
                    0,
                    last_sequence - report_started_sequence
                )
                dropped_frames = max(
                    0,
                    received_frames - processed_frames
                )
                camera_fps = received_frames / elapsed
                output_fps = processed_frames / elapsed
                average_processing_ms = (
                    1000.0
                    * processing_time_total_sec
                    / processed_frames
                )
                maximum_processing_ms = (
                    1000.0 * processing_time_max_sec
                )
                processing_capacity_fps = (
                    1000.0 / average_processing_ms
                    if average_processing_ms > 0.0
                    else 0.0
                )

                node.get_logger().info(
                    "Rates | "
                    f"camera={camera_fps:.1f} FPS, "
                    f"output={output_fps:.1f} FPS, "
                    f"dropped={dropped_frames}"
                )

                if show_gui:
                    average_visualization_ms = (
                        1000.0
                        * visualization_time_total_sec
                        / processed_frames
                    )
                    visualization_text = (
                        f"{average_visualization_ms:.2f} ms avg"
                    )
                else:
                    visualization_text = "OFF"

                node.get_logger().info(
                    "Timing | "
                    f"perception={average_processing_ms:.2f} ms avg/"
                    f"{maximum_processing_ms:.2f} ms max, "
                    f"capacity={processing_capacity_fps:.1f} FPS, "
                    f"visualization={visualization_text}"
                )
                node.get_logger().info(
                    "Result | "
                    f"centroids={result.accepted_centroid_count}/"
                    f"{result.raw_centroid_count}, "
                    f"path={len(result.path)}, "
                    "drivable_center="
                    f"{bool(drivable_center_path)}, "
                    f"corner={result.has_corner}, "
                    f"confidence={result.confidence:.2f}"
                )
                processed_frames = 0
                report_started_at = now
                report_started_sequence = last_sequence
                processing_time_total_sec = 0.0
                processing_time_max_sec = 0.0
                visualization_time_total_sec = 0.0

    except KeyboardInterrupt:
        node.get_logger().info("Ctrl+C detected")
    finally:
        if web_viewer is not None:
            web_viewer.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
