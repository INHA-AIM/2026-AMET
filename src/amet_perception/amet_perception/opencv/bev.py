import math
import time
from dataclasses import dataclass

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float64


# ============================================================
# 0. PhysiCar simulator ROS input
# ============================================================

CAMERA_TOPIC = "/camera/image_raw/compressed"
CAMERA_TILT_TOPIC = "/camera/tilt"
CAMERA_TILT_COMMAND_DEG = -15.0
CAMERA_SETTLE_SEC = 0.5
CAMERA_CAPTURE_TIMEOUT_SEC = 15.0

# OFF: 알고리즘만, FULL: 기존 5개 검증 창
DEBUG_MODE = "FULL"

CAMERA_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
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
HFOV_DEG = math.degrees(HFOV_RAD)

FX = IMAGE_WIDTH / (
    2.0 * math.tan(HFOV_RAD / 2.0)
)

# Gazebo perspective camera, square pixel assumption
FY = FX

CX = IMAGE_WIDTH / 2.0
CY = IMAGE_HEIGHT / 2.0

VFOV_RAD = 2.0 * math.atan(
    (IMAGE_HEIGHT / 2.0) / FY
)

VFOV_DEG = math.degrees(VFOV_RAD)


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


# 실제 안정화된 카메라 pitch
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
    [0, 126, 98],
    dtype=np.uint8
)

YELLOW_HIGH = np.array(
    [24, 255, 255],
    dtype=np.uint8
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

BEV_X_MIN = 0.20
BEV_X_MAX = 2.00

BEV_Y_MIN = -0.50
BEV_Y_MAX = 0.50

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


# ============================================================
# 5. Connected Component parameters
# ============================================================

# 원본 영상에서는 먼 dash가 작으므로 너무 크게 잡으면 안 됨.
MIN_COMPONENT_AREA = 4
MAX_COMPONENT_AREA = 20000


# ============================================================
# 6. RANSAC
# ============================================================

RANSAC_ITERATIONS = 300

# centroid -> line 최대 거리
# 3 cm
RANSAC_DISTANCE_THRESHOLD = 0.03

MIN_LINE_INLIERS = 2

CORNER_MIN_ANGLE_DEG = 65.0

# 차량 가까운 점으로 주행 중인 중앙선을 먼저 고정한다.
PRIMARY_SEED_MAX_X_M = 0.75

# 두 번째 선은 실제 코너로 이어지는 충분한 관측이 있을 때만 사용한다.
MIN_SECOND_LINE_INLIERS = 3
MIN_SECOND_LINE_SPAN_M = 0.25
MAX_CORNER_ENDPOINT_GAP_M = 0.30
MAX_SECOND_LINE_POINT_GAP_M = 0.30
MIN_SECOND_POINTS_NEAR_CORNER = 2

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
# 8. Ground -> image
# ============================================================

def ground_to_pixel(x, y):
    """
    Vehicle metric ground point (X,Y,0)
        -> camera optical coordinate
        -> image pixel (u,v)
    """

    p_base = np.array(
        [x, y, 0.0],
        dtype=np.float64
    )

    delta = (
        p_base
        - CAMERA_POSITION
    )

    # base -> optical
    p_optical = (
        R_BASE_FROM_OPTICAL.T
        @ delta
    )

    xc = float(p_optical[0])
    yc = float(p_optical[1])
    zc = float(p_optical[2])

    if zc <= 1e-6:
        return None

    xn = xc / zc
    yn = yc / zc

    u = FX * xn + CX
    v = FY * yn + CY

    return u, v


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

    ray_optical = np.array(
        [
            x_normalized,
            y_normalized,
            1.0
        ],
        dtype=np.float64
    )

    # optical -> base
    ray_base = (
        R_BASE_FROM_OPTICAL
        @ ray_optical
    )

    # Ground intersection requires a downward ray.
    if ray_base[2] >= -1e-8:
        return None

    scale = (
        -CAMERA_Z
        / ray_base[2]
    )

    if scale <= 0:
        return None

    point = (
        CAMERA_POSITION
        + scale * ray_base
    )

    x = float(point[0])
    y = float(point[1])

    if x <= 0:
        return None

    return MetricPoint(
        x=x,
        y=y
    )


# ============================================================
# 10. Build Metric BEV map
# ============================================================

def build_ipm_map():

    map_x = np.full(
        (BEV_HEIGHT, BEV_WIDTH),
        -1,
        dtype=np.float32
    )

    map_y = np.full(
        (BEV_HEIGHT, BEV_WIDTH),
        -1,
        dtype=np.float32
    )

    for v_bev in range(BEV_HEIGHT):

        x = (
            BEV_X_MAX
            - (v_bev + 0.5)
            * BEV_RESOLUTION
        )

        for u_bev in range(BEV_WIDTH):

            y = (
                BEV_Y_MAX
                - (u_bev + 0.5)
                * BEV_RESOLUTION
            )

            pixel = ground_to_pixel(
                x,
                y
            )

            if pixel is None:
                continue

            u, v = pixel

            if (
                0 <= u < IMAGE_WIDTH
                and
                0 <= v < IMAGE_HEIGHT
            ):
                map_x[
                    v_bev,
                    u_bev
                ] = u

                map_y[
                    v_bev,
                    u_bev
                ] = v

    return map_x, map_y


# ============================================================
# 11. HSV yellow mask
# ============================================================

def make_yellow_mask(frame):

    full_mask = np.zeros(
        (
            IMAGE_HEIGHT,
            IMAGE_WIDTH
        ),
        dtype=np.uint8
    )

    # HSV 연산은 y=120 이후만
    roi = frame[
        ROI_Y_START:IMAGE_HEIGHT,
        :
    ]

    hsv = cv2.cvtColor(
        roi,
        cv2.COLOR_BGR2HSV
    )

    roi_mask = cv2.inRange(
        hsv,
        YELLOW_LOW,
        YELLOW_HIGH
    )

    full_mask[
        ROI_Y_START:,
        :
    ] = roi_mask

    return full_mask


# ============================================================
# 12. Metric <-> BEV pixel
# ============================================================

def metric_to_bev_pixel(point):

    u = (
        BEV_Y_MAX
        - point.y
    ) / BEV_RESOLUTION

    v = (
        BEV_X_MAX
        - point.x
    ) / BEV_RESOLUTION

    return (
        int(round(u)),
        int(round(v))
    )


# ============================================================
# 13. Connected Components
#
# IMPORTANT:
# 이제 BEV mask가 아니라 ORIGINAL mask에서 수행.
# ============================================================

def extract_centroids_from_original(
    yellow_mask,
    original_debug
):

    (
        num_labels,
        labels,
        stats,
        centroids
    ) = cv2.connectedComponentsWithStats(
        yellow_mask,
        connectivity=8
    )

    # metric 좌표와 원본 image 좌표를 함께 저장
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

        u, v = centroids[label]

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

        if not (
            BEV_Y_MIN
            <= metric.y
            <= BEV_Y_MAX
        ):
            continue

        detections.append(
            (
                metric,
                u,
                v
            )
        )

    # ========================================================
    # 차량 가까운 순서로 먼저 정렬
    #
    # X가 작음 = 차량 가까움
    # ========================================================

    detections.sort(
        key=lambda item: item[0].x
    )

    metric_points = []

    # ========================================================
    # 정렬한 다음 번호를 그림
    # → Original과 BEV 번호가 동일해짐
    # ========================================================

    for i, (
        metric,
        u,
        v
    ) in enumerate(detections):

        metric_points.append(
            metric
        )

        cv2.circle(
            original_debug,
            (
                int(round(u)),
                int(round(v))
            ),
            5,
            (0, 0, 255),
            -1
        )

        cv2.putText(
            original_debug,
            str(i),
            (
                int(u) + 6,
                int(v) - 6
            ),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 0, 255),
            1,
            cv2.LINE_AA
        )

    return metric_points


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


def refine_line(
    points,
    inlier_indices
):

    if len(inlier_indices) < 2:
        return LineModel()

    fit_points = np.array(
        [
            [
                points[i].x,
                points[i].y
            ]
            for i in inlier_indices
        ],
        dtype=np.float32
    )

    fit_points = (
        fit_points.reshape(
            -1,
            1,
            2
        )
    )

    (
        vx,
        vy,
        x0,
        y0
    ) = cv2.fitLine(
        fit_points,
        cv2.DIST_L2,
        0,
        0.01,
        0.01
    ).flatten()

    a = -float(vy)
    b = float(vx)

    norm = math.hypot(
        a,
        b
    )

    if norm < 1e-8:
        return LineModel()

    a /= norm
    b /= norm

    c = -(
        a * float(x0)
        + b * float(y0)
    )

    return LineModel(
        a=a,
        b=b,
        c=c,
        inliers=list(
            inlier_indices
        ),
        valid=True
    )


def fit_line_ransac(
    points
):

    if len(points) < 2:
        return LineModel()

    rng = np.random.default_rng(
        42
    )

    best_inliers = []

    for _ in range(
        RANSAC_ITERATIONS
    ):

        i, j = rng.choice(
            len(points),
            2,
            replace=False
        )

        candidate = (
            line_from_two_points(
                points[i],
                points[j]
            )
        )

        if not candidate.valid:
            continue

        inliers = []

        for k, point in enumerate(
            points
        ):

            distance = (
                point_line_distance(
                    point,
                    candidate
                )
            )

            if (
                distance
                < RANSAC_DISTANCE_THRESHOLD
            ):
                inliers.append(k)

        if (
            len(inliers)
            > len(best_inliers)
        ):
            best_inliers = (
                inliers
            )

    if (
        len(best_inliers)
        < MIN_LINE_INLIERS
    ):
        return LineModel()

    return refine_line(
        points,
        best_inliers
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


def remove_inliers(
    points,
    line
):

    if not line.valid:
        return list(points)

    return [
        p
        for p in points
        if point_line_distance(
            p,
            line
        )
        >= RANSAC_DISTANCE_THRESHOLD
    ]


def fit_primary_line(points):
    """Fit the main centerline from near-field points, then extend it."""

    seed_points = [
        point
        for point in points
        if point.x <= PRIMARY_SEED_MAX_X_M
    ]

    # 중앙선이 먼 거리에서 처음 보이는 경우에는 기존 방식으로 되돌아간다.
    if len(seed_points) < MIN_LINE_INLIERS:
        return fit_line_ransac(points)

    seed_line = fit_line_ransac(
        seed_points
    )

    if not seed_line.valid:
        return fit_line_ransac(points)

    expanded_indices = [
        index
        for index, point in enumerate(points)
        if point_line_distance(
            point,
            seed_line
        ) < RANSAC_DISTANCE_THRESHOLD
    ]

    if len(expanded_indices) < MIN_LINE_INLIERS:
        return seed_line

    return refine_line(
        points,
        expanded_indices
    )


# ============================================================
# 15. Corner
# ============================================================

def line_direction(line):

    d = np.array(
        [
            -line.b,
            line.a
        ],
        dtype=np.float64
    )

    return d / np.linalg.norm(d)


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
        np.dot(
            d1,
            d2
        )
    )

    dot = np.clip(
        dot,
        0,
        1
    )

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


def point_set_span(points):
    """Return the largest observed distance within a small centroid set."""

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

    if point_set_span(line2_points) < MIN_SECOND_LINE_SPAN_M:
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
# 17. Drawing
# ============================================================

def draw_metric_line(
    image,
    line,
    color
):

    if not line.valid:
        return

    pixels = []

    # Sweep X
    if abs(line.b) > 1e-8:

        for x in np.arange(
            BEV_X_MIN,
            BEV_X_MAX,
            0.005
        ):

            y = -(
                line.a * x
                + line.c
            ) / line.b

            if (
                BEV_Y_MIN
                <= y
                <= BEV_Y_MAX
            ):

                pixels.append(
                    metric_to_bev_pixel(
                        MetricPoint(
                            x,
                            y
                        )
                    )
                )

    # Near constant-X line
    else:

        for y in np.arange(
            BEV_Y_MIN,
            BEV_Y_MAX,
            0.005
        ):

            x = -(
                line.b * y
                + line.c
            ) / line.a

            if (
                BEV_X_MIN
                <= x
                <= BEV_X_MAX
            ):

                pixels.append(
                    metric_to_bev_pixel(
                        MetricPoint(
                            x,
                            y
                        )
                    )
                )

    if len(pixels) >= 2:

        cv2.polylines(
            image,
            [
                np.array(
                    pixels,
                    dtype=np.int32
                )
            ],
            False,
            color,
            2,
            cv2.LINE_AA
        )


def draw_fitted_segment(
    image,
    line,
    inlier_points,
    color
):
    """
    RANSAC line을 BEV 전체까지 무한히 연장하지 않고,
    실제 inlier centroid들이 존재하는 구간에만 그린다.
    """

    if not line.valid:
        return

    if len(inlier_points) < 2:
        return

    direction = line_direction(
        line
    )

    projected = []

    for p in inlier_points:

        q = project_point_to_line(
            p,
            line
        )

        t = (
            q.x * direction[0]
            + q.y * direction[1]
        )

        projected.append(
            (t, q)
        )

    projected.sort(
        key=lambda item: item[0]
    )

    start = projected[0][1]
    end = projected[-1][1]

    cv2.line(
        image,
        metric_to_bev_pixel(start),
        metric_to_bev_pixel(end),
        color,
        2,
        cv2.LINE_AA
    )


def draw_metric_grid(image):
    """
    BEV가 실제 metric 비율로 나오는지 보기 위한 grid.
    """

    # X every 0.25m
    x = math.ceil(
        BEV_X_MIN / 0.25
    ) * 0.25

    while x <= BEV_X_MAX:

        p1 = metric_to_bev_pixel(
            MetricPoint(
                x,
                BEV_Y_MIN
            )
        )

        p2 = metric_to_bev_pixel(
            MetricPoint(
                x,
                BEV_Y_MAX
            )
        )

        cv2.line(
            image,
            p1,
            p2,
            (90, 90, 90),
            1
        )

        cv2.putText(
            image,
            f"{x:.2f}m",
            (
                3,
                p1[1] - 3
            ),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.3,
            (255, 255, 255),
            1
        )

        x += 0.25

    # Y every 0.25m
    y = math.ceil(
        BEV_Y_MIN / 0.25
    ) * 0.25

    while y <= BEV_Y_MAX:

        p1 = metric_to_bev_pixel(
            MetricPoint(
                BEV_X_MIN,
                y
            )
        )

        p2 = metric_to_bev_pixel(
            MetricPoint(
                BEV_X_MAX,
                y
            )
        )

        cv2.line(
            image,
            p1,
            p2,
            (90, 90, 90),
            1
        )

        y += 0.25


# ============================================================
# Main
# ============================================================

class SimulatorCameraCapture(Node):
    """Set the PhysiCar camera tilt once and keep the latest JPEG frame."""

    def __init__(self):
        super().__init__(
            "amet_bev_sim_capture"
        )

        self.frame = None
        self.frame_sequence = 0
        self.tilt_sent = False
        self.camera_ready_at = float("inf")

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

        self.tilt_timer = (
            self.create_timer(
                0.1,
                self.publish_tilt_once
            )
        )

    def publish_tilt_once(self):

        if self.tilt_sent:
            return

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

        self.tilt_sent = True
        self.camera_ready_at = (
            time.monotonic()
            + CAMERA_SETTLE_SEC
        )
        self.tilt_timer.cancel()

        self.get_logger().info(
            "Published camera tilt once: "
            f"{CAMERA_TILT_COMMAND_DEG:.1f} deg "
            f"({command.data:.6f} rad)"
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
    debug_mode,
    map_x=None,
    map_y=None,
    corner_tracker=None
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

    yellow_mask = (
        make_yellow_mask(
            frame
        )
    )

    # --------------------------------------
    # Original-space connected components
    # --------------------------------------

    original_debug = (
        frame.copy()
    )

    metric_points = (
        extract_centroids_from_original(
            yellow_mask,
            original_debug
        )
    )

    # 컬러 BEV와 mask BEV는 FULL 검증 모드에서만 만든다.
    if debug_mode == "FULL":
        if map_x is None or map_y is None:
            raise ValueError("FULL debug mode requires IPM maps")

        bev_original = cv2.remap(
            frame,
            map_x,
            map_y,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(0, 0, 0)
        )
        bev_mask = cv2.remap(
            yellow_mask,
            map_x,
            map_y,
            interpolation=cv2.INTER_NEAREST,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=0
        )
    else:
        bev_original = np.zeros(
            (BEV_HEIGHT, BEV_WIDTH, 3),
            dtype=np.uint8
        )
        bev_mask = None

    # --------------------------------------
    # RANSAC line 1
    # --------------------------------------

    line1 = fit_primary_line(
        metric_points
    )

    line1_points = (
        get_inlier_points(
            metric_points,
            line1
        )
    )

    remaining = (
        remove_inliers(
            metric_points,
            line1
        )
    )

    # --------------------------------------
    # RANSAC line 2
    # --------------------------------------

    line2 = fit_line_ransac(
        remaining
    )

    line2_points = (
        get_inlier_points(
            remaining,
            line2
        )
    )

    # --------------------------------------
    # Corner / line2 connectivity validation
    # --------------------------------------

    corner_candidate = connected_corner_candidate(
        line1,
        line1_points,
        line2,
        line2_points
    )

    if corner_tracker is None:
        corner = corner_candidate
    else:
        corner = corner_tracker.update(
            corner_candidate
        )

    has_corner = corner is not None

    # 도로 밖 노란 면이 자체적으로 직선을 만들어도 중앙선과 연결되지
    # 않았다면 경로와 디버그 fitted line 모두에서 제외한다.
    if not has_corner:
        line2 = LineModel()
        line2_points = []

    # --------------------------------------
    # Path
    # --------------------------------------

    path = []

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

        start = (
            nearest_projected_point(
                incoming_points,
                incoming_line
            )
        )

        end = (
            farthest_projected_point(
                outgoing_points,
                outgoing_line,
                corner
            )
        )

        append_segment(
            path,
            start,
            corner,
            True
        )

        append_segment(
            path,
            corner,
            end,
            False
        )

    elif line1.valid:

        start = (
            nearest_projected_point(
                line1_points,
                line1
            )
        )

        end = (
            farthest_projected_point(
                line1_points,
                line1,
                start
            )
        )

        append_segment(
            path,
            start,
            end,
            True
        )

    # --------------------------------------
    # BEV debug
    # --------------------------------------

    bev_debug = (
        bev_original.copy()
    )

    draw_metric_grid(
        bev_debug
    )

    # Original centroids -> BEV points
    for i, point in enumerate(
        metric_points
    ):

        pixel = (
            metric_to_bev_pixel(
                point
            )
        )

        cv2.circle(
            bev_debug,
            pixel,
            5,
            (0, 0, 255),
            -1
        )

        cv2.putText(
            bev_debug,
            str(i),
            (
                pixel[0] + 5,
                pixel[1] - 5
            ),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.35,
            (0, 0, 255),
            1
        )

    # line1: 실제 RANSAC inlier 구간에만 표시
    draw_fitted_segment(
        bev_debug,
        line1,
        line1_points,
        (255, 0, 0)
    )

    # line2: 실제 RANSAC inlier 구간에만 표시
    draw_fitted_segment(
        bev_debug,
        line2,
        line2_points,
        (0, 255, 255)
    )

    # corner
    if has_corner:

        cv2.circle(
            bev_debug,
            metric_to_bev_pixel(
                corner
            ),
            8,
            (255, 0, 255),
            -1
        )

    # path
    for i, point in enumerate(
        path
    ):

        current = (
            metric_to_bev_pixel(
                point
            )
        )

        cv2.circle(
            bev_debug,
            current,
            2,
            (0, 255, 0),
            -1
        )

        if i > 0:

            previous = (
                metric_to_bev_pixel(
                    path[i - 1]
                )
            )

            cv2.line(
                bev_debug,
                previous,
                current,
                (0, 255, 0),
                2
            )

    return {
        "original_debug": original_debug,
        "yellow_mask": yellow_mask,
        "bev_original": bev_original,
        "bev_mask": bev_mask,
        "bev_debug": bev_debug,
        "centroid_count": len(metric_points),
        "line1_inliers": len(line1_points),
        "line2_inliers": len(line2_points),
        "path_count": len(path),
        "has_corner": has_corner,
    }


def main():
    debug_mode = DEBUG_MODE.upper()
    if debug_mode not in {"OFF", "FULL"}:
        raise ValueError(
            "DEBUG_MODE must be OFF or FULL"
        )

    map_x = None
    map_y = None
    if debug_mode == "FULL":
        map_x, map_y = build_ipm_map()

    rclpy.init()
    node = SimulatorCameraCapture()
    deadline = time.monotonic() + CAMERA_CAPTURE_TIMEOUT_SEC
    last_sequence = 0
    processed_frames = 0
    report_started_at = time.monotonic()
    corner_tracker = CornerTracker()

    node.get_logger().info(
        f"Waiting for {CAMERA_TOPIC}; debug={debug_mode}, "
        f"pitch model={CAMERA_PITCH_DOWN_DEG:.1f} deg"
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

            # 콜백이 받은 가장 최신 프레임을 한 번만 복사해서 처리한다.
            frame = node.frame.copy()
            last_sequence = node.frame_sequence
            result = process_frame(
                frame,
                debug_mode,
                map_x,
                map_y,
                corner_tracker
            )
            processed_frames += 1

            if debug_mode != "OFF":
                # 프레임 처리 전 시각화 방식과 동일하게 5개 창을 유지한다.
                cv2.imshow(
                    "1. Original + Original Centroids",
                    result["original_debug"]
                )
                cv2.imshow(
                    "2. Yellow Mask",
                    result["yellow_mask"]
                )
                cv2.imshow(
                    "3. ORIGINAL IMAGE -> METRIC BEV",
                    result["bev_original"]
                )
                cv2.imshow(
                    "4. Yellow Mask -> Metric BEV",
                    result["bev_mask"]
                )
                cv2.imshow(
                    "5. Metric BEV + Centroids + RANSAC + Path",
                    result["bev_debug"]
                )
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q") or key == 27:
                    break

            now = time.monotonic()
            elapsed = now - report_started_at
            if elapsed >= 1.0:
                node.get_logger().info(
                    f"FPS={processed_frames / elapsed:.1f}, "
                    f"centroids={result['centroid_count']}, "
                    f"inliers={result['line1_inliers']}+"
                    f"{result['line2_inliers']}, "
                    f"path={result['path_count']}, "
                    f"corner={result['has_corner']}"
                )
                processed_frames = 0
                report_started_at = now

    except KeyboardInterrupt:
        node.get_logger().info("Ctrl+C detected")
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
