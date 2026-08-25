"""Render the published PlanningLaneResult as a vehicle-frame BEV panel.

카메라 오버레이는 **메시지가 만들어지기 전의 마스크**를 보여준다. 이 모듈은 그
반대로 **판제가 실제로 받는 값만** 그린다 — drivable 격자와 white_* 경로다.
그래서 "인지가 뭘 봤나"가 아니라 "판제에 뭘 줬나"를 확인할 수 있다.

메시지에 실린 drivable_* 헤더(resolution/x_min/y_min/width/height)를 그대로 읽어
쓰므로 발행 측 격자 기하가 바뀌어도 이 렌더러는 따라간다 — bev.py 의 DRIVABLE_*
상수를 다시 import 하지 않는 이유다.

ROS 의존이 없다. 필드 이름만 맞으면 되므로 테스트에서 가짜 메시지로 검증한다.
"""

from __future__ import annotations

import cv2
import numpy as np

# 전방 x 범위. drivable 격자(0.15~2.00 m)를 여유와 함께 감싼다.
VIEW_X_MIN_M = 0.10
VIEW_X_MAX_M = 2.10
VIEW_HEIGHT_PX = 360
VIEW_WIDTH_PX = 260

# 가로/세로 축척을 같게 둔다. 다르면 곡률이 왜곡돼 눈으로 판단할 수 없다.
VIEW_RESOLUTION_M = (VIEW_X_MAX_M - VIEW_X_MIN_M) / VIEW_HEIGHT_PX

BACKGROUND_COLOR = (28, 28, 28)
GRID_COLOR = (60, 60, 60)
# drivable 채움은 어둡고 탁하게 둔다. 밝은 초록으로 채우면 그 위에 얹는
# 우측 경계(초록)가 배경에 묻혀 보이지 않는다 — 실제로 그렇게 만들어 봤다.
DRIVABLE_COLOR = (52, 66, 52)
LEFT_COLOR = (255, 130, 40)
RIGHT_COLOR = (90, 255, 140)
CENTER_COLOR = (0, 255, 255)
LINE1_COLOR = (200, 200, 200)
LINE2_COLOR = (140, 140, 140)
INVALID_COLOR = (90, 90, 200)

# 판제 기준경로이므로 굵게 그린다. 나머지는 참고선이다.
CENTER_THICKNESS = 3
BOUNDARY_THICKNESS = 2

DRIVABLE_FREE_VALUE = 0


def metric_to_pixel(x_m, y_m):
    """Vehicle-frame metres -> panel pixel. +x forward is up, +y left is left."""

    column = VIEW_WIDTH_PX / 2.0 - y_m / VIEW_RESOLUTION_M
    row = VIEW_HEIGHT_PX - 1.0 - (x_m - VIEW_X_MIN_M) / VIEW_RESOLUTION_M
    return int(round(column)), int(round(row))


def _draw_range_rings(image):
    for distance_m in (0.5, 1.0, 1.5, 2.0):
        _, row = metric_to_pixel(distance_m, 0.0)
        if not 0 <= row < VIEW_HEIGHT_PX:
            continue
        cv2.line(image, (0, row), (VIEW_WIDTH_PX - 1, row), GRID_COLOR, 1)
        cv2.putText(
            image,
            f"{distance_m:.1f}m",
            (3, row - 3),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.30,
            GRID_COLOR,
            1,
            cv2.LINE_AA,
        )
    centre_column, _ = metric_to_pixel(0.0, 0.0)
    cv2.line(
        image,
        (centre_column, 0),
        (centre_column, VIEW_HEIGHT_PX - 1),
        GRID_COLOR,
        1,
    )


def draw_drivable_grid(image, message):
    """Paint the drivable cells the publisher actually put on the wire."""

    width = int(getattr(message, "drivable_width", 0) or 0)
    height = int(getattr(message, "drivable_height", 0) or 0)
    data = getattr(message, "drivable_data", None)
    if width <= 0 or height <= 0 or data is None:
        return False

    values = np.frombuffer(bytes(bytearray(data)), dtype=np.int8)
    if values.size != width * height:
        return False

    resolution = float(message.drivable_resolution_m)
    x_min = float(message.drivable_x_min_m)
    y_min = float(message.drivable_y_min_m)
    if resolution <= 0.0:
        return False

    # index = y_index * width + x_index 이므로 (height, width) = [y_index, x_index].
    grid = values.reshape(height, width) == DRIVABLE_FREE_VALUE
    if not grid.any():
        return False

    # 패널은 위쪽이 먼 +x, 왼쪽이 +y 다. x_index 가 커지면 row 가 작아지고
    # y_index 가 커지면 column 이 작아지므로 전치 후 두 축을 뒤집는다.
    # make_planning_drivable_data 가 격자를 만들 때 한 것을 되돌리는 것이다.
    oriented = np.flip(grid.T, axis=(0, 1)).astype(np.uint8)

    # 격자가 덮는 미터 구간의 양 끝을 픽셀로 옮겨 그 사각형에만 붙인다.
    left_column, top_row = metric_to_pixel(
        x_min + width * resolution, y_min + height * resolution
    )
    right_column, bottom_row = metric_to_pixel(x_min, y_min)
    target_width = right_column - left_column
    target_height = bottom_row - top_row
    if target_width <= 0 or target_height <= 0:
        return False

    resized = cv2.resize(
        oriented,
        (target_width, target_height),
        interpolation=cv2.INTER_NEAREST,
    )

    # 패널 밖으로 나가는 부분은 잘라낸다.
    column_start = max(0, left_column)
    row_start = max(0, top_row)
    column_end = min(VIEW_WIDTH_PX, left_column + target_width)
    row_end = min(VIEW_HEIGHT_PX, top_row + target_height)
    if column_start >= column_end or row_start >= row_end:
        return False

    patch = resized[
        row_start - top_row:row_end - top_row,
        column_start - left_column:column_end - left_column,
    ]
    region = image[row_start:row_end, column_start:column_end]
    region[patch > 0] = DRIVABLE_COLOR
    return True


def _path_pixels(path):
    pixels = []
    for point in path or []:
        x_m = float(point.x)
        y_m = float(point.y)
        if not (np.isfinite(x_m) and np.isfinite(y_m)):
            continue
        pixels.append(metric_to_pixel(x_m, y_m))
    return pixels


def draw_path(image, path, color, thickness):
    pixels = _path_pixels(path)
    if len(pixels) < 2:
        return False
    cv2.polylines(
        image,
        [np.asarray(pixels, dtype=np.int32)],
        False,
        color,
        thickness,
        cv2.LINE_AA,
    )
    return True


def render_planning_message_bev(message):
    """Render drivable grid + white_* paths exactly as published.

    message is duck-typed: any object carrying the PlanningLaneResult fields.
    Passing None yields a labelled empty panel instead of raising, so a node
    running without a planning publisher still produces a viewable frame.
    """

    image = np.full(
        (VIEW_HEIGHT_PX, VIEW_WIDTH_PX, 3), BACKGROUND_COLOR, dtype=np.uint8
    )
    _draw_range_rings(image)

    if message is None:
        cv2.putText(
            image,
            "NO PLANNING OUTPUT",
            (5, 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            INVALID_COLOR,
            1,
            cv2.LINE_AA,
        )
        return image

    has_grid = draw_drivable_grid(image, message)

    # 아래에서 위로 그려서 판제 기준경로(center)가 맨 위에 오게 한다.
    for name, color, thickness in (
        ("white_line2", LINE2_COLOR, BOUNDARY_THICKNESS),
        ("white_line1", LINE1_COLOR, BOUNDARY_THICKNESS),
        ("white_left", LEFT_COLOR, BOUNDARY_THICKNESS),
        ("white_right", RIGHT_COLOR, BOUNDARY_THICKNESS),
        ("white_center", CENTER_COLOR, CENTER_THICKNESS),
    ):
        if not bool(getattr(message, f"{name}_valid", False)):
            continue
        draw_path(image, getattr(message, f"{name}_path", None), color, thickness)

    centre_valid = bool(getattr(message, "white_center_valid", False))
    cv2.putText(
        image,
        "PLANNING MSG (what control gets)",
        (5, 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.34,
        (235, 235, 235),
        1,
        cv2.LINE_AA,
    )
    reference_text = (
        "REF center: {} pts hdg {:+.3f}".format(
            len(getattr(message, "white_center_path", None) or []),
            float(getattr(message, "white_center_heading_rad", 0.0)),
        )
        if centre_valid
        else "REF center: INVALID -> control stops"
    )
    cv2.putText(
        image,
        reference_text,
        (5, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.32,
        CENTER_COLOR if centre_valid else INVALID_COLOR,
        1,
        cv2.LINE_AA,
    )
    flags = "".join(
        "1" if bool(getattr(message, f"{name}_valid", False)) else "0"
        for name in (
            "white_left",
            "white_right",
            "white_center",
            "white_line1",
            "white_line2",
        )
    )
    cv2.putText(
        image,
        f"L/R/C/1/2={flags} grid={'yes' if has_grid else 'empty'}",
        (5, 42),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.32,
        (200, 200, 200),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        image,
        "ORANGE:L GREEN:R YELLOW:CENTER",
        (5, VIEW_HEIGHT_PX - 6),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.30,
        (170, 170, 170),
        1,
        cv2.LINE_AA,
    )
    return image
