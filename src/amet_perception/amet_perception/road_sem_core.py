"""ROS-independent road-semantic post-processing and BEV metrics."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class BevGeometry:
    x_min_m: float = 0.15
    x_max_m: float = 1.40
    y_min_m: float = -1.10
    y_max_m: float = 1.10
    resolution_m: float = 0.005

    @property
    def height(self) -> int:
        return int(round((self.x_max_m - self.x_min_m) / self.resolution_m))

    @property
    def width(self) -> int:
        return int(round((self.y_max_m - self.y_min_m) / self.resolution_m))


#: 코리도를 표본하는 전방 거리. 0.9 m 아래에서는 87 도 화각으로 양쪽 도로
#: 경계를 물리적으로 볼 수 없으므로(0.4 m 에서 ±0.38 m), 가까운 표본은 폭이
#: 아니라 절두체를 말한다. 그래도 남겨 두는 것은 한쪽 경계만으로도 중심을
#: 복원할 수 있기 때문이다.
CORRIDOR_SAMPLE_DISTANCES_M = (0.20, 0.35, 0.50, 0.70, 0.95, 1.20)
ROAD_WIDTH_M = 0.70
SOURCE_ROAD = 1
SOURCE_YELLOW = 2
SOURCE_CV_FALLBACK = 4


@dataclass(frozen=True)
class CorridorPoint:
    """중심 한 점과 **측정된** 좌·우 여유.

    공칭 폭의 절반이 아니라 점마다 잰 값이다. 차가 도로 가운데 있지 않을 때
    좌우가 다르고, 그 비대칭이 파생 경로를 경계 안에 유지해 준다.
    """

    x: float
    y: float
    left_clearance_m: float
    right_clearance_m: float


@dataclass(frozen=True)
class RoadCorridorResult:
    valid: bool
    points: tuple[CorridorPoint, ...]
    confidence: float
    source_flags: int
    surface_target_valid: bool
    surface_target: tuple[float, float]


def restore_crop_mask(mask: np.ndarray, crop_top: int, full_shape=(360, 480)) -> np.ndarray:
    """Resize model class-map to the cropped camera region and restore full frame."""

    height, width = full_shape
    if crop_top < 0 or crop_top >= height:
        raise ValueError("crop_top must be inside the full image")
    restored = np.zeros((height, width), dtype=np.uint8)
    resized = cv2.resize(
        (mask > 0).astype(np.uint8) * 255,
        (width, height - crop_top),
        interpolation=cv2.INTER_NEAREST,
    )
    restored[crop_top:] = resized
    return restored


def keep_vehicle_connected(
    mask: np.ndarray,
    seed_x_ratio=(0.25, 0.75),
    seed_y_min_ratio=0.82,
    min_area=200,
    preserve_largest_when_unseeded=True,
) -> np.ndarray:
    """Prefer vehicle-connected road, preserving the largest visible fallback.

    The fallback matters after an off-track excursion or forced relocation: the
    camera can still see the track while the bottom-centre seed contains only
    grass.  Returning an empty mask in that state discards a valid recovery cue.
    Small remote islands are still rejected by the area check.
    """

    binary = (mask > 0).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    height, width = binary.shape
    x0, x1 = int(width * seed_x_ratio[0]), int(width * seed_x_ratio[1])
    y0 = int(height * seed_y_min_ratio)
    seeds = np.unique(labels[y0:, x0:x1])
    valid = [index for index in seeds if index and stats[index, cv2.CC_STAT_AREA] >= min_area]
    if not valid:
        if not preserve_largest_when_unseeded or count <= 1:
            return np.zeros_like(mask, dtype=np.uint8)
        largest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        if stats[largest, cv2.CC_STAT_AREA] < min_area:
            return np.zeros_like(mask, dtype=np.uint8)
        valid = [largest]
    return np.where(np.isin(labels, valid), 255, 0).astype(np.uint8)


def _apply_distortion(x: np.ndarray, y: np.ndarray, gain: float) -> tuple[np.ndarray, np.ndarray]:
    if gain == 0.0:
        return x, y
    k1, k2, k3, p1, p2 = -0.045, -0.0001, 0.001, -0.0003, -0.0001
    r2 = x * x + y * y
    radial = 1.0 + gain * (k1 * r2 + k2 * r2**2 + k3 * r2**3)
    safe = np.abs(radial) > 1.0e-9
    xd = np.where(safe, x / radial, x)
    yd = np.where(safe, y / radial, y)
    xd += 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd += p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return xd, yd


def build_metric_bev_map(
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    camera_x_m: float,
    camera_z_m: float,
    pitch_down_rad: float,
    image_shape=(360, 480),
    geometry=BevGeometry(),
    distortion_gain: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Map metric BEV cells to source image pixels for ``cv2.remap``."""

    x = geometry.x_max_m - (np.arange(geometry.height) + 0.5) * geometry.resolution_m
    y = geometry.y_max_m - (np.arange(geometry.width) + 0.5) * geometry.resolution_m
    base_x = x[:, None] - camera_x_m
    base_y = y[None, :]
    base_z = -camera_z_m
    sine, cosine = np.sin(pitch_down_rad), np.cos(pitch_down_rad)
    optical_x = -np.broadcast_to(base_y, (geometry.height, geometry.width))
    optical_y = -sine * base_x - cosine * base_z
    optical_z = cosine * base_x - sine * base_z
    with np.errstate(divide="ignore", invalid="ignore"):
        xn, yn = optical_x / optical_z, optical_y / optical_z
    xn, yn = _apply_distortion(xn, yn, distortion_gain)
    image_u, image_v = fx * xn + cx, fy * yn + cy
    height, width = image_shape
    valid = (
        (optical_z > 1.0e-6)
        & np.isfinite(image_u)
        & np.isfinite(image_v)
        & (image_u >= 0)
        & (image_u < width)
        & (image_v >= 0)
        & (image_v < height)
    )
    return (
        np.where(valid, image_u, -1).astype(np.float32),
        np.where(valid, image_v, -1).astype(np.float32),
    )


def mask_to_bev(mask: np.ndarray, map_x: np.ndarray, map_y: np.ndarray) -> np.ndarray:
    return cv2.remap(
        mask,
        map_x,
        map_y,
        interpolation=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )


def encode_drivable_grid_values(
    drivable_bev: np.ndarray,
    visible_bev: np.ndarray,
    output_x_cells: int,
    output_y_cells: int,
    min_coverage: float = 0.5,
) -> np.ndarray:
    """Return a vehicle-frame tri-state grid: free=0, occupied=100, unknown=-1.

    The IPM canvas is rectangular but the camera footprint inside it is a
    trapezoid. Treating the unseen triangles as non-drivable made LiDAR cones
    disappear merely because the camera could not observe their cell.
    """

    if drivable_bev.shape != visible_bev.shape or drivable_bev.ndim != 2:
        raise ValueError("drivable_bev and visible_bev must be same-sized 2-D arrays")
    if output_x_cells <= 0 or output_y_cells <= 0:
        raise ValueError("output grid dimensions must be positive")
    if not 0.0 < min_coverage <= 1.0:
        raise ValueError("min_coverage must be in (0, 1]")

    output_size = (int(output_y_cells), int(output_x_cells))
    reduced_drivable = cv2.resize(
        (drivable_bev > 0).astype(np.uint8) * 255,
        output_size,
        interpolation=cv2.INTER_AREA,
    )
    reduced_visible = cv2.resize(
        (visible_bev > 0).astype(np.uint8) * 255,
        output_size,
        interpolation=cv2.INTER_AREA,
    )
    threshold = int(round(255 * min_coverage))
    drivable = reduced_drivable >= threshold
    visible = reduced_visible >= threshold

    # BEV rows are far->near and columns left->right. The ROS grid is indexed
    # from x_min and y_min, so reverse both axes and transpose to [y, x].
    drivable_grid = np.flip(drivable, axis=(0, 1)).T
    visible_grid = np.flip(visible, axis=(0, 1)).T
    values = np.full(drivable_grid.shape, -1, dtype=np.int8)
    values[visible_grid] = 100
    values[visible_grid & drivable_grid] = 0
    return values


def row_bounds(bev: np.ndarray, row: int, geometry=BevGeometry()) -> tuple[float, float] | None:
    columns = np.flatnonzero(bev[row] > 0)
    if columns.size == 0:
        return None
    # Image columns run +y on the left toward -y on the right.
    left = geometry.y_max_m - (columns.min() + 0.5) * geometry.resolution_m
    right = geometry.y_max_m - (columns.max() + 0.5) * geometry.resolution_m
    return float(right), float(left)


def row_for_x(x_m: float, geometry=BevGeometry()) -> int:
    return int(np.clip(round((geometry.x_max_m - x_m) / geometry.resolution_m - 0.5), 0, geometry.height - 1))


def validate_drivable_bev(
    bev: np.ndarray,
    min_width_m: float = 0.4,
    max_width_m: float = 1.1,
    sample_x=(0.2, 0.3, 0.4, 0.5, 0.6),
    geometry=BevGeometry(),
) -> tuple[bool, str, dict]:
    widths = []
    for x_m in sample_x:
        bounds = row_bounds(bev, row_for_x(x_m, geometry), geometry)
        if bounds is not None:
            widths.append(bounds[1] - bounds[0])
    detail = {"sample_widths_m": [round(value, 3) for value in widths]}
    if not np.any(bev):
        return False, "empty", detail
    if len(widths) < 3:
        return False, "insufficient_near_rows", detail
    median = float(np.median(widths))
    detail["median_width_m"] = round(median, 3)
    if not min_width_m <= median <= max_width_m:
        return False, "implausible_width", detail
    return True, "ok", detail


def boundary_error_samples(
    prediction: np.ndarray,
    target: np.ndarray,
    lookahead=(0.3, 0.5, 0.75, 1.0),
    geometry=BevGeometry(),
) -> list[dict]:
    samples = []
    for x_m in lookahead:
        row = row_for_x(x_m, geometry)
        pred, truth = row_bounds(prediction, row, geometry), row_bounds(target, row, geometry)
        if pred is None or truth is None:
            continue
        samples.append({
            "x_m": x_m,
            "right_error_m": pred[0] - truth[0],
            "left_error_m": pred[1] - truth[1],
            "right_outward_m": max(0.0, truth[0] - pred[0]),
            "left_outward_m": max(0.0, pred[1] - truth[1]),
        })
    return samples
