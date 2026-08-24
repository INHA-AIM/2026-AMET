"""Pure geometry and mask helpers for AMET road semantic labels.

The canonical source labels are overlapping binary layers::

    road_full
    center_marking_yellow
    outer_boundary_white

``road_full`` is projected from simulator route geometry.  Paint layers use a
geometry-constrained colour proposal so that the route supplies *where* to
look while the rendered frame supplies dash phase and visible paint width.
This module is ROS-independent and is shared by the bag label generator and
its unit tests.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import cv2
import numpy as np

import camera_projection as cp


NEAR_PLANE_M = 1.0e-3
CENTER_BAND_HALF_WIDTH_M = 0.08
BOUNDARY_BAND_HALF_WIDTH_M = 0.08

YELLOW_LOW = np.array((0, 60, 65), dtype=np.uint8)
YELLOW_HIGH = np.array((52, 255, 255), dtype=np.uint8)
WHITE_LOW = np.array((0, 0, 140), dtype=np.uint8)
WHITE_HIGH = np.array((180, 80, 255), dtype=np.uint8)
BOUNDARY_SNAP_MAX_PX = 20
LOCAL_ROUTE_BEHIND_M = 0.75
# Only the near, continuously visible road is a positive label.  Extending the
# local polygon to 4 m made its closing cross-section land on a distant track
# branch at sharp curves, which appeared as a horizontal spike over grass.
# Everything farther than this remains explicit ``ignore`` through the full
# route projection below.
LOCAL_ROUTE_AHEAD_M = 2.25
LOCAL_ROUTE_TRUST_AHEAD_M = 2.25


@dataclass(frozen=True)
class RouteGeometry:
    """Aligned center and boundary samples in simulator world coordinates."""

    world: str
    center: np.ndarray
    inner: np.ndarray
    outer: np.ndarray

    @classmethod
    def load(cls, path: Path | str) -> "RouteGeometry":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        arrays = [np.asarray(raw[name], dtype=np.float64) for name in ("waypoints", "inner", "outer")]
        count = min(len(a) for a in arrays)
        if count < 3:
            raise ValueError("route must contain at least three aligned samples")
        arrays = [a[:count, :2] for a in arrays]
        if any(a.shape != (count, 2) or not np.isfinite(a).all() for a in arrays):
            raise ValueError("route arrays must be finite Nx2 coordinates")
        return cls(str(raw.get("world", "")), arrays[0], arrays[1], arrays[2])


def _clip_near_plane(points: list[np.ndarray], near: float = NEAR_PLANE_M) -> list[np.ndarray]:
    """Clip one optical-frame polygon against ``z >= near``."""

    if not points:
        return []
    output: list[np.ndarray] = []
    previous = points[-1]
    previous_inside = previous[2] >= near
    for current in points:
        current_inside = current[2] >= near
        if current_inside != previous_inside:
            dz = current[2] - previous[2]
            if abs(dz) > 1.0e-12:
                ratio = (near - previous[2]) / dz
                output.append(previous + ratio * (current - previous))
        if current_inside:
            output.append(current)
        previous = current
        previous_inside = current_inside
    return output


def _world_polygon_to_pixels(
    world_points: Iterable[Iterable[float]],
    vehicle_pose: tuple[float, float, float, float],
    pitch_down_rad: float,
) -> np.ndarray | None:
    optical: list[np.ndarray] = []
    for x, y in world_points:
        base = cp.world_to_base((float(x), float(y), 0.0), vehicle_pose)
        optical.append(np.asarray(cp.base_to_optical(base, pitch_down_rad), dtype=np.float64))
    optical = _clip_near_plane(optical)
    if len(optical) < 3:
        return None
    pixels = [cp.optical_to_pixel(tuple(point)) for point in optical]
    pixels = [point for point in pixels if point is not None and np.isfinite(point).all()]
    if len(pixels) < 3:
        return None
    # Keep pathological near-plane coordinates bounded before int conversion.
    limit = 1_000_000.0
    return np.rint(np.clip(np.asarray(pixels), -limit, limit)).astype(np.int32)


def _fill_quads(
    left: np.ndarray,
    right: np.ndarray,
    vehicle_pose: tuple[float, float, float, float],
    pitch_down_rad: float,
    image_shape: tuple[int, int],
    x_range_m: tuple[float, float] | None = None,
    segment_indices: Iterable[int] | None = None,
) -> np.ndarray:
    height, width = image_shape
    mask = np.zeros((height, width), dtype=np.uint8)
    count = min(len(left), len(right))
    indices = range(count) if segment_indices is None else segment_indices
    for index in indices:
        index = int(index) % count
        following = (index + 1) % count
        quad = (left[index], left[following], right[following], right[index])
        if x_range_m is not None:
            midpoint = np.mean(np.asarray(quad), axis=0)
            forward = cp.world_to_base((midpoint[0], midpoint[1], 0.0), vehicle_pose)[0]
            if not x_range_m[0] <= forward <= x_range_m[1]:
                continue
        pixels = _world_polygon_to_pixels(quad, vehicle_pose, pitch_down_rad)
        if pixels is not None:
            cv2.fillPoly(mask, [pixels], 255)
    return mask


def local_route_segment_indices(
    route: RouteGeometry,
    vehicle_pose: tuple[float, float, float, float],
    behind_m: float = LOCAL_ROUTE_BEHIND_M,
    ahead_m: float = LOCAL_ROUTE_AHEAD_M,
) -> list[int]:
    """Return route segments near the ego pose by cumulative path distance.

    Arc-distance selection retains an upcoming curve while excluding a
    physically nearby opposite or future section of the closed track.  The
    short section behind the nearest sample lets the polygon reach the image
    bottom after near-plane clipping.
    """

    if behind_m < 0.0 or ahead_m <= 0.0:
        raise ValueError("local route distances must satisfy behind >= 0 and ahead > 0")
    count = len(route.center)
    position = np.asarray(vehicle_pose[:2], dtype=np.float64)
    delta = route.center - position
    nearest = int(np.argmin(np.einsum("ij,ij->i", delta, delta)))
    lengths = np.linalg.norm(np.roll(route.center, -1, axis=0) - route.center, axis=1)

    selected: set[int] = set()
    distance = 0.0
    index = nearest
    for _ in range(count):
        if distance > ahead_m:
            break
        selected.add(index)
        distance += float(lengths[index])
        index = (index + 1) % count

    distance = 0.0
    index = (nearest - 1) % count
    for _ in range(count):
        if distance > behind_m:
            break
        selected.add(index)
        distance += float(lengths[index])
        index = (index - 1) % count
    return sorted(selected)


def keep_largest_component(mask: np.ndarray) -> np.ndarray:
    """Discard projected islands without assuming road lies at bottom-centre."""

    binary = (mask > 0).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    if count <= 1:
        return np.zeros_like(mask, dtype=np.uint8)
    largest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return np.where(labels == largest, 255, 0).astype(np.uint8)


def _route_normals(route: RouteGeometry) -> np.ndarray:
    """Unit vectors from outer boundary toward inner boundary."""

    vector = route.inner - route.outer
    norm = np.linalg.norm(vector, axis=1, keepdims=True)
    norm[norm < 1.0e-9] = 1.0
    return vector / norm


def project_route_bands(
    route: RouteGeometry,
    vehicle_pose: tuple[float, float, float, float],
    pitch_down_rad: float,
    image_shape: tuple[int, int] = (cp.IMAGE_HEIGHT, cp.IMAGE_WIDTH),
) -> dict[str, np.ndarray]:
    """Project the ego-local road and mark other visible route sections ignored."""

    normals = _route_normals(route)
    center_left = route.center + normals * CENTER_BAND_HALF_WIDTH_M
    center_right = route.center - normals * CENTER_BAND_HALF_WIDTH_M
    inner_left = route.inner + normals * BOUNDARY_BAND_HALF_WIDTH_M
    inner_right = route.inner - normals * BOUNDARY_BAND_HALF_WIDTH_M
    outer_left = route.outer + normals * BOUNDARY_BAND_HALF_WIDTH_M
    outer_right = route.outer - normals * BOUNDARY_BAND_HALF_WIDTH_M

    local_segments = local_route_segment_indices(route, vehicle_pose)
    trusted_segments = local_route_segment_indices(
        route, vehicle_pose, ahead_m=LOCAL_ROUTE_TRUST_AHEAD_M
    )
    full_road = _fill_quads(route.inner, route.outer, vehicle_pose, pitch_down_rad, image_shape)
    trusted_road = _fill_quads(
        route.inner,
        route.outer,
        vehicle_pose,
        pitch_down_rad,
        image_shape,
        segment_indices=trusted_segments,
    )
    road = _fill_quads(
        route.inner,
        route.outer,
        vehicle_pose,
        pitch_down_rad,
        image_shape,
        segment_indices=local_segments,
    )
    center = _fill_quads(
        center_left,
        center_right,
        vehicle_pose,
        pitch_down_rad,
        image_shape,
        segment_indices=local_segments,
    )
    boundary = cv2.bitwise_or(
        _fill_quads(
            inner_left,
            inner_right,
            vehicle_pose,
            pitch_down_rad,
            image_shape,
            segment_indices=local_segments,
        ),
        _fill_quads(
            outer_left,
            outer_right,
            vehicle_pose,
            pitch_down_rad,
            image_shape,
            segment_indices=local_segments,
        ),
    )
    relevant = _fill_quads(
        route.inner,
        route.outer,
        vehicle_pose,
        pitch_down_rad,
        image_shape,
        x_range_m=(0.3, 1.0),
        segment_indices=local_segments,
    )
    return {
        "road_geometry": road,
        "center_search": center,
        "boundary_search": boundary,
        "crop_relevant_road": relevant,
        "untrusted_route_ignore": cv2.bitwise_and(
            full_road, cv2.bitwise_not(trusted_road)
        ),
    }


def snap_road_to_visible_boundaries(
    road_geometry: np.ndarray,
    white: np.ndarray,
    max_snap_px: int = BOUNDARY_SNAP_MAX_PX,
) -> np.ndarray:
    """Trim small projection overshoot to the visible outer edge of white paint.

    A route boundary can be a few pixels outside the rendered paint because of
    rasterization and residual camera calibration error.  Only white pixels in
    a narrow band around the corresponding geometric edge are trusted; an
    interior white object cannot pull the road boundary across the image.
    """

    output = road_geometry.copy()
    for row in range(output.shape[0]):
        road_columns = np.flatnonzero(road_geometry[row] > 0)
        white_columns = np.flatnonzero(white[row] > 0)
        if road_columns.size == 0 or white_columns.size == 0:
            continue
        left, right = int(road_columns.min()), int(road_columns.max())
        left_paint = white_columns[white_columns <= left + max_snap_px]
        right_paint = white_columns[white_columns >= right - max_snap_px]
        if left_paint.size and right_paint.size and left_paint[-1] >= right_paint[0]:
            # One visible boundary can fall within max_snap_px of both edges at
            # the horizon.  Do not mistake it for both sides unless the paint
            # itself spans most of that narrow road row.
            paint_span = int(white_columns.max() - white_columns.min() + 1)
            road_span = right - left + 1
            if paint_span < road_span * 0.5:
                left_distance = abs(int(left_paint.min()) - left)
                right_distance = abs(right - int(right_paint.max()))
                if left_distance <= right_distance:
                    right_paint = np.empty(0, dtype=white_columns.dtype)
                else:
                    left_paint = np.empty(0, dtype=white_columns.dtype)
        if left_paint.size:
            output[row, : int(left_paint.min())] = 0
        if right_paint.size:
            output[row, int(right_paint.max()) + 1 :] = 0
    return cv2.bitwise_or(output, white)


def select_boundary_white(
    road_geometry: np.ndarray,
    white_candidates: np.ndarray,
    max_snap_px: int = BOUNDARY_SNAP_MAX_PX,
) -> np.ndarray:
    """Keep only white runs nearest the projected left and right road edges.

    Low-saturation bright pixels also occur on distant paint, signs and pale
    grass.  The projection supplies a strong edge prior, so unrelated white
    pixels inside the broad metric search band must not become road or marking
    protrusions.  At most one contiguous run per side and row is retained.
    """

    selected = np.zeros_like(white_candidates, dtype=np.uint8)
    for row in range(road_geometry.shape[0]):
        road_columns = np.flatnonzero(road_geometry[row] > 0)
        white_columns = np.flatnonzero(white_candidates[row] > 0)
        if road_columns.size == 0 or white_columns.size == 0:
            continue
        left, right = int(road_columns.min()), int(road_columns.max())
        groups = np.split(white_columns, np.flatnonzero(np.diff(white_columns) > 1) + 1)
        chosen: set[int] = set()
        for edge in (left, right):
            distances = [int(np.min(np.abs(group - edge))) for group in groups]
            best = int(np.argmin(distances))
            if distances[best] <= max_snap_px:
                chosen.add(best)
        for index in chosen:
            selected[row, groups[index]] = 255
    return selected


def visible_boundary_alignment_errors(
    road: np.ndarray,
    white: np.ndarray,
    sample_rows=(180, 240, 300),
) -> list[int]:
    """Measure road-edge error where both visible white boundaries exist."""

    _count, labels, stats, _ = cv2.connectedComponentsWithStats((road > 0).astype(np.uint8), 8)
    height, width = road.shape
    seeds = np.unique(labels[int(height * 0.82) :, int(width * 0.25) : int(width * 0.75)])
    keep = [index for index in seeds if index and stats[index, cv2.CC_STAT_AREA] >= 200]
    if not keep:
        return []
    connected = np.isin(labels, keep)
    errors: list[int] = []
    for row in sample_rows:
        if not 0 <= row < height:
            continue
        road_columns = np.flatnonzero(connected[row])
        white_columns = np.flatnonzero((white[row] > 0) & connected[row])
        if road_columns.size == 0 or white_columns.size == 0:
            continue
        groups = np.split(white_columns, np.flatnonzero(np.diff(white_columns) > 1) + 1)
        if len(groups) < 2 or groups[-1][0] - groups[0][-1] < width * 0.15:
            continue
        errors.extend((
            abs(int(road_columns.min()) - int(groups[0].min())),
            abs(int(road_columns.max()) - int(groups[-1].max())),
        ))
    return errors


def build_source_layers(frame_bgr: np.ndarray, projected: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    """Create canonical overlapping source masks from one frame."""

    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    yellow = cv2.bitwise_and(cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH), projected["center_search"])
    white_candidates = cv2.bitwise_and(
        cv2.inRange(hsv, WHITE_LOW, WHITE_HIGH), projected["boundary_search"]
    )
    white = select_boundary_white(projected["road_geometry"], white_candidates)
    road = snap_road_to_visible_boundaries(projected["road_geometry"], white)
    road = keep_largest_component(road)
    yellow = cv2.bitwise_and(yellow, road)
    white = cv2.bitwise_and(white, road)
    return {
        "road_full": road,
        "center_marking_yellow": yellow,
        "outer_boundary_white": white,
    }


def route_frame_metrics(
    route: RouteGeometry,
    vehicle_pose: tuple[float, float, float, float],
) -> dict[str, float | int]:
    """Return stable bins used to remove adjacent and repeated simulator frames."""

    x, y, _z, yaw = vehicle_pose
    delta = route.center - np.array((x, y), dtype=np.float64)
    index = int(np.argmin(np.einsum("ij,ij->i", delta, delta)))
    previous = route.center[(index - 1) % len(route.center)]
    following = route.center[(index + 1) % len(route.center)]
    tangent = following - previous
    route_yaw = math.atan2(float(tangent[1]), float(tangent[0]))
    normal = np.array((-math.sin(route_yaw), math.cos(route_yaw)))
    lateral = float(np.dot(np.array((x, y)) - route.center[index], normal))
    heading_error = math.atan2(math.sin(yaw - route_yaw), math.cos(yaw - route_yaw))
    segments = np.linalg.norm(np.diff(route.center, axis=0), axis=1)
    progress = float(np.sum(segments[:index]))
    return {
        "route_index": index,
        "route_progress_m": progress,
        "lateral_offset_m": lateral,
        "heading_error_rad": heading_error,
    }


def diversity_key(meta: dict) -> tuple[int, int, int]:
    """0.1 m progress, 0.05 m lateral and 5 degree heading bins."""

    return (
        int(round(float(meta["route_progress_m"]) / 0.1)),
        int(round(float(meta["lateral_offset_m"]) / 0.05)),
        int(round(math.degrees(float(meta["heading_error_rad"])) / 5.0)),
    )


def derive_binary_mask(road_full: np.ndarray, ignore: np.ndarray) -> np.ndarray:
    """Return Ultralytics binary semantic IDs: 0 background, 1 road, 255 ignore."""

    output = np.zeros(road_full.shape, dtype=np.uint8)
    output[road_full > 0] = 1
    output[ignore > 0] = 255
    return output


def derive_multiclass_mask(
    road_full: np.ndarray,
    yellow: np.ndarray,
    white: np.ndarray,
    ignore: np.ndarray | None = None,
) -> np.ndarray:
    """Future-proof exclusive IDs: 0 bg, 1 road_base, 2 yellow, 3 white."""

    output = np.zeros(road_full.shape, dtype=np.uint8)
    output[road_full > 0] = 1
    output[yellow > 0] = 2
    output[white > 0] = 3
    if ignore is not None:
        output[ignore > 0] = 255
    return output
