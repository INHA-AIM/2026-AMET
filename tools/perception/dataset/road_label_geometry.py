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

#: 렌더된 아스팔트. 값은 팀 차로 인지 노드가 도로 튜너로 맞춘 것을 그대로 쓴다
#: (``amet_perception/opencv/bev.py`` 의 ``ROAD_R/G/B_LOW|HIGH``, BGR 순서).
#: 여기서 흰 페인트로 도로 경계를 찾지 않고 **아스팔트로** 찾는 이유:
#: 먼 곳의 흰 실선은 안티에일리어싱·JPEG 때문에 행마다 검출이 켜졌다 꺼졌다 하고,
#: 검출된 행에서만 경계가 밴드 끝까지 밀려나 **한 행 만에 12~26 px 계단**이 생겼다
#: (2026-08-24, 표본 64 프레임 전부에서 발생). 아스팔트는 면이라 모든 행에서
#: 촘촘하게 잡히므로 그런 단절이 없다.
ROAD_BGR_LOW = np.array((0, 29, 0), dtype=np.uint8)
ROAD_BGR_HIGH = np.array((121, 85, 120), dtype=np.uint8)
ROAD_CLOSE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

#: 관측이 투영 경계를 옮길 수 있는 최대량 — 그 행 도로 폭에 대한 비율.
#: 비율이라 거리에 따라 자동으로 축척이 맞는다. 색 분할이 한 번 크게 틀려도
#: 경계가 화면을 가로질러 날아가지 못하게 막는 상한이다.
SURFACE_FIT_MAX_SHIFT_RATIO = 0.25
SURFACE_FIT_MIN_SHIFT_PX = 3
SURFACE_FIT_MAX_SHIFT_PX = 30

#: road 투영에 적용하는 주점 보정. 근거는 ``camera_projection.ROW_OFFSET_MEASURED_PX``.
ROAD_PROJECTION_ROW_OFFSET_PX = cp.ROW_OFFSET_MEASURED_PX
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
    pixels = [
        cp.optical_to_pixel(tuple(point), row_offset_px=ROAD_PROJECTION_ROW_OFFSET_PX)
        for point in optical
    ]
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


def rendered_road_surface(frame_bgr: np.ndarray, hsv: np.ndarray | None = None) -> np.ndarray:
    """The drivable surface as rendered: asphalt plus the centre paint on it.

    The white edge line is deliberately excluded.  It is low-saturation bright,
    and so is the concrete shoulder immediately outside it, so including white
    merges the lane with the shoulder and the boundary stops meaning anything.
    """

    if hsv is None:
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    surface = cv2.bitwise_or(
        cv2.inRange(frame_bgr, ROAD_BGR_LOW, ROAD_BGR_HIGH),
        cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH),
    )
    # Close the dash gaps and JPEG speckle so one row gives one contiguous run.
    return cv2.morphologyEx(surface, cv2.MORPH_CLOSE, ROAD_CLOSE_KERNEL, iterations=1)


def fit_road_to_surface(road_geometry: np.ndarray, surface: np.ndarray) -> np.ndarray:
    """Move the projected road edges onto the rendered asphalt edge, per row.

    Replaces the previous "snap to white paint, then OR the paint in".  That OR
    could only ever *extend* the road, and only on rows where the thin far paint
    happened to pass the HSV test, so the boundary jumped 12-26 px in a single
    row wherever detection switched on (2026-08-24: present in every sampled
    frame).  Fitting to the asphalt run instead gives an observation on every
    row, and the shift is capped as a fraction of that row's road width so a bad
    segmentation cannot throw the boundary across the image.
    """

    output = np.zeros_like(road_geometry, dtype=np.uint8)
    for row in range(road_geometry.shape[0]):
        road_columns = np.flatnonzero(road_geometry[row] > 0)
        if road_columns.size == 0:
            continue
        left, right = int(road_columns.min()), int(road_columns.max())
        limit = int(round(min(
            max(SURFACE_FIT_MAX_SHIFT_RATIO * (right - left + 1), SURFACE_FIT_MIN_SHIFT_PX),
            SURFACE_FIT_MAX_SHIFT_PX,
        )))
        surface_columns = np.flatnonzero(surface[row] > 0)
        fitted_left, fitted_right = left, right
        if surface_columns.size:
            runs = np.split(
                surface_columns, np.flatnonzero(np.diff(surface_columns) > 1) + 1
            )
            # the run that shares the most columns with the projected road
            overlaps = [
                min(right, int(run[-1])) - max(left, int(run[0])) + 1 for run in runs
            ]
            best = int(np.argmax(overlaps))
            if overlaps[best] > 0:
                fitted_left = int(np.clip(int(runs[best][0]), left - limit, left + limit))
                fitted_right = int(np.clip(int(runs[best][-1]), right - limit, right + limit))
        if fitted_right >= fitted_left:
            output[row, max(0, fitted_left) : fitted_right + 1] = 255
    return output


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
    road_geometry: np.ndarray,
    surface: np.ndarray,
    sample_rows=(150, 165, 180, 200, 240, 300),
) -> list[int]:
    """Raw projection error against the rendered asphalt edge, per sampled row.

    This must take the **unfitted** projection.  The previous version compared
    the finished ``road_full`` against the very white mask that had just been
    OR-ed into it, so its two operands were identical by construction: every
    session reported p95 = 0.0 px over 12124 samples while the boundary was in
    fact stepping by up to 26 px.  A gate that cannot fail is not a gate.
    """

    height, width = road_geometry.shape
    errors: list[int] = []
    for row in sample_rows:
        if not 0 <= row < height:
            continue
        road_columns = np.flatnonzero(road_geometry[row] > 0)
        surface_columns = np.flatnonzero(surface[row] > 0)
        if road_columns.size == 0 or surface_columns.size == 0:
            continue
        left, right = int(road_columns.min()), int(road_columns.max())
        runs = np.split(surface_columns, np.flatnonzero(np.diff(surface_columns) > 1) + 1)
        overlaps = [min(right, int(r[-1])) - max(left, int(r[0])) + 1 for r in runs]
        best = int(np.argmax(overlaps))
        if overlaps[best] <= 0:
            continue
        run = runs[best]
        # A run reaching the image border has no visible edge on that side.
        if int(run[0]) > 0:
            errors.append(abs(int(run[0]) - left))
        if int(run[-1]) < width - 1:
            errors.append(abs(int(run[-1]) - right))
    return errors


def boundary_row_steps(road: np.ndarray) -> list[int]:
    """Largest one-row jumps of each road edge — the spike the overlays showed.

    Reported per frame so a recurrence is visible in the audit instead of having
    to be spotted by eye in an overlay.
    """

    steps: list[int] = []
    previous = None
    for row in range(road.shape[0]):
        columns = np.flatnonzero(road[row] > 0)
        if columns.size == 0:
            previous = None
            continue
        current = (int(columns.min()), int(columns.max()))
        if previous is not None:
            steps.append(max(abs(current[0] - previous[0]), abs(current[1] - previous[1])))
        previous = current
    return steps


def build_source_layers(frame_bgr: np.ndarray, projected: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    """Create canonical overlapping source masks from one frame.

    ``road_full`` is the **drivable asphalt** (with the yellow centre dash that
    is painted on it).  The white edge line is no longer merged into it — it
    stays its own layer.  That is a deliberate narrowing: white paint and the
    concrete shoulder are the same colour, so every attempt to grow the road out
    to the paint also reached into the shoulder on the rows where the two
    touched.  The drivable surface is what the binary head is being trained for
    anyway, and the edge line remains available as a separate class.
    """

    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    surface = rendered_road_surface(frame_bgr, hsv)
    road = fit_road_to_surface(projected["road_geometry"], surface)
    road = keep_largest_component(road)

    yellow = cv2.bitwise_and(cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH), projected["center_search"])
    yellow = cv2.bitwise_and(yellow, road)
    white_candidates = cv2.bitwise_and(
        cv2.inRange(hsv, WHITE_LOW, WHITE_HIGH), projected["boundary_search"]
    )
    white = select_boundary_white(road, white_candidates)
    return {
        "road_full": road,
        "center_marking_yellow": yellow,
        "outer_boundary_white": white,
        "road_surface": surface,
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
