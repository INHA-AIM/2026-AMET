"""ROS-independent road-semantic post-processing and BEV metrics."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import cv2
import numpy as np


@dataclass(frozen=True)
class BevGeometry:
    x_min_m: float = 0.15
    x_max_m: float = 2.00
    y_min_m: float = -0.50
    y_max_m: float = 0.50
    resolution_m: float = 0.005

    @property
    def height(self) -> int:
        return int(round((self.x_max_m - self.x_min_m) / self.resolution_m))

    @property
    def width(self) -> int:
        return int(round((self.y_max_m - self.y_min_m) / self.resolution_m))


CORRIDOR_SAMPLE_DISTANCES_M = (0.20, 0.35, 0.50, 0.70, 0.95, 1.20)
ROAD_WIDTH_M = 0.70
SOURCE_ROAD = 1
SOURCE_YELLOW = 2
SOURCE_CV_FALLBACK = 4


@dataclass(frozen=True)
class CorridorPoint:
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


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw_rad: float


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


def bev_visibility(map_x: np.ndarray) -> np.ndarray:
    """Cells the camera can actually see, as opposed to cells that are not road.

    ``build_metric_bev_map`` writes -1 into the map wherever a cell falls outside
    the image, and ``mask_to_bev`` then fills those cells with ``borderValue``
    0 -- indistinguishable from "the model said this is not road".  At the
    deployed +-0.50 m half width that hardly matters, because the lens sees
    +-0.57 m already at 0.6 m ahead.  Widening the window to +-0.85 m makes it
    matter a lot: at 0.8 m the lens reaches only +-0.76 m, so the outer 9 cm on
    each side is unseen and would otherwise read as a wall exactly where the
    road is meant to continue.

    Anything reading the grid should treat ``~visible`` as unknown: never as an
    obstacle, and never as a road edge.
    """

    return map_x >= 0.0


def mask_to_bev(mask: np.ndarray, map_x: np.ndarray, map_y: np.ndarray) -> np.ndarray:
    return cv2.remap(
        mask,
        map_x,
        map_y,
        interpolation=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )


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


def metric_to_bev_index(
    x_m: np.ndarray | float,
    y_m: np.ndarray | float,
    geometry=BevGeometry(),
) -> tuple[np.ndarray, np.ndarray]:
    """Convert vehicle-frame coordinates to nearest BEV row/column."""

    rows = np.rint(
        (geometry.x_max_m - np.asarray(x_m, dtype=np.float64))
        / geometry.resolution_m
        - 0.5
    ).astype(np.int32)
    columns = np.rint(
        (geometry.y_max_m - np.asarray(y_m, dtype=np.float64))
        / geometry.resolution_m
        - 0.5
    ).astype(np.int32)
    return rows, columns


def _resample_path(
    path: Sequence[tuple[float, float]],
    distances: Sequence[float],
) -> tuple[np.ndarray, np.ndarray]:
    """Arc-length sample a near-to-far path and estimate unit tangents."""

    points = np.asarray(path, dtype=np.float64)
    if points.ndim != 2 or points.shape[0] < 2 or points.shape[1] != 2:
        return np.empty((0, 2)), np.empty((0, 2))
    points = points[np.all(np.isfinite(points), axis=1)]
    if len(points) < 2:
        return np.empty((0, 2)), np.empty((0, 2))
    # Sampling distances are measured from the vehicle, while HSV paths begin
    # at the first visible pixel.  Add the vehicle origin only when it advances
    # the path instead of creating a backwards segment.
    if np.linalg.norm(points[0]) > 0.03 and points[0, 0] > 0.0:
        points = np.vstack((np.zeros(2), points))
    segments = np.diff(points, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    usable = lengths > 1.0e-6
    if not np.any(usable):
        return np.empty((0, 2)), np.empty((0, 2))
    points = np.vstack((points[0], points[1:][usable]))
    segments = np.diff(points, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    arc = np.concatenate(([0.0], np.cumsum(lengths)))
    requested = np.asarray(distances, dtype=np.float64)
    requested = requested[(requested >= arc[0]) & (requested <= arc[-1])]
    if requested.size == 0:
        return np.empty((0, 2)), np.empty((0, 2))
    sampled = np.column_stack(
        (np.interp(requested, arc, points[:, 0]), np.interp(requested, arc, points[:, 1]))
    )
    indices = np.clip(np.searchsorted(arc, requested, side="right") - 1, 0, len(segments) - 1)
    tangents = segments[indices] / lengths[indices, None]
    return sampled, tangents


def _filled_outer_road_surface(bev: np.ndarray) -> np.ndarray:
    """Fill only the largest road exterior, ignoring cone/interior holes."""

    binary = (bev > 0).astype(np.uint8)
    contours, _hierarchy = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return np.zeros_like(binary)
    output = np.zeros_like(binary)
    cv2.drawContours(output, [max(contours, key=cv2.contourArea)], -1, 1, cv2.FILLED)
    return output


def _outer_boundary_metric_points(
    surface: np.ndarray, geometry: BevGeometry
) -> np.ndarray:
    contours, _hierarchy = cv2.findContours(
        surface.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE
    )
    if not contours:
        return np.empty((0, 2), np.float64)
    pixels = max(contours, key=cv2.contourArea)[:, 0, :]
    columns, rows = pixels[:, 0], pixels[:, 1]
    return np.column_stack((
        geometry.x_max_m - (rows + 0.5) * geometry.resolution_m,
        geometry.y_max_m - (columns + 0.5) * geometry.resolution_m,
    )).astype(np.float64)


def _local_boundary_tangent(
    boundary: np.ndarray,
    contour: np.ndarray,
    reference_tangent: np.ndarray,
    radius_m: float = 0.10,
) -> np.ndarray:
    """Fit the outer edge near one intersection and orient it forward."""

    if len(contour) < 5:
        return reference_tangent
    delta = contour - boundary
    reference = reference_tangent / max(float(np.linalg.norm(reference_tangent)), 1.0e-9)
    reference_normal = np.asarray((-reference[1], reference[0]))
    distance_ok = np.einsum("ij,ij->i", delta, delta) <= radius_m * radius_m
    # Reject the near/far contour caps, which run across the road and are
    # perpendicular to the actual side boundary we need to offset.
    side_like = np.abs(delta @ reference_normal) <= 0.04
    local = contour[distance_ok & side_like]
    if len(local) < 5:
        nearest = np.argsort(np.einsum("ij,ij->i", delta, delta))[:9]
        local = contour[nearest]
    covariance = np.cov((local - np.mean(local, axis=0)).T)
    values, vectors = np.linalg.eigh(covariance)
    tangent = vectors[:, int(np.argmax(values))]
    if float(np.dot(tangent, reference_tangent)) < 0.0:
        tangent = -tangent
    norm = float(np.linalg.norm(tangent))
    if norm <= 1.0e-9:
        return reference
    tangent /= norm
    # A side edge cannot abruptly become a cross-road cap.  Keep the traced
    # road heading when the local contour fit selects such a cap at an endpoint.
    if float(np.dot(tangent, reference)) < np.cos(np.deg2rad(35.0)):
        return reference
    return tangent


def _road_ridge_path(
    bev: np.ndarray,
    geometry: BevGeometry,
    x_min_m: float = 0.15,
    x_max_m: float = 1.30,
    filled_surface: np.ndarray | None = None,
) -> list[tuple[float, float]]:
    """Estimate a direction-aware seed path from the Euclidean medial ridge.

    Unlike first/last occupied columns on each BEV row, the distance-transform
    ridge is centred along the road-boundary normal.  It therefore remains a
    useful seed when the lane is diagonal in vehicle coordinates.
    """

    surface = _filled_outer_road_surface(bev) if filled_surface is None else filled_surface
    if not np.any(surface):
        return []
    distance = cv2.distanceTransform(surface, cv2.DIST_L2, 3)
    near_row = row_for_x(x_min_m, geometry)
    far_row = row_for_x(min(x_max_m, geometry.x_max_m), geometry)
    rows = np.arange(near_row, far_row - 1, -2, dtype=np.int32)
    values = distance[rows]
    columns = np.argmax(values, axis=1).astype(np.float64)
    maxima = values[np.arange(len(rows)), columns.astype(np.int32)]
    usable = maxima * geometry.resolution_m >= 0.08
    rows, columns = rows[usable], columns[usable]
    if len(rows) < 3:
        return []
    # Reject a remote medial branch rather than connecting it across the road.
    continuous = np.ones(len(columns), dtype=bool)
    continuous[1:] = np.abs(np.diff(columns)) <= 20
    rows, columns = rows[continuous], columns[continuous]
    if len(rows) < 3:
        return []
    points = np.column_stack((
        geometry.x_max_m - (rows + 0.5) * geometry.resolution_m,
        geometry.y_max_m - (columns + 0.5) * geometry.resolution_m,
    ))
    points[:, 1] = cv2.GaussianBlur(points[:, 1].reshape(-1, 1), (1, 9), 0).reshape(-1)
    return [(float(x), float(y)) for x, y in points]


def _road_boundaries_on_normal(
    bev: np.ndarray,
    point: np.ndarray,
    tangent: np.ndarray,
    geometry: BevGeometry,
    max_scan_m: float = 0.50,
    max_anchor_gap_m: float = 0.12,
    filled_surface: np.ndarray | None = None,
) -> tuple[np.ndarray | None, np.ndarray | None, np.ndarray] | None:
    """Intersect the road exterior with a local lane-normal cross-section.

    Returns observed right/left boundary points and the unit normal.  A BEV
    crop edge is never reported as a physical road boundary.
    """

    normal = np.asarray((-tangent[1], tangent[0]), dtype=np.float64)
    norm = float(np.linalg.norm(normal))
    if norm < 1.0e-9:
        return None
    normal /= norm
    offsets = np.arange(-max_scan_m, max_scan_m + geometry.resolution_m * 0.5, geometry.resolution_m)
    samples = point[None, :] + offsets[:, None] * normal[None, :]
    rows, columns = metric_to_bev_index(samples[:, 0], samples[:, 1], geometry)
    inside = (
        (rows >= 0) & (rows < geometry.height) &
        (columns >= 0) & (columns < geometry.width)
    )
    surface = _filled_outer_road_surface(bev) if filled_surface is None else filled_surface
    occupied = np.zeros(len(offsets), dtype=bool)
    occupied[inside] = surface[rows[inside], columns[inside]] > 0
    indices = np.flatnonzero(occupied)
    if indices.size == 0:
        return None
    groups = np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1)
    group = min(groups, key=lambda item: float(np.min(np.abs(offsets[item]))))
    if float(np.min(np.abs(offsets[group]))) > max_anchor_gap_m:
        return None
    low_index, high_index = int(group[0]), int(group[-1])
    right_observed = (
        low_index > 0 and inside[low_index - 1] and not occupied[low_index - 1]
    )
    left_observed = (
        high_index + 1 < len(offsets)
        and inside[high_index + 1]
        and not occupied[high_index + 1]
    )
    right = point + offsets[low_index] * normal if right_observed else None
    left = point + offsets[high_index] * normal if left_observed else None
    if right is None and left is None:
        return None
    return right, left, normal


def _centre_from_offset_boundaries(
    reference: np.ndarray,
    tangent: np.ndarray,
    boundaries: tuple[np.ndarray | None, np.ndarray | None, np.ndarray],
    lane_width_m: float,
    contour: np.ndarray | None,
    boundary_tangents: tuple[np.ndarray | None, np.ndarray | None] | None = None,
) -> tuple[np.ndarray, float, float, float] | None:
    """Offset each observed outer boundary inward by half the lane width."""

    right, left, scan_normal = boundaries
    half_width = 0.5 * lane_width_m
    candidates: list[np.ndarray] = []
    normals: list[np.ndarray] = []
    right_override, left_override = boundary_tangents or (None, None)
    if right is not None:
        right_tangent = (
            right_override if right_override is not None else
            tangent if contour is None else _local_boundary_tangent(right, contour, tangent)
        )
        right_normal = np.asarray((-right_tangent[1], right_tangent[0]))
        candidates.append(right + half_width * right_normal)
        normals.append(right_normal)
    if left is not None:
        left_tangent = (
            left_override if left_override is not None else
            tangent if contour is None else _local_boundary_tangent(left, contour, tangent)
        )
        left_normal = np.asarray((-left_tangent[1], left_tangent[0]))
        candidates.append(left - half_width * left_normal)
        normals.append(left_normal)
    if not candidates:
        return None
    if len(candidates) == 2:
        disagreement = float(np.linalg.norm(candidates[0] - candidates[1]))
        if disagreement > 0.18:
            centre = min(candidates, key=lambda candidate: float(np.linalg.norm(candidate - reference)))
            quality = 0.45
        else:
            centre = 0.5 * (candidates[0] + candidates[1])
            quality = 1.0 - 0.5 * disagreement / 0.18
    else:
        centre = candidates[0]
        quality = 0.60
        # With only one visible edge, the 0.35 m offset is useful but cannot
        # overrule a valid yellow centreline by a large amount.  Near the
        # camera the opposite edge is commonly outside the image, exactly the
        # case where the yellow marking is the stronger centring cue.
        if contour is None and float(np.linalg.norm(centre - reference)) > 0.12:
            centre = reference.copy()
            quality = 0.45
    normal = np.mean(normals, axis=0) if normals else scan_normal
    normal /= max(float(np.linalg.norm(normal)), 1.0e-9)
    if float(np.dot(normal, scan_normal)) < 0.0:
        normal = -normal
    left_clearance = (
        float(np.dot(left - centre, normal)) if left is not None else half_width
    )
    right_clearance = (
        float(np.dot(centre - right, normal)) if right is not None else half_width
    )
    if min(left_clearance, right_clearance) <= 0.05:
        return None
    return centre, left_clearance, right_clearance, quality


def surface_target_from_bev(
    bev: np.ndarray,
    x_min_m: float = 0.15,
    x_max_m: float = 1.30,
    power: float = 2.0,
    min_width_m: float = 0.30,
    geometry=BevGeometry(),
) -> tuple[bool, tuple[float, float]]:
    """Bottom-weighted target from direction-aware, half-width-offset centres."""

    if bev.ndim != 2 or bev.shape != (geometry.height, geometry.width):
        raise ValueError("bev shape must match geometry")
    if power <= 0.0:
        raise ValueError("power must be positive")
    distances = np.linspace(x_min_m, x_max_m, 12)
    points = _road_only_corridor_points(
        bev, distances, geometry, min_width_m=min_width_m, lane_width_m=ROAD_WIDTH_M
    )
    if not points:
        return False, (0.0, 0.0)
    x_values = np.asarray([point.x for point in points], np.float64)
    y_values = np.asarray([point.y for point in points], np.float64)
    # Larger BEV row means closer to the vehicle, matching the historical
    # image-row weighting.  Keep a small far-field weight for stability.
    closeness = np.clip((x_max_m - x_values) / max(x_max_m - x_min_m, 1.0e-6), 0.0, 1.0)
    weights = np.maximum(closeness, 0.05) ** power
    return True, (
        float(np.average(x_values, weights=weights)),
        float(np.average(y_values, weights=weights)),
    )


def _road_only_corridor_points(
    bev: np.ndarray,
    distances: Sequence[float],
    geometry: BevGeometry,
    min_width_m: float = 0.30,
    lane_width_m: float = ROAD_WIDTH_M,
) -> list[CorridorPoint]:
    """Recover centres by tracing road direction then offsetting outer edges."""

    surface = _filled_outer_road_surface(bev)
    ridge = _road_ridge_path(bev, geometry, filled_surface=surface)
    samples, tangents = _resample_path(ridge, distances)
    envelopes = [
        _road_boundaries_on_normal(
            bev, reference, tangent, geometry, filled_surface=surface
        )
        for reference, tangent in zip(samples, tangents)
    ]

    def side_tangent(index: int, side: int) -> np.ndarray | None:
        current = None if envelopes[index] is None else envelopes[index][side]
        if current is None:
            return None
        before = next(
            (envelopes[j][side] for j in range(index - 1, -1, -1)
             if envelopes[j] is not None and envelopes[j][side] is not None),
            None,
        )
        after = next(
            (envelopes[j][side] for j in range(index + 1, len(envelopes))
             if envelopes[j] is not None and envelopes[j][side] is not None),
            None,
        )
        if before is not None and after is not None:
            direction = after - before
        elif after is not None:
            direction = after - current
        elif before is not None:
            direction = current - before
        else:
            return tangents[index]
        norm = float(np.linalg.norm(direction))
        if norm <= 1.0e-9:
            return tangents[index]
        direction /= norm
        if float(np.dot(direction, tangents[index])) < 0.0:
            direction = -direction
        return direction

    output: list[CorridorPoint] = []
    for index, (reference, tangent, boundaries) in enumerate(
        zip(samples, tangents, envelopes)
    ):
        if boundaries is None:
            continue
        centred = _centre_from_offset_boundaries(
            reference, tangent, boundaries, lane_width_m, None,
            boundary_tangents=(side_tangent(index, 0), side_tangent(index, 1)),
        )
        if centred is None:
            continue
        centre, left_clearance, right_clearance, _quality = centred
        if left_clearance + right_clearance < min_width_m:
            continue
        output.append(CorridorPoint(
            x=float(centre[0]), y=float(centre[1]),
            left_clearance_m=float(left_clearance),
            right_clearance_m=float(right_clearance),
        ))
    return output


def extract_road_corridor(
    bev: np.ndarray,
    yellow_path: Sequence[tuple[float, float]],
    lane_confidence: float = 1.0,
    cv_fallback: bool = False,
    distances: Sequence[float] = CORRIDOR_SAMPLE_DISTANCES_M,
    max_fusion_distance_m: float = 0.12,
    lane_width_m: float = ROAD_WIDTH_M,
    geometry=BevGeometry(),
) -> RoadCorridorResult:
    """Build the compact six-point road corridor from one BEV and yellow path."""

    if bev.ndim != 2 or bev.shape != (geometry.height, geometry.width):
        raise ValueError("bev shape must match geometry")
    if not 0.40 <= lane_width_m <= 1.0:
        raise ValueError("lane_width_m must be in [0.40, 1.0]")
    samples, tangents = _resample_path(yellow_path, distances)
    surface = _filled_outer_road_surface(bev)
    output: list[CorridorPoint] = []
    agreements: list[float] = []
    for yellow, tangent in zip(samples, tangents):
        if not (geometry.x_min_m <= yellow[0] <= min(1.30, geometry.x_max_m)):
            continue
        boundaries = _road_boundaries_on_normal(
            bev, yellow, tangent, geometry, filled_surface=surface
        )
        if boundaries is None:
            continue
        centred = _centre_from_offset_boundaries(
            yellow, tangent, boundaries, lane_width_m, None
        )
        if centred is None:
            continue
        centre, left_clearance, right_clearance, boundary_quality = centred
        delta = float(np.linalg.norm(yellow - centre))
        agreement = boundary_quality * (
            1.0 - 0.5 * min(delta / max(max_fusion_distance_m, 1.0e-6), 1.0)
        )
        output.append(CorridorPoint(
            float(centre[0]), float(centre[1]),
            float(left_clearance), float(right_clearance),
        ))
        agreements.append(agreement)
    road_only = False
    recovered: list[CorridorPoint] = []
    if len(output) < 4:
        recovered = _road_only_corridor_points(
            bev, distances, geometry, lane_width_m=lane_width_m
        )
        if len(recovered) >= 4:
            output = recovered
            agreements = [0.55] * len(output)
            road_only = True
    surface_points = recovered if road_only else output
    if surface_points:
        surface_x = np.asarray([point.x for point in surface_points], np.float64)
        surface_y = np.asarray([point.y for point in surface_points], np.float64)
        closeness = np.clip(
            (1.30 - surface_x) / max(1.30 - 0.15, 1.0e-6), 0.0, 1.0
        )
        surface_weights = np.maximum(closeness, 0.05) ** 2.0
        surface_valid = True
        surface_target = (
            float(np.average(surface_x, weights=surface_weights)),
            float(np.average(surface_y, weights=surface_weights)),
        )
    else:
        surface_valid, surface_target = False, (0.0, 0.0)
    valid = len(output) >= 4
    coverage = len(output) / max(len(distances), 1)
    confidence = coverage * (float(np.mean(agreements)) if agreements else 0.0)
    if road_only:
        # A semantic-only path is usable at degraded speed but must not claim
        # yellow-topology confidence.
        confidence *= 0.70
    else:
        confidence *= float(np.clip(lane_confidence, 0.0, 1.0))
    flags = SOURCE_ROAD
    if len(samples) and not road_only:
        flags |= SOURCE_YELLOW
    if cv_fallback:
        flags |= SOURCE_CV_FALLBACK
        confidence *= 0.8
    return RoadCorridorResult(
        valid=valid,
        points=tuple(output[:6]),
        confidence=float(np.clip(confidence, 0.0, 1.0)),
        source_flags=flags,
        surface_target_valid=surface_valid,
        surface_target=surface_target,
    )


def yellow_path_corridor_bev(
    yellow_path: Sequence[tuple[float, float]],
    lane_width_m: float = 0.55,
    geometry=BevGeometry(),
) -> np.ndarray:
    """Rasterize a conservative road band around a valid yellow path.

    This is an explicit degraded-mode fallback, not a replacement for the
    semantic mask.  The vehicle origin is included to keep the band connected
    at the bottom of the BEV.
    """

    if not 0.30 <= lane_width_m <= 1.0:
        raise ValueError("lane_width_m must be in [0.30, 1.0]")
    points = np.asarray(yellow_path, dtype=np.float64)
    output = np.zeros((geometry.height, geometry.width), dtype=np.uint8)
    if points.ndim != 2 or points.shape[0] < 2 or points.shape[1] != 2:
        return output
    points = points[np.all(np.isfinite(points), axis=1)]
    points = points[
        (points[:, 0] >= 0.0) & (points[:, 0] <= geometry.x_max_m) &
        (points[:, 1] >= geometry.y_min_m) & (points[:, 1] <= geometry.y_max_m)
    ]
    if len(points) < 2:
        return output
    if np.linalg.norm(points[0]) > 0.03:
        points = np.vstack((np.zeros(2), points))
    rows, columns = metric_to_bev_index(points[:, 0], points[:, 1], geometry)
    pixels = np.column_stack((columns, rows)).astype(np.int32)
    thickness = max(1, int(round(lane_width_m / geometry.resolution_m)))
    cv2.polylines(output, [pixels], False, 255, thickness=thickness, lineType=cv2.LINE_8)
    return output


def stabilize_road_corridor(
    current: RoadCorridorResult,
    previous: RoadCorridorResult | None,
    current_pose: Pose2D | None,
    previous_pose: Pose2D | None,
    alpha: float = 0.7,
    maximum_pose_jump_m: float = 0.50,
    maximum_yaw_jump_rad: float = 0.70,
    maximum_point_innovation_m: float = 0.07,
) -> RoadCorridorResult:
    """Odom-compensated two-frame EMA for the six compact points."""

    if not 0.0 < alpha <= 1.0:
        raise ValueError("alpha must be in (0, 1]")
    if (
        not current.valid or previous is None or not previous.valid or
        current_pose is None or previous_pose is None
    ):
        return current
    translation = np.hypot(current_pose.x - previous_pose.x, current_pose.y - previous_pose.y)
    yaw_delta = float(np.arctan2(
        np.sin(current_pose.yaw_rad - previous_pose.yaw_rad),
        np.cos(current_pose.yaw_rad - previous_pose.yaw_rad),
    ))
    if translation > maximum_pose_jump_m or abs(yaw_delta) > maximum_yaw_jump_rad:
        return current
    previous_xy = np.asarray([(point.x, point.y) for point in previous.points], np.float64)
    predicted_all = _transform_previous_points(
        previous_xy, current_pose, previous_pose
    )
    current_xy = np.asarray([(point.x, point.y) for point in current.points], np.float64)
    common = min(len(current_xy), len(predicted_all))
    predicted = predicted_all[:common]
    innovations = current_xy[:common] - predicted
    magnitudes = np.linalg.norm(innovations, axis=1)
    clipped = innovations.copy()
    excessive = magnitudes > maximum_point_innovation_m
    clipped[excessive] *= (
        maximum_point_innovation_m / magnitudes[excessive]
    )[:, None]
    smoothed = current_xy.copy()
    smoothed[:common] = predicted + alpha * clipped
    output = []
    for index, (point, xy) in enumerate(zip(current.points, smoothed)):
        if len(current.points) == 1:
            tangent = np.array((1.0, 0.0))
        elif index == 0:
            tangent = current_xy[1] - current_xy[0]
        elif index + 1 == len(current.points):
            tangent = current_xy[-1] - current_xy[-2]
        else:
            tangent = current_xy[index + 1] - current_xy[index - 1]
        tangent /= max(float(np.linalg.norm(tangent)), 1.0e-9)
        normal = np.array((-tangent[1], tangent[0]))
        lateral_shift = float(np.dot(xy - current_xy[index], normal))
        safe_lateral_shift = float(np.clip(
            lateral_shift,
            -point.right_clearance_m + 0.01,
            point.left_clearance_m - 0.01,
        ))
        xy = xy + (safe_lateral_shift - lateral_shift) * normal
        output.append(CorridorPoint(
            x=float(xy[0]),
            y=float(xy[1]),
            left_clearance_m=point.left_clearance_m - safe_lateral_shift,
            right_clearance_m=point.right_clearance_m + safe_lateral_shift,
        ))
    return RoadCorridorResult(
        valid=current.valid,
        points=tuple(output),
        confidence=current.confidence * (0.8 if np.any(excessive) else 1.0),
        source_flags=current.source_flags,
        surface_target_valid=current.surface_target_valid,
        surface_target=current.surface_target,
    )


def _transform_previous_points(
    points: np.ndarray,
    current_pose: Pose2D,
    previous_pose: Pose2D,
) -> np.ndarray:
    """Transform previous vehicle-frame points into the current vehicle frame."""

    previous_rotation = np.array([
        [np.cos(previous_pose.yaw_rad), -np.sin(previous_pose.yaw_rad)],
        [np.sin(previous_pose.yaw_rad), np.cos(previous_pose.yaw_rad)],
    ])
    current_inverse = np.array([
        [np.cos(current_pose.yaw_rad), np.sin(current_pose.yaw_rad)],
        [-np.sin(current_pose.yaw_rad), np.cos(current_pose.yaw_rad)],
    ])
    world = points @ previous_rotation.T + np.array((previous_pose.x, previous_pose.y))
    return (world - np.array((current_pose.x, current_pose.y))) @ current_inverse.T


def propagate_road_corridor(
    previous: RoadCorridorResult | None,
    current_pose: Pose2D | None,
    previous_pose: Pose2D | None,
    *,
    confidence_scale: float = 0.65,
    maximum_pose_jump_m: float = 0.50,
    maximum_yaw_jump_rad: float = 0.70,
) -> RoadCorridorResult | None:
    """Odom-propagate one valid corridor across a short perception dropout."""

    if (
        previous is None or not previous.valid or current_pose is None or
        previous_pose is None or not 0.0 < confidence_scale < 1.0
    ):
        return None
    translation = np.hypot(current_pose.x - previous_pose.x, current_pose.y - previous_pose.y)
    yaw_delta = float(np.arctan2(
        np.sin(current_pose.yaw_rad - previous_pose.yaw_rad),
        np.cos(current_pose.yaw_rad - previous_pose.yaw_rad),
    ))
    if translation > maximum_pose_jump_m or abs(yaw_delta) > maximum_yaw_jump_rad:
        return None
    previous_xy = np.asarray([(point.x, point.y) for point in previous.points], np.float64)
    predicted = _transform_previous_points(previous_xy, current_pose, previous_pose)
    points = tuple(
        CorridorPoint(
            float(xy[0]), float(xy[1]),
            point.left_clearance_m, point.right_clearance_m,
        )
        for point, xy in zip(previous.points, predicted)
    )
    target = np.asarray((previous.surface_target,), np.float64)
    transformed_target = _transform_previous_points(target, current_pose, previous_pose)[0]
    return RoadCorridorResult(
        True,
        points,
        previous.confidence * confidence_scale,
        previous.source_flags,
        previous.surface_target_valid,
        (float(transformed_target[0]), float(transformed_target[1])),
    )


def semantic_boundary_points(
    bev: np.ndarray,
    row_step: int = 2,
    min_width_m: float = 0.30,
    edge_margin_px: int = 1,
    geometry=BevGeometry(),
) -> dict[str, list[tuple[float, float]]]:
    """Extract left/right road envelopes without another image remap.

    Interior holes, for example pixels hidden by a cone, do not move the
    envelope because only the first and last road pixel of each sampled row
    are used.  An envelope touching the BEV side is omitted for that side: it
    is a crop edge, not an observed road boundary.
    """

    if bev.ndim != 2 or bev.shape != (geometry.height, geometry.width):
        raise ValueError(
            "bev shape must match geometry "
            f"({geometry.height}, {geometry.width}), got {bev.shape}"
        )
    if row_step <= 0:
        raise ValueError("row_step must be positive")
    if min_width_m <= 0.0:
        raise ValueError("min_width_m must be positive")
    if edge_margin_px < 0:
        raise ValueError("edge_margin_px must be non-negative")

    rows = np.arange(0, geometry.height, row_step, dtype=np.int32)
    occupied = bev[rows] > 0
    has_road = np.any(occupied, axis=1)
    left_columns = np.argmax(occupied, axis=1)
    right_columns = geometry.width - 1 - np.argmax(occupied[:, ::-1], axis=1)
    widths_m = (right_columns - left_columns + 1) * geometry.resolution_m
    usable = has_road & (widths_m >= min_width_m)

    x_values = geometry.x_max_m - (rows + 0.5) * geometry.resolution_m
    left_y = geometry.y_max_m - (left_columns + 0.5) * geometry.resolution_m
    right_y = geometry.y_max_m - (right_columns + 0.5) * geometry.resolution_m
    left_usable = usable & (left_columns >= edge_margin_px)
    right_usable = usable & (
        right_columns <= geometry.width - 1 - edge_margin_px
    )

    return {
        "left": [
            (float(x), float(y))
            for x, y in zip(x_values[left_usable], left_y[left_usable])
        ],
        "right": [
            (float(x), float(y))
            for x, y in zip(x_values[right_usable], right_y[right_usable])
        ],
    }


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
