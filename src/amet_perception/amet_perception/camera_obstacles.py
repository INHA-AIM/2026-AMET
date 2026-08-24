"""Camera cone detections converted to a planner-friendly obstacle contract.

This module deliberately has no ROS or Ultralytics dependency.  The detector node
owns model inference; this module owns the geometry and the short temporal filter
used by the isolated ``/amet_detector/camera_obstacles`` shadow topic.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Sequence


@dataclass(frozen=True)
class CameraObstacle:
    """One cone centre in ``base_link`` coordinates."""

    x: float
    y: float
    radius: float
    confidence: float
    missed_frames: int = 0

    @property
    def range_m(self) -> float:
        return math.hypot(self.x, self.y)

    @property
    def bearing_rad(self) -> float:
        return math.atan2(self.y, self.x)


@dataclass
class _Track:
    obstacle: CameraObstacle
    hits: int
    confirmed: bool


def project_cone_bbox(
    box_xyxy: Sequence[float],
    confidence: float,
    *,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    camera_height_m: float,
    pitch_down_rad: float,
    camera_x_m: float,
    camera_y_m: float,
    physical_cone_radius_m: float,
    obstacle_radius_m: float,
    min_box_height_px: float,
    max_center_range_m: float,
    range_mode: str = "hybrid",
    image_width_px: float = 0.0,
    edge_margin_px: float = 2.0,
) -> tuple[CameraObstacle | None, str]:
    """Project a cone box's bottom-centre ray onto the ground.

    The bottom-centre pixel observes the near edge of the cone footprint.  After
    intersecting that ray with the ground, ``physical_cone_radius_m`` is added
    away from the camera to estimate the cone centre.  The returned coordinates
    are in the vehicle base frame (+x forward, +y left), which is the same
    convention as the LiDAR ``ObstacleArray`` contract.
    """

    values = [*box_xyxy, confidence, fx, fy, cx, cy, camera_height_m,
              pitch_down_rad, camera_x_m, camera_y_m,
              physical_cone_radius_m, obstacle_radius_m,
              min_box_height_px, max_center_range_m]
    if len(box_xyxy) != 4 or not all(math.isfinite(float(v)) for v in values):
        return None, "non_finite"
    if fx <= 0.0 or fy <= 0.0 or camera_height_m <= 0.0:
        return None, "invalid_camera"
    if physical_cone_radius_m < 0.0 or obstacle_radius_m < physical_cone_radius_m:
        return None, "invalid_radius"

    x0, y0, x1, y1 = (float(v) for v in box_xyxy)
    height_px = y1 - y0
    if height_px < min_box_height_px or x1 <= x0:
        return None, "box_too_small"

    # Optical ray (nx right, ny down, 1 forward) expressed in base axes.
    nx = ((x0 + x1) * 0.5 - cx) / fx
    ny = (y1 - cy) / fy
    sin_pitch = math.sin(pitch_down_rad)
    cos_pitch = math.cos(pitch_down_rad)
    forward = cos_pitch - ny * sin_pitch
    left = -nx
    down = sin_pitch + ny * cos_pitch
    if down <= 1e-6 or forward <= 0.0:
        return None, "ray_above_ground"

    scale = camera_height_m / down
    rel_x = scale * forward
    rel_y = scale * left
    surface_norm = math.hypot(rel_x, rel_y)
    if surface_norm <= 1e-6:
        return None, "degenerate_ray"

    # 박스가 화면 좌우에 닿으면 실루엣이 잘려 **각폭이 실제보다 좁게** 나오고,
    # 그러면 거리가 멀게 추정된다. bag 실측: 1 m 이내 검출의 60% 가 잘린다
    # (1~2 m 는 0%). 그 구간은 지면 가정이 정확하므로 그쪽으로 넘긴다.
    width_px = image_width_px if image_width_px > 0.0 else 2.0 * cx
    clipped = x0 <= edge_margin_px or x1 >= width_px - edge_margin_px
    use_width = range_mode == "width" or (range_mode == "hybrid" and not clipped)

    if use_width:
        # 각폭에서 **방사 거리**를 낸다. 실루엣 양 끝은 접선이므로 반각이
        # ``asin(r / d)`` 이고 ``d = r / sin(span / 2)`` 다.
        # 지면 가정은 카메라가 0.138 m 로 낮아 3 m 밖에서 무너지지만(2.24 m 앞
        # 지면이 지평선 아래 13 px 다) 각폭은 6 m 까지 버틴다.
        # 이 거리는 **콘 중심까지**라 발밑->중심 보정이 필요 없다.
        span = abs(math.atan2(x1 - cx, fx) - math.atan2(x0 - cx, fx))
        half_span = math.sin(span * 0.5)
        if half_span <= 1e-6 or physical_cone_radius_m <= 0.0:
            return None, "degenerate_span"
        distance = physical_cone_radius_m / half_span
        unit_x = rel_x / surface_norm
        unit_y = rel_y / surface_norm
        centre_x = camera_x_m + distance * unit_x
        centre_y = camera_y_m + distance * unit_y
    else:
        # The bbox lower edge is the visible near footprint edge, not its centre.
        centre_x = camera_x_m + rel_x + physical_cone_radius_m * rel_x / surface_norm
        centre_y = camera_y_m + rel_y + physical_cone_radius_m * rel_y / surface_norm
    centre_range = math.hypot(centre_x, centre_y)
    if centre_x <= 0.0:
        return None, "behind_vehicle"
    if centre_range > max_center_range_m:
        return None, "outside_trusted_range"

    return CameraObstacle(
        x=centre_x,
        y=centre_y,
        radius=obstacle_radius_m,
        confidence=float(confidence),
    ), "accepted"


class CameraObstacleFilter:
    """Confirm new detections briefly and hold confirmed dropouts briefly.

    It is intentionally not an identity tracker.  Nearest-neighbour matching is
    used only to reject one-frame false positives and bridge a short model miss.
    Coordinates are always replaced by the newest observation, avoiding lag from
    smoothing in the moving ``base_link`` frame.
    """

    def __init__(self, *, confirm_frames: int = 2, hold_frames: int = 1,
                 match_distance_m: float = 0.35):
        if confirm_frames < 1 or hold_frames < 0 or match_distance_m <= 0.0:
            raise ValueError("invalid camera obstacle filter parameters")
        self.confirm_frames = int(confirm_frames)
        self.hold_frames = int(hold_frames)
        self.match_distance_m = float(match_distance_m)
        self._tracks: list[_Track] = []

    def update(self, detections: Iterable[CameraObstacle]) -> list[CameraObstacle]:
        current = list(detections)
        pairs: list[tuple[float, int, int]] = []
        for track_index, track in enumerate(self._tracks):
            for detection_index, detection in enumerate(current):
                distance = math.hypot(
                    detection.x - track.obstacle.x,
                    detection.y - track.obstacle.y,
                )
                if distance <= self.match_distance_m:
                    pairs.append((distance, track_index, detection_index))
        pairs.sort()

        matched_tracks: dict[int, int] = {}
        used_detections: set[int] = set()
        for _, track_index, detection_index in pairs:
            if track_index in matched_tracks or detection_index in used_detections:
                continue
            matched_tracks[track_index] = detection_index
            used_detections.add(detection_index)

        updated: list[_Track] = []
        for track_index, track in enumerate(self._tracks):
            if track_index in matched_tracks:
                detection = current[matched_tracks[track_index]]
                hits = track.hits + 1
                updated.append(_Track(
                    obstacle=detection,
                    hits=hits,
                    confirmed=track.confirmed or hits >= self.confirm_frames,
                ))
                continue

            missed = track.obstacle.missed_frames + 1
            if track.confirmed and missed <= self.hold_frames:
                held = CameraObstacle(
                    x=track.obstacle.x,
                    y=track.obstacle.y,
                    radius=track.obstacle.radius,
                    confidence=track.obstacle.confidence,
                    missed_frames=missed,
                )
                updated.append(_Track(obstacle=held, hits=track.hits, confirmed=True))

        for detection_index, detection in enumerate(current):
            if detection_index in used_detections:
                continue
            updated.append(_Track(
                obstacle=detection,
                hits=1,
                confirmed=self.confirm_frames <= 1,
            ))

        self._tracks = updated
        return sorted(
            (track.obstacle for track in updated if track.confirmed),
            key=lambda obstacle: obstacle.range_m,
        )

    def reset(self) -> None:
        self._tracks.clear()
