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

#: 색 임계는 **우리 프레임에서 직접 잰 값**이다 — 팀 lane 노드나 다른 팀 레포에서
#: 빌려오지 않는다(그쪽은 카메라가 다르다). 2026-08-24, 8 세션 161 프레임,
#: route 기하로 영역만 고르고 색은 렌더된 픽셀에서 읽었다(p2~p98):
#:
#:     road_asphalt   H 105..108   S 101..124   V  66..82
#:     centre_yellow  H  16..20    S 117..223   V 104..218
#:     edge_white     H  13..36    S   3..24    V 215..241
#:     grass          H  30..35    S 104..151   V 132..180
#:
#: 아래 범위는 그 실측에 여유를 더한 것이다. 예전 값은 훨씬 헐거웠고
#: (WHITE ``S<=80, V>=140`` / YELLOW ``H<=52``) 그게 **콘크리트 갓길과 잔디를
#: 흰 선·중앙선으로 끌어들이던 원인**이다 — YELLOW 의 H<=52 는 잔디(H 30..35)를
#: 통째로 덮었다. 재측정: ``tools/perception/dataset/measure_road_hsv.py``
YELLOW_LOW = np.array((5, 90, 80), dtype=np.uint8)
YELLOW_HIGH = np.array((28, 255, 255), dtype=np.uint8)
WHITE_LOW = np.array((0, 0, 190), dtype=np.uint8)
WHITE_HIGH = np.array((180, 40, 255), dtype=np.uint8)
BOUNDARY_SNAP_MAX_PX = 20

#: 렌더된 아스팔트. 값은 팀 차로 인지 노드가 도로 튜너로 맞춘 것을 그대로 쓴다
#: (``amet_perception/opencv/bev.py`` 의 ``ROAD_R/G/B_LOW|HIGH``, BGR 순서).
#: 지금은 잔디 기준 트림을 쓰므로 직접 쓰이지는 않고, 아스팔트 기준으로 되돌릴 때를 위해 남긴다.
#: 흰 페인트로 도로 경계를 찾지 않는 이유:
#: 먼 곳의 흰 실선은 안티에일리어싱·JPEG 때문에 행마다 검출이 켜졌다 꺼졌다 하고,
#: 검출된 행에서만 경계가 밴드 끝까지 밀려나 **한 행 만에 12~26 px 계단**이 생겼다
#: (2026-08-24, 표본 64 프레임 전부에서 발생). 아스팔트는 면이라 모든 행에서
#: 촘촘하게 잡히므로 그런 단절이 없다.
ROAD_BGR_LOW = np.array((0, 29, 0), dtype=np.uint8)
ROAD_BGR_HIGH = np.array((121, 85, 120), dtype=np.uint8)

#: 잔디(= 확실히 도로가 아닌 것). 실측 H 30~34, S 120~150, V 138~166 이라
#: 아스팔트 H~107, 콘 H~70, 중앙선 H~18 과 색상에서 충분히 떨어져 있다.
GRASS_LOW = np.array((25, 90, 90), dtype=np.uint8)
GRASS_HIGH = np.array((45, 210, 225), dtype=np.uint8)
ROAD_CLOSE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

#: 관측이 투영 경계를 옮길 수 있는 최대량 — 그 행 도로 폭에 대한 비율.
#: 비율이라 거리에 따라 자동으로 축척이 맞는다. 색 분할이 한 번 크게 틀려도
#: 경계가 화면을 가로질러 날아가지 못하게 막는 상한이다.
SURFACE_FIT_MAX_SHIFT_RATIO = 0.25
SURFACE_FIT_MIN_SHIFT_PX = 3
SURFACE_FIT_MAX_SHIFT_PX = 30

#: ``boundary_row_steps`` 가 무시할 구간. 마스크 첫 몇 행은 잘린 route 폴리곤의
#: 꼭짓점이라 두세 행 만에 폭이 0 에서 최대로 열린다 — 결함이 아니라 라벨의 모양이다.
#: 투영된 도로 폭의 이 비율 넘게 잔디면, 그 행은 **넘친 것이 아니라 빗나간 것**이다.
#: 차가 트랙을 벗어나면 route 폴리곤이 통째로 잔디에 떨어지는데, 장애물로부터
#: 차로를 지키는 상한 때문에 잔디가 road 로 남아 버린다(실측: 한 프레임의 road 중
#: 9.4% 가 잔디였다). 그 행은 통째로 버린다.
OFF_ROAD_ROW_REJECT_FRACTION = 0.6

STEP_IGNORE_TOP_ROWS = 4
STEP_MIN_WIDTH_PX = 30

#: road 투영에 쓰는 **유효 pitch**. 물리 joint 실측값(15.181deg)이 아니라, 남은
#: 카메라 모델 오차를 흡수한 경험값이다.
#:
#: 왜 주점 보정(-6.5 px)이 아니라 이것인가 — 정합 품질로는 둘을 구분할 수 없다.
#: 라벨 구간(0.3~4 m)에서 차이가 0.8 px 미만이고, 콘 접지선·흰 실선 표류 어느
#: 쪽으로 재도 우열이 안 난다. 절대 폭으로 재려 해도 실선이 route.outer 에서
#: 몇 cm 안쪽에 그려지는지를 몰라 판정이 안 된다.
#:
#: 구분되는 것은 **시스템 정합**이다. 판제가 실제로 읽는 BEV 는
#: ``amet_perception/opencv/bev.py`` 의 ``CAMERA_PITCH_DOWN_DEG = 17`` 이고,
#: 현재 학습셋 ``road_binary_v3`` 도 17deg 로 만들어졌다. 라벨과 BEV 가 어긋나면
#: 모델이 배운 마스크와 판제가 받는 미터가 서로 다른 좌표를 가리킨다.
#: ``opencv/bev.py`` 는 차로 인지 담당 영역이라 임의로 못 바꾸므로, 우리가 맞춘다.
#:
#: **한계**: 이 값에는 오늘의 틸트 15deg 가 녹아 있다. 틸트 명령을 바꾸면 같이
#: 틀어진다 — 18deg 에서 10 px, 20deg 에서 18 px 다. 주점 보정 방식은 실측 각을
#: 그대로 쓰므로 각도가 바뀌어도 유지된다. 대회 후 캘리브레이션을 다시 할 때는
#: 그쪽이 옳고, ``opencv/bev.py`` 와 함께 옮겨야 한다.
ROAD_EFFECTIVE_PITCH_DOWN_DEG = 17.0

#: 유효각과 겹쳐 쓰면 같은 잔차를 두 번 보정한다. 하나만 살린다.
ROAD_PROJECTION_ROW_OFFSET_PX = 0.0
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
    """Pixels that are definitely **not** road: the rendered grass verge.

    Deliberately a negative test.  Asking "is this asphalt?" fails wherever
    something legitimately sits on the road -- a cone, a post, a shadow -- and on
    the flagged junction frame that turned a 27 px geometry jump into a 57 px
    one, because the trim spent its whole allowance on the rows a cone covered
    and none on the rows it did not.  Grass is unambiguous, is never on the
    drivable surface, and is far in hue from asphalt (H~107), cone green (H~70)
    and the centre dash (H~18).

    The dark perimeter wall is *not* included: it renders at almost exactly the
    asphalt colour (H 107, S~115, V~75) and only appears above the horizon,
    where there is no road to trim anyway.
    """

    if hsv is None:
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    grass = cv2.inRange(hsv, GRASS_LOW, GRASS_HIGH)
    # Drop isolated speckle so a single JPEG artefact cannot stop the trim.
    return cv2.morphologyEx(grass, cv2.MORPH_OPEN, ROAD_CLOSE_KERNEL, iterations=1)


def fit_road_to_surface(road_geometry: np.ndarray, off_road: np.ndarray) -> np.ndarray:
    """Pull each projected road edge inward off the grass.  Never widen it.

    Two things this deliberately does not do.

    It does not OR paint into the road.  The previous version snapped to the
    white edge line and then OR-ed that line in, which could only *extend* the
    road, and only on the rows where the thin far paint happened to pass the HSV
    test -- so the boundary jumped 12-26 px in a single row wherever detection
    switched on (2026-08-24: present in every sampled frame).

    It does not widen the road to the rendered asphalt either.  The asphalt is
    wider than the driving lane at aprons and junctions, and fitting outward to
    it grew the label 27-65 px past the lane on the flagged frames.  Track
    limits are defined on the route centreline (|lateral| > 0.4125 m is
    off-track), so the route polygon is what "road" means here and the rendered
    pixels only get to take area away.

    Only the two outermost columns move, and only by ``limit``, so the centre
    dash is never touched and an obstacle cannot cut the lane in two.
    """

    output = road_geometry.copy()
    for row in range(road_geometry.shape[0]):
        columns = np.flatnonzero(road_geometry[row] > 0)
        if columns.size == 0:
            continue
        left, right = int(columns.min()), int(columns.max())
        limit = int(round(min(
            max(SURFACE_FIT_MAX_SHIFT_RATIO * (right - left + 1), SURFACE_FIT_MIN_SHIFT_PX),
            SURFACE_FIT_MAX_SHIFT_PX,
        )))
        verge = off_road[row]
        span = verge[left:right + 1] > 0
        if span.mean() > OFF_ROAD_ROW_REJECT_FRACTION:
            # The projection has landed on the verge, not merely overshot it --
            # this happens when the car leaves the track and the route polygon
            # falls on grass.  The cap that protects the lane from an obstacle
            # would otherwise force most of a grass row to stay labelled road,
            # which is how 9.4% of one frame's "road" ended up being grass.
            output[row, :] = 0
            continue
        new_left, new_right = left, right
        while new_left < min(left + limit, right) and verge[new_left]:
            new_left += 1
        while new_right > max(right - limit, new_left) and verge[new_right]:
            new_right -= 1
        output[row, :new_left] = 0
        output[row, new_right + 1:] = 0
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


#: How far from a projected edge a white run may be and still count as that
#: edge's paint.  Wider than the residual being measured, narrow enough that the
#: concrete shoulder further out is not mistaken for the line.
BOUNDARY_MEASURE_MAX_PX = 25


def visible_boundary_alignment_errors(
    road_geometry: np.ndarray,
    white_paint: np.ndarray,
    sample_rows=(150, 165, 180, 200, 240, 300),
) -> list[int]:
    """Raw projection error against the rendered white edge line, per sampled row.

    Takes the **unfitted** projection and the **unselected** paint on purpose.
    The previous version compared the finished ``road_full`` against the very
    white mask that had just been OR-ed into it, so its two operands were equal
    by construction: every session reported p95 = 0.0 px over 12124 samples
    while the boundary was in fact stepping by up to 26 px.  A gate that cannot
    fail is not a gate.

    The white line is the reference rather than the asphalt run because the
    rendered asphalt is wider than the driving lane at aprons and junctions, so
    an asphalt-edge comparison measures that width difference instead of the
    projection error.
    """

    height, _width = road_geometry.shape
    errors: list[int] = []
    for row in sample_rows:
        if not 0 <= row < height:
            continue
        road_columns = np.flatnonzero(road_geometry[row] > 0)
        white_columns = np.flatnonzero(white_paint[row] > 0)
        if road_columns.size == 0 or white_columns.size == 0:
            continue
        runs = np.split(white_columns, np.flatnonzero(np.diff(white_columns) > 1) + 1)
        for edge in (int(road_columns.min()), int(road_columns.max())):
            distances = [int(np.min(np.abs(run - edge))) for run in runs]
            best = int(np.argmin(distances))
            if distances[best] <= BOUNDARY_MEASURE_MAX_PX:
                errors.append(distances[best])
    return errors


def boundary_row_steps(road: np.ndarray) -> list[float]:
    """One-row jumps of each road edge, as a fraction of that row's road width.

    This is the spike the overlays showed, reported per frame so a recurrence
    turns up in the audit instead of having to be caught by eye.

    Normalising matters.  In raw pixels the edge legitimately moves ~30 px per
    row at the bottom of the frame, where the lane is ~480 px wide, while the
    real defect was 19-26 px near row 145 where it is only ~90 px wide.  An
    absolute threshold flags the first and misses the second.
    """

    steps: list[float] = []
    previous = None
    since_start = 0
    for row in range(road.shape[0]):
        columns = np.flatnonzero(road[row] > 0)
        if columns.size == 0:
            previous = None
            since_start = 0
            continue
        current = (int(columns.min()), int(columns.max()))
        width = current[1] - current[0] + 1
        since_start += 1
        if (previous is not None and since_start > STEP_IGNORE_TOP_ROWS
                and width >= STEP_MIN_WIDTH_PX):
            jump = max(abs(current[0] - previous[0]), abs(current[1] - previous[1]))
            steps.append(jump / width)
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
    off_road = rendered_road_surface(frame_bgr, hsv)
    road = fit_road_to_surface(projected["road_geometry"], off_road)
    road = keep_largest_component(road)

    yellow = cv2.bitwise_and(cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH), projected["center_search"])
    yellow = cv2.bitwise_and(yellow, road)
    white_raw = cv2.inRange(hsv, WHITE_LOW, WHITE_HIGH)
    white_candidates = cv2.bitwise_and(white_raw, projected["boundary_search"])
    white = select_boundary_white(road, white_candidates)
    return {
        "road_full": road,
        "center_marking_yellow": yellow,
        "outer_boundary_white": white,
        "road_surface": off_road,
        "white_paint_raw": white_raw,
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
