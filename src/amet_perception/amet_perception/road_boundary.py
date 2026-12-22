"""시맨틱 road 마스크에서 좌·우 외곽 경계를 뽑는다.

왜 필요한가
-----------
``PlanningLaneResult`` 에는 다섯 경로를 담는 legacy wire 필드가 이미 있다. 내부에서는
이를 왼쪽 외곽 경계 -> 왼쪽 차로 중심 -> 트랙 중앙 -> 오른쪽 차로 중심 -> 오른쪽
외곽 경계의 canonical 역할로 변환한다. 그런데 ``road_sem_node`` 는 그 필드를 채우지 않아
**학습 모델의 강점이 판제 격자에만 들어가고 경로 선택에는 전혀 쓰이지 않았다.**

여기서 마스크의 행별 좌·우 끝을 뽑아 경계 점열로 만들면, 그 뒤(안쪽으로 0.35/0.175
밀어 중심선 만들기, 좌우 짝 검사, 품질 평가, 메시지 채우기)는 ``bev.py`` 의 기존
유도 코드를 **그대로 재사용**한다. 새 토픽도, 판제 변경도 없다.

왜 BEV 가 아니라 **이미지**에서 뽑나
------------------------------------
처음에는 BEV 격자에서 뽑았다. 그런데 BEV 창이 좌우 ±0.5 m 뿐이라 **도로가 창을
넘는 구간에서 경계를 아예 못 봤다.** 실차 bag 실측(60 프레임 964 행):

    마스크 폭 중앙값 0.72 m      <- 규격 0.7 m 와 일치한다. 모델은 정확하다
    왼쪽 끝 y 90% 지점 +1.06 m   <- 코너에서 도로가 옆으로 쓸려 나간다
    양쪽 끝이 ±0.5 m 안에 든 행   63.8%

즉 **모델이 아니라 창이 문제였다.** 창을 넓히면 remap 비용이 그만큼 늘어난다
(±1.2 m 면 열이 2.4 배). 대신 마스크 행별 끝점을 **지면으로 직접 투영**하면 창 제약이
사라지고 remap 도 필요 없다. 판제에 나가는 ``drivable_data`` 격자는 그대로 둔다 —
계약이 바뀌지 않는다.

강건성에서 가장 조심할 것
-------------------------
**이미지 좌우 끝에 닿은 행은 버린다.** 마스크가 화면 밖으로 이어지는 경우 그 끝은
*도로의 끝*이 아니라 *시야의 끝*이다. 그걸 경계로 넘기면 판제가 있지도 않은 벽을
피하려 든다.
"""

from __future__ import annotations

import math

from dataclasses import dataclass
from typing import List

import numpy as np

from amet_perception.opencv import bev
from amet_perception.road_sem_core import (
    CORRIDOR_SAMPLE_DISTANCES_M,
    SOURCE_CV_FALLBACK,
    SOURCE_ROAD,
    SOURCE_YELLOW,
    CorridorPoint,
    RoadCorridorResult,
)


@dataclass(frozen=True)
class BoundarySamples:
    """한쪽 경계에서 관측된 점열과, 왜 그만큼만 관측됐는지."""

    side: str
    points: List["bev.MetricPoint"]
    rows_seen: int
    rows_clipped: int          # 이미지 좌우 끝에 닿아 버린 행 수


def pixel_to_ground(u_px: float, v_px: float):
    """이미지 픽셀의 지면 교점을 차량 좌표 ``(x 전방, y 좌측)`` 으로.

    ``bev.ground_to_pixel`` 의 **정확한 역**이다. 같은 ``R_BASE_FROM_OPTICAL`` 과
    ``CAMERA_POSITION`` 을 쓰므로 BEV 격자와 좌표계가 어긋나지 않는다
    (왕복 테스트로 고정했다).

    Returns:
        ``(x, y)`` 또는 광선이 지면과 만나지 않으면(지평선 위) ``None``.
    """
    direction_optical = np.array(
        [(u_px - bev.CX) / bev.FX, (v_px - bev.CY) / bev.FY, 1.0],
        dtype=np.float64,
    )
    direction_base = bev.R_BASE_FROM_OPTICAL @ direction_optical
    if direction_base[2] >= -1e-9:          # 아래로 향하지 않으면 지면과 안 만난다
        return None
    scale = -bev.CAMERA_POSITION[2] / direction_base[2]
    if scale <= 0.0:
        return None
    point = bev.CAMERA_POSITION + scale * direction_base
    return (float(point[0]), float(point[1]))


def extract_boundary_samples(road_mask, *, min_run_px: int = 10,
                             edge_margin_px: int = 1, row_step: int = 2,
                             x_min_m: float = None, x_max_m: float = None):
    """마스크 행마다 도로의 좌·우 끝을 지면 좌표로 뽑는다.

    Args:
        road_mask: **이미지 좌표계**의 road 이진 마스크 (0 이 아닌 값이 도로).
        min_run_px: 이보다 짧은 행은 잡음으로 본다.
        edge_margin_px: 이 폭 안에서 화면 좌우에 닿으면 그 쪽은 관측 실패로 친다.
        row_step: 행을 이 간격으로 훑는다. 경계는 매끈해서 촘촘히 볼 이유가 없다.
        x_min_m / x_max_m: 이 전방 구간만 쓴다. 기본은 BEV 와 같은 범위라
            경로와 격자가 같은 곳을 말하게 된다.
    """
    mask = np.asarray(road_mask)
    if mask.ndim != 2:
        raise ValueError(f"마스크는 2 차원이어야 한다: {mask.shape}")
    if x_min_m is None:
        x_min_m = bev.BEV_X_MIN
    if x_max_m is None:
        x_max_m = bev.BEV_X_MAX
    height, width = mask.shape

    left_points: List[bev.MetricPoint] = []
    right_points: List[bev.MetricPoint] = []
    left_clipped = right_clipped = rows = 0

    # 아래(가까운 곳)부터 훑는다.
    for row in range(height - 1, -1, -row_step):
        columns = np.flatnonzero(mask[row])
        if columns.size < min_run_px:
            continue
        first, last = int(columns[0]), int(columns[-1])
        # 화면 좌우 끝에 닿았는지는 **투영 전에** 판단한다 — 투영하면 그 정보가 사라진다.
        first_clipped = first <= edge_margin_px
        last_clipped = last >= width - 1 - edge_margin_px

        ground_left = pixel_to_ground(float(first), float(row))
        ground_right = pixel_to_ground(float(last), float(row))
        if ground_left is None or ground_right is None:
            continue
        if not (x_min_m <= ground_left[0] <= x_max_m):
            continue
        rows += 1
        # 이미지 왼쪽이 차량 +y 다.
        if first_clipped:
            left_clipped += 1
        else:
            left_points.append(bev.MetricPoint(ground_left[0], ground_left[1]))
        if last_clipped:
            right_clipped += 1
        else:
            right_points.append(bev.MetricPoint(ground_right[0], ground_right[1]))

    return {
        "left": BoundarySamples("left", left_points, rows, left_clipped),
        "right": BoundarySamples("right", right_points, rows, right_clipped),
    }


def build_lane_result(road_mask, *, min_points: int = 8,
                      min_span_m: float = 0.40, **extract_kwargs):
    """마스크에서 다섯 경로를 만든다. ``bev.build_white_lane_result`` 를 재사용한다.

    Args:
        min_points: 한쪽 경계를 쓰려면 이만큼의 행이 관측돼야 한다.
        min_span_m: 관측 점들이 전방으로 이만큼은 걸쳐야 한다.

    왜 "잘린 비율"이 아니라 "구간 길이"인가
    ---------------------------------------
    처음에는 창에 닿은 행의 비율로 걸렀다. 그런데 그건 신뢰도의 대리 지표일 뿐이다 —
    절반이 잘려도 남은 절반이 1 m 를 걸치면 그 피팅은 쓸 만하고, 반대로 하나도 안
    잘렸어도 5 cm 안에서만 관측됐으면 방향을 못 정한다. 실제로 잘림 기준으로 걸렀을 때
    **전방 0.45~0.58 m, 13 cm 짜리 중심선**이 통과했다. 판제가 그걸로 조향하면 안 된다.

    잘린 비율은 진단으로만 남긴다 — 원인을 좁히는 데는 여전히 쓸모가 있다.

    Returns:
        ``(bev.WhiteLaneResult, 진단 dict)``.
    """
    samples = extract_boundary_samples(road_mask, **extract_kwargs)
    boundaries = []
    detail = {}
    for side, sample in samples.items():
        clipped_ratio = sample.rows_clipped / max(sample.rows_seen, 1)
        span = (max(p.x for p in sample.points) - min(p.x for p in sample.points)
                if sample.points else 0.0)
        detail[f"{side}_points"] = len(sample.points)
        detail[f"{side}_span_m"] = round(span, 3)
        detail[f"{side}_clipped_ratio"] = round(clipped_ratio, 3)
        if len(sample.points) < min_points or span < min_span_m:
            # 사유는 **원인을 좁힐 수 있게** 고른다. 창에 가득 차서 점이 안 남은 것과
            # 마스크가 비어서 안 남은 것은 고칠 방법이 다르다.
            if clipped_ratio > 0.5 and len(sample.points) < min_points:
                reason = "clipped"
            elif len(sample.points) < min_points:
                reason = "too_few_points"
            else:
                reason = "span_too_short"
            detail[f"{side}_reason"] = reason
            continue
        line, trimmed = bev.fit_white_boundary(sample.points)
        if not line.valid or len(trimmed) < 2:
            detail[f"{side}_reason"] = "fit_failed"
            continue
        # bev.build_white_lane_result 가 기대하는 (side, line, points, color) 4-튜플.
        boundaries.append((side, line, trimmed, None))

    detail["rows_seen"] = samples["left"].rows_seen
    if not boundaries:
        return bev.empty_white_lane_result(), detail
    return bev.build_white_lane_result(boundaries), detail


# ── 다섯 선을 하나의 주행로 곡선에서 함께 만든다 ──────────────────

#: 도로 전체 폭 [m]. 좌우 외곽 경계 사이 거리다.
ROAD_WIDTH_M = 2.0 * bev.WHITE_ROAD_HALF_WIDTH_M

#: 각 선이 중심선에서 얼마나 떨어져 있나 (좌측 +).
LANE_OFFSETS_M = {
    "left": +bev.WHITE_ROAD_HALF_WIDTH_M,
    "line1": +bev.WHITE_ROAD_QUARTER_WIDTH_M,
    "center": 0.0,
    "line2": -bev.WHITE_ROAD_QUARTER_WIDTH_M,
    "right": -bev.WHITE_ROAD_HALF_WIDTH_M,
}


def fit_corridor_centre(observations, *, degree=3, min_points=8, min_span_m=0.40,
                        trim_sigma=2.5):
    """관측들을 **하나의 중심선 곡선**으로 합친다.

    ``observations`` 는 ``(점열, 중심선으로부터의 오프셋)`` 목록이다. 왼쪽 경계는
    중심선보다 ``+0.35 m``, 오른쪽은 ``-0.35 m``, 노란 중앙선은 ``0`` 이다. 각
    관측에서 오프셋을 빼면 **전부 같은 중심선의 표본**이 되므로 한 번에 맞출 수 있다.

    왜 이렇게 하나
    --------------
    전에는 선마다 따로 만들었다. 그래서:

    * 왼쪽 경계가 화면 밖이면 ``left`` 도 ``line1`` 도 통째로 사라졌다.
      한쪽만 봐도 폭 0.7 m 로 반대쪽을 알 수 있는데도 그랬다.
    * 선마다 **자기 소스가 관측된 구간만** 그려져 길이가 제각각이었다
      (실측 paths_002: 오른쪽은 0.35~1.75 m, 왼쪽은 1.0~1.75 m).
    * 끝점 두 개를 잇는 직선이라 코너에서 도로를 벗어났다.

    하나의 곡선으로 합치면 셋이 동시에 풀린다 — 어느 소스든 하나만 있어도 다섯이
    다 나오고, 같은 구간에 걸치며, 차수 2 로 곡률을 담는다.

    Returns:
        ``(계수, (x_min, x_max), 진단)``. 못 맞추면 ``(None, None, 진단)``.
    """
    xs, ys, sources = [], [], []
    for points, offset, name in observations:
        for point in points or ():
            xs.append(float(point.x))
            ys.append(float(point.y) - float(offset))
            sources.append(name)
    detail = {"samples": len(xs), "sources": sorted(set(sources))}
    if len(xs) < min_points:
        detail["reason"] = "too_few_points"
        return None, None, detail

    x = np.asarray(xs, dtype=np.float64)
    y = np.asarray(ys, dtype=np.float64)
    span = float(x.max() - x.min())
    detail["span_m"] = round(span, 3)
    if span < min_span_m:
        detail["reason"] = "span_too_short"
        return None, None, detail

    # 표본과 구간이 받쳐 주는 만큼만 차수를 쓴다. 모자라면 한 단계씩 내려간다.
    #
    # 2026-08-26 실측 (관측 30 점, 잡음 5 mm, 관측 구간 안에서의 오차):
    #
    #     경로          차수 1    차수 2    차수 3    차수 4
    #     직선           2.1 mm   2.5 mm   2.0 mm   1.4 mm
    #     완만한 곡선    29.8      1.3      0.9      0.6
    #     급한 코너     100.5      0.7      0.6      1.1
    #     S 자          160.9     55.2      1.3      1.2
    #
    # **1 차는 코너에서 10 cm 씩 벗어난다.** 2 차는 단순 코너까지는 좋지만 S 자에서
    # 55 mm 로 무너진다. 3 차가 전부를 담고, 4 차는 급한 코너에서 오히려 나빠진다
    # (잡음을 따라간다). 연산량 차이는 43 -> 54 us 로 무시할 수준이다.
    #
    # 외삽은 고차일수록 위험하다 (2.5 m 로 밀어냈을 때 2 차 13 mm / 3 차 33 mm /
    # 4 차 61 mm). 우리는 **관측 구간 안에서만** 평가하므로 3 차가 안전하다.
    order = 1
    for candidate in range(1, int(degree) + 1):
        if span >= 0.35 * candidate and len(x) >= 3 * (candidate + 1):
            order = candidate
    try:
        coefficients = np.polyfit(x, y, order)
        # 마스크 가장자리에는 잡음이 섞인다. 잔차가 큰 표본을 한 번 걷어내고 다시 맞춘다.
        residual = y - np.polyval(coefficients, x)
        sigma = float(np.std(residual))
        if sigma > 1e-6:
            keep = np.abs(residual) <= trim_sigma * sigma
            if keep.sum() >= min_points and keep.sum() < len(x):
                coefficients = np.polyfit(x[keep], y[keep], order)
                detail["trimmed"] = int(len(x) - keep.sum())
    except (np.linalg.LinAlgError, ValueError):
        detail["reason"] = "fit_failed"
        return None, None, detail

    detail["order"] = int(order)
    detail["rms_m"] = round(float(np.sqrt(np.mean(
        (y - np.polyval(coefficients, x)) ** 2))), 4)
    return coefficients, (float(x.min()), float(x.max())), detail


def _path_from_curve(coefficients, x_range, offset_m, samples=12):
    """중심선 곡선에서 오프셋만큼 옆으로 민 경로를 만든다. **가까운 순**이다."""
    x_min, x_max = x_range
    xs = np.linspace(x_min, x_max, samples)
    points = [bev.MetricPoint(float(px), float(np.polyval(coefficients, px)) + offset_m)
              for px in xs]
    heading = math.atan2(points[-1].y - points[0].y, points[-1].x - points[0].x)
    return bev.WhitePathResult(True, points, bev.normalize_angle(heading))


def extract_centroid_samples(road_mask, *, min_run_px=10, row_step=4,
                             x_min_m=None, x_max_m=None):
    """행마다 도로 화소의 **무게중심**을 지면 좌표로.

    경계도 노란선도 못 믿을 때 마지막으로 남는 신호다. 차선을 말해 주지는 못하지만
    **도로가 어느 쪽에 있는지**는 말해 준다 — 그걸 따라가면 적어도 고개는 돌린다.
    아무것도 안 내보내면 판제는 직전 값을 붙들고 그대로 이탈한다.
    """
    mask = np.asarray(road_mask)
    if x_min_m is None:
        x_min_m = bev.BEV_X_MIN
    if x_max_m is None:
        x_max_m = bev.BEV_X_MAX
    points = []
    for row in range(mask.shape[0] - 1, -1, -row_step):
        columns = np.flatnonzero(mask[row])
        if columns.size < min_run_px:
            continue
        ground = pixel_to_ground(float(columns.mean()), float(row))
        if ground is None or not (x_min_m <= ground[0] <= x_max_m):
            continue
        points.append(bev.MetricPoint(ground[0], ground[1]))
    return points


def build_lane_result_from_corridor(road_mask, centre_points=None, **kwargs):
    """마스크 경계와 노란 중앙선을 **함께** 써서 다섯 선을 만든다.

    어느 하나만 관측돼도 다섯이 모두 나온다 — 도로 폭 0.7 m 가 나머지를 정한다.
    다섯은 같은 곡선의 평행 이동이라 **길이와 곡률이 서로 어긋나지 않는다.**
    """
    extract_keys = {"min_run_px", "edge_margin_px", "row_step", "x_min_m", "x_max_m"}
    samples = extract_boundary_samples(
        road_mask, **{k: v for k, v in kwargs.items() if k in extract_keys})
    observations = [
        (samples["left"].points, LANE_OFFSETS_M["left"], "left"),
        (samples["right"].points, LANE_OFFSETS_M["right"], "right"),
        (centre_points, 0.0, "yellow"),
    ]
    fit_keys = {"degree", "min_points", "min_span_m", "trim_sigma"}
    fit_kwargs = {k: v for k, v in kwargs.items() if k in fit_keys}
    coefficients, x_range, detail = fit_corridor_centre(observations, **fit_kwargs)

    if coefficients is None:
        # **끊기게 두지 않는다.** 경계도 노란선도 없으면 도로 화소의 무게중심을
        # 따른다. 차로를 말해 주지는 못하지만 도로가 어느 쪽인지는 말해 주므로,
        # 적어도 고개를 돌려 이탈을 늦춘다. 판제가 알 수 있게 degraded 로 표시한다.
        centroid = extract_centroid_samples(
            road_mask, **{k: v for k, v in kwargs.items()
                          if k in {"min_run_px", "row_step", "x_min_m", "x_max_m"}})
        # 마지막 수단이므로 **구간 기준을 낮춘다.** 짧게라도 도로가 어느 쪽인지
        # 아는 것이, 아무것도 못 내보내 판제가 직전 값을 붙들고 이탈하는 것보다 낫다.
        fallback_kwargs = dict(fit_kwargs)
        fallback_kwargs.setdefault("min_span_m", 0.20)
        fallback_coefficients, fallback_range, fallback_detail = fit_corridor_centre(
            [(centroid, 0.0, "centroid")], **fallback_kwargs)
        if fallback_coefficients is not None:
            detail = dict(fallback_detail)
            detail["degraded"] = "centroid"
            coefficients, x_range = fallback_coefficients, fallback_range
        else:
            detail["centroid_points"] = len(centroid)

    detail["left_points"] = len(samples["left"].points)
    detail["right_points"] = len(samples["right"].points)
    detail["centre_points"] = len(centre_points or ())
    detail["left_clipped_ratio"] = round(
        samples["left"].rows_clipped / max(samples["left"].rows_seen, 1), 3)
    detail["rows_seen"] = samples["left"].rows_seen

    if coefficients is None:
        return bev.empty_white_lane_result(), detail
    # 안정화기가 이 곡선을 직접 손봐야 하므로 계수와 구간을 밖으로 내보낸다.
    # 다섯 경로는 전부 이 하나에서 나오므로, 곡선을 고치면 다섯이 함께 고쳐진다.
    detail["coefficients"] = [float(c) for c in coefficients]
    detail["x_range"] = [float(x_range[0]), float(x_range[1])]
    return build_paths_from_curve(coefficients, x_range), detail


def build_paths_from_curve(coefficients, x_range):
    """중심선 곡선 하나에서 다섯 경로를 만든다. 다섯은 같은 곡선의 평행 이동이다."""
    paths = {name: _path_from_curve(coefficients, x_range, offset)
             for name, offset in LANE_OFFSETS_M.items()}
    return bev.WhiteLaneResult(**paths)


# ── 실차용 3선: source-balanced constrained parametric curve ───────────────

THREE_LINE_HALF_WIDTH_M = 0.35
THREE_LINE_MAX_X_M = 1.30
THREE_LINE_MAX_Y_M = 1.20
THREE_LINE_MIN_SOURCE_SPAN_M = 0.22
THREE_LINE_YELLOW_AGREEMENT_M = 0.12
THREE_LINE_HUBER_M = 0.06
THREE_LINE_START_TANGENT_SPAN_M = 0.30


def _xy(points):
    """Convert MetricPoint-like input to a finite Nx2 array."""

    values = np.asarray(
        [(float(point.x), float(point.y)) for point in (points or ())],
        dtype=np.float64,
    )
    if values.size == 0:
        return np.empty((0, 2), dtype=np.float64)
    return values[np.all(np.isfinite(values), axis=1)]


def _clean_ordered_polyline(points, *, nearest_neighbour=False):
    """Keep one near-to-far continuous branch and suppress pixel-edge jitter."""

    values = _xy(points)
    values = values[
        (values[:, 0] >= 0.05) & (values[:, 0] <= 2.10) &
        (np.abs(values[:, 1]) <= THREE_LINE_MAX_Y_M)
    ]
    if len(values) < 2:
        return values

    if nearest_neighbour:
        # Yellow dashes are independent components.  X sorting alone joins the
        # two legs of a square corner; a short nearest-neighbour chain does not.
        remaining = list(range(len(values)))
        first = min(remaining, key=lambda index: float(np.linalg.norm(values[index])))
        order = [first]
        remaining.remove(first)
        while remaining:
            current = values[order[-1]]
            candidates = sorted(
                remaining, key=lambda index: float(np.linalg.norm(values[index] - current))
            )
            selected = None
            for index in candidates:
                step = float(np.linalg.norm(values[index] - current))
                radial_backtrack = (
                    float(np.linalg.norm(current)) - float(np.linalg.norm(values[index]))
                )
                if step <= 0.45 and radial_backtrack <= 0.08:
                    selected = index
                    break
            if selected is None:
                break
            order.append(selected)
            remaining.remove(selected)
        values = values[order]
    elif np.linalg.norm(values[0]) > np.linalg.norm(values[-1]):
        values = values[::-1]

    # Remove duplicate projected rows and split at a physically impossible jump.
    kept = [values[0]]
    for point in values[1:]:
        step = float(np.linalg.norm(point - kept[-1]))
        if step < 0.004:
            continue
        if step > 0.35:
            break
        kept.append(point)
    values = np.asarray(kept, dtype=np.float64)
    if len(values) >= 5:
        filtered = values.copy()
        for axis in range(2):
            padded = np.pad(values[:, axis], (2, 2), mode="edge")
            filtered[:, axis] = np.asarray([
                np.median(padded[index:index + 5]) for index in range(len(values))
            ])
        values = filtered
    return values


def _boundary_to_centre(points, side, half_width_m):
    """Move an observed outer edge inward along its local normal.

    This is deliberately not ``y +/- 0.35``.  At a diagonal or square corner
    the half-width correction must rotate with the local road heading.
    """

    boundary = _clean_ordered_polyline(points)
    if len(boundary) < 3:
        return np.empty((0, 2), dtype=np.float64)
    centred = np.empty_like(boundary)
    for index, point in enumerate(boundary):
        before = boundary[max(0, index - 3)]
        after = boundary[min(len(boundary) - 1, index + 3)]
        tangent = after - before
        norm = float(np.linalg.norm(tangent))
        if norm <= 1.0e-8:
            return np.empty((0, 2), dtype=np.float64)
        tangent /= norm
        normal_left = np.asarray((-tangent[1], tangent[0]))
        centred[index] = (
            point - half_width_m * normal_left
            if side == "left"
            else point + half_width_m * normal_left
        )
    return centred


def _source_samples(points, count=12):
    """Resample one source so dense semantic pixels cannot outvote yellow."""

    values = np.asarray(points, dtype=np.float64)
    if len(values) < 2:
        return np.empty((0, 2)), np.empty((0,))
    segment = np.linalg.norm(np.diff(values, axis=0), axis=1)
    keep = np.r_[True, segment > 1.0e-5]
    values = values[keep]
    if len(values) < 2:
        return np.empty((0, 2)), np.empty((0,))
    progress = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(values, axis=0), axis=1))]
    # The curve starts at the vehicle.  Account for the unobserved distance to
    # the first road sample instead of pretending every source starts at s=0.
    progress += float(np.linalg.norm(values[0]))
    if progress[-1] - progress[0] < THREE_LINE_MIN_SOURCE_SPAN_M:
        return np.empty((0, 2)), np.empty((0,))
    targets = np.linspace(progress[0], progress[-1], min(count, max(4, len(values))))
    sampled = np.column_stack((
        np.interp(targets, progress, values[:, 0]),
        np.interp(targets, progress, values[:, 1]),
    ))
    return sampled, targets


def _observed_start_pose(prepared):
    """Estimate the track pose nearest the vehicle without snapping it to ego.

    Every prepared source already represents the *track centre*: outer road
    boundaries have been shifted inward by the nominal half width, while a
    gated yellow source is a direct centre observation.  For each source we fit
    a short near-field tangent and project the vehicle origin onto that line.
    The coordinate-wise median of those projections preserves a real lateral
    offset while preventing one ragged mask edge from owning the result.

    The returned point is the nearest point on the observed track extension,
    not the vehicle origin.  This distinction is essential: perception reports
    where the track is; the downstream 21-point path conditioner is responsible
    for joining the current vehicle pose to it.
    """

    poses = []
    for _name, sampled, _old_progress in prepared:
        if len(sampled) < 2:
            continue
        cumulative = np.r_[
            0.0, np.cumsum(np.linalg.norm(np.diff(sampled, axis=0), axis=1))
        ]
        usable = np.flatnonzero(cumulative <= THREE_LINE_START_TANGENT_SPAN_M)
        end = max(1, int(usable[-1]) if len(usable) else 1)
        local = sampled[:end + 1]
        direction = local[-1] - local[0]
        norm = float(np.linalg.norm(direction))
        if norm <= 1.0e-8:
            continue
        tangent = direction / norm
        # The ordered source runs near-to-far, so its chord fixes the sign.
        if float(np.dot(tangent, sampled[-1] - sampled[0])) < 0.0:
            tangent = -tangent
        mean = np.mean(local, axis=0)
        closest = mean - float(np.dot(mean, tangent)) * tangent
        poses.append((closest, tangent))

    if not poses:
        return None

    reference = poses[0][1]
    aligned_tangents = [
        tangent if float(np.dot(tangent, reference)) >= 0.0 else -tangent
        for _closest, tangent in poses
    ]
    tangent = np.sum(aligned_tangents, axis=0)
    tangent_norm = float(np.linalg.norm(tangent))
    if tangent_norm <= 1.0e-8:
        return None
    tangent /= tangent_norm

    closest = np.median(
        np.asarray([point for point, _tangent in poses], dtype=np.float64), axis=0
    )
    # Re-project the robust point onto the normal plane of the robust tangent.
    # This removes a small along-track discrepancy between sources without
    # deleting the observed lateral offset.
    closest = closest - float(np.dot(closest, tangent)) * tangent
    if not np.all(np.isfinite(closest)) or not np.all(np.isfinite(tangent)):
        return None
    return closest, tangent


def _fit_constrained_bezier(sources, *, horizon_m=None):
    """IRLS fit of a parametric cubic with an observed track start pose.

    The curve remains parametric, so a near-vertical square corner cannot make
    ``y=f(x)`` flip.  Unlike the old implementation, P0/P1 come from observed
    road edges/yellow rather than the vehicle pose.  Each source has total
    weight one, so hundreds of boundary pixels do not swamp a few trustworthy
    yellow dash centroids.
    """

    prepared = []
    for name, points in sources:
        sampled, progress = _source_samples(points)
        if len(sampled):
            prepared.append((name, sampled, progress))
    if not prepared:
        return None, {"reason": "no_continuous_source"}
    start_pose = _observed_start_pose(prepared)
    if start_pose is None:
        return None, {"reason": "no_start_pose"}
    p0, start_tangent = start_pose

    prepared_with_progress = []
    for name, sampled, _old_progress in prepared:
        along_to_first = max(
            0.0, float(np.dot(sampled[0] - p0, start_tangent))
        )
        progress = np.r_[
            along_to_first,
            along_to_first + np.cumsum(
                np.linalg.norm(np.diff(sampled, axis=0), axis=1)
            ),
        ]
        prepared_with_progress.append((name, sampled, progress))
    prepared = prepared_with_progress
    if horizon_m is None:
        horizon_m = min(
            THREE_LINE_MAX_X_M,
            max(float(progress[-1]) for _name, _sampled, progress in prepared),
        )
    if horizon_m < 0.55:
        return None, {"reason": "span_too_short", "horizon_m": round(horizon_m, 3)}

    observations = []
    parameters = []
    base_weights = []
    source_names = []
    for name, sampled, progress in prepared:
        usable = progress <= horizon_m + 0.08
        sampled, progress = sampled[usable], progress[usable]
        if len(sampled) < 2:
            continue
        observations.append(sampled)
        parameters.append(np.clip(progress / horizon_m, 0.0, 1.0))
        base_weights.append(np.full(len(sampled), 1.0 / len(sampled)))
        source_names.append(name)
    if not observations:
        return None, {"reason": "no_samples_in_horizon"}

    measured = np.vstack(observations)
    t = np.concatenate(parameters)
    weights = np.concatenate(base_weights)
    p1 = p0 + 0.20 * start_tangent
    a = np.column_stack((3.0 * (1.0 - t) * t * t, t ** 3))
    fixed = ((1.0 - t) ** 3)[:, None] * p0 + (
        3.0 * (1.0 - t) ** 2 * t
    )[:, None] * p1
    target = measured - fixed
    controls = np.asarray(
        (p0 + 0.55 * start_tangent, p0 + horizon_m * start_tangent),
        dtype=np.float64,
    )
    for _iteration in range(5):
        root_weight = np.sqrt(np.maximum(weights, 1.0e-9))
        aw = a * root_weight[:, None]
        bw = target * root_weight[:, None]
        # Small straight-ahead prior makes two-dash frames deterministic without
        # preventing a well-observed corner from rotating P2/P3.
        regularisation = 0.01
        lhs = aw.T @ aw + regularisation * np.eye(2)
        rhs = aw.T @ bw + regularisation * controls
        controls = np.linalg.solve(lhs, rhs)
        predicted = fixed + a @ controls
        residual = np.linalg.norm(measured - predicted, axis=1)
        huber = np.minimum(1.0, THREE_LINE_HUBER_M / np.maximum(residual, 1.0e-9))
        weights = np.concatenate(base_weights) * huber

    control = np.vstack((p0, p1, controls))
    dense_t = np.linspace(0.0, 1.0, 101)
    omt = 1.0 - dense_t
    curve = (
        omt[:, None] ** 3 * control[0]
        + 3.0 * omt[:, None] ** 2 * dense_t[:, None] * control[1]
        + 3.0 * omt[:, None] * dense_t[:, None] ** 2 * control[2]
        + dense_t[:, None] ** 3 * control[3]
    )
    radial = np.linalg.norm(curve, axis=1)
    tangent = np.diff(curve, axis=0)
    headings = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
    if (
        not np.all(np.isfinite(curve))
        or radial[-1] < 0.45
        # Radial distance is *not* required to be monotonic: after the apex of
        # a square corner the real centreline can get closer to the vehicle.
        # Reject only a loop/near reversal, while retaining a legitimate 90°.
        or float(np.ptp(headings)) > math.radians(145.0)
        or np.max(np.abs(curve[:, 1])) > THREE_LINE_MAX_Y_M
    ):
        return None, {"reason": "implausible_curve", "sources": source_names}
    rms = float(np.sqrt(np.mean(np.sum((measured - predicted) ** 2, axis=1))))
    return curve, {
        "sources": source_names,
        "samples": int(len(measured)),
        "horizon_m": round(float(horizon_m), 3),
        "rms_m": round(rms, 4),
        "start_point": [float(p0[0]), float(p0[1])],
        "start_heading_rad": float(math.atan2(start_tangent[1], start_tangent[0])),
        "control_points": control.tolist(),
    }


def _distance_to_curve(points, curve):
    values = np.asarray(points, dtype=np.float64)
    if len(values) == 0 or curve is None:
        return np.empty((0,), dtype=np.float64)
    delta = values[:, None, :] - curve[None, :, :]
    return np.sqrt(np.min(np.sum(delta * delta, axis=2), axis=1))


def _corridor_points_from_curve(curve, distances, half_width_m):
    progress = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(curve, axis=0), axis=1))]
    output = []
    for distance in distances:
        if distance > progress[-1] + 1.0e-6:
            continue
        x = float(np.interp(distance, progress, curve[:, 0]))
        y = float(np.interp(distance, progress, curve[:, 1]))
        output.append(CorridorPoint(x, y, half_width_m, half_width_m))
    return output


def build_three_line_corridor(
    road_mask,
    yellow_components=None,
    *,
    lane_width_m=0.70,
    cv_fallback=False,
    distances=CORRIDOR_SAMPLE_DISTANCES_M,
):
    """Build one shared centre curve from road edges and gated yellow dashes.

    The returned six points are the sole fitted curve.  Left/right paths are
    derived later from its local normals; line1/line2 are intentionally absent.
    """

    half_width = 0.5 * float(lane_width_m)
    if not 0.40 <= lane_width_m <= 1.0:
        raise ValueError("lane_width_m must be in [0.40, 1.0]")
    samples = extract_boundary_samples(
        road_mask, x_min_m=0.15, x_max_m=THREE_LINE_MAX_X_M
    )
    sources = []
    for side in ("left", "right"):
        centred = _boundary_to_centre(samples[side].points, side, half_width)
        sampled, _progress = _source_samples(centred)
        if len(sampled):
            sources.append((side, centred))

    semantic_curve, semantic_detail = _fit_constrained_bezier(sources)
    yellow = _clean_ordered_polyline(yellow_components, nearest_neighbour=True)
    yellow_sampled, _yellow_progress = _source_samples(yellow)
    yellow_accepted = False
    yellow_distance = None
    if len(yellow_sampled):
        if semantic_curve is not None:
            distances_to_semantic = _distance_to_curve(yellow_sampled, semantic_curve)
            yellow_distance = float(np.median(distances_to_semantic))
            yellow_accepted = yellow_distance <= THREE_LINE_YELLOW_AGREEMENT_M
        else:
            heading = math.atan2(
                yellow_sampled[-1, 1] - yellow_sampled[0, 1],
                yellow_sampled[-1, 0] - yellow_sampled[0, 0],
            )
            # A square corner legitimately approaches 90 degrees.  Require at
            # least three independent dash components before allowing that
            # topology without semantic edges; the actual failure case had one
            # nearby dash and therefore cannot pass this gate.
            yellow_accepted = (
                len(yellow) >= 3 and abs(heading) <= math.radians(100.0)
            )
        if yellow_accepted:
            sources.append(("yellow", yellow))

    curve, detail = _fit_constrained_bezier(sources)
    if curve is None and semantic_curve is not None and yellow_accepted:
        # Yellow first passed the distance gate but can still make the joint
        # curve loop when two corner legs are ambiguously ordered.  Semantic
        # edges were already independently plausible, so degrade to them
        # instead of dropping the whole frame.
        curve = semantic_curve
        detail = dict(semantic_detail)
        detail["yellow_rejected_after_fit"] = True
        yellow_accepted = False
        sources = [item for item in sources if item[0] != "yellow"]
    if curve is None:
        detail = dict(detail)
        detail.update({
            "left_points": len(samples["left"].points),
            "right_points": len(samples["right"].points),
            "yellow_points": len(yellow),
            "yellow_accepted": yellow_accepted,
        })
        return RoadCorridorResult(False, (), 0.0, 0, False, (0.0, 0.0)), detail

    points = _corridor_points_from_curve(curve, distances, half_width)
    if len(points) < 4 and len(yellow) >= 3:
        # One visible outer edge can end at the apex of a square corner.  Its
        # normal-offset centre then has less than 0.7m arc length even though
        # several independent yellow dashes clearly continue around the turn.
        # Use the component chain only as a low-confidence degraded path; a
        # one/two-dash transverse hallucination cannot enter this branch.
        yellow_curve, yellow_detail = _fit_constrained_bezier([("yellow", yellow)])
        yellow_points = (
            _corridor_points_from_curve(yellow_curve, distances, half_width)
            if yellow_curve is not None else []
        )
        if len(yellow_points) >= 4:
            curve, points = yellow_curve, yellow_points
            detail = dict(yellow_detail)
            detail["degraded"] = "yellow_components"
            detail["semantic_curve_too_short"] = True
            yellow_accepted = True
            sources = [("yellow", yellow)]
    valid = len(points) >= 4
    road_source_count = sum(name in {"left", "right"} for name, _points in sources)
    flags = SOURCE_ROAD if road_source_count else 0
    if yellow_accepted:
        flags |= SOURCE_YELLOW
    if cv_fallback:
        flags |= SOURCE_CV_FALLBACK
    coverage = len(points) / max(len(distances), 1)
    source_quality = {0: 0.0, 1: 0.58, 2: 0.82}.get(road_source_count, 0.82)
    if yellow_accepted:
        source_quality = min(1.0, source_quality + 0.12)
    fit_quality = max(0.25, 1.0 - float(detail.get("rms_m", 0.0)) / 0.18)
    confidence = coverage * source_quality * fit_quality
    if cv_fallback:
        confidence *= 0.8
    xy = np.asarray([(point.x, point.y) for point in points], dtype=np.float64)
    closeness = np.maximum(1.30 - xy[:, 0], 0.05) ** 2
    surface_target = tuple(np.average(xy, axis=0, weights=closeness)) if len(xy) else (0.0, 0.0)
    detail = dict(detail)
    detail.update({
        "left_points": len(samples["left"].points),
        "right_points": len(samples["right"].points),
        "yellow_points": len(yellow),
        "yellow_accepted": yellow_accepted,
        "yellow_median_error_m": None if yellow_distance is None else round(yellow_distance, 3),
        "semantic_fit": semantic_detail,
        "three_line_mode": True,
    })
    return RoadCorridorResult(
        valid,
        tuple(points),
        float(np.clip(confidence, 0.0, 1.0)),
        flags,
        bool(points),
        (float(surface_target[0]), float(surface_target[1])),
    ), detail


def _corridor_normals(corridor):
    """Centre points and their local left normals, shared by both mappings."""

    centre_xy = np.asarray([(point.x, point.y) for point in corridor.points], np.float64)
    normals = []
    for index in range(len(centre_xy)):
        before = centre_xy[max(0, index - 1)]
        after = centre_xy[min(len(centre_xy) - 1, index + 1)]
        tangent = after - before
        tangent = tangent / max(float(np.linalg.norm(tangent)), 1.0e-9)
        normals.append(np.asarray((-tangent[1], tangent[0])))
    heading = math.atan2(
        centre_xy[min(2, len(centre_xy) - 1), 1] - centre_xy[0, 1],
        centre_xy[min(2, len(centre_xy) - 1), 0] - centre_xy[0, 0],
    )
    return centre_xy, normals, bev.normalize_angle(heading)


def corridor_to_track_paths(corridor, frame_sequence):
    """Build the five canonical track roles from one corridor curve.

    Normal planning selects track_center or one of the two lane centres. The
    outer paths are track boundaries used as the vehicle envelope, not ordinary
    tracking candidates. All five are derived from the same local normals.

    The offsets use ``left_clearance_m`` / ``right_clearance_m`` per point, not a
    fixed quarter of a nominal width. This keeps both lane centres inside the
    measured boundaries when the road is asymmetric around the vehicle.

    Every path here is a rigid offset of one curve, so none of them can jump
    independently of the others.  That is the whole point: the old five fits
    moved separately, and planning could select a rung that disagreed with the
    boundaries it was checked against.
    """

    if not corridor.valid or len(corridor.points) < 2:
        return bev.LaneResult(
            False, int(frame_sequence), [], False, None, None,
            float(corridor.confidence), 0, 0,
        ), bev.empty_track_path_set()

    centre_xy, normals, heading = _corridor_normals(corridor)
    left_boundary = []
    left_lane_center = []
    track_center = []
    right_lane_center = []
    right_boundary = []
    for index, (xy_value, point) in enumerate(zip(centre_xy, corridor.points)):
        normal = normals[index]
        left_boundary.append(
            bev.MetricPoint(*(xy_value + point.left_clearance_m * normal)))
        right_boundary.append(
            bev.MetricPoint(*(xy_value - point.right_clearance_m * normal)))
        track_center.append(bev.MetricPoint(*xy_value))
        left_lane_center.append(
            bev.MetricPoint(*(xy_value + 0.5 * point.left_clearance_m * normal)))
        right_lane_center.append(
            bev.MetricPoint(*(xy_value - 0.5 * point.right_clearance_m * normal)))

    lane = bev.LaneResult(
        True, int(frame_sequence), list(track_center), False, None, heading,
        float(corridor.confidence), len(track_center), len(track_center),
    )
    boundary = bev.TrackPathSet(
        left_track_boundary=bev.WhitePathResult(True, left_boundary, heading),
        left_lane_center=bev.WhitePathResult(True, left_lane_center, heading),
        track_center=bev.WhitePathResult(True, list(track_center), heading),
        right_lane_center=bev.WhitePathResult(True, right_lane_center, heading),
        right_track_boundary=bev.WhitePathResult(True, right_boundary, heading),
    )
    return lane, boundary


def corridor_to_five_lines(corridor, frame_sequence):
    """Compatibility adapter for offline tools that still expect legacy names."""

    lane, paths = corridor_to_track_paths(corridor, frame_sequence)
    return lane, bev.WhiteLaneResult(
        paths.left_track_boundary,
        paths.right_track_boundary,
        paths.track_center,
        paths.left_lane_center,
        paths.right_lane_center,
    )


def corridor_to_three_lines(corridor, frame_sequence):
    """Map one shared corridor to exactly centre + left/right planning paths."""

    empty = bev.empty_white_path_result()
    if not corridor.valid or len(corridor.points) < 2:
        lane = bev.LaneResult(
            False, int(frame_sequence), [], False, None, None,
            float(corridor.confidence), 0, 0,
        )
        return lane, bev.WhiteLaneResult(empty, empty, empty, empty, empty)

    centre_xy = np.asarray([(point.x, point.y) for point in corridor.points], np.float64)
    left = []
    right = []
    for index, (xy_value, point) in enumerate(zip(centre_xy, corridor.points)):
        before = centre_xy[max(0, index - 1)]
        after = centre_xy[min(len(centre_xy) - 1, index + 1)]
        tangent = after - before
        tangent /= max(float(np.linalg.norm(tangent)), 1.0e-9)
        normal = np.asarray((-tangent[1], tangent[0]))
        left_xy = xy_value + point.left_clearance_m * normal
        right_xy = xy_value - point.right_clearance_m * normal
        left.append(bev.MetricPoint(float(left_xy[0]), float(left_xy[1])))
        right.append(bev.MetricPoint(float(right_xy[0]), float(right_xy[1])))
    centre = [bev.MetricPoint(float(x), float(y)) for x, y in centre_xy]
    heading = math.atan2(
        centre_xy[min(2, len(centre_xy) - 1), 1] - centre_xy[0, 1],
        centre_xy[min(2, len(centre_xy) - 1), 0] - centre_xy[0, 0],
    )
    lane = bev.LaneResult(
        True, int(frame_sequence), centre, False, None, bev.normalize_angle(heading),
        float(corridor.confidence), len(centre), len(centre),
    )
    boundary = bev.WhiteLaneResult(
        bev.WhitePathResult(True, left, bev.normalize_angle(heading)),
        bev.WhitePathResult(True, right, bev.normalize_angle(heading)),
        empty,
        empty,
        empty,
    )
    return lane, boundary
