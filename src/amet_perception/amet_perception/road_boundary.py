"""시맨틱 road 마스크에서 좌·우 외곽 경계를 뽑는다.

왜 필요한가
-----------
``PlanningLaneResult`` 에는 다섯 경로가 이미 있고 판제도 이미 소비한다
(`white_center` -> `line1`/`line2` -> `white_left`/`white_right`, 그리고 외곽 경계로
후보 경로의 포함 여부 검사). 그런데 ``road_sem_node`` 는 그 필드를 채우지 않아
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
