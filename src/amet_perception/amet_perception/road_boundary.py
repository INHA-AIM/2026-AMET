"""시맨틱 road 마스크의 BEV 에서 좌·우 외곽 경계를 뽑는다.

왜 필요한가
-----------
``PlanningLaneResult`` 에는 다섯 경로가 이미 있고 판제도 이미 소비한다
(`white_center` -> `line1`/`line2` -> `white_left`/`white_right`, 그리고 외곽 경계로
후보 경로의 포함 여부 검사). 그런데 ``road_sem_node`` 는 그 필드를 채우지 않아
**학습 모델의 강점이 판제 격자에만 들어가고 경로 선택에는 전혀 쓰이지 않았다.**

여기서 마스크의 행별 좌·우 끝을 뽑아 경계 점열로 만들면, 그 뒤(안쪽으로 0.35/0.175
밀어 중심선 만들기, 좌우 짝 검사, 품질 평가, 메시지 채우기)는 ``bev.py`` 의 기존
유도 코드를 **그대로 재사용**한다. 새 토픽도, 판제 변경도 없다.

강건성에서 가장 조심할 것
-------------------------
**BEV 창 가장자리를 경계로 착각하면 안 된다.** BEV 는 좌우 ±0.5 m 뿐이라 도로가 그보다
넓게 보이는 구간에서는 마스크가 창 끝까지 차고, 그 끝은 *도로의 끝*이 아니라 *시야의
끝*이다. 그걸 경계로 넘기면 판제가 있지도 않은 벽을 피하려 든다. 그래서 창에 닿은
행은 그 쪽 경계를 **관측하지 못한 것으로 버린다.**
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

import numpy as np

from amet_perception.opencv import bev


@dataclass(frozen=True)
class BoundarySamples:
    """한쪽 경계에서 관측된 점열과, 왜 그만큼만 관측됐는지."""

    side: str
    points: List["bev.MetricPoint"]
    rows_seen: int
    rows_clipped: int          # BEV 창에 닿아 버린 행 수


def _row_to_x(row: int) -> float:
    """BEV 행 -> 전방 거리 [m]. ``metric_to_bev_pixel`` 의 역이다."""
    return bev.BEV_X_MAX - (row + 0.5) * bev.BEV_RESOLUTION


def _col_to_y(col: int) -> float:
    """BEV 열 -> 좌측 거리 [m]. 왼쪽이 +y 다."""
    return bev.BEV_Y_MAX - (col + 0.5) * bev.BEV_RESOLUTION


def extract_boundary_samples(drivable_bev, *, min_run_px: int = 8,
                             edge_margin_px: int = 1):
    """행마다 주행 가능 구간의 좌·우 끝을 뽑는다.

    Args:
        drivable_bev: BEV 이진 마스크 (0 이 아닌 값이 주행 가능).
        min_run_px: 이보다 짧은 행은 잡음으로 본다.
        edge_margin_px: 이 폭 안에서 창에 닿으면 그 쪽은 관측 실패로 친다.

    Returns:
        ``{"left": BoundarySamples, "right": BoundarySamples}``.
    """
    mask = np.asarray(drivable_bev)
    if mask.ndim != 2:
        raise ValueError(f"BEV 마스크는 2 차원이어야 한다: {mask.shape}")
    height, width = mask.shape

    left_points: List[bev.MetricPoint] = []
    right_points: List[bev.MetricPoint] = []
    left_clipped = right_clipped = rows = 0

    for row in range(height):
        columns = np.flatnonzero(mask[row])
        if columns.size < min_run_px:
            continue
        rows += 1
        first, last = int(columns[0]), int(columns[-1])
        x = _row_to_x(row)
        # 열이 작을수록 +y(왼쪽)다. 따라서 첫 열이 **왼쪽** 경계다.
        if first <= edge_margin_px:
            left_clipped += 1
        else:
            left_points.append(bev.MetricPoint(x, _col_to_y(first)))
        if last >= width - 1 - edge_margin_px:
            right_clipped += 1
        else:
            right_points.append(bev.MetricPoint(x, _col_to_y(last)))

    return {
        "left": BoundarySamples("left", left_points, rows, left_clipped),
        "right": BoundarySamples("right", right_points, rows, right_clipped),
    }


def build_lane_result(drivable_bev, *, min_points: int = 12,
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
    samples = extract_boundary_samples(drivable_bev, **extract_kwargs)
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
