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
