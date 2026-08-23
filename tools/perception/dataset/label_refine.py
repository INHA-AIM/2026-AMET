"""투영 박스를 seed 로 삼아 **보이는 픽셀**로 박스를 다듬는다.

왜 필요한가
------------
라벨은 ``objects`` 토픽의 기하를 투영해 만든다. 그 기하가 아무리 정확해도 남는 오차가 있다:

* 투영 잔차 — 왜곡·시각 정합을 다 고쳐도 프레임당 몇 px 남는다(training-runbook §18)
* 기하 모델의 한계 — 신호등은 패널 기하로 바꿔도 폭이 25% 남았다(§24.2)

렌더된 픽셀은 그 두 가지를 **동시에** 안다. 그래서 투영 박스 주변에서 물체 색을 찾아
실제 실루엣으로 박스를 좁힌다.

**신호등에만 쓴다.** 콘은 실험에서 손해였다 (2026-08-24, cones_v11 기준):

    신호등            성공 90.1%   폭 -8.46 px   중심 |중앙| 4.84 px 이동
    콘 12~20 px       실패 51.3%   <- 조기 검출에 가장 중요한 구간이 가장 안 된다
    콘 40 px~         실패  0.7%   높이 -11.1 px  <- 원뿔 끝이 안티앨리어싱돼 잘린다

콘은 이미 잘 맞는다(§15.3: 위 여백 0.0%, 아래 4.1%). 고칠 것이 없는데 새 편향만 생긴다.

안전장치
--------
정제가 **실패하면 투영 박스를 그대로 쓴다.** 가림·화면 가장자리·배경 병합에서 마스크가
엉뚱한 덩어리를 잡을 수 있으므로, seed 대비 크기가 크게 벗어나면 버린다.
"""

from collections import deque

import numpy as np

#: 하우징으로 볼 최대 휘도(B+G+R). 하우징은 거의 검정(합 ~10)이고 잔디는 ~320 이다.
HOUSING_MAX_LUMA = 70

#: 점등 램프. 하우징에 붙어 있으므로 같은 덩어리로 넣어야 박스가 램프까지 덮는다.
#: 값의 근거는 amet_perception/traffic_light_color.py 의 임계 스윕과 같다.
LAMP_MIN_SATURATION = 150
LAMP_MIN_VALUE = 150

#: seed 박스 주변을 이 비율만큼 넓혀서 찾는다. 투영이 몇 px 어긋나도 물체를 포함한다.
SEARCH_PAD = 0.6

#: 정제 결과가 seed 대비 이 범위를 벗어나면 실패로 본다.
MIN_SCALE, MAX_SCALE = 0.4, 2.0

#: 덩어리가 이보다 작으면 신뢰하지 않는다.
MIN_COMPONENT_PIXELS = 20


def _component(mask, seeds):
    """``seeds`` 중 마스크에 걸리는 첫 지점에서 4-이웃 확장. 없으면 ``None``."""
    height, width = mask.shape
    start = next((s for s in seeds
                  if 0 <= s[0] < height and 0 <= s[1] < width and mask[s]), None)
    if start is None:
        return None
    seen = np.zeros_like(mask)
    queue = deque([start])
    seen[start] = True
    while queue:
        y, x = queue.popleft()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < height and 0 <= nx < width and mask[ny, nx] and not seen[ny, nx]:
                seen[ny, nx] = True
                queue.append((ny, nx))
    return seen


def housing_mask(bgr, hsv):
    """신호등 하우징(아주 어두움) + 점등 램프(채도·명도 높음)."""
    luma = bgr.sum(axis=2)
    lamp = (hsv[..., 1] >= LAMP_MIN_SATURATION) & (hsv[..., 2] >= LAMP_MIN_VALUE)
    return (luma < HOUSING_MAX_LUMA) | lamp


def refine_bbox(image_bgr, bbox, hsv=None):
    """``bbox`` 를 보이는 하우징 픽셀에 맞춰 좁힌다.

    Args:
        image_bgr: 전체 프레임 (BGR).
        bbox: ``(u_min, v_min, u_max, v_max)`` 투영 박스.
        hsv: 미리 변환한 전체 프레임 HSV (없으면 창만 변환한다).

    Returns:
        ``(정제된 bbox 또는 None, 사유)``. ``None`` 이면 호출자가 투영 박스를 쓴다.
        사유는 통계용 문자열 — 어떤 이유로 얼마나 실패하는지 보려고 남긴다.
    """
    import cv2

    height, width = image_bgr.shape[:2]
    x0, y0, x1, y1 = bbox
    bw, bh = x1 - x0, y1 - y0
    if bw <= 1 or bh <= 1:
        return None, "seed_too_small"

    sx0 = int(max(0, x0 - bw * SEARCH_PAD))
    sy0 = int(max(0, y0 - bh * SEARCH_PAD))
    sx1 = int(min(width, x1 + bw * SEARCH_PAD))
    sy1 = int(min(height, y1 + bh * SEARCH_PAD))
    window = image_bgr[sy0:sy1, sx0:sx1]
    if window.size == 0:
        return None, "empty_window"
    window_hsv = (hsv[sy0:sy1, sx0:sx1] if hsv is not None
                  else cv2.cvtColor(window, cv2.COLOR_BGR2HSV))

    # seed 는 박스 중심선 위아래 몇 점 — 빨강(위)/초록(아래) 어느 쪽이 켜져 있어도 잡힌다.
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    seeds = [(int(cy - sy0 + bh * f), int(cx - sx0)) for f in (0.0, -0.2, 0.2, -0.35, 0.35)]
    comp = _component(housing_mask(window, window_hsv), seeds)
    if comp is None or comp.sum() < MIN_COMPONENT_PIXELS:
        return None, "no_component"

    ys, xs = np.nonzero(comp)
    nx0, nx1 = xs.min() + sx0, xs.max() + sx0
    ny0, ny1 = ys.min() + sy0, ys.max() + sy0
    nw, nh = nx1 - nx0, ny1 - ny0
    if not (MIN_SCALE * bw < nw < MAX_SCALE * bw):
        return None, "width_out_of_range"
    if not (MIN_SCALE * bh < nh < MAX_SCALE * bh):
        return None, "height_out_of_range"
    return (float(nx0), float(ny0), float(nx1), float(ny1)), "ok"
