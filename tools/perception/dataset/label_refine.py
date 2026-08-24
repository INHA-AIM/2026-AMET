"""투영 박스를 seed 로 삼아 **보이는 픽셀**로 박스를 다듬는다.

왜 필요한가
------------
라벨은 ``objects`` 토픽의 기하를 투영해 만든다. 그 기하가 아무리 정확해도 남는 오차가 있다:

* 투영 잔차 — 왜곡·시각 정합을 다 고쳐도 프레임당 몇 px 남는다(training-runbook §18)
* 기하 모델의 한계 — 신호등은 패널 기하로 바꿔도 폭이 25% 남았다(§24.2)

렌더된 픽셀은 그 두 가지를 **동시에** 안다. 그래서 투영 박스 주변에서 물체 색을 찾아
실제 실루엣으로 박스를 좁힌다.

**신호등과 콘 둘 다 쓴다.**

처음에는 신호등에만 썼다. 콘은 12~20 px 에서 51% 가 실패했기 때문인데, 원인은 콘이
아니라 **박스 중심에 seed 를 찍던 옛 알고리즘**이었다(투영이 빗나가면 seed 가 배경에
떨어진다). 창 안 전체를 훑도록 바꾸니 콘도 잘 된다 — 2026-08-24 실측:

    박스높이      정제 성공   IoU 원본  IoU 정제
    12~16 px      93.3%      0.119     0.708     <- 5.5 m. 원본은 거의 안 겹친다
    16~22 px      92.2%      0.259     0.850
    60 px~        99.6%      0.801     0.978

먼 콘의 원본 IoU 가 0.119 인 것은 투영 잔차 3 px 가 14 px 박스에서는 21% 이동이기
때문이다(runbook §12.5 의 미해결 상수 오차). 작을수록 기하 모델의 한계가 크게 나타난다.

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

#: 콘 몸통 초록. 잔디 RGB≈(116,119,89) 는 g−r=3 이라 걸리지 않는다.
CONE_MIN_GREEN = 110
CONE_MIN_MARGIN = 55

#: seed 박스 주변을 이 비율만큼 넓혀서 찾는다. 투영이 몇 px 어긋나도 물체를 포함한다.
SEARCH_PAD = 0.6

#: 정제 결과가 seed 대비 이 범위를 벗어나면 실패로 본다.
MIN_SCALE, MAX_SCALE = 0.4, 2.0

#: 덩어리가 이보다 작으면 신뢰하지 않는다.
MIN_COMPONENT_PIXELS = 15

#: 후보 덩어리 중심이 투영 중심에서 이보다 멀면(박스 크기 배수) 다른 물체로 본다.
#: 실측에서 빗나간 투영이 박스 폭의 0.6 배까지 어긋났으므로 1.0 이면 충분히 잡는다.
MAX_CENTRE_DISTANCE = 1.0


def _best_component(mask, expected_centre, expected_size):
    """창 안의 **모든** 덩어리 중 투영 박스에 가장 잘 맞는 것을 고른다.

    처음에는 박스 중심에 seed 를 찍고 거기서 확장했는데, **투영이 박스 폭만큼 빗나가면
    seed 가 배경에 떨어져 실패**했다. 2026-08-24 실측 예:

        라벨 (321, 132) 12.8×18.2  vs  실제 하우징 (328.5, 128.5) 12×19   → seed 가 왼쪽 밖
        라벨 (277, 130)  7.5×12.2  vs  실제 하우징 (282.1, 124.0)  7×12

    작은 박스에서 정제 성공률이 낮았던 이유가 이것이다. 창 안을 전부 훑고 **중심 거리와
    크기 일치도**로 고르면 빗나간 투영도 따라잡는다.

    창 안에는 콘도 들어온다(초록이라 램프 마스크를 통과한다). 그래서 크기가 맞지 않는
    덩어리는 점수에서 밀려난다 — "가장 큰 것"을 고르면 콘을 잡는다.

    Returns:
        ``(라벨 배열, 탈락 사유 카운터)``. 못 찾으면 배열이 ``None`` 이다.
        사유는 실차 재보정용이다 — "덩어리가 없다"(마스크 임계) 와 "크기가 안 맞는다"
        (기하) 와 "너무 멀다"(투영이 크게 빗나감) 는 대응이 다르다.
    """
    import cv2

    count, labels, stats, centroids = cv2.connectedComponentsWithStats(
        mask.astype(np.uint8), 8)
    ex, ey = expected_centre
    ew, eh = expected_size
    best, best_score = None, None
    why = {"too_small": 0, "size_mismatch": 0, "too_far": 0}
    for i in range(1, count):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < MIN_COMPONENT_PIXELS:
            why["too_small"] += 1
            continue
        w = stats[i, cv2.CC_STAT_WIDTH]
        h = stats[i, cv2.CC_STAT_HEIGHT]
        if not (MIN_SCALE * ew < w < MAX_SCALE * ew and MIN_SCALE * eh < h < MAX_SCALE * eh):
            why["size_mismatch"] += 1
            continue
        # 중심 거리는 박스 크기로 정규화한다 — 작은 박스에서 몇 px 은 큰 오차다.
        dist = np.hypot((centroids[i][0] - ex) / max(ew, 1.0),
                        (centroids[i][1] - ey) / max(eh, 1.0))
        if dist > MAX_CENTRE_DISTANCE:
            why["too_far"] += 1
            continue
        # 크기가 어긋난 덩어리(콘 등)를 밀어낸다.
        size_penalty = abs(np.log(w / max(ew, 1.0))) + abs(np.log(h / max(eh, 1.0)))
        score = dist + size_penalty
        if best_score is None or score < best_score:
            best, best_score = (labels == i), score
    return best, why


def housing_mask(bgr, hsv):
    """신호등 하우징(아주 어두움) + 점등 램프(채도·명도 높음)."""
    luma = bgr.sum(axis=2)
    lamp = (hsv[..., 1] >= LAMP_MIN_SATURATION) & (hsv[..., 2] >= LAMP_MIN_VALUE)
    return (luma < HOUSING_MAX_LUMA) | lamp


def cone_mask(bgr, hsv):
    """콘 몸통(선명한 초록). 잔디(S≈64)는 ``g-r`` 조건에서 빠진다."""
    b, g, r = bgr[..., 0].astype(int), bgr[..., 1].astype(int), bgr[..., 2].astype(int)
    return (g > CONE_MIN_GREEN) & (g - r > CONE_MIN_MARGIN) & (g - b > CONE_MIN_MARGIN)


#: 클래스 이름 -> 마스크 함수. ``generate_labels`` 가 이걸로 고른다.
MASKS = {"traffic_light": housing_mask, "cone": cone_mask}


def refine_bbox(image_bgr, bbox, hsv=None, mask_fn=None):
    """``bbox`` 를 보이는 하우징 픽셀에 맞춰 좁힌다.

    Args:
        image_bgr: 전체 프레임 (BGR).
        bbox: ``(u_min, v_min, u_max, v_max)`` 투영 박스.
        hsv: 미리 변환한 전체 프레임 HSV (없으면 창만 변환한다).
        mask_fn: 물체 마스크 함수. 기본은 신호등 하우징. 콘은 :func:`cone_mask`.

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

    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    mask = (mask_fn or housing_mask)(window, window_hsv)
    comp, why = _best_component(mask,
                                (cx - sx0, cy - sy0), (bw, bh))
    if comp is None:
        # 가장 많이 걸린 사유를 돌려준다 — 실차에서 무엇을 고쳐야 하는지 가리킨다.
        top = max(why, key=why.get) if any(why.values()) else "no_component"
        return None, top if any(why.values()) else "no_component"

    ys, xs = np.nonzero(comp)
    nx0, nx1 = xs.min() + sx0, xs.max() + sx0
    ny0, ny1 = ys.min() + sy0, ys.max() + sy0
    nw, nh = nx1 - nx0, ny1 - ny0
    if not (MIN_SCALE * bw < nw < MAX_SCALE * bw):
        return None, "width_out_of_range"
    if not (MIN_SCALE * bh < nh < MAX_SCALE * bh):
        return None, "height_out_of_range"
    return (float(nx0), float(ny0), float(nx1), float(ny1)), "ok"
