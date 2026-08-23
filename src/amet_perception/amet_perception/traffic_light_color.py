"""신호등 박스에서 점등 색을 판정한다. ROS·모델 의존 없는 순수 로직.

검출기는 신호등을 **색 구분 없이** 찾는다(라벨에 색이 없다 — 시뮬 API 의 objects 에는
색 정보가 없고 traffic_lights 토픽에만 있다). 그래서 박스를 잘라 여기서 색을 정한다.

    from amet_perception.traffic_light_color import classify, RED, GREEN
    state, confidence = classify(bgr_roi)

접근
----
`2026-HMAAC` 의 ``get_traffic_light_color`` 를 가져와 우리 박스 크기에 맞게 고쳤다.
핵심 아이디어 두 가지를 그대로 쓴다:

1. **LED 후광만 본다.** 하우징은 거의 검정이고 배경은 벽·잔디다. 채도와 명도가 모두
   높은 화소만 남기면 점등한 등만 걸러진다.
2. **애매하면 Unknown 을 낸다.** 1 등과 2 등의 비율 차가 작으면 판정하지 않는다.
   원본 코드에는 모든 비율이 0 일 때 Red 를 반환하는 버그가 있었고(주석에 기록돼 있다)
   출발 신호에서 Red 를 잘못 내는 것보다 Unknown 이 낫다 — 판제가 기다리면 되지만
   **잘못된 GO 는 10 초 패널티**다.

임계는 우리 데이터로 다시 잡았다
--------------------------------
HMAAC 는 실차 큰 크롭 기준이라 ``led_n < 80`` 같은 절대값을 썼다. 우리 신호등 박스는
15~60 px 라 그대로 쓰면 먼 신호등이 전부 Unknown 이 된다. 그래서 **면적 비례**로 바꿨다.

2026-08-23 실측(cones_v9, 박스 높이 ≥20 px 712 개):

    ROI 화소 중앙값 2276, LED 화소 중앙값 762 (비율 0.39, p5 0.29)
    초록  H 35~61(중앙 60)   S p1 68    V p1 75
    빨강  H 0 및 179(감김)   S p1 215   V p1 79

시뮬은 채도가 극단적(S≈254)이지만 **실차 카메라는 훨씬 흐리다** — IR-cut 이 없고 AWB 가
켜져 있다. 그래서 색 범위는 실측보다 넓게 잡는다. 좁히는 것은 실차 프레임을 본 뒤에 한다.
"""

import numpy as np

try:
    import cv2
except ImportError:                       # 테스트는 cv2 없이도 돈다
    cv2 = None

#: ``amet_msgs/PerceptionState`` 의 상수와 같은 값을 쓴다.
UNKNOWN, RED, YELLOW, GREEN = 0, 1, 2, 3

NAMES = {UNKNOWN: "UNKNOWN", RED: "RED", YELLOW: "YELLOW", GREEN: "GREEN"}

#: 점등 LED 로 볼 최소 채도/명도.
#:
#: **처음에는 HMAAC 값(40, 70)을 그대로 썼다가 실패했다.** 우리 박스는 하우징보다 31%
#: 넓어서 **잔디가 들어온다**(S≈64, V≈119). 잔디는 색상 30~40 이라 YELLOW(15~33)와
#: GREEN(35~95) 경계에 걸쳐, 판정의 절반이 YELLOW 로 나오고 프레임마다 깜빡였다.
#:
#: 2026-08-23 임계 스윕(적/녹만 토글하는 세션, ROI 184 개). red+green 이 100% 여야 정상:
#:
#:     S,V  40, 70 -> red 20.0%  yellow 52.4%  green 15.3%   <- 잔디가 이김
#:     S,V 120,120 -> red 23.6%  yellow 49.3%  green 16.5%
#:     S,V 150,150 -> red 59.8%  yellow  4.4%  green 35.8%   <- 채택
#:
#: **시뮬 기준값이다.** 시뮬 램프는 S≈254 로 극단적이지만 실차 카메라는 AWB·IR-cut 부재로
#: 훨씬 흐리다. 08-25 에 실차 프레임으로 반드시 다시 잡는다 — 파라미터로 빼 두었다.
LED_MIN_SATURATION = 150
LED_MIN_VALUE = 150

#: ROI 가로에서 가운데 이 비율만 본다. 박스가 하우징보다 넓어 좌우에 배경이 들어온다.
#: 0.6 이면 램프 화소 비율이 12% -> 18% 로 올라 작은 박스에서 유리하다.
#: 세로는 자르지 않는다 — 빨강이 위, 초록이 아래라 둘 다 필요하다.
CENTER_CROP_X = 0.6

#: 색상(H, OpenCV 0~179) 구간. 빨강은 0 을 감싸므로 두 구간이다.
#: 실측은 초록 35~61 / 빨강 0·179 지만, 실차 색 왜곡을 감안해 넓게 둔다.
HUE_RANGES = {
    RED: ((0, 12), (168, 180)),
    YELLOW: ((15, 33),),
    GREEN: ((35, 95),),
}

#: LED 화소가 ROI 의 이 비율 미만이면 "꺼졌거나 박스가 어긋났다"로 본다.
#: 위 임계에서 실측 비율이 0.18 이므로 0.04 는 관대한 쪽이다.
MIN_LED_FRACTION = 0.04
#: 아주 작은 박스에서도 최소한 이만큼은 있어야 한다. 12 px 박스(약 96 화소)의 8%.
MIN_LED_PIXELS = 8

#: 1 등 비율이 이 값 미만이거나 2 등과의 차가 ``MIN_MARGIN`` 미만이면 판정하지 않는다.
MIN_RATIO = 0.20
MIN_MARGIN = 0.15

#: 박스가 이보다 작으면 색을 믿지 않는다. 몇 화소로는 판정이 불안정하다.
MIN_BOX_PIXELS = 24


def _hue_mask(hue, ranges):
    m = np.zeros(hue.shape, dtype=bool)
    for lo, hi in ranges:
        m |= (hue >= lo) & (hue <= hi)
    return m


def crop_center_x(image, fraction=CENTER_CROP_X):
    """가로 가운데 ``fraction`` 만 남긴다. 너무 좁아지면 원본을 돌려준다."""
    if image is None or image.size == 0:
        return image
    width = image.shape[1]
    keep = int(round(width * fraction))
    if keep < 3 or keep >= width:
        return image
    start = (width - keep) // 2
    return image[:, start:start + keep]


def classify_detail(roi_bgr, hsv=None, min_saturation=LED_MIN_SATURATION,
                    min_value=LED_MIN_VALUE):
    """:func:`classify` 와 같되 **판정 근거**를 함께 준다.

    실차에서 임계를 다시 잡으려면 "왜 UNKNOWN 인가"를 알아야 한다 — 램프 화소가 없어서인지
    (임계가 높다), 색이 섞여서인지(배경이 들어온다), 박스가 작아서인지. 그 셋은 대응이 다르다.

    Returns:
        ``(state, confidence, detail)``. ``detail`` 은 JSON 으로 내보낼 수 있는 dict:
        ``reason``, ``led_pixels``, ``led_fraction``, ``ratios``(색별), ``roi_px``.
    """
    detail = {"reason": "", "led_pixels": 0, "led_fraction": 0.0,
              "ratios": {}, "roi_px": 0}
    if roi_bgr is None or roi_bgr.size == 0:
        detail["reason"] = "empty_roi"
        return UNKNOWN, 0.0, detail
    height, width = roi_bgr.shape[:2]
    if height * width < MIN_BOX_PIXELS:
        detail["reason"] = "box_too_small"
        detail["roi_px"] = height * width
        return UNKNOWN, 0.0, detail

    if hsv is None:
        if cv2 is None:
            raise RuntimeError("cv2 가 없으면 hsv 를 직접 넘겨야 한다")
        hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    hsv = crop_center_x(hsv)
    area = hsv.shape[0] * hsv.shape[1]
    detail["roi_px"] = area
    hue, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]

    led = (sat >= min_saturation) & (val >= min_value)
    led_count = int(led.sum())
    detail["led_pixels"] = led_count
    detail["led_fraction"] = round(led_count / area, 4) if area else 0.0
    if led_count < MIN_LED_PIXELS or led_count < MIN_LED_FRACTION * area:
        detail["reason"] = "no_lit_pixels"
        return UNKNOWN, 0.0, detail

    ratios = {state: float((_hue_mask(hue, ranges) & led).sum()) / led_count
              for state, ranges in HUE_RANGES.items()}
    detail["ratios"] = {NAMES[k]: round(v, 3) for k, v in ratios.items()}
    ranked = sorted(ratios.items(), key=lambda kv: kv[1], reverse=True)
    (best, top), (_, second) = ranked[0], ranked[1]
    if top < MIN_RATIO:
        detail["reason"] = "ratio_too_low"
        return UNKNOWN, 0.0, detail
    if (top - second) < MIN_MARGIN:
        detail["reason"] = "colors_ambiguous"
        return UNKNOWN, 0.0, detail
    detail["reason"] = "ok"
    return best, top, detail


def classify(roi_bgr, hsv=None, min_saturation=LED_MIN_SATURATION,
             min_value=LED_MIN_VALUE):
    """``(state, confidence)`` — state 는 위 상수, confidence 는 0~1.

    Args:
        roi_bgr: 신호등 박스로 자른 BGR 이미지.
        hsv: 이미 변환해 둔 HSV 가 있으면 넘긴다(같은 프레임에서 여러 번 부를 때).

    판정하지 못하면 ``(UNKNOWN, 0.0)``. **애매하면 Unknown 을 내는 쪽으로 기운다** —
    잘못된 GO 는 10 초 패널티이고, Unknown 이면 판제가 기다리면 된다.
    """
    state, confidence, _ = classify_detail(roi_bgr, hsv=hsv,
                                           min_saturation=min_saturation,
                                           min_value=min_value)
    return state, confidence



class StateFilter:
    """연속 ``n`` 프레임 같은 색이어야 확정한다. 단발 오판을 막는다.

    출발선에서 **잘못된 GO 는 10 초 패널티**이므로 확정은 보수적이어야 한다. 반대로
    확정을 못 해도 판제는 기다리면 되므로 손해가 작다. 15 fps 에서 3 프레임은 0.2 초다.

        f = StateFilter(3)
        confirmed = f.update(state)      # 확정된 상태, 아직이면 UNKNOWN
    """

    def __init__(self, required=3):
        self.required = max(1, int(required))
        self._candidate = UNKNOWN
        self._streak = 0
        self.confirmed = UNKNOWN

    def update(self, state):
        if state == self._candidate:
            self._streak += 1
        else:
            self._candidate, self._streak = state, 1
        if self._streak >= self.required:
            self.confirmed = self._candidate
        return self.confirmed

    def reset(self):
        self._candidate, self._streak, self.confirmed = UNKNOWN, 0, UNKNOWN
