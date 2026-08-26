"""Start-line traffic light detection: fixed ROI, colour, and lamp shape.

Why this exists next to ``opencv/traffic_light.py``
---------------------------------------------------
That node is 원태's and stays as it is.  This is a second reading of the same
signal so the two can be compared on the car before either is trusted.  Nothing
here imports ROS, so ``replay_traffic_light.py`` can score it on recorded bags
without a robot -- and that offline score is what these numbers came from.

What the light actually is
--------------------------
A phone on a small stand at the track edge, showing a filled circle on a black
screen.  Measured on the 2026-08-25 bags, in the frames where the car is
stationary at the start line:

    red    (409,118) 22x20  H=0   S=250 V=251     114024_practice2
    red    (401,112) 21x20  H=1   S=248 V=250     114331_practice3
    green  (416,119) 11x11  H=35  S=192 V=250     142716_practice4
    green  (411,140) 20x19  H=46  S=224 V=249     114024_practice2 after it turned

Three things follow, and all three are needed together:

**Hue.**  The green lamp is H 33-46, not the 51-70 an earlier threshold assumed,
so a narrow green window cannot see it at all.  But the window has to stop below
the 형광 라바콘 at H 91-95, or a cone is a green light.

**Saturation.**  Widening hue alone lets in two things that are the right colour
and the wrong purity: the lime carpet outside the track (S 115-128) and the
background light strips (S 125-138).  The lamps sit at S 192-250, so the floor
belongs above 138, not below it.  Same story in red: the orange lane dashes are
H 8-12 S 148-193 while the red lamp is H 0-3 S 246-250.

**Shape.**  The lamp is a filled disc.  The carpet blob is 24x7 and the strips
are 3x12; rejecting anything that is not roughly round removes them even when
the colour passes.

The ROI is the fourth guard and the cheapest one.  Across the start-line bags
the lamp centre moved only 15 px, so a generous window around it costs nothing
and excludes the carpet (below y=180) and the strips (left of x=340) outright.

Read the frame at full 480x360 resolution; the ROI is in those coordinates.
"""

from __future__ import annotations

from typing import NamedTuple

import cv2
import numpy as np

#: x0, y0, x1, y1 in 480x360 pixels.  Centred on the measured start-line lamp
#: cluster with ~50 px of horizontal and ~30 px of vertical margin, so the car
#: being placed a little off still sees it.  Re-measure with
#: ``replay_traffic_light.py --locate`` if the light or the start box moves.
DEFAULT_ROI = (360, 85, 470, 165)

#: 이름으로 고르는 창. 기본은 ``current`` 다 — 08-25 실측 램프 위치에 맞춘
#: 가장 좁은 창이고, 오검이 제일 적다(신호등 없는 08-26 bag 에서 19 프레임,
#: ``wide`` 는 48 프레임). 새 세팅에서 램프가 창을 벗어나 인식이 안 될 때만
#: ``wide`` 로 넓힌다. 넓히면 관중석과 형광 라바콘이 같이 들어온다.
ROI_PRESETS = {
    "current": DEFAULT_ROI,
    "wide": (330, 60, 480, 210),
    "wider": (300, 40, 480, 240),
}

#: Red wraps the hue circle, so it needs two windows.  The S floor is what
#: separates the lamp (246-250) from the orange lane dashes (148-193).
RED_RANGES = (
    ((0, 190, 140), (9, 255, 255)),
    ((168, 190, 140), (179, 255, 255)),
)
#: The upper hue bound is not slack -- it is what keeps 형광 라바콘 (H 91-95)
#: from reading as a green light.
GREEN_RANGES = (((26, 150, 185), (88, 255, 255)),)

#: 초록 구간을 이름으로 고른다. 둘 다 08-25 신호등 bag 에서 같은 시각(18.1 s)에
#: latch 했다 — 어느 쪽이든 출발한다. 차이는 얼마나 보수적이냐다:
#:
#:   measured  H 26~88 S>=150 V>=185   정검 108 프레임, 오검 19
#:   wontae    H 20~78 S>=152 V>=205   정검  90 프레임, 오검 13
#:
#: wontae 쪽 V 하한 205 는 진짜 램프 픽셀의 8.9% 를 깎는다(내 값은 2.6%). 램프
#: 가장자리를 더 잘라내므로 검출 수가 줄지만, 그만큼 배경도 덜 집는다. 어느
#: 쪽도 형광 라바콘 문제는 못 고친다 — 그것은 MAX_AREA_PX 가 막는다.
GREEN_PRESETS = {
    "measured": GREEN_RANGES,
    "wontae": (((20, 152, 205), (78, 255, 255)),),
}

MIN_AREA_PX = 45
#: 램프는 작다. 08-25 신호등 bag 의 223 개 검출에서 면적은 97~627 px
#: (11~29 x 9~28 px)였고, 이 상한은 그 최대에 43% 를 얹은 값이다.
#:
#: 상한이 없으면 **형광 라바콘이 초록불이 된다.** 08-26 주행 bag(신호등이
#: 설치되지 않은 세션)에서 화면 오른쪽의 콘이 2687 px, 48x80 으로 잡혔고
#: 종횡비 0.60 과 채움 0.70 을 모두 통과해 15 프레임 연속 GREEN 이 됐다 —
#: confirm_frames 가 3 이므로 그대로 오출발이다. 색을 조여도 안 없어진다
#: (초록 hue 를 26~88 에서 35~70 으로 좁혀도 최대 연속이 15 에서 14 로
#: 줄 뿐이다). 콘과 램프를 가르는 것은 색이 아니라 크기다.
#:
#: 상한을 걸면 오검이 81 -> 19 프레임, 최대 연속이 15 -> 6 으로 떨어지고
#: 진짜 램프의 검출 수와 latch 시각(18.1 s)은 그대로다.
MAX_AREA_PX = 900
MIN_ASPECT = 0.60
MAX_ASPECT = 1.75
#: Filled disc vs hollow or ragged blob.  Measured lamps fill 0.58-0.79 of their
#: bounding box.
MIN_FILL = 0.58


class Lamp(NamedTuple):
    """A lamp that passed colour and shape, in full-frame pixel coordinates."""

    colour: str          # "red" or "green"
    area: int
    cx: int
    cy: int
    width: int
    height: int


def _ranges_mask(hsv: np.ndarray, ranges) -> np.ndarray:
    mask = None
    for low, high in ranges:
        band = cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
        mask = band if mask is None else cv2.bitwise_or(mask, band)
    return mask


def _largest_round_blob(mask: np.ndarray):
    """Biggest connected component that looks like a lamp, or None.

    Components are walked largest-first and the walk stops at the area floor, so
    a frame full of small noise costs one pass and no per-blob work.
    """

    count, _labels, stats, _centroids = cv2.connectedComponentsWithStats(mask, 8)
    order = sorted(range(1, count), key=lambda k: -stats[k, cv2.CC_STAT_AREA])
    for index in order:
        area = int(stats[index, cv2.CC_STAT_AREA])
        if area < MIN_AREA_PX:
            break
        if area > MAX_AREA_PX:
            continue        # 형광 라바콘. 색도 모양도 램프인데 크기가 아니다
        width = int(stats[index, cv2.CC_STAT_WIDTH])
        height = int(stats[index, cv2.CC_STAT_HEIGHT])
        aspect = width / max(height, 1)
        if not MIN_ASPECT <= aspect <= MAX_ASPECT:
            continue
        if area / max(width * height, 1) < MIN_FILL:
            continue
        return area, int(stats[index, cv2.CC_STAT_LEFT]), int(stats[index, cv2.CC_STAT_TOP]), \
            width, height
    return None


def detect(frame: np.ndarray, roi=DEFAULT_ROI, green_ranges=None) -> Lamp | None:
    """Find the start-line lamp in one BGR frame.

    Red wins a tie: reporting red when both fire delays the start, reporting
    green would launch the car against a red light for a ten second penalty.
    """

    x0, y0, x1, y1 = roi
    height, width = frame.shape[:2]
    x0, x1 = max(0, min(x0, width)), max(0, min(x1, width))
    y0, y1 = max(0, min(y0, height)), max(0, min(y1, height))
    if x1 - x0 < 2 or y1 - y0 < 2:
        return None
    hsv = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    green = GREEN_RANGES if green_ranges is None else green_ranges
    for colour, ranges in (("red", RED_RANGES), ("green", green)):
        found = _largest_round_blob(_ranges_mask(hsv, ranges))
        if found is not None:
            area, bx, by, bw, bh = found
            return Lamp(colour, area, x0 + bx + bw // 2, y0 + by + bh // 2, bw, bh)
    return None


def annotate(frame: np.ndarray, lamp: Lamp | None, roi=DEFAULT_ROI,
             caption: str = "") -> np.ndarray:
    """Debug view: the ROI box, the detected lamp, and the current state."""

    output = frame.copy()
    x0, y0, x1, y1 = roi
    cv2.rectangle(output, (x0, y0), (x1 - 1, y1 - 1), (255, 255, 0), 1)
    colour = (255, 255, 255)
    state = "NONE"
    if lamp is not None:
        state = lamp.colour.upper()
        colour = (0, 0, 255) if lamp.colour == "red" else (0, 255, 0)
        cv2.circle(output, (lamp.cx, lamp.cy), max(lamp.width, lamp.height), colour, 2)
        state += f" {lamp.area}px {lamp.width}x{lamp.height} @({lamp.cx},{lamp.cy})"
    text = f"{state}  {caption}".strip()
    cv2.putText(output, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 2, cv2.LINE_AA)
    return output


def locate_candidates(frame: np.ndarray, max_area: int = MAX_AREA_PX) -> list[Lamp]:
    """Every lamp-shaped blob in the WHOLE frame, for re-measuring the ROI.

    ``detect`` answers "is the light green"; this answers "where is the light",
    which is the question to ask on a new day at a new start box.
    """

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    found: list[Lamp] = []
    for colour, ranges in (("red", RED_RANGES), ("green", GREEN_RANGES)):
        mask = _ranges_mask(hsv, ranges)
        count, _labels, stats, _centroids = cv2.connectedComponentsWithStats(mask, 8)
        for index in range(1, count):
            area = int(stats[index, cv2.CC_STAT_AREA])
            width = int(stats[index, cv2.CC_STAT_WIDTH])
            height = int(stats[index, cv2.CC_STAT_HEIGHT])
            if not MIN_AREA_PX <= area <= max_area:
                continue
            if not MIN_ASPECT <= width / max(height, 1) <= MAX_ASPECT:
                continue
            if area / max(width * height, 1) < MIN_FILL:
                continue
            found.append(Lamp(colour, area,
                              int(stats[index, cv2.CC_STAT_LEFT]) + width // 2,
                              int(stats[index, cv2.CC_STAT_TOP]) + height // 2,
                              width, height))
    return sorted(found, key=lambda lamp: -lamp.area)
