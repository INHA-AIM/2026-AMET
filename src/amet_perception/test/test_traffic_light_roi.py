"""Pure-logic tests for the start-line traffic light detector.

The cases are the real failures measured on the 2026-08-25 bags, rebuilt as
synthetic frames so they run without data: a lime carpet blob that is the right
hue and the wrong saturation, an orange lane dash that is nearly red, a 형광
라바콘 above the green hue window, and a lamp sitting outside the ROI.
"""

import unittest

import cv2
import numpy as np

from amet_perception import traffic_light_roi as tlr


def blank() -> np.ndarray:
    return np.zeros((360, 480, 3), np.uint8)


def paint(frame: np.ndarray, hsv, centre, radius: int) -> np.ndarray:
    """Draw a filled disc of one HSV colour."""

    patch = np.zeros((1, 1, 3), np.uint8)
    patch[0, 0] = hsv
    bgr = cv2.cvtColor(patch, cv2.COLOR_HSV2BGR)[0, 0].tolist()
    cv2.circle(frame, centre, radius, bgr, -1)
    return frame


class DetectTest(unittest.TestCase):

    def test_finds_the_measured_green_lamp(self):
        # 142716_practice4: 11x11 at (416,119), H=35 S=192 V=250
        frame = paint(blank(), (35, 192, 250), (416, 119), 6)
        lamp = tlr.detect(frame)
        self.assertIsNotNone(lamp)
        self.assertEqual(lamp.colour, "green")
        self.assertLess(abs(lamp.cx - 416), 3)

    def test_finds_the_measured_red_lamp(self):
        # 114024_practice2: 22x20 at (409,118), H=0 S=250 V=251
        frame = paint(blank(), (0, 250, 251), (409, 118), 10)
        lamp = tlr.detect(frame)
        self.assertIsNotNone(lamp)
        self.assertEqual(lamp.colour, "red")

    def test_red_wins_when_both_are_present(self):
        """Calling green while red is lit would launch into a ten second penalty."""

        frame = paint(blank(), (35, 200, 250), (390, 130), 8)
        paint(frame, (0, 250, 251), (430, 120), 9)
        self.assertEqual(tlr.detect(frame).colour, "red")

    def test_lime_carpet_is_not_a_green_light(self):
        """Right hue, wrong purity: the carpet measured H 34-38 at S 115-128."""

        frame = paint(blank(), (36, 122, 200), (410, 120), 10)
        self.assertIsNone(tlr.detect(frame))

    def test_fluorescent_cone_is_not_a_green_light(self):
        """형광 라바콘 measured H 91-95 -- above the green window on purpose."""

        frame = paint(blank(), (94, 220, 250), (410, 120), 10)
        self.assertIsNone(tlr.detect(frame))

    def test_orange_lane_dash_is_not_a_red_light(self):
        """The dashes measured H 8-12 at S 148-193; the lamp sits at S 246-250."""

        frame = blank()
        patch = np.zeros((1, 1, 3), np.uint8)
        patch[0, 0] = (11, 175, 230)
        cv2.rectangle(frame, (395, 110), (440, 130),
                      cv2.cvtColor(patch, cv2.COLOR_HSV2BGR)[0, 0].tolist(), -1)
        self.assertIsNone(tlr.detect(frame))

    def test_elongated_blob_is_rejected_even_at_lamp_colour(self):
        """The carpet blob that fired was 24x7; a lamp is round."""

        frame = blank()
        patch = np.zeros((1, 1, 3), np.uint8)
        patch[0, 0] = (35, 200, 250)
        cv2.rectangle(frame, (390, 118), (438, 125),
                      cv2.cvtColor(patch, cv2.COLOR_HSV2BGR)[0, 0].tolist(), -1)
        self.assertIsNone(tlr.detect(frame))

    def test_lamp_outside_the_roi_is_ignored(self):
        """Same lamp, low in the frame: that is scenery, not the start-line light."""

        frame = paint(blank(), (35, 192, 250), (416, 300), 8)
        self.assertIsNone(tlr.detect(frame))

    def test_roi_argument_is_honoured(self):
        frame = paint(blank(), (35, 192, 250), (120, 300), 8)
        self.assertIsNone(tlr.detect(frame))
        self.assertIsNotNone(tlr.detect(frame, roi=(80, 260, 180, 340)))

    def test_empty_frame_detects_nothing(self):
        self.assertIsNone(tlr.detect(blank()))

    def test_degenerate_roi_does_not_raise(self):
        frame = paint(blank(), (35, 192, 250), (416, 119), 6)
        self.assertIsNone(tlr.detect(frame, roi=(400, 100, 400, 100)))
        self.assertIsNone(tlr.detect(frame, roi=(900, 900, 1000, 1000)))


class LocateTest(unittest.TestCase):

    def test_locate_sees_lamps_the_roi_would_hide(self):
        """This is the tool for re-measuring the ROI, so it must not use one."""

        frame = paint(blank(), (35, 192, 250), (200, 300), 8)
        found = tlr.locate_candidates(frame)
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0].colour, "green")
        self.assertLess(abs(found[0].cy - 300), 3)


class AnnotateTest(unittest.TestCase):

    def test_annotate_returns_a_frame_and_leaves_the_input_alone(self):
        frame = paint(blank(), (35, 192, 250), (416, 119), 6)
        original = frame.copy()
        output = tlr.annotate(frame, tlr.detect(frame))
        self.assertEqual(output.shape, frame.shape)
        np.testing.assert_array_equal(frame, original)


if __name__ == "__main__":
    unittest.main()


# ==================== 크기가 콘과 램프를 가른다 ====================

def _disc(frame, cx, cy, radius, bgr):
    cv2.circle(frame, (cx, cy), radius, bgr, -1)
    return frame


def test_oversized_green_blob_is_not_a_lamp():
    """형광 라바콘은 색도 모양도 램프인데 크기가 아니다.

    08-26 주행 bag(신호등이 설치되지 않은 세션)에서 화면 오른쪽의 콘이
    2687 px, 48x80 으로 잡혀 종횡비와 채움을 모두 통과했고 15 프레임 연속
    GREEN 이 됐다 — confirm_frames 가 2 이므로 그대로 오출발이다.
    """

    x0, y0, x1, y1 = tlr.DEFAULT_ROI
    frame = np.zeros((360, 480, 3), np.uint8)
    # ROI 를 거의 채우는 초록 원. 램프 색(H≈45)이고 둥글다.
    centre = ((x0 + x1) // 2, (y0 + y1) // 2)
    _disc(frame, *centre, 34, (60, 220, 60))
    assert tlr.detect(frame) is None

    # 같은 색, 램프 크기면 잡힌다.
    frame = np.zeros((360, 480, 3), np.uint8)
    _disc(frame, *centre, 9, (60, 220, 60))
    lamp = tlr.detect(frame)
    assert lamp is not None and lamp.colour == "green"


def test_area_cap_clears_the_measured_lamps():
    """08-25 신호등 bag 의 램프는 97~627 px 였다. 상한은 그 위에 있어야 한다."""

    assert tlr.MAX_AREA_PX > 627
    assert tlr.MIN_AREA_PX < 97


# ==================== 창을 이름으로 고른다 ====================

def test_roi_presets_nest_outwards():
    """current 가 가장 좁고, wide/wider 가 그것을 감싼다."""

    current = tlr.ROI_PRESETS["current"]
    assert current == tlr.DEFAULT_ROI
    for name in ("wide", "wider"):
        x0, y0, x1, y1 = tlr.ROI_PRESETS[name]
        assert x0 <= current[0] and y0 <= current[1]
        assert x1 >= current[2] and y1 >= current[3]


def test_wider_presets_see_a_lamp_the_narrow_one_misses():
    """넓히는 이유. 램프가 current 밖에 있으면 wide 라야 보인다."""

    frame = np.zeros((360, 480, 3), np.uint8)
    x0, y0, _x1, _y1 = tlr.DEFAULT_ROI
    _disc(frame, x0 - 15, y0 - 12, 9, (60, 220, 60))     # current 바로 바깥
    assert tlr.detect(frame, tlr.ROI_PRESETS["current"]) is None
    assert tlr.detect(frame, tlr.ROI_PRESETS["wide"]) is not None


def test_green_presets_both_see_a_lamp():
    """원태 값과 실측값 둘 다 램프를 본다. 08-25 bag 에서 latch 시각도 같았다."""

    frame = np.zeros((360, 480, 3), np.uint8)
    x0, y0, x1, y1 = tlr.DEFAULT_ROI
    # 실측 램프에 가까운 색: H≈45, S≈220, V≈250
    cv2.circle(frame, ((x0 + x1) // 2, (y0 + y1) // 2), 9, (40, 250, 60), -1)
    for name, ranges in tlr.GREEN_PRESETS.items():
        lamp = tlr.detect(frame, tlr.DEFAULT_ROI, ranges)
        assert lamp is not None and lamp.colour == "green", name


def test_measured_preset_is_the_default():
    assert tlr.GREEN_PRESETS["measured"] == tlr.GREEN_RANGES
