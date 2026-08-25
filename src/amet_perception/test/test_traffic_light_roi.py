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
