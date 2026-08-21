"""filter_labels 의 순수 판정 로직 테스트 (ROS·이미지 없이 돈다).

    python3 -m unittest discover -s tools/perception/dataset -p 'test_*.py'
"""

import unittest

import filter_labels as fl

W, H = fl.IMAGE_WIDTH, fl.IMAGE_HEIGHT
CONE, LIGHT = 0, 1


def box(class_id, w_px, h_px, xc_px=None, yc_px=None):
    """픽셀 단위로 쓰고 YOLO 정규화 좌표로 바꿔 준다 (읽기 쉽게)."""
    xc_px = W / 2.0 if xc_px is None else xc_px
    yc_px = H / 2.0 if yc_px is None else yc_px
    return (class_id, xc_px / W, yc_px / H, w_px / W, h_px / H)


class TestDistanceConversion(unittest.TestCase):
    def test_px_shrinks_with_distance(self):
        near = fl.px_for_distance(0.38, 2.0)
        far = fl.px_for_distance(0.38, 8.0)
        self.assertGreater(near, far)
        self.assertAlmostEqual(near / far, 4.0, places=6)

    def test_round_trip(self):
        px = fl.px_for_distance(0.38, 5.0)
        self.assertAlmostEqual(fl.distance_for_px(0.38, px), 5.0, places=6)

    def test_zero_distance_is_infinite(self):
        self.assertEqual(fl.px_for_distance(0.38, 0.0), float("inf"))


class TestShouldKeep(unittest.TestCase):
    def test_near_cone_kept(self):
        # 3 m 콘: 높이 약 25 px
        h = fl.px_for_distance(0.38, 3.0)
        w = fl.px_for_distance(0.18, 3.0)
        keep, reason = fl.should_keep(box(CONE, w, h))
        self.assertTrue(keep, reason)
        self.assertEqual(reason, "keep")

    def test_far_cone_dropped(self):
        h = fl.px_for_distance(0.38, 12.0)
        w = fl.px_for_distance(0.18, 12.0)
        keep, reason = fl.should_keep(box(CONE, max(w, fl.DEFAULT_MIN_PX), max(h, fl.DEFAULT_MIN_PX)))
        self.assertFalse(keep)
        self.assertEqual(reason, "far")

    def test_tiny_box_dropped_before_far(self):
        keep, reason = fl.should_keep(box(CONE, 0.5, 0.5))
        self.assertFalse(keep)
        self.assertEqual(reason, "tiny")

    def test_light_threshold_is_not_cone_threshold(self):
        """같은 픽셀 크기여도 신호등은 살고 콘은 죽는다 (실물 크기가 다르다)."""
        h = 7.0
        w = 4.5
        self.assertEqual(fl.should_keep(box(LIGHT, w, h))[1], "keep")
        self.assertEqual(fl.should_keep(box(CONE, w, h))[1], "far")

    def test_clipped_box_at_border_dropped(self):
        """왼쪽 경계에서 폭만 잘려 종횡비가 무너진 박스."""
        keep, reason = fl.should_keep(box(CONE, 1.0, 30.0, xc_px=0.5))
        self.assertFalse(keep)
        self.assertEqual(reason, "clipped")

    def test_border_box_with_sane_aspect_kept(self):
        keep, reason = fl.should_keep(box(CONE, 14.0, 30.0, xc_px=7.0))
        self.assertTrue(keep, reason)

    def test_unknown_class_dropped(self):
        keep, reason = fl.should_keep(box(7, 30.0, 30.0))
        self.assertFalse(keep)
        self.assertEqual(reason, "unknown_class")

    def test_max_distance_is_configurable(self):
        # 8 m: 폭 4.5px 로 min_px 하한선(4px)은 넘고 기본 거리 한계(6m)는 넘는다
        far = box(CONE, fl.px_for_distance(0.18, 8.0), fl.px_for_distance(0.38, 8.0))
        specs = {CONE: fl.ClassSpec("cone", 0.18, 0.38, max_distance_m=12.0)}
        self.assertEqual(fl.should_keep(far)[1], "far")            # 기본 6 m 기준: 버린다
        self.assertTrue(fl.should_keep(far, specs=specs)[0])        # 12 m 로 늘리면 살린다


class TestFilterLabelText(unittest.TestCase):
    def test_keeps_only_near_boxes(self):
        near = "0 0.5 0.5 %.6f %.6f" % (fl.px_for_distance(0.18, 3.0) / W,
                                        fl.px_for_distance(0.38, 3.0) / H)
        far = "0 0.5 0.5 %.6f %.6f" % (fl.px_for_distance(0.18, 20.0) / W,
                                       fl.px_for_distance(0.38, 20.0) / H)
        kept, reasons = fl.filter_label_text(near + "\n" + far + "\n")
        self.assertEqual(len(kept), 1)
        self.assertEqual(reasons["keep"], 1)
        self.assertEqual(reasons["keep"] + reasons["far"] + reasons["tiny"], 2)

    def test_empty_file_is_valid(self):
        kept, reasons = fl.filter_label_text("")
        self.assertEqual(kept, [])
        self.assertEqual(sum(reasons.values()), 0)

    def test_malformed_line_counted_not_crashed(self):
        kept, reasons = fl.filter_label_text("0 0.5 0.5\nnot a box\n")
        self.assertEqual(kept, [])
        self.assertEqual(reasons["malformed"], 2)

    def test_blank_lines_ignored(self):
        kept, reasons = fl.filter_label_text("\n\n   \n")
        self.assertEqual(kept, [])
        self.assertEqual(reasons["malformed"], 0)


class TestParseYoloLine(unittest.TestCase):
    def test_valid(self):
        self.assertEqual(fl.parse_yolo_line("1 0.5 0.25 0.1 0.2"), (1, 0.5, 0.25, 0.1, 0.2))

    def test_wrong_field_count(self):
        self.assertIsNone(fl.parse_yolo_line("1 0.5 0.25 0.1"))

    def test_non_numeric(self):
        self.assertIsNone(fl.parse_yolo_line("cone 0.5 0.25 0.1 0.2"))


if __name__ == "__main__":
    unittest.main()
