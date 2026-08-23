"""traffic_light_color 순수 로직 테스트. cv2·ROS 없이 HSV 를 직접 넣어 돈다."""
import unittest

import numpy as np

from amet_perception.traffic_light_color import (
    GREEN, RED, UNKNOWN, YELLOW, classify,
)


def hsv_patch(h, s, v, size=10, lit_fraction=1.0):
    """``size x size`` HSV 패치. 나머지는 꺼진 하우징처럼 어둡게 둔다."""
    img = np.zeros((size, size, 3), dtype=np.uint8)
    n = max(1, int(round(size * size * lit_fraction)))
    img.reshape(-1, 3)[:n] = (h, s, v)
    return img


class ClassifyTest(unittest.TestCase):
    def _call(self, hsv):
        # roi_bgr 은 크기 확인에만 쓰이므로 같은 shape 의 더미를 준다.
        return classify(np.zeros_like(hsv), hsv=hsv)

    def test_green_lamp(self):
        state, conf = self._call(hsv_patch(60, 254, 252))
        self.assertEqual(state, GREEN)
        self.assertGreater(conf, 0.9)

    def test_red_lamp_at_hue_zero(self):
        self.assertEqual(self._call(hsv_patch(0, 254, 252))[0], RED)

    def test_red_lamp_wraps_around_180(self):
        """빨강은 색상환 0 을 감싼다. 한쪽만 보면 절반을 놓친다."""
        self.assertEqual(self._call(hsv_patch(179, 254, 252))[0], RED)

    def test_yellow_lamp(self):
        self.assertEqual(self._call(hsv_patch(25, 254, 252))[0], YELLOW)

    def test_unlit_housing_is_unknown(self):
        """꺼진 등은 어둡고 채도가 없다. 예전 HMAAC 코드는 여기서 Red 를 냈다."""
        self.assertEqual(self._call(hsv_patch(0, 5, 20))[0], UNKNOWN)

    def test_too_few_lit_pixels_is_unknown(self):
        self.assertEqual(
            self._call(hsv_patch(60, 254, 252, size=20, lit_fraction=0.01))[0], UNKNOWN)

    def test_tiny_box_is_unknown(self):
        """몇 화소짜리 먼 신호등은 색을 믿지 않는다."""
        self.assertEqual(self._call(hsv_patch(60, 254, 252, size=4))[0], UNKNOWN)

    def test_ambiguous_mix_is_unknown(self):
        """적·녹이 반반이면 판정하지 않는다 — 잘못된 GO 는 10 초 패널티다."""
        img = hsv_patch(60, 254, 252, size=10)
        img.reshape(-1, 3)[:50] = (0, 254, 252)
        self.assertEqual(self._call(img)[0], UNKNOWN)

    def test_desaturated_lamp_needs_lower_threshold(self):
        """기본 임계는 **시뮬 기준**이다 — 잔디(S 64,V 119)를 배제하려면 높아야 한다.

        실차 램프는 더 흐릴 수 있으므로 임계를 파라미터로 뺐다. 08-25 에 실차 프레임으로
        다시 잡는다. 기본값으로는 걸러지고, 낮추면 잡힌다는 것을 여기서 못 박는다.
        """
        dim = hsv_patch(60, 60, 120)
        self.assertEqual(self._call(dim)[0], UNKNOWN, "기본(시뮬) 임계에서는 배제")
        state, _ = classify(np.zeros_like(dim), hsv=dim,
                            min_saturation=40, min_value=70)
        self.assertEqual(state, GREEN, "임계를 낮추면 잡힌다")

    def test_center_crop_drops_background_at_edges(self):
        """박스가 하우징보다 넓어 좌우에 배경이 들어온다. 가운데만 본다."""
        img = np.zeros((10, 20, 3), dtype=np.uint8)
        img[:, :6] = (40, 200, 200)      # 왼쪽 가장자리에 노란 배경
        img[:, 6:14] = (60, 254, 252)    # 가운데 초록 램프
        img[:, 14:] = (40, 200, 200)     # 오른쪽 가장자리
        self.assertEqual(self._call(img)[0], GREEN)


class StateFilterTest(unittest.TestCase):
    """확정은 보수적으로 — 잘못된 GO 는 10 초 패널티다."""

    def test_requires_consecutive_frames(self):
        from amet_perception.traffic_light_color import StateFilter
        f = StateFilter(3)
        self.assertEqual(f.update(GREEN), UNKNOWN)
        self.assertEqual(f.update(GREEN), UNKNOWN)
        self.assertEqual(f.update(GREEN), GREEN, "3 프레임째 확정")

    def test_single_glitch_does_not_flip(self):
        from amet_perception.traffic_light_color import StateFilter
        f = StateFilter(3)
        for _ in range(3):
            f.update(RED)
        self.assertEqual(f.update(GREEN), RED, "한 프레임 튀어도 유지")
        self.assertEqual(f.update(RED), RED)

    def test_sustained_change_flips(self):
        from amet_perception.traffic_light_color import StateFilter
        f = StateFilter(3)
        for _ in range(3):
            f.update(RED)
        for _ in range(2):
            f.update(GREEN)
        self.assertEqual(f.update(GREEN), GREEN)

    def test_empty_roi(self):
        self.assertEqual(classify(np.zeros((0, 0, 3), np.uint8))[0], UNKNOWN)


if __name__ == "__main__":
    unittest.main()


class ClassifyDetailTest(unittest.TestCase):
    """실차에서 임계를 다시 잡으려면 '왜 UNKNOWN 인가'를 알아야 한다."""

    def _call(self, hsv):
        from amet_perception.traffic_light_color import classify_detail
        return classify_detail(np.zeros_like(hsv), hsv=hsv)

    def test_ok_reports_ratios(self):
        state, conf, d = self._call(hsv_patch(60, 254, 252))
        self.assertEqual(state, GREEN)
        self.assertEqual(d["reason"], "ok")
        self.assertGreater(d["ratios"]["GREEN"], 0.9)
        self.assertGreater(d["led_pixels"], 0)

    def test_unlit_reports_no_lit_pixels(self):
        """임계가 높아서인지 색이 섞여서인지 구분돼야 대응이 갈린다."""
        _, _, d = self._call(hsv_patch(0, 5, 20))
        self.assertEqual(d["reason"], "no_lit_pixels")
        self.assertEqual(d["led_pixels"], 0)

    def test_ambiguous_reports_colors_ambiguous(self):
        img = hsv_patch(60, 254, 252, size=10)
        img.reshape(-1, 3)[:50] = (0, 254, 252)
        _, _, d = self._call(img)
        self.assertEqual(d["reason"], "colors_ambiguous")
        self.assertGreater(d["ratios"]["RED"], 0.3)

    def test_tiny_box_reports_box_too_small(self):
        _, _, d = self._call(hsv_patch(60, 254, 252, size=4))
        self.assertEqual(d["reason"], "box_too_small")

    def test_detail_is_json_serialisable(self):
        """진단 토픽으로 그대로 나간다."""
        import json
        _, _, d = self._call(hsv_patch(60, 254, 252))
        json.loads(json.dumps(d))

    def test_classify_matches_classify_detail(self):
        from amet_perception.traffic_light_color import classify, classify_detail
        img = hsv_patch(0, 254, 252)
        a = classify(np.zeros_like(img), hsv=img)
        b = classify_detail(np.zeros_like(img), hsv=img)
        self.assertEqual(a, b[:2])
