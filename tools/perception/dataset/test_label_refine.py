"""label_refine 테스트. 합성 이미지로 cv2 만 써서 돈다."""
import unittest

import numpy as np

from label_refine import housing_mask, refine_bbox

import cv2


def scene(box, housing, lamp=None, size=(120, 160)):
    """어두운 하우징(과 램프)을 그린 밝은 배경 프레임."""
    img = np.full((size[0], size[1], 3), 120, dtype=np.uint8)   # 잔디처럼 중간 밝기
    hx0, hy0, hx1, hy1 = housing
    img[hy0:hy1, hx0:hx1] = (5, 5, 5)                            # 하우징: 거의 검정
    if lamp:
        lx0, ly0, lx1, ly1 = lamp
        img[ly0:ly1, lx0:lx1] = (0, 255, 0)                      # 점등 램프
    return img, box


class HousingMaskTest(unittest.TestCase):
    def test_dark_housing_and_lamp_both_included(self):
        img, _ = scene(None, (40, 30, 60, 80), lamp=(45, 55, 55, 70))
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        m = housing_mask(img, hsv)
        self.assertTrue(m[35, 50], "하우징이 마스크에 있어야 한다")
        self.assertTrue(m[60, 50], "점등 램프도 같은 덩어리여야 박스가 램프를 덮는다")
        self.assertFalse(m[10, 10], "밝은 배경은 빠져야 한다")


class RefineBboxTest(unittest.TestCase):
    def test_shrinks_oversized_box_to_housing(self):
        """투영 박스가 하우징보다 넓을 때 실제 실루엣으로 좁아진다."""
        img, _ = scene(None, (40, 30, 60, 80), lamp=(45, 55, 55, 70))
        out, why = refine_bbox(img, (30.0, 28.0, 72.0, 82.0))
        self.assertEqual(why, "ok")
        self.assertAlmostEqual(out[0], 40, delta=1)
        self.assertAlmostEqual(out[2], 59, delta=1)

    def test_corrects_sideways_offset(self):
        """seed 가 옆으로 밀려 있어도 하우징을 찾아낸다 — 관측된 좌우 치우침이 이것이다."""
        img, _ = scene(None, (40, 30, 60, 80))
        out, why = refine_bbox(img, (48.0, 30.0, 68.0, 80.0))
        self.assertEqual(why, "ok")
        self.assertAlmostEqual((out[0] + out[2]) / 2, 49.5, delta=2)

    def test_no_object_falls_back(self):
        """어두운 것이 없으면 None — 호출자가 투영 박스를 그대로 쓴다."""
        img = np.full((120, 160, 3), 120, dtype=np.uint8)
        out, why = refine_bbox(img, (40.0, 30.0, 60.0, 80.0))
        self.assertIsNone(out)
        self.assertEqual(why, "no_component")

    def test_rejects_when_component_far_larger_than_seed(self):
        """배경과 병합되면(예: 어두운 벽) 버린다. 사유가 남아야 실차에서 고칠 수 있다."""
        img, _ = scene(None, (10, 10, 150, 110))     # 창을 가득 채우는 어두운 영역
        out, why = refine_bbox(img, (60.0, 50.0, 70.0, 70.0))
        self.assertIsNone(out)
        self.assertEqual(why, "size_mismatch")

    def test_finds_housing_when_projection_is_off(self):
        """**투영이 박스 폭만큼 빗나가도 잡아야 한다.**

        예전에는 박스 중심에 seed 를 찍어서, 투영이 어긋나면 seed 가 배경에 떨어져
        실패했다(2026-08-24 실측: 라벨 (321,132) vs 실제 (328.5,128.5)).
        """
        img, _ = scene(None, (48, 30, 68, 80))          # 하우징이 오른쪽으로 8 px 밀려 있다
        out, why = refine_bbox(img, (40.0, 30.0, 60.0, 80.0))
        self.assertEqual(why, "ok")
        self.assertAlmostEqual((out[0] + out[2]) / 2, 57.5, delta=2)

    def test_prefers_size_matched_candidate_over_bigger_one(self):
        """창 안에는 콘도 들어온다 — '가장 큰 것' 을 고르면 콘을 잡는다."""
        img, _ = scene(None, (40, 30, 60, 80))
        img[20:110, 100:150] = (5, 5, 5)                # 훨씬 큰 다른 덩어리
        out, why = refine_bbox(img, (40.0, 30.0, 60.0, 80.0))
        self.assertEqual(why, "ok")
        self.assertLess(out[0], 70, "가까이 있고 크기가 맞는 쪽을 골라야 한다")

    def test_degenerate_seed(self):
        img = np.zeros((120, 160, 3), dtype=np.uint8)
        self.assertEqual(refine_bbox(img, (10.0, 10.0, 10.0, 10.0))[1], "seed_too_small")

    def test_accepts_prepared_hsv(self):
        """프레임당 한 번만 변환하도록 HSV 를 넘길 수 있다."""
        img, _ = scene(None, (40, 30, 60, 80))
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        self.assertEqual(refine_bbox(img, (30.0, 28.0, 72.0, 82.0), hsv=hsv)[1], "ok")


if __name__ == "__main__":
    unittest.main()
