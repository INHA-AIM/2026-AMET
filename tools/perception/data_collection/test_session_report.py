"""session_report 의 순수 판정 로직 테스트 (ROS·bag 없이 돈다).

    python3 -m unittest discover -s tools/perception/data_collection -p 'test_*.py'
"""

import math
import unittest

import session_report as sr


def circle(radius, n=360, ccw=True, start=0.0, span=2 * math.pi):
    """반지름 radius 의 원을 n 등분해 [(t, x, y, yaw)] 로 만든다."""
    points = []
    for i in range(n + 1):
        frac = i / n
        a = start + (span * frac if ccw else -span * frac)
        points.append((frac, radius * math.cos(a), radius * math.sin(a),
                       a + (math.pi / 2 if ccw else -math.pi / 2)))
    return points


class TestPathSummary(unittest.TestCase):
    def test_full_ccw_circle(self):
        r = 3.0
        s = sr.path_summary(circle(r))
        self.assertAlmostEqual(s["path_m"], 2 * math.pi * r, places=2)
        self.assertAlmostEqual(s["area_m2"], math.pi * r * r, places=1)
        self.assertEqual(s["direction"], "CCW")
        self.assertAlmostEqual(s["turned_deg"], 360.0, places=0)

    def test_clockwise_is_negative_area(self):
        s = sr.path_summary(circle(3.0, ccw=False))
        self.assertLess(s["area_m2"], 0)
        self.assertEqual(s["direction"], "CW")
        self.assertAlmostEqual(s["turned_deg"], -360.0, places=0)

    def test_half_lap_flagged_by_fraction(self):
        """반 바퀴는 면적이 확 줄어든다 — 이게 '완주했나' 판정의 근거다."""
        full = sr.path_summary(circle(3.365))          # 면적 약 35.6 m2
        half = sr.path_summary(circle(3.365, span=math.pi))
        self.assertGreater(full["lap_fraction"], 0.95)
        self.assertLess(half["lap_fraction"], 0.9)

    def test_yaw_wraparound_does_not_inflate_turning(self):
        """+pi 를 넘어갈 때 -2pi 로 튀는 것을 걷어내는지."""
        pts = [(0.0, 0, 0, 3.0), (1.0, 1, 0, -3.0)]    # 실제로는 +0.283 rad 회전
        self.assertAlmostEqual(sr.path_summary(pts)["turned_deg"],
                               math.degrees(2 * math.pi - 6.0), places=3)

    def test_speed(self):
        pts = [(0.0, 0, 0, 0.0), (2.0, 1.0, 0, 0.0)]
        self.assertAlmostEqual(sr.path_summary(pts)["speed_mps"], 0.5, places=6)

    def test_too_few_points(self):
        self.assertIsNone(sr.path_summary([]))
        self.assertIsNone(sr.path_summary([(0.0, 0, 0, 0.0)]))


class TestNearCounts(unittest.TestCase):
    def test_counts_are_cumulative(self):
        pts = [(0.0, 0.0, 0.0, 0.0), (1.0, 0.4, 0.0, 0.0), (2.0, 2.5, 0.0, 0.0)]
        closest, counts = sr.near_counts(pts, (0.0, 0.0), bands=(0.5, 1.0, 3.0))
        self.assertAlmostEqual(closest, 0.0)
        self.assertEqual(counts[0.5], 2)      # 0.0 과 0.4
        self.assertEqual(counts[1.0], 2)
        self.assertEqual(counts[3.0], 3)

    def test_no_approach(self):
        pts = [(0.0, 10.0, 10.0, 0.0)]
        closest, counts = sr.near_counts(pts, (0.0, 0.0), bands=(1.0,))
        self.assertGreater(closest, 14.0)
        self.assertEqual(counts[1.0], 0)


if __name__ == "__main__":
    unittest.main()
