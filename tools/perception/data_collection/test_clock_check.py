"""clock_check 의 순수 판정 로직 테스트 (ROS 없이 돈다).

2026-08-24 에 정답 재발행 노드를 ``--params-file config/sim/system.yaml`` 없이 띄워
``use_sim_time`` 이 기본값 false 로 돌았다. 카메라는 시뮬 시계(3119 s), 정답 pose 는
시스템 시계(1787560227 s)로 찍혀 130 초 세션이 통째로 못 쓰게 됐다 — 자동 라벨도
``validate_sim.py`` 의 pose 매칭(60 ms 허용)도 전부 실패한다. 그 조건을 고정한다.

    python3 -m unittest discover -s tools/perception/data_collection -p 'test_*.py'
"""

import unittest

import clock_check as cc

SIM = 3119.095            # 시뮬 시계 (월드 기동 후 경과)
WALL = 1787560227.456     # 시스템 시계 (unix epoch)


class TestVerdict(unittest.TestCase):
    def test_same_clock(self):
        self.assertTrue(cc.verdict(SIM, SIM + 0.075).startswith("ok"))

    def test_frame_period_skew_is_ok(self):
        """카메라가 66.7 ms 주기라 100 ms 수준 차이는 정상이다."""
        self.assertTrue(cc.verdict(SIM, SIM + 0.12).startswith("ok"))

    def test_pose_on_wall_clock(self):
        v = cc.verdict(SIM, WALL)
        self.assertTrue(v.startswith("fail"), v)
        self.assertIn("정답이 시스템 시계", v)

    def test_camera_on_wall_clock(self):
        v = cc.verdict(WALL, SIM)
        self.assertTrue(v.startswith("fail"), v)
        self.assertIn("카메라가 시스템 시계", v)

    def test_both_wall_but_skewed(self):
        v = cc.verdict(WALL, WALL - 100.0)
        self.assertTrue(v.startswith("fail"), v)
        self.assertIn("두 시계가 어긋남", v)

    def test_missing_stamp_is_skip_not_fail(self):
        """토픽을 못 받은 것과 시계가 다른 것은 대응이 다르다."""
        self.assertTrue(cc.verdict(None, SIM).startswith("skip"))
        self.assertTrue(cc.verdict(SIM, None).startswith("skip"))
        self.assertTrue(cc.verdict(None, None).startswith("skip"))

    def test_threshold_is_configurable(self):
        self.assertTrue(cc.verdict(SIM, SIM + 6.0).startswith("fail"))
        self.assertTrue(cc.verdict(SIM, SIM + 6.0, max_skew_s=10.0).startswith("ok"))


if __name__ == "__main__":
    unittest.main()
