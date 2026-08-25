"""안정화기가 진짜 튐만 막고 진짜 움직임은 통과시키는지."""
import unittest

from amet_perception import path_stability
from amet_perception.opencv import bev


def points(offset_m, x_from=0.2, x_to=1.0, count=9):
    """전방으로 곧게 뻗은 무게중심 표본. 좌우 오프셋만 준다."""
    step = (x_to - x_from) / (count - 1)
    return [bev.MetricPoint(x_from + step * i, offset_m) for i in range(count)]


def straight(offset_m):
    """상수 곡선(직선)과 그 구간."""
    return [0.0, 0.0, offset_m], (0.2, 1.0)


class PathStabiliserTest(unittest.TestCase):
    def setUp(self):
        self.stabiliser = path_stability.PathStabiliser()

    def test_first_frame_is_always_accepted(self):
        """비교할 직전 프레임이 없다 — 막을 근거가 없으면 통과시킨다."""
        coefficients, _range, status = self.stabiliser.update(
            *straight(0.0), points(0.0))
        self.assertEqual(status, "no_reference")
        self.assertAlmostEqual(coefficients[-1], 0.0)

    def test_real_motion_passes(self):
        """차선과 무게중심이 **함께** 움직이면 도로가 움직인 것이다."""
        self.stabiliser.update(*straight(0.0), points(0.0))
        _c, _r, status = self.stabiliser.update(*straight(0.04), points(0.04))
        self.assertEqual(status, "accepted")

    def test_lane_jump_without_road_motion_is_corrected(self):
        """차선만 20 cm 튀고 도로는 가만히 — 실측에서 본 바로 그 모양이다."""
        self.stabiliser.update(*straight(0.0), points(0.0))
        coefficients, _r, status = self.stabiliser.update(
            *straight(0.20), points(0.0))
        self.assertEqual(status, "corrected")
        self.assertAlmostEqual(coefficients[-1], 0.0, places=6,
                               msg="직전 곡선이 유지돼야 한다")

    def test_correction_follows_the_road_not_the_stale_value(self):
        """직전 값을 그냥 붙들면 차가 나아가는 동안 값이 낡는다.

        무게중심이 3 cm 움직였으면 고쳐진 곡선도 3 cm 움직여야 한다.
        """
        self.stabiliser.update(*straight(0.0), points(0.0))
        coefficients, _r, status = self.stabiliser.update(
            *straight(0.30), points(0.03))
        self.assertEqual(status, "corrected")
        self.assertAlmostEqual(coefficients[-1], 0.03, places=6)

    def test_shift_is_capped(self):
        """무게중심 자체가 튀면 그걸 그대로 따라가면 안 된다."""
        self.stabiliser.update(*straight(0.0), points(0.0))
        coefficients, _r, _s = self.stabiliser.update(
            *straight(0.50), points(0.40))
        self.assertLessEqual(abs(coefficients[-1]), path_stability.MAX_SHIFT_M + 1e-9)

    def test_persistent_disagreement_eventually_gives_in(self):
        """계속 어긋나면 막고 있는 쪽이 틀렸을 수 있다.

        트랙이 정말 바뀌었는데 영원히 막으면 낡은 곡선을 붙들고 이탈한다.
        """
        self.stabiliser.update(*straight(0.0), points(0.0))
        statuses = [self.stabiliser.update(*straight(0.20), points(0.0))[2]
                    for _ in range(path_stability.MAX_CONSECUTIVE_REJECTS + 1)]
        self.assertEqual(statuses[-1], "forced")
        self.assertEqual(statuses.count("corrected"),
                         path_stability.MAX_CONSECUTIVE_REJECTS)

    def test_reject_counter_resets_after_a_good_frame(self):
        """한 번 받아들이면 다시 처음부터 막을 수 있어야 한다."""
        self.stabiliser.update(*straight(0.0), points(0.0))
        for _ in range(path_stability.MAX_CONSECUTIVE_REJECTS - 1):
            self.stabiliser.update(*straight(0.20), points(0.0))
        self.stabiliser.update(*straight(0.0), points(0.0))
        _c, _r, status = self.stabiliser.update(*straight(0.20), points(0.0))
        self.assertEqual(status, "corrected", "센 값이 초기화돼야 한다")

    def test_bias_between_the_two_signals_does_not_trigger(self):
        """무게중심은 치우쳐 있다. 그 치우침은 **차분에서 상쇄돼야** 한다.

        치우침을 튐으로 오인하면 정상 프레임을 계속 버리게 된다.
        """
        self.stabiliser.update(*straight(0.0), points(0.10))
        _c, _r, status = self.stabiliser.update(*straight(0.02), points(0.12))
        self.assertEqual(status, "accepted")

    def test_missing_curve_reports_and_forgets(self):
        """곡선이 없으면 만들어 낼 것이 없다. 다음 프레임을 첫 프레임처럼 본다."""
        self.stabiliser.update(*straight(0.0), points(0.0))
        _c, _r, status = self.stabiliser.update(None, None, points(0.0))
        self.assertEqual(status, "no_curve")
        _c, _r, status = self.stabiliser.update(*straight(0.50), points(0.0))
        self.assertEqual(status, "no_reference", "기준이 사라졌으니 막지 않는다")

    def test_no_centroid_means_no_gate(self):
        """무게중심이 없으면 비교할 수 없다 — 근거 없이 막지 않는다."""
        self.stabiliser.update(*straight(0.0), points(0.0))
        _c, _r, status = self.stabiliser.update(*straight(0.50), [])
        self.assertEqual(status, "no_reference")

    def test_check_point_moves_into_the_overlap(self):
        """0.5 m 로 못 박으면 곡선이 거기까지 안 닿는 프레임에서 검사가 빠진다.

        실차에서 20~55% 가 그랬다. 겹치는 데로 옮겨서 검사가 살아 있어야 한다.
        """
        near = ([0.0, 0.0, 0.0], (0.2, 0.35))  # 0.5 m 를 포함하지 않는다
        self.stabiliser.update(*near, points(0.0, x_from=0.2, x_to=0.35))
        jumped = ([0.0, 0.0, 0.20], (0.2, 0.35))
        _c, _r, status = self.stabiliser.update(
            *jumped, points(0.0, x_from=0.2, x_to=0.35))
        self.assertEqual(status, "corrected", "0.35 m 에서라도 검사돼야 한다")

    def test_no_overlap_means_no_gate(self):
        """정말 겹치는 데가 없으면 비교할 수 없다 — 외삽해서 막지 않는다."""
        near = ([0.0, 0.0, 0.0], (0.2, 0.35))
        self.stabiliser.update(*near, points(0.0, x_from=0.2, x_to=0.35))
        far = ([0.0, 0.0, 0.20], (0.9, 1.2))
        _c, _r, status = self.stabiliser.update(
            *far, points(0.0, x_from=0.9, x_to=1.2))
        self.assertEqual(status, "no_reference")

    def test_curvature_survives_a_correction(self):
        """옆으로 밀 뿐이다 — 곡률까지 바꾸면 코너가 펴진다."""
        curved = ([0.5, 0.0, 0.0], (0.2, 1.0))
        self.stabiliser.update(*curved, points(0.0))
        coefficients, _r, status = self.stabiliser.update(
            ([0.5, 0.0, 0.30]), (0.2, 1.0), points(0.0))
        self.assertEqual(status, "corrected")
        self.assertAlmostEqual(coefficients[0], 0.5, msg="2 차항이 보존돼야 한다")

    def test_reset_clears_history(self):
        self.stabiliser.update(*straight(0.0), points(0.0))
        self.stabiliser.reset()
        _c, _r, status = self.stabiliser.update(*straight(0.50), points(0.0))
        self.assertEqual(status, "no_reference")


if __name__ == "__main__":
    unittest.main()
