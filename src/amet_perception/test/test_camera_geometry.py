import math
import unittest

from amet_perception.camera_geometry import (
    MAX_ANGLE_DEG,
    SIGN_UNKNOWN,
    Axis,
    command_for_down_deg,
)

TOL = math.radians(1.0)


class CommandForDownDegTest(unittest.TestCase):
    def test_down_is_negative(self):
        """토픽 규약이 '+ 가 위쪽'이므로 아래 목표는 음수 명령이다."""
        self.assertAlmostEqual(command_for_down_deg(15.0), -math.radians(15.0))
        self.assertAlmostEqual(command_for_down_deg(20.0), -0.34906585, places=6)

    def test_zero_stays_zero(self):
        self.assertEqual(command_for_down_deg(0.0), 0.0)

    def test_beyond_servo_limit_is_rejected(self):
        with self.assertRaises(ValueError):
            command_for_down_deg(MAX_ANGLE_DEG + 0.1)
        with self.assertRaises(ValueError):
            command_for_down_deg(-MAX_ANGLE_DEG - 0.1)


class AxisSignResolutionTest(unittest.TestCase):
    def _axis(self, sign=SIGN_UNKNOWN):
        return Axis("tilt", "camera_tilt_joint", command_for_down_deg(15.0), sign)

    def test_resolves_positive_sign(self):
        """joint 가 명령과 같은 부호로 보고되면 sign=+1."""
        axis = self._axis()
        self.assertEqual(axis.update(command_for_down_deg(15.0), TOL), 1.0)
        self.assertTrue(axis.aligned(TOL))

    def test_resolves_negative_sign(self):
        """URDF 축이 반대라 joint 가 부호를 뒤집어 보고하는 경우 sign=-1."""
        axis = self._axis()
        self.assertEqual(axis.update(+math.radians(15.0), TOL), -1.0)
        self.assertTrue(axis.aligned(TOL))

    def test_unresolved_until_servo_arrives(self):
        """서보가 아직 0 에 있으면 어느 부호인지 알 수 없고 정합도 아니다."""
        axis = self._axis()
        self.assertIsNone(axis.update(0.0, TOL))
        self.assertEqual(axis.sign, SIGN_UNKNOWN)
        self.assertIsNone(axis.expected_joint())
        self.assertFalse(axis.aligned(TOL))

    def test_sign_resolved_only_once(self):
        axis = self._axis()
        self.assertEqual(axis.update(command_for_down_deg(15.0), TOL), 1.0)
        self.assertIsNone(axis.update(command_for_down_deg(15.0), TOL))

    def test_zero_target_never_resolves(self):
        """pan 목표가 0 이면 두 부호가 구분되지 않는다."""
        axis = Axis("pan", "camera_pan_joint", 0.0)
        self.assertIsNone(axis.update(0.0, TOL))
        self.assertEqual(axis.sign, SIGN_UNKNOWN)

    def test_forced_sign_skips_resolution(self):
        axis = self._axis(sign=-1.0)
        self.assertIsNone(axis.update(+math.radians(15.0), TOL))
        self.assertEqual(axis.sign, -1.0)
        self.assertTrue(axis.aligned(TOL))

    def test_invalid_sign_rejected(self):
        with self.assertRaises(ValueError):
            Axis("tilt", "camera_tilt_joint", -0.26, sign=2.0)


class AxisAlignmentTest(unittest.TestCase):
    def test_reset_to_zero_is_detected_as_misaligned(self):
        """월드 리셋으로 서보가 0 으로 돌아가면 정합이 깨져야 한다."""
        axis = Axis("tilt", "camera_tilt_joint", command_for_down_deg(15.0), sign=-1.0)
        axis.update(+math.radians(15.0), TOL)
        self.assertTrue(axis.aligned(TOL))

        axis.update(0.0, TOL)
        self.assertFalse(axis.aligned(TOL))

    def test_within_tolerance_counts_as_aligned(self):
        axis = Axis("tilt", "camera_tilt_joint", command_for_down_deg(15.0), sign=-1.0)
        axis.update(math.radians(15.4), TOL)
        self.assertTrue(axis.aligned(TOL))
        axis.update(math.radians(16.5), TOL)
        self.assertFalse(axis.aligned(TOL))

    def test_zero_target_aligns_without_sign(self):
        """pan 목표가 0 이면 부호를 판별할 수 없다. 그래도 정합으로 인정돼야 한다.

        실측 회귀: 부호 미확정이면 aligned() 가 항상 False 가 되어 locked 이 영원히
        서지 않았다 (2026-08-20 시뮬 실행에서 발견).
        """
        axis = Axis("pan", "camera_pan_joint", 0.0)
        axis.update(math.radians(0.12), TOL)
        self.assertEqual(axis.sign, SIGN_UNKNOWN)
        self.assertTrue(axis.aligned(TOL))
        self.assertNotIn("미확정", axis.describe())

    def test_zero_target_rejects_large_deviation(self):
        axis = Axis("pan", "camera_pan_joint", 0.0)
        axis.update(math.radians(5.0), TOL)
        self.assertFalse(axis.aligned(TOL))

    def test_no_observation_is_not_aligned(self):
        axis = Axis("tilt", "camera_tilt_joint", command_for_down_deg(15.0), sign=-1.0)
        self.assertFalse(axis.aligned(TOL))
        self.assertIn("미수신", axis.describe())


if __name__ == "__main__":
    unittest.main()
