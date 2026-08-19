import unittest

from amet_planning.logic import calculate_motion


class PlanningLogicTest(unittest.TestCase):
    def test_disabled_motion_returns_stop(self):
        speed, steering = calculate_motion(
            valid=True,
            enabled=False,
            lateral_error=0.0,
            heading_error=0.0,
            target_speed=0.3,
            lateral_gain=0.8,
            heading_gain=1.0,
        )
        self.assertEqual(speed, 0.0)
        self.assertEqual(steering, 0.0)

    def test_valid_state_produces_command(self):
        speed, steering = calculate_motion(
            valid=True,
            enabled=True,
            lateral_error=0.25,
            heading_error=-0.1,
            target_speed=0.3,
            lateral_gain=0.8,
            heading_gain=1.0,
        )
        self.assertEqual(speed, 0.3)
        self.assertAlmostEqual(steering, -0.1)


if __name__ == "__main__":
    unittest.main()
