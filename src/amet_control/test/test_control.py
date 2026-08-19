import unittest

from amet_control.limits import clamp_value


class ControlLimitsTest(unittest.TestCase):
    def test_value_is_clamped(self):
        self.assertEqual(clamp_value(2.0, 0.5), 0.5)
        self.assertEqual(clamp_value(-3.0, 1.0), -1.0)

    def test_negative_limit_is_rejected(self):
        with self.assertRaises(ValueError):
            clamp_value(0.0, -1.0)


if __name__ == "__main__":
    unittest.main()
