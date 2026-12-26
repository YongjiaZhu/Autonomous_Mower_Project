import unittest
from mower_exploration.operator_logic import step_forward_speed

class TestManualSpeedButtons(unittest.TestCase):
    def test_initial_acceleration(self):
        self.assertEqual(step_forward_speed(0.10, +1), 0.12)
        self.assertEqual(step_forward_speed(0.12, +1), 0.14)
    def test_deceleration(self):
        self.assertEqual(step_forward_speed(0.16, -1), 0.14)
    def test_bounds(self):
        self.assertEqual(step_forward_speed(0.20, +1), 0.20)
        self.assertEqual(step_forward_speed(0.08, -1), 0.08)
    def test_no_change(self):
        self.assertEqual(step_forward_speed(0.10, 0), 0.10)

if __name__ == '__main__':
    unittest.main()
