import unittest
from mower_exploration.efficiency import goal_time_budget, progress_level


class TestEfficiency(unittest.TestCase):
    def test_near_goal_faster_timeout(self):
        self.assertLess(goal_time_budget(1.0), goal_time_budget(9.0))

    def test_long_goal_capped(self):
        self.assertEqual(goal_time_budget(100), 115.)

    def test_no_zero_speed(self):
        with self.assertRaises(ValueError):
            goal_time_budget(1, nominal_speed=0)

    def test_target_is_review_not_finish(self):
        self.assertEqual(progress_level('EXPLORING', 89, 85), 'TARGET_REACHED_REVIEW')
        self.assertEqual(progress_level('STOPPED', 50, 85), 'REVIEW_REQUIRED')

if __name__ == '__main__':
    unittest.main()
