"""V5.2 offline tests: a planning failure must not be misread as entrapment."""
import unittest
from mower_exploration.motion_guard import should_escape_after_failure

class RecoveryDecisionTests(unittest.TestCase):
    def test_rejected_goal_without_motion_is_not_a_trap(self):
        self.assertFalse(should_escape_after_failure(
            stuck_guard_triggered=False, goal_duration_s=0.2,
            net_displacement_m=0., stuck_timeout_s=12., stuck_min_displacement_m=.18))

    def test_quick_path_abort_is_not_a_trap(self):
        self.assertFalse(should_escape_after_failure(
            stuck_guard_triggered=False, goal_duration_s=5.,
            net_displacement_m=.1, stuck_timeout_s=12., stuck_min_displacement_m=.18))

    def test_long_stationary_failure_requires_retreat(self):
        self.assertTrue(should_escape_after_failure(
            stuck_guard_triggered=False, goal_duration_s=25.,
            net_displacement_m=.01, stuck_timeout_s=12., stuck_min_displacement_m=.18))

    def test_stall_detector_flag_requires_retreat(self):
        self.assertTrue(should_escape_after_failure(
            stuck_guard_triggered=True, goal_duration_s=5.,
            net_displacement_m=None, stuck_timeout_s=12., stuck_min_displacement_m=.18))

    def test_moving_robot_can_retry_without_forced_retreat(self):
        self.assertFalse(should_escape_after_failure(
            stuck_guard_triggered=False, goal_duration_s=31.,
            net_displacement_m=1.3, stuck_timeout_s=12., stuck_min_displacement_m=.18))

    def test_missing_tf_does_not_invent_entrapment(self):
        self.assertFalse(should_escape_after_failure(
            stuck_guard_triggered=False, goal_duration_s=31.,
            net_displacement_m=None, stuck_timeout_s=12., stuck_min_displacement_m=.18))

if __name__ == '__main__': unittest.main()
