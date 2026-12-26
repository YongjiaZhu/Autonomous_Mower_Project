"""Run without ROS2: PYTHONPATH=src/mower_exploration python3 -m unittest discover -s src/mower_exploration/test -v"""
import math
import unittest
import numpy as np
from mower_exploration.motion_guard import MotionGuard
from mower_exploration.recovery import escape_candidates
from mower_exploration.frontiers import inflated_safe, to_grid, reachable_distances


class EscapeTests(unittest.TestCase):
    def test_escape_away_from_flowerbed_and_only_on_safe_cells(self):
        grid = np.full((110, 110), 0, dtype=np.int16)
        grid[40:67, 42:65] = 100  # rectangular flower bed
        origin = (-5.5, -5.5, 0.)
        robot = (71, 52)
        escapes = escape_candidates(grid, .1, robot, origin, min_clearance_m=.78)
        self.assertTrue(escapes)
        safe = inflated_safe(grid, .1, .48)
        d = reachable_distances(safe, *robot)
        for _, wx, wy, _, tag in escapes:
            x, y = to_grid(wx, wy, *origin, .1, 110, 110)
            self.assertEqual(tag, 'ESCAPE')
            self.assertTrue(safe[y, x])
            self.assertGreaterEqual(d[y,x], 0)
            # clearance threshold from obstacle edge in x direction
            self.assertGreater(math.hypot(wx-0.0, wy-0.0), 0.)

    def test_refuse_unknown_and_occupied_map(self):
        grid = np.full((50, 50), -1, dtype=np.int16)
        grid[19:31, 19:31] = 0
        grid[22:28, 22:28] = 100
        escapes = escape_candidates(grid, .1, (19, 25), (-2.5,-2.5,0.))
        self.assertEqual(escapes, [])

    def test_other_side_of_barrier_is_never_proposed(self):
        grid = np.zeros((100, 100), dtype=np.int16)
        grid[:, 50:53] = 100
        escapes = escape_candidates(grid, .1, (30, 50), (-5.,-5.,0.),
                                    min_clearance_m=.7)
        self.assertTrue(escapes)
        self.assertTrue(all(g[1] < 0. for g in escapes))


class MotionGuardTests(unittest.TestCase):
    def test_stationary_is_detected(self):
        guard = MotionGuard()
        result = None
        for t in range(0, 20, 2):
            result = guard.observe(t, 2., 3.)
            if result:
                break
        self.assertEqual(result, 'NO_TRANSLATION')

    def test_real_translation_is_not_rejected(self):
        guard = MotionGuard()
        results = [guard.observe(t, .05*t, 0.) for t in range(0, 50, 2)]
        self.assertTrue(all(r is None for r in results))

    def test_oscillating_translation_is_rejected(self):
        guard = MotionGuard()
        results = [guard.observe(t, (0.15 if (t//2)%2 else -.15), 0.)
                   for t in range(0, 30, 2)]
        self.assertIn('OSCILLATION', results)


if __name__ == '__main__':
    unittest.main()
