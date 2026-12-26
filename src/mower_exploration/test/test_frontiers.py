import math
import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mower_exploration.frontiers import (
    to_grid, to_world, inflated_safe, frontier_mask, select_goals)


class FrontierTests(unittest.TestCase):
    def test_world_grid_roundtrip(self):
        origin = (-2.3, -1.2, math.pi/4)
        x, y = to_world(12, 15, *origin, .1)
        self.assertEqual(to_grid(x, y, *origin, .1, 120, 120), (12, 15))

    def test_no_goal_inside_obstacle_or_unknown(self):
        a = np.full((150,150), -1, dtype=np.int16)
        a[32:118, 32:118] = 0
        a[70:84, 82:90] = 100
        goals = select_goals(a, .1, (70,70), (-7.0,-7.0,0))
        self.assertGreater(len(goals),0)
        safe = inflated_safe(a,.1, .46)
        for _, wx, wy, _ in goals:
            idx = to_grid(wx, wy, -7.0, -7.0, 0, .1, 150, 150)
            self.assertTrue(safe[idx[1], idx[0]])

    def test_no_frontiers_all_known(self):
        a = np.zeros((50,50), dtype=np.int16)
        goals = select_goals(a,.1,(25,25),(-2.5,-2.5,0))
        self.assertEqual(goals, [])

    def test_reject_near_block(self):
        a = np.full((100,100), -1, dtype=np.int16)
        a[10:90,10:90] = 0
        a[30:70,50:53] = 100
        goals = select_goals(a,.1,(30,50),(-5,-5,0), rejected_world=[(0,0)])
        self.assertTrue(all(math.hypot(x,y)>=1.0 for _,x,y,_ in goals))


if __name__ == '__main__':
    unittest.main()
