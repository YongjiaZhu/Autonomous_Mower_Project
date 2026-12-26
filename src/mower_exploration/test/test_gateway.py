"""Run without ROS2: python3 -m unittest discover -s src/mower_exploration/test -v"""
import unittest
import numpy as np
from mower_exploration.gateway import choose_gateway_step
from mower_exploration.frontiers import inflated_safe, reachable_distances


class GatewayTests(unittest.TestCase):
    def setUp(self):
        # Partition blocks two lawns except a 2.2 m wide opening at x=0.
        self.res = .10
        self.grid = np.zeros((150, 150), dtype=np.int16)
        self.grid[69:72, :] = 100
        self.grid[69:72, 64:86] = 0
        self.origin = (-7.5, -7.0, 0.0)

    def test_approach_gateway(self):
        goal = choose_gateway_step(self.grid, self.res, (75, 24), self.origin,
                                   gateway_x=0., gateway_y=0., clearance_m=.42)
        self.assertIsNotNone(goal)
        self.assertEqual(goal[2], 'GATE_APPROACH')
        self.assertAlmostEqual(goal[0], 0., delta=.35)
        self.assertLess(goal[1], 0.)

    def test_center_gateway(self):
        goal = choose_gateway_step(self.grid, self.res, (75, 60), self.origin,
                                   gateway_x=0., gateway_y=0., clearance_m=.42)
        self.assertIsNotNone(goal)
        self.assertEqual(goal[2], 'GATE_CENTER')

    def test_exits_to_opposite_lawn(self):
        goal = choose_gateway_step(self.grid, self.res, (75, 79), self.origin,
                                   gateway_x=0., gateway_y=0., clearance_m=.42)
        self.assertIsNotNone(goal)
        self.assertEqual(goal[2], 'GATE_EXIT')
        self.assertGreater(goal[1], 0.6)

    def test_blocked_gate_never_routes_through_obstacle(self):
        self.grid[69:72, 64:86] = 100
        safe = inflated_safe(self.grid, self.res, .42)
        reach = reachable_distances(safe, 75, 60)
        self.assertTrue(np.all(reach[90:120, 30:120] < 0))
        # The stage must not choose a free cell beyond the closed wall.
        proposed = choose_gateway_step(self.grid, self.res, (75,60), self.origin,
                                       gateway_x=0., gateway_y=0., clearance_m=.42)
        self.assertTrue(proposed is None or proposed[1] < 0.)

    def test_unknown_gate_not_traversable(self):
        self.grid[69:72,64:86] = -1
        safe = inflated_safe(self.grid, self.res, .42)
        reach = reachable_distances(safe, 75, 60)
        self.assertTrue(np.all(reach[90:120, 30:120] < 0))


if __name__ == '__main__':
    unittest.main()
