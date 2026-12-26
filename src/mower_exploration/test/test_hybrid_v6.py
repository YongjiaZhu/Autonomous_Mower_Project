"""Synthetic occupancy grids for V6 (pure-python, no Gazebo required)."""
import math
import unittest
import numpy as np

from mower_exploration.hybrid_sweep import (
    SweepStrategy, select_gap_goals, _line_safe)
from mower_exploration.frontiers import (
    inflated_safe, to_grid, reachable_distances)


class HybridMappingTests(unittest.TestCase):
    def setUp(self):
        self.res = .1
        self.origin = (-9., -7., 0.)
        self.grid = np.full((140, 180), -1, dtype=np.int16)
        self.grid[10:130, 10:110] = 0

    def check_safe_connected(self, grid, robot, candidates, clearance=.5):
        safe = inflated_safe(grid, .1, clearance)
        dist = reachable_distances(safe, *robot, max_seed_cells=6)
        for p in candidates:
            cell = to_grid(p[1], p[2], *self.origin, .1,
                           grid.shape[1], grid.shape[0])
            self.assertIsNotNone(cell)
            x, y = cell
            self.assertTrue(safe[y, x], p)
            self.assertGreaterEqual(dist[y, x], 0, p)

    def test_scan_line_stays_in_known_free_connected_region(self):
        choices = SweepStrategy().choose(self.grid, .1, (60, 70), self.origin,
                                         clearance_m=.5, max_candidates=6)
        self.assertGreater(len(choices), 0)
        self.check_safe_connected(self.grid, (60, 70), choices)
        self.assertTrue(all(c[4] in ('SWEEP', 'REJOIN') for c in choices))

    def test_unknown_barrier_is_never_crossed(self):
        # No connector: planner cannot target known free region beyond wall.
        grid = np.full((140, 180), -1, dtype=np.int16)
        grid[10:130, 10:160] = 0
        grid[10:130, 89:96] = 100  # full-height obstacle wall
        candidates = SweepStrategy().choose(grid, .1, (50, 70), self.origin,
                                            clearance_m=.5, max_candidates=8)
        self.check_safe_connected(grid, (50, 70), candidates)
        self.assertTrue(all(to_grid(p[1], p[2], *self.origin, .1,
                                        180,140)[0] < 89 for p in candidates))

    def test_rejoin_is_proposed_when_detour_is_known_and_safe(self):
        grid = self.grid.copy()
        grid[60:80, 72:83] = 100  # obstacle blocking sweep lane
        c = SweepStrategy().choose(grid, .1, (60,70), self.origin,
                                   clearance_m=.5, max_candidates=10)
        self.assertTrue(any(p[4] == 'REJOIN' for p in c), c)
        self.check_safe_connected(grid, (60,70), c)
        # A direct unsafe line is never mis-labelled SWEEP.
        safe = inflated_safe(grid, .1, .5)
        for point in c:
            cell = to_grid(point[1], point[2], *self.origin, .1, 180, 140)
            if point[4] == 'REJOIN':
                self.assertFalse(_line_safe(safe, (60,70), cell))

    def test_no_free_or_no_unknown_means_no_sweep(self):
        self.assertEqual(SweepStrategy().choose(
            np.full((60,60), -1, dtype=np.int16), .1,
            (30,30), (-3,-3,0)), [])
        self.assertEqual(SweepStrategy().choose(
            np.zeros((60,60), dtype=np.int16), .1,
            (30,30), (-3,-3,0)), [])

    def test_blacklist_and_visits_prevent_repeated_points(self):
        planner = SweepStrategy()
        first = planner.choose(self.grid, .1, (60,70), self.origin,
                               clearance_m=.5)
        self.assertTrue(first)
        x,y=first[0][1:3]
        nxt = planner.choose(self.grid, .1, (60,70), self.origin,
                             clearance_m=.5, rejected_world=[(x,y)])
        self.assertTrue(all(math.hypot(a[1]-x,a[2]-y) >= .9 for a in nxt))

    def test_state_tracks_lane_and_reversal_after_failure(self):
        p = SweepStrategy()
        p.goal_sent('SWEEP', 2., 0., robot_x=0.)
        self.assertEqual(p.direction, 1)
        p.goal_result('SWEEP', False)
        self.assertEqual(p.direction, -1)
        self.assertIsNone(p.lane_y)
        p.goal_sent('SWEEP', -2., 2.2, robot_x=0.)
        p.goal_result('SWEEP', True)
        self.assertEqual(p.completed, 1)
        self.assertEqual(p.direction, -1)

    def test_discovered_known_safe_gap_has_priority_candidate(self):
        grid = np.full((150,150), -1, np.int16)
        grid[10:90, 10:140] = 0
        # Known hedge separated by a known ~2.4m opening.
        grid[59:62, 10:62] = 100
        grid[59:62, 86:140] = 100
        origin=(-7.5,-7.5,0.)
        choices=select_gap_goals(grid,.1,(75,40),origin,clearance_m=.5)
        self.assertTrue(choices)
        self.assertTrue(all(p[4] == 'GAP' for p in choices))
        safe = inflated_safe(grid, .1, .5)
        d = reachable_distances(safe,75,40,6)
        for p in choices:
            x,y=to_grid(p[1],p[2],*origin,.1,150,150)
            self.assertGreaterEqual(d[y,x], 0)
            self.assertTrue(safe[y,x])

    def test_unknown_gap_does_not_count_as_observed_passage(self):
        grid = np.full((150,150),-1,np.int16)
        grid[10:90,10:140]=0
        grid[59:62,10:62]=100
        grid[59:62,62:86]=-1  # not yet observed through the hedge
        grid[59:62,86:140]=100
        choices=select_gap_goals(grid,.1,(75,40),(-7.5,-7.5,0),clearance_m=.5)
        # Any point must stay in safe, connected, observed free cells.
        safe=inflated_safe(grid,.1,.5)
        dist=reachable_distances(safe,75,40,6)
        for p in choices:
            x,y=to_grid(p[1],p[2],-7.5,-7.5,0,.1,150,150)
            self.assertTrue(safe[y,x])
            self.assertGreaterEqual(dist[y,x],0)
            self.assertLess(y,59)


if __name__ == '__main__': unittest.main()
