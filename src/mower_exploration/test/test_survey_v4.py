"""Offline safety and reachability tests for fallback viewpoints."""
import unittest
import numpy as np
from mower_exploration.frontiers import select_survey_goals, inflated_safe, to_grid


class SurveyTests(unittest.TestCase):
    def test_no_unknown_no_movement(self):
        grid = np.zeros((120, 120), dtype=np.int16)
        self.assertEqual(select_survey_goals(grid, .1, (60, 60), (-6,-6,0)), [])

    def test_safe_survey_in_observed_region(self):
        grid = np.full((150, 150), -1, dtype=np.int16)
        grid[22:128, 22:128] = 0
        grid[60:80, 75:85] = 100
        choices = select_survey_goals(grid, .1, (70, 100), (-7.5, -7.5, 0),
                                      clearance_m=.46)
        self.assertTrue(choices)
        safe = inflated_safe(grid, .1, .46)
        for _,wx,wy,_ in choices:
            cell=to_grid(wx,wy,-7.5,-7.5,0,.1,150,150)
            self.assertTrue(safe[cell[1],cell[0]])

    def test_blocks_unknown_side_of_walled_courtyard(self):
        grid = np.full((120, 120), -1, dtype=np.int16)
        grid[10:110, 10:110] = 0
        grid[59:62, :] = 100
        choices = select_survey_goals(grid, .1, (60, 30), (-6,-6,0),
                                      clearance_m=.46)
        self.assertTrue(choices)
        for _,wx,wy,_ in choices:
            self.assertLess(wy, -.2)

    def test_visit_blacklist_filters_repeats(self):
        grid=np.full((125,125), -1, dtype=np.int16)
        grid[10:115,10:115]=0
        origin=(-6.25,-6.25,0)
        choices=select_survey_goals(grid,.1,(62,62),origin,clearance_m=.46)
        self.assertTrue(choices)
        p=(choices[0][1],choices[0][2])
        revised=select_survey_goals(grid,.1,(62,62),origin,
                                    clearance_m=.46,visited_world=[p],
                                    revisit_radius_m=1.)
        self.assertTrue(all((a[1]-p[0])**2+(a[2]-p[1])**2 >= .99**2 for a in revised))

if __name__ == '__main__':
    unittest.main()
