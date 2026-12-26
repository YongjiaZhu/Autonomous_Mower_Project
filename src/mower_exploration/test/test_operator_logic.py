import math
import unittest
from mower_exploration.operator_logic import sector_min, stage_notice

class TestOperatorLogic(unittest.TestCase):
    def test_stage1_stop_requires_review(self):
        self.assertEqual(stage_notice(1, 'STOPPED')[0], 'REVIEW_HALF1')
    def test_stage1_finished_requires_review(self):
        self.assertEqual(stage_notice(1, 'FINISHED')[0], 'REVIEW_HALF1')
    def test_stage2_transfer(self):
        self.assertEqual(stage_notice(2, 'STOPPED', False)[0], 'TRANSFER')
    def test_stage2_review(self):
        self.assertEqual(stage_notice(2, 'STOPPED', True)[0], 'REVIEW_HALF2')
    def test_exploring(self):
        self.assertEqual(stage_notice(1, 'EXPLORING')[0], 'EXPLORING')
    def test_sector_front(self):
        rays = [float('inf')] * 360
        rays[180] = 0.51  # zero angle is center of scan
        self.assertAlmostEqual(sector_min(rays, -math.pi, 2*math.pi/360,
                                           0, math.radians(30)), 0.51)
    def test_sector_no_rear(self):
        rays = [3.0]*91
        self.assertIsNone(sector_min(rays, -math.pi/4, math.pi/180, math.pi,
                                     math.radians(30)))
    def test_sector_inf_is_clear(self):
        self.assertTrue(math.isinf(sector_min([float('inf')] * 360,
                                   -math.pi, 2*math.pi/360,
                                   0, math.radians(30))))

if __name__ == '__main__':
    unittest.main()
