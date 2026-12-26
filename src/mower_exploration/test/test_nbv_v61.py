"""Off-line tests for visibility-aware NBV and stale observation guards."""
import unittest
import numpy as np
from mower_exploration.nbv import visible_unknown_hits, rank_nbv_candidates
from mower_exploration.sensor_guard import stream_health


class NBVTests(unittest.TestCase):
    def test_unknown_visible_without_wall(self):
        m=np.zeros((70,70), dtype=np.int16)
        m[:,53:]=-1
        self.assertGreater(visible_unknown_hits(m,24,35,.1,
                           radius_m=4,ray_count=72), 0)

    def test_occupied_wall_blocks_hidden_unknown(self):
        m=np.zeros((70,70), dtype=np.int16)
        m[:,39:42]=100
        m[:,53:]=-1
        self.assertEqual(visible_unknown_hits(m,24,35,.1,
                         radius_m=4,ray_count=72), 0)

    def test_invalid_pose_gains_nothing(self):
        m=np.full((40,40),-1, dtype=np.int16)
        self.assertEqual(visible_unknown_hits(m,10,10,.1), 0)
        self.assertEqual(visible_unknown_hits(m,-1,10,.1), 0)

    def test_priority_los_unknown_over_hidden(self):
        m=np.zeros((80,90),dtype=np.int16)
        m[:,70:]=-1
        m[1:65,45:47]=100  # wall hides unknown from the left candidate
        origin=(0,0,0)
        pts=[(0.0,2.0,2.0,1,'FRONTIER'), (0.0,6.5,7.0,1,'FRONTIER')]
        ranked=rank_nbv_candidates(m,.1,origin,pts,gain_weight=.4)
        self.assertEqual(ranked[0][1:3], (6.5,7.0))

    def test_gate_priority_still_retained(self):
        m=np.zeros((50,50),dtype=np.int16)
        m[:,40:]=-1
        goals=[(0.,1.,1.,1,'FRONTIER'), (-20.,2.,2.,1,'GATE_ENTRY')]
        ranked=rank_nbv_candidates(m,.1,(0,0,0),goals)
        self.assertEqual(ranked[0][4],'GATE_ENTRY')

    def test_stale_scan_blocks(self):
        healthy, reason=stream_health(30.,10.,29.,initialized_at=0.,max_scan_age_s=6.)
        self.assertFalse(healthy)
        self.assertEqual(reason,'STALE /scan laser data')

    def test_stale_map_blocks(self):
        healthy, reason=stream_health(30.,29.,10.,initialized_at=0.,max_map_age_s=15.)
        self.assertFalse(healthy)
        self.assertEqual(reason,'STALE /map occupancy grid')

    def test_fresh_sources_ok(self):
        self.assertEqual(stream_health(30.,29.,29.,initialized_at=0.),(True,'READY'))

    def test_missing_scan_fails_closed(self):
        healthy, reason=stream_health(30.,None,29.,initialized_at=0.)
        self.assertFalse(healthy)
        self.assertEqual(reason,'NO /scan laser data')

if __name__=='__main__': unittest.main()
