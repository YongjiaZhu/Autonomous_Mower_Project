import unittest
import numpy as np
from mower_tare2d.grid_core import (dilate,free_frontier, traversable,
    distance_map,closest_safe,IncrementalExplorationGraph,plan_global_order,
    ViewPoint,segment_visible_on_safe)


class Tare2DGridTests(unittest.TestCase):
    def test_disk_dilation(self):
        x=np.zeros((9,9),bool);x[4,4]=True
        out=dilate(x,2)
        self.assertTrue(out[4,6]);self.assertFalse(out[6,6])

    def test_no_unknown_route(self):
        g=np.full((28,28),-1,dtype=np.int16);g[7:20,7:20]=0
        s=traversable(g,.1,.15,.05)
        self.assertFalse(s[0,0]);self.assertTrue(s[13,13]);self.assertFalse(s[7,7])

    def test_clearance_occupied(self):
        g=np.zeros((28,28),np.int16);g[13,13]=100
        s=traversable(g,.1,.3,0.)
        self.assertFalse(s[13,13]);self.assertFalse(s[13,15]);self.assertTrue(s[0,0])

    def test_frontier_map_boundary(self):
        g=np.full((20,20),-1,np.int16);g[5:15,5:15]=0
        f=free_frontier(g)
        self.assertTrue(f[5,10]);self.assertFalse(f[10,10])

    def test_no_wall_crossing(self):
        s=np.ones((30,30),bool);s[15,:]=False
        d=distance_map(s,(6,6))
        self.assertTrue(np.isinf(d[23,23]));self.assertTrue(np.isfinite(d[10,10]))

    def test_prevent_diagonal_corner_cut(self):
        s=np.zeros((5,5),bool);s[1,1]=True;s[2,2]=True
        d=distance_map(s,(1,1))
        self.assertTrue(np.isinf(d[2,2]))

    def test_safe_snap_limit(self):
        s=np.zeros((20,20),bool);s[10,13]=True
        self.assertEqual(closest_safe(s,(10,10),4),(10,13))
        self.assertIsNone(closest_safe(s,(10,10),2))

    def test_incremental_tile_reindex(self):
        g=np.full((50,50),-1,np.int16);g[14:32,14:32]=0
        graph=IncrementalExplorationGraph(tile_m=1.0,min_frontier_cells=2)
        first=graph.update(g,0.1)
        self.assertGreater(first,0)
        num1=len(graph.tiles)
        second=graph.update(g,0.1)
        self.assertEqual(second,0)
        self.assertEqual(len(graph.tiles),num1)
        g[31:33,20:25]=0
        third=graph.update(g,0.1)
        self.assertGreater(third,0)
        self.assertLess(third,first)

    def test_reachable_viewpoints(self):
        g=np.full((80,100),-1,np.int16)
        g[8:75,6:40]=0
        graph=IncrementalExplorationGraph(tile_m=1.2,min_frontier_cells=2)
        graph.update(g,.1)
        safe=traversable(g,.1,.28,.05)
        d=distance_map(safe,(25,20))
        views=graph.candidates(safe,d,.1,25)
        self.assertGreater(len(views),0)
        self.assertTrue(all(np.isfinite(d[v.r,v.c]) for v in views))
        self.assertTrue(all(g[v.r,v.c]==0 for v in views))

    def test_occluded_edge_not_visible(self):
        safe=np.ones((20,20),bool);safe[10,4:16]=False
        self.assertFalse(segment_visible_on_safe(safe,(6,6),(14,6)))
        self.assertTrue(segment_visible_on_safe(safe,(6,6),(8,6)))

    def test_global_order(self):
        safe=np.ones((50,50),bool)
        candidates=[ViewPoint((0,i),10,10+i*7,5.,10,1.+i) for i in range(4)]
        result=plan_global_order(candidates,(10,10),safe,.1,4)
        self.assertEqual({r.key for r in result},{c.key for c in candidates})
        self.assertLess(result[0].travel_m,8)

    def test_impassable_far_side_is_not_candidate(self):
        g=np.full((80,80),-1,np.int16)
        g[4:75,4:75]=0
        g[39,:]=100
        graph=IncrementalExplorationGraph(tile_m=1.0,min_frontier_cells=2)
        graph.update(g,.1)
        safe=traversable(g,.1,.28,.05)
        ds=distance_map(safe,(18,20))
        views=graph.candidates(safe,ds,.1,60)
        self.assertTrue(views)
        self.assertTrue(all(v.r < 39 for v in views))

if __name__=='__main__':unittest.main()
