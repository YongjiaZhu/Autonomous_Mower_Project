#!/usr/bin/env python3
"""Run with: python3 -m unittest -v test_benchmark.py"""
import unittest
from pathlib import Path
import numpy as np
from scipy.ndimage import label
from benchmark import read_map,astar,rrt_star,select_pair,collision_free,path_length

class MapPlannerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.img,cls.free,cls.unk,cls.dist,cls.res,cls.origin = read_map(Path(__file__).parent/'garden_both_latest.yaml')
        cls.safe=cls.dist>=.30
        components,n=label(cls.safe,np.ones((3,3),dtype=int))
        sizes=np.bincount(components.ravel());sizes[0]=0
        cls.comp=components==np.argmax(sizes)
        cls.s,cls.g=select_pair(cls.safe,cls.dist,cls.comp,seed=123)

    def test_shape_and_values(self):
        self.assertEqual(self.img.shape,(852,659))
        self.assertEqual(set(np.unique(self.img)),{0,205,254})

    def test_unknown_is_forbidden(self):
        self.assertFalse(np.any(self.safe & self.unk))

    def test_points_safe(self):
        self.assertTrue(self.safe[self.s]); self.assertTrue(self.safe[self.g])

    def test_graph_optimal_path_matches(self):
        a,n=astar(self.safe,self.s,self.g,self.res,True)
        d,m=astar(self.safe,self.s,self.g,self.res,False)
        self.assertIsNotNone(a); self.assertIsNotNone(d)
        self.assertAlmostEqual(path_length(a,self.res),path_length(d,self.res),places=7)
        self.assertLess(n,m)
        for path in [a,d]:
            for r,c in path:self.assertTrue(self.safe[int(r),int(c)])

    def test_rrt_star_has_collision_free_segments(self):
        path,n=rrt_star(self.safe,self.s,self.g,self.res,iterations=2400,seed=42)
        self.assertIsNotNone(path)
        for p,q in zip(path[:-1],path[1:]):
            self.assertTrue(collision_free(p,q,self.safe))

if __name__=='__main__':unittest.main()
