#!/usr/bin/env python3
"""ROS-free smoke/regression tests for topology events, swaths and real SDF."""
import json
import tempfile
from pathlib import Path
import numpy as np
from coverage_core import bcd_decompose,CoverageCounter,MetricGrid
from coverage_plan import make_plan


def test_topology():
    free=np.zeros((12,9),dtype=bool)
    free[2:10,0:3]=1
    free[2:5,3:6]=1
    free[7:10,3:6]=1
    free[2:10,6:9]=1
    cells=bcd_decompose(free)
    assert len(cells)==4,[(c.cid,c.runs) for c in cells]
    assert sum(c.area_cells for c in cells)==int(np.count_nonzero(free))
    print('[OK] BCD splits/merges create distinct topological cells')


def test_distinct_cutting_legs():
    class Grid:
        resolution=.025;origin=(0.,0.)
        def cell(self,p):return int(p[1]/self.resolution),int(p[0]/self.resolution)
    target=np.ones((100,100),bool)
    c=CoverageCounter(target.shape,Grid(),target,.22)
    c.add_stroke([(1.2,.3),(1.2,1.5)])
    one=np.count_nonzero(c.count)
    assert one>0
    assert np.max(c.count)==1
    c.add_stroke([(1.4,.3),(1.4,1.5)])
    assert np.max(c.count)>=2
    print('[OK] Repeated samples in one pass do not create fake overlap')


def test_world(sdf):
    with tempfile.TemporaryDirectory() as d:
        m=make_plan(sdf,out=d,bounds=(-9.,-6.,3.,6.),start=(-8.7,4.),resolution=.1)
        assert m['cell_count']>=1 and m['swath_count']>=8
        assert m['planned_route_length_m']>10
        assert m['planned_coverage']['coverage_pct']>=80
        assert len(json.loads((Path(d)/'legs.json').read_text()))>=m['swath_count']
        print('[OK] Actual garden SDF pilot BCD+A* route and metric images')


def main():
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument('--world',default='src/mower_gazebo/worlds/lawn_garden.sdf')
    a=p.parse_args()
    test_topology();test_distinct_cutting_legs();test_world(a.world)
    print('ALL COVERAGE UNIT TESTS PASSED')

if __name__=='__main__':main()
