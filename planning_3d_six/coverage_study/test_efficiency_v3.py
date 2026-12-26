#!/usr/bin/env python3
"""ROS-free garden orientation and 0.1m extra clearance regression tests."""
import math
import sys
import tempfile
from coverage_plan import make_plan
from run_coverage_fast18 import stopping_distance_m


def run(world):
    assert stopping_distance_m(1.8,1.7,.25,.12)>1.5
    print('[PASS] At 1.8 m/s stopping-distance model includes braking and reaction (>1.5 m)')
    with tempfile.TemporaryDirectory() as d:
        p=make_plan(world,out=d,bounds=(-2.3,-1.3,2.1,7.9),start=(-2,3),
                    radius=.35,margin=.10,blade_width=.22,overlap=.10,
                    sweep_axis='auto')
        assert p['sweep_axis']=='vertical'
        assert p['swath_count']==6
        assert math.isclose(p['extra_collision_margin_m'],.10)
        assert math.isclose(p['robot_radius_m'],.35)
    print('[PASS] Open pilot: vertical sweep, 6 passes, inflated SDF = 0.35m robot + 0.10m extra')
    with tempfile.TemporaryDirectory() as d:
        v=make_plan(world,out=d+'/vertical',start=(0,0),radius=.35,margin=.1,
                    sweep_axis='vertical')
        h=make_plan(world,out=d+'/horizontal',start=(0,0),radius=.35,margin=.1,
                    sweep_axis='horizontal')
        auto=make_plan(world,out=d+'/auto',start=(0,0),radius=.35,margin=.1,
                       sweep_axis='auto')
        assert v['swath_count']==409,v['swath_count']
        assert h['swath_count']==270,h['swath_count']
        assert auto['sweep_axis']=='horizontal'
        assert auto['swath_count']==270
        assert 95<=auto['planned_coverage']['coverage_pct']<=100
        print('[PASS] Full garden: vertical',v['swath_count'],
              'vs horizontal',h['swath_count'],'swaths; auto =',auto['sweep_axis'])
        print('[INFO] Full-route lengths: vertical',v['planned_route_length_m'],
              'm; horizontal',h['planned_route_length_m'],'m')
    print('EFFICIENCY V3 TESTS PASS — route predictions only; Gazebo time not measured')

if __name__=='__main__':
    run(sys.argv[1] if len(sys.argv)>1 else 'src/mower_gazebo/worlds/lawn_garden.sdf')
