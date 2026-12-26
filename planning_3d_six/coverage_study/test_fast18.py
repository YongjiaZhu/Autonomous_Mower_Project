#!/usr/bin/env python3
"""Offline BCD, speed-envelope and MPC fast-profile self-tests (no ROS/Gazebo)."""
import contextlib
import io
import math
import tempfile
from pathlib import Path
from unittest.mock import patch
import numpy as np
from run_coverage_fast18 import (safe_speed_cap, stopping_distance_m,
                                  speed_metrics, arguments)
from coverage_plan import make_plan
from controllers import StudyController


class FreeGrid:
    def valid(self, _):return True
    def line_free(self, *_):return True


class FenceGrid:
    def valid(self, p):return p[0]<1.30
    def line_free(self, _, p):return self.valid(p)


def test_speed_arguments():
    with patch('sys.argv',['run_coverage_fast18.py','--dry-run']):
        a=arguments()
        assert a.speed==1.8 and a.max_accel>=1.0 and a.max_decel>=1.0
    with patch('sys.argv',['run_coverage_fast18.py','--dry-run','--speed','2.3']):
        with contextlib.redirect_stderr(io.StringIO()):
            try:arguments()
            except SystemExit as e: assert e.code==2
            else:raise AssertionError('Excessive command speed incorrectly accepted')
    print('[PASS] FAST1.8 defaults and speed bound')


def test_braking():
    v,reason=safe_speed_cap(FreeGrid(),(0.,0.,0.),1.8,0.,math.inf)
    assert abs(v-1.8)<1e-6,(v,reason)
    v,reason=safe_speed_cap(FreeGrid(),(0.,0.,0.),1.8,0.,1.1)
    assert 0<=v<1.1 and reason=='lidar_braking',(v,reason)
    v,reason=safe_speed_cap(FreeGrid(),(0.,0.,0.),1.8,1.3,math.inf)
    assert 0<=v<1.8 and reason=='lateral_accel',(v,reason)
    v,reason=safe_speed_cap(FenceGrid(),(0.,0.,0.),1.8,0.,math.inf)
    assert 0<=v<1.8 and reason=='map_braking',(v,reason)
    assert stopping_distance_m(1.8,1.7,.25,.12)>1.4
    print('[PASS] 1.8 m/s straight + proactive lidar/map/corner braking')


def test_mpc():
    ctl=StudyController('MPC',[(0.,0.),(12.,0.)],1.8,max_angular=1.5,
                        max_accel=1.15,max_decel=1.7,max_angular_accel=2.4,
                        goal_tolerance=.14)
    x,y,yaw=0.,0.,0.
    speeds=[]
    dt=.12
    for i in range(48):
        cmd=ctl.compute(x,y,yaw,dt)
        assert 0<=cmd.linear<=1.8+1e-8
        assert abs(cmd.angular)<=1.5+1e-8
        speeds.append(cmd.linear)
        x+=dt*cmd.linear*math.cos(yaw+cmd.angular*dt/2)
        y+=dt*cmd.linear*math.sin(yaw+cmd.angular*dt/2)
        yaw+=dt*cmd.angular
    assert max(speeds)>1.65, max(speeds)
    print('[PASS] Genuine MPC 12m straight-line reference exceeds 1.65 m/s (ideal model)')


def test_metrics():
    rec=[{'elapsed_wall_s':i*.2,'speed_measured_mps':v,'v_command':v}
         for i,v in enumerate((0,1.0,1.55,1.76,1.8,1.79,1.2))]
    m=speed_metrics(rec)
    assert m['max_actual_mps']==1.8 and m['seconds_above_1p7']>=.4,m
    print('[PASS] Peak/p95/time above speed thresholds')


def test_map(world):
    with tempfile.TemporaryDirectory() as folder:
        m=make_plan(world,out=folder,bounds=(-10.2,-9.0,1.,9.),
                    start=(-9.5,4.),resolution=.1,max_swaths=10)
        assert m['swath_count']==10 and m['planned_route_length_m']>60.,m
        print('[PASS] Garden SDF -> BCD+A* 10-swath long-straight (~70m) collision-checked pilot plan')


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument('--world',default='src/mower_gazebo/worlds/lawn_garden.sdf')
    a=p.parse_args()
    test_speed_arguments();test_braking();test_mpc();test_metrics();test_map(a.world)
    print('ALL FAST1.8 OFFLINE TESTS PASSED; Gazebo actual speed unverified.')
