#!/usr/bin/env python3
"""Offline regression of optimized A* + tracking (NO ROS, NO Gazebo).

Model is ideal kinematic unicycle, not the real Gazebo differential drive.
Outputs observed results, never overwrites actual Gazebo experiment records.
"""
import argparse
import math
import sys
from pathlib import Path

HERE=Path(__file__).resolve().parent
PKG=HERE.parent
WS=PKG.parent
sys.path.insert(0,str(PKG/'src'))
from benchmark import CASES
from world import read_world
from path_tools import clearance_aware_astar,frozen_astar_route
from controllers import StudyController,tangent


def run_one(grid,route,name,speed=.35,dt=.1,max_s=360):
    ctrl=StudyController(name,route,speed=speed)
    x,y=route[0];yaw=tangent(route,0)
    for k in range(int(max_s/dt)):
        cmd=ctrl.compute(x,y,yaw,dt)
        if cmd.done:
            return 'reached',k*dt
        nx=x+cmd.linear*math.cos(yaw+cmd.angular*dt/2)*dt
        ny=y+cmd.linear*math.sin(yaw+cmd.angular*dt/2)*dt
        if not grid.line_free((x,y),(nx,ny)):
            return 'inflated_map_blocked',k*dt
        x,y=nx,ny;yaw+=cmd.angular*dt
    return 'timeout',max_s


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--world',default=str(WS/'src/mower_gazebo/worlds/lawn_garden.sdf'))
    p.add_argument('--all',action='store_true',help='Test 8 routes x 3 controllers; MPC tested by the original test_controllers.py')
    a=p.parse_args()
    grid=read_world(a.world,resolution=.2,footprint_radius=.35,extra_margin=.10)
    cases=CASES if a.all else {k:v for k,v in CASES.items() if k in ('C04_south_lateral','C05_diagonal','C06_flowerbed_detour')}
    attempted=passed=0
    for casename,(start,goal) in cases.items():
        route,_=clearance_aware_astar(grid,grid.snap(start),grid.snap(goal))
        route=frozen_astar_route(grid,route)
        assert grid.path_ok(route)
        assert math.dist(route[0],start)<.01 and math.dist(route[-1],goal)<.01
        if casename=='C05_diagonal':
            assert abs(tangent(route,0))>.4, 'C05 tangent wrong: duplicate waypoint bug remains!'
        for name in ('PID','PurePursuit','LQR'):
            state,duration=run_one(grid,route,name)
            attempted+=1;passed+=state=='reached'
            print(f'{casename:29s} {name:12s} {state:23s} {duration:6.1f}s',flush=True)
    print(f'IDEAL KINEMATIC TEST: {passed}/{attempted} reached. NOT a Gazebo outcome.')
    if passed!=attempted:raise SystemExit(1)

if __name__=='__main__':main()
