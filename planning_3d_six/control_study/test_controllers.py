#!/usr/bin/env python3
"""Offline unit/smoke tests; no ROS or Gazebo. Run: python3 .../test_controllers.py"""
import math
from controllers import NAMES, StudyController, get_reference, tangent


def simulate(name,waypoints):
    c=StudyController(name,waypoints,speed=.35,lookahead=.75,max_angular=.95)
    x,y,yaw=waypoints[0][0],waypoints[0][1]+.06,0.
    dt=.1
    errors=[]
    for i in range(500):
        cmd=c.compute(x,y,yaw,dt)
        assert math.isfinite(cmd.linear) and math.isfinite(cmd.angular)
        assert 0<=cmd.linear<=.35+1e-9,(name,cmd)
        assert abs(cmd.angular)<=.95+1e-9,(name,cmd)
        assert math.isfinite(cmd.cross_track)
        if cmd.done:
            assert math.dist((x,y),waypoints[-1])<=.35+1e-7
            return i,sum(errors)/len(errors)
        errors.append(cmd.cross_track)
        x+=cmd.linear*math.cos(yaw+.5*cmd.angular*dt)*dt
        y+=cmd.linear*math.sin(yaw+.5*cmd.angular*dt)*dt
        yaw+=cmd.angular*dt
    raise AssertionError(f'{name} failed idealized unicycle tracking: x={x}, y={y}')


def main():
    reference=[(0.,0.),(2.,0.),(2.,2.),(4.,2.)]
    for name in NAMES:
        n,err=simulate(name,reference)
        print(f'PASS {name:12s}: idealized curved path goal reached; steps={n}, mean_error={err:.4f}m')
    for name in NAMES:
        c=StudyController(name,[(0.,0.),(2.,0.)],speed=.35)
        ctrl=c.compute(0.,0.,math.pi,.1)
        assert ctrl.linear==0. and abs(ctrl.angular)<=.95
    print('PASS all controllers: point-turn safety and common command bounds')
    print('NOTE: these are *ideal kinematic* tests; NOT Gazebo collision/vehicle validation.')

if __name__=='__main__':main()
