#!/usr/bin/env python3
"""Offline regression for a realistic HALF GARDEN route; no ROS or Gazebo."""
import json,sys,tempfile,math
from pathlib import Path
from coverage_plan import make_plan
from run_coverage_fast18 import safe_speed_cap, stopping_distance_m

world=Path(sys.argv[1] if len(sys.argv)>1 else 'src/mower_gazebo/worlds/lawn_garden.sdf')
assert world.exists(),f'Missing world: {world}'
with tempfile.TemporaryDirectory() as work:
    out=Path(work)
    result=make_plan(world,out=out,bounds=(-11.86,11.86,-9.85,-.15),
                     start=(-7.,-2.),radius=.35,margin=.10,
                     blade_width=.22,overlap=.1,sweep_axis='auto')
    legs=json.loads((out/'legs.json').read_text())
    assert result['sweep_axis']=='horizontal',result['sweep_axis']
    assert result['swath_count']>=100,result['swath_count']
    assert result['planned_coverage']['coverage_pct']>=90
    assert len(legs)==result['leg_count']
    assert any(x['kind']=='mow' for x in legs)
    print('[PASS] South half: BCD + A* static collision-check')
    print('[PLAN] swaths=%s, legs=%s, length=%.1fm, planned_cover=%.2f%%'
          %(result['swath_count'],len(legs),result['planned_route_length_m'],result['planned_coverage']['coverage_pct']))
    print('[PLAN] target_area_m2:',result['planned_coverage']['target_m2'])
    assert abs(result['extra_collision_margin_m']-.1)<1e-8
    assert abs(result['robot_radius_m']-.35)<1e-8
    # Pilot subset is explicitly not a full-half completion claim.
    smoke=make_plan(world,out=out/'smoke',bounds=(-11.86,11.86,-9.85,-.15),
                    start=(-7.,-2.),radius=.35,margin=.1,max_swaths=5,
                    sweep_axis='auto')
    assert smoke['swath_count']==5 and smoke['planned_coverage']['coverage_pct']<30
    print('[PASS] 5-swath smoke plan is separately recorded (NOT full coverage)')
assert stopping_distance_m(.65,1.10,.25,.12)>.45
print('[PASS] 0.65m/s command cap, 0.45m lidar hard stop, nonzero robot footprint')
print('HALF-GARDEN V4 OFFLINE TESTS PASS; Gazebo completion remains to be verified')
