#!/usr/bin/env python3
import math
from pathlib import Path
from world import read_world
from planners import plan_one, METHODS

world=Path(__file__).resolve().parents[1]/'reference_scene'/'lawn_garden.sdf'
g=read_world(world)
assert g.valid((0,0)), 'The central passage should be passable'
assert not g.valid((6.5,0)), 'Middle hedge should be an obstacle'
assert not g.valid((4.8,-4.7)), 'Flowerbed should be an obstacle'
assert g.valid((-8.8,-7.4))
assert not g.line_free((-8.8,-7.4),(-8.6,7.2)), 'Direct hedge crossing must be blocked'
for m in METHODS:
    r=plan_one(m,g,(-8.8,-7.4),(-8.6,7.2),seed=0,rrt_iterations=2400,prm_samples=450)
    assert r['success'], f'{m}: no path found (seed 0)'
    assert g.path_ok(r['path']), f'{m}: collision in returned path'
    print(f'{m:11} collision-free length={r["length_m"]:5.2f}m, time={r["planning_ms"]:.1f}ms')
print('OK: all six planners returned collision-free paths on the bundled reference scene')
