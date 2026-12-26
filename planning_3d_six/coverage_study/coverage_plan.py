#!/usr/bin/env python3
"""BCD strokes + collision checked A* transfers; reproducible offline planning."""
import hashlib
import json
import math
import sys
import time
from pathlib import Path

HERE=Path(__file__).resolve().parent
PKG=HERE.parent
sys.path.insert(0,str(PKG/'src'))
sys.path.insert(0,str(PKG/'control_study'))
from world import read_world
from planners import grid_search
from path_tools import clearance_aware_astar, frozen_astar_route, unique_waypoints
from coverage_core import mowing_masks,bcd_decompose,swaths,CoverageCounter,MetricGrid
import numpy as np


def _connector(grid, a, b):
    a,b=tuple(a),tuple(b)
    if math.dist(a,b)<1e-6:return []
    if grid.line_free(a,b):return [a,b]
    pts,expanded=clearance_aware_astar(grid,a,b,target_clearance=.85,weight=1.5)
    if not pts:
        pts,expanded=grid_search(grid,a,b,'astar')
    if not pts:
        raise RuntimeError(f'A* transfer failed: {a} -> {b}')
    pts=frozen_astar_route(grid,pts,shortcut=True,extra_clearance_m=.05,max_shortcut_m=1.5)
    if not grid.path_ok(pts):raise RuntimeError('Unsafe transfer route returned')
    return pts


def _orient(cell_strokes, position, grid):
    # Evaluate x-forward/back and first up/down; this is a cell-level greedy
    # visiting heuristic, NOT claimed global optimal TSP coverage ordering.
    choices=[]
    for forward in (True,False):
        stripes=sorted(cell_strokes,key=lambda s:s['col'],reverse=not forward)
        for bottom_first in (True,False):
            start=stripes[0]['bottom' if bottom_first else 'top']
            d=math.dist(position,start)
            if not grid.line_free(position,start):d+=4.0
            choices.append((d,stripes,bottom_first))
    return min(choices,key=lambda x:x[0])



def horizontal_swaths(cells, grid, stripe_spacing):
    """Sweep rows instead of columns, using BCD runs from centers.T.

    In the transposed mask, 'col' is an original Y-row and lo,hi are
    original X-columns. All path coordinates remain in Gazebo world XY.
    """
    step=max(1,int(round(stripe_spacing/grid.resolution)))
    strokes=[]
    for cell in cells:
        d={col:(lo,hi) for col,lo,hi in cell.runs}
        cols=sorted(d)
        chosen=list(range(cols[0],cols[-1]+1,step))
        if chosen[-1]!=cols[-1]:chosen.append(cols[-1])
        for row in chosen:
            if row not in d:continue
            lo,hi=d[row]
            if lo==hi:continue
            begin=grid.xy((row,lo));end=grid.xy((row,hi))
            if not grid.line_free(begin,end):
                raise AssertionError('Horizontal BCD stroke crosses inflated collision map')
            strokes.append({'cell':cell.cid,'col':row,'bottom':begin,'top':end})
    if not strokes:raise ValueError('No horizontal BCD strokes')
    return strokes


def sweep_candidates(centers,grid,stripe_spacing):
    vertical_cells=bcd_decompose(centers)
    horizontal_cells=bcd_decompose(centers.T)
    vertical_strokes=swaths(vertical_cells,grid,stripe_spacing)
    horizontal_strokes=horizontal_swaths(horizontal_cells,grid,stripe_spacing)
    return {'vertical':(vertical_cells,vertical_strokes),
            'horizontal':(horizontal_cells,horizontal_strokes)}


def sweep_score(strokes, nominal_mps=1.2, turn_penalty_s=3.5):
    """Proxy objective, not a predicted Gazebo execution time.

    Straight mowing distance / nominal speed plus per-pass transition cost.
    A* transfer distance, actual MPC tracking and obstacle braking are not
    included; both axes must still pass full collision-checked build_route.
    """
    distance=sum(math.dist(s['bottom'],s['top']) for s in strokes)
    return distance/max(.2,nominal_mps)+turn_penalty_s*len(strokes)

def build_route(grid,start, cells, stripes, *, max_swaths=None):
    grouped={}
    for item in stripes:grouped.setdefault(item['cell'],[]).append(item)
    chosen_cells=[]; position=tuple(start)
    legs=[]; pending=set(grouped)
    total_swaths=0
    while pending:
        possible=[]
        for cid in pending:
            score,ordered,bottom_first=_orient(grouped[cid],position,grid)
            possible.append((score,cid,ordered,bottom_first))
        score,cid,ordered,bottom_first=min(possible,key=lambda x:(x[0],x[1]))
        pending.remove(cid);chosen_cells.append(cid)
        for n,stroke in enumerate(ordered):
            begin=stroke['bottom' if (bottom_first != (n%2==1)) else 'top']
            end=stroke['top' if (bottom_first != (n%2==1)) else 'bottom']
            connector=_connector(grid,position,begin)
            if connector:
                legs.append({'kind':'transit','cell':cid,'points':connector})
            # Track the nonzero stroke only. The centreline is static-map safe.
            if math.dist(begin,end)>.02:
                legs.append({'kind':'mow','cell':cid,'points':[begin,end]})
                total_swaths+=1
            position=end
            if max_swaths is not None and total_swaths>=max_swaths:
                pending.clear();break
    if not legs:raise ValueError('No route legs generated')
    for leg in legs:
        if not grid.path_ok(leg['points']):
            raise AssertionError(f'Unsafe {leg["kind"]} leg: {leg}')
    return legs,chosen_cells


def make_plan(sdf, *, out, bounds=None, start=(0.,0.), resolution=.10,
              radius=.35,margin=.10,blade_width=.22,overlap=.10,max_swaths=None,
              sweep_axis='vertical'):
    t0=time.monotonic()
    sdf=Path(sdf).resolve();out=Path(out).resolve()
    out.mkdir(parents=True,exist_ok=True)
    if not sdf.exists():raise FileNotFoundError(f'Missing SDF: {sdf}')
    if not .04<=resolution<=.20:raise ValueError('resolution must be 0.04..0.20m')
    if blade_width<resolution*1.95:
        raise ValueError('Grid resolution is too coarse for the blade width; use 0.08 or 0.10')
    if not 0<=overlap<.60:raise ValueError('overlap must be fraction in [0,.60)')
    grid=read_world(sdf,resolution=resolution,footprint_radius=radius,extra_margin=margin)
    try:start=grid.snap(tuple(start),max_distance=2.0)
    except ValueError as e:raise ValueError(f'Start must be reachable on map: {e}')
    lawn,centers,target,zones=mowing_masks(sdf,grid,start,blade_width,bounds=bounds)
    stripe_spacing=blade_width*(1.-overlap)
    if sweep_axis not in ('vertical','horizontal','auto'):
        raise ValueError('sweep_axis must be vertical, horizontal or auto')
    candidates=sweep_candidates(centers,grid,stripe_spacing) if sweep_axis in ('auto','horizontal') else None
    if candidates is None:
        cells=bcd_decompose(centers)
        stripes=swaths(cells,grid,stripe_spacing)
        estimates={'vertical':round(sweep_score(stripes),2)}
        chosen_axis='vertical'
    else:
        estimates={axis:round(sweep_score(items[1]),2) for axis,items in candidates.items()}
        chosen_axis=min(estimates,key=estimates.get) if sweep_axis=='auto' else sweep_axis
        cells,stripes=candidates[chosen_axis]
    legs,visitation=build_route(grid,start,cells,stripes,max_swaths=max_swaths)
    metric_grid=MetricGrid(grid,refinement=4)
    metric_target=np.repeat(np.repeat(target,4,axis=0),4,axis=1)
    covered=CoverageCounter(metric_target.shape,metric_grid,metric_target,blade_width)
    for leg in legs:
        if leg['kind']=='mow':covered.add_stroke(leg['points'])
    planned=covered.stats()
    length=sum(math.dist(a,b) for leg in legs for a,b in zip(leg['points'],leg['points'][1:]))
    mow_length=sum(math.dist(a,b) for leg in legs if leg['kind']=='mow'
                   for a,b in zip(leg['points'],leg['points'][1:]))
    meta=dict(method='BCD_'+chosen_axis+'_sweep + clearance_aware_Astar_transfers + MPC',
              sweep_axis=chosen_axis,estimated_sweep_scores_s=estimates,
              sweep_score_caveat='Distance/1.2mps + 3.5s per swath; ignores transfers and MPC speed, not a measured result',
              map=str(sdf),map_sha256=hashlib.sha256(sdf.read_bytes()).hexdigest(),
              bounds=list(bounds) if bounds else None, start=list(start),
              grass_zones=zones, resolution_m=resolution,robot_radius_m=radius,
              extra_collision_margin_m=margin,blade_width_m=blade_width,
              overlap_fraction=overlap,cell_count=len(cells), swath_count=sum(l['kind']=='mow' for l in legs),
              leg_count=len(legs),cell_visit_order=visitation,
              planned_route_length_m=round(length,2),
              planned_mowing_length_m=round(mow_length,2),
              estimated_drive_minutes_at_0p35=round(length/.35/60,1),
              planned_coverage=planned,planning_wall_s=round(time.monotonic()-t0,2),
              metric_resolution_m=metric_grid.resolution,
              target_definition='Grass sod visual boxes reachable by centre in collision-inflated SDF + virtual blade',
              coverage_limitation='Virtual disk at base_link, does not actuate/detect physical blades; odom not Gazebo ground truth')
    (out/'plan.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False),encoding='utf8')
    (out/'legs.json').write_text(json.dumps(legs,ensure_ascii=False),encoding='utf8')
    np.savez_compressed(out/'map.npz',blocked=grid.blocked,raw=grid.raw_blocked,
                        lawn=lawn,target=target,centers=centers,
                        metric_target=metric_target,metric_resolution=metric_grid.resolution,
                        planned_cut_count=covered.count,origin=np.array(grid.origin),resolution=grid.resolution)
    from plot_coverage import plot_preflight
    plot_preflight(out)
    print(f'[BCD] sweep={chosen_axis}, proxy-costs={estimates}',flush=True)
    print(f'[BCD] {len(cells)} cells; {meta["swath_count"]} mowing passes; {len(legs)} legs;',
          f'route={length:.1f}m, planned coverage={planned["coverage_pct"]:.1f}%',flush=True)
    print('[BCD] Map/path collision check PASS. Offline plan saved:',out,flush=True)
    return meta
