#!/usr/bin/env python3
"""Actual SDF lawn masks, vertical boustrophedon cell decomposition, swath metrics.

No ROS dependency. Coordinates are absolute Gazebo world XY in metres. Coverage
represents a VIRTUAL mowing disk centred on base_link, NOT a cutting plugin.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.ndimage import label, distance_transform_edt


def _pose(element):
    a = [float(v) for v in (element.findtext('pose') or '').split()]
    return (a + [0.] * 6)[:6]


def _compose(a, b):
    co, si = math.cos(a[5]), math.sin(a[5])
    return (a[0]+co*b[0]-si*b[1], a[1]+si*b[0]+co*b[1], a[2]+b[2],
            a[3]+b[3], a[4]+b[4], a[5]+b[5])


def lawn_from_sdf(sdf, grid):
    """Only south_grass/north_grass visual sod boxes are mower target zones.

    Planar XY box geometry is supported; failure is explicit on unknown grass
    geometry. Background grass_plane is excluded: it extends outside fences.
    """
    root = ET.parse(sdf).getroot()
    world = root.find('world')
    if world is None:
        raise ValueError('Expected SDF <world>')
    rr, cc = np.indices(grid.blocked.shape)
    X = grid.origin[0] + (cc+.5)*grid.resolution
    Y = grid.origin[1] + (rr+.5)*grid.resolution
    grass = np.zeros_like(grid.blocked, dtype=bool)
    zones = []
    for model in world.findall('model'):
        name = model.get('name','')
        if name not in ('south_grass', 'north_grass'):
            continue
        base = _pose(model)
        for link in model.findall('link'):
            lp = _compose(base, _pose(link))
            for v in link.findall('visual'):
                vp = _compose(lp, _pose(v))
                geo = v.find('geometry')
                if geo is None or geo.find('box') is None:
                    raise ValueError(f'{name}: expected box grass visual')
                if abs(vp[3]) > .01 or abs(vp[4]) > .01:
                    raise ValueError('Tilted grass visual unsupported')
                sx, sy, _ = [float(z) for z in geo.find('box').findtext('size').split()]
                dx,dy = X-vp[0], Y-vp[1]
                ux = math.cos(vp[5])*dx + math.sin(vp[5])*dy
                vy = -math.sin(vp[5])*dx + math.cos(vp[5])*dy
                mask = (np.abs(ux)<=sx/2) & (np.abs(vy)<=sy/2)
                grass |= mask
                zones.append({'name':name,'center':list(vp[:2]),'size':[sx,sy]})
    if not zones:
        raise ValueError('Cannot find south_grass / north_grass visual boxes in SDF')
    return grass,zones


def _component_connected_to(grid, start):
    """8-neighbor accessible configuration-space component containing robot."""
    if not grid.valid(start):
        raise ValueError(f'Robot start is inside inflated collision mask: {start}')
    free = ~grid.blocked
    # Remove forbidden corner-only connections conservatively by flood fill.
    import collections
    rr,cc=grid.cell(start)
    seen=np.zeros_like(free)
    seen[rr,cc]=True
    pending=collections.deque([(rr,cc)])
    for_r=((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1))
    while pending:
        r,c=pending.popleft()
        for dr,dc in for_r:
            y,x=r+dr,c+dc
            if not (0<=y<grid.h and 0<=x<grid.w) or seen[y,x] or not free[y,x]:
                continue
            if dr and dc and not(free[r+dr,c] and free[r,c+dc]):
                continue
            seen[y,x]=True;pending.append((y,x))
    return seen


def mowing_masks(sdf, grid, start, blade_width=.22, bounds=None):
    lawn,zones=lawn_from_sdf(sdf,grid)
    if bounds is not None:
        xmin,xmax,ymin,ymax=bounds
        rr, cc=np.indices(lawn.shape)
        X=grid.origin[0]+(cc+.5)*grid.resolution
        Y=grid.origin[1]+(rr+.5)*grid.resolution
        lawn &= (X>=xmin)&(X<=xmax)&(Y>=ymin)&(Y<=ymax)
    accessible=_component_connected_to(grid,start)
    # The mower centre must be on the lawn for strips. Transits may leave it.
    centers=lawn & accessible
    if not np.any(centers):
        raise ValueError('No accessible lawn in chosen pilot bounds')
    # Eligible grass = accessible by a round virtual blade around some robot centre.
    # Exclude actual raw obstacle cells; unattainable border grass is excluded
    # from the *serviceable* denominator, but retained in lawn_area reporting.
    near=distance_transform_edt(~centers)*grid.resolution <= blade_width/2 + 1e-9
    target=lawn & ~grid.raw_blocked & near
    return lawn,centers,target,zones


def _intervals(arr):
    padded=np.r_[False,arr.astype(bool),False]
    starts=np.flatnonzero(np.diff(padded.astype(np.int8))==1)
    ends=np.flatnonzero(np.diff(padded.astype(np.int8))==-1)-1
    return [(int(a),int(b)) for a,b in zip(starts,ends)]


@dataclass
class Cell:
    cid: int
    runs: list  # tuples (column, first free row, last free row)

    @property
    def area_cells(self):return sum(b-a+1 for _,a,b in self.runs)


def bcd_decompose(centers):
    """Column sweep with split/merge events defining new BCD cells.

    Each x-column's connected y-runs are tracked. A run continues in its cell
    iff its overlap graph to previous column is 1-to-1. At any split/merge,
    new cell IDs start. Unlike trivial connected-component labeling, this is a
    topological boustrophedon decomposition.
    """
    cells={};last=[]; cid=0
    for col in range(centers.shape[1]):
        runs=_intervals(centers[:,col]);edges=[]
        for i,(lo,hi) in enumerate(runs):
            links=[j for j,(_,a,b) in enumerate(last) if lo<=b and hi>=a]
            edges.append(links)
        prev_degree=[sum(j in links for links in edges) for j in range(len(last))]
        now=[]
        for i,(lo,hi) in enumerate(runs):
            links=edges[i]
            if len(links)==1 and prev_degree[links[0]]==1:
                use=last[links[0]][0]
            else:
                cid+=1;use=cid;cells[use]=Cell(use,[])
            cells[use].runs.append((col,lo,hi));now.append((use,lo,hi))
        last=now
    return list(cells.values())


def swaths(cells, grid, stripe_spacing):
    step=max(1,int(round(stripe_spacing/grid.resolution)))
    strokes=[]
    for c in cells:
        d={col:(lo,hi) for col,lo,hi in c.runs}
        cols=sorted(d)
        chosen=list(range(cols[0], cols[-1]+1, step))
        if chosen[-1]!=cols[-1]:chosen.append(cols[-1])
        for col in chosen:
            if col not in d:continue
            lo,hi=d[col]
            # 1-pixel feature cannot form a meaningful stroke; count it as a
            # target but leave to swath disk/nearby stroke, not false coverage.
            if lo==hi:continue
            start=grid.xy((lo,col));end=grid.xy((hi,col))
            if not grid.line_free(start,end):
                raise AssertionError('BCD stroke intersects inflated collision map')
            strokes.append({'cell':c.cid,'col':col,'bottom':start,'top':end})
    if not strokes:raise ValueError('No BCD stripes generated; reduce resolution')
    return strokes


class MetricGrid:
    """Finer virtual-blade measurement lattice independent of planning cells."""
    def __init__(self, grid, refinement=4):
        self.origin=grid.origin
        self.resolution=grid.resolution/refinement
        self.h=grid.h*refinement
        self.w=grid.w*refinement
    def cell(self, xy):
        return (math.floor((xy[1]-self.origin[1])/self.resolution),
                math.floor((xy[0]-self.origin[0])/self.resolution))


class CoverageCounter:
    """Integer count of DISTINCT mowing legs covering each map pixel.

    A segment's repeated 10Hz trajectory samples do NOT count as repeated
    mowing; each pixel increments at most once per cutting stroke.
    """
    def __init__(self, shape, grid, target, blade_width):
        self.count=np.zeros(shape,dtype=np.uint16)
        self.grid=grid;self.target=target
        res=grid.resolution;rad=blade_width/2
        k=int(math.ceil(rad/res))
        self.offsets=[(r,c) for r in range(-k,k+1) for c in range(-k,k+1)
                      if math.hypot(r*res,c*res)<=rad+1e-8]
        if not self.offsets:
            self.offsets=[(0,0)]

    def add_stroke(self, trace):
        if not trace:return
        seen=set();last=None
        for xy in trace:
            xy=(float(xy[0]),float(xy[1]))
            if last is None:
                samples=[xy]
            else:
                n=max(1,int(math.ceil(math.dist(last,xy)/(self.grid.resolution*.45))))
                samples=[(last[0]+(xy[0]-last[0])*i/n,last[1]+(xy[1]-last[1])*i/n)
                         for i in range(1,n+1)]
            for p in samples:
                r,c=self.grid.cell(p)
                for dy,dx in self.offsets:
                    rr,cc=r+dy,c+dx
                    if (0<=rr<self.count.shape[0] and 0<=cc<self.count.shape[1] and self.target[rr,cc]):
                        seen.add((rr,cc))
            last=xy
        for r,c in seen:
            self.count[r,c]+=1

    def stats(self):
        total=int(np.count_nonzero(self.target))
        covered=int(np.count_nonzero((self.count>0)&self.target))
        overlapped=int(np.count_nonzero((self.count>1)&self.target))
        cell_area=self.grid.resolution**2
        return {'target_m2':round(total*cell_area,3),'covered_m2':round(covered*cell_area,3),
                'coverage_pct':round(100*covered/max(1,total),2),
                'overlap_m2':round(overlapped*cell_area,3),
                'overlap_pct_of_target':round(100*overlapped/max(1,total),2),
                'missed_m2':round((total-covered)*cell_area,3)}
