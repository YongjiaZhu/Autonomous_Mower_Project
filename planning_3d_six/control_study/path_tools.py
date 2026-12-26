"""Shared A*-reference cleaning and optional collision-checked simplification.

No planner selection / goal change. Works with original inflated SDF configuration
space and applies exactly the same frozen route to all four control methods.
"""
import math


def unique_waypoints(points, eps=1e-7):
    cleaned=[]
    for p in points:
        p=tuple(map(float,p))
        if not cleaned or math.dist(p,cleaned[-1])>eps:
            cleaned.append(p)
    if len(cleaned)<2:
        raise ValueError('Reference route needs two distinct waypoints')
    return cleaned


def _safe_segment(grid,a,b,buffer_m):
    if not grid.line_free(a,b):return False
    d=math.dist(a,b)
    for i in range(max(1,int(math.ceil(d/max(.03,grid.resolution*.3))))+1):
        n=max(1,int(math.ceil(d/max(.03,grid.resolution*.3))))
        t=i/n
        xy=(a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t)
        r,c=grid.cell(xy)
        if not grid.valid_cell((r,c)) or grid.clearance[r,c]<buffer_m:
            return False
    return True


def frozen_astar_route(grid,points, shortcut=True, extra_clearance_m=.12,max_shortcut_m=2.0):
    """Remove zero edges. Optional short safe LOS shortcuts (same route for all).

    Original A* already follows a 0.45m inflated geometry at default settings.
    Smooth shortcuts must also be safe in that same grid and have a little spare room.
    We never alter endpoints, nor move the route to a different homotopy corridor.
    """
    clean=unique_waypoints(points)
    if not grid.path_ok(clean):
        raise ValueError('Original A* reference fails SDF C-space collision test')
    if not shortcut:return clean
    # Default graph uses footprint=.35, margin=.10. Grid.blocked already includes
    # that padding; find minimum legal clearance from non-blocked cells instead
    # of silently reducing inflation to improve success numbers.
    import numpy as np
    allowed=grid.clearance[~grid.blocked]
    base=(float(np.min(allowed)) if allowed.size else 0.)
    buffer_m=base+extra_clearance_m
    out=[clean[0]];i=0
    while i<len(clean)-1:
        best=i+1
        for j in range(i+2,len(clean)):
            if math.dist(clean[i],clean[j])>max_shortcut_m:break
            if _safe_segment(grid,clean[i],clean[j],buffer_m):best=j
        out.append(clean[best]);i=best
    result=unique_waypoints(out)
    if not grid.path_ok(result):
        raise AssertionError('Postprocessing made route collision-invalid')
    return result


def clearance_aware_astar(grid,start,goal,target_clearance=.90,weight=2.0):
    """A* with a NONNEGATIVE obstacle clearance cost; Euclidean admissible heuristic.

    The clearance penalty makes A* prefer the interior of navigable corridors
    while retaining the exact same hard inflated obstacle mask. This is still
    A*, but NOT the same distance-only cost function as original benchmark.
    """
    import heapq
    sc=grid.cell(start);gc=grid.cell(goal)
    if not grid.valid_cell(sc) or not grid.valid_cell(gc):return [],0
    moves=((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1))
    heuristic=lambda rc:math.dist(rc,gc)*grid.resolution
    queue=[(heuristic(sc),0.,0,sc)]
    best={sc:0.};prev={sc:sc};visited=set();n=0;serial=0
    while queue:
        _,current_cost,_,cur=heapq.heappop(queue)
        if cur in visited or current_cost>best[cur]+1e-9:continue
        visited.add(cur);n+=1
        if cur==gc:
            cs=[cur]
            while cur!=sc:
                cur=prev[cur];cs.append(cur)
            cs.reverse();pts=[grid.xy(rc) for rc in cs]
            if grid.line_free(start,pts[0]):pts.insert(0,tuple(start))
            if grid.line_free(pts[-1],goal):pts.append(tuple(goal))
            return unique_waypoints(pts),n
        for dr,dc in moves:
            nxt=(cur[0]+dr,cur[1]+dc)
            if not grid.valid_cell(nxt) or nxt in visited:continue
            if dr and dc and not (grid.valid_cell((cur[0]+dr,cur[1])) and
                                  grid.valid_cell((cur[0],cur[1]+dc))):continue
            clearance=min(float(grid.clearance[cur]),float(grid.clearance[nxt]))
            proximity=max(0.,(target_clearance-clearance)/target_clearance)
            motion=grid.resolution*math.hypot(dr,dc)
            new_cost=current_cost+motion*(1.+weight*proximity*proximity)
            if new_cost<best.get(nxt,float('inf'))-1e-9:
                best[nxt]=new_cost;prev[nxt]=cur
                serial+=1;heapq.heappush(queue,(new_cost+heuristic(nxt),new_cost,serial,nxt))
    return [],n
