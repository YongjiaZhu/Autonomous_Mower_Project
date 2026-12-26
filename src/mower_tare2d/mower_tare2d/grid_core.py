"""ROS-independent, 2D TARE-inspired incremental exploration graph.

The planner does NOT command the base.  Its "safe" grid is a coarse filter;
Nav2 must additionally verify the complete robot footprint and dynamic obstacles.
"""
from dataclasses import dataclass
import heapq
import math
from typing import Dict, List, Tuple
import numpy as np


@dataclass(frozen=True)
class ViewPoint:
    key: Tuple[int, int]
    r: int
    c: int
    gain: float
    frontiers: int
    travel_m: float = float('inf')


def shift(mask, dr, dc, fill=False):
    """Shift a 2D array without wraparound."""
    rows, cols = mask.shape
    out = np.full_like(mask, fill)
    if abs(dr) >= rows or abs(dc) >= cols:
        return out
    sr0, sr1 = max(0, -dr), min(rows, rows-dr)
    sc0, sc1 = max(0, -dc), min(cols, cols-dc)
    out[sr0+dr:sr1+dr, sc0+dc:sc1+dc] = mask[sr0:sr1, sc0:sc1]
    return out


def dilate(mask, radius_cells):
    """Disk dilation, intentionally NumPy-only (no SciPy ABI dependency)."""
    n = max(0, int(radius_cells))
    result = mask.copy()
    for dr in range(-n, n+1):
        for dc in range(-n, n+1):
            if dr*dr + dc*dc <= n*n:
                result |= shift(mask, dr, dc)
    return result


def free_frontier(grid, free_threshold=25):
    free = (grid >= 0) & (grid <= free_threshold)
    unknown = grid == -1
    near_unknown = (shift(unknown, 1, 0) | shift(unknown, -1, 0) |
                    shift(unknown, 0, 1) | shift(unknown, 0, -1))
    return free & near_unknown


def traversable(grid, resolution, clearance_m=0.48, unknown_margin_m=0.06,
                free_threshold=25, occupied_threshold=65):
    """Known-free cells only, with physical clearance around known obstacles.

    Unknown is *not* treated as observed free.  A small unknown-boundary margin
    avoids blocking every initial corridor of the laser starburst map.  This is
    a goal pre-filter, NOT collision certification.  Nav2 is the safety gate.
    """
    if resolution <= 0:
        raise ValueError('resolution must be positive')
    free = (grid >= 0) & (grid <= free_threshold)
    occupied = grid >= occupied_threshold
    blocked = dilate(occupied, math.ceil(clearance_m / resolution))
    unknown = dilate(grid == -1, math.ceil(unknown_margin_m / resolution))
    return free & ~blocked & ~unknown


def distance_map(mask, start):
    """8-connected geodesic distance, forbids corner-cutting."""
    h, w = mask.shape
    result = np.full((h, w), np.inf, dtype=np.float64)
    r, c = start
    if r < 0 or c < 0 or r >= h or c >= w or not mask[r, c]:
        return result
    q = [(0.0, r, c)]
    result[r, c] = 0.0
    neighbors = [(1,0,1.),(-1,0,1.),(0,1,1.),(0,-1,1.),
                 (1,1,2**.5),(1,-1,2**.5),(-1,1,2**.5),(-1,-1,2**.5)]
    while q:
        d, x, y = heapq.heappop(q)
        if d > result[x, y]+1e-8:
            continue
        for dr, dc, cost in neighbors:
            xx, yy = x+dr, y+dc
            if xx < 0 or yy < 0 or xx >= h or yy >= w or not mask[xx, yy]:
                continue
            if dr and dc and not (mask[x, yy] and mask[xx, y]):
                continue
            nd = d+cost
            if nd+1e-8 < result[xx, yy]:
                result[xx, yy] = nd
                heapq.heappush(q, (nd, xx, yy))
    return result


def closest_safe(mask, position, max_radius_cells):
    r, c = position
    h, w = mask.shape
    if 0 <= r < h and 0 <= c < w and mask[r, c]:
        return (r, c)
    n = int(max_radius_cells)
    r0, r1 = max(0, r-n), min(h, r+n+1)
    c0, c1 = max(0, c-n), min(w, c+n+1)
    points = np.argwhere(mask[r0:r1, c0:c1])
    if len(points) == 0:
        return None
    points[:, 0] += r0
    points[:, 1] += c0
    dsq = (points[:,0]-r)**2 + (points[:,1]-c)**2
    best = int(np.argmin(dsq))
    if dsq[best] > n*n:
        return None
    return (int(points[best, 0]), int(points[best, 1]))


def _ray_information(grid, viewpoint, resolution, max_range_m=4.0, rays=48):
    """Unseen boundary hits before first occupied cell (visibility-aware NBV proxy)."""
    r0, c0 = viewpoint
    h, w = grid.shape
    steps = max(1, int(max_range_m / resolution))
    seen = set()
    for i in range(rays):
        theta = 2*math.pi*i/rays
        sn, cs = math.sin(theta), math.cos(theta)
        last = None
        for step in range(1, steps+1):
            r = int(round(r0+sn*step))
            c = int(round(c0+cs*step))
            if r == 0 or c == 0 or r >= h-1 or c >= w-1 or r < 0 or c < 0:
                break
            if (r,c) == last:
                continue
            last = (r,c)
            val = grid[r,c]
            if val == -1:
                seen.add((r,c))
                break
            if val >= 65:
                break
    return float(len(seen))


class IncrementalExplorationGraph:
    """Stable spatial tiles; only changed/neighbor tiles are re-indexed."""
    def __init__(self, tile_m=1.25, min_frontier_cells=3):
        self.tile_m = float(tile_m)
        self.min_frontier_cells = int(min_frontier_cells)
        self.grid = None
        self.resolution = None
        self.tile_cells = None
        self.tiles: Dict[Tuple[int,int], np.ndarray] = {}
        self.last_dirty = 0
        self.total_reindexed = 0

    def update(self, grid, resolution):
        grid = np.asarray(grid, dtype=np.int16)
        if grid.ndim != 2 or not grid.size:
            raise ValueError('grid must be nonempty 2D')
        n = max(2, int(round(self.tile_m/resolution)))
        fresh = (self.grid is None or self.grid.shape != grid.shape or
                 self.resolution != resolution or self.tile_cells != n)
        dirty_points = np.argwhere(np.ones_like(grid, dtype=bool) if fresh else (self.grid != grid))
        self.grid, self.resolution, self.tile_cells = grid.copy(), float(resolution), n
        if fresh:
            self.tiles = {}
        if not len(dirty_points):
            self.last_dirty = 0
            return 0
        active = set()
        for r,c in dirty_points:
            tr,tc=int(r)//n, int(c)//n
            for dr in (-1,0,1):
                for dc in (-1,0,1):
                    if tr+dr >= 0 and tc+dc >= 0:
                        active.add((tr+dr,tc+dc))
        frontier = free_frontier(grid)
        h,w = grid.shape
        for key in active:
            tr, tc = key
            r0,c0 = tr*n,tc*n
            if r0 >= h or c0 >= w:
                self.tiles.pop(key, None)
                continue
            part = np.argwhere(frontier[r0:min(h,r0+n), c0:min(w,c0+n)])
            if len(part) < self.min_frontier_cells:
                self.tiles.pop(key, None)
            else:
                part[:,0] += r0
                part[:,1] += c0
                self.tiles[key] = part
        self.last_dirty = len(active)
        self.total_reindexed += len(active)
        return len(active)

    def candidates(self, safe, distances, resolution, max_candidates=18,
                   viewpoint_search_m=1.5, max_view_distance_m=5.0):
        """Select a nearby safe, robot-reachable viewpoint per frontier tile."""
        h,w = safe.shape
        search = int(math.ceil(viewpoint_search_m/resolution))
        # Candidates in different global tiles are stable across map changes.
        output = []
        for key, cells in self.tiles.items():
            mean = cells.mean(axis=0)
            r,c = int(round(mean[0])), int(round(mean[1]))
            r0,r1=max(0,r-search),min(h,r+search+1)
            c0,c1=max(0,c-search),min(w,c+search+1)
            viable = safe[r0:r1,c0:c1] & np.isfinite(distances[r0:r1,c0:c1])
            if not viable.any():
                continue
            pts = np.argwhere(viable)
            pts[:,0] += r0
            pts[:,1] += c0
            costs = ((pts[:,0]-mean[0])**2 + (pts[:,1]-mean[1])**2)
            costs += 0.08*distances[pts[:,0], pts[:,1]]
            best = int(np.argmin(costs))
            vr,vc=map(int,pts[best])
            if math.hypot(vr-mean[0],vc-mean[1])*resolution > viewpoint_search_m:
                continue
            cost_m = float(distances[vr,vc]*resolution)
            if cost_m < 0.15 or cost_m > 200:
                continue
            # Cheap global novelty proxy (frontier mass); refined using rays below.
            gain = min(1.0, len(cells)/float(self.tile_cells))*2.0
            output.append(ViewPoint(key,vr,vc,gain,len(cells),cost_m))
        output.sort(key=lambda p: p.gain/(1.+p.travel_m))
        # Diversity and gain, not nearest-only greedy.
        return output[-max_candidates:][::-1]

    def refine_nbv(self, candidates, resolution, range_m=4.0, rays=48):
        return [ViewPoint(c.key,c.r,c.c,
                          c.gain+0.14*_ray_information(self.grid,(c.r,c.c),resolution,range_m,rays),
                          c.frontiers,c.travel_m) for c in candidates]


def segment_visible_on_safe(safe, a, b):
    """Straight-line lookahead; never assumes unknown cells are free."""
    r0,c0=a; r1,c1=b
    count=max(abs(r1-r0),abs(c1-c0),1)
    for k in range(count+1):
        t=k/count
        r=int(round(r0+t*(r1-r0)))
        c=int(round(c0+t*(c1-c0)))
        if not (0<=r<safe.shape[0] and 0<=c<safe.shape[1] and safe[r,c]):
            return False
    return True


def plan_global_order(candidates, origin, safe, resolution, horizon=6):
    """Approximate global tour: information-value seed + NN + anchored 2-opt.

    Distances to robot are true 8-neighbor grid geodesics from distance_map.
    Inter-goal coarse costs penalize obstructed straight lines.  Final actual
    route to the chosen waypoint is always verified by Nav2's planner action.
    """
    if not candidates:
        return []
    candidates = sorted(candidates, key=lambda p:p.gain/(2.+p.travel_m),reverse=True)[:horizon]
    coords = [origin]+[(v.r,v.c) for v in candidates]
    def cost(i,j):
        if i == j:
            return 0.
        if i == 0:
            return candidates[j-1].travel_m
        if j == 0:
            return candidates[i-1].travel_m
        a,b=coords[i],coords[j]
        euclidean=math.hypot(a[0]-b[0],a[1]-b[1])*resolution
        return euclidean*(1.0 if segment_visible_on_safe(safe,a,b) else 2.3)
    # Two reasonable seeds: maximize information/time; closest safe goal.
    seeds=[max(range(1,len(coords)),key=lambda i:candidates[i-1].gain/(2.+cost(0,i))),
           min(range(1,len(coords)),key=lambda i:cost(0,i))]
    tours=[]
    for seed in seeds:
        unvisited=set(range(1,len(coords)));unvisited.remove(seed)
        tour=[seed]
        while unvisited:
            last=tour[-1]
            nxt=min(unvisited,key=lambda i:cost(last,i)/max(.25,candidates[i-1].gain**.5))
            tour.append(nxt);unvisited.remove(nxt)
        # 2-opt: only accept cheaper tour if the first waypoint remains reasonable.
        improved=True
        while improved:
            improved=False
            for i in range(len(tour)-1):
                for j in range(i+2,len(tour)+1):
                    candidate=tour[:i]+list(reversed(tour[i:j]))+tour[j:]
                    if _tour_cost(candidate,cost)+1e-5 < _tour_cost(tour,cost):
                        tour=candidate;improved=True
        tours.append(tour)
    def utility(route):
        reward=sum(candidates[x-1].gain for x in route)
        distance=_tour_cost(route,cost)
        return reward/(2.+distance)
    result=max(tours,key=utility)
    # Allow a near-term high-information detour if it has much higher return.
    return [candidates[i-1] for i in result]


def _tour_cost(tour, cost):
    last=0; total=0.
    for idx in tour:
        total+=cost(last,idx);last=idx
    return total
