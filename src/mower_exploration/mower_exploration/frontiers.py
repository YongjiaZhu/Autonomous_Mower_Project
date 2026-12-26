"""Fast, conservative frontier selection for 2D occupancy grids (ROS-free).

Goals always lie in observed, collision-inflated free space connected to the robot.
Scoring combines grid shortest-path length with local unknown-area information gain.
This is a geometric shortlist, not a replacement for Nav2 collision checking.
"""
from collections import deque
import math
import numpy as np

try:
    from scipy.ndimage import distance_transform_edt
except ImportError:  # still works on a minimal ROS2 Humble installation
    distance_transform_edt = None


def grid_index(x, y, width, height):
    return y * width + x if 0 <= x < width and 0 <= y < height else None


def to_grid(wx, wy, origin_x, origin_y, origin_yaw, resolution, width, height):
    dx, dy = wx - origin_x, wy - origin_y
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    gx = math.floor((c * dx + s * dy) / resolution)
    gy = math.floor((-s * dx + c * dy) / resolution)
    return (gx, gy) if grid_index(gx, gy, width, height) is not None else None


def to_world(gx, gy, origin_x, origin_y, origin_yaw, resolution):
    lx, ly = (gx + .5) * resolution, (gy + .5) * resolution
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    return origin_x + c * lx - s * ly, origin_y + s * lx + c * ly


def inflated_safe(data, resolution, clearance_m=.46, free_threshold=15):
    """Observed free cells at least `clearance_m` away from non-free or map edges."""
    free = (data >= 0) & (data <= free_threshold)
    radius = int(math.ceil(clearance_m / resolution))
    if distance_transform_edt is not None:
        padded = np.pad(free, 1, mode='constant', constant_values=False)
        d = distance_transform_edt(padded)[1:-1, 1:-1]
        return free & (d * resolution > clearance_m)
    # Equivalent, conservative fallback without scipy (only on minimal setups).
    safe = free.copy()
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if (dx * dx + dy * dy) * resolution**2 > clearance_m**2:
                continue
            shifted = np.zeros_like(free)
            yl, yh = max(0, -dy), min(data.shape[0], data.shape[0] - dy)
            xl, xh = max(0, -dx), min(data.shape[1], data.shape[1] - dx)
            if yl < yh and xl < xh:
                shifted[yl + dy:yh + dy, xl + dx:xh + dx] = free[yl:yh, xl:xh]
            safe &= shifted
    return safe


def reachable_distances(safe, robot_gx, robot_gy, max_seed_cells=15):
    """Shortest path length on 4-connected safe cells, in grid steps."""
    h, w = safe.shape
    dist = np.full((h, w), -1, dtype=np.int32)
    seed = None
    if 0 <= robot_gx < w and 0 <= robot_gy < h and safe[robot_gy, robot_gx]:
        seed = (robot_gx, robot_gy)
    else:
        for radius in range(1, max_seed_cells + 1):
            x0, x1 = max(0, robot_gx - radius), min(w, robot_gx + radius + 1)
            y0, y1 = max(0, robot_gy - radius), min(h, robot_gy + radius + 1)
            if x0 >= x1 or y0 >= y1:
                continue
            ys, xs = np.nonzero(safe[y0:y1, x0:x1])
            if len(xs):
                ds = (xs + x0 - robot_gx)**2 + (ys + y0 - robot_gy)**2
                i = int(np.argmin(ds))
                seed = (int(xs[i] + x0), int(ys[i] + y0))
                break
    if seed is None:
        return dist
    q = deque([seed])
    dist[seed[1], seed[0]] = 0
    while q:
        x, y = q.popleft()
        next_step = dist[y, x] + 1
        for nx, ny in ((x+1, y), (x-1, y), (x, y+1), (x, y-1)):
            if 0 <= nx < w and 0 <= ny < h and safe[ny, nx] and dist[ny, nx] < 0:
                dist[ny, nx] = next_step
                q.append((nx, ny))
    return dist


def reachable_mask(safe, robot_gx, robot_gy, max_seed_cells=15):
    return reachable_distances(safe, robot_gx, robot_gy, max_seed_cells) >= 0


def frontier_mask(data, free_threshold=15):
    free = (data >= 0) & (data <= free_threshold)
    unknown = data == -1
    adjacent = np.zeros_like(free)
    adjacent[1:, :] |= unknown[:-1, :]
    adjacent[:-1, :] |= unknown[1:, :]
    adjacent[:, 1:] |= unknown[:, :-1]
    adjacent[:, :-1] |= unknown[:, 1:]
    return free & adjacent


def connected_frontiers(frontier):
    h, w = frontier.shape
    visited = np.zeros_like(frontier)
    for yy, xx in zip(*np.where(frontier)):
        if visited[yy, xx]:
            continue
        cluster, q = [], deque([(int(xx), int(yy))])
        visited[yy, xx] = True
        while q:
            x, y = q.popleft()
            cluster.append((x, y))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    nx, ny = x + dx, y + dy
                    if 0 <= nx < w and 0 <= ny < h and frontier[ny, nx] and not visited[ny, nx]:
                        visited[ny, nx] = True
                        q.append((nx, ny))
        yield cluster


def _integral_unknown(data):
    unknown = (data == -1).astype(np.int32)
    return np.pad(unknown.cumsum(axis=0).cumsum(axis=1), ((1, 0), (1, 0)))


def _unknown_area(ii, x, y, r, resolution):
    h, w = ii.shape[0]-1, ii.shape[1]-1
    x0, x1 = max(0, x-r), min(w, x+r+1)
    y0, y1 = max(0, y-r), min(h, y+r+1)
    n = int(ii[y1,x1] - ii[y0,x1] - ii[y1,x0] + ii[y0,x0])
    return n * resolution**2


def select_goals(data, resolution, robot_cell, origin, min_frontier_cells=6,
                 clearance_m=.46, min_goal_distance_m=.8, max_candidates=8,
                 rejected_world=None, visited_world=None,
                 gain_radius_m=3.0, gain_weight=0.04,
                 travel_weight=1.0, revisit_radius_m=1.0):
    """Rank tuples (score, world_x, world_y, frontier_cluster_cell_count).

    Faster than globally sorting all safe cells per frontier: searches a local
    window near sampled frontier points, uses BFS path length instead of raw
    Euclidean distance and estimates unknown-area gain via integral image.
    """
    h, w = data.shape
    rx, ry = robot_cell
    safe = inflated_safe(data, resolution, clearance_m)
    distances = reachable_distances(safe, rx, ry,
                                    max_seed_cells=max(1, int(.65 / resolution)))
    if not np.any(distances >= 0):
        return []
    frontier = frontier_mask(data)
    ii = _integral_unknown(data)
    ox, oy, theta = origin
    blocked = rejected_world or []
    visited = visited_world or []
    scan_radius = max(2, int(math.ceil(1.35 / resolution)))
    gain_radius = max(1, int(round(gain_radius_m / resolution)))
    goals = []
    for cluster in connected_frontiers(frontier):
        if len(cluster) < min_frontier_cells:
            continue
        # Sample all portions of a long cluster instead of only points near
        # the robot; this avoids repeatedly targeting the same boundary end.
        ordered = sorted(cluster, key=lambda p: (p[0]-rx)**2 + (p[1]-ry)**2)
        stride = max(1, len(ordered)//14)
        sampled = ordered[::stride][:14]
        best = None
        for fx, fy in sampled:
            x0, x1 = max(0, fx-scan_radius), min(w, fx+scan_radius+1)
            y0, y1 = max(0, fy-scan_radius), min(h, fy+scan_radius+1)
            local = distances[y0:y1, x0:x1]
            valid_y, valid_x = np.where(local >= 0)
            if not valid_x.size:
                continue
            # Avoid expensive global candidate sorting; inspect only the
            # closest 12 observation points to this frontier sample.
            d2 = (valid_x+x0-fx)**2 + (valid_y+y0-fy)**2
            nearest = np.argpartition(d2, min(12, len(d2))-1)[:12]
            for k in nearest:
                gx, gy = int(valid_x[k]+x0), int(valid_y[k]+y0)
                travel = float(distances[gy, gx]) * resolution
                if travel < min_goal_distance_m:
                    continue
                wx, wy = to_world(gx, gy, ox, oy, theta, resolution)
                if any(math.hypot(wx-bx, wy-by) < revisit_radius_m
                       for bx, by in blocked):
                    continue
                if any(math.hypot(wx-vx, wy-vy) < revisit_radius_m
                       for vx, vy in visited):
                    continue
                frontier_gap = math.sqrt(float(d2[k])) * resolution
                if frontier_gap > 1.35:
                    continue
                gain = min(30.0, _unknown_area(ii, gx, gy, gain_radius, resolution))
                score = (travel_weight*travel + .30*frontier_gap
                         - gain_weight*gain - .012*min(len(cluster), 100))
                candidate = (score, wx, wy, len(cluster))
                if best is None or score < best[0]:
                    best = candidate
        if best is not None:
            goals.append(best)
    return sorted(goals, key=lambda item: item[0])[:max_candidates]
