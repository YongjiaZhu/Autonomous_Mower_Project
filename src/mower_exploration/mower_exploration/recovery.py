"""Safe standoff observation poses after a failed Nav2 goal (ROS independent).

Only proposes robot-reachable, already-observed free-space cells. It never issues
velocity commands or crosses an unknown / occupied cell; Nav2 must revalidate.
"""
import math
import numpy as np
from .frontiers import inflated_safe, reachable_distances, to_world
try:
    from scipy.ndimage import distance_transform_edt
except ImportError:
    distance_transform_edt = None


def escape_candidates(grid, resolution, robot_cell, origin, *,
                      min_clearance_m=0.70, robot_clearance_m=0.48,
                      min_distance_m=0.65, max_distance_m=3.2,
                      rejected_world=None, max_candidates=4):
    """(score, x, y, 0, 'ESCAPE') tuples, ranked with open space preferred.

    The origin is the ROS OccupancyGrid origin, not the Gazebo world origin.
    Do not turn these waypoints into direct /cmd_vel commands.
    """
    free = (grid >= 0) & (grid <= 15)
    safe = inflated_safe(grid, resolution, robot_clearance_m)
    dist = reachable_distances(safe, *robot_cell,
                               max_seed_cells=max(1, int(.55/resolution)))
    if not np.any(dist >= 0):
        return []
    padded = np.pad(free, 1, mode='constant', constant_values=False)
    if distance_transform_edt is None:
        # Fallback only when SciPy is unavailable: use the conservative safety
        # mask and do not try to estimate which nearby spaces are more open.
        clearance = safe.astype(float) * (min_clearance_m + .1)
    else:
        clearance = distance_transform_edt(padded)[1:-1, 1:-1] * resolution
    stride = max(1, int(round(.20/resolution)))
    ys, xs = np.where((dist >= 0) & (clearance >= min_clearance_m) &
                       (dist * resolution >= min_distance_m) &
                       (dist * resolution <= max_distance_m))
    chosen = []
    ignored = rejected_world or []
    for x, y in zip(xs.tolist(), ys.tolist()):
        if x % stride != 0 or y % stride != 0:
            continue
        wx, wy = to_world(x, y, *origin, resolution)
        if any(math.hypot(wx-fx, wy-fy) < 1.15 for fx, fy in ignored):
            continue
        travel = dist[y, x] * resolution
        openness = min(float(clearance[y, x]), 1.5)
        score = .8*travel - 1.8*openness
        chosen.append((score, wx, wy, 0, 'ESCAPE'))
    chosen.sort(key=lambda c: c[0])
    filtered = []
    for c in chosen:
        if any(math.hypot(c[1]-p[1], c[2]-p[2]) < .85 for p in filtered):
            continue
        filtered.append(c)
        if len(filtered) == max_candidates:
            break
    return filtered
