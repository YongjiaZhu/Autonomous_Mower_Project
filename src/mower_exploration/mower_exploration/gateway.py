"""Scene-aware gateway waypoint selection, never routing through unknown/occupied grid.

The garden world contains a central opening near Gazebo world (0, 0); with
robot spawn at (0,-5.8), the initial map coordinate is approximately (0,5.8).
All proposals are filtered through inflated known free space AND 4-neighbor
connectivity. Final path validity is independently checked by Nav2 planner.
"""
import math
import numpy as np
from .frontiers import inflated_safe, reachable_distances, to_world


def choose_gateway_step(grid, resolution, robot_cell, origin, *,
                        gateway_x=0.0, gateway_y=5.8, clearance_m=0.46,
                        rejected_world=None, visited_world=None,
                        min_step_m=0.70, improvement_m=0.65,
                        max_staging_error_m=3.0):
    """Return (wx, wy, stage_name, residual_m) or None.

    Target sequence: near-side of gap, gap center, far-side. Each step can be
    preceded by an intermediate observation point on connected explored space.
    No trajectory is ever executed directly by this function.
    """
    h, w = grid.shape
    rx, ry = robot_cell
    px, py = to_world(rx, ry, *origin, resolution)
    if py > gateway_y + 1.45:
        return None  # already crossed and entered northern lawn
    if py < gateway_y - 1.25:
        stage, target_y = 'GATE_APPROACH', gateway_y - 1.2
    elif py < gateway_y + .25:
        stage, target_y = 'GATE_CENTER', gateway_y + .35
    else:
        stage, target_y = 'GATE_EXIT', gateway_y + 1.8
    # Do not re-target the same recently visited/failed ground location.
    rejected_world = rejected_world or []
    visited_world = visited_world or []
    safe = inflated_safe(grid, resolution, clearance_m)
    dist = reachable_distances(safe, rx, ry, max_seed_cells=max(1, int(.65 / resolution)))
    sy, sx = np.nonzero(dist >= 0)
    if not len(sx):
        return None
    ox, oy, theta = origin
    c, s = math.cos(theta), math.sin(theta)
    wxs = ox + c*(sx+.5)*resolution - s*(sy+.5)*resolution
    wys = oy + s*(sx+.5)*resolution + c*(sy+.5)*resolution
    goal_distance = np.hypot(wxs-gateway_x, wys-target_y)
    current_distance = math.hypot(px-gateway_x, py-target_y)
    steps = dist[sy, sx] * resolution
    valid = ((steps > min_step_m) & (goal_distance <= max_staging_error_m)
             & (goal_distance < current_distance-improvement_m))
    for bx, by in rejected_world + visited_world:
        valid &= (wxs-bx)**2 + (wys-by)**2 > .85**2
    if not np.any(valid):
        return None
    indices = np.flatnonzero(valid)
    # Small bonus for short path while preferring closer-to-gate observation.
    score = goal_distance[indices] + .045 * steps[indices]
    idx = indices[int(np.argmin(score))]
    return float(wxs[idx]), float(wys[idx]), stage, float(goal_distance[idx])
