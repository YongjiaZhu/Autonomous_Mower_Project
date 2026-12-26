"""Map-constrained lawn-mower scan lines and gap-aware exploration (ROS-free).

All outputs are *poses in known, inflated-free, robot-connected cells*, never
velocity commands. A Nav2 ComputePathToPose preflight is REQUIRED before motion.
The planner uses the fixed map X/Y axes for horizontal sweep lanes; it will
switch to Frontier when there is no safe or informative sweep continuation.
"""
import math
import numpy as np

from .frontiers import (inflated_safe, reachable_distances, to_world,
                        _integral_unknown, _unknown_area)


def _world_arrays(xs, ys, resolution, origin):
    ox, oy, theta = origin
    c, s = math.cos(theta), math.sin(theta)
    return (ox + (c * (xs + .5) - s * (ys + .5)) * resolution,
            oy + (s * (xs + .5) + c * (ys + .5)) * resolution)


def _line_safe(safe, start, end):
    """Conservative Bresenham check. A blocked line may still have a Nav2 detour."""
    x0, y0 = start
    x1, y1 = end
    steps = max(abs(x1-x0), abs(y1-y0), 1)
    h, w = safe.shape
    for i in range(steps+1):
        x = int(round(x0 + (x1-x0)*i/steps))
        y = int(round(y0 + (y1-y0)*i/steps))
        if not (0 <= x < w and 0 <= y < h and safe[y, x]):
            return False
    return True


class SweepStrategy:
    """Stateful scan-line selector; Nav2 owns all trajectory execution.

    Sweep waypoints are chosen only when they can reveal enough unknown map.
    A waypoint past a flowerbed may be tagged REJOIN if its straight segment
    crosses inflated obstacles, *provided* a safe connected detour exists.
    """

    def __init__(self):
        self.lane_y = None
        self.direction = 1
        self.completed = 0
        self.failed = 0
        self.lane_shifts = 0

    def reset(self):
        self.__init__()

    def goal_sent(self, label, x, y, robot_x=None):
        if label in ('SWEEP', 'REJOIN'):
            if self.lane_y is not None and abs(self.lane_y-y) >= .8:
                self.lane_shifts += 1
            if robot_x is not None and abs(x-robot_x) >= .2:
                self.direction = 1 if x > robot_x else -1
            self.lane_y = y

    def goal_result(self, label, success, robot_y=None):
        if label in ('SWEEP', 'REJOIN'):
            if success:
                self.completed += 1
                self.failed = 0
            else:
                self.failed += 1
                # Blocked straight line: stop pursuing that lane for now.
                self.lane_y = None
                self.direction *= -1
        elif success and label != 'ESCAPE':
            # Frontier or gateway changed the operating region: re-anchor scan.
            self.lane_y = None

    def choose(self, grid, resolution, robot_cell, origin, *,
               clearance_m=.50, lane_spacing_m=2.2,
               lookahead_m=4.5, min_step_m=.40,
               min_gain_m2=.70, sensor_gain_radius_m=2.6,
               rejected_world=None, visited_world=None, max_candidates=3):
        """Return (score,x,y,information_cells,label) candidates.

        Row selection is a preference, not mandatory: nearby parallel rows are
        considered so a blocked row can be bypassed without driving blind.
        """
        if not (grid.ndim == 2 and resolution > 0 and len(robot_cell) == 2):
            return []
        rx, ry = robot_cell
        h, w = grid.shape
        if not (0 <= rx < w and 0 <= ry < h):
            return []
        safe = inflated_safe(grid, resolution, clearance_m)
        dist = reachable_distances(safe, rx, ry,
                                   max_seed_cells=max(1, int(.60/resolution)))
        ys, xs = np.nonzero(dist >= 0)
        if not len(xs) or not np.any(grid == -1):
            return []
        wxs, wys = _world_arrays(xs, ys, resolution, origin)
        robot_wx, robot_wy = to_world(rx, ry, *origin, resolution)
        base_y = robot_wy if self.lane_y is None else self.lane_y
        # Prefer active row; then rows displaced by LiDAR mapping pitch.
        row_offsets = (0., lane_spacing_m, -lane_spacing_m,
                       .5*lane_spacing_m, -.5*lane_spacing_m)
        ii = _integral_unknown(grid)
        r = max(1, int(round(sensor_gain_radius_m/resolution)))
        ignored = list(rejected_world or []) + list(visited_world or [])
        candidates = []
        row_band = max(.20, min(.35, .12*lane_spacing_m))
        for row_i, offset in enumerate(row_offsets):
            lane_y = base_y + offset
            row_ids = np.flatnonzero(np.abs(wys-lane_y) <= row_band)
            if len(row_ids) == 0:
                continue
            # On a new parallel row, prefer the reverse traverse (boustrophedon).
            preferred = self.direction if row_i == 0 else -self.direction
            for dir_i, direction in enumerate((preferred, -preferred)):
                # Target should advance along a lane instead of short zigzags.
                forward = (wxs[row_ids]-robot_wx)*direction
                valid = (forward >= min_step_m) & (forward <= lookahead_m)
                possible = row_ids[valid]
                if len(possible) == 0:
                    continue
                # Fewer candidates and fewer Nav2 calls at 5 cm resolution.
                order = possible[np.argsort(-np.abs(wxs[possible]-robot_wx))]
                kept_in_direction = 0
                for idx in order:
                    ix, iy = int(xs[idx]), int(ys[idx])
                    x, y = float(wxs[idx]), float(wys[idx])
                    if any(math.hypot(x-px, y-py) < .90 for px, py in ignored):
                        continue
                    path_len = dist[iy, ix]*resolution
                    euclid = math.hypot(x-robot_wx, y-robot_wy)
                    if path_len > max(2.5, 2.3*euclid):
                        continue  # avoid extremely long detours/looping
                    gain = _unknown_area(ii, ix, iy, r, resolution)
                    if gain < min_gain_m2:
                        continue
                    straight = _line_safe(safe, (rx, ry), (ix, iy))
                    label = 'SWEEP' if straight else 'REJOIN'
                    # Reward information per route cost and continuous lanes.
                    score = (-17.0 - .13*min(gain, 24.)
                             + .22*path_len - .13*min(abs(x-robot_wx), 5.)
                             + .9*row_i + 1.2*dir_i
                             + (2.0 if not straight else 0.0))
                    candidates.append((score, x, y,
                                       int(gain/resolution**2), label))
                    kept_in_direction += 1
                    if kept_in_direction >= 3:
                        break
        candidates.sort(key=lambda g: g[0])
        chosen = []
        for g in candidates:
            if any(math.hypot(g[1]-p[1], g[2]-p[2]) < .80 for p in chosen):
                continue
            chosen.append(g)
            if len(chosen) >= max_candidates:
                break
        return chosen


def select_gap_goals(grid, resolution, robot_cell, origin, *,
                     clearance_m=.50, min_step_m=.55,
                     max_distance_m=7.0, sensor_gain_radius_m=3.6,
                     rejected_world=None, visited_world=None,
                     max_candidates=2):
    """Prioritize *already known traversable* openings between mapped walls.

    Detect candidate narrow corridors where occupied cells flank a known-safe
    center and the free corridor extends forward. Unknown cells never count as
    wall evidence. Deliberately conservative to avoid inventing a gateway.
    """
    h, w = grid.shape
    rx, ry = robot_cell
    if not (0 <= rx < w and 0 <= ry < h):
        return []
    safe = inflated_safe(grid, resolution, clearance_m)
    dist = reachable_distances(safe, rx, ry,
                               max_seed_cells=max(1, int(.60/resolution)))
    stride = max(1, int(round(.25/resolution)))
    side_min = max(1, int(math.ceil((clearance_m+.10)/resolution)))
    side_max = max(side_min+1, int(math.ceil(1.65/resolution)))
    ahead = max(1, int(round(.50/resolution)))
    yy, xx = np.nonzero((dist >= 0) &
                        (dist*resolution >= min_step_m) &
                        (dist*resolution <= max_distance_m))
    ii = _integral_unknown(grid)
    rr = max(1, int(round(sensor_gain_radius_m/resolution)))
    blocked = list(rejected_world or []) + list(visited_world or [])
    proposals = []
    for y, x in zip(yy, xx):
        if x % stride or y % stride or x < side_max or x+side_max >= w or \
                y < side_max or y+side_max >= h:
            continue
        # Check for flanking obstacles to either side of a free passage.
        walls_x = (np.any(grid[y, x-side_max:x-side_min+1] >= 65) and
                   np.any(grid[y, x+side_min:x+side_max+1] >= 65))
        walls_y = (np.any(grid[y-side_max:y-side_min+1, x] >= 65) and
                   np.any(grid[y+side_min:y+side_max+1, x] >= 65))
        if not (walls_x or walls_y):
            continue
        if walls_x and not (safe[y-ahead, x] and safe[y+ahead, x]):
            continue
        if walls_y and not (safe[y, x-ahead] and safe[y, x+ahead]):
            continue
        xw, yw = to_world(int(x), int(y), *origin, resolution)
        if any(math.hypot(xw-bx, yw-by) < 1.1 for bx, by in blocked):
            continue
        gain = _unknown_area(ii, int(x), int(y), rr, resolution)
        if gain < .9:
            continue
        path_length = dist[y, x]*resolution
        score = -31.0 + .28*path_length - .18*min(gain, 18.)
        proposals.append((score, xw, yw, int(gain/resolution**2), 'GAP'))
    proposals.sort(key=lambda c: c[0])
    chosen = []
    for p in proposals:
        if any(math.hypot(p[1]-c[1], p[2]-c[2]) < 1.3 for c in chosen):
            continue
        chosen.append(p)
        if len(chosen) >= max_candidates:
            break
    return chosen
