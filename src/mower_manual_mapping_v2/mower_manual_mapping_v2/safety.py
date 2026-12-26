"""LiDAR-based speed limiting; no blind bypass; independent of GUI and ROS.

Never infer guaranteed collision avoidance from 2D scan, which can miss low obstacles.
"""
import math


def sector_min(scan, center, half_width):
    distances = []
    valid_beams = 0
    for i, raw in enumerate(scan.ranges):
        angle = scan.angle_min + scan.angle_increment * i
        delta = (angle - center + math.pi) % (2.0 * math.pi) - math.pi
        if abs(delta) > half_width:
            continue
        if math.isinf(raw) and raw > 0 and math.isfinite(scan.range_max):
            distances.append(float(scan.range_max))  # unobstructed return up to sensor max
            valid_beams += 1
        elif math.isfinite(raw) and scan.range_min < raw <= scan.range_max:
            distances.append(float(raw))
            valid_beams += 1
    if valid_beams < 3:
        return None
    return min(distances)


def max_safe_speed(range_m, decel=1.0, latency=0.35, margin=0.55):
    """d >= margin + latency*v + v^2/(2*decel), returns max non-negative v."""
    if range_m is None or not math.isfinite(range_m):
        return 0.0
    available = float(range_m) - margin
    if available <= 0 or decel <= 0:
        return 0.0
    return max(0.0, math.sqrt((decel*latency)**2 + 2*decel*available) - decel*latency)


def translation_limit(scan, forward, cap, decel=1.0):
    """Unknown rear sector => no reverse; speed constrained by stop distance."""
    angle = 0.0 if forward else math.pi
    r = sector_min(scan, angle, math.radians(32))
    if r is None:
        return 0.0, '该方向雷达覆盖不足或无有效数据，已停车', None
    safe = max_safe_speed(r, decel=decel)
    allowed = max(0.0, min(float(cap), safe))
    reason = '' if allowed >= cap-0.02 else '障碍/制动距离限制，距离 %.2f m，安全上限 %.2f m/s' % (r, allowed)
    return allowed, reason, r


def rotation_allowed(scan, clearance=0.55):
    # Conservative for pure rotation; full rear visibility is important for a mower.
    front = sector_min(scan, 0.0, math.radians(75))
    rear = sector_min(scan, math.pi, math.radians(75))
    if front is None or rear is None:
        return False, '原地转向需要前后雷达视野，无法确认安全'
    if min(front, rear) < clearance:
        return False, '雷达显示周边过近，不允许原地转向'
    return True, ''
