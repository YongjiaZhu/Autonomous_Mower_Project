"""Standalone velocity guard calculations: conservative simulation defaults."""
import math


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def sector_min(scan, center, half_width):
    distances = []
    for i, distance in enumerate(scan.ranges):
        angle = scan.angle_min + scan.angle_increment * i
        delta = (angle - center + math.pi) % (2*math.pi) - math.pi
        if abs(delta) > half_width:
            continue
        if math.isinf(distance) and distance > 0:
            distances.append(float(scan.range_max))
        elif math.isfinite(distance) and scan.range_min < distance <= scan.range_max:
            distances.append(distance)
    return min(distances) if distances else None


def stop_distance(speed, decel=1.0, latency=0.3, margin=0.55):
    return margin + abs(speed) * latency + speed*speed/(2*max(decel, 0.01))


def allowed_translation(scan, forward, requested, decel=1.0):
    obstacle = sector_min(scan, 0 if forward else math.pi, math.radians(32))
    if obstacle is None:
        return False, '前/后方激光视野不足，停止'
    need = stop_distance(requested, decel)
    if obstacle < need:
        return False, f'障碍距离 {obstacle:.2f} m，小于所需制动距离 {need:.2f} m'
    return True, ''


def allowed_rotation(scan, min_clearance=0.55):
    front = sector_min(scan, 0, math.radians(75))
    back = sector_min(scan, math.pi, math.radians(75))
    # A narrow front-only FOV cannot guarantee spin clearance.
    if front is None or back is None:
        return False, '转弯需要前后雷达视野，数据不足'
    if min(front, back) < min_clearance:
        return False, '附近障碍过近，不允许原地转向'
    return True, ''
