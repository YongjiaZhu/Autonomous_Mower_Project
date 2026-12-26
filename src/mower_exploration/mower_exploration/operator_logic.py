"""Pure state and LiDAR sector logic used by the two-stage operator tools."""
import math


def stage_notice(stage, exploration_state, second_started=False):
    if stage == 1 and exploration_state in ('STOPPED', 'FINISHED'):
        return ('REVIEW_HALF1', '第一阶段已停止：请在 RViz 检查左半区是否完整；确认后手动切换。')
    if stage == 2 and not second_started:
        return ('TRANSFER', '已存档第一半区：请手动低速驾驶通过通道，到达右半区后重新启动探索。')
    if stage == 2 and exploration_state in ('STOPPED', 'FINISHED'):
        return ('REVIEW_HALF2', '第二阶段已停止：检查两侧地图并保存最终快照。')
    if exploration_state == 'EXPLORING':
        return ('EXPLORING', '正在自动探索，勿同时发送手动速度指令。')
    return ('WAITING', '正在等待 Gazebo、SLAM 和 Frontier 状态。')


def sector_min(scan_ranges, angle_min, angle_increment, center, half_width, range_min=0.0):
    """Return minimum valid obstacle distance in a sector, inf for clear rays, None for no rays.

    This is a coarse 2D guard, NOT a substitute for Nav2/robot physical safety.
    """
    closest = math.inf
    present = False
    if not angle_increment or not math.isfinite(angle_increment):
        return None
    for i, value in enumerate(scan_ranges):
        theta = angle_min + i * angle_increment
        delta = math.atan2(math.sin(theta - center), math.cos(theta - center))
        if abs(delta) > half_width:
            continue
        present = True
        if math.isnan(value) or value <= range_min:
            continue
        if value < closest:
            closest = value
    return closest if present else None


def step_forward_speed(current, direction, min_speed=0.08, max_speed=0.20, step=0.02):
    """Adjust bounded teleop forward speed; GUI button never itself causes motion."""
    change = step if direction > 0 else -step if direction < 0 else 0.0
    return round(min(max_speed, max(min_speed, current + change)), 2)
