"""Small ROS-independent, conservative exploration efficiency helpers."""

def goal_time_budget(distance_m, nominal_speed=0.25, minimum=48.0, maximum=115.0):
    """Allow travel + detours, but do not wait 130s for a 1m goal.

    Nominal speed is an upper planning reference, not the commanded speed.
    """
    if nominal_speed <= 0 or maximum < minimum:
        raise ValueError('Invalid speed or time bounds')
    return max(minimum, min(maximum, 25.0 + 2.4 * max(0., distance_m) / nominal_speed))


def progress_level(state, percent, target):
    """User-facing distinction: percentage target != certified map completion."""
    if state in ('STOPPED', 'FINISHED'):
        return 'REVIEW_REQUIRED'
    if state == 'EXPLORING' and percent >= target:
        return 'TARGET_REACHED_REVIEW'
    return 'IN_PROGRESS' if state == 'EXPLORING' else 'WAITING'
