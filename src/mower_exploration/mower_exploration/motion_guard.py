"""ROS-independent, sliding-window translational stall / oscillation detector."""
from collections import deque
from math import hypot


class MotionGuard:
    def __init__(self, stationary_window_s=12.0, oscillation_window_s=18.0):
        self.samples = deque()
        self.stationary_window_s = stationary_window_s
        self.oscillation_window_s = oscillation_window_s

    def reset(self):
        self.samples.clear()

    def observe(self, when, x, y):
        self.samples.append((float(when), float(x), float(y)))
        while self.samples and when - self.samples[0][0] > self.oscillation_window_s:
            self.samples.popleft()
        if len(self.samples) < 3:
            return None
        total_motion = sum(hypot(b[1]-a[1], b[2]-a[2])
                           for a, b in zip(self.samples, list(self.samples)[1:]))
        net = hypot(x-self.samples[0][1], y-self.samples[0][2])
        span = when-self.samples[0][0]
        if span >= self.stationary_window_s and total_motion < .18 and net < .12:
            return 'NO_TRANSLATION'
        if span >= self.oscillation_window_s - 1.0 and total_motion > .45 and net < .38:
            return 'OSCILLATION'
        return None


def should_escape_after_failure(*, stuck_guard_triggered,
                                goal_duration_s, net_displacement_m,
                                stuck_timeout_s, stuck_min_displacement_m):
    """Only treat navigation *failure* as physical entrapment with evidence.

    Nav2 may reject/abort a target because its route became invalid. Such a
    failure is not sufficient reason to force the robot into ESCAPE mode.
    """
    if stuck_guard_triggered:
        return True
    return (goal_duration_s >= stuck_timeout_s and
            net_displacement_m is not None and
            net_displacement_m < stuck_min_displacement_m)
