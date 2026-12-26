"""Smooth manual drive commands. No LiDAR proximity clipping (simulation-only).

Position collision avoidance is NOT guaranteed. Immediate emergency stop and
focus-loss stop are handled by the GUI. Normal key release uses finite braking.
"""
from dataclasses import dataclass
import math


def slew(current, target, up_rate, down_rate, dt):
    """Rate-limit a signed quantity; crossing zero decelerates then accelerates."""
    dt = max(0.0, min(float(dt), 0.25))
    c, t = float(current), float(target)
    if c * t < 0:
        return slew(c, 0.0, up_rate, down_rate, dt)  # next tick begins opposite direction
    rate = max(0.001, (up_rate if abs(t)>abs(c) else down_rate))
    change = max(-rate*dt, min(rate*dt, t-c))
    nxt = c+change
    return t if abs(t-nxt)<1e-8 else nxt


@dataclass
class MotionProfile:
    max_forward: float = 2.2
    max_reverse: float = 1.2
    max_turn: float = 1.25
    accel: float = 1.8
    decel: float = 2.8
    angular_accel: float = 2.6
    angular_decel: float = 3.6
    lateral_accel: float = 1.1  # bound v * yaw-rate on a moving turn


class SmoothDrive:
    def __init__(self):
        self.linear = 0.0
        self.angular = 0.0

    def emergency_stop(self):
        self.linear = 0.0
        self.angular = 0.0

    def step(self, forward, turn, setting, dt, profile):
        """Inputs in -1,0,1. For steering-only keys, rotate smoothly in place."""
        forward = max(-1,min(1,int(forward)))
        turn = max(-1,min(1,int(turn)))
        setting = max(0.0,float(setting))
        vcap = profile.max_forward if forward>=0 else profile.max_reverse
        target_linear = forward * min(setting, max(0.0,vcap))
        self.linear = slew(self.linear, target_linear, profile.accel,profile.decel,dt)
        # At high velocity, reduce yaw-rate to avoid extremely sharp arcs.
        max_turn = max(0.0,profile.max_turn)
        if abs(self.linear) > 0.15:
            max_turn=min(max_turn, max(0.0,profile.lateral_accel)/abs(self.linear))
        target_angular = turn * max_turn
        self.angular=slew(self.angular,target_angular,profile.angular_accel,profile.angular_decel,dt)
        return self.linear,self.angular
