"""ROS-independent path following primitives for mower Gazebo stage-2 experiments.

Coordinates are in Gazebo world XY; vehicle heading is in radians.
The tracker does not claim collision-free *dynamic* trajectories. All paths must
be checked on a footprint-inflated collision grid before execution.
"""
from dataclasses import dataclass
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clip(x, lo, hi):
    return max(lo, min(hi, x))


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def projection(points, position):
    """Return closest arclength s and geometric distance to finite polyline."""
    if not points:
        raise ValueError('Empty trajectory')
    px, py = position
    if len(points) == 1:
        return 0., math.dist(points[0], position)
    best=(float('inf'), 0.)
    traveled=0.
    for a,b in zip(points, points[1:]):
        dx=b[0]-a[0];dy=b[1]-a[1]
        ds=math.hypot(dx,dy)
        if ds<1e-8:continue
        t=clip(((px-a[0])*dx+(py-a[1])*dy)/(ds*ds),0.,1.)
        x=a[0]+t*dx;y=a[1]+t*dy
        err=math.hypot(px-x,py-y)
        if err<best[0]:best=(err,traveled+t*ds)
        traveled+=ds
    return best[1],best[0]


def interpolate(points, s):
    if not points:raise ValueError('Empty path')
    if len(points)==1:return tuple(points[0])
    s=max(0.,s)
    for a,b in zip(points,points[1:]):
        d=math.dist(a,b)
        if s<=d or d<1e-8:
            k=clip(s/max(d,1e-9),0.,1.)
            return (a[0]+k*(b[0]-a[0]),a[1]+k*(b[1]-a[1]))
        s-=d
    return tuple(points[-1])


@dataclass
class Command:
    linear:float
    angular:float
    cross_track:float
    remaining:float
    done:bool


class SmoothPursuit:
    """Speed-ramped pure-pursuit with point-turn for large heading errors."""
    def __init__(self, points, speed=.35, lookahead=.7, max_angular=.95,
                 max_accel=.40, max_decel=.9, max_angular_accel=2.0,
                 goal_tolerance=.32):
        if len(points)<2:raise ValueError('Path must contain at least two points')
        if speed<=0 or lookahead<=0:raise ValueError('Speed / lookahead must be positive')
        self.path=[tuple(map(float,p)) for p in points]
        self.length=path_length(self.path)
        self.speed=float(speed);self.lookahead=float(lookahead)
        self.max_angular=float(max_angular);self.max_accel=float(max_accel)
        self.max_decel=float(max_decel);self.max_angular_accel=float(max_angular_accel)
        self.goal_tolerance=float(goal_tolerance)
        self.prev_v=0.;self.prev_w=0.;self.highest_s=0.

    def compute(self, x, y, yaw, dt):
        dt=clip(float(dt),0.01,0.25)
        s,dist=projection(self.path,(x,y))
        self.highest_s=max(s,self.highest_s)
        remaining=max(0.,self.length-self.highest_s)
        straight_goal=math.dist((x,y),self.path[-1])
        if straight_goal<=self.goal_tolerance:
            self.prev_v=0.;self.prev_w=0.
            return Command(0.,0.,dist,0.,True)
        # When near terminal segment, aim at the terminal waypoint.
        target=interpolate(self.path,min(self.length,self.highest_s+self.lookahead))
        angle=wrap(math.atan2(target[1]-y,target[0]-x)-yaw)
        curvature=2*math.sin(angle)/max(self.lookahead,math.dist((x,y),target),.1)
        # Decelerate in sharp turns and toward final goal.
        max_v=min(self.speed,
                  max(.12,self.speed/(1.+1.5*abs(curvature))),
                  max(.12,math.sqrt(max(0.,2*self.max_decel*straight_goal))))
        if abs(angle)>.80:
            max_v=0.  # Point turn, not a silent obstacle-distance safety stop.
            desired_w=clip(1.6*angle,-self.max_angular,self.max_angular)
        else:
            desired_w=clip(curvature*max_v,-self.max_angular,self.max_angular)
        v=clip(max_v,self.prev_v-self.max_decel*dt,self.prev_v+self.max_accel*dt)
        w=clip(desired_w,self.prev_w-self.max_angular_accel*dt,
               self.prev_w+self.max_angular_accel*dt)
        self.prev_v=v;self.prev_w=w
        return Command(v,w,dist,remaining,False)


def rotation(yaw, point):
    c=math.cos(yaw);s=math.sin(yaw)
    return (c*point[0]-s*point[1],s*point[0]+c*point[1])


class PoseAlignment:
    """Rigid planar transform inferred from one user-verified pose correspondence."""
    def __init__(self, odom_anchor, world_anchor):
        self.odom=tuple(odom_anchor);self.world=tuple(world_anchor)
        self.d_yaw=wrap(world_anchor[2]-odom_anchor[2])

    def to_world(self, x, y, yaw):
        dx,dy=rotation(self.d_yaw,(x-self.odom[0],y-self.odom[1]))
        return (self.world[0]+dx,self.world[1]+dy,wrap(yaw+self.d_yaw))

    def to_odom(self, x, y):
        dx,dy=rotation(-self.d_yaw,(x-self.world[0],y-self.world[1]))
        return (self.odom[0]+dx,self.odom[1]+dy)
