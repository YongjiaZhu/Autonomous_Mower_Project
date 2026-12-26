#!/usr/bin/env python3
"""Four *distinct* trajectory tracking laws for a differential-drive mower.

ROS-independent. Reference: fixed collision-checked A* polyline in Gazebo world XY.
PID: lateral-error PID + heading P + reference yaw-rate feedforward.
PP: existing stage-2 SmoothPursuit (same exact baseline code).
LQR: finite-horizon discrete Riccati on [lateral error, heading error] dynamics.
MPC: bounded nonlinear receding-horizon optimization of differential/unicycle model.
Shared supervisory yaw alignment and command slew limits are applied to all methods.
No controller in this module independently plans around unknown obstacles.
"""
import math
import time
from dataclasses import dataclass
import numpy as np
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'online'))
from tracking import SmoothPursuit, Command, wrap, clip, interpolate, projection, path_length
from path_tools import unique_waypoints

NAMES = ('PID', 'PurePursuit', 'LQR', 'MPC')


def tangent(path, s, distance=0.30):
    total = path_length(path)
    a = interpolate(path, max(0.0, s - distance))
    b = interpolate(path, min(total, s + distance))
    if math.dist(a, b) < 1e-7:
        a, b = path[-2], path[-1]
    return math.atan2(b[1]-a[1], b[0]-a[0])


@dataclass
class TrackReference:
    s: float
    remaining: float
    distance_to_goal: float
    cross_track: float
    lateral_error: float
    heading_error: float
    heading: float
    curvature: float
    speed_target: float
    omega_ff: float


def get_reference(points, x, y, yaw, speed, preview=0.35):
    s, dist = projection(points, (x, y))
    length = path_length(points)
    remaining = max(0., length - s)
    dist_goal = math.dist((x, y), points[-1])
    yaw_ref = tangent(points, min(length, s+0.18))
    here = interpolate(points, s)
    signed = -math.sin(yaw_ref)*(x-here[0]) + math.cos(yaw_ref)*(y-here[1])
    ahead = tangent(points, min(length, s+preview+0.20))
    dpsi = wrap(ahead-yaw_ref)
    curvature = clip(dpsi/max(preview, .10), -3.0, 3.0)
    # Common speed envelope: corner slowdown + terminal braking.
    v_ref = min(speed, max(.10, speed/(1.0+1.5*abs(curvature))),
                max(.08, math.sqrt(2.0*.75*dist_goal)))
    return TrackReference(s, remaining, dist_goal, dist, signed,
                          wrap(yaw-yaw_ref), yaw_ref, curvature, v_ref,
                          clip(v_ref*curvature, -1.2, 1.2))


class PID:
    """Tunable, anti-windup cross-track / heading PID for differential drive.

    Signed path errors are positive to robot's LEFT and positive yaw relative to
    route, hence subtractive feedback. Curvature feed-forward prevents lag.
    Error derivatives are low-pass filtered; integral only used for persistent
    small errors, preventing large wind-up on tight bends / during point turns.
    """
    def __init__(self, kp_lat=3.0, ki_lat=.045, kd_lat=.10,
                 kp_yaw=1.10):
        self.kp_lat=float(kp_lat);self.ki_lat=float(ki_lat)
        self.kd_lat=float(kd_lat);self.kp_yaw=float(kp_yaw)
        self.sum_ey=0.;self.prev_ey=None;self.d_ey=0.

    def command(self,r,dt,**_):
        e=r.lateral_error
        # Enable I only at moderate errors and small heading mismatches.
        if abs(e)<.22 and abs(r.heading_error)<.38:
            self.sum_ey=clip(self.sum_ey+e*dt,-.40,.40)
        else:
            self.sum_ey*=max(0.,1.-2.*dt)
        raw_d=0. if self.prev_ey is None else (e-self.prev_ey)/max(.02,dt)
        self.d_ey=.84*self.d_ey+.16*clip(raw_d,-2.,2.)
        self.prev_ey=e
        omega=(r.omega_ff - self.kp_lat*e - self.kp_yaw*r.heading_error
               - self.ki_lat*self.sum_ey - self.kd_lat*self.d_ey)
        # Slow before aggressive tracking corrections, rather than overshooting
        # the inflated static collision map at a sharp A* grid corner.
        scale=clip(1.-.65*abs(r.heading_error)-.7*abs(e),.32,1.)
        return r.speed_target*scale,omega,True


class LQR:
    """Time-varying [e_y,e_yaw] discrete LQR; feedforward reference curvature."""
    @staticmethod
    def gain(v, dt):
        A = np.array([[1., v*dt], [0., 1.]], dtype=float)
        B = np.array([[0.], [dt]], dtype=float)
        Q = np.diag([20., 2.0])
        R = .8
        P = Q.copy()
        for _ in range(55):
            K = (B.T @ P @ A)/(R+float((B.T @ P @ B)[0,0]))
            P = Q + A.T @ P @ (A-B@K)
        K = (B.T @ P @ A)/(R+float((B.T @ P @ B)[0,0]))
        return float(K[0,0]), float(K[0,1])

    def command(self, r, dt, **_):
        k_y, k_yaw = self.gain(r.speed_target, dt)
        omega = r.omega_ff - k_y*r.lateral_error - k_yaw*r.heading_error
        return r.speed_target, omega, True


class MPC:
    """Genuine constrained nonlinear MPC (SLSQP/L-BFGS-B optimization, not a renamed PID).

    Decision variables: H future (v,w) pairs. Nonholonomic forward model:
       x+=v*cos(yaw+w*dt/2)*dt; y+=v*sin(...)*dt; yaw+=w*dt.
    Objective: tracking fixed A* reference, heading, speed, control smoothness.
    Bounds are hard: 0<=v<=speed, |w|<=max_angular.
    Slew rate is additionally enforced by identical external supervisory limiter.
    """
    def __init__(self, path, speed, max_angular):
        from scipy.optimize import minimize
        self.minimize = minimize
        self.path = path
        self.length = path_length(path)
        self.speed = float(speed)
        self.max_angular = float(max_angular)
        self.H = 7
        self.hdt = .25
        self.warm = np.tile(np.array([speed*.7,0.]), self.H)
        self.failures = 0

    def command(self, r, dt, x, y, yaw):
        h = self.hdt
        # Recede through the path with a reference speed. Each control interval
        # uses *the same* A* trajectory and planner's world frame as other laws.
        targets = []
        for i in range(1, self.H+1):
            s = min(self.length, r.s + i*h*r.speed_target)
            px, py = interpolate(self.path, s)
            psi = tangent(self.path, s)
            targets.append((px,py,psi))
        last_v, last_w = getattr(self, 'last_cmd', (0.,0.))

        def objective(z):
            px,py,pa = x,y,yaw
            pv,pw = last_v,last_w
            total = 0.
            for k,(tx,ty,ta) in enumerate(targets):
                v = z[2*k];w = z[2*k+1]
                px += v*math.cos(pa + .5*w*h)*h
                py += v*math.sin(pa + .5*w*h)*h
                pa += w*h
                ex = px-tx; ey=py-ty
                lateral = -math.sin(ta)*ex + math.cos(ta)*ey
                along = math.cos(ta)*ex + math.sin(ta)*ey
                etheta = wrap(pa-ta)
                total += 17.*lateral*lateral + 3.0*along*along + 3.0*etheta*etheta
                total += 2.0*(v-r.speed_target)**2 + .16*w*w
                total += 1.8*(v-pv)**2 + .16*(w-pw)**2
                pv,pw = v,w
            return total

        bounds = [(0.,self.speed),(-self.max_angular,self.max_angular)]*self.H
        result = self.minimize(objective,self.warm,method='L-BFGS-B',bounds=bounds,
                               options={'maxiter':22,'maxfun':600,'ftol':3e-4})
        solved = bool(np.all(np.isfinite(result.x))) and np.isfinite(result.fun)
        if solved:
            z = np.asarray(result.x)
            self.warm = np.concatenate([z[2:], z[-2:]])
            v,w = float(z[0]),float(z[1])
            self.last_cmd = (v,w)
            self.failures = 0
        else:
            self.failures += 1
            v,w = 0.,0.
        return v,w,solved


class StudyController:
    """Common completion, point-turn safety and velocity/accel limits for all four."""
    def __init__(self,name,points,speed=.35,lookahead=.75,max_angular=.95,
                 goal_tolerance=.35,max_accel=.40,max_decel=.85,max_angular_accel=2.0,
                 pid_kp_lat=3.0,pid_kp_yaw=1.10,pid_ki_lat=.045,pid_kd_lat=.10):
        if name not in NAMES: raise ValueError(f'Unknown controller: {name}')
        if not 0 < speed <= 2.2 or not 0 < max_angular <= 4:
            raise ValueError('Invalid speed/angular limit')
        self.name = name
        self.points = unique_waypoints(points)
        if len(self.points)<2: raise ValueError('Path requires >=2 points')
        self.length = path_length(self.points)
        self.speed = speed
        self.max_angular = max_angular
        self.goal_tolerance = goal_tolerance
        self.max_accel = max_accel
        self.max_decel = max_decel
        self.max_angular_accel = max_angular_accel
        self.previous_v = self.previous_w = 0.
        self.highest_s = 0.
        self.last_ref = None
        self.last_solved = True
        self.last_compute_ms = 0.
        self.solver_fail_count = 0
        if name=='PurePursuit':
            self.core=SmoothPursuit(self.points,speed,lookahead,max_angular,
                max_accel=max_accel,max_decel=max_decel,max_angular_accel=max_angular_accel,
                goal_tolerance=goal_tolerance)
        elif name=='PID':self.core=PID(pid_kp_lat,pid_ki_lat,pid_kd_lat,pid_kp_yaw)
        elif name=='LQR':self.core=LQR()
        else:self.core=MPC(self.points,speed,max_angular)

    def compute(self,x,y,yaw,dt):
        started = time.perf_counter()
        dt=clip(float(dt),.01,.25)
        r=get_reference(self.points,x,y,yaw,self.speed)
        self.last_ref = r
        self.highest_s = max(self.highest_s, r.s)
        remaining=max(0.,self.length-self.highest_s)
        if r.distance_to_goal <= self.goal_tolerance:
            self.previous_v=self.previous_w=0.
            self.last_compute_ms=(time.perf_counter()-started)*1000
            return Command(0.,0.,r.cross_track,0.,True)
        self.last_solved=True
        if self.name=='PurePursuit':
            c=self.core.compute(x,y,yaw,dt)
            desired_v,desired_w=c.linear,c.angular
        else:
            desired_v,desired_w,solved=self.core.command(r,dt,x=x,y=y,yaw=yaw)
            self.last_solved=solved
            if not solved:self.solver_fail_count+=1
            else:self.solver_fail_count=0
        # Common point-turn supervisor for gross orientation mismatch.
        # As a diagnostic/safety feature it is identical across all controllers.
        target=interpolate(self.points,min(self.length,self.highest_s+.65))
        alpha=wrap(math.atan2(target[1]-y,target[0]-x)-yaw)
        # Deadlock-resistant path alignment. Do not chase a zero-length first
        # segment or oscillate around a start waypoint.
        if abs(alpha) > .87:
            desired_v=0.
            desired_w=clip(1.9*alpha,-self.max_angular,self.max_angular)
        elif abs(alpha) > .48:
            desired_v=min(desired_v,.13)
        desired_v=clip(desired_v,0.,self.speed)
        desired_w=clip(desired_w,-self.max_angular,self.max_angular)
        # Shared strict acceleration and angular slew limit. On first trial dt
        # ramps from 0, preventing a full-speed jerk even for LQR and MPC.
        v=clip(desired_v,self.previous_v-self.max_decel*dt,
                         self.previous_v+self.max_accel*dt)
        w=clip(desired_w,self.previous_w-self.max_angular_accel*dt,
                         self.previous_w+self.max_angular_accel*dt)
        self.previous_v,self.previous_w=v,w
        self.last_compute_ms=(time.perf_counter()-started)*1000
        return Command(v,w,r.cross_track,remaining,False)
