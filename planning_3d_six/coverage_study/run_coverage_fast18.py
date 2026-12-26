#!/usr/bin/env python3
"""Research III HIGH-SPEED 1.8 m/s: BCD + A* + MPC in Gazebo Fortress.

Offline preview: --dry-run --mode pilot/full
Real robot:     --run --mode pilot/full   (requires Gazebo + mower_bridge)
Every trial owns exactly one /cmd_vel publisher; safety aborts are written.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
from datetime import datetime
import xml.etree.ElementTree as ET
import numpy as np

HERE=Path(__file__).resolve().parent
PKG=HERE.parent
WS=PKG.parent
sys.path.insert(0,str(PKG/'src'))
sys.path.insert(0,str(PKG/'online'))
sys.path.insert(0,str(PKG/'control_study'))
from world import read_world
from tracking import PoseAlignment,wrap
from controllers import StudyController
from coverage_core import CoverageCounter,MetricGrid
from coverage_plan import make_plan
from plot_coverage import plot_actual


def arguments():
    p=argparse.ArgumentParser(description='Gazebo SDF -> BCD -> A* transfer -> MPC mower coverage')
    grp=p.add_mutually_exclusive_group(required=True)
    grp.add_argument('--dry-run',action='store_true',help='Plan and generate PNG without Gazebo')
    grp.add_argument('--run',action='store_true',help='Physically drive simulated robot after Gazebo reset')
    p.add_argument('--world',default='src/mower_gazebo/worlds/lawn_garden.sdf')
    p.add_argument('--mode',choices=['pilot','half','full'],default='pilot')
    p.add_argument('--half-zone',choices=['south','north'],default='south',help='Half-garden: use the SDF south_grass or north_grass half')
    p.add_argument('--pilot-bounds',nargs=4,type=float,metavar=('XMIN','XMAX','YMIN','YMAX'),
                   default=[-10.2,-9.0,1.0,9.0],help='High-speed pilot: west open lawn with longer straights; full ignores')
    p.add_argument('--start',nargs=2,type=float,default=[-9.5,4.0],metavar=('X','Y'))
    p.add_argument('--resolution',type=float,default=.10)
    p.add_argument('--blade-width',type=float,default=.22)
    p.add_argument('--overlap',type=float,default=.10,help='Desired fractional swath overlap')
    p.add_argument('--sweep-axis',choices=['auto','vertical','horizontal'],default='auto',
                   help='Choose BCD direction by estimated mowing distance plus turn count')
    p.add_argument('--radius',type=float,default=.35)
    p.add_argument('--margin',type=float,default=.10)
    p.add_argument('--speed',type=float,default=1.8)
    p.add_argument('--max-angular',type=float,default=1.50)
    p.add_argument('--max-accel',type=float,default=1.15,help='Commanded max acceleration m/s^2 (simulation)')
    p.add_argument('--max-decel',type=float,default=1.70,help='Conservative assumed braking m/s^2; verify in Gazebo')
    p.add_argument('--max-angular-accel',type=float,default=2.40,help='Angular acceleration rad/s^2')
    p.add_argument('--max-lateral-accel',type=float,default=1.20,help='Speed cap from v*omega (m/s^2)')
    p.add_argument('--reaction-time',type=float,default=.25,help='Braking safety reaction time in seconds')
    p.add_argument('--map-brake-buffer',type=float,default=.12,help='Map stopping clearance beyond inflated robot footprint (m)')
    p.add_argument('--scan-stop-m',type=float,default=.45)
    p.add_argument('--goal-tolerance',type=float,default=.14)
    p.add_argument('--max-cross-track',type=float,default=.70)
    p.add_argument('--slow-cross-track',type=float,default=.22,help='Start limiting forward speed when lateral error grows (m)')
    p.add_argument('--recovery-speed',type=float,default=.20,help='Upper speed when trying to regain reference path (m/s)')
    p.add_argument('--max-seconds',type=float,default=None,
                   help='Wall clock timeout; default scaled from planned route length')
    p.add_argument('--max-swaths',type=int,default=None,help='Test first N mowing passes')
    p.add_argument('--min-coverage-pct',type=float,default=90.,help='Pass threshold after reaching end')
    p.add_argument('--reset-attempts',type=int,default=3)
    p.add_argument('--reset-timeout-ms',type=int,default=20000)
    p.add_argument('--record',action='store_true',help='Record Gazebo GUI window to MP4 with ffmpeg/X11')
    p.add_argument('--out',help='Unique output directory (default timestamp)')
    a=p.parse_args()
    if not .04<=a.resolution<=.20:p.error('--resolution 0.04..0.20')
    if a.blade_width < 1.95*a.resolution:p.error('Blade narrower than two grid cells; reduce --resolution')
    if not 0<=a.overlap<.6:p.error('--overlap in [0,.6)')
    if not 0<a.speed<=1.8:p.error('--speed must be >0 and <=1.8 m/s in high-speed profile')
    if not .2<=a.max_accel<=2.5:p.error('--max-accel 0.2..2.5 m/s^2')
    if not .4<=a.max_decel<=3.0:p.error('--max-decel 0.4..3.0 m/s^2')
    if not .3<=a.max_lateral_accel<=2.5:p.error('--max-lateral-accel 0.3..2.5 m/s^2')
    if not .1<=a.reaction_time<=1.:p.error('--reaction-time 0.1..1.0 s')
    if not .02<=a.map_brake_buffer<=.5:p.error('--map-brake-buffer 0.02..0.5 m')
    if not 0<=a.scan_stop_m<=2:p.error('--scan-stop-m in [0,2]')
    if not .05<=a.goal_tolerance<=.25:p.error('--goal-tolerance must be 0.05..0.25')
    if not 0<=a.min_coverage_pct<=100:p.error('--min-coverage-pct 0..100')
    if not .08<=a.slow_cross_track<=a.max_cross_track:p.error('--slow-cross-track must be >=0.08 and <= max-cross-track')
    if not .05<=a.recovery_speed<=a.speed:p.error('--recovery-speed must be <= target --speed and >=0.05')
    if a.mode=='pilot' and (a.pilot_bounds[0]>=a.pilot_bounds[1] or a.pilot_bounds[2]>=a.pilot_bounds[3]):
        p.error('Invalid pilot bounds')
    return a


def cli(command,timeout=20):
    return subprocess.run(command,capture_output=True,text=True,timeout=timeout,check=False)


def preflight_gazebo():
    if not (shutil.which('ros2') and shutil.which('gz')):
        raise RuntimeError('Missing ros2 or gz; source ROS2 Humble and workspace install/setup.bash')
    names=cli(['ros2','node','list'],timeout=20)
    if names.returncode!=0 or '/mower_bridge' not in names.stdout.splitlines():
        raise RuntimeError('Gazebo /mower_bridge missing. Start scripts/start_gazebo_planning_only.sh first')
    if '/astar_controller_study' in names.stdout or '/controller_server' in names.stdout:
        raise RuntimeError('Close other controller nodes first (one /cmd_vel publisher only)')
    srv=cli(['gz','service','-l'],timeout=20)
    if srv.returncode or '/world/lawn_garden/set_pose' not in srv.stdout.splitlines():
        raise RuntimeError('Gazebo /world/lawn_garden/set_pose not found')


def gazebo_reset(pos,yaw,attempts=3,timeout_ms=20000):
    req=(f'name: "mower_415x" position {{ x: {pos[0]:.8f} y: {pos[1]:.8f} z: 0.012 }} '
         f'orientation {{ z: {math.sin(yaw/2):.9f} w: {math.cos(yaw/2):.9f} }}')
    command=['gz','service','-s','/world/lawn_garden/set_pose','--reqtype','gz.msgs.Pose',
             '--reptype','gz.msgs.Boolean','--timeout',str(timeout_ms),'--req',req]
    errors=[]
    for i in range(attempts):
        try:
            c=cli(command,timeout=timeout_ms/1000+12)
            if c.returncode==0 and re.search(r'\bdata:\s*true\b',c.stdout,re.I):
                time.sleep(2.5)
                print(f'[RESET OK] Gazebo confirmed pose (attempt {i+1})',flush=True)
                return
            err=f'rc={c.returncode}, response={c.stdout[-240:]} {c.stderr[-200:]}'
        except subprocess.TimeoutExpired:err='Gazebo CLI service timed out'
        errors.append(err)
        print(f'[RESET RETRY {i+1}/{attempts}]',err,flush=True)
        time.sleep(1.5)
    raise RuntimeError('Gazebo reset not confirmed: '+' | '.join(errors)[-800:])


def quat_yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1.-2*(q.y*q.y+q.z*q.z))


def dump_csv(file, records):
    columns=['elapsed_wall_s','elapsed_sim_s','leg_index','kind','blade_on','world_x','world_y',
             'world_yaw','cross_track_m','v_command','w_command','speed_measured_mps',
             'mpc_compute_ms','front_scan_m','speed_limiter_mps','speed_limit_reason']
    with Path(file).open('w',newline='',encoding='utf8') as f:
        writer=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore')
        writer.writeheader();writer.writerows(records)



def stopping_distance_m(v, decel, reaction_time, reserve):
    """Stop-distance for simulation command limiting (not a safety certification)."""
    v=max(0.,float(v))
    return v*reaction_time+v*v/(2.*decel)+reserve


def _arc_clear(grid, x, y, yaw, dist, curvature):
    """Conservative collision check of the inflated-robot centre along a short arc."""
    if not grid.valid((x,y)):return False
    prev=(x,y)
    for i in range(1,max(2,int(math.ceil(dist/.08)))+1):
        n=max(2,int(math.ceil(dist/.08)))
        arc=dist*i/n
        if abs(curvature)<1e-5:
            nxt=(x+arc*math.cos(yaw), y+arc*math.sin(yaw))
        else:
            nxt=(x+(math.sin(yaw+curvature*arc)-math.sin(yaw))/curvature,
                 y-(math.cos(yaw+curvature*arc)-math.cos(yaw))/curvature)
        if not grid.line_free(prev,nxt):return False
        prev=nxt
    return True


def safe_speed_cap(grid, pose, cmd_v, cmd_w, front, *, stop_m=.45,
                   decel=1.70, reaction_time=.25, reserve=.12,
                   lateral_accel=1.20):
    """Limit forward speed using turn acceleration, lidar and inflated SDF map.

    Higher cap allows 1.8 m/s on longer clear straights; this remains an
    estimate and cannot guarantee collision-free high-speed execution.
    """
    v=max(0.,float(cmd_v))
    if v<1.e-4:return 0.,'zero_command'
    curvature=cmd_w/max(v,.15)
    if abs(curvature)>1e-5:
        v_lat=math.sqrt(lateral_accel/abs(curvature))
    else:v_lat=v
    allowed=min(v,v_lat);reason='controller' if allowed>=v-1e-6 else 'lateral_accel'
    if math.isfinite(front):
        available=max(0.,front-stop_m-reserve)
        v_sensor=max(0.,-decel*reaction_time+math.sqrt((decel*reaction_time)**2+2*decel*available))
        if v_sensor<allowed:
            allowed=v_sensor;reason='lidar_braking'
    # A few binary-search iterations limit *static map* clear distance along
    # curvature while respecting inflated mower footprint. No inflation reduction.
    x,y,yaw=pose
    curvature=cmd_w/max(v,.15)
    def map_ok(test_v):
        dist=stopping_distance_m(test_v,decel,reaction_time,reserve)
        return _arc_clear(grid,x,y,yaw,dist,curvature)
    if not map_ok(allowed):
        low,high=0.,allowed
        for _ in range(11):
            mid=(low+high)/2
            if map_ok(mid):low=mid
            else:high=mid
        allowed=low;reason='map_braking'
    return allowed,reason


def speed_metrics(records):
    """Speed computed from /odom feedback, not commanded --speed."""
    if not records:
        return {'max_actual_mps':0.,'p95_actual_mps':0.,'mean_moving_mps':0.,
                'seconds_above_1p0':0.,'seconds_above_1p5':0.,
                'seconds_above_1p7':0.,'max_command_mps':0.,
                'speed_1p7_reached':False}
    v=np.asarray([max(0.,float(r['speed_measured_mps'])) for r in records])
    t=np.asarray([float(r.get('elapsed_sim_s',r['elapsed_wall_s'])) for r in records])
    dt=np.diff(t,append=t[-1]+np.median(np.diff(t)) if len(t)>1 else t[-1]+.1)
    dt=np.clip(dt,0.,1.)
    moving=v[v>.05]
    d={'max_actual_mps':round(float(v.max()),3),
       'p95_actual_mps':round(float(np.percentile(v,95)),3),
       'mean_moving_mps':round(float(np.mean(moving)) if len(moving) else 0.,3),
       'max_command_mps':round(max(float(r['v_command']) for r in records),3)}
    for threshold,key in [(1.0,'seconds_above_1p0'),(1.5,'seconds_above_1p5'),(1.7,'seconds_above_1p7')]:
        d[key]=round(float(dt[v>=threshold].sum()),2)
    d['speed_1p7_reached']=d['seconds_above_1p7']>=.25
    return d


def plot_speed(out,records,metrics,target_speed):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    if not records:return
    t=np.asarray([float(r['elapsed_wall_s']) for r in records])
    measured=np.asarray([float(r['speed_measured_mps']) for r in records])
    commanded=np.asarray([float(r['v_command']) for r in records])
    fig,ax=plt.subplots(figsize=(11,4.2),dpi=130)
    ax.plot(t,commanded,lw=.8,label='Commanded v (m/s)')
    ax.plot(t,measured,lw=1.15,label='Gazebo /odom v (m/s)')
    ax.axhline(target_speed,lw=1,ls='--',label=f'Requested cap {target_speed:.1f} m/s')
    ax.set(title=f'1.8 m/s speed validation | peak={metrics["max_actual_mps"]:.2f}, '
                 f'p95={metrics["p95_actual_mps"]:.2f} m/s',
           xlabel='Wall clock elapsed (s)',ylabel='Speed (m/s)')
    ax.legend();ax.grid(alpha=.22);fig.tight_layout()
    fig.savefig(out/'figures'/'06_speed_validation.png');plt.close(fig)

def run_live(a,out,meta):
    """One ROS2 node, MPC replaced per stroke/transfer leg, no process spawn per leg."""
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist,PoseStamped
    from nav_msgs.msg import Odometry,Path as RosPath,OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    legs=json.loads((out/'legs.json').read_text(encoding='utf8'))
    d=np.load(out/'map.npz')
    g=read_world(a.world,resolution=a.resolution,footprint_radius=a.radius,extra_margin=a.margin)
    metric_grid=MetricGrid(g,refinement=4)
    counter=CoverageCounter(d['metric_target'].shape,metric_grid,d['metric_target'],a.blade_width)
    class Mower(Node):
        def __init__(self):
            super().__init__('mower_coverage_mpc',parameter_overrides=[Parameter('use_sim_time',value=True)])
            self.pub=self.create_publisher(Twist,'/cmd_vel',10)
            qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.ref_pub=self.create_publisher(RosPath,'/coverage/planned_path',qos)
            self.actual_pub=self.create_publisher(RosPath,'/coverage/actual_path',qos)
            self.state_pub=self.create_publisher(String,'/coverage/task_state',10)
            self.cut_pub=self.create_publisher(OccupancyGrid,'/coverage/cut_map',qos)
            self.create_subscription(Odometry,'/odom',self.odom_cb,qos_profile_sensor_data)
            self.create_subscription(LaserScan,'/scan',self.scan_cb,qos_profile_sensor_data)
            self.create_subscription(Clock,'/clock',self.clock_cb,qos_profile_sensor_data)
            self.odom=None;self.odom_at=0.;self.scan_at=0.;self.clock_at=0.
            self.simtime=0.;self.front=math.inf;self.front_angle_deg=None;self.front_beams=0;self.scan_frame=''
        def odom_cb(self,msg):
            self.odom=msg;self.odom_at=time.monotonic()
        def scan_cb(self,msg):
            self.scan_at=time.monotonic()
            # Keep conservative minimum for safety. Also record bearing and
            # sensor frame to diagnose real objects vs unexpected echoes.
            readings=[]
            for i,v in enumerate(msg.ranges):
                angle=wrap(msg.angle_min + i*msg.angle_increment)
                if abs(angle)<=math.radians(25) and math.isfinite(v) and msg.range_min<v<=msg.range_max:
                    readings.append((float(v),math.degrees(angle)))
            self.front_beams=len(readings)
            self.scan_frame=msg.header.frame_id
            if readings:
                self.front,self.front_angle_deg=min(readings)
            else:
                self.front=math.inf;self.front_angle_deg=None
        def clock_cb(self,msg):
            self.clock_at=time.monotonic();self.simtime=msg.clock.sec+msg.clock.nanosec*1e-9
        def raw_pose(self):
            p=self.odom.pose.pose.position
            return (float(p.x),float(p.y),quat_yaw(self.odom.pose.pose.orientation))
        def stop(self):self.pub.publish(Twist())
        def conflicts(self):
            return sorted(set(x.node_name for x in self.get_publishers_info_by_topic('/cmd_vel')
                              if x.node_name!=self.get_name()))
        def pub_path(self, publisher, pts):
            path=RosPath();path.header.frame_id='odom';path.header.stamp=self.get_clock().now().to_msg()
            for x,y in pts:
                p=PoseStamped();p.header=path.header;p.pose.position.x=float(x)
                p.pose.position.y=float(y);p.pose.orientation.w=1.0
                path.poses.append(p)
            publisher.publish(path)
        def task(self, text):
            msg=String();msg.data=text;self.state_pub.publish(msg)
        def publish_cut_map(self, count, target_coarse, alignment, base_grid):
            """RViz OccupancyGrid: -1 not mowable, 0 missed, 100 cut."""
            h,w=target_coarse.shape
            fine=(count>0).reshape(h,4,w,4).mean(axis=(1,3))
            image=np.full((h,w),-1,dtype=np.int8)
            image[target_coarse]=0
            image[target_coarse & (fine>=.25)]=100
            msg=OccupancyGrid();msg.header.frame_id='odom';msg.header.stamp=self.get_clock().now().to_msg()
            msg.info.resolution=float(base_grid.resolution)
            msg.info.width=w;msg.info.height=h
            ox,oy=alignment.to_odom(*base_grid.origin)
            msg.info.origin.position.x=ox;msg.info.origin.position.y=oy
            # World +X direction rotated by -d_yaw into odom frame.
            q=-alignment.d_yaw/2
            msg.info.origin.orientation.z=math.sin(q)
            msg.info.origin.orientation.w=math.cos(q)
            msg.data=image.ravel().tolist()
            self.cut_pub.publish(msg)

    records=[];node=None;recorder=None
    reason='not_started';status='aborted';leg_index=0
    actual_trace=[];leg_trace=[];distance_m=0.;last_world=None
    safety_snapshot=None;partial_mow_committed=False
    start=time.monotonic();simstart=None;lastcontrol=start;lastmove=start;motion_anchor=None
    max_wall=a.max_seconds or max(120.,meta['planned_route_length_m']/a.speed*3.5+120.)
    (out/'figures').mkdir(exist_ok=True)
    try:
        preflight_gazebo()
        first=tuple(legs[0]['points'][0])
        next_pt=tuple(legs[0]['points'][-1]);heading=math.atan2(next_pt[1]-first[1],next_pt[0]-first[0])
        if a.record:
            from record_gazebo import GazeboRecorder
            recorder=GazeboRecorder(out/'coverage_run.mp4','BCD','MPC',frame_rate=10).start()
            print('[VIDEO] Recording Gazebo GUI:',out/'coverage_run.mp4',flush=True)
        gazebo_reset(meta['start'],heading,a.reset_attempts,a.reset_timeout_ms)
        rclpy.init();node=Mower()
        waiting=time.monotonic()+35
        while time.monotonic()<waiting:
            rclpy.spin_once(node,timeout_sec=.15)
            if node.odom is not None and node.clock_at and (node.scan_at or a.scan_stop_m==0):break
        else:raise RuntimeError('No live /odom /clock /scan. Check Gazebo bridge')
        if node.conflicts():raise RuntimeError('Other cmd_vel publishers: '+str(node.conflicts()))
        if abs(node.odom.twist.twist.linear.x)>.06:raise RuntimeError('Robot moving before trial')
        alignment=PoseAlignment(node.raw_pose(),tuple(meta['start'])+(heading,))
        plan_pts=[]
        for leg in legs:
            for p in leg['points']:
                if not plan_pts or math.dist(plan_pts[-1],p)>.0001:plan_pts.append(p)
        node.pub_path(node.ref_pub,[alignment.to_odom(*p) for p in plan_pts])
        node.publish_cut_map(counter.count,d['target'],alignment,g)
        controller=StudyController('MPC',legs[0]['points'],a.speed,max_angular=a.max_angular,
                                   goal_tolerance=a.goal_tolerance,max_accel=a.max_accel,max_decel=a.max_decel,
                                   max_angular_accel=a.max_angular_accel)
        start=lastcontrol=lastmove=time.monotonic();simstart=node.simtime
        lastprint=start;lastconf=start
        while leg_index<len(legs):
            loop=time.monotonic();rclpy.spin_once(node,timeout_sec=.015)
            now=time.monotonic();dt=max(.01,min(.25,now-lastcontrol));lastcontrol=now
            if now-start>max_wall:reason='task_wall_timeout';break
            if now-node.odom_at>1.5:reason='stale_odom';break
            if now-node.clock_at>3:reason='stale_clock';break
            if a.scan_stop_m>0 and now-node.scan_at>1.5:reason='stale_scan';break
            if now-lastconf>2:
                lastconf=now
                if node.conflicts():reason='other_cmd_vel_publisher';break
            if node.front<a.scan_stop_m:
                # Hard stop, not permission to squeeze past the obstacle.
                # Preserve details for SDF-vs-LiDAR clearance diagnosis.
                node.stop()
                sx,sy,syaw=alignment.to_world(*node.raw_pose())
                safety_snapshot=dict(front_m=round(node.front,4),
                                     front_bearing_deg=node.front_angle_deg,
                                     front_sector_valid_beams=node.front_beams,
                                     scan_frame=node.scan_frame,
                                     world_pose=[round(sx,4),round(sy,4),round(syaw,4)],
                                     current_leg_index=leg_index,
                                     current_leg_kind=legs[leg_index]['kind'],
                                     current_leg_end=legs[leg_index]['points'][-1],
                                     scan_stop_threshold_m=a.scan_stop_m)
                (out/'safety_stop.json').write_text(json.dumps(safety_snapshot,indent=2,ensure_ascii=False),encoding='utf8')
                print('[SAFETY STOP]',json.dumps(safety_snapshot,ensure_ascii=False),flush=True)
                reason=f'scan_obstacle_{node.front:.2f}m';break
            x,y,yaw=alignment.to_world(*node.raw_pose())
            if not g.valid((x,y)):
                reason='left_inflated_static_map';break
            if last_world is not None:
                step=math.dist(last_world,(x,y));distance_m+=step
                if step>1.5:reason='odom_pose_jump';break
            last_world=(x,y)
            actual_trace.append((x,y))
            kind=legs[leg_index]['kind']
            if kind=='mow':leg_trace.append((x,y))
            cmd=controller.compute(x,y,yaw,dt)
            if controller.solver_fail_count>=5:reason='mpc_solver_failed_5';break
            if cmd.cross_track>a.max_cross_track:
                reason=f'cross_track_exceeds_{a.max_cross_track}m';break
            if cmd.done:
                node.stop()
                if kind=='mow':counter.add_stroke(leg_trace)
                leg_trace=[]
                leg_index+=1
                np.save(out/'actual_cut_count.npy',counter.count)
                node.publish_cut_map(counter.count,d['target'],alignment,g)
                (out/'progress.json').write_text(json.dumps({'leg_index':leg_index,
                              'total_legs':len(legs),'actual_coverage':counter.stats()},indent=2))
                if leg_index>=len(legs):status='completed';reason='route_finished';break
                controller=StudyController('MPC',legs[leg_index]['points'],a.speed,
                                           max_angular=a.max_angular,goal_tolerance=a.goal_tolerance,max_accel=a.max_accel,max_decel=a.max_decel,
                                   max_angular_accel=a.max_angular_accel)
                print(f'[NEXT] leg {leg_index+1}/{len(legs)} '
                      f'{legs[leg_index]["kind"]} | virtual cut {counter.stats()["coverage_pct"]:.1f}%',flush=True)
                continue
            ahead=(x+cmd.linear*math.cos(yaw+cmd.angular*.17)*.35,
                   y+cmd.linear*math.sin(yaw+cmd.angular*.17)*.35)
            if not g.line_free((x,y),ahead):reason='static_map_ahead_blocked';break
            limited_v,speed_reason=safe_speed_cap(g,(x,y,yaw),cmd.linear,cmd.angular,node.front,
                    stop_m=a.scan_stop_m,decel=a.max_decel,reaction_time=a.reaction_time,
                    reserve=a.map_brake_buffer,lateral_accel=a.max_lateral_accel)
            # Keep internal slew baseline consistent with actually published v.
            # A hard safety speed reduction is allowed, and only in Gazebo.
            if cmd.cross_track>a.slow_cross_track and limited_v>a.recovery_speed:
                limited_v=a.recovery_speed
                speed_reason='cross_track_recovery'
            if limited_v<cmd.linear:
                controller.previous_v=min(controller.previous_v,limited_v)
            twist=Twist();twist.linear.x=float(limited_v);twist.angular.z=float(cmd.angular)
            node.pub.publish(twist)
            records.append({'elapsed_wall_s':round(now-start,3),
                   'elapsed_sim_s':round(node.simtime-simstart,3),
                   'leg_index':leg_index,'kind':kind,'blade_on':int(kind=='mow'),
                   'world_x':round(x,4),'world_y':round(y,4),'world_yaw':round(yaw,5),
                   'cross_track_m':round(cmd.cross_track,4),'v_command':round(cmd.linear,4),
                   'w_command':round(cmd.angular,4),
                   'speed_limiter_mps':round(limited_v,4),'speed_limit_reason':speed_reason,
                   'speed_measured_mps':round(node.odom.twist.twist.linear.x,4),
                   'mpc_compute_ms':round(controller.last_compute_ms,3),
                   'front_scan_m':round(node.front,3) if math.isfinite(node.front) else 'inf'})
            # Stuck-check also watches yaw so intended zero-speed point turns pass.
            if motion_anchor is None:motion_anchor=(x,y,yaw);lastmove=now
            elif math.dist(motion_anchor[:2],(x,y))>.11 or abs(wrap(yaw-motion_anchor[2]))>.20:
                motion_anchor=(x,y,yaw);lastmove=now
            elif now-lastmove>18 and (cmd.linear>.08 or abs(cmd.angular)>.15):
                reason='robot_not_moving';break
            if now-lastprint>5:
                lastprint=now
                print(f'[RUN] leg={leg_index+1}/{len(legs)} {kind} '
                      f'error={cmd.cross_track:.2f}m v_cmd={limited_v:.2f} v_odom={node.odom.twist.twist.linear.x:.2f} '
                      f'virtual_cut={counter.stats()["coverage_pct"]:.1f}%',flush=True)
                node.task(f'MPC leg {leg_index+1}/{len(legs)} / cut {counter.stats()["coverage_pct"]:.1f}%')
                node.pub_path(node.actual_pub,[alignment.to_odom(*p) for p in actual_trace[::max(1,len(actual_trace)//850)]])
            time.sleep(max(0.,.10-(time.monotonic()-loop)))
        if status=='completed' and counter.stats()['coverage_pct']<a.min_coverage_pct:
            status='incomplete_coverage';reason='route_finished_but_coverage_below_threshold'
    except KeyboardInterrupt:
        reason='operator_interrupt'
    except Exception as e:
        reason='exception_'+str(e)
        print('[ERROR]',repr(e),file=sys.stderr,flush=True)
    finally:
        # Commit the partly travelled mowing stroke once. Previously it was
        # discarded unless the full leg finished, making coverage 0% despite
        # actual mowing movement. A stroke's points remain deduplicated.
        if leg_trace:
            counter.add_stroke(leg_trace)
            partial_mow_committed=True
            leg_trace=[]
        if node is not None:
            for i in range(8):
                try:node.stop();rclpy.spin_once(node,timeout_sec=.02)
                except Exception:break
            node.destroy_node()
        try:
            if 'rclpy' in sys.modules and rclpy.ok():rclpy.shutdown()
        except Exception:pass
        if recorder is not None:
            try:recorder.stop()
            except Exception as e:print('[VIDEO WARN]',str(e),flush=True)
        np.save(out/'actual_cut_count.npy',counter.count)
        dump_csv(out/'actual_trajectory.csv',records)
        metrics=speed_metrics(records)
        result=dict(status=status,reason=reason,mode=a.mode,controller='MPC',
                    requested_speed_mps=a.speed,max_accel_mps2=a.max_accel,max_decel_mps2=a.max_decel,
                    measured_speed=metrics,
                    selected_sweep_axis=meta['sweep_axis'],
                    extra_planning_clearance_m=a.margin,
                    robot_collision_radius_m=a.radius,
                    lidar_hard_stop_m=a.scan_stop_m,
                    planner='BCD+A*',leg_index=leg_index,total_legs=len(legs),
                    completed_legs=leg_index,partial_mow_committed=partial_mow_committed,
                    safety_snapshot=safety_snapshot,
                    elapsed_wall_s=round(time.monotonic()-start,2),
                    measured_travel_m=round(distance_m,2),
                    start=meta['start'],planned_coverage=meta['planned_coverage'],
                    actual_coverage=counter.stats(),
                    sample_count=len(records),
                    mean_cross_track_m=(round(float(np.mean([r['cross_track_m'] for r in records])),3) if records else None),
                    rmse_cross_track_m=(round(math.sqrt(sum(r['cross_track_m']**2 for r in records)/len(records)),3) if records else None),
                    mean_mpc_compute_ms=(round(float(np.mean([r['mpc_compute_ms'] for r in records])),2) if records else None),
                    caveat='1.8 m/s is command upper bound, not measured constant speed. Virtual mower disk from /odom; no blade actuator or independent contact/pose ground truth.')
        result['half_zone']=a.half_zone if a.mode=='half' else None
        result['task_partial_validation']=a.max_swaths is not None
        result['coverage_success_threshold_pct']=a.min_coverage_pct
        (out/'result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
        try:
            plot_speed(out,records,metrics,a.speed)
            (out/'speed_report.txt').write_text(
                '1.8 m/s target Gazebo verification (not speed guarantee)\n'+
                json.dumps(metrics,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
            plot_actual(out)
        except Exception as e:print('[PLOT WARN]',repr(e),flush=True)
        print(f'[RESULT] {status} ({reason}) | completed legs {leg_index}/{len(legs)} '
              f'| measured virtual coverage {result["actual_coverage"]["coverage_pct"]}% '
              f'| peak_actual={metrics["max_actual_mps"]:.2f}m/s | output={out}',flush=True)
    return status=='completed'


def main():
    a=arguments()
    os.chdir(WS)
    out=Path(a.out).resolve() if a.out else PKG/f'coverage_study_{datetime.now():%Y%m%d_%H%M%S}'
    # Grass geometry in lawn_garden.sdf: south_grass centred y=-5 and
    # north_grass centred y=+5, each 23.72 x 9.70 metres. Bounds only
    # select the mowing target; all transfers still use the FULL SDF map.
    if a.mode=='half':
        bounds=(-11.86,11.86,-9.85,-.15) if a.half_zone=='south' else (-11.86,11.86,.15,9.85)
    else:
        bounds=tuple(a.pilot_bounds) if a.mode=='pilot' else None
    meta=make_plan(a.world,out=out,bounds=bounds,start=tuple(a.start),
                   resolution=a.resolution,radius=a.radius,margin=a.margin,
                   blade_width=a.blade_width,overlap=a.overlap,max_swaths=a.max_swaths,
                   sweep_axis=a.sweep_axis)
    meta['mode']=a.mode
    meta['half_zone']=a.half_zone if a.mode=='half' else None
    meta['partial_validation']=a.max_swaths is not None
    (out/'plan.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False),encoding='utf8')
    if a.dry_run:
        print('[DRY RUN] No ROS/Gazebo needed; preview figures saved in',out/'figures',flush=True)
        return
    if a.scan_stop_m and a.scan_stop_m<.20:
        print('[WARN] Stopping threshold below lidar minimum; close-obstacle scan guard may be ineffective',flush=True)
    ok=run_live(a,out,meta)
    if not ok:raise SystemExit(2)

if __name__=='__main__':main()
