#!/usr/bin/env python3
"""Research III: BCD coverage + A* transit + existing MPC in Gazebo Fortress.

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
    p.add_argument('--mode',choices=['pilot','full'],default='pilot')
    p.add_argument('--pilot-bounds',nargs=4,type=float,metavar=('XMIN','XMAX','YMIN','YMAX'),
                   default=[-9.,-6.,3.,6.],help='Pilot subregion world XY; full ignores this')
    p.add_argument('--start',nargs=2,type=float,default=[-8.7,4.0],metavar=('X','Y'))
    p.add_argument('--resolution',type=float,default=.10)
    p.add_argument('--blade-width',type=float,default=.22)
    p.add_argument('--overlap',type=float,default=.10,help='Desired fractional swath overlap')
    p.add_argument('--radius',type=float,default=.35)
    p.add_argument('--margin',type=float,default=.10)
    p.add_argument('--speed',type=float,default=.35)
    p.add_argument('--max-angular',type=float,default=.95)
    p.add_argument('--scan-stop-m',type=float,default=.30)
    p.add_argument('--goal-tolerance',type=float,default=.14)
    p.add_argument('--max-cross-track',type=float,default=.85)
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
    if not 0<a.speed<=1.5:p.error('--speed 0..1.5')
    if not 0<=a.scan_stop_m<=2:p.error('--scan-stop-m in [0,2]')
    if not .05<=a.goal_tolerance<=.25:p.error('--goal-tolerance must be .05..25')
    if not 0<=a.min_coverage_pct<=100:p.error('--min-coverage-pct 0..100')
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
             'mpc_compute_ms','front_scan_m']
    with Path(file).open('w',newline='',encoding='utf8') as f:
        writer=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore')
        writer.writeheader();writer.writerows(records)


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
            self.simtime=0.;self.front=math.inf
        def odom_cb(self,msg):
            self.odom=msg;self.odom_at=time.monotonic()
        def scan_cb(self,msg):
            self.scan_at=time.monotonic()
            values=[]
            for i,v in enumerate(msg.ranges):
                angle=msg.angle_min + i*msg.angle_increment
                if abs(wrap(angle))<=math.radians(25) and math.isfinite(v) and msg.range_min<v<=msg.range_max:
                    values.append(v)
            self.front=min(values) if values else math.inf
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
                                   goal_tolerance=a.goal_tolerance)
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
            if node.front<a.scan_stop_m:reason=f'scan_obstacle_{node.front:.2f}m';break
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
                                           max_angular=a.max_angular,goal_tolerance=a.goal_tolerance)
                print(f'[NEXT] leg {leg_index+1}/{len(legs)} '
                      f'{legs[leg_index]["kind"]} | virtual cut {counter.stats()["coverage_pct"]:.1f}%',flush=True)
                continue
            ahead=(x+cmd.linear*math.cos(yaw+cmd.angular*.17)*.35,
                   y+cmd.linear*math.sin(yaw+cmd.angular*.17)*.35)
            if not g.line_free((x,y),ahead):reason='static_map_ahead_blocked';break
            twist=Twist();twist.linear.x=float(cmd.linear);twist.angular.z=float(cmd.angular)
            node.pub.publish(twist)
            records.append({'elapsed_wall_s':round(now-start,3),
                   'elapsed_sim_s':round(node.simtime-simstart,3),
                   'leg_index':leg_index,'kind':kind,'blade_on':int(kind=='mow'),
                   'world_x':round(x,4),'world_y':round(y,4),'world_yaw':round(yaw,5),
                   'cross_track_m':round(cmd.cross_track,4),'v_command':round(cmd.linear,4),
                   'w_command':round(cmd.angular,4),
                   'speed_measured_mps':round(node.odom.twist.twist.linear.x,4),
                   'mpc_compute_ms':round(controller.last_compute_ms,3),
                   'front_scan_m':round(node.front,3) if math.isfinite(node.front) else 'inf'})
            # Stuck-check also watches yaw so intended zero-speed point turns pass.
            if motion_anchor is None:motion_anchor=(x,y,yaw);lastmove=now
            elif math.dist(motion_anchor[:2],(x,y))>.11 or abs(wrap(yaw-motion_anchor[2]))>.20:
                motion_anchor=(x,y,yaw);lastmove=now
            elif now-lastmove>18 and (cmd.linear>.08 or abs(cmd.angular)>.15):
                reason='robot_not_moving';break
            if now-lastprint>12:
                lastprint=now
                print(f'[RUN] leg={leg_index+1}/{len(legs)} {kind} '
                      f'error={cmd.cross_track:.2f}m v={cmd.linear:.2f} '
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
        result=dict(status=status,reason=reason,mode=a.mode,controller='MPC',
                    planner='BCD+A*',leg_index=leg_index,total_legs=len(legs),
                    completed_legs=leg_index,elapsed_wall_s=round(time.monotonic()-start,2),
                    measured_travel_m=round(distance_m,2),
                    start=meta['start'],planned_coverage=meta['planned_coverage'],
                    actual_coverage=counter.stats(),
                    sample_count=len(records),
                    mean_cross_track_m=(round(float(np.mean([r['cross_track_m'] for r in records])),3) if records else None),
                    rmse_cross_track_m=(round(math.sqrt(sum(r['cross_track_m']**2 for r in records)/len(records)),3) if records else None),
                    mean_mpc_compute_ms=(round(float(np.mean([r['mpc_compute_ms'] for r in records])),2) if records else None),
                    caveat='Virtual mower disk from odom anchored to commanded set_pose; no cutting actuator/independent collision ground truth')
        (out/'result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
        try:plot_actual(out)
        except Exception as e:print('[PLOT WARN]',repr(e),flush=True)
        print(f'[RESULT] {status} ({reason}) | completed legs {leg_index}/{len(legs)} '
              f'| measured virtual coverage {result["actual_coverage"]["coverage_pct"]}% | output={out}',flush=True)
    return status=='completed'


def main():
    a=arguments()
    os.chdir(WS)
    out=Path(a.out).resolve() if a.out else PKG/f'coverage_study_{datetime.now():%Y%m%d_%H%M%S}'
    bounds=tuple(a.pilot_bounds) if a.mode=='pilot' else None
    meta=make_plan(a.world,out=out,bounds=bounds,start=tuple(a.start),
                   resolution=a.resolution,radius=a.radius,margin=a.margin,
                   blade_width=a.blade_width,overlap=a.overlap,max_swaths=a.max_swaths)
    meta['mode']=a.mode
    if a.dry_run:
        print('[DRY RUN] No ROS/Gazebo needed; preview figures saved in',out/'figures',flush=True)
        return
    if a.scan_stop_m and a.scan_stop_m<.20:
        print('[WARN] Stopping threshold below lidar minimum; close-obstacle scan guard may be ineffective',flush=True)
    ok=run_live(a,out,meta)
    if not ok:raise SystemExit(2)

if __name__=='__main__':main()
