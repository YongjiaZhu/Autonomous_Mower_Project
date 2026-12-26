#!/usr/bin/env python3
"""Gazebo executable for ONE A* reference path + ONE controller.

World/odom transform follows stage-2 PoseAlignment. Requires external Gazebo
set_pose before every trial; world_pose is asserted/reset pose, not a pose
estimate from /odom. Generates ROS2 /cmd_vel (one publisher at a time).
"""
import argparse
import csv
import hashlib
import json
import math
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path

HERE=Path(__file__).resolve().parent
ONLINE=HERE.parent/'online'
SRC=HERE.parent/'src'
sys.path.insert(0,str(SRC))
sys.path.insert(0,str(ONLINE))
from world import read_world
from tracking import PoseAlignment, wrap
from controllers import NAMES, StudyController
from path_tools import unique_waypoints


def quat_yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1.-2*(q.y*q.y+q.z*q.z))


def csv_write(filename, records, columns):
    filename.parent.mkdir(parents=True,exist_ok=True)
    with filename.open('w',newline='',encoding='utf8') as f:
        writer=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore')
        writer.writeheader();writer.writerows(records)


def arg_parser():
    ap=argparse.ArgumentParser(description='A* same-path PID/PurePursuit/LQR/MPC Gazebo tracking')
    ap.add_argument('--world',required=True)
    ap.add_argument('--path-file',required=True,help='Frozen A* route CSV (x,y)')
    ap.add_argument('--grid-file',required=True,help='Frozen plot grid npz')
    ap.add_argument('--controller',choices=NAMES,required=True)
    ap.add_argument('--case',required=True)
    ap.add_argument('--world-pose',type=float,nargs=3,required=True,metavar=('X','Y','YAW'))
    ap.add_argument('--speed',type=float,default=.35)
    ap.add_argument('--max-angular',type=float,default=.95)
    ap.add_argument('--lookahead',type=float,default=.75)
    ap.add_argument('--pid-kp-lat',type=float,default=3.0)
    ap.add_argument('--pid-kp-yaw',type=float,default=1.10)
    ap.add_argument('--pid-ki-lat',type=float,default=.045)
    ap.add_argument('--pid-kd-lat',type=float,default=.10)
    ap.add_argument('--goal-tolerance',type=float,default=.35)
    ap.add_argument('--max-cross-track',type=float,default=1.25)
    ap.add_argument('--scan-stop-m',type=float,default=.10)
    ap.add_argument('--radius',type=float,default=.35)
    ap.add_argument('--margin',type=float,default=.10)
    ap.add_argument('--resolution',type=float,default=.20)
    ap.add_argument('--max-seconds',type=float,default=180.)
    ap.add_argument('--out',required=True)
    return ap


def main():
    a=arg_parser().parse_args()
    if not 0<a.speed<=2.2:raise SystemExit('--speed must be in (0,2.2]')
    if not 0<=a.scan_stop_m<=5.:raise SystemExit('--scan-stop-m must be in [0,5]')
    out=Path(a.out).expanduser().resolve();out.mkdir(parents=True,exist_ok=True)
    path_file=Path(a.path_file).resolve()
    with path_file.open(newline='',encoding='utf8') as f:
        path=unique_waypoints([(float(r['x']),float(r['y'])) for r in csv.DictReader(f)])
    if len(path)<2:raise SystemExit('A* path has insufficient points')
    g=read_world(a.world,resolution=a.resolution,footprint_radius=a.radius,extra_margin=a.margin)
    if not g.valid(tuple(a.world_pose[:2])) or not g.path_ok(path):
        raise SystemExit('Frozen A* route / starting point fails SDF collision test')
    if math.dist(path[0],tuple(a.world_pose[:2]))>.35:
        raise SystemExit('World start mismatch with frozen A* reference path; stopped')
    sha=hashlib.sha256(path_file.read_bytes()).hexdigest()
    shutil.copyfile(path_file,out/'planned_world.csv')
    summary=dict(case=a.case,controller=a.controller,method='A*',status='not_started',reason='not_started',
                 path_sha256=sha,world=str(Path(a.world).resolve()),grid_npz=str(Path(a.grid_file).resolve()),
                 start_world_pose=list(a.world_pose),goal=list(path[-1]),speed_limit_mps=a.speed,
                 scan_stop_m=a.scan_stop_m,
                 pid_gains=dict(kp_lat=a.pid_kp_lat,kp_yaw=a.pid_kp_yaw,ki_lat=a.pid_ki_lat,kd_lat=a.pid_kd_lat),
                 planned_length_m=sum(math.dist(p,q) for p,q in zip(path,path[1:])),
                 note='Position is /odom aligned to externally asserted spawn pose, NOT independently measured Gazebo ground truth. No collision sensor.')
    base_columns=['elapsed_wall_s','elapsed_sim_s','world_x','world_y','world_yaw',
                  'cross_track_m','signed_lateral_m','heading_error_rad',
                  'command_speed_mps','command_angular_rps','measured_speed_mps',
                  'min_scan_front_m','controller_compute_ms']
    records=[]
    status='aborted';reason='unknown';node=None
    ctrl=StudyController(a.controller,path,a.speed,lookahead=a.lookahead,
                        max_angular=a.max_angular,goal_tolerance=a.goal_tolerance,
                         pid_kp_lat=a.pid_kp_lat,pid_kp_yaw=a.pid_kp_yaw,
                         pid_ki_lat=a.pid_ki_lat,pid_kd_lat=a.pid_kd_lat)
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist, PoseStamped
    from nav_msgs.msg import Odometry,Path as RosPath
    from sensor_msgs.msg import LaserScan
    from rosgraph_msgs.msg import Clock

    class Follow(Node):
        def __init__(self):
            super().__init__('astar_controller_study',parameter_overrides=[Parameter('use_sim_time',value=True)])
            self.pub=self.create_publisher(Twist,'/cmd_vel',10)
            qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.path_pub=self.create_publisher(RosPath,'/planning/planned_path',qos)
            self.track_pub=self.create_publisher(RosPath,'/planning/actual_path',qos)
            self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
            self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
            self.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data)
            self.odom=None;self.odom_wall=0.;self.scan_wall=0.;self.clock_wall=0.
            self.front=math.inf;self.clock_sim=0.
        def on_odom(self,msg):
            self.odom=msg;self.odom_wall=time.monotonic()
        def on_scan(self,msg):
            self.scan_wall=time.monotonic()
            valid=[]
            for i,v in enumerate(msg.ranges):
                ang=msg.angle_min+i*msg.angle_increment
                if abs(wrap(ang))>math.radians(25):continue
                if math.isfinite(v) and msg.range_min<v<=msg.range_max:valid.append(v)
            self.front=min(valid) if valid else math.inf
        def on_clock(self,msg):
            self.clock_wall=time.monotonic()
            self.clock_sim=float(msg.clock.sec)+float(msg.clock.nanosec)*1e-9
        def xyz(self):
            p=self.odom.pose.pose.position
            return float(p.x),float(p.y),quat_yaw(self.odom.pose.pose.orientation)
        def stop(self):self.pub.publish(Twist())
        def conflict(self):
            return sorted(set(i.node_name for i in self.get_publishers_info_by_topic('/cmd_vel')
                              if i.node_name != self.get_name()))
        def publish_path(self, publisher, pts):
            msg=RosPath();msg.header.frame_id='odom';msg.header.stamp=self.get_clock().now().to_msg()
            for x,y in pts:
                pose=PoseStamped();pose.header=msg.header
                pose.pose.position.x=float(x);pose.pose.position.y=float(y)
                pose.pose.orientation.w=1.
                msg.poses.append(pose)
            publisher.publish(msg)

    start_wall=time.monotonic();started_sim=None
    last_control=start_wall;last_conflict_check=0.;last_position=None;last_moved=start_wall
    odom_pts=[]
    try:
        rclpy.init()
        node=Follow()
        print(f'[START] {a.case}: A* + {a.controller}, speed={a.speed}, scan_stop={a.scan_stop_m}; path_sha={sha[:12]}',flush=True)
        deadline=time.monotonic()+25.
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.10)
            if node.odom is not None and node.clock_wall>0 and (node.scan_wall>0 or a.scan_stop_m==0):break
        else:raise RuntimeError('Waiting for /odom /clock /scan timed out; check Gazebo bridge')
        if node.conflict():raise RuntimeError('Other /cmd_vel publishers: '+', '.join(node.conflict()))
        if abs(node.odom.twist.twist.linear.x)>.05 or abs(node.odom.twist.twist.angular.z)>.12:
            raise RuntimeError('Robot still moving after reset. Stop and allow it to settle before fair comparison')
        if a.scan_stop_m>0 and a.scan_stop_m<.20:
            print('[WARN] 0.10m may be below scan.range_min; near-obstacle protection may be ineffective.',flush=True)
        alignment=PoseAlignment(node.xyz(),a.world_pose)
        node.publish_path(node.path_pub,[alignment.to_odom(*p) for p in path])
        started_sim=node.clock_sim
        start_wall=last_control=last_moved=time.monotonic()
        deadline=start_wall+a.max_seconds
        while True:
            loop_start=time.monotonic()
            rclpy.spin_once(node,timeout_sec=.02)
            now=time.monotonic()
            dt=max(.01,min(.25,now-last_control));last_control=now
            if now>deadline:reason='timeout';break
            if now-node.odom_wall>1.5:reason='stale_odom';break
            if now-node.clock_wall>3.:reason='stale_clock';break
            if a.scan_stop_m>0 and now-node.scan_wall>1.5:reason='stale_scan';break
            if now-last_conflict_check>=1.0:
                names=node.conflict();last_conflict_check=now
                if names:reason='other_cmd_vel_publisher_'+','.join(names);break
            if a.scan_stop_m>0 and node.front<a.scan_stop_m:
                reason=f'obstacle_near_{node.front:.2f}m';break
            x,y,yaw=alignment.to_world(*node.xyz())
            if not g.valid((x,y)):
                reason='left_inflated_static_free_space';break
            if last_position is not None and math.dist((x,y),last_position)>1.5:
                reason='odom_pose_jump';break
            last_position=(x,y)
            cmd=ctrl.compute(x,y,yaw,dt)
            ref=ctrl.last_ref
            if ctrl.solver_fail_count>=5:reason='mpc_solver_failed_5_times';break
            if cmd.cross_track>a.max_cross_track:
                reason=f'cross_track_exceeds_{a.max_cross_track}m';break
            if cmd.done:status='completed';reason='goal_reached';break
            # Independently enforce the frozen SDF inflated map on a short ahead
            # movement segment, even when LiDAR threshold is unusually low.
            next_x=x+cmd.linear*math.cos(yaw)*.35
            next_y=y+cmd.linear*math.sin(yaw)*.35
            if not g.line_free((x,y),(next_x,next_y)):
                reason='static_map_ahead_blocked';break
            twist=Twist();twist.linear.x=cmd.linear;twist.angular.z=cmd.angular
            node.pub.publish(twist)
            odom_pts.append(node.xyz()[:2])
            if len(odom_pts)%10==0:node.publish_path(node.track_pub,odom_pts)
            measured=float(node.odom.twist.twist.linear.x)
            records.append(dict(elapsed_wall_s=round(now-start_wall,4),
                                elapsed_sim_s=round(node.clock_sim-started_sim,4),
                                world_x=round(x,5),world_y=round(y,5),world_yaw=round(yaw,5),
                                cross_track_m=round(cmd.cross_track,5),
                                signed_lateral_m=round(ref.lateral_error,5),
                                heading_error_rad=round(ref.heading_error,5),
                                command_speed_mps=round(cmd.linear,5),
                                command_angular_rps=round(cmd.angular,5),
                                measured_speed_mps=round(measured,5),
                                min_scan_front_m=round(node.front,4) if math.isfinite(node.front) else 'inf',
                                controller_compute_ms=round(ctrl.last_compute_ms,3)))
            if cmd.linear>.10:
                if not hasattr(node,'last_movement_position'):
                    node.last_movement_position=(x,y);last_moved=now
                elif math.dist((x,y),node.last_movement_position)>.15:
                    node.last_movement_position=(x,y);last_moved=now
                elif now-last_moved>10:
                    reason='robot_not_moving';break
            else:
                node.last_movement_position=(x,y);last_moved=now
            if len(records)%40==0:
                print(f'[RUN] {a.controller} {now-start_wall:.1f}s err={cmd.cross_track:.2f}m remain~{cmd.remaining:.1f}m v={cmd.linear:.2f}',flush=True)
            time.sleep(max(.0,.10-(time.monotonic()-loop_start)))
    except KeyboardInterrupt:
        reason='operator_ctrl_c'
    except Exception as exc:
        reason='exception_'+str(exc)
        print('[ERROR]',repr(exc),file=sys.stderr,flush=True)
    finally:
        if node is not None:
            for _ in range(7):
                try:node.stop();rclpy.spin_once(node,timeout_sec=.02)
                except Exception:break
        csv_write(out/'trajectory.csv',records,base_columns)
        summary.update(status=status,reason=reason,elapsed_wall_s=round(time.monotonic()-start_wall,3),
                       elapsed_sim_s=(records[-1]['elapsed_sim_s'] if records else None),
                       samples=len(records),solver_failures=ctrl.solver_fail_count)
        if records:
            length=sum(math.dist((p['world_x'],p['world_y']),(q['world_x'],q['world_y'])) for p,q in zip(records,records[1:]))
            summary.update(measured_distance_m=round(length,4),
                           mean_cross_track_error_m=round(sum(p['cross_track_m'] for p in records)/len(records),4),
                           rmse_cross_track_m=round(math.sqrt(sum(p['cross_track_m']**2 for p in records)/len(records)),4),
                           max_cross_track_error_m=round(max(p['cross_track_m'] for p in records),4),
                           rmse_heading_error_rad=round(math.sqrt(sum(p['heading_error_rad']**2 for p in records)/len(records)),4),
                           mean_measured_speed_mps=round(sum(abs(p['measured_speed_mps']) for p in records)/len(records),4),
                           mean_control_compute_ms=round(sum(p['controller_compute_ms'] for p in records)/len(records),4),
                           max_control_compute_ms=max(p['controller_compute_ms'] for p in records),
                           final_goal_distance_m=round(math.dist((records[-1]['world_x'],records[-1]['world_y']),path[-1]),4))
            omega_changes=[abs(b['command_angular_rps']-a['command_angular_rps'])/
                           max(.01,b['elapsed_wall_s']-a['elapsed_wall_s']) for a,b in zip(records,records[1:])]
            summary['mean_angular_accel_abs_rps2']=round(sum(omega_changes)/len(omega_changes),4) if omega_changes else None
        (out/'result.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf8')
        print(f'RESULT: {a.controller} {status} ({reason}); saved {out}',flush=True)
        if node is not None:
            try:node.destroy_node()
            except Exception:pass
        if rclpy.ok():
            try:rclpy.shutdown()
            except Exception:pass
    try:
        import subprocess
        subprocess.run([sys.executable,str(ONLINE/'plot_run.py'),'--folder',str(out)],timeout=35,check=False)
    except Exception as exc:print('[WARN] Plot not generated:',exc)
    if status!='completed':raise SystemExit(2)

if __name__=='__main__':main()
