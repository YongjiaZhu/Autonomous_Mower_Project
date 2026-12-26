#!/usr/bin/env python3
"""Phase-2: plan on SDF truth, track using ROS2 /odom and /cmd_vel (no SLAM/Nav2).

Run ONLY in Gazebo. A single online run is one method+one goal. Return the robot
to the verified same initial pose between methods for fair evaluation.
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path
from datetime import datetime

ONLINE=Path(__file__).resolve().parent
sys.path.insert(0,str(ONLINE.parent/'src'))
from world import read_world
from planners import METHODS, plan_one
from tracking import SmoothPursuit, PoseAlignment, wrap


def quaternion_yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def save_rows(path, rows, columns):
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=columns)
        w.writeheader();w.writerows(rows)


def configure():
    ap=argparse.ArgumentParser(description='Single-method Gazebo trajectory test; no SLAM or Nav2')
    ap.add_argument('--world',required=True,help='Current Gazebo SDF, should match loaded scene')
    ap.add_argument('--method',choices=METHODS,default='A*')
    ap.add_argument('--goal',nargs=2,type=float,required=True,metavar=('X','Y'))
    ap.add_argument('--world-pose',nargs=3,type=float,metavar=('X','Y','YAW'),
                    help='Verified CURRENT world pose of mower; used to align odom. For freshly spawned (0,0,0): 0 0 0')
    ap.add_argument('--speed',type=float,default=.35)
    ap.add_argument('--max-angular',type=float,default=.95)
    ap.add_argument('--lookahead',type=float,default=.75)
    ap.add_argument('--max-seconds',type=float,default=180.)
    ap.add_argument('--max-cross-track',type=float,default=1.25)
    ap.add_argument('--goal-tolerance',type=float,default=.35)
    ap.add_argument('--scan-stop-m',type=float,default=.50,help='Real-time obstacle stop, 0 disables (Gazebo only)')
    ap.add_argument('--radius',type=float,default=.35)
    ap.add_argument('--margin',type=float,default=.10)
    ap.add_argument('--resolution',type=float,default=.20)
    ap.add_argument('--rrt-iterations',type=int,default=2400)
    ap.add_argument('--prm-samples',type=int,default=450)
    ap.add_argument('--seed',type=int,default=0)
    ap.add_argument('--out',default='planning_3d_six/gazebo_results')
    ap.add_argument('--dry-run',action='store_true',help='Offline plan preview, no ROS or Gazebo required')
    return ap.parse_args()


def main():
    a=configure()
    if a.world_pose is None:
        raise SystemExit('请用 --world-pose X Y YAW 输入机器人当前经过确认的 Gazebo 世界位姿。新仿真原点可用 --world-pose 0 0 0。')
    if not 0<a.speed<=2.2:
        raise SystemExit('当前控制器验证范围为 0 < --speed <= 2.2 m/s。首次实测建议 0.35 m/s。')
    if not 0<=a.scan_stop_m<=5:
        raise SystemExit('--scan-stop-m should be in [0,5]')
    g=read_world(a.world,resolution=a.resolution,footprint_radius=a.radius,extra_margin=a.margin)
    start=tuple(a.world_pose[:2]);goal=tuple(a.goal)
    if not g.valid(start) or not g.valid(goal):
        raise SystemExit('安全检查未通过：起点或终点位于碰撞区。请更换 Gazebo 真实起终点。不会静默修改起点。')
    plan=plan_one(a.method,g,start,goal,seed=a.seed,
                  rrt_iterations=a.rrt_iterations,prm_samples=a.prm_samples)
    if not plan['success'] or not g.path_ok(plan['path']):
        raise SystemExit(f'{a.method} 未找到经过碰撞验证的路径，机器人保持静止。')
    now=datetime.now().strftime('%Y%m%d_%H%M%S')
    out=Path(a.out).expanduser().resolve()/f'{now}_{a.method.replace("*","star").replace(" ","")}_s{a.seed}'
    out.mkdir(parents=True,exist_ok=True)
    paths=[dict(x=p[0],y=p[1]) for p in plan['path']]
    save_rows(out/'planned_world.csv',paths,['x','y'])
    import numpy as np
    np.savez_compressed(out/'world_grid.npz',blocked=g.blocked,raw_blocked=g.raw_blocked,origin=g.origin,resolution=g.resolution)
    summary=dict(method=a.method,seed=a.seed,status='not_started',reason='not_started',
                 world=str(Path(a.world).resolve()),grid_npz=str(out/'world_grid.npz'),
                 planned_length_m=plan['length_m'],planning_ms=plan['planning_ms'],
                 world_pose=a.world_pose,goal=a.goal,command_speed_limit_mps=a.speed,
                 note='Gazebo /odom measurement, NOT ground truth collision count; compare only identical starts')
    if a.dry_run:
        summary.update(status='dry_run',reason='No Gazebo execution performed')
        (out/'result.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False))
        print('OFFLINE preview ready:',out)
        save_rows(out/'trajectory.csv',[],['elapsed_wall_s','world_x','world_y','world_yaw','cross_track_m','command_speed_mps','measured_speed_mps','min_scan_front_m'])
        import subprocess
        subprocess.run([sys.executable,str(ONLINE/'plot_run.py'),'--folder',str(out)],check=False)
        return
    # Import ROS only after offline planning succeeds.
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import Twist, PoseStamped
    from nav_msgs.msg import Odometry, Path as RosPath
    from sensor_msgs.msg import LaserScan
    from rosgraph_msgs.msg import Clock

    class Follower(Node):
        def __init__(self):
            super().__init__('gazebo_six_planner_follower', parameter_overrides=[Parameter('use_sim_time',value=True)])
            self.cmd_pub=self.create_publisher(Twist,'/cmd_vel',10)
            q=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.plan_pub=self.create_publisher(RosPath,'/planning/planned_path',q)
            self.actual_pub=self.create_publisher(RosPath,'/planning/actual_path',q)
            self.sub_odom=self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
            self.sub_scan=self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
            self.sub_clock=self.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data)
            self.odom=None;self.odom_wall=0.;self.clock_wall=0.
            self.front=float('inf');self.scan_wall=0.;self.scan_msg=None
        def on_clock(self,msg):
            self.clock_wall=time.monotonic()
        def on_odom(self,msg):
            self.odom=msg;self.odom_wall=time.monotonic()
        def on_scan(self,msg):
            self.scan_msg=msg;self.scan_wall=time.monotonic()
            # +inf is clear line of sight, NaN is missing data.
            values=[]
            for i,v in enumerate(msg.ranges):
                ang=msg.angle_min+i*msg.angle_increment
                if abs(wrap(ang))>math.radians(25):continue
                if math.isfinite(v) and msg.range_min<v<=msg.range_max:values.append(v)
            self.front=min(values) if values else float('inf')
        def stop(self):
            self.cmd_pub.publish(Twist())
        def publish_path(self, publisher, points):
            path=RosPath();path.header.frame_id='odom';path.header.stamp=self.get_clock().now().to_msg()
            for p in points:
                pose=PoseStamped();pose.header=path.header
                pose.pose.position.x=p[0];pose.pose.position.y=p[1]
                pose.pose.orientation.w=1.
                path.poses.append(pose)
            publisher.publish(path)
        def pose(self):
            p=self.odom.pose.pose.position;q=self.odom.pose.pose.orientation
            return p.x,p.y,quaternion_yaw(q)
        def others(self):
            try:
                return sorted(set(i.node_name for i in self.get_publishers_info_by_topic('/cmd_vel')
                                  if i.node_name!=self.get_name()))
            except Exception:
                return ['unknown']

    rclpy.init()
    node=Follower()
    recorder=[];history=[]
    controller=SmoothPursuit(plan['path'],a.speed,a.lookahead,a.max_angular,goal_tolerance=a.goal_tolerance)
    status='aborted'; reason='unknown'; start_time=time.monotonic();prev_tick=start_time
    anchor=None;last_movement_time=start_time;last_move_position=None
    try:
        print('Waiting for Gazebo /odom, /clock, /scan; do not start the manual panel or Nav2.',flush=True)
        deadline=time.monotonic()+20.
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.10)
            if node.odom and node.clock_wall and (node.scan_wall or a.scan_stop_m==0):break
        else:
            raise RuntimeError('Timeout: check Gazebo /odom, /clock and /scan')
        others=node.others()
        if others:raise RuntimeError(f'Multiple cmd_vel publishers detected: {others}; close manual panel/Nav2 first')
        anchor=PoseAlignment(node.pose(),a.world_pose)
        # NOTE: the user-specified world pose must be correct; no SLAM/world TF exists.
        world_path=plan['path']
        node.publish_path(node.plan_pub,[anchor.to_odom(*p) for p in world_path])
        node.publish_path(node.actual_pub,[node.pose()[:2]])
        print(f'RUN {a.method}, requested goal={goal}, speed={a.speed} m/s, planned={plan["length_m"]:.2f}m',flush=True)
        while True:
            rclpy.spin_once(node,timeout_sec=.05)
            now=time.monotonic(); dt=max(.01,min(.25,now-prev_tick));prev_tick=now
            if now-start_time>a.max_seconds:reason='timeout';break
            if now-node.odom_wall>1.5:reason='stale_odom';break
            if now-node.clock_wall>3.0:reason='stale_sim_clock';break
            if a.scan_stop_m>0 and now-node.scan_wall>1.5:reason='stale_scan';break
            others=node.others()
            if others:reason='cmd_vel_publisher_conflict_'+','.join(others);break
            if a.scan_stop_m>0 and node.front<a.scan_stop_m:
                reason=f'obstacle_near_{node.front:.2f}m';break
            x,y,yaw=anchor.to_world(*node.pose())
            cmd=controller.compute(x,y,yaw,dt)
            if cmd.cross_track>a.max_cross_track:
                reason=f'excessive_cross_track_{cmd.cross_track:.2f}m';break
            if cmd.done:status='completed';reason='goal_reached';break
            twist=Twist();twist.linear.x=cmd.linear;twist.angular.z=cmd.angular
            node.cmd_pub.publish(twist)
            measured=node.odom.twist.twist.linear.x
            recorder.append(dict(elapsed_wall_s=round(now-start_time,3),
                                world_x=round(x,5),world_y=round(y,5),world_yaw=round(yaw,5),
                                cross_track_m=round(cmd.cross_track,5),
                                command_speed_mps=round(cmd.linear,5),
                                measured_speed_mps=round(measured,5),
                                min_scan_front_m=round(node.front,4) if math.isfinite(node.front) else 'inf'))
            history.append(node.pose()[:2])
            if len(history)%10==0:
                node.publish_path(node.actual_pub,history)
            if len(recorder)%30==0:
                print(f'[RUN] {a.method} t={now-start_time:.1f}s remaining≈{cmd.remaining:.1f}m '
                      f'cross-track={cmd.cross_track:.2f}m cmd={cmd.linear:.2f}m/s odom={measured:.2f}m/s',flush=True)
            # Stuck detection is distance-based, independent of /odom twist.
            if cmd.linear>.10:
                if last_move_position is None:
                    last_move_position=(x,y);last_movement_time=now
                elif math.dist(last_move_position,(x,y))>.12:
                    last_move_position=(x,y);last_movement_time=now
                elif now-last_movement_time>7.0:
                    reason='robot_not_moving';break
            else:
                last_move_position=None;last_movement_time=now
            time.sleep(.03)
    except KeyboardInterrupt:
        reason='operator_ctrl_c'
    except Exception as exc:
        reason='exception_'+str(exc)
        print('ABORT:',exc,file=sys.stderr)
    finally:
        for _ in range(8):
            try:node.stop();rclpy.spin_once(node,timeout_sec=.03)
            except Exception:pass
        if recorder:
            cols=list(recorder[0])
            save_rows(out/'trajectory.csv',recorder,cols)
            measured_distance=sum(math.dist((a['world_x'],a['world_y']),
                                            (b['world_x'],b['world_y'])) for a,b in zip(recorder,recorder[1:]))
            summary.update(measured_distance_m=round(measured_distance,3),
                           mean_cross_track_error_m=round(sum(r['cross_track_m'] for r in recorder)/len(recorder),4),
                           max_cross_track_error_m=max(r['cross_track_m'] for r in recorder),
                           mean_measured_speed_mps=round(sum(abs(r['measured_speed_mps']) for r in recorder)/len(recorder),4))
        else:
            save_rows(out/'trajectory.csv',[],['elapsed_wall_s','world_x','world_y','world_yaw','cross_track_m','command_speed_mps','measured_speed_mps','min_scan_front_m'])
        summary.update(status=status,reason=reason,elapsed_wall_s=round(time.monotonic()-start_time,2),
                       samples=len(recorder))
        (out/'result.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf8')
        print(f'RESULT: {status} ({reason}); saved: {out}',flush=True)
        try:node.destroy_node()
        except Exception:pass
        if rclpy.ok():rclpy.shutdown()
    try:
        from plot_run import main as unused
        import subprocess
        subprocess.run([sys.executable,str(ONLINE/'plot_run.py'),'--folder',str(out)],check=False,timeout=30)
    except Exception as exc:
        print(f'Plot skipped: {exc}')
    if status!='completed':raise SystemExit(2)

if __name__=='__main__':main()
