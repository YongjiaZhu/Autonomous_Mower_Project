"""TARE-inspired 2D global-tour + local Nav2-safe autonomous mapping (ROS2 Humble).

Designed for simulation research. Does not bypass costmaps or directly drive cmd_vel.
Unlike greedy frontier loops, maintains stable incremental exploration tiles and
optimizes an ordered global shortlist while validating each navigation action.
"""
import json
import math
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray

from mower_tare2d.grid_core import (IncrementalExplorationGraph, traversable,
                                    distance_map, closest_safe, plan_global_order)
from mower_tare2d.map_io import save_map


def stamp_age(now, then):
    return float('inf') if then is None else now-then


class Tare2DExplorer(Node):
    def __init__(self):
        super().__init__('mower_tare2d_explorer')
        defaults = dict(use_sim_time=True, auto_start=True,
                        tile_m=1.25, clearance_m=0.49, unknown_margin_m=0.05,
                        max_scan_age_s=5., max_map_age_s=25.,
                        finish_min_observed_percent=85., finish_stable_s=110.,
                        global_horizon=7, gain_range_m=4.0,
                        min_frontier_cells=3, min_goal_distance_m=0.40,
                        planner_timeout_s=10., nav_goal_timeout_s=130.,
                        stuck_timeout_s=22., stuck_min_progress_m=0.12,
                        failed_blacklist_s=110., max_duration_s=3600.,
                        map_save_interval_s=120.,
                        output_dir=os.path.expanduser('~/robot_projects/mower_415x_humble_ws/maps'),
                        # When ROI is set, observed fraction is an *indicator*, not proof of success.
                        roi_xmin=-12., roi_xmax=12., roi_ymin=-4.2, roi_ymax=15.8)
        for k,v in defaults.items():
            if k == 'use_sim_time':
                # rclpy may declare use_sim_time automatically on ROS2 Humble.
                if not self.has_parameter(k):
                    self.declare_parameter(k,v)
            else:
                self.declare_parameter(k,v)
        self.graph = IncrementalExplorationGraph(self.p('tile_m'), self.p('min_frontier_cells'))
        self.map_msg = None
        self.map_seq = 0
        self.last_map_processed = -1
        self.map_seen = self.scan_seen = None
        self.latest_scan_finite = 0
        self.started = None
        self.last_save = None
        self.last_wait_log = 0.
        self.armed = bool(self.p('auto_start'))
        self.phase = 'WAITING'
        self.event = 'Waiting for live SLAM / TF / Nav2'
        self.failed = {}
        self.visited = {}
        self.goals = self.success = self.failures = self.rejections = 0
        self.active = None
        self.nav_handle = None
        self.nav_pending = False
        self.plan_pending = False
        self.cancelling = False
        self.plan_started = None
        self.goal_started = None
        self.last_progress_pose = None
        self.last_motion = None
        self.route = []
        self.candidate_queue = []
        self.empty_since = None
        self.plan_generation = 0
        self.roi_observed_percent = 0.
        self.last_dirty = 0
        self.last_safe_count = 0
        self.last_reachable = 0
        self.last_frontier_tiles = 0
        self.last_pose = None
        self.map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scan_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                                    durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,self.map_qos)
        self.create_subscription(LaserScan,'/scan',self.on_scan,self.scan_qos)
        self.tf_buffer=Buffer()
        self.tf_listener=TransformListener(self.tf_buffer,self)
        self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose')
        self.path=ActionClient(self,ComputePathToPose,'/compute_path_to_pose')
        self.progress_pub=self.create_publisher(String,'/tare2d/progress',10)
        self.goal_pub=self.create_publisher(PoseStamped,'/tare2d/goal',10)
        self.viz_pub=self.create_publisher(MarkerArray,'/tare2d/graph_markers',10)
        self.create_service(Trigger,'/tare2d/start',self.start)
        self.create_service(Trigger,'/tare2d/stop',self.stop)
        self.create_timer(2.5,self.tick)
        self.create_timer(5.,self.publish_progress)
        self.get_logger().info('TARE-2D independent explorer ready | auto_start=%s; V6 explorer must remain disarmed' % self.armed)

    def p(self,key):
        return self.get_parameter(key).value

    def on_map(self,msg):
        if not msg.data or msg.info.resolution <= 0:
            return
        self.map_msg=msg
        self.map_seen=time.monotonic()
        self.map_seq += 1

    def on_scan(self,msg):
        self.scan_seen=time.monotonic()
        self.latest_scan_finite=sum(1 for d in msg.ranges if math.isfinite(d) and
                                     msg.range_min <= d <= msg.range_max)

    def start(self,req,resp):
        self.armed=True
        if self.started is None:
            self.started=time.monotonic()
        self.event='Exploration armed; validating sensors and safe targets'
        resp.success=True
        resp.message='TARE-2D armed; inspect /tare2d/progress'
        return resp

    def stop(self,req,resp):
        self.armed=False
        self.phase='STOPPED_BY_USER'
        self.event='Operator stop; requested Nav2 cancel'
        self._cancel_nav()
        self._save('tare2d_partial')
        resp.success=True
        resp.message='TARE-2D disarmed; navigation cancellation requested'
        return resp

    def _tf_pose(self):
        try:
            t=self.tf_buffer.lookup_transform('map','base_link',Time())
            return (float(t.transform.translation.x), float(t.transform.translation.y))
        except TransformException:
            return None

    def _map_cell(self,xy):
        info=self.map_msg.info
        ox,oy=info.origin.position.x,info.origin.position.y
        q=info.origin.orientation
        theta=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        dx,dy=xy[0]-ox,xy[1]-oy
        c,s=math.cos(theta),math.sin(theta)
        return (int(math.floor((-s*dx+c*dy)/info.resolution)),
                int(math.floor((c*dx+s*dy)/info.resolution)))

    def _cell_world(self,row,col):
        info=self.map_msg.info
        q=info.origin.orientation
        theta=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        xx,yy=(col+.5)*info.resolution,(row+.5)*info.resolution
        c,s=math.cos(theta),math.sin(theta)
        return (float(info.origin.position.x+c*xx-s*yy),
                float(info.origin.position.y+s*xx+c*yy))

    def _pose_stamped(self,goal):
        msg=PoseStamped(); msg.header.frame_id='map'
        msg.header.stamp=self.get_clock().now().to_msg()
        x,y=self._cell_world(goal.r,goal.c)
        msg.pose.position.x=x;msg.pose.position.y=y
        px,py=self.last_pose or (x,y)
        yaw=math.atan2(y-py,x-px)
        msg.pose.orientation.z=math.sin(yaw/2.)
        msg.pose.orientation.w=math.cos(yaw/2.)
        return msg

    def _candidate_viable(self,c,now):
        return now >= self.failed.get(c.key,0.) and now >= self.visited.get(c.key,0.)

    def _build_route(self,xy):
        msg=self.map_msg
        grid=np.asarray(msg.data,dtype=np.int16).reshape((msg.info.height,msg.info.width))
        self.last_dirty=self.graph.update(grid,msg.info.resolution)
        self.last_map_processed=self.map_seq
        safe=traversable(grid,msg.info.resolution,self.p('clearance_m'),self.p('unknown_margin_m'))
        self.last_safe_count=int(safe.sum())
        origin=self._map_cell(xy)
        snapped=closest_safe(safe,origin,int(math.ceil(0.35/msg.info.resolution)))
        if snapped is None:
            self.event='NO START AREA: map free cells near robot fail clearance; inspect SLAM scan/footprint'
            self.last_reachable=0
            self.route=[]
            return []
        dists=distance_map(safe,snapped)
        self.last_reachable=int(np.isfinite(dists).sum())
        raw=self.graph.candidates(safe,dists,msg.info.resolution,max_candidates=25)
        now=time.monotonic()
        raw=[c for c in raw if self._candidate_viable(c,now) and
             c.travel_m >= self.p('min_goal_distance_m')]
        self.last_frontier_tiles=len(self.graph.tiles)
        if not raw:
            self.route=[]
            self.event='NO REACHABLE VIEWPOINT: map boundary exists but no safe reachable candidate'
            return []
        ranked=self.graph.refine_nbv(raw[:18],msg.info.resolution,self.p('gain_range_m'),rays=48)
        self.route=plan_global_order(ranked,snapped,safe,msg.info.resolution,
                                      horizon=int(self.p('global_horizon')))
        return self.route

    def _plan_next(self):
        if not self.armed or self.plan_pending or self.nav_pending or self.nav_handle is not None:
            return
        if not self.candidate_queue:
            self.phase='WAIT_FOR_NEW_MAP'
            return
        if not self.path.wait_for_server(timeout_sec=0.):
            self.event='Waiting for Nav2 /compute_path_to_pose'
            return
        chosen=self.candidate_queue.pop(0)
        self.active=chosen
        goal=ComputePathToPose.Goal()
        goal.goal=self._pose_stamped(chosen)
        goal.use_start=False
        goal.planner_id='GridBased'
        self.plan_pending=True
        self.plan_generation += 1
        generation=self.plan_generation
        self.plan_started=time.monotonic()
        self.event='Validating candidate %s with Nav2 planner' % (chosen.key,)
        f=self.path.send_goal_async(goal)
        f.add_done_callback(lambda future, g=generation: self._plan_accepted(future,g))

    def _plan_accepted(self,future,generation):
        if generation != self.plan_generation or not self.plan_pending:
            return
        try:
            handle=future.result()
            if not handle.accepted:
                self._reject('Nav2 compute-path goal rejected')
                return
            result_future=handle.get_result_async()
            result_future.add_done_callback(lambda future, g=generation: self._plan_done(future,g))
        except Exception as e:
            self._reject('ComputePathToPose exception: %s' % e)

    def _plan_done(self,future,generation):
        if generation != self.plan_generation or not self.plan_pending:
            return
        try:
            response=future.result()
            path=response.result.path
            if response.status != GoalStatus.STATUS_SUCCEEDED or len(path.poses) < 2:
                self._reject('Nav2 could not plan safe path')
                return
            self.plan_pending=False
            self.plan_started=None
            self._navigate()
        except Exception as e:
            self._reject('ComputePathToPose result error: %s' % e)

    def _reject(self,reason):
        if self.active is not None:
            self.failed[self.active.key]=time.monotonic()+self.p('failed_blacklist_s')
        self.rejections+=1
        self.plan_generation += 1
        self.active=None
        self.plan_pending=False
        self.plan_started=None
        self.event=reason+'; candidate blacklisted, trying next'
        self.get_logger().warn(self.event)
        self._plan_next()

    def _navigate(self):
        if not self.armed or not self.nav.wait_for_server(timeout_sec=0.):
            self._reject('Navigation action unavailable or exploration disarmed')
            return
        self.nav_pending=True
        goal=NavigateToPose.Goal()
        goal.pose=self._pose_stamped(self.active)
        self.goal_pub.publish(goal.pose)
        self.goals+=1
        self.phase='NAVIGATING'
        self.goal_started=time.monotonic()
        self.last_motion=self.goal_started
        self.last_progress_pose=self.last_pose
        self.event='Nav2 goal %d tile=%s gain=%.1f path=%.1fm' % (self.goals,self.active.key,self.active.gain,self.active.travel_m)
        self.get_logger().info(self.event)
        f=self.nav.send_goal_async(goal)
        f.add_done_callback(self._nav_accepted)

    def _nav_accepted(self,future):
        try:
            handle=future.result()
            self.nav_pending=False
            if not handle.accepted:
                self._nav_failed('NavigateToPose rejected')
                return
            self.nav_handle=handle
            handle.get_result_async().add_done_callback(self._nav_done)
        except Exception as e:
            self.nav_pending=False
            self._nav_failed('Navigation send error: %s' % e)

    def _nav_done(self,future):
        try:
            response=future.result()
            succeeded=(response.status == GoalStatus.STATUS_SUCCEEDED)
        except Exception:
            succeeded=False
        self.nav_pending=False
        self.nav_handle=None
        self.cancelling=False
        if succeeded and self.active is not None:
            self.success+=1
            self.visited[self.active.key]=time.monotonic()+90.
            self.event='Goal reached; updating incremental graph and route'
            self.get_logger().info(self.event)
        else:
            self._record_nav_failure('Nav2 aborted/canceled or did not reach target')
        self.active=None
        self.phase='EXPLORING' if self.armed else 'STOPPED_BY_USER'
        self.candidate_queue=[]  # Replan using latest map from a new robot pose.
        self.empty_since=None

    def _record_nav_failure(self,reason):
        self.failures+=1
        if self.active is not None:
            self.failed[self.active.key]=time.monotonic()+self.p('failed_blacklist_s')
        self.event=reason+'; avoid same tile temporarily'
        self.get_logger().warn(self.event)

    def _nav_failed(self,reason):
        self._record_nav_failure(reason)
        self.nav_handle=None
        self.active=None
        self.goal_started=None
        self.cancelling=False
        self.candidate_queue=[]

    def _cancel_nav(self):
        if self.nav_handle is not None and not self.cancelling:
            self.cancelling=True
            try:
                self.nav_handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn('Cancel failed: %s' % exc)

    def _save(self,stem):
        if self.map_msg is None:
            return
        try:
            out=Path(os.path.expanduser(self.p('output_dir')))
            out.mkdir(parents=True,exist_ok=True)
            save_map(self.map_msg,str(out/stem))
            self.last_save=time.monotonic()
        except Exception as e:
            self.get_logger().error('Map export failed: %s' % e)

    def _draw_markers(self):
        if self.map_msg is None:
            return
        arr=MarkerArray()
        for i, candidate in enumerate(self.route[:12]):
            x,y=self._cell_world(candidate.r,candidate.c)
            mark=Marker()
            mark.header.frame_id='map';mark.header.stamp=self.get_clock().now().to_msg()
            mark.ns='tare2d_global_route';mark.id=i;mark.type=Marker.SPHERE
            mark.action=Marker.ADD
            mark.pose.position.x=x;mark.pose.position.y=y;mark.pose.position.z=0.14
            mark.pose.orientation.w=1.
            mark.scale.x=.24;mark.scale.y=.24;mark.scale.z=.15
            mark.color.a=.85;mark.color.r=.9 if i==0 else .1
            mark.color.g=.65 if i==0 else .7
            mark.color.b=.1 if i==0 else .9
            mark.lifetime.sec=8
            arr.markers.append(mark)
        self.viz_pub.publish(arr)

    def tick(self):
        if not self.armed:
            return
        now=time.monotonic()
        if self.started is None:
            self.started=now
        if now-self.started > self.p('max_duration_s'):
            self.armed=False;self.phase='TIME_LIMIT'
            self.event='Time limit reached; map saved for review'
            self._cancel_nav();self._save('tare2d_partial')
            return
        if stamp_age(now,self.map_seen) > self.p('max_map_age_s') or \
           stamp_age(now,self.scan_seen) > self.p('max_scan_age_s') or self.latest_scan_finite < 20:
            self.phase='WAIT_FOR_SENSORS'
            self.event='Stale or invalid /map or /scan: hold navigation (no forced motion)'
            self._cancel_nav()
            return
        xy=self._tf_pose()
        if xy is None:
            self.phase='WAIT_FOR_TF';self.event='map->base_link unavailable'
            self._cancel_nav();return
        self.last_pose=xy
        if self.last_save is None or now-self.last_save >= self.p('map_save_interval_s'):
            self._save('tare2d_latest')
        if self.nav_pending or self.nav_handle is not None:
            if self.goal_started and now-self.goal_started > self.p('nav_goal_timeout_s'):
                self.event='Nav2 goal exceeded timeout; cancel and replan'
                self._cancel_nav()
            elif self.last_progress_pose is not None and not self.cancelling:
                step=math.hypot(xy[0]-self.last_progress_pose[0],xy[1]-self.last_progress_pose[1])
                if step >= self.p('stuck_min_progress_m'):
                    self.last_progress_pose=xy;self.last_motion=now
                elif self.last_motion and now-self.last_motion > self.p('stuck_timeout_s'):
                    self.event='No odometry progress; cancelling goal, not forcing backup'
                    self._cancel_nav()
            return
        if self.plan_pending:
            if self.plan_started and now-self.plan_started > self.p('planner_timeout_s'):
                # Invalidate callback and blacklist; Nav2 action may finish later.
                self._reject('Planner exceeded time budget')
            return
        if not self.nav.wait_for_server(timeout_sec=0.) or not self.path.wait_for_server(timeout_sec=0.):
            self.phase='WAIT_FOR_NAV2';self.event='Waiting for Nav2 actions to become available'
            return
        # A new map always triggers a fresh route when robot is not navigating.
        if self.map_seq != self.last_map_processed or not self.candidate_queue:
            self._build_route(xy)
            self.candidate_queue=list(self.route)
            self._draw_markers()
        if not self.candidate_queue:
            self.phase='WAIT_FOR_NEW_MAP'
            if self.empty_since is None:
                self.empty_since=now
            self.roi_observed_percent=self._roi_percent()
            # Mark ONLY a completion candidate; user must visually inspect SLAM quality.
            if (self.roi_observed_percent >= self.p('finish_min_observed_percent') and
                    now-self.empty_since >= self.p('finish_stable_s')):
                self.phase='COMPLETE_CANDIDATE'
                self.event='No safe remaining targets and ROI threshold met; review map quality'
                self.armed=False
                self._save('tare2d_complete_candidate')
                return
            # Do NOT fake 'fully explored' or stop on a 2.3% initial map.
            if now-self.last_wait_log > 15.:
                self.get_logger().warn('%s | safe_cells=%d reachable=%d tiles=%d' %
                                       (self.event,self.last_safe_count,self.last_reachable,len(self.graph.tiles)))
                self.last_wait_log=now
            return
        self.empty_since=None
        self.phase='EXPLORING'
        self._plan_next()

    def _roi_percent(self):
        if self.map_msg is None:
            return 0.
        info=self.map_msg.info
        x0,x1,y0,y1=(self.p('roi_xmin'),self.p('roi_xmax'),self.p('roi_ymin'),self.p('roi_ymax'))
        if x1<=x0 or y1<=y0:
            return 0.
        known=np.asarray(self.map_msg.data,dtype=np.int16).reshape((info.height,info.width))!=-1
        q=info.origin.orientation
        theta=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        c,s=math.cos(theta),math.sin(theta)
        xs=(np.arange(info.width)+.5)*info.resolution
        ys=(np.arange(info.height)+.5)*info.resolution
        wx=info.origin.position.x+c*xs[None,:]-s*ys[:,None]
        wy=info.origin.position.y+s*xs[None,:]+c*ys[:,None]
        roi=(wx>=x0)&(wx<=x1)&(wy>=y0)&(wy<=y1)
        return round(100.*float(np.count_nonzero(known&roi))*info.resolution**2/
                     ((x1-x0)*(y1-y0)),1)

    def publish_progress(self):
        known = (int(np.count_nonzero(np.asarray(self.map_msg.data)>=0))
                 if self.map_msg is not None else 0)
        res=float(self.map_msg.info.resolution) if self.map_msg is not None else 0.
        self.roi_observed_percent=self._roi_percent()
        msg={
            'state':self.phase,'event':self.event,'elapsed_s':round(time.monotonic()-self.started,1) if self.started else 0,
            'goals':self.goals,'success':self.success,'failures':self.failures,
            'planner_rejections':self.rejections,'frontier_tiles':len(self.graph.tiles),
            'incrementally_updated_tiles':self.last_dirty,
            'safe_cells':self.last_safe_count,'robot_reachable_safe_cells':self.last_reachable,
            'known_m2':round(known*res*res,2),'roi_observed_percent':self.roi_observed_percent,
            'global_route_length':len(self.route),
            'scan_finite':self.latest_scan_finite,
            'map_age_s':round(stamp_age(time.monotonic(),self.map_seen),1),
            'scan_age_s':round(stamp_age(time.monotonic(),self.scan_seen),1)}
        out=String();out.data=json.dumps(msg,ensure_ascii=False)
        self.progress_pub.publish(out)


def main():
    rclpy.init()
    node=Tare2DExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._save('tare2d_partial')
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
