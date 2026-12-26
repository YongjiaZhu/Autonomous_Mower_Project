"""Map recorder independent of Nav2 / Frontier. Real occupancy map every 5 s."""
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from .core import auto_garden_polygon, yaw_from_quaternion

from .core import save_occupancy_map, strict_progress, atomic_bytes


class ManualMapSaverV2(Node):
    def __init__(self):
        super().__init__('mower_manual_map_saver_v2')
        self.declare_parameter('save_dir', str(Path.home() / 'robot_projects/mower_415x_humble_ws/maps/manual_mapping_v2'))
        self.declare_parameter('save_interval_s', 5.0)
        self.declare_parameter('max_map_age_s', 10.0)
        self.folder = Path(str(self.get_parameter('save_dir').value)).expanduser()
        self.folder.mkdir(parents=True, exist_ok=True)
        self.roi_path = self.folder / 'auto_garden_roi.json'
        self.polygons = []
        self.auto_roi_anchor = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.declare_parameter('spawn_world_x', 0.0)
        self.declare_parameter('spawn_world_y', 0.0)
        self.declare_parameter('garden_min_x', -11.85)
        self.declare_parameter('garden_max_x', 11.85)
        self.declare_parameter('garden_min_y', -9.85)
        self.declare_parameter('garden_max_y', 9.85)
        self.last_roi_error = ''
        self.odom_ok = False
        self.initial_odom_stamp = 0.0
        self.msg = None
        self.last_map_time = 0.0
        self.last_save = 0.0
        self.saves = 0
        self.last_save_wall = ''
        self.last_save_error = ''
        self.final_saved = False
        self.clean_since = None
        self.clean_updates = 0
        self.metrics = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.state_pub = self.create_publisher(String, '/manual_mapping_v2/progress', qos)
        self.create_service(Trigger, '/manual_mapping_v2/save_now', self.srv_save_now)
        self.create_service(Trigger, '/manual_mapping_v2/status', self.srv_status)
        self.create_timer(1.0, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('Manual V2.2: unique Gazebo origin (0,0), fresh SLAM, strict garden ROI, autosave each 5s.')


    def on_odom(self, msg):
        # Origin gating is intentionally checked only before the map ROI anchor is frozen.
        # /odom starts at zero for a fresh Gazebo DiffDrive session; never reuse a moving
        # robot's old map->odom transform to anchor the garden.
        if self.polygons:
            return
        px = float(msg.pose.pose.position.x)
        py = float(msg.pose.pose.position.y)
        linear = float(msg.twist.twist.linear.x)
        angular = float(msg.twist.twist.angular.z)
        self.odom_ok = (abs(px) < 0.25 and abs(py) < 0.25
                        and abs(linear) < 0.10 and abs(angular) < 0.15
                        and abs(yaw_from_quaternion(msg.pose.pose.orientation)) < 0.25)
        self.initial_odom_stamp = time.monotonic()

    def refresh_roi(self):
        """Set known garden ROI automatically ONCE per run, before robot drives.

        Use map->base_link at the initial pose to align the fixed physical
        garden bounds, never infer the garden from the ever-growing map bbox.
        """
        if self.polygons or self.msg is None:
            return
        if (not self.odom_ok or time.monotonic()-self.initial_odom_stamp > 2.0):
            self.last_roi_error = '初始 /odom 尚未确认位于(0,0)，请确认仅启动一套新 Gazebo'
            return
        try:
            t=self.tf_buffer.lookup_transform('map','base_link',rclpy.time.Time())
            p=t.transform.translation
            yaw=yaw_from_quaternion(t.transform.rotation)
            anchor=(float(p.x),float(p.y),float(yaw))
            if math.hypot(anchor[0],anchor[1]) > 0.60:
                self.last_roi_error = ('map→base_link 初始位置偏离(0,0)：(%.2f, %.2f)，拒绝沿用旧 TF' % anchor[:2])
                return
            spawn=(float(self.get_parameter('spawn_world_x').value),
                   float(self.get_parameter('spawn_world_y').value))
            bounds=tuple(float(self.get_parameter('garden_'+q).value)
                         for q in ('min_x','max_x','min_y','max_y'))
            self.polygons=[auto_garden_polygon(anchor,spawn,bounds)]
            self.auto_roi_anchor=anchor
            self.last_roi_error = ''
            data={'frame_id':'map','source':'lawn_garden.sdf fence interior',
                  'gazebo_spawn_world_xy':spawn,'map_robot_initial_pose':anchor,
                  'garden_world_bounds':bounds,'polygons':self.polygons}
            atomic_bytes(self.roi_path,json.dumps(data,ensure_ascii=False,indent=2).encode())
            self.get_logger().info('AUTO GARDEN ROI ready: world spawn=%s map robot=%s bounds=%s' %
                                   (spawn,anchor,bounds))
        except Exception as e:
            self.last_roi_error='等待启动后的 map->base_link TF: '+str(e)

    def on_map(self, msg):
        if len(msg.data) != msg.info.width * msg.info.height:
            return
        self.msg = msg
        self.last_map_time = time.monotonic()
        self.refresh_roi()
        self.update_metrics(is_new_map=True)

    def fresh(self):
        return (self.msg is not None and
                time.monotonic() - self.last_map_time <= float(self.get_parameter('max_map_age_s').value))

    def update_metrics(self, is_new_map=False):
        if not self.msg:
            self.metrics = {}
            return
        try:
            self.metrics = strict_progress(self.msg, self.polygons)
            if self.metrics['complete'] and self.fresh():
                if self.clean_since is None:
                    self.clean_since = time.monotonic()
                if is_new_map:
                    self.clean_updates += 1
            else:
                self.clean_since = None
                self.clean_updates = 0
        except Exception as e:
            self.metrics = {'error': str(e)}
            self.clean_since = None
            self.clean_updates = 0

    def save(self, final=False):
        if not self.fresh():
            return False, 'No fresh /map; not saving stale data'
        try:
            prefix = 'manual_100percent_final' if final else 'manual_latest'
            pgm, yaml_file = save_occupancy_map(self.msg, self.folder / prefix)
            if final:
                detail = {'completed_at': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
                          'definition': 'all cells inside fixed Gazebo garden fence ROI known; unknown == 0',
                          **self.metrics}
                atomic_bytes(self.folder / 'manual_100percent_final_metrics.json',
                             json.dumps(detail, ensure_ascii=False, indent=2).encode('utf-8'))
                self.final_saved = True
                self.get_logger().warning('ROI 100%% for >=10s and >=3 map updates: FINAL MAP SAVED to %s' % pgm)
            else:
                self.saves += 1
                self.last_save = time.monotonic()
                self.last_save_wall = time.strftime('%Y-%m-%d %H:%M:%S')
                self.last_save_error = ''
                if self.saves % 12 == 1:
                    self.get_logger().info('Autosaved %s (save #%d)' % (pgm, self.saves))
            return True, f'Saved: {pgm}, {yaml_file}'
        except Exception as e:
            self.last_save_error = str(e)
            self.get_logger().error('Save failed: %s' % e)
            return False, str(e)

    def status_dict(self):
        completed = (self.fresh() and self.metrics.get('complete', False) and
                     self.clean_since is not None and self.clean_updates >= 3 and
                     time.monotonic() - self.clean_since >= 10.0)
        return {'map_fresh': self.fresh(),
                'save_interval_s': float(self.get_parameter('save_interval_s').value),
                'saves': self.saves, 'final_saved': self.final_saved,
                'last_save_wall': self.last_save_wall, 'last_save_error': self.last_save_error,
                'next_save_s': max(0.0, float(self.get_parameter('save_interval_s').value) - (time.monotonic() - self.last_save)) if self.last_save else 0.0,
                'completion_confirmed': bool(completed),
                'roi_file': str(self.roi_path),
                'roi_source': 'fixed_garden_auto',
                'auto_roi_anchor': self.auto_roi_anchor,
                'map_file': str(self.folder / 'manual_latest.yaml'),
                'error': self.last_roi_error, **self.metrics}

    def tick(self):
        self.refresh_roi()
        if self.fresh():
            self.update_metrics(is_new_map=False)
            if time.monotonic() - self.last_save >= max(5.0, float(self.get_parameter('save_interval_s').value)):
                self.save()
            if self.status_dict()['completion_confirmed'] and not self.final_saved:
                self.save(final=True)
        payload = String()
        payload.data = json.dumps(self.status_dict(), ensure_ascii=False)
        self.state_pub.publish(payload)

    def srv_save_now(self, request, response):
        del request
        response.success, response.message = self.save()
        return response

    def srv_status(self, request, response):
        del request
        response.success = self.fresh()
        response.message = json.dumps(self.status_dict(), ensure_ascii=False)
        return response


def main():
    rclpy.init()
    node = ManualMapSaverV2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.fresh():
            node.save()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
