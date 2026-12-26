"""Map recorder independent of Nav2 / Frontier. Real occupancy map every 5 s."""
import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .core import read_roi, save_occupancy_map, strict_progress, atomic_bytes


class ManualMapSaver(Node):
    def __init__(self):
        super().__init__('mower_manual_map_saver')
        self.declare_parameter('save_dir', str(Path.home() / 'robot_projects/mower_415x_humble_ws/maps/manual_mapping'))
        self.declare_parameter('save_interval_s', 5.0)
        self.declare_parameter('max_map_age_s', 10.0)
        self.folder = Path(str(self.get_parameter('save_dir').value)).expanduser()
        self.folder.mkdir(parents=True, exist_ok=True)
        self.roi_path = self.folder / 'roi.json'
        self.polygons = []
        self.roi_mtime = None
        self.last_roi_error = ''
        self.msg = None
        self.last_map_time = 0.0
        self.last_save = 0.0
        self.saves = 0
        self.final_saved = False
        self.clean_since = None
        self.clean_updates = 0
        self.metrics = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.state_pub = self.create_publisher(String, '/manual_mapping/progress', qos)
        self.create_service(Trigger, '/manual_mapping/save_now', self.srv_save_now)
        self.create_service(Trigger, '/manual_mapping/status', self.srv_status)
        self.create_timer(1.0, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('Manual SLAM recorder running: 5 s autosave; 100% only when ROI has ZERO unknown cells.')

    def refresh_roi(self):
        try:
            stamp = self.roi_path.stat().st_mtime_ns if self.roi_path.exists() else None
            if stamp != self.roi_mtime:
                self.polygons = read_roi(self.roi_path)
                self.roi_mtime = stamp
                self.clean_updates = 0
                self.clean_since = None
                self.final_saved = False
                self.last_roi_error = ''
                self.get_logger().info('ROI updated: %d polygons' % len(self.polygons))
        except Exception as e:
            self.polygons = []
            self.last_roi_error = 'ROI file invalid: %s' % e
            self.get_logger().error(self.last_roi_error)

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
                          'definition': 'all cells inside explicitly drawn ROI known; unknown == 0',
                          **self.metrics}
                atomic_bytes(self.folder / 'manual_100percent_final_metrics.json',
                             json.dumps(detail, ensure_ascii=False, indent=2).encode('utf-8'))
                self.final_saved = True
                self.get_logger().warning('ROI 100%% for >=10s and >=3 map updates: FINAL MAP SAVED to %s' % pgm)
            else:
                self.saves += 1
                self.last_save = time.monotonic()
                if self.saves % 12 == 1:
                    self.get_logger().info('Autosaved %s (save #%d)' % (pgm, self.saves))
            return True, f'Saved: {pgm}, {yaml_file}'
        except Exception as e:
            self.get_logger().error('Save failed: %s' % e)
            return False, str(e)

    def status_dict(self):
        completed = (self.fresh() and self.metrics.get('complete', False) and
                     self.clean_since is not None and self.clean_updates >= 3 and
                     time.monotonic() - self.clean_since >= 10.0)
        return {'map_fresh': self.fresh(),
                'save_interval_s': float(self.get_parameter('save_interval_s').value),
                'saves': self.saves, 'final_saved': self.final_saved,
                'completion_confirmed': bool(completed),
                'roi_file': str(self.roi_path),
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
    node = ManualMapSaver()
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
