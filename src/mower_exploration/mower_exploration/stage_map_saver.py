"""Continuously save one live SLAM map, and request operator approval at stage transitions.

The operator should drive through the real simulated passage. Do not teleport during
an active SLAM session. 'STOPPED' is NOT proof that a region was completely mapped.
"""
import json
import os
import time
from collections import deque

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from mower_exploration.map_export import save_map, known_metrics
from mower_exploration.efficiency import progress_level
from mower_exploration.operator_logic import stage_notice


class StageMapSaver(Node):
    def __init__(self):
        super().__init__('mower_stage_map_saver')
        self.declare_parameter('save_dir', os.path.expanduser(
            '~/robot_projects/mower_415x_humble_ws/maps/two_stage'))
        self.declare_parameter('save_interval_s', 60.0)
        # Map-frame stage rectangles are configurable. Defaults match the
        # V2 24x20m garden and initial robot pose (map y ~ world y+5.8).
        self.declare_parameter('stage1_roi', [-12.0, 12.0, -4.2, 5.8])
        self.declare_parameter('stage2_roi', [-12.0, 12.0, 5.8, 15.8])
        self.declare_parameter('stage_target_percent', 85.0)
        self.map_msg = None
        self.region_known_m2 = 0.0
        self.region_percent = 0.0
        self.region_area_m2 = 0.0
        self.region_rate_m2_min = 0.0
        self.last_progress_calculation = 0.0
        self.samples = deque(maxlen=32)
        self.last_map_wall = 0.0
        self.last_save_wall = 0.0
        self.stage = 1
        self.last_explorer_state = 'WAITING'
        self.last_explorer_event = ''
        self.second_started = False
        self.last_notice_code = None
        self.target_alerted = set()
        self.saves = 0
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_state = self.create_publisher(String, '/mapping/stage_status', state_qos)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(String, '/exploration/progress', self.on_progress, 10)
        self.create_service(Trigger, '/mapping/save_now', self.save_now)
        self.create_service(Trigger, '/mapping/next_stage', self.next_stage)
        self.create_service(Trigger, '/mapping/status', self.status)
        self.create_timer(2.0, self.tick)
        self.get_logger().info('STAGE 1: V2 Frontier + automatic map saving every 60 seconds')
        self.publish_stage()

    def on_map(self, msg):
        if msg.info.width and msg.info.height and len(msg.data) == msg.info.width * msg.info.height:
            self.map_msg = msg
            self.last_map_wall = time.monotonic()
            if self.last_map_wall - self.last_progress_calculation > 1.0:
                self.update_region_metrics()

    def region_roi(self):
        key = 'stage%d_roi' % self.stage
        roi = tuple(float(v) for v in self.get_parameter(key).value)
        if len(roi) != 4 or roi[1] <= roi[0] or roi[3] <= roi[2]:
            self.get_logger().error('Invalid %s; check map-frame ROI!' % key)
            return None
        return roi

    def update_region_metrics(self):
        if self.map_msg is None:
            return
        roi = self.region_roi()
        if roi is None:
            return
        values = known_metrics(self.map_msg, roi)
        now = time.monotonic()
        self.region_known_m2 = float(values['roi_known_m2'])
        self.region_percent = float(values['roi_percent'])
        self.region_area_m2 = (roi[1]-roi[0]) * (roi[3]-roi[2])
        self.samples.append((now, self.region_known_m2))
        while len(self.samples) > 2 and now-self.samples[0][0] > 35.0:
            self.samples.popleft()
        if len(self.samples) > 1:
            older_t, older_area = self.samples[0]
            elapsed = max(0.01, now-older_t)
            # Observed known area can shrink due to map revisions.
            self.region_rate_m2_min = max(0., (self.region_known_m2-older_area) * 60. / elapsed)
        self.last_progress_calculation = now

    def is_fresh(self):
        return self.map_msg is not None and time.monotonic() - self.last_map_wall < 20.0

    def save(self, name):
        if not self.is_fresh():
            self.get_logger().warning('Cannot save: /map missing or stale')
            return False
        folder = os.path.expanduser(str(self.get_parameter('save_dir').value))
        os.makedirs(folder, exist_ok=True)
        try:
            pgm_path, yaml_path = save_map(self.map_msg, os.path.join(folder, name))
        except Exception as exc:
            self.get_logger().error('Map save failed: %s' % exc)
            return False
        self.saves += 1
        self.get_logger().info('Saved: %s + %s' % (pgm_path, yaml_path))
        return True

    def save_pair(self, final=False):
        names = ['garden_both_latest', 'half%d_latest' % self.stage]
        if final:
            names.append('half%d_final' % self.stage)
        results = [self.save(name) for name in names]
        if any(results):
            self.last_save_wall = time.monotonic()
        return all(results)

    def publish_stage(self):
        code, tip = stage_notice(self.stage, self.last_explorer_state,
                                 self.second_started)
        target = float(self.get_parameter('stage_target_percent').value)
        threshold_reached = self.region_percent >= target
        level = progress_level(self.last_explorer_state, self.region_percent, target)
        if code == 'EXPLORING' and threshold_reached:
            code = 'REGION_TARGET_REACHED'
            tip = ('当前半区参考观测率已达到 %.1f%%；请检查 RViz 地图。'
                   '满意后停止探索再进行人工切换，不能仅凭百分比认定建图完成。' % target)
        msg = String()
        msg.data = json.dumps(dict(stage=self.stage, code=code, notice=tip,
                                   explorer_state=self.last_explorer_state,
                                   event=self.last_explorer_event,
                                   map_fresh=self.is_fresh(), saves=self.saves,
                                   region_percent=self.region_percent,
                                   region_known_m2=round(self.region_known_m2, 2),
                                   region_area_m2=round(self.region_area_m2, 2),
                                   region_rate_m2_min=round(self.region_rate_m2_min, 2),
                                   target_percent=target,
                                   target_reached=threshold_reached,
                                   progress_level=level,
                                   roi_note='地图坐标系内预设半区的已知栅格比例，仅为参考，非完成证明'),
                              ensure_ascii=False)
        self.pub_state.publish(msg)
        if code != self.last_notice_code:
            self.last_notice_code = code
            if code in ('REVIEW_HALF1', 'TRANSFER', 'REVIEW_HALF2', 'REGION_TARGET_REACHED'):
                self.get_logger().warning('\n' + '=' * 72 +
                    '\n【人工接管提示】%s\n注意：STOPPED 不等于半区已完整建图。\n' % tip +
                    '=' * 72)
            else:
                self.get_logger().info('STAGE %d: %s' % (self.stage, code))

    def on_progress(self, msg):
        try:
            data = json.loads(msg.data)
            state = data.get('state', 'WAITING')
            event = data.get('event', '')
        except (ValueError, TypeError):
            return
        previous = self.last_explorer_state
        self.last_explorer_state = state
        self.last_explorer_event = str(event)
        if self.stage == 2 and state == 'EXPLORING':
            self.second_started = True
        if state in ('STOPPED', 'FINISHED') and previous not in ('STOPPED', 'FINISHED'):
            self.save_pair(final=True)
            self.update_region_metrics()
        self.publish_stage()

    def tick(self):
        if self.is_fresh():
            self.update_region_metrics()
        interval = max(10.0, float(self.get_parameter('save_interval_s').value))
        if self.is_fresh() and time.monotonic() - self.last_save_wall >= interval:
            self.save_pair()
        self.publish_stage()

    def save_now(self, request, response):
        del request
        response.success = self.save_pair(final=True)
        response.message = ('Stage %d final snapshot saved' % self.stage
                            if response.success else 'No fresh /map')
        self.publish_stage()
        return response

    def next_stage(self, request, response):
        del request
        if self.stage != 1:
            response.success = False
            response.message = 'Already in stage 2'
        elif self.last_explorer_state not in ('STOPPED', 'FINISHED'):
            response.success = False
            response.message = 'First stop exploration, wait for STOPPED/FINISHED, then review RViz map'
        elif not self.save_pair(final=True):
            response.success = False
            response.message = 'Missing /map; keep SLAM running'
        else:
            self.stage = 2
            self.second_started = False
            self.samples.clear()
            self.region_rate_m2_min = 0.0
            self.update_region_metrics()
            self.last_save_wall = 0.0
            response.success = True
            response.message = ('Stage 1 saved; use bash scripts/manual_drive_stage2.sh '
                                'to DRIVE via passage, never teleport; restart exploration on arrival')
        self.publish_stage()
        return response

    def status(self, request, response):
        del request
        code, tip = stage_notice(self.stage, self.last_explorer_state,
                                 self.second_started)
        response.success = self.is_fresh()
        response.message = ('stage=%d, code=%s, region=%.1f%% / target=%.1f%%, explorer=%s, map_fresh=%s, saves=%d; %s'
                            % (self.stage, code, self.region_percent,
                               float(self.get_parameter('stage_target_percent').value),
                               self.last_explorer_state, self.is_fresh(), self.saves, tip))
        return response


def main():
    rclpy.init()
    node = StageMapSaver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_pair(final=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
