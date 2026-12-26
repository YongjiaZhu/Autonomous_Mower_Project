"""415X Frontier exploration: Nav2, live progress, timed and final map saves.

Simulation/research only. `auto_start` is disabled by default in the original
launch; the new fast_mapping launch explicitly enables it after prerequisites.
"""
import csv
import json
import math
import os
import time
import traceback

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from mower_exploration.frontiers import select_goals, to_grid
from mower_exploration.efficiency import goal_time_budget
from mower_exploration.map_export import known_metrics, save_map


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('mower_frontier_explorer')
        defaults = dict(
            clearance_m=.46, min_frontier_cells=8, goal_timeout_s=115.,
            max_goals=120, max_failures=9, max_duration_s=2400.,
            min_goal_distance_m=.85, gain_radius_m=3., gain_weight=.055,
            travel_weight=1.0, revisit_radius_m=1.15,
            no_frontier_wait_s=45., checkpoint_interval_s=180.,
            auto_start=False, auto_start_delay_s=8.,
            output_dir=os.path.expanduser('~/robot_projects/mower_415x_humble_ws/maps'),
            # Lawn garden is [-12,+12] x [-10,+10] in Gazebo; robot spawns at
            # Gazebo y=-5.8 so odom/map-frame approximate ROI is y=-4.2..15.8.
            # This assumption must be reviewed if robot spawn or map origin changes.
            roi_xmin=-12., roi_xmax=12., roi_ymin=-4.2, roi_ymax=15.8,
            candidate_coverage_percent=85.,
        )
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.map_msg = None
        self.auto_ready_since = None
        self.started_time = 0.
        self.last_checkpoint_time = 0.
        self.last_action_send = 0.
        self.goal_count = 0
        self.successes = 0
        self.failures = 0
        self.no_frontier_since = None
        self.failed_locations = []
        self.visited_locations = []
        self.last_target = None
        self.armed = False
        self.pending = False
        self.canceling = False
        self.nav_goal = None
        self.deadline = 0.
        self.phase = 'WAITING'
        self.last_event = 'Waiting for map / Nav2 / TF'
        self.last_progress = None
        self.manual_override = False
        self.saved_paths = []
        self.last_tf_xy = (0., 0.)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.pub_goal = self.create_publisher(PoseStamped, '/exploration/goal', 10)
        self.pub_status = self.create_publisher(String, '/exploration/status', 10)
        self.pub_progress = self.create_publisher(String, '/exploration/progress', 10)
        self.pub_marker = self.create_publisher(Marker, '/exploration/progress_marker', 10)
        self.create_service(Trigger, '/exploration/start', self.start)
        self.create_service(Trigger, '/exploration/stop', self.stop)
        self.create_timer(1.25, self.tick)
        self.create_timer(5., self.publish_progress)
        self.get_logger().info('Fast explorer ready: autostart=%s' %
                               self.get_parameter('auto_start').value)

    def param(self, name):
        return self.get_parameter(name).value

    def roi(self):
        return (self.param('roi_xmin'), self.param('roi_xmax'),
                self.param('roi_ymin'), self.param('roi_ymax'))

    def status(self, message):
        self.last_event = message
        msg = String()
        msg.data = message
        self.pub_status.publish(msg)
        self.get_logger().info(message)
        self.publish_progress()

    def on_map(self, msg):
        if msg.info.width and msg.info.height:
            self.map_msg = msg

    def ready_for_exploration(self):
        if self.map_msg is None or not self.nav_client.server_is_ready():
            return False
        try:
            self.tf_buffer.lookup_transform('map', 'base_link', Time())
            return True
        except TransformException:
            return False

    def arm(self):
        if self.armed:
            return False, 'Already exploring'
        if self.pending or self.nav_goal is not None:
            return False, 'Previous Nav2 goal has not finished canceling'
        if not self.ready_for_exploration():
            return False, 'Map, Nav2 or map->base_link TF not ready'
        self.manual_override = True
        self.armed = True
        self.pending = False
        self.goal_count = self.successes = self.failures = 0
        self.failed_locations.clear()
        self.visited_locations.clear()
        self.no_frontier_since = None
        self.started_time = self.last_checkpoint_time = time.monotonic()
        self.phase = 'EXPLORING'
        self.status('STARTED: information-gain frontier exploration')
        return True, 'Exploration armed; progress at /exploration/progress'

    def start(self, request, response):
        del request
        response.success, response.message = self.arm()
        return response

    def stop(self, request, response):
        del request
        self.manual_override = True
        if self.armed:
            self.finish('STOPPED BY OPERATOR', candidate=False)
        elif self.nav_goal is not None:
            self.canceling = True
            self.nav_goal.cancel_goal_async()
        response.success = True
        response.message = 'Exploration disarmed; saved latest snapshot if available'
        return response

    def save_snapshot(self, name):
        if self.map_msg is None:
            self.get_logger().warn('No /map data to save')
            return False
        try:
            prefix = os.path.join(os.path.expanduser(self.param('output_dir')), name)
            pgm, yaml = save_map(self.map_msg, prefix)
            self.saved_paths.append(yaml)
            self.get_logger().info('Saved occupancy map: %s + %s' % (pgm, yaml))
            return True
        except Exception as exc:
            self.get_logger().error('Map saving failed: %s' % exc)
            return False

    def finish(self, reason, candidate=False):
        if not self.armed:
            return
        self.armed = False
        self.manual_override = True
        self.phase = 'FINISHED' if candidate else 'STOPPED'
        if self.nav_goal is not None and not self.canceling:
            self.canceling = True
            self.nav_goal.cancel_goal_async()
        self.save_snapshot('garden_slam_auto_latest')
        self.save_snapshot('garden_slam_auto_candidate' if candidate else
                           'garden_slam_auto_partial')
        self.status(reason + ' — map snapshot saved (review quality before navigation)')

    def tick(self):
        now = time.monotonic()
        if not self.armed:
            if (self.param('auto_start') and not self.manual_override and
                    self.ready_for_exploration()):
                if self.auto_ready_since is None:
                    self.auto_ready_since = now
                elif now-self.auto_ready_since >= self.param('auto_start_delay_s'):
                    ok, why = self.arm()
                    if not ok:
                        self.get_logger().info('Autostart waiting: ' + why)
            return
        if now - self.last_checkpoint_time >= self.param('checkpoint_interval_s'):
            if self.save_snapshot('garden_slam_auto_latest'):
                self.last_checkpoint_time = now
                self.status('CHECKPOINT: maps/garden_slam_auto_latest.{pgm,yaml} updated')
            else:
                self.last_checkpoint_time = now  # avoid repeated log storms
        if now - self.started_time >= self.param('max_duration_s'):
            self.finish('TIME LIMIT: incomplete exploration', candidate=False)
            return
        if self.goal_count >= self.param('max_goals'):
            self.finish('GOAL LIMIT: inspect map coverage', candidate=False)
            return
        if self.failures >= self.param('max_failures'):
            self.finish('NAV FAILURES LIMIT: inspect Nav2/map', candidate=False)
            return
        if self.pending:
            if self.nav_goal is not None and not self.canceling and now > self.deadline:
                self.canceling = True
                self.status('GOAL TIMEOUT: cancel and blacklist candidate')
                self.nav_goal.cancel_goal_async()
            return
        if now - self.last_action_send < 1.25:
            return
        if not self.ready_for_exploration():
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            p = tf.transform.translation
            self.last_tf_xy = (p.x, p.y)
            info = self.map_msg.info
            grid = np.asarray(self.map_msg.data, dtype=np.int16).reshape(
                (info.height, info.width))
            q = info.origin.orientation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y),
                             1-2*(q.y*q.y + q.z*q.z))
            origin = (info.origin.position.x, info.origin.position.y, yaw)
            cell = to_grid(p.x, p.y, *origin, info.resolution,
                           info.width, info.height)
            if cell is None:
                self.status('WAIT: robot pose outside OccupancyGrid')
                return
            goals = select_goals(
                grid, info.resolution, cell, origin,
                min_frontier_cells=self.param('min_frontier_cells'),
                clearance_m=self.param('clearance_m'),
                min_goal_distance_m=self.param('min_goal_distance_m'),
                gain_radius_m=self.param('gain_radius_m'),
                gain_weight=self.param('gain_weight'),
                travel_weight=self.param('travel_weight'),
                revisit_radius_m=self.param('revisit_radius_m'),
                rejected_world=self.failed_locations,
                visited_world=self.visited_locations)
            if not goals:
                if self.no_frontier_since is None:
                    self.no_frontier_since = now
                    self.status('NO SAFE FRONTIER: waiting for another SLAM update')
                elif now - self.no_frontier_since >= self.param('no_frontier_wait_s'):
                    percentage = known_metrics(self.map_msg, self.roi())['roi_percent']
                    plausible = (percentage >= self.param('candidate_coverage_percent')
                                 and self.successes >= 3)
                    label = ('NO REACHABLE FRONTIERS: map candidate requires inspection'
                             if plausible else
                             'STALLED: no safe frontiers; map likely incomplete')
                    self.finish(label, candidate=plausible)
                return
            self.no_frontier_since = None
            score, gx, gy, cluster = goals[0]
            self.send_nav_goal(gx, gy, p.x, p.y, cluster, score)
        except Exception as exc:
            self.get_logger().error('Frontier error: %s\n%s' %
                                    (exc, traceback.format_exc()))
            self.finish('FRONTIER ERROR: exploration safely stopped', candidate=False)

    def send_nav_goal(self, gx, gy, rx, ry, cluster_size, score):
        self.pending = True
        self.canceling = False
        # Short nearby goals must not consume the entire long-distance timeout.
        distance = math.hypot(gx-rx, gy-ry)
        budget = goal_time_budget(distance, maximum=float(self.param('goal_timeout_s')))
        self.deadline = time.monotonic() + budget
        self.last_action_send = time.monotonic()
        self.last_target = (gx, gy)
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = 'map'
        target.pose.position.x, target.pose.position.y = gx, gy
        heading = math.atan2(gy-ry, gx-rx)
        target.pose.orientation.z = math.sin(heading/2)
        target.pose.orientation.w = math.cos(heading/2)
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = target
        self.pub_goal.publish(target)
        self.goal_count += 1
        self.status('Goal %d: x=%.2f y=%.2f frontier=%d score=%.2f timeout=%.0fs' %
                    (self.goal_count, gx, gy, cluster_size, score, budget))
        self.nav_client.send_goal_async(goal_msg).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        try:
            goal = future.result()
            if not goal.accepted:
                self.pending = False
                self.failures += 1
                self.failed_locations.append(self.last_target)
                self.status('Nav2 goal rejected; target blacklisted')
                return
            self.nav_goal = goal
            if not self.armed:
                self.canceling = True
                goal.cancel_goal_async()
            goal.get_result_async().add_done_callback(self.on_nav_result)
        except Exception as exc:
            self.pending = False
            self.nav_goal = None
            self.failures += 1
            self.status('Nav2 goal request error: %s' % exc)

    def on_nav_result(self, future):
        self.pending = False
        self.nav_goal = None
        canceled = self.canceling
        self.canceling = False
        try:
            result = future.result()
            if not self.armed:
                return
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                self.successes += 1
                self.visited_locations.append(self.last_target)
                self.status('Goal reached; searching next unknown boundary')
            else:
                self.failures += 1
                self.failed_locations.append(self.last_target)
                self.status('Navigation failed/canceled (%s); candidate blacklisted' %
                            result.status)
        except Exception as exc:
            self.failures += 1
            self.failed_locations.append(self.last_target)
            self.status('Nav2 result error: %s' % exc)

    def publish_progress(self):
        metrics = (known_metrics(self.map_msg, self.roi()) if self.map_msg else
                   dict(known_m2=0., roi_known_m2=0., roi_percent=0.))
        duration = time.monotonic()-self.started_time if self.started_time else 0.
        payload = dict(
            state=self.phase, elapsed_s=round(duration, 1),
            goals=self.goal_count, success=self.successes, failures=self.failures,
            roi_observed_percent=metrics['roi_percent'],
            roi_known_m2=metrics['roi_known_m2'],
            known_m2=metrics['known_m2'],
            target=list(self.last_target) if self.last_target else None,
            event=self.last_event, saved=self.saved_paths[-1] if self.saved_paths else '',
            coverage_note='Reference garden ROI observed fraction, not full-map quality proof')
        self.last_progress = payload
        s = String()
        s.data = json.dumps(payload, ensure_ascii=False)
        self.pub_progress.publish(s)
        self.append_progress_csv(payload)
        self.publish_marker(payload)
        self.get_logger().info('[PROGRESS] %s | reference %.1f%% | %d/%d goals | %ds | saved=%s' %
                               (self.phase, metrics['roi_percent'], self.successes,
                                self.goal_count, duration, bool(self.saved_paths)))

    def append_progress_csv(self, data):
        # Keep a lightweight time-series record for later evaluation and plots.
        if not self.started_time:
            return
        try:
            folder = os.path.expanduser(self.param('output_dir'))
            os.makedirs(folder, exist_ok=True)
            filename = os.path.join(folder, 'explore_progress.csv')
            fields = ('state', 'elapsed_s', 'roi_observed_percent',
                      'known_m2', 'roi_known_m2', 'goals', 'success', 'failures', 'event')
            fresh = not os.path.exists(filename) or os.path.getsize(filename) == 0
            with open(filename, 'a', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=fields)
                if fresh:
                    writer.writeheader()
                writer.writerow({key: data[key] for key in fields})
        except Exception as exc:
            self.get_logger().warn('Progress CSV write failed: %s' % exc)

    def publish_marker(self, data):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            self.last_tf_xy = (tf.transform.translation.x, tf.transform.translation.y)
        except TransformException:
            pass
        mark = Marker()
        mark.header.frame_id = 'map'
        mark.header.stamp = self.get_clock().now().to_msg()
        mark.ns = 'mower_progress'
        mark.id = 0
        mark.type = Marker.TEXT_VIEW_FACING
        mark.action = Marker.ADD
        mark.pose.position.x = self.last_tf_xy[0]
        mark.pose.position.y = self.last_tf_xy[1]
        mark.pose.position.z = .95
        mark.pose.orientation.w = 1.
        mark.scale.z = .55
        mark.color.a = 1.
        mark.color.r, mark.color.g, mark.color.b = (.1, .9, .25)
        mark.text = ('%s  ROI %.1f%% | Goals %d/%d | %ds' %
                     (data['state'], data['roi_observed_percent'],
                      data['success'], data['goals'], data['elapsed_s']))
        self.pub_marker.publish(mark)


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.armed:
            node.finish('SIGINT: partial map snapshot', candidate=False)
        if node.nav_goal is not None:
            node.nav_goal.cancel_goal_async()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
