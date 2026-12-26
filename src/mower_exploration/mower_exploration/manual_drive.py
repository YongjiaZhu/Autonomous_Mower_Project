"""Guarded, keyboard-only teleoperation for Gazebo stage transition.

Drive requires stage=2, Frontier STOPPED, a fresh LaserScan, and no active Nav2
action goal. It is NOT certified collision prevention; Gazebo operator must watch.
"""
import json
import fcntl
import math
import os
import select
import sys
import termios
import time
import tty

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from mower_exploration.operator_logic import sector_min, step_forward_speed


class ManualDrive(Node):
    def __init__(self):
        super().__init__('mower_manual_drive')
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        stage_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/mapping/stage_status', self.on_stage, stage_qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_nav_status, stage_qos)
        self.stage = 0
        self.explorer_state = 'UNKNOWN'
        self.scan = None
        self.scan_time = 0.0
        self.nav_active = False
        self.current_key = ' '
        self.forward_speed = 0.10
        self.last_key_time = 0.0
        self.last_problem = ''

    def on_stage(self, msg):
        try:
            data = json.loads(msg.data)
            self.stage = int(data.get('stage', 0))
            self.explorer_state = str(data.get('explorer_state', 'UNKNOWN'))
        except (ValueError, TypeError):
            pass

    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = time.monotonic()

    def on_nav_status(self, msg):
        self.nav_active = any(s.status in (
            GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING) for s in msg.status_list)

    def command(self, key):
        msg = Twist()
        if key == 'w':
            msg.linear.x = self.forward_speed
        elif key == 's':
            msg.linear.x = -0.07
        elif key == 'a':
            msg.angular.z = 0.30
        elif key == 'd':
            msg.angular.z = -0.30
        reason = None
        if self.stage != 2 or self.explorer_state not in ('STOPPED', 'FINISHED'):
            reason = '先停止自动探索，并确认执行 /mapping/next_stage'
        elif self.nav_active:
            reason = 'Nav2 还有活动目标；等待导航取消完成'
        elif self.scan is None or time.monotonic() - self.scan_time > 1.5:
            reason = '激光雷达数据中断，禁止手动运动'
        elif msg.linear.x > 0:
            distance = sector_min(self.scan.ranges, self.scan.angle_min,
                self.scan.angle_increment, 0.0, math.radians(35), self.scan.range_min)
            if distance is None or distance < 0.75:
                reason = '前方障碍过近/未覆盖，不可前进'
        elif msg.linear.x < 0:
            distance = sector_min(self.scan.ranges, self.scan.angle_min,
                self.scan.angle_increment, math.pi, math.radians(30), self.scan.range_min)
            if distance is None or distance < 0.70:
                reason = '后方障碍过近/雷达无后方视野，不可倒车'
        elif msg.angular.z != 0:
            # A full circular robot-body clearance check is safer than blind spin.
            distances = [v for v in self.scan.ranges
                         if math.isfinite(v) and v > self.scan.range_min]
            if not distances or min(distances) < 0.55:
                reason = '周围障碍过近/缺少有效雷达点，不允许原地转向'
        if reason:
            msg = Twist()
        return msg, reason

    def adjust_speed(self, direction):
        self.forward_speed = step_forward_speed(self.forward_speed, direction)
        return self.forward_speed

    def stop(self):
        self.vel_pub.publish(Twist())


def claim_control():
    # Prevent two new teleop processes from competing for /cmd_vel.
    path = '/tmp/mower_415x_manual_stage_driver.lock'
    fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise SystemExit('已有另一个手动驾驶程序运行。请先按 Q 或关闭旧控制窗口。')
    return fd


def main():
    if not sys.stdin.isatty():
        raise SystemExit('Keyboard control requires an interactive Ubuntu terminal')
    lock_fd = claim_control()
    rclpy.init()
    node = ManualDrive()
    node.stop()  # open in stopped state
    fd = sys.stdin.fileno()
    old_attrs = termios.tcgetattr(fd)
    print('手动驾驶：W 前进 / S 后退 / A 左转 / D 右转 / 空格或X停车 / Q退出')
    print('加速：+ 或 =；减速：-；前进速度 0.08~0.20m/s，每次 0.02m/s；初始 0.10m/s')
    print('保持按键或连续点击；松开后约0.25秒自动停车。仅用于 Gazebo。')
    print('必须已切换 stage=2，Frontier 已停止。禁止 Gazebo 瞬移；保持 SLAM 工作。')
    try:
        tty.setcbreak(fd)
        last_report = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.04)
            if select.select([sys.stdin], [], [], 0)[0]:
                raw = os.read(fd, 1)
                key = raw.decode('ascii', errors='ignore').lower()
                if key == 'q' or key == '':
                    break
                if key in ('+', '='):
                    print('\n[速度] 前进速度 %.2f m/s' % node.adjust_speed(+1), flush=True)
                    continue
                if key == '-':
                    print('\n[速度] 前进速度 %.2f m/s' % node.adjust_speed(-1), flush=True)
                    continue
                if key in ('w', 'a', 's', 'd', 'x', ' '):
                    node.current_key = ' ' if key in ('x', ' ') else key
                    node.last_key_time = time.monotonic()
            if time.monotonic() - node.last_key_time > 0.25:
                node.current_key = ' '
            twist, reason = node.command(node.current_key)
            node.vel_pub.publish(twist)
            if reason and node.current_key != ' ' and time.monotonic() - last_report > 1.5:
                print('\n[安全拦截] ' + reason, flush=True)
                last_report = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            node.stop()
            time.sleep(0.05)
        termios.tcsetattr(fd, termios.TCSADRAIN, old_attrs)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        os.close(lock_fd)
        print('手动控制已退出，已发送停止命令。')

if __name__ == '__main__':
    main()
