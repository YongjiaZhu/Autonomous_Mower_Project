"""415X ROS2 manual-only SLAM dashboard. Arrow keys, A/P speed, ROI coverage."""
import fcntl
import json
import math
import os
from pathlib import Path
import time
import tkinter as tk
from tkinter import messagebox

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener
from PIL import Image, ImageTk

from .core import color_map, grid_to_world, world_to_grid, read_roi, write_roi, strict_progress
from .safety import allowed_translation, allowed_rotation

LOCK = '/tmp/mower_415x_manual_stage_driver.lock'  # identical to previous V2.3 lock


class ManualNode(Node):
    def __init__(self):
        super().__init__('mower_manual_mapping_panel')
        self.declare_parameter('max_command_mps', 0.35)
        self.declare_parameter('max_turn_rps', 0.50)
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_nav_status, 10)
        self.create_subscription(String, '/exploration/progress', self.on_explorer, 10)
        self.create_subscription(String, '/manual_mapping/progress', self.on_progress, map_qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.map_msg = None
        self.map_revision = 0
        self.map_received = 0.0
        self.scan = None
        self.scan_received = 0.0
        self.status = {}
        self.nav_active = False
        self.explorer = 'UNKNOWN'
        self.speed_setting = 0.10
        self.armed = False
        self.last_cmd_reason = ''

    def on_map(self, msg):
        if msg.info.width > 0 and msg.info.height > 0 and len(msg.data) == msg.info.width * msg.info.height:
            self.map_msg = msg
            self.map_received = time.monotonic()
            self.map_revision += 1

    def on_scan(self, msg):
        self.scan = msg
        self.scan_received = time.monotonic()

    def on_nav_status(self, msg):
        self.nav_active = any(s.status in (GoalStatus.STATUS_ACCEPTED,
                              GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
                              for s in msg.status_list)

    def on_explorer(self, msg):
        try:
            self.explorer = json.loads(msg.data).get('state', 'UNKNOWN')
        except Exception:
            pass

    def on_progress(self, msg):
        try:
            self.status = json.loads(msg.data)
        except ValueError:
            pass

    def adjust_speed(self, delta):
        self.speed_setting = max(0.0, min(5.0, round(self.speed_setting + delta, 2)))

    def brake(self):
        self.vel_pub.publish(Twist())

    def command(self, direction):
        msg = Twist()
        reason = ''
        if not self.armed or not direction:
            reason = '未解锁或未按方向键'
        elif self.nav_active or self.explorer == 'EXPLORING':
            reason = '检测到自动导航任务，先停止自动探索'
        elif self.count_publishers('/cmd_vel') > 1:
            reason = '检测到多个 /cmd_vel 发布者，请先关闭旧驾驶/Nav2'
        elif self.map_msg is None or time.monotonic() - self.map_received > 10:
            reason = '地图数据中断，禁止移动'
        elif self.scan is None or time.monotonic() - self.scan_received > 1.5:
            reason = '激光雷达数据中断，禁止移动'
        elif self.speed_setting == 0:
            reason = '速度设置为 0'
        else:
            limit = float(self.get_parameter('max_command_mps').value)
            speed = min(self.speed_setting, limit)
            turn = float(self.get_parameter('max_turn_rps').value)
            if direction == 'Up':
                msg.linear.x = speed
                ok, reason = allowed_translation(self.scan, True, speed)
            elif direction == 'Down':
                msg.linear.x = -min(speed, limit * 0.65)
                ok, reason = allowed_translation(self.scan, False, abs(msg.linear.x))
            elif direction == 'Left':
                msg.angular.z = turn
                ok, reason = allowed_rotation(self.scan)
            elif direction == 'Right':
                msg.angular.z = -turn
                ok, reason = allowed_rotation(self.scan)
            else:
                ok = False
                reason = '未知方向'
            if not ok:
                msg = Twist()
        if reason:
            msg = Twist()
        self.last_cmd_reason = reason
        self.vel_pub.publish(msg)
        return msg, reason

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            return float(t.transform.translation.x), float(t.transform.translation.y)
        except Exception:
            return None


class Panel:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.folder = Path.home() / 'robot_projects/mower_415x_humble_ws/maps/manual_mapping'
        self.folder.mkdir(parents=True, exist_ok=True)
        self.roi_file = self.folder / 'roi.json'
        try:
            self.polygons = read_roi(self.roi_file)
        except Exception:
            self.polygons = []
        self.drawing = []
        self.draw_mode = False
        self.arrow_down = None
        self.image_revision = -1
        self.map_image = None
        self.map_transform = None
        self.closed = False
        self.last_screen_tick = 0.0
        self.done_notified = False

        root.title('415X 纯手动 SLAM 建图 | 方向键 + A/P 调速 | 5秒自动保存')
        root.geometry('1190x760')
        root.minsize(1030, 650)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.configure(bg='#f6f7fb')
        lhs = tk.Frame(root, bg='#f6f7fb')
        lhs.pack(side='left', fill='both', expand=True, padx=10, pady=10)
        top = tk.Label(lhs, text='实时 /map：灰=未知  白=空闲  黑=障碍  绿线=探索统计范围',
                       anchor='w', bg='#f6f7fb', font=('Arial', 11, 'bold'))
        top.pack(fill='x', pady=4)
        self.canvas = tk.Canvas(lhs, width=720, height=640, bg='#c7c7c7', highlightthickness=1,
                                highlightbackground='#999')
        self.canvas.pack(fill='both', expand=True)
        self.canvas.bind('<Button-1>', self.add_vertex)
        rhs = tk.Frame(root, bg='white', width=380)
        rhs.pack(side='right', fill='y', padx=(0, 10), pady=10)
        rhs.pack_propagate(False)
        tk.Label(rhs, text='手动探索 · 实时建图', font=('Arial', 16, 'bold'), bg='white').pack(pady=(14, 6))
        self.speed_label = tk.Label(rhs, text='', font=('Arial', 12, 'bold'), bg='white')
        self.speed_label.pack(pady=(2, 5))
        tk.Label(rhs, text='A 加速 +0.1 m/s ｜ P 减速 −0.1 m/s', bg='white').pack()
        tk.Label(rhs, text='设定 0–5 m/s；当前底盘安全下发上限默认 0.35 m/s',
                 bg='white', fg='#8f4c22', wraplength=340, justify='center').pack(pady=5)
        speedrow = tk.Frame(rhs, bg='white')
        speedrow.pack(pady=3)
        tk.Button(speedrow, text='A 加速', width=11, command=lambda: self.speed(+0.1)).pack(side='left', padx=5)
        tk.Button(speedrow, text='P 减速', width=11, command=lambda: self.speed(-0.1)).pack(side='left', padx=5)
        tk.Label(rhs, text='方向键 ↑ 前进  ↓ 后退  ← 左转  → 右转', bg='white').pack(pady=(10, 3))
        self.arm = tk.BooleanVar(value=False)
        tk.Checkbutton(rhs, text='我已停止自动探索，允许方向键驾驶', variable=self.arm,
                       command=self.toggle_arm, bg='white', font=('Arial', 10, 'bold'),
                       wraplength=340).pack()
        tk.Button(rhs, text='■ 立即停车（空格 / 松开方向键）', bg='#efb3ae',
                  command=self.brake).pack(fill='x', padx=22, pady=(4, 6))
        self.drive_msg = tk.Label(rhs, text='未解锁', bg='white', fg='#a1432b',
                                  wraplength=340, justify='center')
        self.drive_msg.pack(pady=5)
        tk.Label(rhs, text='庭院范围 ROI（必须自己圈定后才有有效探索率）',
                 font=('Arial', 10, 'bold'), bg='white').pack(pady=(12, 3))
        buttons = tk.Frame(rhs, bg='white')
        buttons.pack(pady=2)
        tk.Button(buttons, text='① 新增多边形', command=self.begin_polygon).grid(row=0, column=0, padx=3, pady=3)
        tk.Button(buttons, text='② 完成当前区域', command=self.finish_polygon).grid(row=0, column=1, padx=3, pady=3)
        tk.Button(buttons, text='③ 保存统计范围', command=self.save_polygons).grid(row=1, column=0, padx=3, pady=3)
        tk.Button(buttons, text='清空并重画', command=self.clear_polygons).grid(row=1, column=1, padx=3, pady=3)
        tk.Label(rhs, text='依次点击地图绘制庭院/草坪范围；可新增多个区域。\n未知障碍背后也计入未知；地图超界不允许判定100%。',
                 bg='white', fg='#555', justify='center', wraplength=340).pack(pady=(2, 8))
        self.progress_label = tk.Label(rhs, text='探索率：请先圈定 ROI', bg='white',
                                       font=('Arial', 16, 'bold'), fg='#226b42')
        self.progress_label.pack()
        self.progress_bar = tk.Canvas(rhs, width=310, height=15, bg='#e3e7ee', highlightthickness=0)
        self.progress_bar.pack(pady=4)
        self.progress_details = tk.Label(rhs, text='', bg='white', wraplength=345,
                                          justify='left', font=('Arial', 10))
        self.progress_details.pack(pady=5)
        self.save_label = tk.Label(rhs, text='等待地图保存器 /manual_mapping/progress',
                                   bg='white', fg='#2e5065', wraplength=340, justify='center')
        self.save_label.pack(pady=6)
        tk.Label(rhs, text='Q 退出面板 ｜ RViz2 另开并加载 my_conf26.rviz',
                 bg='white', fg='#555').pack(side='bottom', pady=12)
        self.root.bind_all('<KeyPress>', self.on_key_press)
        self.root.bind_all('<KeyRelease>', self.on_key_release)
        self.root.bind('<FocusOut>', self.on_focus_lost)
        self.update_speed_label()
        root.after(80, self.update)

    def speed(self, delta):
        self.node.adjust_speed(delta)
        self.update_speed_label()

    def update_speed_label(self):
        cap = float(self.node.get_parameter('max_command_mps').value)
        self.speed_label.config(text=f'设置 {self.node.speed_setting:.1f} m/s ｜ 实际上限 {min(self.node.speed_setting, cap):.2f} m/s')

    def toggle_arm(self):
        self.node.armed = self.arm.get()
        self.brake()

    def brake(self):
        self.arrow_down = None
        self.node.brake()

    def on_key_press(self, event):
        key = event.keysym
        if key in ('Up', 'Down', 'Left', 'Right'):
            self.arrow_down = key
        elif key.lower() == 'a':
            if not getattr(self, '_speed_key_held_a', False):
                self.speed(+0.1)
            self._speed_key_held_a = True
        elif key.lower() == 'p':
            if not getattr(self, '_speed_key_held_p', False):
                self.speed(-0.1)
            self._speed_key_held_p = True
        elif key in ('space', 'Escape'):
            self.brake()
        elif key.lower() == 'q':
            self.close()

    def on_key_release(self, event):
        key = event.keysym
        if key == self.arrow_down:
            self.brake()
        if key.lower() == 'a':
            self._speed_key_held_a = False
        elif key.lower() == 'p':
            self._speed_key_held_p = False

    def on_focus_lost(self, event):
        # Ignore focus changes entirely inside the same toplevel Tk window.
        if event.widget is self.root:
            self.brake()

    def begin_polygon(self):
        if self.node.map_msg is None:
            messagebox.showwarning('需要地图', '请先等待 /map 显示')
            return
        self.brake()
        self.draw_mode = True
        self.drawing = []
        self.drive_msg.config(text='ROI 绘制中：点击地图添加顶点，至少三个点', fg='#24689b')

    def add_vertex(self, event):
        if not self.draw_mode or not self.map_transform or self.node.map_msg is None:
            return
        ox, oy, scale, width, height = self.map_transform
        px, py = (event.x-ox)/scale, (event.y-oy)/scale
        if not (0 <= px < width and 0 <= py < height):
            return
        gx, gy = px, height - 1 - py
        self.drawing.append(list(grid_to_world(self.node.map_msg, gx, gy)))
        self.render()

    def finish_polygon(self):
        if len(self.drawing) < 3:
            messagebox.showwarning('至少三个顶点', '请先点击地图至少三个点')
            return
        self.polygons.append(self.drawing)
        self.drawing = []
        self.draw_mode = False
        self.render()

    def save_polygons(self):
        if self.draw_mode and self.drawing:
            messagebox.showwarning('未完成', '请先点击「完成当前区域」')
            return
        if not self.polygons:
            messagebox.showwarning('无探索区域', '请先圈定庭院范围')
            return
        try:
            write_roi(self.roi_file, self.polygons)
        except Exception as e:
            messagebox.showerror('保存 ROI 失败', str(e))
            return
        self.done_notified = False
        messagebox.showinfo('探索区域已固定', f'已保存：{self.roi_file}\n100%仅在这些区域内未知栅格为0时成立。')

    def clear_polygons(self):
        if not messagebox.askyesno('清空探索范围', '清空 ROI 吗？这样会撤销当前进度定义，但不会删除地图。'):
            return
        self.polygons = []
        self.drawing = []
        self.draw_mode = False
        if self.roi_file.exists():
            self.roi_file.unlink()
        self.done_notified = False
        self.render()

    def render(self):
        self.canvas.delete('all')
        msg = self.node.map_msg
        if msg is None:
            self.canvas.create_text(350, 200, text='等待 ROS2 /map ...', font=('Arial', 16))
            return
        width, height = int(msg.info.width), int(msg.info.height)
        cw, ch = max(10, self.canvas.winfo_width()), max(10, self.canvas.winfo_height())
        scale = min((cw-20)/width, (ch-20)/height)
        if scale <= 0:
            return
        off_x = (cw-width*scale)/2
        off_y = (ch-height*scale)/2
        # Do not rebuild large image on every key press if ROS map hasn't changed.
        if self.image_revision != self.node.map_revision or not self.map_image or getattr(self, '_img_size', None) != (int(width*scale), int(height*scale)):
            array = color_map(msg)
            image = Image.fromarray(array, 'L').convert('RGB')
            self.map_image = ImageTk.PhotoImage(image.resize((max(1,int(width*scale)), max(1,int(height*scale))), Image.Resampling.NEAREST))
            self._img_size = (int(width*scale), int(height*scale))
            self.image_revision = self.node.map_revision
        self.canvas.create_image(off_x, off_y, anchor='nw', image=self.map_image)
        self.map_transform = (off_x, off_y, scale, width, height)
        for poly, col in [(p, '#00a66c') for p in self.polygons] + ([(self.drawing, '#f2a51e')] if self.drawing else []):
            points = []
            for x, y in poly:
                gx, gy = world_to_grid(msg, x, y)
                points.extend([off_x+gx*scale, off_y+(height-1-gy)*scale])
            if len(points) >= 4:
                self.canvas.create_line(*(points + points[:2] if len(points) >= 6 else points),
                                        fill=col, width=3)
            for i in range(0, len(points), 2):
                self.canvas.create_oval(points[i]-3, points[i+1]-3, points[i]+3, points[i+1]+3,
                                        fill=col, outline=col)
        pose = self.node.robot_pose()
        if pose:
            gx, gy = world_to_grid(msg, *pose)
            x = off_x + gx*scale
            y = off_y + (height-1-gy)*scale
            self.canvas.create_oval(x-7, y-7, x+7, y+7, fill='#ff3131', outline='white', width=2)
            self.canvas.create_text(x+10, y-12, anchor='w', text='robot', fill='#e02626')

    def refresh_status(self):
        status = self.node.status
        fresh = status.get('map_fresh', False)
        if status.get('roi_ready') and fresh:
            unknown = status.get('unknown_cells', 0)
            progress = status.get('progress_percent', 0.0)
            # Never print 100.00 due solely to decimal rounding while unknown>0.
            pct = 100.0 if unknown == 0 else math.floor(progress*100)/100
            self.progress_label.config(text=f'探索率 {pct:.2f}%', fg='#17844e')
            cw = int(self.progress_bar.cget('width'))
            self.progress_bar.delete('all')
            self.progress_bar.create_rectangle(0, 0, cw*pct/100, 15, fill='#36a378', outline='')
            self.progress_details.config(text=(
                f"统计区域：{status.get('polygon_count',0)} 块  / {status.get('roi_area_m2',0)} m²\n"
                f"已知：{status.get('known_cells',0)} 格；未知：{unknown} 格\n"
                f"未知面积：{status.get('unknown_m2',0)} m²；分辨率见地图信息"))
            if status.get('completion_confirmed') and status.get('final_saved') and not self.done_notified:
                self.done_notified = True
                self.brake()
                self.arm.set(False)
                self.node.armed = False
                messagebox.showinfo('ROI 100% / 最终地图已保存',
                                    '你圈定的全部 ROI 内未知栅格数为0，已自动保存最终地图。\n'
                                    '请仍检查障碍物重影及SLAM定位质量。')
        else:
            text = '请先绘制并保存 ROI' if not status.get('polygon_count') else (
                'ROI 超出当前地图边界，100% 不可判定' if status.get('roi_outside_map') else '正在等待新地图/地图数据中断')
            self.progress_label.config(text='探索率：未判定', fg='#a65127')
            self.progress_bar.delete('all')
            self.progress_details.config(text=text)
        self.save_label.config(text=('5秒地图快照：%s  | 次数 %s\n最终地图：%s' % (
            '运行中' if fresh else '等待新 /map', status.get('saves', 0),
            '已保存' if status.get('final_saved') else '未完成')))

    def update(self):
        if self.closed:
            return
        try:
            for _ in range(4):
                rclpy.spin_once(self.node, timeout_sec=0)
            msg, reason = self.node.command(self.arrow_down)
            self.drive_msg.config(text=('【安全拦截】' + reason) if reason and self.arrow_down else
                                  ('正在驾驶' if self.arrow_down and not reason else '已停车'),
                                  fg='#ba3636' if reason and self.arrow_down else '#286d45')
            self.update_speed_label()
            now = time.monotonic()
            if now - self.last_screen_tick >= 0.7:
                self.render()
                self.refresh_status()
                self.last_screen_tick = now
        except Exception as e:
            self.brake()
            self.drive_msg.config(text='控制异常，已停车：' + str(e), fg='red')
        self.root.after(70, self.update)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.brake()
        self.node.armed = False
        self.root.destroy()


def main():
    fd = os.open(LOCK, os.O_RDWR | os.O_CREAT, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise SystemExit('旧版手动驾驶仍在运行：先退出它，不能同时启动两个控制器。')
    node = None
    try:
        rclpy.init()
        node = ManualNode()
        root = tk.Tk()
        Panel(root, node)
        root.mainloop()
    finally:
        if node:
            for _ in range(5):
                node.brake()
                time.sleep(0.06)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        os.close(fd)
        print('已停车并退出手动建图面板。')


if __name__ == '__main__':
    main()
