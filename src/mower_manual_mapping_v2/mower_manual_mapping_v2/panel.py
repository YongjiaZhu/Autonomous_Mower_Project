"""Manual-only desktop dashboard. Tk callbacks keep controls separate from map rendering errors."""
import fcntl
import json
import math
import os
from pathlib import Path
import time
import tkinter as tk
from tkinter import messagebox, ttk

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener
from PIL import Image, ImageTk

from .core import color_map, grid_to_world, world_to_grid, read_roi, write_roi, yaw_from_quaternion
from .motion import SmoothDrive, MotionProfile

# Tk option Pillow 8 / Pillow 9 compatibility.
RESAMPLE_NEAREST = getattr(getattr(Image, 'Resampling', Image), 'NEAREST')
LOCK = '/tmp/mower_415x_manual_stage_driver.lock'  # keep compatibility with V2.3 / V1


class DriveNode(Node):
    def __init__(self):
        super().__init__('mower_manual_mapping_panel_v2')
        self.declare_parameter('max_command_mps', 2.2)  # simulator target cap; Gazebo plugin cap must match
        self.declare_parameter('max_turn_rps', 1.25)
        self.declare_parameter('max_accel_mps2', 1.8)
        self.declare_parameter('assumed_brake_mps2', 2.8)
        self.declare_parameter('angular_accel_rps2', 2.6)
        self.declare_parameter('angular_decel_rps2', 3.6)
        self.declare_parameter('lateral_accel_mps2', 1.1)
        self.declare_parameter('max_reverse_mps', 1.2)
        self.declare_parameter('default_speed_mps', 1.2)
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, '/manual_mapping_v2/progress', self.on_progress, map_qos)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_nav_status, 10)
        self.create_subscription(String, '/exploration/progress', self.on_explorer, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.map_msg = None
        self.map_time = 0.0
        self.map_revision = 0
        self.scan = None
        self.scan_time = 0.0
        self.odom_speed = None
        self.odom_time = 0.0
        self.status = {}
        self.nav_active = False
        self.explorer_active = False
        self.speed_setting = max(0.0, min(5.0, float(self.get_parameter('default_speed_mps').value)))
        self.smoother = SmoothDrive()
        self.armed = False
        self.last_reason = '未解锁'
        self.last_cmd = 0.0
        self.last_tick = time.monotonic()
        self.last_pub_graph_check = 0.0
        self.other_publishers = False
        self.output = Twist()
        self.save_client = self.create_client(Trigger, '/manual_mapping_v2/save_now')
        self.save_future = None
        self.save_result = ''

    def on_map(self, msg):
        if int(msg.info.width) > 0 and int(msg.info.height) > 0 and len(msg.data) == msg.info.width * msg.info.height:
            self.map_msg = msg
            self.map_time = time.monotonic()
            self.map_revision += 1

    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = time.monotonic()

    def on_odom(self, msg):
        self.odom_speed = float(msg.twist.twist.linear.x)
        self.odom_time = time.monotonic()

    def on_progress(self, msg):
        try:
            self.status = json.loads(msg.data)
        except (ValueError, TypeError):
            pass

    def on_nav_status(self, msg):
        self.nav_active = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                            GoalStatus.STATUS_CANCELING) for s in msg.status_list)

    def on_explorer(self, msg):
        try:
            self.explorer_active = json.loads(msg.data).get('state') == 'EXPLORING'
        except (ValueError, TypeError):
            pass

    def set_speed(self, speed):
        self.speed_setting = min(5.0, max(0.0, round(float(speed), 2)))

    def brake(self):
        self.last_cmd = 0.0
        self.smoother.emergency_stop()
        self.output = Twist()
        self.vel_pub.publish(Twist())

    def send_save(self):
        if self.save_client.service_is_ready():
            self.save_future = self.save_client.call_async(Trigger.Request())
            self.save_result = '正在保存……'
        else:
            self.save_result = '保存服务未就绪，请检查 saver 是否运行'

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            return (float(t.transform.translation.x), float(t.transform.translation.y),
                    yaw_from_quaternion(t.transform.rotation))
        except Exception:
            return None

    def tick_drive(self, active, forward, turn):
        """20 Hz smooth manual driving; no map/scan distance-dependent forced stop.

        Gate only on driver authorization, competing ROS publishers/Nav2,
        and human-held keys. Emergencies and focus loss use brake().
        """
        now = time.monotonic()
        dt = min(0.15,max(0.0,now-self.last_tick))
        self.last_tick=now
        if now-self.last_pub_graph_check>1.0:
            self.other_publishers=self.count_publishers('/cmd_vel')>1
            self.last_pub_graph_check=now
        reason=''
        if not self.armed:
            reason='未授权驾驶'
        elif self.nav_active or self.explorer_active:
            reason='存在 Nav2/Frontier 活动目标，禁止双控制器'
        elif self.other_publishers:
            reason='/cmd_vel 有另一发布者，停止争抢控制'
        if reason:
            self.brake()  # immediate halt only for explicit safety/failover conditions
            self.last_reason=reason
            return self.output,reason
        # No scan/map guards: the human owns proximity decisions in simulation.
        # No keys: glide to zero (not permanent forced-zero from proximity).
        profile=MotionProfile(
            max_forward=float(self.get_parameter('max_command_mps').value),
            max_reverse=float(self.get_parameter('max_reverse_mps').value),
            max_turn=float(self.get_parameter('max_turn_rps').value),
            accel=float(self.get_parameter('max_accel_mps2').value),
            decel=float(self.get_parameter('assumed_brake_mps2').value),
            angular_accel=float(self.get_parameter('angular_accel_rps2').value),
            angular_decel=float(self.get_parameter('angular_decel_rps2').value),
            lateral_accel=float(self.get_parameter('lateral_accel_mps2').value),
        )
        v,w=self.smoother.step(forward if active else 0,turn if active else 0,self.speed_setting,dt,profile)
        msg=Twist()
        msg.linear.x=v
        msg.angular.z=w
        self.last_cmd=v
        self.output=msg
        if active and forward!=0 and self.speed_setting==0:
            reason='目标速度为0；按 A 增速'
        elif not active and (abs(v)>0.005 or abs(w)>0.005):
            reason='松开按键：正在平滑减速'
        self.last_reason=reason
        self.vel_pub.publish(msg)
        return msg,reason


class Dashboard:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.folder = Path.home() / 'robot_projects/mower_415x_humble_ws/maps/manual_mapping_v2'
        self.folder.mkdir(parents=True, exist_ok=True)
        self.roi_file = self.folder/'auto_garden_roi.json'
        self.polygons = []  # supplied by saver auto garden ROI only
        self.drawing = []
        self.draw_mode = False
        self.held = set()
        self.pending_release = {}  # debounce Tk autorepeat key-release events
        self.mouse_held = set()
        self.img = None
        self.img_revision = -1
        self.img_size = None
        self.map_transform = None
        self.closed = False
        self.last_view = 0.0
        self.announced = False
        self.render_error = ''
        root.title('415X 手动高速建图 V2.3 | 原点(0,0) | 自动探索率 | 5秒保存')
        root.geometry('1290x805')
        root.minsize(1010, 680)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.configure(bg='#eef2f6')
        left = tk.Frame(root, bg='#eef2f6')
        left.pack(side='left', fill='both', expand=True, padx=12, pady=10)
        tk.Label(left, text='实时 SLAM 地图（灰：未知 ｜ 白：空闲 ｜ 黑：障碍 ｜ 绿线：自动庭院边界）',
                 bg='#eef2f6', font=('Arial', 11, 'bold')).pack(anchor='w', pady=4)
        self.canvas = tk.Canvas(left, bg='#cccccc', highlightbackground='#9aa3ac', highlightthickness=1)
        self.canvas.pack(fill='both', expand=True)
        # Read-only fixed garden ROI: no manual drawing required.
        right = tk.Frame(root, bg='white', width=385)
        right.pack(side='right', fill='y', padx=(0, 12), pady=10)
        right.pack_propagate(False)
        tk.Label(right, text='415X 高速手动建图 V2.3', bg='white', font=('Arial', 16, 'bold')).pack(pady=(12, 4))
        self.health = tk.Label(right, text='等待 ROS2 地图与雷达…', bg='white', fg='#576576', wraplength=350)
        self.health.pack(pady=2)
        self.focus_label = tk.Label(right, text='键盘焦点：等待', bg='white', fg='#435c75')
        self.focus_label.pack(pady=2)
        ttk.Separator(right, orient='horizontal').pack(fill='x', padx=14, pady=8)
        self.speed_label = tk.Label(right, text='设定 1.20 m/s', bg='white', font=('Arial', 13, 'bold'))
        self.speed_label.pack(pady=(0, 3))
        self.real_speed = tk.Label(right, text='下发 0.00 m/s ｜ 里程计 --', bg='white', font=('Arial', 10))
        self.real_speed.pack()
        tk.Label(right, text='A 加速 0.1 ｜ P 减速 0.1 ｜ 1–5 档 ｜ 雷达距离不强制限速', bg='white', font=('Arial', 9)).pack(pady=3)
        sr = tk.Frame(right, bg='white')
        sr.pack(pady=2)
        tk.Button(sr, text='A ＋加速', command=lambda: self.change_speed(0.1), width=12).pack(side='left', padx=4)
        tk.Button(sr, text='P −减速', command=lambda: self.change_speed(-0.1), width=12).pack(side='left', padx=4)
        self.arm = tk.BooleanVar(value=False)
        tk.Checkbutton(right, text='允许手动驾驶（确认已关闭自动导航）', bg='white',
                       variable=self.arm, command=self.on_arm, font=('Arial', 10, 'bold')).pack(pady=(7, 2))
        self.drive_status = tk.Label(right, text='未解锁，停车中', bg='#fff0ee', fg='#a63d36',
                                     height=2, wraplength=350, font=('Arial', 10, 'bold'))
        self.drive_status.pack(fill='x', padx=18, pady=3)
        pad = tk.Frame(right, bg='white')
        pad.pack(pady=3)
        self.make_drive_button(pad, '↑ 前进', 'Up', 0, 1)
        self.make_drive_button(pad, '← 左转', 'Left', 1, 0)
        self.make_drive_button(pad, '↓ 后退', 'Down', 1, 1)
        self.make_drive_button(pad, '→ 右转', 'Right', 1, 2)
        tk.Button(right, text='■ 空格 / 点击急停', bg='#e99d9d', command=self.brake,
                  font=('Arial', 11, 'bold')).pack(fill='x', padx=48, pady=(2, 4))
        ttk.Separator(right, orient='horizontal').pack(fill='x', padx=14, pady=7)
        self.progress_title = tk.Label(right, text='庭院探索率：自动计算中', bg='white',
                                       font=('Arial', 15, 'bold'), fg='#17643b')
        self.progress_title.pack()
        self.progress_bar = ttk.Progressbar(right, orient='horizontal', mode='determinate',
                                            maximum=100.0, length=310)
        self.progress_bar.pack(pady=4)
        self.progress_info = tk.Label(right, text='已自动使用 Gazebo 围栏内范围（约 24×20m）', bg='white', wraplength=350,
                                      justify='left', font=('Arial', 9))
        self.progress_info.pack(pady=(1, 3))
        self.position_info = tk.Label(right, text='位置：等待唯一 TF map → base_link',
                                      bg='white', fg='#345875', wraplength=350)
        self.position_info.pack(pady=(2,4))
        self.save_info = tk.Label(right, text='自动存图：等待启动…', bg='white', fg='#275d80',
                                  wraplength=350, justify='center', font=('Arial', 9))
        self.save_info.pack(pady=(7, 4))
        tk.Button(right, text='S 立即保存地图', command=self.save_now).pack(pady=2)
        tk.Label(right, text='100%：围栏内所有栅格已知且连续验证通过；遮挡导致的未知区不会虚报完成。',
                 bg='white', fg='#666', wraplength=340).pack(side='bottom', pady=(2, 8))
        tk.Label(right, text='ESC/空格急停 ｜ Q 退出 ｜ RViz2 手动使用 my_conf26.rviz',
                 bg='white', fg='#666', font=('Arial', 9)).pack(side='bottom', pady=2)
        root.bind_all('<KeyPress>', self.on_press)
        root.bind_all('<KeyRelease>', self.on_release)
        root.bind('<FocusOut>', self.on_focus_lost)
        root.after(250, root.focus_force)
        root.after(50, self.drive_tick)
        root.after(350, self.view_tick)

    def make_drive_button(self, parent, label, key, row, col):
        b = tk.Button(parent, text=label, width=10, font=('Arial', 10, 'bold'), relief='raised')
        b.grid(row=row, column=col, padx=3, pady=2)
        b.bind('<ButtonPress-1>', lambda e, k=key: self.mouse_start(k))
        b.bind('<ButtonRelease-1>', lambda e, k=key: self.mouse_end(k))
        b.bind('<Leave>', lambda e, k=key: self.mouse_end(k))
        return b

    def mouse_start(self, key):
        self.mouse_held.add(key)

    def mouse_end(self, key):
        self.mouse_held.discard(key)  # normal release triggers smooth deceleration

    def on_arm(self):
        self.node.armed = bool(self.arm.get())
        self.brake()
        self.root.focus_force()

    def brake(self):
        for handle in self.pending_release.values():
            try: self.root.after_cancel(handle)
            except Exception: pass
        self.pending_release.clear()
        self.held.clear()
        self.mouse_held.clear()
        self.node.brake()

    def change_speed(self, delta):
        self.node.set_speed(self.node.speed_setting+delta)
        self.root.focus_force()

    def on_press(self, event):
        key = event.keysym
        if key in ('Up', 'Down', 'Left', 'Right'):
            if key in self.pending_release:
                self.root.after_cancel(self.pending_release.pop(key))
            self.held.add(key)
        elif key.lower() == 'a':
            if not getattr(self, '_a_down', False):
                self.node.set_speed(self.node.speed_setting + 0.1)
            self._a_down = True
        elif key.lower() == 'p':
            if not getattr(self, '_p_down', False):
                self.node.set_speed(self.node.speed_setting - 0.1)
            self._p_down = True
        elif key in ('1', '2', '3', '4', '5'):
            if key not in getattr(self, '_digit_held', set()):
                self.node.set_speed(float(key))
            self._digit_held = getattr(self, '_digit_held', set()) | {key}
        elif key.lower() == 's':
            if not getattr(self, '_s_down', False):
                self.save_now()
            self._s_down = True
        elif key in ('space', 'Escape'):
            self.brake()
        elif key.lower() == 'q':
            self.close()

    def on_release(self, event):
        key=event.keysym
        if key in ('Up','Down','Left','Right'):
            if key in self.pending_release:
                self.root.after_cancel(self.pending_release.pop(key))
            # Windows/WSL Tk autorepeat briefly emits release+press every few ms.
            # Debounce releases; a real release stops target motion within ~80 ms.
            self.pending_release[key]=self.root.after(80,lambda k=key:self.finish_release(k))
        if key.lower() == 'a': self._a_down = False
        if key.lower() == 'p': self._p_down = False
        if key.lower() == 's': self._s_down = False
        if key in getattr(self, '_digit_held', set()): self._digit_held.discard(key)

    def finish_release(self,key):
        self.pending_release.pop(key,None)
        self.held.discard(key)

    def on_focus_lost(self, event):
        if event.widget is self.root:
            self.brake()

    def drive_tick(self):
        if self.closed: return
        # Even when PIL render throws, this independent timer continues working.
        try:
            for _ in range(4):
                rclpy.spin_once(self.node, timeout_sec=0)
            active_keys = self.held | self.mouse_held
            focus_ok = self.root.focus_displayof() is not None
            if not focus_ok and not self.mouse_held:
                self.brake()
                active_keys = set()
            forward = int('Up' in active_keys)-int('Down' in active_keys)
            turn = int('Left' in active_keys)-int('Right' in active_keys)
            msg, reason = self.node.tick_drive(bool(active_keys), forward, turn)
            if not self.node.armed:
                text = '停车：未勾选驾驶授权'
            elif not active_keys:
                text = '已停车：按住方向键，或鼠标按住方向按钮'
            elif reason:
                text = reason
            else:
                text = '高速手动驾驶：平滑加减速/转向；不启用雷达距离刹车'
            self.drive_status.config(text=text,
                fg='#a43930' if (reason or not self.node.armed) else '#17643b',
                bg='#fff0ee' if (reason or not self.node.armed) else '#e6f5ed')
            cap = float(self.node.get_parameter('max_command_mps').value)
            self.speed_label.config(text='设定 %.2f m/s  ｜ 下发上限 %.2f m/s' % (self.node.speed_setting, cap))
            odom = ('%.2f m/s' % self.node.odom_speed) if self.node.odom_speed is not None and time.monotonic()-self.node.odom_time < 2.0 else '--'
            self.real_speed.config(text='线速度指令 %.2f m/s ｜ 转向 %.2f rad/s ｜ 里程计 %s' % (msg.linear.x,msg.angular.z, odom))
            self.focus_label.config(text='键盘焦点：%s' % ('有效' if focus_ok else '无效（点击本窗口）'),
                                    fg='#17643b' if focus_ok else '#a43930')
            if self.node.save_future and self.node.save_future.done():
                try:
                    res = self.node.save_future.result()
                    self.node.save_result = '立即保存：成功' if res.success else ('保存失败：'+res.message)
                except Exception as e:
                    self.node.save_result = '保存失败：'+str(e)
                self.node.save_future = None
        except Exception as e:
            self.node.brake()
            self.drive_status.config(text='控制循环异常，已停车：'+str(e), fg='red')
        self.root.after(50, self.drive_tick)

    def begin_roi(self):
        if not self.node.map_msg:
            messagebox.showwarning('尚无地图', '请等待 /map 发布后再画 ROI')
            return
        self.brake()
        self.draw_mode = True
        self.drawing = []
        self.root.focus_force()

    def add_vertex(self, event):
        if not self.draw_mode or not self.map_transform or self.node.map_msg is None:
            return
        offx,offy,scale,w,h = self.map_transform
        gx=(event.x-offx)/scale
        gy=(event.y-offy)/scale
        if 0 <= gx < w and 0 <= gy < h:
            self.drawing.append(list(grid_to_world(self.node.map_msg, gx, h-1-gy)))
            self.render_map()
        self.root.focus_force()

    def finish_roi(self):
        if len(self.drawing) < 3:
            messagebox.showwarning('至少三个顶点', '请点击地图至少三个点定义一块区域')
            return
        self.polygons.append(self.drawing)
        self.drawing=[]
        self.draw_mode=False
        self.render_map()
        self.root.focus_force()

    def save_roi(self):
        if self.draw_mode or not self.polygons:
            messagebox.showwarning('ROI 未完成', '请先完成当前区域，至少3个顶点')
            return
        try:
            write_roi(self.roi_file, self.polygons)
            self.announced = False
            messagebox.showinfo('ROI 已保存', '现在只统计这几块区域。剩余未知格子为0才可能达到100%。')
        except Exception as e:
            messagebox.showerror('保存 ROI 失败', str(e))
        self.root.focus_force()

    def clear_roi(self):
        self.brake()
        if not messagebox.askyesno('重新定义 ROI','重新圈定将重置探索率计算范围，但不会删除地图，确定吗？'):
            return
        self.polygons=[]; self.drawing=[]; self.draw_mode=False
        if self.roi_file.is_file(): self.roi_file.unlink()
        self.announced=False
        self.render_map()
        self.root.focus_force()

    def save_now(self):
        self.node.send_save()
        self.root.focus_force()

    def render_map(self):
        self.canvas.delete('all')
        m = self.node.map_msg
        if m is None:
            self.canvas.create_text(300,210,text='等待 /map，请确认 SLAM 已启动',font=('Arial',15))
            return
        w,h = int(m.info.width),int(m.info.height)
        cw,ch = max(10,self.canvas.winfo_width()),max(10,self.canvas.winfo_height())
        scale = min((cw-16)/w,(ch-16)/h)
        if scale<=0: return
        offx=(cw-w*scale)/2; offy=(ch-h*scale)/2
        size=(max(1,int(w*scale)), max(1,int(h*scale)))
        if (self.img_revision != self.node.map_revision or self.img_size != size or self.img is None):
            gray=color_map(m)
            image=Image.fromarray(gray,'L').convert('RGB')
            self.img=ImageTk.PhotoImage(image.resize(size,RESAMPLE_NEAREST))
            self.img_revision=self.node.map_revision
            self.img_size=size
        self.canvas.create_image(offx, offy, image=self.img, anchor='nw')
        self.map_transform = offx,offy,scale,w,h
        for poly,col in [(p,'#03b367') for p in self.polygons]+([(self.drawing,'#f4aa1c')] if self.drawing else []):
            xy=[]
            for x,y in poly:
                gx,gy=world_to_grid(m,x,y)
                xy += [offx+gx*scale, offy+(h-1-gy)*scale]
            if len(xy)>=4:
                self.canvas.create_line(*(xy+xy[:2] if len(xy)>=6 else xy),fill=col,width=3)
        pose=self.node.pose()
        if pose:
            gx,gy=world_to_grid(m,pose[0],pose[1])
            px=offx+gx*scale; py=offy+(h-1-gy)*scale
            self.canvas.create_oval(px-6,py-6,px+6,py+6,fill='#ff3030',outline='white',width=2)
            self.canvas.create_text(px+8,py-10,text='机器人 map→base_link',fill='red',anchor='w')

    def refresh_progress(self):
        s = self.node.status
        m = self.node.map_msg
        if s.get('roi_source') == 'fixed_garden_auto' and s.get('roi_ready'):
            if not self.polygons and self.roi_file.exists():
                try: self.polygons = read_roi(self.roi_file)
                except Exception: pass
        if m is None:
            self.health.config(text='SLAM：等待 /map ｜ 雷达：'+('有数据' if self.node.scan else '等待 /scan'))
            self.progress_title.config(text='探索率：等待地图')
            return
        fresh = time.monotonic() - self.node.map_time < 15.0
        scan_good = self.node.scan is not None and time.monotonic()-self.node.scan_time < 1.5
        self.health.config(text='地图 %dx%d / %.2fm ｜ /map:%s ｜ /scan:%s' % (
            m.info.width, m.info.height, m.info.resolution,
            '正常' if fresh else '超时', '正常' if scan_good else '超时'))
        if s.get('roi_ready') and s.get('map_fresh'):
            n=int(s.get('unknown_cells',0)); pct=float(s.get('progress_percent',0))
            pct=100.0 if n==0 else math.floor(pct*100)/100
            self.progress_title.config(text='庭院探索率：%.2f%%' % pct)
            self.progress_bar['value']=pct
            self.progress_info.config(text=('庭院范围 %.2f m² ｜ 已知 %.2f m²\n未知 %d 格（%.2f m²）｜ 自动固定范围' % (
                s.get('roi_area_m2',0),s.get('known_m2',0),n,
                s.get('unknown_m2',0))))
        else:
            self.progress_title.config(text='庭院探索率：等待定位/地图')
            self.progress_bar['value']=0
            msg='庭院边界尚有区域位于当前 /map 外：仍计为未知' if s.get('roi_outside_map') else '等待固定庭院区域与 SLAM 初始位姿自动对齐…'
            self.progress_info.config(text=msg)
        pose=self.node.pose()
        self.position_info.config(text=('机器人（唯一 map→base_link）：x=%.2f, y=%.2f, yaw=%.0f°' % (pose[0],pose[1],math.degrees(pose[2]))) if pose else '位置：等待 map→base_link（禁止凭空画第二个机器人）')
        self.save_info.config(text='5秒保存：%s 次 ｜ 上次：%s ｜ 下次约 %.1fs\n%s' % (
            s.get('saves',0),s.get('last_save_wall','--'),s.get('next_save_s',0.0),
            self.node.save_result or ('最终图已保存' if s.get('final_saved') else ('保存异常：'+s.get('last_save_error','') if s.get('last_save_error') else '等待 ROI 100% 完成'))))
        if s.get('completion_confirmed') and s.get('final_saved') and not self.announced:
            self.announced=True
            self.progress_title.config(text='庭院探索率：100.00%｜最终地图已保存！')
            self.root.bell()

    def view_tick(self):
        if self.closed: return
        try:
            self.render_map()
            self.render_error=''
        except Exception as e:
            self.render_error=str(e)
            self.health.config(text='地图显示错误：'+self.render_error,fg='#b63328')
        # Progress display errors must not disable keyboard command loop.
        try:
            self.refresh_progress()
        except Exception as e:
            self.save_info.config(text='进度面板错误：'+str(e))
        self.root.after(650, self.view_tick)

    def close(self):
        if self.closed: return
        self.closed=True
        self.brake()
        self.node.armed=False
        # Q/window-close requests one more normal snapshot without stopping the SLAM saver.
        if self.node.save_client.service_is_ready():
            try:
                future=self.node.save_client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
            except Exception:
                pass
        self.root.destroy()


def main():
    fd=os.open(LOCK, os.O_RDWR|os.O_CREAT, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise SystemExit('已有手动驾驶面板占用控制锁，请关闭旧窗口后再启动（无需删除锁文件）。')
    node=None
    try:
        rclpy.init()
        node=DriveNode()
        root=tk.Tk()
        Dashboard(root,node)
        root.mainloop()
    finally:
        if node:
            for _ in range(5):
                node.brake()
                time.sleep(0.06)
            node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        os.close(fd)

if __name__ == '__main__':
    main()
