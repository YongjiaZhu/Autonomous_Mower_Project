"""Small live Tkinter dashboard for the simulated mower exploration.

Shows reference observed area, goals and map save path. This is optional;
RViz Map + Marker continue working when this window is disabled.
"""
import json
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class ProgressReceiver(Node):
    def __init__(self):
        super().__init__('mower_exploration_dashboard')
        self.data = None
        self.create_subscription(String, '/exploration/progress', self.on_progress, 10)
        self.start_cli = self.create_client(Trigger, '/exploration/start')
        self.stop_cli = self.create_client(Trigger, '/exploration/stop')

    def on_progress(self, msg):
        try:
            self.data = json.loads(msg.data)
        except (ValueError, TypeError):
            pass


class Dashboard:
    def __init__(self, root, node):
        self.root, self.node = root, node
        root.title('415X | SLAM 自主探索进度')
        root.geometry('470x415+60+60')
        root.minsize(440, 370)
        root.configure(bg='#15232f')
        self.state = tk.StringVar(value='等待 Gazebo / Nav2 / SLAM 就绪...')
        self.area = tk.StringVar(value='已观测区域：-- m²')
        self.counter = tk.StringVar(value='成功目标：0 / 尝试目标：0 / 失败：0')
        self.elapsed = tk.StringVar(value='运行时间：00:00')
        self.event = tk.StringVar(value='正在等待状态消息')
        self.saved = tk.StringVar(value='尚未保存地图')
        header = tk.Label(root, text='415X 自主探索 · SLAM 建图', fg='#f0f9ff',
                          bg='#15232f', font=('Sans', 17, 'bold'))
        header.pack(pady=(19, 6))
        tk.Label(root, textvariable=self.state, fg='#5bffc0', bg='#15232f',
                 font=('Sans', 12, 'bold')).pack(pady=6)
        self.percent = tk.Label(root, text='参考观测率：0.0%', fg='white',
                                bg='#15232f', font=('Sans', 22, 'bold'))
        self.percent.pack(pady=(12, 5))
        self.progress = ttk.Progressbar(root, maximum=100, length=385,
                                        mode='determinate')
        self.progress.pack(pady=5)
        for value in (self.area, self.counter, self.elapsed):
            tk.Label(root, textvariable=value, fg='#deeeff', bg='#15232f',
                     font=('Sans', 11)).pack(pady=4)
        tk.Label(root, textvariable=self.event, fg='#c8d9ed', bg='#15232f',
                 wraplength=410, font=('Sans', 10)).pack(pady=(10, 5))
        tk.Label(root, textvariable=self.saved, fg='#a3efbb', bg='#15232f',
                 wraplength=415, font=('Sans', 9)).pack(pady=5)
        bar = tk.Frame(root, bg='#15232f')
        bar.pack(pady=12)
        ttk.Button(bar, text='开始探索', command=self.start).pack(side='left', padx=10)
        ttk.Button(bar, text='停止并保存', command=self.stop).pack(side='left', padx=10)
        tk.Label(root, text='进度是庭院参考区域的已观测比例，并非建图质量验收结果',
                 fg='#98adc1', bg='#15232f', font=('Sans', 9)).pack(pady=5)
        root.after(200, self.update)

    def start(self):
        if self.node.start_cli.service_is_ready():
            self.node.start_cli.call_async(Trigger.Request())
        else:
            self.event.set('探索服务尚未就绪，请稍等')

    def stop(self):
        if self.node.stop_cli.service_is_ready():
            self.node.stop_cli.call_async(Trigger.Request())
        else:
            self.event.set('停止服务尚未就绪，请在终端执行 ros2 service call')

    def update(self):
        if not rclpy.ok():
            return
        rclpy.spin_once(self.node, timeout_sec=0.001)
        data = self.node.data
        if data:
            p = float(data.get('roi_observed_percent', 0.))
            self.percent.configure(text='参考观测率：%.1f%%' % p)
            self.progress.configure(value=p)
            self.state.set('状态：' + str(data.get('state', 'WAITING')))
            self.area.set('已观测地图：%.1f m² | 参考庭院：%.1f m²' %
                          (float(data.get('known_m2', 0.)),
                           float(data.get('roi_known_m2', 0.))))
            self.counter.set('成功 %s / 尝试 %s / 失败 %s' %
                             (data.get('success', 0), data.get('goals', 0),
                              data.get('failures', 0)))
            sec = int(data.get('elapsed_s', 0))
            self.elapsed.set('探索时间：%02d:%02d' % divmod(sec, 60))
            self.event.set(str(data.get('event', '')))
            saved = str(data.get('saved') or '')
            self.saved.set('地图已保存：' + saved.split('/')[-1] if saved else
                           '地图暂未保存；运行中每隔数分钟自动备份')
        self.root.after(250, self.update)


def main():
    rclpy.init()
    node = ProgressReceiver()
    root = tk.Tk()
    dashboard = Dashboard(root, node)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
