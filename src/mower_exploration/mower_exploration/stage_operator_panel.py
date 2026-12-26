"""Operator notification GUI; RViz is opened separately and manually."""
import json
import tkinter as tk
from tkinter import messagebox, ttk

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Bridge(Node):
    def __init__(self):
        super().__init__('mower_stage_operator_panel')
        self.data = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/mapping/stage_status', self.on_state, qos)
        self.next_stage_cli = self.create_client(Trigger, '/mapping/next_stage')
        self.save_cli = self.create_client(Trigger, '/mapping/save_now')

    def on_state(self, msg):
        try:
            self.data = json.loads(msg.data)
        except (ValueError, TypeError):
            pass


class OperatorPanel:
    def __init__(self, root, bridge):
        self.root, self.bridge = root, bridge
        root.title('415X | 半区建图实时进度与切换提醒')
        root.geometry('700x550+85+65')
        root.minsize(650, 505)
        self.current_code = None
        self.future = None
        self.future_kind = ''
        self.heading = tk.StringVar(value='第一阶段：等待系统就绪')
        self.notice = tk.StringVar(value='请保持 Gazebo、SLAM 运行，RViz 手动打开。')
        self.detail = tk.StringVar(value='当前状态未收到')
        self.progress_text = tk.StringVar(value='当前半区观测进度：等待 /map')
        self.rate_text = tk.StringVar(value='探索效率：-- m²/min')
        self.response = tk.StringVar(value='')
        tk.Label(root, text='415X 双阶段 SLAM 建图', font=('Sans', 19, 'bold')).pack(pady=(18, 8))
        tk.Label(root, textvariable=self.heading, font=('Sans', 15, 'bold'),
                 fg='#105b9e').pack(pady=(5, 8))
        tk.Label(root, textvariable=self.notice, wraplength=620, justify='center',
                 font=('Sans', 12)).pack(padx=15, pady=15)
        tk.Label(root, textvariable=self.progress_text, font=('Sans', 18, 'bold'),
                 fg='#117d51').pack(pady=(2, 4))
        self.progressbar = ttk.Progressbar(root, length=565, maximum=100, mode='determinate')
        self.progressbar.pack(pady=(1, 4))
        tk.Label(root, textvariable=self.rate_text, font=('Sans', 11)).pack(pady=3)
        tk.Label(root, textvariable=self.detail, wraplength=655,
                 font=('Sans', 10)).pack(pady=7)
        btnrow = tk.Frame(root)
        btnrow.pack(pady=12)
        self.switch_btn = tk.Button(btnrow, text='确认已检查左半区地图 → 存档并切到阶段2',
                                    command=self.switch_stage, padx=8, pady=8,
                                    state='disabled')
        self.switch_btn.pack(side='left', padx=6)
        tk.Button(btnrow, text='立即保存地图', command=self.save_now,
                  padx=8, pady=8).pack(side='left', padx=6)
        tk.Button(root, text='复制键盘驾驶命令', command=self.copy_drive,
                  padx=9, pady=6).pack(pady=6)
        tk.Label(root, text='手动驾驶：W 前进 / S 后退 / A 左转 / D 右转 / 空格停车 / Q 退出',
                 font=('Sans', 11)).pack(pady=6)
        tk.Label(root, textvariable=self.response, fg='#14753b',
                 font=('Sans', 10), wraplength=620).pack(pady=5)
        tk.Label(root, text='仅用于 Gazebo 仿真；STOPPED 可能是卡住，必须先人工审核地图。',
                 fg='#a44913', font=('Sans', 10)).pack(pady=6)
        root.after(250, self.refresh)

    def save_now(self):
        self.do_call('save', self.bridge.save_cli)

    def switch_stage(self):
        if not messagebox.askyesno('人工确认',
                '你已在 RViz 检查左半区边界和障碍物，确认可以结束第一阶段吗？\n'
                '注意 STOPPED 不代表地图已完成；切换后必须手动驾驶跨区，禁止瞬移。'):
            return
        self.do_call('switch', self.bridge.next_stage_cli)

    def do_call(self, kind, client):
        if self.future and not self.future.done():
            self.response.set('上一个请求还没有返回')
            return
        if not client.service_is_ready():
            self.response.set('服务尚未就绪；稍后再试')
            return
        self.future_kind = kind
        self.future = client.call_async(Trigger.Request())
        self.response.set('正在等待服务响应...')

    def copy_drive(self):
        command = 'cd ~/robot_projects/mower_415x_humble_ws && bash scripts/manual_drive_stage2.sh'
        self.root.clipboard_clear()
        self.root.clipboard_append(command)
        self.response.set('已复制。请在新的 Ubuntu 终端执行；不能在 RViz 中直接输入')

    def refresh(self):
        if not rclpy.ok():
            return
        rclpy.spin_once(self.bridge, timeout_sec=0.001)
        data = self.bridge.data
        if data:
            stage = data.get('stage', 1)
            code = data.get('code', 'WAITING')
            self.heading.set('第 %s 阶段  |  %s' % (stage, code))
            self.notice.set(str(data.get('notice', '')))
            percent = float(data.get('region_percent', 0.))
            target = float(data.get('target_percent', 85.))
            self.progressbar.configure(value=min(100., max(0., percent)))
            self.progress_text.set('第 %s 半区参考观测率：%.1f%%  / 目标 %.0f%%' % (
                stage, percent, target))
            self.rate_text.set('已观测 %.1f / %.1f m²  |  最近约 %.1f m²/min' % (
                float(data.get('region_known_m2', 0.)),
                float(data.get('region_area_m2', 0.)),
                float(data.get('region_rate_m2_min', 0.))))
            self.detail.set('探索状态 %s   |   /map 新鲜 %s   |   已保存 %s 次\n%s' % (
                data.get('explorer_state', 'WAITING'), data.get('map_fresh', False),
                data.get('saves', 0), data.get('event', '')))
            self.switch_btn.config(state='normal' if code == 'REVIEW_HALF1' else 'disabled')
            if code != self.current_code:
                self.current_code = code
                if code in ('REVIEW_HALF1', 'TRANSFER', 'REVIEW_HALF2', 'REGION_TARGET_REACHED'):
                    self.root.bell()
                    self.root.deiconify()
                    self.root.lift()
                    try:
                        self.root.attributes('-topmost', True)
                        self.root.after(4000, lambda: self.root.attributes('-topmost', False))
                    except tk.TclError:
                        pass
                    self.response.set('【需要人工操作】请检查 RViz 地图，再决定是否切换。')
        if self.future is not None and self.future.done():
            try:
                result = self.future.result()
                self.response.set(('成功：' if result.success else '未成功：') + result.message)
            except Exception as exc:
                self.response.set('请求失败：%s' % exc)
            self.future = None
        self.root.after(250, self.refresh)


def main():
    rclpy.init()
    bridge = Bridge()
    try:
        root = tk.Tk()
        OperatorPanel(root, bridge)
        root.mainloop()
    finally:
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
