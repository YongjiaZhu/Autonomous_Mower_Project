"""Mouse/keyboard guarded teleop GUI for two-stage Gazebo SLAM mapping.

This UI is a dead-man control: movement only while a drive button is held.
It does not replace Nav2 and cannot guarantee detection of low obstacles.
"""
import os
import tkinter as tk
from tkinter import messagebox

import rclpy
from mower_exploration.manual_drive import ManualDrive, claim_control


class TeleopWindow:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.key = ' '
        self.running = True
        self.last_message = ''
        self.root.title('415X 手动补图驾驶 | 加速 / 减速')
        self.root.geometry('470x470')
        self.root.minsize(410, 435)
        self.root.protocol('WM_DELETE_WINDOW', self.close)

        tk.Label(root, text='415X 手动驾驶 · SLAM持续建图', font=('Arial', 15, 'bold')).pack(pady=(12, 5))
        self.speed_label = tk.Label(root, text='', font=('Arial', 13))
        self.speed_label.pack()
        frame = tk.Frame(root)
        frame.pack(pady=7)
        tk.Button(frame, text='− 减速', font=('Arial', 12, 'bold'), width=12,
                  command=lambda: self.change_speed(-1)).pack(side='left', padx=8)
        tk.Button(frame, text='＋ 加速', font=('Arial', 12, 'bold'), width=12,
                  command=lambda: self.change_speed(+1)).pack(side='left', padx=8)

        board = tk.Frame(root)
        board.pack(pady=6)
        self._motion_button(board, 'W\n前进', 'w', 0, 1)
        self._motion_button(board, 'A\n左转', 'a', 1, 0)
        self._motion_button(board, 'S\n后退', 's', 1, 1)
        self._motion_button(board, 'D\n右转', 'd', 1, 2)
        stop = tk.Button(root, text='■ 立即停车（空格）', width=24, height=2,
                         bg='#ffb4a7', command=self.brake)
        stop.pack(pady=7)
        self.status_label = tk.Label(root, text='正在等待 /mapping/stage_status 与 /scan...',
                                     wraplength=440, font=('Arial', 10), fg='#a35c00')
        self.status_label.pack(pady=(8, 3))
        tk.Label(root, text='按住 WASD 或按住方向按钮才移动；松开立即停车。\nQ 退出。仅用于 Gazebo，持续观察花坛与通道。',
                 justify='center', font=('Arial', 9)).pack(pady=6)
        tk.Button(root, text='Q 退出手动驾驶', command=self.close).pack(pady=4)

        root.bind_all('<KeyPress>', self.key_press)
        root.bind_all('<KeyRelease>', self.key_release)
        root.bind('<FocusOut>', self.lost_focus)
        root.bind_all('<ButtonRelease-1>', self.mouse_release)
        self.refresh_speed()
        self.root.after(60, self.spin)

    def _motion_button(self, frame, label, key, row, column):
        button = tk.Button(frame, text=label, width=11, height=3, font=('Arial', 11))
        button.grid(row=row, column=column, padx=5, pady=4)
        button.bind('<ButtonPress-1>', lambda event, k=key: self.begin(k))
        button.bind('<ButtonRelease-1>', lambda event, k=key: self.end(k))

    def begin(self, key):
        self.key = key

    def end(self, key):
        if self.key == key:
            self.brake()

    def mouse_release(self, _event):
        # Also catch release outside the original button when Tk propagates it.
        if self.key != ' ':
            self.brake()

    def key_press(self, event):
        key = (event.char or '').lower()
        if key in ('w', 'a', 's', 'd'):
            self.begin(key)
        elif key in ('+', '='):
            # Ignore operating-system key repeats when a speed key is held.
            # A single click on the graphical speed button is always reliable.
            self.change_speed(+1)
        elif key in ('-', '_'):
            self.change_speed(-1)
        elif key in (' ', 'x'):
            self.brake()
        elif key == 'q':
            self.close()

    def key_release(self, event):
        key = (event.char or '').lower()
        if key in ('w', 'a', 's', 'd'):
            self.end(key)

    def lost_focus(self, _event):
        self.brake()

    def change_speed(self, direction):
        self.node.adjust_speed(direction)
        self.refresh_speed()

    def refresh_speed(self):
        self.speed_label.config(text='当前前进速度：%.2f m/s   （范围 0.08～0.20）' % self.node.forward_speed)

    def brake(self):
        self.key = ' '
        self.node.stop()

    def spin(self):
        if not self.running:
            return
        try:
            rclpy.spin_once(self.node, timeout_sec=0)
            twist, reason = self.node.command(self.key)
            self.node.vel_pub.publish(twist)
            if reason and self.key != ' ':
                status = '[安全拦截] ' + reason
            else:
                status = 'stage=%s；Frontier=%s；%s' % (
                    self.node.stage, self.node.explorer_state,
                    '按住方向键移动' if self.key == ' ' else '正在发送 %s 指令' % self.key.upper())
            if status != self.last_message:
                self.status_label.config(text=status, fg='#ab3232' if reason and self.key != ' ' else '#2a6531')
                self.last_message = status
        except Exception as error:
            self.brake()
            self.status_label.config(text='ROS2 控制异常：%s（已停车）' % error, fg='red')
            return
        self.root.after(60, self.spin)

    def close(self):
        if not self.running:
            return
        self.running = False
        self.brake()
        self.root.destroy()


def main():
    lock_fd = claim_control()
    node = None
    root = None
    try:
        rclpy.init()
        node = ManualDrive()
        node.stop()
        root = tk.Tk()
        TeleopWindow(root, node)
        root.mainloop()
    finally:
        if node is not None:
            for _ in range(5):
                node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        os.close(lock_fd)
        print('GUI手动驾驶已退出，已发送停车指令。')

if __name__ == '__main__':
    main()
