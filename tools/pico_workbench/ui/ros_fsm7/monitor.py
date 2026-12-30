"""Independent ROS 2 observer. No serial connection or command publisher."""
from collections import deque
from datetime import datetime
import json
import os
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import scrolledtext, ttk

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import lab_style as lab

from robot14_model import ROS_REAL, ROS_SIM

SOURCES = {
    'Robot14  ·  实机': ROS_REAL,
    'Robot14  ·  模拟': ROS_SIM,
}
TOPICS = {
    'command': (String, 'ROS 控制 → 桥'),
    'joint_command': (String, 'MIT 整组 → 桥'),
    'joint_status': (String, '桥 → MIT 整组'),
    'local_command': (String, '调试 → MCU'),
    'faults': (String, '故障事件'),
    'status': (String, '桥 → 控制端'),
    'joint_states': (JointState, '桥 → 关节反馈'),
}


def decode(key, msg):
    if key == 'joint_states':
        return dict(stamp=[msg.header.stamp.sec, msg.header.stamp.nanosec],
                    name=list(msg.name), position=list(msg.position),
                    velocity=list(msg.velocity), effort=list(msg.effort))
    try:
        data = json.loads(msg.data)
        if isinstance(data, dict):
            data.pop('session', None)
            return data
    except (ValueError, RecursionError):
        pass
    return {'error': '无法解析 JSON 对象'}


class Monitor:
    def __init__(self, root, node, prefix):
        self.root, self.node = root, node
        self.subs = []
        self.paused = False
        self.closed = False
        root.title('PICO  ·  ROS 2 通信窗口')
        root.geometry('1000x670')
        root.minsize(820, 515)
        root.protocol('WM_DELETE_WINDOW', self.close)
        lab.header(root, 'ROS 2 通信窗口', f"仅订阅   /   Domain {os.getenv('ROS_DOMAIN_ID', '0')}")
        body = ttk.Frame(root, style='Lab.TFrame', padding=(18,14))
        body.pack(fill='both', expand=True)
        line = ttk.Frame(body, style='Lab.TFrame')
        line.pack(fill='x')
        self.source = ttk.Combobox(line, values=list(SOURCES), state='readonly', width=18)
        self.source.current(list(SOURCES.values()).index(prefix))
        self.source.pack(side='left')
        self.source.bind('<<ComboboxSelected>>', self.switch)
        self.link = ttk.Label(line, style='Heading.Lab.TLabel')
        self.link.pack(side='left', padx=12)
        ttk.Button(line, text='清空统计', style='Lab.TButton', command=self.clear).pack(side='right')
        self.freeze = ttk.Button(line, text='暂停显示', style='Lead.Lab.TButton', command=self.pause)
        self.freeze.pack(side='right', padx=6)
        cols = ('话题', '方向', '发布端', '订阅端', '已收消息', '频率 Hz', '距上次 ms')
        self.table = ttk.Treeview(body, columns=cols, show='headings', height=len(TOPICS),
                                  selectmode='browse', style='Lab.Treeview')
        for key, width in zip(cols, (230,120,68,68,84,85,94)):
            self.table.heading(key, text=key)
            self.table.column(key, width=width, anchor='w' if key == '话题' else 'center')
        self.table.pack(fill='x', pady=12)
        self.table.bind('<<TreeviewSelect>>', lambda _: self.show_detail())
        self.summary = ttk.Label(body, style='Info.Lab.TLabel', wraplength=760)
        self.summary.pack(fill='x')
        self.notice = tk.StringVar()
        tk.Label(body, textvariable=self.notice, anchor='w', justify='left',
                 wraplength=770, fg='#ad321a', bg=lab.BG, font=(lab.FONT,-14,'bold')).pack(fill='x')
        ttk.Label(body, text='选中话题查看最新消息    ·    订阅端含本窗口    ·    暂停期间继续接收，故障提示保持更新',
                  style='Meta.Lab.TLabel').pack(anchor='w', pady=(12,5))
        self.text = scrolledtext.ScrolledText(body, height=10, width=65, wrap='word', state='disabled')
        lab.terminal(self.text)
        self.text.pack(fill='both', expand=True)
        self.switch()
        self.draw()

    def clear(self):
        self.counts = dict.fromkeys(TOPICS, 0)
        self.times = {key: deque(maxlen=250) for key in TOPICS}
        self.latest = {}
        self.snapshot = {}
        self.displayed = None
        self.notice.set('')
        self.next_graph = 0
        self.paused = False
        self.freeze.configure(text='暂停显示')
        self.render()

    def switch(self, event=None):
        for sub in self.subs:
            self.node.destroy_subscription(sub)
        self.subs.clear()
        self.prefix = SOURCES[self.source.get()]
        self.table.delete(*self.table.get_children())
        for key, (kind, _) in TOPICS.items():
            self.table.insert('', 'end', iid=key)
            qos = 50
            if key == 'faults':
                from rclpy.qos import QoSProfile, DurabilityPolicy
                qos = QoSProfile(depth=20,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            sub = self.node.create_subscription(kind, self.prefix+'/'+key,
                                                lambda msg, k=key: self.receive(k, msg), qos)
            self.subs.append(sub)
        self.table.selection_set('status')
        self.clear()

    def receive(self, key, msg):
        self.times[key].append(time.monotonic())
        self.counts[key] += 1
        self.latest[key] = (datetime.now().strftime('%H:%M:%S.%f')[:-3], decode(key, msg))
        if key == 'faults':
            record = self.latest[key][1]
            self.notice.set('故障事件  ·  '+str(record.get('summary',''))[:240] if record.get('active') else '')

    def pause(self):
        self.paused = not self.paused
        self.freeze.configure(text='继续显示' if self.paused else '暂停显示')
        if not self.paused:
            self.render()

    def show_detail(self):
        selection = self.table.selection()
        if not selection:
            return
        key = selection[0]
        item = self.snapshot.get(key)
        if self.displayed == (key, item):
            return
        self.displayed = (key, item)
        y = self.text.yview()[0]
        self.text.configure(state='normal')
        self.text.delete('1.0', 'end')
        if item:
            stamp, data = item
            self.text.insert('end', f'{stamp}   {self.prefix}/{key}\n')
            self.text.insert('end', json.dumps(data, ensure_ascii=False, indent=2)[:32000])
        else:
            self.text.insert('end', '等待该话题的消息…')
        self.text.yview_moveto(y)
        self.text.configure(state='disabled')

    def render(self):
        now = time.monotonic()
        if now >= self.next_graph:
            self.graph = {}
            for key in TOPICS:
                topic = self.prefix+'/'+key
                self.graph[key] = self.node.count_publishers(topic), self.node.count_subscribers(topic)
            self.next_graph = now+1
        for key, (_, direction) in TOPICS.items():
            stamps = self.times[key]
            recent = [t for t in stamps if now-t <= 2]
            rate = (len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 and recent[-1]>recent[0] else 0
            age = str(round((now-stamps[-1])*1000)) if stamps else '—'
            self.table.item(key, values=(self.prefix+'/'+key, direction, *self.graph[key],
                                         self.counts[key], f'{rate:.1f}', age))
        stamps = self.times['status']
        online = bool(stamps and now-stamps[-1]<.6)
        self.link.configure(text='状态流在线' if online else '状态流中断' if stamps else '等待状态流',
                            foreground='#087962' if online else '#995512')
        hint = '等待所选联调程序发布状态。请核对实机或模拟，以及 ROS 域。'
        if online:
            data = self.latest['status'][1]
            fsm = data.get('fsm') or {}
            health = data.get('health') or {}
            try:
                buses = '  '.join(f'CAN{i} Bus-Off {b[2]}' for i,b in enumerate(health.get('can',[]),1) if i>1)
                mode = {'desktop':'普通调试共享','sim':'协议模拟', 'read':'实机只读', 'control':'实机控制'}.get(data.get('mode'),'未知')
                detail = (data.get('position_tracking') or {}).get('label', data.get('note', ''))
                hint = (f"{mode}   ·   {fsm.get('state','等待 MCU')}   ·   ACK {fsm.get('acks',0):04X} / "
                        f"{fsm.get('members',0):04X}   ·   串口坏帧 {data.get('bad',0)}   ·   {buses}\n"
                        + ('' if data.get('fault') else str(detail)[:90]))
            except (TypeError, IndexError, KeyError, ValueError, AttributeError):
                hint = '状态格式异常，请核对发布节点'
        record = self.latest.get('faults', (None, {}))[1]
        current = self.latest['status'][1].get('fault') if online else None
        if isinstance(current,dict):
            self.notice.set('当前诊断  ·  '+str(current.get('summary',''))[:240])
        elif record.get('active'):
            self.notice.set('最近事件  ·  '+str(record.get('time',''))[:19]+'  '+str(record.get('summary',''))[:240])
        else:
            self.notice.set('')
        self.summary.configure(text=hint)
        self.snapshot = self.latest.copy()
        self.show_detail()

    def draw(self):
        if not self.paused:
            self.render()
        self.timer = self.root.after(200, self.draw)

    def close(self):
        self.closed = True
        self.root.after_cancel(self.timer)


def main():
    rclpy.init(args=[])
    node = rclpy.create_node(f'pico_ros_monitor_{os.getpid()}')
    root = tk.Tk()
    try:
        monitor = Monitor(root, node, sys.argv[1] if len(sys.argv)>1 else ROS_REAL)
        while not monitor.closed and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.01)
            root.update()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        root.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
