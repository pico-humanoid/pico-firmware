"""Robot14 panel transport. Only the bridge touches the serial device."""
import json
import queue
import threading
import time
from tkinter import ttk

import rclpy
from std_msgs.msg import String
from bridge import m
from robot14_tuning import Robot14Panel, LOGS
from ros_fsm7.launch import start_monitor


class RosWorker:
    def __init__(self, bridge, client, executor):
        self.bridge = bridge
        self.executor = executor
        self.events = queue.Queue()
        self.done = threading.Event()
        self.failure = None
        self.thread = threading.Thread(target=self.run, name='Robot14ROS')
        if bridge.mode == 'read':
            raise ValueError('只读桥不可挂接控制面板')
        self.pub = client.create_publisher(String,bridge.prefix+'/command',10)
        self.pending = None
        self.owned = False
        self.stream = None
        self.last_status = 0
        self.recorder = None
        self.requests = queue.Queue()
        client.create_subscription(String, bridge.prefix+'/status', self.status, 5)
        bridge.desktop = self

    def status(self, msg):
        if json.loads(msg.data).get('session') == self.bridge.session:
            self.last_status = time.monotonic()

    def accepted(self, op, stamp):
        # Correlate the original ns field without adding an owner to the wire.
        if op in ('enable','damping'):
            self.owned = stamp == self.pending
            self.pending = self.stream = None
        elif op == 'standby':
            self.release()

    def release(self):
        self.owned = False
        self.pending = self.stream = None

    def send(self, op, **fields):
        if self.done.is_set() or not rclpy.ok():
            return
        if op in ('stop','standby'):
            self.release()
        elif time.monotonic()-self.last_status > .25 or not self.pub.get_subscription_count():
            self.release()
            self.events.put(('message','ROS 2 反馈过期或话题未连接，已停止续约'))
            return
        stamp = time.time_ns()
        if op in ('enable','damping'):
            self.pending = stamp
        data = dict(op=op,session=self.bridge.session,ns=stamp,**fields)
        self.pub.publish(String(data=json.dumps(data)))

    def alive(self):
        if not self.owned:
            return
        active = self.bridge.active
        if not active:
            self.release()
        elif self.stream:
            self.send('target',**self.stream)
        elif not isinstance(active,tuple):
            self.send('hold')

    def submit(self, name, *args):
        b = self.bridge
        if name=='stop':
            self.send('stop')
        elif name=='mode' and args==(m.STANDBY,):
            self.send('standby')
        elif name=='select':
            return  # Table selection is local and sends no motor command.
        elif b.active and not self.owned:
            self.events.put(('message','外部 ROS 2 节点正在控制，请先返回待机'))
        elif name=='disable' and self.owned:
            self.send('standby')
        elif name=='apply' and self.owned and b.active in (args[0],('tracking',args[0])):
            mid, values = args
            try:
                m.ros_target(values,b.core.nodes[mid]['p'],mid,b.core.info['signature'],
                             b.core.profiles[mid]['mit_speed'])
            except (ValueError,OverflowError,KeyError,TypeError) as exc:
                self.send('standby')
                self.events.put(('message',str(exc)+'，已请求待机'))
                return
            self.stream = dict(id=mid,values=values)
            self.send('target',**self.stream)
        elif not b.active and not b.core.owns:
            if name=='kd':
                self.send('kd',milli=args[0])
            elif name=='mode' and args==(m.DAMPING,):
                self.send('damping')
            elif name=='enable' and args[1]==10:
                self.send('enable',id=args[0])
        else:
            self.events.put(('message','原协议仅支持单台 MIT，请核对使能状态'))

    def set_recording(self, enabled):
        self.requests.put(enabled)

    def feedback(self, now, raw, wires, events):
        for event in events:
            self.events.put(event)
        c = self.bridge.core
        if not self.requests.empty():
            if self.requests.get_nowait():
                info = dict(c.info, port=getattr(self.bridge.dev,'port','sim'),
                            host_nonce=c.nonce, protocol=1, source=self.bridge.prefix)
                self.recorder = m.SessionLog(LOGS, info, self.events)
                self.recorder.start()
            elif self.recorder:
                self.recorder.finished.set()
        if self.recorder and (raw or wires):
            self.recorder.append((now,raw,wires,[v for k,v in events if k=='node']))

    def run(self):
        try:
            while rclpy.ok() and not self.done.is_set():
                self.executor.spin_once(timeout_sec=.01)
        except Exception as exc:
            self.failure = exc
            self.events.put(('error',str(exc)))
        finally:
            self.done.set()
            try:
                self.bridge.shutdown_link()
            except Exception as exc:
                self.failure = exc
                self.events.put(('error',str(exc)))
            if self.recorder:
                self.recorder.finished.set()
                self.recorder.join()
            self.events.put(('closed','ROS 2 连接已关闭'))

    def close(self):
        self.done.set()


class UnifiedPanel(Robot14Panel):
    ros_mit_only = True

    def refresh(self):
        self.ports = []

    def __init__(self, bridge, client, executor):
        super().__init__(mask=bridge.mask)
        self.prefix = bridge.prefix
        label = '协议模拟 · 无实机输出' if bridge.mode=='sim' else '实机控制'
        self.window.title('PICO · Robot14 · ROS 2 '+label)
        bar = self.port.master
        for widget in bar.winfo_children():
            if isinstance(widget,ttk.Menubutton):
                widget.pack_forget()
        for widget in (self.port,self.refresh_button,self.connect_button,self.reset_button,
                       self.build_type,self.build_button,self.flash_button,self.edit_button):
            widget.pack_forget()
        ttk.Label(bar,text='ROS 2 · '+label+'   '+self.prefix).pack(side='left')
        self.enable_all_button.pack_forget()
        self.mode_buttons[m.DEBUG].pack_forget()
        self.disable_button.configure(text='返回待机')
        self.link_label = f"ROS 2 · 115200 bps · {getattr(bridge.dev,'port','Mock')}"
        self.ros_text.set(self.link_label)
        self.log_path.set('连接后可手动记录')
        self.status.set('等待 Robot14 握手和 ROS 2 反馈')
        self.worker = RosWorker(bridge,client,executor)

    def poll(self):
        super().poll()
        if self.closed or not self.worker:
            return
        group = self.worker.bridge.group
        if group.owner:
            text = '跟踪中' if group.tracking else '等待目标或使能确认'
            self.ros_text.set(f'{self.link_label} · 外部 MIT 协同 {len(self.ids)} 轴 · {text}')
        else:
            self.ros_text.set(self.link_label+' · 单台 MIT / 外部 joint_command')
        if self.worker.bridge.active or group.owner:
            self.enable_button.configure(state='disabled')
            self.mode_buttons[m.DAMPING].configure(state='disabled')
        if not self.worker.owned:
            self.apply_button.configure(state='disabled')
            self.disable_button.configure(state='disabled')

    def open_ros_monitor(self):
        start_monitor(self.window,self.prefix)

    def connect(self):
        self.log('请从主窗口启动新的 ROS 2 连接。')

    def run(self):
        self.worker.thread.start()
        try:
            self.window.mainloop()
        finally:
            self.worker.close()
            self.worker.thread.join()
        if self.worker.failure:
            raise self.worker.failure
