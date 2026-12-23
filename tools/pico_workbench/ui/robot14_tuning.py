"""Robot14 overview and explicit MIT-impedance tuning; no automatic hardware actions."""
from collections import deque
import queue
import shutil
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog, scrolledtext

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent / 'vendor'))
from serial.tools.list_ports import comports

import platform_tools as tools
from robot14_model import (Worker, LEG_GROUPS, member_mask, topology, fresh, target, CAPS, DAMPING, FSM_FRESH,
                           MODE_LABELS, manual_allowed, mode_allowed)


LOGS = tools.ROOT / 'logs'
FIRMWARE = tools.ROOT / 'projects/pico-firmware-zjy/firmware/PICO_CAN'


def ports():
    return [{'device': p.device, 'name': p.description,
             'kind': 'board' if p.vid == 0x0483 else 'other'}
            for p in sorted(comports(), key=lambda p: p.device)]


class Robot14Panel:
    def __init__(self, parent=None, *, preset="Robot14-FSM14", on_build=None):
        from appearance import apply_theme
        self.window = tk.Toplevel(parent) if parent else tk.Tk()
        apply_theme(self.window)
        self.leg = preset if preset in LEG_GROUPS else None
        self.ids = LEG_GROUPS.get(preset, tuple(range(1, 15)))
        self.mask = member_mask(self.ids)
        self.group = {3: '三', 4: '四'}.get(len(self.ids), '')
        rs10 = '、'.join(str(i) for i in self.ids if topology(i)[1] == 'RS10P')
        self.window.title(f'PICO · 单腿{self.group}电机状态机' if self.leg else 'PICO · Robot14 整机可视化调参 · 预设只选择编译目标')
        width = min(1420, self.window.winfo_screenwidth() - 40)
        height = min(1110, self.window.winfo_screenheight() - 85)
        self.window.geometry(f"{width}x{height}")
        ttk.Style(self.window).configure("Robot14.TButton", width=0, padding=(8, 5))
        self.window.minsize(1120, 830)
        if parent:
            if not self.leg:
                self.window.transient(parent)
            self.window.grab_set()
        self.worker = None
        self.connected = False
        self.closing = False
        self.closed = False
        self.latched = False
        self.nodes = {}
        self.health = None
        self.health_received = 0
        self.fsm = self.requested_mode = None
        self.fsm_received = 0
        self.last_error = None
        self.fault_detail = None
        self.folder = None
        self.history = {i: deque(maxlen=800) for i in self.ids}
        self.events = queue.Queue()
        self.on_build = on_build
        self.build_job = None
        self.build_thread = None
        self.building = False
        self.resetting = False
        import lab_style as lab
        if self.leg:
            lab.header(self.window, f"单腿{self.group}电机 · 状态机与调参", f"实机  /  CAN2  ·  {preset}")
        else:
            lab.header(self.window, "Robot14 · 整机监视 / MIT 阻抗调参", "实机  /  7 · 14 电机")
        f = ttk.Frame(self.window, padding=(14, 6))
        f.pack(fill='both', expand=True)
        ttk.Label(f, text=f'CAN2　RS00 · 1、2　RS10P · {rs10}　｜　PA0 / CH5　B 先置 0 档自动接管，1 档使能{self.group}台阻尼，2 档调试预留' if self.leg else 'CAN2：RS00 1–3 / RS10P 4–7　 CAN3：RS00 8–10 / RS10P 11–14　'
                  'CAN1：BMS + 电源板（双设备共享总线）', style='Info.Lab.TLabel', wraplength=1060).pack(fill='x', pady=(0,3))
        bar = ttk.Frame(f)
        bar.pack(fill='x', pady=4)
        if self.leg:
            self.build_button = ttk.Button(bar, text='编译固件', command=self.build)
            self.flash_button = ttk.Button(bar, text='烧录固件', command=self.flash)
            self.build_button.pack(side='left')
            self.flash_button.pack(side='left', padx=6)
            if sys.platform.startswith('linux'):
                ros = ttk.Menubutton(bar, text='ROS 2 联调')
                menu = tk.Menu(ros, tearoff=False)
                for name, key in [('协议模拟', 'sim'), ('实机只读', 'read'), ('实机控制', 'control')]:
                    menu.add_command(label=name, command=lambda mode=key: self.launch_ros(mode))
                menu.add_separator()
                menu.add_command(label='ROS 2 通信窗口', command=self.open_ros_monitor)
                ros.configure(menu=menu)
                ros.pack(side='left', padx=(0, 5))
        self.port = ttk.Combobox(bar, state='readonly', width=15)
        self.port.pack(side='left', expand=True, fill='x')
        self.refresh_button = ttk.Button(bar, style="Robot14.TButton", text='刷新串口', command=self.refresh)
        self.refresh_button.pack(side='left', padx=6)
        self.connect_button = ttk.Button(bar, style="Robot14.TButton", text='只读连接', command=self.connect)
        self.connect_button.pack(side='left')
        self.disconnect_button = ttk.Button(bar, style="Robot14.TButton", text='断开', command=self.disconnect, state='disabled')
        self.disconnect_button.pack(side='left', padx=6)
        if not self.leg:
            self.build_button = ttk.Button(bar, style="Robot14.TButton", text='仅编译', command=self.build)
            self.build_button.pack(side='right')
        self.preset = ttk.Combobox(bar, state='readonly', width=15,
                                   values=(preset,) if self.leg else ('Robot14-FSM14', 'Robot14-FSM7', 'RcBench'))
        self.preset.set(preset)
        if not self.leg:
            self.preset.pack(side='right')
        self.reset_button = ttk.Button(bar, style="Robot14.TButton", text='复位并清锁存', command=self.reset_mcu)
        self.reset_button.pack(side='right', padx=6)
        self.ros_text = tk.StringVar(value='连接时自动发布 ROS 2 反馈')
        if self.leg == 'Robot14-FSM4' and sys.platform.startswith('linux'):
            line = ttk.Frame(f)
            line.pack(fill='x')
            ttk.Label(line,textvariable=self.ros_text,style='Meta.Lab.TLabel').pack(side='left')
            ttk.Button(line,text='ROS 2 通信窗口',command=self.open_ros_monitor).pack(side='right')
        self.status = tk.StringVar(value='先编译固件，再烧录固件。已烧录可直接连接。' if self.leg else '未连接；请先手动烧录本次 Robot14 固件。连接不使能、不复位、不烧录。')
        ttk.Label(f, textvariable=self.status, style='Heading.Lab.TLabel', wraplength=1060).pack(anchor='w', pady=5)
        bar = ttk.Frame(f)
        bar.pack(fill='x')
        ttk.Label(bar, text='整机模式').pack(side='left', padx=(0, 6))
        self.mode_buttons = {}
        for mode, label in MODE_LABELS.items():
            button = ttk.Button(bar, style="Robot14.TButton", text=label, state='disabled', command=lambda m=mode: self.switch_mode(m))
            button.pack(side='left', padx=2)
            self.mode_buttons[mode] = button
        self.fsm_text = tk.StringVar(value='等待板端状态')
        ttk.Label(bar, textvariable=self.fsm_text, wraplength=650).pack(side='left', padx=8)
        self.kd_milli = None
        self.kd_received = 0
        if self.leg:
            kd_bar = ttk.Frame(f)
            kd_bar.pack(fill='x', pady=(3, 0))
            ttk.Label(kd_bar, text=f'{self.group}台共用 Kd  ·  N·m/(rad/s)').pack(side='left')
            self.kd_slider = tk.Scale(kd_bar, orient='horizontal', from_=0, to=.80,
                                      resolution=.05, digits=3, showvalue=True, highlightthickness=0,
                                      bg='white', fg='#1c4578', troughcolor='#dbe8fa',
                                      activebackground='#275cce', relief='flat')
            self.kd_slider.set(.60)
            self.kd_slider.pack(side='left', fill='x', expand=True, padx=10)
            self.kd_apply = ttk.Button(kd_bar, text='应用 Kd', command=self.apply_kd, state='disabled')
            self.kd_apply.pack(side='left')
            self.kd_status = tk.StringVar(value='连接后读取板端 Kd')
            ttk.Label(kd_bar, textvariable=self.kd_status, width=43).pack(side='left', padx=8)
        columns = ('id', 'bus', 'model', 'phase', 'p', 'v', 't', 'temp', 'age', 'target', 'fault')
        ttk.Style(self.window).configure('Robot14.Treeview', rowheight=23, font=(lab.FONT,-14))
        table_frame = ttk.Frame(f)
        table_frame.pack(fill="x", pady=3)
        self.table = ttk.Treeview(table_frame, columns=columns, show='headings', height=len(self.ids), selectmode='browse', style='Robot14.Treeview')
        for key, label, width in zip(columns,
                ('ID', '总线', '型号', '状态', '位置 rad', '速度 rad/s', '转矩 Nm', '温度 °C',
                 '反馈/位置/速度龄 ms', '板端目标 p/v/τ/Kp/Kd', '故障/警告'),
                (36, 55, 65, 105, 80, 85, 80, 65, 140, 230, 100)):
            self.table.heading(key, text=label)
            self.table.column(key, width=width, minwidth=30, stretch=key in ('target', 'fault'))
        for tag, color in [('offline', '#8993a1'), ('idle', '#334660'), ('active', '#107246'), ('fault', '#b42318')]:
            self.table.tag_configure(tag, foreground=color)
        scroll = ttk.Scrollbar(table_frame, orient="vertical", command=self.table.yview)
        scroll.pack(side="right", fill="y")
        self.table.configure(yscrollcommand=scroll.set)
        self.table.pack(side="left", fill="x", expand=True)
        self.window.bind("<Configure>", self._fit_table, add="+")
        for i in self.ids:
            bus, model = topology(i)
            self.table.insert('', 'end', iid=str(i), values=(i, f'CAN{bus}', model, '未收到', *(['—']*7)), tags=('offline',))
        self.table.bind('<<TreeviewSelect>>', self.selected)
        control = ttk.LabelFrame(f, text='逐台操作 · 编辑不会发送；选择另一台也不会复制 / 应用目标', padding=8)
        control.pack(fill='x', pady=5)
        bar = ttk.Frame(control)
        bar.pack(fill='x')
        self.motor = tk.StringVar(value='1')
        self.motor_combo = ttk.Combobox(bar, textvariable=self.motor, values=[str(i) for i in self.ids],
                                      state='readonly', width=5)
        self.motor_combo.pack(side='left')
        self.motor_combo.bind('<<ComboboxSelected>>', self.selected)
        self.duration = tk.StringVar(value='10')
        ttk.Label(bar, text='逐台使能时长（1–60秒）').pack(side='left', padx=(10, 3))
        ttk.Spinbox(bar, from_=1, to=60, textvariable=self.duration, width=5).pack(side='left')
        self.operator = None
        if not self.leg:
            self.operator = tk.BooleanVar(value=False)
            ttk.Checkbutton(bar, text='已确认固定 / 支撑、空载与硬件急停；零力矩不保持重力负载',
                            variable=self.operator).pack(side='left', padx=10)
        fields = ttk.Frame(control)
        fields.pack(fill='x', pady=4)
        self.values = []
        for index, (label, bounds) in enumerate(zip(('p / rad（绝对）', 'v / rad/s', 'τ前馈 / Nm', 'Kp', 'Kd'), CAPS)):
            cell = ttk.Frame(fields)
            cell.grid(row=0, column=index, sticky='ew', padx=6)
            fields.columnconfigure(index, weight=1)
            var = tk.StringVar(value='0')
            self.values.append(var)
            ttk.Label(cell, text=label).pack(anchor='w')
            ttk.Entry(cell, textvariable=var, width=10).pack(side='left')
            # A scale edits only the draft; no trace/write callback sends a command.
            ttk.Scale(cell, from_=bounds[0], to=bounds[1],
                      command=lambda value, v=var: v.set(f'{float(value):.3f}')).pack(side='left', fill='x', expand=True)
        bar = ttk.Frame(control)
        bar.pack(fill='x')
        self.enable_button = ttk.Button(bar, style="Robot14.TButton", text='使能选中（零力矩）', command=self.enable, state='disabled')
        self.enable_button.pack(side='left')
        self.enable_all_button = ttk.Button(bar, style="Robot14.TButton", text='全部使能（零力矩）', command=self.enable_all,
                                            state='disabled')
        self.enable_all_button.pack(side='left', padx=6)
        self.apply_button = ttk.Button(bar, style="Robot14.TButton", text='应用到选中', command=self.apply, state='disabled')
        self.apply_button.pack(side='left', padx=6)
        ttk.Button(bar, style="Robot14.TButton", text='草稿清零', command=self.zero).pack(side='left')
        self.disable_button = ttk.Button(bar, style="Robot14.TButton", text='停止选中', command=self.disable, state='disabled')
        self.disable_button.pack(side='left', padx=6)
        self.stop_button = tk.Button(bar, text='全部锁存停机 · 需复位', bg='#b42318', fg='white',
                                     command=self.stop, state='disabled')
        self.stop_button.pack(side='right')
        tabs = ttk.Notebook(f)
        tabs.pack(fill='both', expand=True, pady=4)
        self.scope = tk.Canvas(tabs, bg='#fafcff', highlightthickness=0, height=200)
        tabs.add(self.scope, text='选中电机曲线（实线反馈 / 虚线板端目标）')
        health_tab = ttk.Frame(tabs, padding=8)
        tabs.add(health_tab, text='CAN / BMS / 电源板')
        self.health_text = tk.StringVar(value='等待板端健康状态；CAN1 电压仅显示有效字段，不作为自动电源互锁。')
        ttk.Label(health_tab, textvariable=self.health_text, justify='left', wraplength=1150).pack(anchor='nw')
        log_tab = ttk.Frame(tabs)
        tabs.add(log_tab, text='事件与记录')
        self.output = scrolledtext.ScrolledText(log_tab, height=6, state='disabled', font=('DejaVu Sans Mono', 9))
        self.output.pack(fill='both', expand=True)
        foot = ttk.Frame(f)
        foot.pack(fill='x',side='bottom',before=tabs)
        self.log_path = tk.StringVar(value='连接后自动保存 nodes.csv 与串口 / 命令记录。')
        ttk.Label(foot, textvariable=self.log_path, wraplength=850).pack(side='left')
        ttk.Button(foot, text='导出本次 CSV', command=self.export_csv).pack(side='right')
        lab.finish(f,lead=(self.connect_button,),stop=(self.stop_button,self.disable_button),logs=(self.output,))
        self.refresh()
        self.window.protocol('WM_DELETE_WINDOW', self.close)
        self.timer = self.window.after(40, self.poll)

    def _fit_table(self, event):
        if event.widget is self.window and not self.leg:
            # Keep all 14 rows reachable and reserve space for the live plot.
            rows = max(5, min(14, (event.height - 750) // 23))
            if rows != int(self.table["height"]):
                self.table.configure(height=rows)

    def refresh(self):
        self.ports = ports()
        old = self.port.get()
        self.port.set('')
        labels = [f"{p['device']} · {p['name']}" for p in self.ports]
        self.port.configure(values=labels)
        if labels:
            self.port.current(labels.index(old) if old in labels else next(
                (i for i, p in enumerate(self.ports) if p['kind']=='board'), 0))

    def busy(self):
        return bool(self.worker and self.worker.thread.is_alive())

    def log(self, text):
        self.output.configure(state='normal')
        self.output.insert('end', text+'\n')
        if int(self.output.index('end-1c').split('.')[0]) > 1000:
            self.output.delete('1.0', '200.0')
        self.output.see('end')
        self.output.configure(state='disabled')

    def open_ros_monitor(self):
        from ros_fsm3.launch import start_monitor
        source = 'sim' if self.ros_running() and self._ros_mode == 'sim' else 'fsm'
        start_monitor(self.window, f'/pico/{source}{len(self.ids)}')

    def ros_running(self):
        proc = getattr(self, '_ros_proc', None)
        return proc is not None and proc.poll() is None

    def launch_ros(self, mode):
        if self.ros_running() or self.busy() or self.building or self.resetting:
            self.log('请先断开现有连接，关闭 ROS 2 窗口或等待操作完成。')
            return
        script = Path(__file__).resolve().parent / 'ros_fsm3' / 'start.sh'
        args = ['bash', str(script), mode, '--group', str(len(self.ids))]
        if mode != 'sim':
            if not 0 <= self.port.current() < len(self.ports):
                self.log('请先刷新并选择开发板串口。')
                return
            args.extend(['--port', self.ports[self.port.current()]['device']])
        LOGS.mkdir(parents=True, exist_ok=True)
        path = LOGS / 'ros_fsm3.log'
        with path.open('a', encoding='utf-8') as output:
            self._ros_proc = subprocess.Popen(args, stdout=output, stderr=output)
        self._ros_mode = mode
        self.log('已启动独立 ROS 2 窗口，结束时请在该窗口关闭连接。')
        def watch():
            if self.ros_running():
                self.window.after(500, watch)
            elif self._ros_proc.returncode:
                self.log('ROS 2 异常退出，检查串口和停机状态。' + path.read_text(errors='replace')[-360:])
            else:
                self.log('ROS 2 连接已关闭。')
        watch()

    def connect(self):
        if self.ros_running():
            self.log("请先关闭 ROS 2 联调窗口。")
            return
        if self.busy() or self.building or self.resetting: return
        if not 0 <= self.port.current() < len(self.ports): return
        self.kd_milli = None
        self.nodes.clear()
        self.fsm = self.requested_mode = None
        self.fsm_text.set('等待板端状态')
        for history in self.history.values(): history.clear()
        self.health = None
        self.health_received = 0
        self.last_error = None
        self.latched = False
        if self.operator is not None:
            self.operator.set(False)
        self.connected = False
        self.folder = None
        self.fault_detail = None
        self.ros_text.set('正在启动 ROS 2 共享反馈…')
        self.worker = Worker(self.ports[self.port.current()]['device'], LOGS, leg_ids=self.ids if self.leg else None)
        self.worker.start()
        self.status.set('连接中：验证 Robot14 版本与保护签名；未发使能命令。')

    def disconnect(self):
        if self.worker:
            self.worker.close()
            self.status.set('正在关闭；若存在受控电机，先请求全部锁存停机并等待确认。')

    def apply_kd(self):
        if self.worker and self.connected and not self.latched:
            self.worker.submit('kd', round(self.kd_slider.get() * 1000))

    def switch_mode(self, mode):
        worker = self.worker
        if not worker or not self.connected or not mode_allowed(self.fsm, mode, self.requested_mode):
            return
        if mode == DAMPING:
            if self.operator is not None and not self.operator.get():
                messagebox.showwarning('整组阻尼', '请先勾选下方硬件安全确认。', parent=self.window)
                return
            ids = '、'.join(str(i) for i in self.ids if self.fsm['members'] & (1 << (i-1)))
            kd_text = ''
            if self.leg and self.kd_milli is not None:
                if time.monotonic() - self.kd_received > FSM_FRESH:
                    self.status.set('Kd 回读过期，请等待板端更新。')
                    return
                kd_text = f'板端 Kd = {self.kd_milli/1000:.2f}。'
                if self.kd_milli == 0:
                    kd_text += '当前没有阻尼力矩。'
                if round(self.kd_slider.get() * 1000) != self.kd_milli:
                    kd_text += '滑块值未应用，本次使用板端值。'
                kd_text += '\n'
            if not messagebox.askyesno('切换到整组阻尼', kd_text + f'将使能成员 ID {ids} 并进入阻尼模式。\n'
                    '本窗口将持续续约。点击“零力矩待机”可请求整组失能。确认继续？', parent=self.window):
                return
        if self.worker is worker and self.connected and not self.latched:
            worker.submit('mode', mode)

    def zero(self):
        for value in self.values: value.set('0')

    def selected(self, event=None):
        if event and event.widget is self.table and self.table.selection():
            self.motor.set(self.table.selection()[0])
        else:
            self.table.selection_set(self.motor.get())
            self.table.see(self.motor.get())
        self.zero()
        if self.worker and self.connected: self.worker.submit('select', int(self.motor.get()))

    def enable(self):
        if self.operator is not None and not self.operator.get():
            messagebox.showwarning('先确认硬件安全', '确认固定 / 支撑、空载与独立急停后勾选安全确认。', parent=self.window)
            return
        mid = int(self.motor.get())
        bus, model = topology(mid)
        try:
            seconds = float(self.duration.get())
            if not 1 <= seconds <= 60: raise ValueError()
        except ValueError:
            messagebox.showerror('时长', '使能时长须为 1–60 秒。', parent=self.window)
            return
        if messagebox.askyesno('逐台使能确认', f'CAN{bus} / {model} / ID{mid}\n'
                f'以零力矩进行 MIT 握手并使能，{seconds:g} 秒后自动停机。\n'
                '零力矩不等于机械锁止；会失去重力支撑。确认继续？', parent=self.window):
            # A modal dialog stops regular Tk polling; explicitly refresh heartbeat,
            # but existing controlled motors have already stopped on a >200ms pause.
            if self.worker:
                self.worker.alive()
                self.worker.submit('enable', mid, seconds)

    def enable_all(self):
        """逐台发零力矩 ENABLE；只处理当前有新鲜、静止 IDLE 读数的电机。"""
        if self.operator is not None and not self.operator.get():
            messagebox.showwarning('先确认硬件安全', '确认固定 / 支撑、空载与独立急停后勾选安全确认。', parent=self.window)
            return
        try:
            seconds = float(self.duration.get())
            if not 1 <= seconds <= 60: raise ValueError()
        except ValueError:
            messagebox.showerror('时长', '使能时长须为 1–60 秒。', parent=self.window)
            return
        now = time.monotonic()
        ready = [i for i in self.ids
                 if fresh(self.nodes.get(i), now) and self.nodes[i]['phase'] == 'IDLE'
                 and abs(self.nodes[i]['v']) <= .1]
        if self.leg and tuple(ready) != self.ids:
            messagebox.showinfo('等待整组就绪', '组内电机均须反馈新鲜、静止且处于 IDLE。', parent=self.window)
            return
        if not ready:
            messagebox.showinfo('没有可安全使能的电机',
                                '当前没有电机同时满足：有新鲜读数、IDLE、静止（|v|≤0.1）。',
                                parent=self.window)
            return
        text = '、'.join(f'ID{i}' for i in ready)
        if messagebox.askyesno('全部使能确认',
                f'将逐台发送零力矩使能：\n{text}\n\n'
                f'每台 {seconds:g} 秒后自动停机；没有新鲜/静止读数的电机会被跳过。\n'
                '这不是固件“一键全使能”，板端仍逐台校验 IDLE、静止与握手。\n'
                '零力矩不保持重力负载。确认继续？', parent=self.window):
            # The modal dialog pauses Tk polling; keep the host lease alive.
            if self.worker:
                self.worker.alive()
                self.worker.submit('enable_all', ready, seconds)
                self.status.set(f'已提交全部使能：{text}；以表格 ACTIVE 为准，未确认前不要离开窗口。')

    def apply(self):
        if self.operator is not None and not self.operator.get(): return
        try:
            values = tuple(float(v.get()) for v in self.values)
            target(values)
        except (ValueError, OverflowError) as exc:
            messagebox.showerror('目标无效', str(exc), parent=self.window)
            return
        if self.worker: self.worker.submit('apply', int(self.motor.get()), values)

    def disable(self):
        if self.worker: self.worker.submit('disable', int(self.motor.get()))

    def stop(self):
        if self.worker:
            self.worker.submit('stop')
            self.status.set('已请求全部锁存停机；以板端 stop_pending 与实际停稳为准。')

    def reset_mcu(self):
        if self.ros_running():
            self.log("请先关闭 ROS 2 联调窗口。")
            return
        """Explicit SWD reset; clears the latched stop. Never reflashes."""
        if self.building or self.resetting:
            return
        if not messagebox.askyesno('复位开发板',
                '复位会立即停止 MCU。\n'
                '若电机正在使能/出力，扭矩会立即消失，电机在自身 200 ms 通信看门狗后停止。\n'
                '请先支撑机构、确认急停可用，再复位。\n\n'
                '复位只清除锁存并重新启动固件，不烧录、不改参数。确认复位？', parent=self.window):
            return
        if self.worker and self.busy():
            self.worker.close()
        self.resetting = True
        self.status.set('正在复位开发板；完成后请重新点击“连接”。')

        def run():
            try:
                # Let the serial worker release the session/port first.
                end = time.monotonic() + 2.0
                while self.worker and self.worker.thread.is_alive() and time.monotonic() < end:
                    time.sleep(.05)
                serials = tools.stlink_serials()
                if not serials:
                    raise RuntimeError('未找到 ST-LINK（检查 USB 连接与 udev 权限）。')
                if len(serials) > 1:
                    raise RuntimeError('检测到多个 ST-LINK；只保留一个后重试。')
                proc = subprocess.run(tools.reset_command(serials[0]), env=tools.environment(),
                                      capture_output=True, text=True, timeout=30)
                if proc.returncode != 0:
                    detail = (proc.stderr or proc.stdout or '').strip().splitlines()
                    raise RuntimeError(detail[-1] if detail else f'返回码 {proc.returncode}')
                self.events.put(('reset_done', '开发板已复位；锁存已清除，请重新点击“连接”。'))
            except Exception as exc:
                self.events.put(('reset_failed', f'复位失败：{exc}'))

        threading.Thread(target=run, daemon=True, name='Robot14Reset').start()

    def flash(self):
        if self.ros_running():
            self.log("请先关闭 ROS 2 联调窗口。")
            return
        if not self.leg or self.busy() or self.building or self.resetting:
            return
        if messagebox.askyesno("烧录固件", f"将写入 {self.leg} 并复位开发板。\n"
                               "请确认腿部已支撑、电机动力电源已断开，遥控器 B 处于 0 档。继续烧录？",
                               parent=self.window, default="no"):
            self.build("flash")

    def build(self, kind="build"):
        if self.ros_running():
            self.log("请先关闭 ROS 2 联调窗口。")
            return
        if self.busy() or self.building: return
        preset = self.preset.get()
        if self.resetting: return
        if self.on_build is not None or self.leg:
            try:
                if self.leg:
                    if self.on_build is None:
                        from engine import Manager
                        self.build_job = Manager().start(kind, self.leg)
                    else:
                        self.build_job = self.on_build(self.leg, kind)
                else:
                    self.build_job = self.on_build(preset)
            except Exception as exc:
                self.event("error", str(exc))
                return
            self.build_cursor = 0
            self.building = True
            self.status.set(f"正在烧录 {self.leg}，请等待校验完成。" if kind == "flash"
                            else f"正在编译 {preset}，不会自动烧录。")
            return
        self.building = True
        def run():
            try:
                for args in (['--preset', preset], ['--build', '--preset', preset, '--parallel', '4']):
                    result = subprocess.run(['cmake', *args], cwd=FIRMWARE, env=tools.environment(),
                                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                            text=True, errors='replace')
                    self.events.put(('message', result.stdout))
                    result.check_returncode()
                self.events.put(('message', f'{preset} 编译完成，未烧录。'))
            except Exception as exc:
                self.events.put(('error', str(exc)))
            finally:
                self.events.put(('build_done', None))
        self.build_thread = threading.Thread(target=run, daemon=True)
        self.build_thread.start()

    def export_csv(self):
        if not self.folder or not (self.folder/'nodes.csv').exists(): return
        if self.busy():
            messagebox.showinfo('先断开', '请先断开连接，让本次 CSV 完整落盘后导出。', parent=self.window)
            return
        path = filedialog.asksaveasfilename(parent=self.window, defaultextension='.csv', initialfile='robot14-nodes.csv')
        if path: shutil.copyfile(self.folder/'nodes.csv', path)

    def update_table(self, now):
        for mid in self.ids:
            n = self.nodes.get(mid)
            if not n: continue
            online = self.connected and now-n['received'] <= .3
            active = n['phase'] == 'ACTIVE'
            p_ok = online and (fresh(n, now, True) if active else bool(n['flags']&1 and n['p_age']<=300))
            v_ok = online and (fresh(n, now, True) if active else bool(n['flags']&2 and n['v_age']<=300))
            fb_ok = online and n['flags']&4 and n['fb_age']<=100
            values = (mid, f"CAN{n['bus']}", n['model'], n['phase']+f" / M{n['mode']}" if online else n['phase']+' / 过期',
                      f"{n['p']:.3f}" if p_ok else '—', f"{n['v']:.3f}" if v_ok else '—',
                      f"{n['t']:.3f}" if fb_ok else '—', f"{n['temp']:.1f}" if fb_ok else '—',
                      '/'.join(str(n[k]) if n[k]!=65535 else '—' for k in ('fb_age','p_age','v_age')),
                      '/'.join(f'{v/1000:g}' for v in n['target']),
                      f"{n['faults']:02x}/{n['fault_word']:08x}/{n['warning_word']:08x}")
            tag = 'offline' if not online else 'fault' if n['phase']=='FAULT' or n['faults'] or n['fault_word'] else 'active' if active else 'idle'
            self.table.item(str(mid), values=values, tags=(tag,))

    def draw(self, now):
        c = self.scope
        c.delete('all')
        width, height = max(c.winfo_width(), 200), max(c.winfo_height(), 150)
        rows = list(self.history[int(self.motor.get())])
        rows = [n for n in rows if now-n['received']<=20]
        for index, (key, label) in enumerate((('p', 'p / rad'), ('v', 'v / rad/s'), ('t', 'τ / Nm'))):
            top, bottom = index*height/3+18, (index+1)*height/3-8
            c.create_text(6, top, text=label, anchor='w', fill='#476176')
            c.create_line(70, bottom, width-10, bottom, fill='#d6dfea')
            def valid(n):
                if key=='t' or n['flags']&8: return bool(n['flags']&4 and n['fb_age']<=100)
                return bool(n['flags']&(1 if key=='p' else 2) and n[key+'_age']<=300)
            measured = [n[key] for n in rows if valid(n)]
            targets = [n['target'][index]/1000 for n in rows if n['phase']=='ACTIVE']
            low = min(measured+targets+[0])
            high = max(measured+targets+[0])
            if high-low < .02: low -= .01; high += .01
            margin = (high-low)*.08
            low -= margin; high += margin
            def xy(n, value):
                return (70+(n['received']-(now-20))/20*(width-80), bottom-(value-low)/(high-low)*(bottom-top))
            previous = None
            for n in rows:
                # Never bridge idle cumulative reads, limited type2 feedback,
                # stale intervals or a 2π-range/wrap jump as continuous position.
                if previous and valid(n) and valid(previous) and n['received']-previous['received']<.4 and (n['flags']&8)==(previous['flags']&8):
                    if key!='p' or abs(n[key]-previous[key]) < 6.28:
                        c.create_line(*xy(previous, previous[key]), *xy(n, n[key]), fill='#2962ca', width=2)
                    if n['phase']==previous['phase']=='ACTIVE':
                        c.create_line(*xy(previous, previous['target'][index]/1000), *xy(n, n['target'][index]/1000), fill='#d68b19', dash=(4,3))
                previous = n
            c.create_text(width-12, top, text=f'{high:.3f} / {low:.3f}', anchor='e', fill='#789')
        c.create_text(72, height-2, text='最近20秒 · 无效区间断线；IDLE累计位置 ≠ ACTIVE有限范围反馈；不是连续多圈角度', anchor='sw', fill='#789')

    def event(self, kind, value):
        if kind=='ros':
            if self.worker and self.worker.thread.is_alive():
                self.ros_text.set(value)
            self.log(value)
        elif kind=='fault':
            self.fault_detail = value['summary'] if value['active'] else None
            self.log(value['time'] + '  ' + value['summary'])
            self.status.set(value['summary'])
        elif kind=='info':
            self.connected = True
            self.status.set(f"Robot14 验证通过 · UID {value['uid']} · 160MHz · 已连接，等待操作。")
        elif kind=='kd' and self.leg:
            if self.kd_milli is None:
                self.kd_slider.set(value/1000)
            self.kd_milli, self.kd_received = value, time.monotonic()
        elif kind=='fsm':
            self.fsm, self.fsm_received = value, time.monotonic()
            target = f" → {value['target']}（等待确认）" if value['pending'] else ''
            flashes = {"ZERO_TORQUE": 1, "DAMPING": 2, "DEBUG_RESERVED": 3}.get(value["state"])
            if value["state"] == "FAULT_LOCKED":
                signal = "红灯快闪 · 双鸣"
            elif value["state"] == "SELF_CHECK":
                signal = "红灯亮 · 绿灯短亮"
            elif value["pending"]:
                signal = "红灯慢闪"
            else:
                signal = f"绿灯 {flashes} 闪" if flashes else ""
            self.fsm_text.set(f"整机 {value['state']}{target}　确认掩码 0x{value['acks']:04X} / "
                              f"0x{value['members']:04X}　整组失能反馈{'已确认' if value['stopped'] else '未确认'}　{signal}")
        elif kind=='mode_request':
            self.requested_mode = value
        elif kind=='node':
            if value['id'] not in self.ids: return
            self.nodes[value['id']] = value
            self.history[value['id']].append(value)
        elif kind=='state':
            self.health = value
            self.health_received = time.monotonic()
            self.latched = value['latched']
            if self.latched:
                self.status.set(f"全部锁存停机；待停机确认掩码 0x{value['stop_pending']:04X}（0=已收到停机反馈）；人工确认安全后复位才可再使能。")
                if value.get('stop_detail'):
                    self.status.set(f"{value['stop_detail']}，已锁存。待停机确认 0x{value['stop_pending']:04X}，请先排查原因。")
                if self.leg and self.fsm and self.fsm['members'] == self.mask and self.fsm.get('fault') == 2:
                    missing = '、'.join(str(i) for i in self.ids if not self.fsm['acks'] & (1 << (i - 1)))
                    bus = 'CAN2 发生 Bus-Off' if value['can'][1][2] else '请检查 CAN2 和供电'
                    self.status.set(f"自检超时，ID {missing} 未通过自检。{bus}。已锁存，待停机确认 0x{value['stop_pending']:04X}。")
            if self.fault_detail:
                pending = f" · 待停机确认 0x{value['stop_pending']:04X}" if self.latched else ''
                self.status.set(self.fault_detail+pending)
            bms = f"{value['bms_mv']/1000:.2f} V" if value['bms_valid']&1 else '无有效电压'
            power = f"{value['power_mv']/1000:.2f} V" if value['power_valid']&2 else '无有效电压'
            lines = [f'BMS：{bms}，有效掩码 0x{value["bms_valid"]:X}', f'电源板电池侧：{power}，有效掩码 0x{value["power_valid"]:X}',
                     f'拒绝={value["rejected"]} 任务逾期={value["overruns"]} 串口坏帧={value["bad_frames"]}',
                     'CAN统计：接收 / 提交发送（非物理ACK） / bus-off / 接收丢帧 / 发送过期']
            lines += [f'CAN{i+1}: '+ ' / '.join(map(str, bus)) for i,bus in enumerate(value['can'])]
            lines += ['电压不是自动使能条件；未实现电源安全互锁。']
            self.health_text.set('\n'.join(lines))
        elif kind=='folder':
            from pathlib import Path
            self.folder = Path(value)
            self.log_path.set(value)
        elif kind=='closed':
            self.ros_text.set('ROS 2 共享反馈已断开')
            self.fsm = self.requested_mode = None
            self.fsm_text.set('等待板端状态')
            self.connected = False
            self.status.set(('连接已关闭；错误：'+self.last_error) if self.last_error else
                            (value+' · '+self.fault_detail if self.fault_detail else value))
            self.log(value)
        elif kind=='build_done': self.building = False
        elif kind=='reset_done':
            self.resetting = False
            self.latched = False
            self.connected = False
            self.health = None
            self.log(str(value)); self.status.set(str(value))
        elif kind=='reset_failed':
            self.resetting = False
            self.log(str(value)); self.status.set(str(value))
        else:
            if kind=='error': self.last_error = str(value)
            self.log(str(value))
            self.status.set(('错误：' if kind=='error' else '')+str(value))

    def poll(self):
        if self.closed: return
        now = time.monotonic()
        if self.worker:
            self.worker.alive()
            for _ in range(150):
                try: kind, value = self.worker.events.get_nowait()
                except queue.Empty: break
                self.event(kind, value)
        for _ in range(100):
            try: kind, value = self.events.get_nowait()
            except queue.Empty: break
            self.event(kind, value)
        if self.build_job is not None:
            snapshot = self.build_job.snapshot(True, self.build_cursor)
            self.build_cursor = snapshot["sequence"]
            for line in snapshot["lines"]:
                self.log(line["text"])
            if snapshot["status"] == "running":
                self.status.set(snapshot["phase"])
            else:
                result = "烧录并校验完成，请重新连接。" if self.build_job.kind == "flash" else "编译完成，未烧录。"
                self.status.set(f"{self.build_job.mode} {result}" if snapshot["status"] == "pass"
                                else snapshot["phase"])
                self.build_job = None
                self.building = False
        busy = self.busy()
        self.preset.configure(state='disabled' if self.building else 'readonly')
        for button in (self.connect_button, self.refresh_button, self.build_button):
            button.configure(state='disabled' if busy or self.building or self.resetting else 'normal')
        if self.leg:
            self.flash_button.configure(state=self.build_button.cget("state"))
        self.reset_button.configure(state='disabled' if self.building or self.resetting else 'normal')
        self.port.configure(state='disabled' if busy else 'readonly')
        self.disconnect_button.configure(state='normal' if busy else 'disabled')
        self.stop_button.configure(state='normal' if busy else 'disabled')
        n = self.nodes.get(int(self.motor.get()))
        can_control = self.connected and busy and not self.latched and self.health is not None and now-self.health_received<.5
        fsm_fresh = self.fsm is not None and now-self.fsm_received <= FSM_FRESH
        if self.leg and (not fsm_fresh or self.fsm['members'] != self.mask):
            can_control = False
            if fsm_fresh:
                self.fsm_text.set(f"固件不匹配，收到 0x{self.fsm['members']:04X}，需要 {self.leg}（0x{self.mask:04X}）。控制已禁用。")
        if self.fsm and not fsm_fresh:
            self.fsm_text.set('整机遥测过期，等待板端更新')
        for mode, button in self.mode_buttons.items():
            allowed = can_control and fsm_fresh and mode_allowed(self.fsm, mode, self.requested_mode)
            button.configure(state='normal' if allowed else 'disabled')
        can_control = (can_control and (not self.fsm or fsm_fresh) and
                       manual_allowed(self.fsm, self.requested_mode))
        self.enable_button.configure(state='normal' if can_control and fresh(n, now) and n['phase']=='IDLE' else 'disabled')
        ready = [i for i in self.ids
                 if fresh(self.nodes.get(i), now) and self.nodes[i]['phase'] == 'IDLE'
                 and abs(self.nodes[i]['v']) <= .1]
        if self.leg and tuple(ready) != self.ids:
            ready = []
        if self.leg:
            reported = self.kd_milli is not None and now - self.kd_received <= FSM_FRESH
            standby = can_control and self.fsm['state'] == 'ZERO_TORQUE'
            editable = standby and ready and reported
            self.kd_apply.configure(state='normal' if editable else 'disabled')
            if not self.connected:
                hint = '连接后读取板端 Kd'
            elif not reported:
                hint = '等待 Kd 回读，请确认已烧录可调版固件'
            else:
                hint = f'板端 {self.kd_milli/1000:.2f}  ·  '
                if not standby:
                    hint += '回到零力矩待机后可调'
                elif not ready:
                    hint += f'等待{self.group}台静止并处于 IDLE'
                elif round(self.kd_slider.get()*1000) != self.kd_milli:
                    hint += '滑块值未应用'
                else:
                    hint += '复位恢复 0.60' if self.kd_milli else '当前无阻尼力矩'
            if self.kd_status.get() != hint:
                self.kd_status.set(hint)
        self.enable_all_button.configure(state='normal' if can_control and ready else 'disabled')
        self.apply_button.configure(state='normal' if can_control and fresh(n, now, True) else 'disabled')
        self.disable_button.configure(state='normal' if can_control and n and n['phase'] not in ('IDLE', 'FAULT') else 'disabled')
        self.update_table(now)
        if int(now*5)!=getattr(self, '_last_draw', -1):
            self.draw(now)
            self._last_draw = int(now*5)
        if self.closing and not busy and not self.building and not self.resetting:
            self.destroy()
            return
        self.timer = self.window.after(40, self.poll)

    def close(self):
        if self.ros_running():
            self.log("请先关闭 ROS 2 联调窗口。")
            return
        if self.build_job is not None and self.build_job.kind == "flash":
            messagebox.showinfo("正在烧录", "请等待写入和校验完成。", parent=self.window)
            return
        self.closing = True
        if self.busy(): self.disconnect()
        elif not self.building and not self.resetting: self.destroy()

    def destroy(self):
        self.closed = True
        try: self.window.after_cancel(self.timer)
        except tk.TclError: pass
        self.window.destroy()


if __name__ == '__main__':
    panel = Robot14Panel()
    panel.window.mainloop()
