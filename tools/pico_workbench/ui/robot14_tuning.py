"""Robot14 overview and explicit MIT-impedance tuning; no automatic hardware actions."""
from collections import deque
import json
import catalog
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
import robot14_guards as guards
from robot14_model import (DRIVES, Worker, ALL_IDS, CAN2_MASK, CAN3_MASK, ROS_SIM, ROS_REAL, checked_ids, group_ids, member_mask, topology, fresh, enable_ready, target, CAPS, DAMPING, FSM_FRESH,
                           SIGNATURE, DIRECT_SIGNATURES, native_current_limit, torque_limit, torque_info, torque_preview, MODE_LABELS, manual_allowed, mode_allowed)


LOGS = tools.ROOT / 'logs'


def ports():
    return [{'device': p.device, 'name': p.description,
             'kind': 'board' if p.vid == 0x0483 else 'other'}
            for p in sorted(comports(), key=lambda p: p.device)]


class Robot14Panel:
    ros_mit_only = False

    def __init__(self, parent=None, *, mask=0x3fff, on_build=None, on_profile=None):
        from appearance import apply_theme
        self.window = tk.Toplevel(parent) if parent else tk.Tk()
        apply_theme(self.window)
        self.on_profile = on_profile
        self.ids = ALL_IDS
        self.mask = member_mask(self.ids)
        self.window.title('PICO · Robot14 电机状态机与调参')
        width = min(1420, self.window.winfo_screenwidth() - 40)
        height = min(1110, self.window.winfo_screenheight() - 85)
        self.window.geometry(f"{width}x{height}")
        ttk.Style(self.window).configure("Robot14.TButton", width=0, padding=(8, 5))
        self.window.minsize(1120, 830)
        if parent:
            # X11 may not yet have mapped this Toplevel during construction.
            def grab_when_mapped(event):
                if event.widget is self.window and self.window.winfo_viewable():
                    self.window.grab_set()
            self.window.bind('<Map>', grab_when_mapped, add='+')
        self.worker = None
        self.signature = SIGNATURE
        self.session_profiles = {}
        self.speed_readbacks = {}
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
        self.recording = self.record_pending = False
        self.folder = None
        self.history = {i: deque(maxlen=800) for i in self.ids}
        self.events = queue.Queue()
        self.on_build = on_build
        self.build_job = None
        self.building = False
        self.resetting = False
        import lab_style as lab
        lab.header(self.window, "Robot14 · 电机状态机与调参", "ROS 2  /  MIT 单台控制  ·  原协议" if self.ros_mit_only else "MIT  /  速度  /  CSP     ·     PA0 / CH5    B 先置 0 档，1 档阻尼，2 档调试")
        f = ttk.Frame(self.window, padding=(14, 6))
        f.pack(fill='both', expand=True)
        roster = ttk.Frame(f)
        roster.pack(fill='x')
        self.edit_button = ttk.Button(roster, text="勾选电机", command=self.edit_members)
        self.edit_button.pack(side='left', padx=8)
        self.summary = tk.StringVar()
        ttk.Label(roster, textvariable=self.summary, style='Info.Lab.TLabel').pack(side='left')
        self.describe()
        bar = ttk.Frame(f)
        bar.pack(fill='x', pady=4)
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
            menu.add_command(label='原协议窗口 · 模拟', command=lambda: self.launch_ros('sim',compact=True))
            menu.add_command(label='原协议窗口 · 实机', command=lambda: self.launch_ros('control',compact=True))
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
        self.build_type = ttk.Combobox(bar, state='readonly', width=8, values=('Debug', 'Release'))
        self.build_type.current(0)
        self.build_type.pack(side='left', padx=4)
        self.build_type.bind('<<ComboboxSelected>>', lambda _: self.sync_profile())
        self.reset_button = ttk.Button(bar, style="Robot14.TButton", text='复位并清锁存', command=self.reset_mcu)
        self.reset_button.pack(side='right', padx=6)
        self.ros_text = tk.StringVar(value='连接时自动发布 ROS 2 反馈')
        if sys.platform.startswith('linux'):
            line = ttk.Frame(f)
            line.pack(fill='x')
            ttk.Label(line,textvariable=self.ros_text,style='Meta.Lab.TLabel').pack(side='left')
            ttk.Button(line,text='ROS 2 通信窗口',command=self.open_ros_monitor).pack(side='right')
        self.status = tk.StringVar(value='先编译固件，再烧录固件。已烧录可直接连接。')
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
        kd_bar = ttk.Frame(f)
        kd_bar.pack(fill='x', pady=(3, 0))
        ttk.Label(kd_bar, text='整组 Kd  ·  N·m/(rad/s)').pack(side='left')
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
        self.drive = tk.StringVar(value='MIT')
        self.reference = tk.StringVar(value='0')
        ttk.Label(bar,text='控制模式').pack(side='left',padx=(12,4))
        self.drive_combo = ttk.Combobox(bar,textvariable=self.drive,values=["MIT"] if self.ros_mit_only else list(DRIVES.values()),width=10,state='readonly')
        self.drive_combo.pack(side='left')
        self.drive_combo.bind('<<ComboboxSelected>>',self.change_drive)
        self.duration = tk.StringVar(value='10')
        if self.ros_mit_only:
            ttk.Label(bar,text='单台使能 10 秒 · Kp 非零时位置差 ≤ 0.1 rad').pack(side='left',padx=10)
        else:
            ttk.Label(bar, text='逐台使能时长（1–60秒）').pack(side='left', padx=(10, 3))
            ttk.Spinbox(bar, from_=1, to=60, textvariable=self.duration, width=5).pack(side='left')
        self.confirmed = tk.BooleanVar(value=False)
        self.confirm_box = ttk.Checkbutton(bar, text='已确认固定支撑、空载与独立急停', variable=self.confirmed)
        self.configure_operator()
        limits = ttk.Frame(control)
        limits.pack(fill='x')
        def edit_limits():
            mid = int(self.motor.get())
            guards.editor(self.window, mid, topology(mid)[1], torque_limit(mid), on_saved=self.show_limits)
        ttk.Button(limits, text='速度与运动保护', command=edit_limits).pack(side='right', padx=5)
        info = ttk.Label(limits, text=torque_info(1))
        self.limits_label = info
        info.pack(side='left')
        self.motor.trace_add('write', self.show_limits)
        ttk.Button(limits, text='离线力矩核对', command=self.preview_torque).pack(side='right')
        fields = ttk.Frame(control)
        fields.pack(fill='x', pady=4)
        self.mit_fields = fields
        self.native_fields = ttk.Frame(control)
        self.ref_label = ttk.Label(self.native_fields)
        self.ref_label.pack(side='left',padx=6)
        ttk.Entry(self.native_fields,textvariable=self.reference,width=12).pack(side='left')
        self.ref_hint = ttk.Label(self.native_fields)
        self.ref_hint.pack(side='left',padx=12)
        self.values = []
        for index, (label, bounds) in enumerate(zip(('p / rad（绝对，直接下发）', 'v / rad/s', 'τ前馈 / Nm', 'Kp', 'Kd'), CAPS)):
            cell = ttk.Frame(fields)
            cell.grid(row=0, column=index, sticky='ew', padx=6)
            fields.columnconfigure(index, weight=1)
            var = tk.StringVar(value='0')
            self.values.append(var)
            ttk.Label(cell, text=label).pack(anchor='w')
            ttk.Entry(cell, textvariable=var, width=10).pack(side='left')
            # A scale edits only the draft; no trace/write callback sends a command.
            scale = ttk.Scale(cell, from_=bounds[0], to=bounds[1],
                      command=lambda value, v=var: v.set(f'{float(value):.3f}'))
            if index == 1:
                self.speed_scale = scale
            if index == 2:
                self.torque_scale = scale
            scale.pack(side='left', fill='x', expand=True)
        bar = ttk.Frame(control)
        bar.pack(fill='x')
        self.action_bar = bar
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
        self.log_path = tk.StringVar(value='未记录 · 连接后可手动开始记录')
        self.record_button = ttk.Button(foot, text='开始记录', state='disabled', command=self.toggle_recording)
        self.record_button.pack(side='left', padx=4)
        self.export_button = ttk.Button(foot, text='导出本次 CSV', state='disabled', command=self.export_csv)
        self.export_button.pack(side='right')
        ttk.Label(foot, textvariable=self.log_path, wraplength=720).pack(side='left')
        self.log_path.set('握手后自动记录，可手动分段保存。')
        lab.finish(f,lead=(self.connect_button,),stop=(self.stop_button,self.disable_button),logs=(self.output,))
        self.show_limits()
        if mask != self.mask:
            self.set_members(group_ids(mask), notify=False)
        self.refresh()
        self.window.protocol('WM_DELETE_WINDOW', self.close)
        self.timer = self.window.after(40, self.poll)

    def configure_operator(self):
        self.confirmed.set(False)
        self.confirm_box.pack_forget()
        self.operator = self.confirmed if self.mask & CAN3_MASK else None
        if self.operator is not None:
            self.confirm_box.pack(side="left", padx=8)

    def profile_id(self):
        return catalog.robot_profile(self.mask, self.build_type.get())

    def sync_profile(self):
        if self.on_profile:
            self.on_profile(self.profile_id())

    def describe(self):
        groups = []
        for bus in (2,3):
            ids = [str(i) for i in self.ids if topology(i)[0] == bus]
            if ids:
                groups.append(f"CAN{bus}  ·  " + "、".join(ids))
        self.summary.set(f"已选 {len(self.ids)} / 14 台    " + "     ".join(groups) + f"     0x{self.mask:04X}")

    def locked(self):
        return self.busy() or self.connected or self.building or self.resetting or self.ros_running() or self.closing

    def set_members(self, ids, *, notify=True):
        if self.locked():
            return False
        use = checked_ids(ids)
        self.ids, self.mask = use, member_mask(use)
        self.describe()
        self.configure_operator()
        self.nodes.clear()
        self.worker = None
        self.ros_text.set('连接时自动发布 ROS 2 反馈')
        self.health = self.fsm = self.requested_mode = self.kd_milli = self.fault_detail = None
        self.fsm_text.set("等待匹配的板端清单")
        self.kd_slider.set(.60)
        self.history = {i: deque(maxlen=800) for i in use}
        self.table.delete(*self.table.get_children())
        for i in use:
            bus, model = topology(i)
            self.table.insert("", "end", iid=str(i), values=(i, f"CAN{bus}", model, "未收到", *(["—"]*7)), tags=("offline",))
        self.fit_rows(self.window.winfo_height())
        self.motor_combo.configure(values=list(use))
        self.motor.set(str(use[0]))
        self.drive.set("MIT")
        self.change_drive()
        self.selected()
        self.status.set("清单已更新，请编译对应固件。未选电机不参与自检和控制。")
        if notify:
            self.sync_profile()
        return True

    def edit_members(self):
        if self.locked():
            return
        win = tk.Toplevel(self.window)
        win.title("Robot14 · 电机清单")
        win.transient(self.window)
        body = ttk.Frame(win, padding=18)
        body.pack(fill="both", expand=True)
        ttk.Label(body, text="勾选本次接入的电机", style="Heading.Lab.TLabel").pack(anchor="w")
        ttk.Label(body, text="应用后需重新编译。仅所选电机参与自检、遥控、调参与停机。").pack(anchor="w", pady=6)
        rows = ttk.Frame(body)
        rows.pack(fill="x")
        checks = {}
        count = tk.StringVar()
        def selected_ids():
            return [i for i, var in checks.items() if var.get()]
        def update():
            chosen = selected_ids()
            count.set(f"已选 {len(chosen)} 台   ·   0x{member_mask(chosen):04X}" if chosen else "请至少选择一台")
            for btn in (apply, save_button):
                btn.configure(state="normal" if chosen else "disabled")
        for bus in (2, 3):
            group = [i for i in ALL_IDS if topology(i)[0] == bus]
            if not group:
                continue
            box = ttk.LabelFrame(rows, text=f" CAN{bus} ", padding=10)
            box.pack(side="left", fill="both", expand=True, padx=3)
            for i in group:
                checks[i] = tk.BooleanVar(win, value=i in self.ids)
                ttk.Checkbutton(box, text=f"ID {i:02d}      {topology(i)[1]}", variable=checks[i], command=update).pack(anchor="w", pady=3)
        ttk.Label(body, textvariable=count).pack(anchor="w", pady=8)
        def choose(mask):
            for i,var in checks.items():
                var.set(bool(mask & (1 << (i-1))))
            update()

        def save_list():
            path = filedialog.asksaveasfilename(parent=win, title="保存 Robot14 电机清单",
                                               defaultextension=".json", filetypes=[("JSON","*.json")])
            if path:
                try:
                    data = {"format":"Robot14-v1", "ids":checked_ids(selected_ids())}
                    Path(path).write_text(json.dumps(data, indent=2)+"\n", encoding="utf-8")
                    count.set("清单已保存，点击应用更新当前配置")
                except (OSError, ValueError) as exc:
                    messagebox.showerror("无法保存清单", str(exc), parent=win)

        def load_list():
            path = filedialog.askopenfilename(parent=win, title="加载 Robot14 电机清单",
                                              filetypes=[("JSON","*.json")])
            if path:
                try:
                    data = json.loads(Path(path).read_text(encoding="utf-8"))
                    if not isinstance(data,dict) or data.get("format") != "Robot14-v1":
                        raise ValueError("请选择 Robot14 电机清单文件")
                    choose(member_mask(checked_ids(data.get("ids"))))
                except (OSError, ValueError, RecursionError) as exc:
                    messagebox.showerror("无法加载清单", str(exc), parent=win)

        def close(save=False):
            if save:
                self.set_members(selected_ids())
            win.destroy()
            self.window.grab_set()
        shortcuts = ttk.Frame(body)
        shortcuts.pack(fill="x", pady=(0,12))
        for label, mask in (("CAN2（1–7）", CAN2_MASK), ("CAN3（8–14）", CAN3_MASK),
                            ("一键添加全部", 0x3fff), ("一键删除全部", 0)):
            ttk.Button(shortcuts, text=label, command=lambda m=mask: choose(m)).pack(side="left", padx=2)
        save_button = ttk.Button(body, text="保存清单", command=save_list)
        save_button.pack(side="left")
        ttk.Button(body, text="加载清单", command=load_list).pack(side="left", padx=5)
        apply = ttk.Button(body, text="应用清单", command=lambda: close(True))
        apply.pack(side="right")
        ttk.Button(body, text="取消", command=close).pack(side="right", padx=5)
        update()
        win.protocol("WM_DELETE_WINDOW", close)
        win.grab_set()
        return win

    def fit_rows(self, height):
        rows = min(len(self.ids), max(3, (height-795)//24))
        if rows != int(self.table["height"]):
            self.table.configure(height=rows)

    def _fit_table(self, event):
        if event.widget is self.window:
            self.fit_rows(event.height)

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
        from ros_fsm7.launch import start_monitor
        start_monitor(self.window, ROS_SIM if self.ros_running() and self._ros_mode == 'sim' else ROS_REAL)

    def ros_running(self):
        proc = getattr(self, '_ros_proc', None)
        return proc is not None and proc.poll() is None

    def launch_ros(self, mode, *, compact=False):
        if self.ros_running() or self.busy() or self.building or self.resetting:
            self.log('请先断开现有连接，关闭 ROS 2 窗口或等待操作完成。')
            return
        script = Path(__file__).resolve().parent / 'ros_fsm7' / 'start.sh'
        args = ['bash', str(script), mode, '--mask', hex(self.mask)]
        if compact:
            args.append('--compact')
        if mode != 'sim':
            if not 0 <= self.port.current() < len(self.ports):
                self.log('请先刷新并选择开发板串口。')
                return
            args.extend(['--port', self.ports[self.port.current()]['device']])
        LOGS.mkdir(parents=True, exist_ok=True)
        path = LOGS / 'ros_robot14.log'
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
        self.recording = self.record_pending = False
        self.folder = None
        self.fault_detail = None
        self.ros_text.set('正在启动 ROS 2 共享反馈…')
        self.worker = Worker(self.ports[self.port.current()]['device'], LOGS, leg_ids=self.ids,
                             auto_record=self.on_build is not None)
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
            if self.kd_milli is not None:
                if time.monotonic() - self.kd_received > FSM_FRESH:
                    self.status.set('Kd 回读过期，请等待板端更新。')
                    return
                kd_text = f'板端 Kd = {self.kd_milli/1000:.2f}。'
                if self.kd_milli == 0:
                    kd_text += '当前没有阻尼力矩。'
                if round(self.kd_slider.get() * 1000) != self.kd_milli:
                    kd_text += '滑块值未应用，本次使用板端值。'
                kd_text += '\n'
            if not messagebox.askyesno('切换到整组阻尼', kd_text + f'将撤销调试目标并使能成员 ID {ids}。调试转阻尼允许转动中接管，Kd 渐增至最多 0.60。\n'
                    '本窗口将持续续约。点击“零力矩待机”可请求整组失能。确认继续？', parent=self.window):
                return
        if self.worker is worker and self.connected and not self.latched:
            worker.submit('mode', mode)

    def drive_id(self):
        return next(k for k,v in DRIVES.items() if v==self.drive.get())

    def show_limits(self, *_):
        if not self.motor.get().isdigit() or int(self.motor.get()) not in self.ids:
            return
        mid = int(self.motor.get())
        sign = self.signature
        drive = self.drive_id()
        try:
            profile = (self.session_profiles[mid] if self.connected and mid in self.session_profiles
                       else guards.load(mid, torque_limit(mid)))
        except (OSError, ValueError, OverflowError, RecursionError):
            profile = None
        self.selected_limit = min(profile['torque'], torque_limit(mid, sign)) if profile else 0
        self.torque_scale.configure(from_=-self.selected_limit, to=self.selected_limit)
        self.limit_text = ('' if self.connected else '离线 · ') + torque_info(
            mid, signature=sign, limit=self.selected_limit)
        if profile is None:
            self.limit_text = f'ID {mid} 配置无效，请在运动保护中重新保存。'
        elif drive != 2:
            key = 'csp_error' if drive == 5 else 'mit_error'
            gap = min(profile[key], 1. if sign in DIRECT_SIGNATURES else .1)
            if self.ros_mit_only:
                gap = min(gap,.1)
            name = 'CSP' if drive == 5 else 'MIT'
            self.limit_text += f"  |  {name} 跟踪 ≤ {gap:g} rad · 到位 ±{profile['tolerance']:g} rad"
        limits = profile or guards.defaults(torque_limit(mid))
        self.mit_limit = limits['mit_speed']
        self.speed_scale.configure(from_=-self.mit_limit,to=self.mit_limit)
        if self.connected:
            if sign != SIGNATURE:
                self.limit_text += '  |  旧版固件，速度参数不可下发'
            elif mid in self.speed_readbacks:
                self.limit_text += '  |  MCU 速度已核对'
        self.limits_label.configure(text=self.limit_text)
        if drive:
            current = native_current_limit(mid, drive, sign)
            if drive == 2:
                hint = f"±{limits['velocity']:g} rad/s   ·   加速度 {limits['accel']:g} rad/s²   ·   0 为停转目标"
            else:
                speed = f"{limits['csp_speed']:.3f}".removesuffix('0')
                hint = f'直接下发   ·   限速 {speed} rad/s   ·   0 为返回使能点' 
            self.ref_hint.configure(text=f'{hint}   ·   限流 {current:.2f} A')

    def change_drive(self, event=None):
        drive = self.drive_id()
        self.zero()
        self.mit_fields.pack_forget()
        self.native_fields.pack_forget()
        frame = self.native_fields if drive else self.mit_fields
        frame.pack(before=self.action_bar,fill='x',pady=4)
        self.ref_label.configure(text='目标速度 · rad/s' if drive==2 else '相对使能点 · rad')
        self.show_limits()
        self.enable_button.configure(text='使能选中（零力矩）' if not drive else '使能选中（零速）' if drive==2 else '使能选中（保持位置）')
        self.apply_button.configure(text='应用到选中' if not drive else '应用'+self.drive.get()+'目标')

    def zero(self):
        self.reference.set('0')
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
        drive = self.drive_id()
        action = {0:'以零力矩进行 MIT 握手',2:'速度模式从零速开始',5:'CSP 主动保持实测位置'}[drive]
        if messagebox.askyesno('逐台使能确认', f'CAN{bus} / {model} / ID{mid}\n'
                f'{action}并使能，{seconds:g} 秒后自动停机。\n'
                '调试模式可在转动中使能 MIT。零力矩不保持重力负载。确认继续？', parent=self.window):
            # A modal dialog stops regular Tk polling; explicitly refresh heartbeat,
            # but existing controlled motors have already stopped on a >200ms pause.
            if self.worker:
                self.worker.alive()
                if drive:
                    self.worker.submit('drive_enable',mid,seconds,drive)
                else:
                    self.worker.submit('enable', mid, seconds)

    def ready_ids(self, now):
        return [i for i in self.ids if enable_ready(self.nodes.get(i), now, self.fsm)]

    def enable_all(self):
        """逐台发零力矩 ENABLE，已确认调试模式允许转动中使能。"""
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
        ready = self.ready_ids(now)
        if not self.mask & CAN3_MASK and tuple(ready) != self.ids:
            messagebox.showinfo('等待整组就绪', '需要全部 IDLE、反馈新鲜，待机模式还要求静止。', parent=self.window)
            return
        if not ready:
            messagebox.showinfo('没有可使能的电机',
                                '请检查成员状态和反馈。转动中使能请先确认已进入调试模式。',
                                parent=self.window)
            return
        text = '、'.join(f'ID{i}' for i in ready)
        if messagebox.askyesno('全部使能确认',
                f'将逐台发送零力矩使能：\n{text}\n\n'
                f'每台 {seconds:g} 秒后自动停机。调试模式下会包含正在转动的电机。\n'
                '板端逐台检查 IDLE、反馈和使能握手。\n'
                '零力矩不保持重力负载。确认继续？', parent=self.window):
            # The modal dialog pauses Tk polling; keep the host lease alive.
            if self.worker:
                self.worker.alive()
                self.worker.submit('enable_all', ready, seconds)
                self.status.set(f'已提交全部使能：{text}；以表格 ACTIVE 为准，未确认前不要离开窗口。')

    def preview_torque(self):
        from tkinter import simpledialog
        mid = int(self.motor.get())
        value = simpledialog.askfloat('离线力矩核对', torque_info(mid, signature=self.signature, limit=self.selected_limit) +
            '\n输入待比较的力矩（Nm）。不会修改目标或发送指令。', parent=self.window)
        if value is None:
            return
        try:
            result = torque_preview(mid, value, self.signature, limit=self.selected_limit)
        except ValueError as exc:
            messagebox.showerror('离线力矩核对', str(exc), parent=self.window)
            return
        lines = [torque_info(mid, signature=self.signature, limit=self.selected_limit), f'比较值 {value:g} Nm']
        for key,label in [('exceeds_rating','旋转额定值'),('exceeds_stall','堵转额定值'),
                          ('exceeds_desktop','当前力矩上限')]:
            if result[key] is not None:
                lines.append(label + ('  ·  超出' if result[key] else '  ·  未超出'))
        lines.append('仅比较数值。未计入机构负载、散热及位置环附加力矩。')
        messagebox.showinfo('离线力矩核对', '\n'.join(lines), parent=self.window)

    def apply(self):
        if self.operator is not None and not self.operator.get(): return
        try:
            if self.drive_id():
                value = float(self.reference.get())
                if self.worker:
                    self.worker.submit('drive_apply', int(self.motor.get()), self.drive_id(), value)
                return
            values = tuple(float(v.get()) for v in self.values)
            target(values, int(self.motor.get()), self.signature, speed=self.mit_limit)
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
        if self.busy() or self.building or self.resetting:
            return
        if messagebox.askyesno("烧录固件", f"将写入 {self.profile_id()}（ID {list(self.ids)}） 并复位开发板。\n"
                               "请确认腿部已支撑、电机动力电源已断开，遥控器 B 处于 0 档。继续烧录？",
                               parent=self.window, default="no"):
            self.build("flash")

    def build(self, kind="build"):
        if self.ros_running():
            self.log("请先关闭 ROS 2 联调窗口。")
            return
        if self.busy() or self.building: return
        preset = self.profile_id()
        if self.resetting: return
        try:
            if self.on_build is None:
                from engine import Manager
                self.build_job = Manager().start(kind, preset)
            else:
                self.build_job = self.on_build(preset, kind)
        except Exception as exc:
            self.event("error", str(exc))
            return
        self.build_cursor = 0
        self.building = True
        self.status.set(f"正在烧录 {preset}，请等待校验完成。" if kind == "flash"
                        else f"正在编译 {preset}，不会自动烧录。")

    def toggle_recording(self):
        if self.record_pending or not self.connected or not self.busy(): return
        self.record_pending = True
        self.record_button.configure(state='disabled')
        self.worker.set_recording(not self.recording)

    def export_csv(self):
        if self.busy() or self.recording or self.record_pending or not self.folder: return
        path = filedialog.asksaveasfilename(parent=self.window, defaultextension='.csv', initialfile='robot14-nodes.csv')
        if path:
            try:
                shutil.copyfile(self.folder/'nodes.csv', path)
            except OSError as exc:
                messagebox.showerror('导出失败', str(exc), parent=self.window)

    def update_table(self, now):
        for mid in self.ids:
            n = self.nodes.get(mid)
            if not n: continue
            online = self.connected and now-n['received'] <= .3
            active = n['phase'] == 'ACTIVE'
            p_ok = online and (fresh(n, now, True) if active else bool(n['flags']&1 and n['p_age']<=300))
            v_ok = online and (fresh(n, now, True) if active else bool(n['flags']&2 and n['v_age']<=300))
            fb_ok = online and n['flags']&4 and n['fb_age']<=100
            values = (mid, f"CAN{n['bus']}", n['model'], n['phase']+(' / '+DRIVES.get(n.get('drive'),'?') if n.get('drive') else f" / M{n['mode']}") if online else n['phase']+' / 过期',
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
        elif kind=='speed_readback':
            mid, limits = value
            self.speed_readbacks[mid] = limits
            if mid == int(self.motor.get()):
                self.show_limits()
        elif kind=='info':
            self.speed_readbacks.clear()
            self.signature = value['signature']
            self.session_profiles = value.get('profiles', {})
            self.connected = True
            self.show_limits()
            self.status.set(f"Robot14 验证通过 · UID {value['uid']} · 160MHz · 已连接，等待操作。")
        elif kind=='kd':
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
            source = '遥控器 CH5 已接管　' if value.get('rc_owns_modes') else ''
            self.fsm_text.set(f"{source}整机 {value['state']}{target}　确认掩码 0x{value['acks']:04X} / "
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
                if self.fsm and self.fsm['members'] == self.mask and self.fsm.get('fault') == 2:
                    missing = '、'.join(str(i) for i in self.ids if not self.fsm['acks'] & (1 << (i - 1)))
                    bus = '、'.join(f'CAN{b} Bus-Off' for b in {topology(i)[0] for i in self.ids} if value['can'][b-1][2]) or '请检查所选 CAN 总线和供电'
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
        elif kind=='diagnostic':
            self.log(value)
        elif kind in ('recording', 'saved', 'record_error'):
            self.record_pending = False
            self.recording = kind == 'recording'
            self.folder = value if kind in ('recording', 'saved') else None
            label = {'recording': '记录中', 'saved': '已保存', 'record_error': '记录失败'}[kind]
            self.log_path.set(f'{label} · {value}')
            self.log(self.log_path.get())
        elif kind=='closed':
            self.recording = self.record_pending = False
            self.ros_text.set('ROS 2 共享反馈已断开')
            self.fsm = self.requested_mode = None
            self.fsm_text.set('等待板端状态')
            self.connected = False
            self.signature = SIGNATURE
            self.show_limits()
            self.status.set(('连接已关闭；错误：'+self.last_error) if self.last_error else
                            (value+' · '+self.fault_detail if self.fault_detail else value))
            self.log(value)
        elif kind=='reset_done':
            self.resetting = False
            self.latched = False
            self.connected = False
            self.signature = SIGNATURE
            self.show_limits()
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
        for button in (self.connect_button, self.refresh_button, self.build_button):
            button.configure(state='disabled' if busy or self.building or self.resetting else 'normal')
        self.flash_button.configure(state=self.build_button.cget("state"))
        self.edit_button.configure(state='disabled' if self.locked() else 'normal')
        self.build_type.configure(state='disabled' if self.locked() else 'readonly')
        can_record = busy and self.connected and not self.record_pending and not self.closing
        self.record_button.configure(text='停止记录' if self.recording else '开始记录',
                                     state='normal' if can_record else 'disabled')
        self.export_button.configure(state='normal' if self.folder and not busy else 'disabled')
        self.reset_button.configure(state='disabled' if self.building or self.resetting else 'normal')
        self.port.configure(state='disabled' if busy else 'readonly')
        self.disconnect_button.configure(state='normal' if busy else 'disabled')
        self.stop_button.configure(state='normal' if busy else 'disabled')
        n = self.nodes.get(int(self.motor.get()))
        can_control = self.connected and busy and not self.latched and self.health is not None and now-self.health_received<.5
        fsm_fresh = self.fsm is not None and now-self.fsm_received <= FSM_FRESH
        if not fsm_fresh or self.fsm['members'] != self.mask:
            can_control = False
            if fsm_fresh:
                self.fsm_text.set(f"固件不匹配，收到 0x{self.fsm['members']:04X}，需要 Robot14（0x{self.mask:04X}）。控制已禁用。")
        if self.fsm and not fsm_fresh:
            self.fsm_text.set('整机遥测过期，等待板端更新')
        for mode, button in self.mode_buttons.items():
            allowed = can_control and fsm_fresh and mode_allowed(self.fsm, mode, self.requested_mode)
            button.configure(state='normal' if allowed else 'disabled')
        can_control = (can_control and (not self.fsm or fsm_fresh) and
                       manual_allowed(self.fsm, self.requested_mode))
        self.enable_button.configure(state='normal' if can_control and enable_ready(n, now, self.fsm) and (not self.drive_id() or abs(n['v']) <= .1) else 'disabled')
        ready = self.ready_ids(now)
        if not self.mask & CAN3_MASK and tuple(ready) != self.ids:
            ready = []
        reported = self.kd_milli is not None and now - self.kd_received <= FSM_FRESH
        standby = can_control and self.fsm['state'] == 'ZERO_TORQUE'
        editable = standby and tuple(ready) == self.ids and reported
        self.kd_apply.configure(state='normal' if editable else 'disabled')
        if not self.connected:
            hint = '连接后读取板端 Kd'
        elif not reported:
            hint = '等待 Kd 回读，请确认已烧录可调版固件'
        else:
            hint = f'板端 {self.kd_milli/1000:.2f}  ·  '
            if not standby:
                hint += '回到零力矩待机后可调'
            elif tuple(ready) != self.ids:
                hint += f'等待{len(self.ids)}台静止并处于 IDLE'
            elif round(self.kd_slider.get()*1000) != self.kd_milli:
                hint += '滑块值未应用'
            else:
                hint += '复位恢复 0.60' if self.kd_milli else '当前无阻尼力矩'
        if self.kd_status.get() != hint:
            self.kd_status.set(hint)
        running = any(row['phase'] not in ('IDLE','FAULT') for row in self.nodes.values())
        self.drive_combo.configure(state='disabled' if self.connected and running else 'readonly')
        if self.drive_id() and (running or not n or not n.get('native') or (self.fsm and self.fsm.get('rc_owns_modes'))):
            self.enable_button.configure(state='disabled')
        self.enable_all_button.configure(state='normal' if can_control and ready and not self.drive_id() else 'disabled')
        self.apply_button.configure(state='normal' if can_control and fresh(n, now, True) and n.get('drive',0)==self.drive_id() else 'disabled')
        self.disable_button.configure(state='normal' if can_control and n and n['phase'] not in ('IDLE', 'FAULT') else 'disabled')
        text = self.limit_text
        if can_control and fresh(n, now, True) and n.get('position_tracking'):
            text = f"力矩上限 {self.selected_limit:g} Nm  |  " + n['position_tracking']['label']
        if self.limits_label.cget('text') != text:
            self.limits_label.configure(text=text)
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
