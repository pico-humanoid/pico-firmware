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
from robot14_model import (Worker, topology, fresh, enable_ready, target, CAPS, DAMPING, FSM_FRESH,
                           ALL_MASK, BUS_IDS, can_sample, can_window, activity_window,
                           ACTIVITY_DMA_FAULT, ACTIVITY_CEL_SATURATED,
                           MODE_LABELS, enable_seconds, kd_ready, manual_allowed, mode_allowed)


LOGS = tools.ROOT / 'logs'
FIRMWARE = tools.ROOT.parents[1] / 'firmware' / 'PICO_CAN'


def ports():
    return [{'device': p.device, 'name': p.description,
             'kind': 'board' if p.vid == 0x0483 else 'other'}
            for p in sorted(comports(), key=lambda p: p.device)]


def activity_lines(first, last):
    if not last:
        return ['硬件采样 — 未收到同一时刻的 CAN2 采样帧']
    measured = activity_window(first, last)
    if measured:
        peak = '—' if last['peak'] is None else f'{last["peak"]:.1f}%'
        summary = (f'硬件采样 {measured["mean"]:.1f}%　发送 {measured["tx"]:.1f}%　接收 {measured["rx"]:.1f}%'
                   f'　近 1 s 峰值（10 ms） {peak}　{measured["samples"]} 点 / {measured["ms"]} ms')
    elif last['flags'] & ACTIVITY_DMA_FAULT:
        summary = '硬件采样 — DMA 故障'
    elif not first or first['stamp'] == last['stamp']:
        summary = '硬件采样 — 等待下一个计数窗口'
    else:
        summary = '硬件采样 — 窗口无效，请检查采样连续性和 CAN2 状态'
    errors = ('≥' if last['flags'] & ACTIVITY_CEL_SATURATED else '') + str(last['errors'])
    counters = (f'TEC / REC  {last["tec"]} / {last["rec"]}　累计错误 {errors}'
                f'　最近错误码 LEC {last["lec"]}　采样中断 {last["gaps"]} 次　无效 {last["invalid"]} 点')
    return [summary, counters]


class BusRatePanel(ttk.Frame):
    """Read-only board counters and a separate measurement window per bus."""
    def __init__(self, tabs, bus):
        super().__init__(tabs, padding=(8, 4))
        self.bus = bus
        self.ids = BUS_IDS[bus]
        self.samples = deque(maxlen=6)
        self.tabs = tabs
        tabs.add(self, text=f'CAN{bus} 频率与占用率')
        self.status, self.text = tk.StringVar(), tk.StringVar()
        ttk.Label(self, textvariable=self.status).pack(anchor='w')
        ttk.Label(self, textvariable=self.text, justify='left').pack(anchor='w', pady=3)
        self.reset()

    def reset(self):
        self.rate = self.activity = None
        self.received = float('-inf')
        self.samples.clear()
        self.text.set(f'等待 CAN{self.bus} 计数')
        self.status.set('等待板端回读')
        if self.bus == 3:
            self.tabs.tab(self, state='disabled')

    def report(self, value, now):
        self.rate, self.received = value, now

    def refresh(self, now, fsm, live):
        dual = fsm and fsm['members'] == ALL_MASK
        if self.bus == 3:
            self.tabs.tab(self, state='normal' if dual else 'disabled')
        if not live:
            self.activity = None
            self.samples.clear()
            self.text.set(f'等待 CAN{self.bus} 计数')
        if live and self.rate and now - self.received <= FSM_FRESH:
            text = f'板端运行目标 {self.rate["hz"]} Hz/台 · 只读　逐台反馈仅统计 ACTIVE 电机'
        else:
            text = ('FSM14' if dual else 'FSM7') + ' · 等待频率回读' if fsm else '等待板端回读'
        self.status.set(text)

    def show_health(self, health, fsm, nodes, now):
        if self.bus == 3 and (not fsm or fsm['members'] != ALL_MASK):
            return
        sample = can_sample(health, self.rate, self.activity, fsm, nodes, now, self.bus)
        self.activity = None
        if self.samples and (self.samples[-1].hz != sample.hz or self.samples[-1].active != sample.active):
            self.samples.clear()
        self.samples.append(sample)
        first = self.samples[0]
        lines = activity_lines(first.activity, sample.activity) if self.bus == 2 else [
            'CAN3 按收发帧数估算占用率，硬件采样仅用于 CAN2。']
        result = can_window(first.health, health, all(row.neutral for row in self.samples), self.bus)
        if result:
            tx, rx, load = result
            lines.append(f'CAN{self.bus} 提交 {tx:.0f} 帧/s　接收 {rx:.0f} 帧/s　占用率 {load}')
        else:
            lines.append('等待有效帧计数窗口')
        rates = sample.feedback_hz(first)
        if result and rates:
            label = f'ID {self.ids.start}–{self.ids.stop - 1} 反馈（Hz）　'
            lines.append(label + '　'.join('—' if hz is None else f'{hz:.1f}' for hz in rates))
            rate = sample.rate
            lines.append(f'跳过 {rate["missed"]} 个时隙　等待回复或队列忙 {rate["deferred"]} 次'
                         f'　最长反馈间隔 {rate["gap_us"]/1000:.3f} ms')
        self.text.set('\n'.join(lines))


class Robot14Panel:
    def __init__(self, parent=None):
        from appearance import apply_theme
        self.window = tk.Toplevel(parent) if parent else tk.Tk()
        apply_theme(self.window)
        self.window.title('PICO · Robot14 整机可视化调参')
        self.window.geometry('1280x960')
        self.window.minsize(1120, 830)
        if parent:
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
        self.folder = None
        self.recording = self.record_pending = False
        self.history = {i: deque(maxlen=800) for i in range(1, 15)}
        self.events = queue.Queue()
        self.build_thread = None
        self.building = False
        self.resetting = False
        f = ttk.Frame(self.window, padding=(12, 4))
        f.pack(fill='both', expand=True)
        header = ttk.Frame(f)
        header.pack(fill='x')
        ttk.Label(header, text='Robot14 · 整机监视 / MIT 阻抗调参', style='Title.TLabel').pack(side='left')
        self.build_button = ttk.Button(header, text='仅编译', command=self.build)
        self.build_button.pack(side='right')
        self.build_type = ttk.Combobox(header, state='readonly', width=8, values=('Debug', 'Release'))
        self.build_type.current(0)
        self.build_type.pack(side='right', padx=6)
        self.preset = ttk.Combobox(header, state='readonly', width=15,
                                   values=('Robot14-FSM14', 'Robot14-FSM7', 'RcBench'))
        self.preset.current(0)
        self.preset.pack(side='right')
        ttk.Label(f, text='CAN2：RS00 1–3 / RS10P 4–7　 CAN3：RS00 8–10 / RS10P 11–14　'
                  'CAN1：BMS + 电源板（双设备共享总线）', wraplength=1200).pack(anchor='w')
        bar = ttk.Frame(f)
        bar.pack(fill='x', pady=1)
        self.port = ttk.Combobox(bar, state='readonly', width=48)
        self.port.pack(side='left')
        self.refresh_button = ttk.Button(bar, text='刷新串口', command=self.refresh)
        self.refresh_button.pack(side='left', padx=6)
        self.connect_button = ttk.Button(bar, text='连接（只读 / 不复位）', command=self.connect)
        self.connect_button.pack(side='left')
        self.disconnect_button = ttk.Button(bar, text='断开', command=self.disconnect, state='disabled')
        self.disconnect_button.pack(side='left', padx=6)
        self.reset_button = ttk.Button(bar, text='复位开发板（清锁存）', command=self.reset_mcu)
        self.reset_button.pack(side='right', padx=6)
        self.status = tk.StringVar(value='未连接；请先手动烧录本次 Robot14 固件。连接不使能、不复位、不烧录。')
        ttk.Label(f, textvariable=self.status, wraplength=1070).pack(anchor='w', pady=1)
        bar = ttk.Frame(f)
        bar.pack(fill='x')
        ttk.Label(bar, text='整机模式').pack(side='left', padx=(0, 6))
        self.mode_buttons = {}
        for mode, label in MODE_LABELS.items():
            button = ttk.Button(bar, text=label, state='disabled', command=lambda m=mode: self.switch_mode(m))
            button.pack(side='left', padx=2)
            self.mode_buttons[mode] = button
        self.fsm_text = tk.StringVar(value='等待板端状态')
        ttk.Label(bar, textvariable=self.fsm_text, wraplength=680).pack(side='left', padx=8)
        self.kd_milli = self.kd_pending = None
        self.kd_received = 0
        bar = ttk.Frame(f)
        bar.pack(fill='x')
        ttk.Label(bar, text='整组阻尼 Kd  ·  N·m/(rad/s)').pack(side='left')
        self.kd_slider = tk.Scale(bar, orient='horizontal', from_=0, to=.80, resolution=.05,
                                  digits=3, highlightthickness=0, bd=0, width=12,
                                  bg='#f3f6fb', fg='#1c4578', troughcolor='#dbe8fa')
        self.kd_slider.set(.60)
        self.kd_slider.pack(side='left', fill='x', expand=True, padx=10)
        self.kd_apply = ttk.Button(bar, text='应用 Kd', command=self.apply_kd, state='disabled')
        self.kd_apply.pack(side='left')
        self.kd_status = tk.StringVar(value='连接后读取板端 Kd')
        ttk.Label(bar, textvariable=self.kd_status, width=54).pack(side='left', padx=8)
        columns = ('id', 'bus', 'model', 'phase', 'p', 'v', 't', 'temp', 'age', 'target', 'fault')
        table_frame = ttk.Frame(f)
        ttk.Style(self.window).configure('Robot14.Treeview', rowheight=22, font=('Noto Sans CJK SC',9))
        self.table = ttk.Treeview(table_frame, columns=columns, show='headings', height=14, selectmode='browse', style='Robot14.Treeview')
        for key, label, width in zip(columns,
                ('ID', '总线', '型号', '状态', '位置 rad', '速度 rad/s', '转矩 Nm', '温度 °C',
                 '反馈/位置/速度龄 ms', '板端目标 p/v/τ/Kp/Kd', '故障/警告'),
                (36, 55, 65, 105, 80, 85, 80, 65, 140, 230, 100)):
            self.table.heading(key, text=label)
            self.table.column(key, width=width, minwidth=30, stretch=key in ('target', 'fault'))
        for tag, color in [('offline', '#8993a1'), ('idle', '#334660'), ('active', '#107246'), ('fault', '#b42318')]:
            self.table.tag_configure(tag, foreground=color)
        scroll = ttk.Scrollbar(table_frame, command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self.table.pack(fill='both', expand=True)
        for i in range(1, 15):
            bus, model = topology(i)
            self.table.insert('', 'end', iid=str(i), values=(i, f'CAN{bus}', model, '未收到', *(['—']*7)), tags=('offline',))
        self.table.bind('<<TreeviewSelect>>', self.selected)
        control = ttk.LabelFrame(f, text='逐台操作 · 编辑不会发送；选择另一台也不会复制 / 应用目标', padding=(8, 2))
        bar = ttk.Frame(control)
        bar.pack(fill='x')
        self.motor = tk.StringVar(value='1')
        self.motor_combo = ttk.Combobox(bar, textvariable=self.motor, values=[str(i) for i in range(1, 15)],
                                      state='readonly', width=5)
        self.motor_combo.pack(side='left')
        self.motor_combo.bind('<<ComboboxSelected>>', self.selected)
        self.duration = tk.StringVar(value='10')
        ttk.Label(bar, text='逐台使能时长（1–60秒）').pack(side='left', padx=(10, 3))
        ttk.Spinbox(bar, from_=1, to=60, textvariable=self.duration, width=5).pack(side='left')
        ttk.Label(bar, text='使能前请固定并支撑机构，确认空载和独立急停可用。零力矩无法支撑重力负载。').pack(
            side='left', padx=10)
        fields = ttk.Frame(control)
        fields.pack(fill='x', pady=2)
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
        self.enable_button = ttk.Button(bar, text='使能选中（零力矩）', command=self.enable, state='disabled')
        self.enable_button.pack(side='left')
        self.enable_all_button = ttk.Button(bar, text='全部使能（零力矩）', command=self.enable_all,
                                            state='disabled')
        self.enable_all_button.pack(side='left', padx=6)
        self.apply_button = ttk.Button(bar, text='应用目标到选中', command=self.apply, state='disabled')
        self.apply_button.pack(side='left', padx=6)
        ttk.Button(bar, text='草稿清零（不发送）', command=self.zero).pack(side='left')
        self.disable_button = ttk.Button(bar, text='停止选中（可再次使能）', command=self.disable, state='disabled')
        self.disable_button.pack(side='left', padx=6)
        self.stop_button = tk.Button(bar, text='全部锁存停机 · 需复位', bg='#b42318', fg='white',
                                     command=self.stop, state='disabled')
        self.stop_button.pack(side='right')
        tabs = ttk.Notebook(f)
        self.scope = tk.Canvas(tabs, bg='#fafcff', highlightthickness=0, height=150)
        tabs.add(self.scope, text='选中电机曲线（实线反馈 / 虚线板端目标）')
        self.rate_tabs = {bus: BusRatePanel(tabs, bus) for bus in BUS_IDS}
        health_tab = ttk.Frame(tabs, padding=(8, 3))
        tabs.add(health_tab, text='CAN / BMS / 电源板')
        self.health_text = tk.StringVar(value='等待板端健康状态；CAN1 电压仅显示有效字段，不作为自动电源互锁。')
        ttk.Label(health_tab, textvariable=self.health_text, justify='left', wraplength=1150).pack(anchor='nw')
        log_tab = ttk.Frame(tabs)
        tabs.add(log_tab, text='事件与记录')
        self.output = scrolledtext.ScrolledText(log_tab, height=6, state='disabled', font=('DejaVu Sans Mono', 9))
        self.output.pack(fill='both', expand=True)
        foot = ttk.Frame(f)
        # Reserve the controls and plots first. Only the motor table needs to scroll.
        foot.pack(side='bottom', fill='x')
        tabs.pack(side='bottom', fill='both', expand=True, pady=2)
        control.pack(side='bottom', fill='x', pady=2)
        table_frame.pack(fill='x', pady=1)
        self.log_path = tk.StringVar(value='未记录 · 连接后可手动开始记录')
        self.record_button = ttk.Button(foot, text='开始记录', state='disabled', command=self.toggle_recording)
        self.record_button.pack(side='left', padx=4)
        self.export_button = ttk.Button(foot, text='导出本次 CSV', state='disabled', command=self.export_csv)
        self.export_button.pack(side='right')
        ttk.Label(foot, textvariable=self.log_path, wraplength=810).pack(side='left')
        self.refresh()
        self.window.protocol('WM_DELETE_WINDOW', self.close)
        self.timer = self.window.after(40, self.poll)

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

    def connect(self):
        if self.busy() or self.building: return
        if not 0 <= self.port.current() < len(self.ports): return
        self.nodes.clear()
        for panel in self.rate_tabs.values():
            panel.reset()
        self.fsm = self.requested_mode = None
        self.kd_milli = self.kd_pending = None
        self.fsm_text.set('等待板端状态')
        for history in self.history.values(): history.clear()
        self.health = None
        self.health_received = 0
        self.last_error = None
        self.latched = False
        self.connected = False
        self.folder = None
        self.recording = self.record_pending = False
        self.log_path.set('未记录 · 连接后可手动开始记录')
        self.worker = Worker(self.ports[self.port.current()]['device'], LOGS)
        self.worker.start()
        self.status.set('连接中：验证 Robot14 版本与保护签名；未发使能命令。')

    def disconnect(self):
        if self.worker:
            self.worker.close()
            self.status.set('正在关闭；若存在受控电机，先请求全部锁存停机并等待确认。')

    def update_rate(self, now):
        live = self.connected and now - self.health_received <= FSM_FRESH
        for panel in self.rate_tabs.values():
            panel.refresh(now, self.fsm, live)

    def apply_kd(self):
        if self.worker and self.connected and self.kd_apply.instate(['!disabled']):
            self.worker.submit('kd', round(self.kd_slider.get() * 1000))

    def update_kd(self, now, can_control):
        reported = self.kd_milli is not None and now - self.kd_received <= FSM_FRESH
        ready = can_control and kd_ready(self.fsm, self.nodes, now)
        editable = reported and ready and self.kd_pending is None
        self.kd_apply.configure(state='normal' if editable else 'disabled')
        if not self.connected:
            hint = '连接后读取板端 Kd'
        elif self.kd_pending is not None:
            hint = f'等待板端确认 Kd = {self.kd_pending/1000:.2f}'
        elif not reported:
            hint = '等待 Kd 回读，请确认已烧录可调版固件'
        else:
            hint = f'板端 {self.kd_milli/1000:.2f}  ·  '
            if self.kd_milli == 0:
                hint += '无阻尼力矩  ·  '
            if not ready:
                hint += '零力矩待机且全组 IDLE 后可调'
            elif round(self.kd_slider.get() * 1000) != self.kd_milli:
                hint += '滑块值未应用'
            else:
                hint += '复位恢复 0.60'
        if self.kd_status.get() != hint:
            self.kd_status.set(hint)

    def confirm_motion(self, title, details):
        worker = self.worker
        if not worker or not self.connected or self.latched:
            return False
        if not messagebox.askyesno(title, details + '\n\n已固定并支撑机构、确认空载和独立急停可用，继续执行？',
                                   default=messagebox.NO, parent=self.window):
            return False
        return self.worker is worker and self.connected and not self.latched

    def switch_mode(self, mode):
        worker = self.worker
        if not worker or not self.connected or not mode_allowed(self.fsm, mode, self.requested_mode):
            return
        if mode == DAMPING:
            if self.kd_pending is not None:
                return
            ids = '、'.join(str(i) for i in range(1, 15) if self.fsm['members'] & (1 << (i-1)))
            kd_text = ''
            if self.kd_milli is not None:
                if time.monotonic() - self.kd_received > FSM_FRESH:
                    self.status.set('Kd 回读过期，请等待板端更新。')
                    return
                kd_text = f'板端 Kd = {self.kd_milli/1000:.2f}。'
                if self.kd_milli == 0:
                    kd_text += '电机将使能，当前无阻尼力矩。'
                if round(self.kd_slider.get() * 1000) != self.kd_milli:
                    kd_text += '滑块值未应用，本次使用板端值。'
                kd_text += '\n'
            if not self.confirm_motion('切换到整组阻尼', kd_text + f'将撤销调试目标，成员 ID {ids} 将进入阻尼模式。\n'
                    '调试模式下允许转动中接管，并会使能待机成员。\n'
                    '本窗口将持续续约。点击“零力矩待机”可请求整组失能。'):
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
        self.zero()
        if self.worker and self.connected: self.worker.submit('select', int(self.motor.get()))

    def ready_ids(self, now):
        return [i for i in range(1, 15) if enable_ready(self.nodes.get(i), now, self.fsm)]

    def enable(self, group=False):
        try:
            seconds = enable_seconds(self.duration.get())
        except ValueError:
            messagebox.showerror('时长', '使能时长须为 1–60 秒。', parent=self.window)
            return
        if group:
            ids = self.ready_ids(time.monotonic())
            if not ids:
                self.status.set('没有可使能的电机，请检查成员状态和反馈。')
                return
            text = '、'.join(f'ID{i}' for i in ids)
        else:
            ids = int(self.motor.get())
            bus, model = topology(ids)
            text = f'CAN{bus} / {model} / ID{ids}'
        if self.confirm_motion('全部使能确认' if group else '逐台使能确认',
                f'{text}\n以零力矩进行 MIT 握手并使能，每台 {seconds:g} 秒后自动停机。\n'
                '调试模式允许转动中使能。零力矩无法支撑重力负载。'):
            self.worker.alive()
            self.worker.submit('enable_all' if group else 'enable', ids, seconds)
            self.status.set(f'已提交使能请求，等待 {text} 返回 ACTIVE。')

    def enable_all(self):
        self.enable(group=True)

    def apply(self):
        if not self.connected or self.latched or not self.worker: return
        try:
            values = tuple(float(v.get()) for v in self.values)
            target(values)
        except (ValueError, OverflowError) as exc:
            messagebox.showerror('目标无效', str(exc), parent=self.window)
            return
        self.worker.submit('apply', int(self.motor.get()), values)

    def disable(self):
        if self.worker: self.worker.submit('disable', int(self.motor.get()))

    def stop(self):
        if self.worker:
            self.worker.submit('stop')
            self.status.set('已请求全部锁存停机；以板端 stop_pending 与实际停稳为准。')

    def reset_mcu(self):
        """Explicit SWD reset; clears the latched stop. Never reflashes."""
        if self.building or self.resetting:
            return
        if not messagebox.askyesno('复位开发板',
                '复位会立即停止 MCU。\n'
                '复位会中断控制通信，电机未必立即停稳。\n'
                '请先支撑机构、确认急停可用，再复位。\n\n'
                '复位清除锁存并重新启动固件，整组阻尼 Kd 恢复 0.60。确认复位？',
                default=messagebox.NO, parent=self.window):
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

    def build(self):
        if self.busy() or self.building: return
        preset = self.preset.get()
        if self.build_type.get() == 'Release':
            preset += '-Release'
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
        for mid in range(1, 15):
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
        if kind=='info':
            self.connected = True
            self.status.set(f"Robot14 验证通过 · UID {value['uid']} · 160MHz · 已连接，等待操作。")
        elif kind=='fsm':
            self.fsm, self.fsm_received = value, time.monotonic()
            target = f" → {value['target']}（等待确认）" if value['pending'] else ''
            source = '遥控器 CH5 已接管　' if value.get('rc_owns_modes') else ''
            self.fsm_text.set(f"{source}整机 {value['state']}{target}　确认掩码 0x{value['acks']:04X} / "
                              f"0x{value['members']:04X}　整组失能反馈{'已确认' if value['stopped'] else '未确认'}")
        elif kind=='mode_request':
            self.requested_mode = value
        elif kind=='rate':
            self.rate_tabs[value['bus']].report(value, time.monotonic())
        elif kind=='activity':
            self.rate_tabs[2].activity = value
        elif kind=='kd':
            if self.kd_milli is None:
                self.kd_slider.set(value / 1000)
            self.kd_milli, self.kd_received = value, time.monotonic()
        elif kind=='kd_pending':
            self.kd_pending = value
        elif kind=='node':
            self.nodes[value['id']] = value
            self.history[value['id']].append(value)
        elif kind=='state':
            self.health = value
            self.health_received = time.monotonic()
            fsm = self.fsm if self.health_received - self.fsm_received <= FSM_FRESH else None
            for panel in self.rate_tabs.values():
                panel.show_health(value, fsm, self.nodes, self.health_received)
            self.latched = value['latched']
            if self.latched:
                self.status.set(f"全部锁存停机；待停机确认掩码 0x{value['stop_pending']:04X}（0=已收到停机反馈）；人工确认安全后复位才可再使能。")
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
            self.folder = value if kind == 'saved' else None
            label = {'recording': '记录中', 'saved': '已保存', 'record_error': '记录失败'}[kind]
            self.log_path.set(f'{label} · {value}')
            self.log(self.log_path.get())
        elif kind=='closed':
            self.recording = self.record_pending = False
            for panel in self.rate_tabs.values():
                panel.reset()
            self.fsm = self.requested_mode = None
            self.kd_milli = self.kd_pending = None
            self.fsm_text.set('等待板端状态')
            self.connected = False
            self.status.set(('连接已关闭；错误：'+self.last_error) if self.last_error else value)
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
        busy = self.busy()
        for button in (self.connect_button, self.refresh_button, self.build_button):
            button.configure(state='disabled' if busy or self.building else 'normal')
        for combo in (self.preset, self.build_type):
            combo.configure(state='disabled' if busy or self.building else 'readonly')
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
        if self.fsm and not fsm_fresh:
            self.fsm_text.set('整机遥测过期，等待板端更新')
        self.update_kd(now, can_control and fsm_fresh and not self.requested_mode)
        self.update_rate(now)
        for mode, button in self.mode_buttons.items():
            allowed = can_control and fsm_fresh and mode_allowed(self.fsm, mode, self.requested_mode)
            if mode == DAMPING and self.kd_pending is not None:
                allowed = False
            button.configure(state='normal' if allowed else 'disabled')
        can_control = (can_control and (not self.fsm or fsm_fresh) and
                       manual_allowed(self.fsm, self.requested_mode))
        ready = self.ready_ids(now)
        self.enable_button.configure(state='normal' if can_control and int(self.motor.get()) in ready else 'disabled')
        self.enable_all_button.configure(state='normal' if can_control and ready else 'disabled')
        self.apply_button.configure(state='normal' if can_control and fresh(n, now, True) else 'disabled')
        self.disable_button.configure(state='normal' if can_control and n and n['phase'] not in ('IDLE', 'FAULT') else 'disabled')
        self.update_table(now)
        if int(now*5)!=getattr(self, '_last_draw', -1):
            self.draw(now)
            self._last_draw = int(now*5)
        if self.closing and not busy and not self.building:
            self.destroy()
            return
        self.timer = self.window.after(40, self.poll)

    def close(self):
        self.closing = True
        if self.busy(): self.disconnect()
        elif not self.building: self.destroy()

    def destroy(self):
        self.closed = True
        try: self.window.after_cancel(self.timer)
        except tk.TclError: pass
        parent = self.window.master
        self.window.destroy()
        if parent:
            try: parent.grab_set()
            except tk.TclError: pass


if __name__ == '__main__':
    panel = Robot14Panel()
    panel.window.mainloop()
