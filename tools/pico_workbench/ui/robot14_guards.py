"""Per-axis host limits and arrival settings. No device access."""
import json
import math
import struct
from pathlib import Path
from tempfile import NamedTemporaryFile

from ros_fsm7.position_feedback import DEFAULT_TOLERANCE, PositionFeedback

ROOT = Path.home()/'.config'/'pico-console'/'motion-v1'


SPEED_KEYS = ('mit_speed','csp_speed','velocity','accel','speed','native_speed')


def speed_payload(profile):
    return struct.pack('<6H', *(round(profile[k]*1000) for k in SPEED_KEYS))


def fields(cap):
    vmax = 32.767 if cap == 5 else 13.
    # key, label, unit, minimum, maximum, default
    return (
        ('torque', '力矩上限', 'Nm', 0., cap, cap),
        ('travel', '距使能点行程', 'rad', .01, 1., 1.),
        ('mit_error', 'MIT 位置跟踪误差', 'rad', .005, 1., 1.),
        ('csp_error', 'CSP 位置跟踪误差', 'rad', .005, 1., 1.),
        ('tolerance', '到位容差', 'rad', .001, 1., DEFAULT_TOLERANCE),
        ('stall', '无位移等待', 's', .2, 1.5, 1.5),
        ('speed', 'MIT 反馈速度保护', 'rad/s', .05, vmax, 1.),
        ('mit_speed', 'MIT 指令速度上限', 'rad/s', .001, vmax, 1.),
        ('csp_speed', 'CSP 运动速度', 'rad/s', .001, vmax, .2),
        ('velocity', '速度模式目标上限', 'rad/s', .001, vmax, .3),
        ('accel', '速度模式加速度', 'rad/s²', .001, 20., .5),
        ('native_speed', '速度 / CSP 反馈速度保护', 'rad/s', .05, vmax, .5),
        ('ros_speed', 'ROS 2 MIT 速度上限', 'rad/s', .001, vmax, .2),
    )


def defaults(cap):
    return {key: default for key, *_, default in fields(cap)}


def _check(v, label, low, high):
    if type(v) not in (float, int) or not low <= v <= high or not math.isfinite(v):
        raise ValueError(f'{label}须在 {low:g}–{high:g} 内')


def validate(data, cap):
    if type(data) is not dict or data.keys() != defaults(cap).keys():
        raise ValueError('保护配置字段不完整或版本不匹配')
    for key, label, unit, low, high, _ in fields(cap):
        _check(data[key], label, low, high)
        if key in (*SPEED_KEYS, "ros_speed") and abs(data[key]*1000-round(data[key]*1000)) > 1e-7:
            raise ValueError(f'{label}最多支持三位小数')
    return data


def _upgrade(data, cap):
    # Validate all former fields before merging. A bad value must never be
    # hidden by min(). Reading an old file does not rewrite it.
    if type(data) is dict and data.keys() == {'travel','error','stall','speed','ff','effort','feedback'}:
        for key in ('ff', 'effort', 'feedback'):
            _check(data[key], key, 0 if key == 'ff' else .01, cap)
        data = dict(travel=data['travel'], stall=data['stall'], speed=data['speed'],
                    torque=min(data['ff'], data['effort'], data['feedback']),
                    mit_error=data['error'], csp_error=data['error'],
                    tolerance=DEFAULT_TOLERANCE)
    if type(data) is dict and data.keys() == {'torque','travel','mit_error','csp_error','tolerance','stall','speed'}:
        _check(data['speed'], '反馈速度', .05, 1.)
        data = dict(defaults(cap), **data)
        data['native_speed'] = min(.5,data['speed'])
        data['velocity'] = min(.3,data['speed'])
        data['mit_speed'] = data['speed']
    if type(data) is dict and data.keys() == defaults(cap).keys() - {'ros_speed'}:
        data = dict(data,ros_speed=.2)
    return validate(data, cap)


def load(mid, cap):
    path = ROOT/f'id-{mid}.json'
    try:
        raw = path.read_text(encoding='utf8')
    except FileNotFoundError:
        return defaults(cap)
    return _upgrade(json.loads(raw), cap)


def save(mid, cap, data):
    validate(data, cap)
    ROOT.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile('w', dir=ROOT, delete=False, encoding='utf8') as f:
        json.dump(data, f, indent=2, allow_nan=False)
    Path(f.name).replace(ROOT/f'id-{mid}.json')


class Watch:
    def __init__(self, limits, origin, native=False):
        self.native = native
        self.limits = limits
        self.origin = origin
        self.tracker = PositionFeedback(limits["tolerance"])
        self.since = None

    def check_command(self, values, n):
        p, v, t, kp, kd = (x/1000 for x in values)
        limits = self.limits
        for label, key, val in (
                ('前馈 Nm', 'torque', abs(t)),
                ('估算总力矩 Nm', 'torque', abs(t)+kp*abs(p-n['p'])+kd*abs(v-n['v'])),
                ('MIT 指令速度 rad/s', 'mit_speed', abs(v) if not self.native else 0),
                ('目标行程 rad', 'travel', abs(p-self.origin) if kp else 0),
                ('MIT 位置跟踪误差 rad', 'mit_error', abs(p-n['p']) if kp else 0)):
            if not val <= limits[key]+1e-9:
                raise ValueError(f"{label} {val:.4f} 超过 {limits[key]:g}")

    def observe(self, values, n, now, csp=False):
        limits = self.limits
        p = n['p']
        for key, val in [('travel', abs(p-self.origin)), ('native_speed' if self.native else 'speed', abs(n['v'])),
                         ('torque', abs(n['t']))]:
            if not val <= limits[key]+1e-9:
                label, unit = {'travel': ('距使能点行程', 'rad'), 'speed': ('反馈速度', 'rad/s'),
                               'native_speed': ('原生反馈速度','rad/s'), 'torque': ('反馈力矩', 'Nm')}[key]
                return f"{label} {val:.4f} > {limits[key]:g} {unit}"
        try:
            self.check_command(values, n)
        except ValueError as exc:
            return str(exc)
        # Count progress toward the target, independent of repeated ROS SETs.
        err = values[0]/1000-p
        if csp and abs(err) > limits['csp_error']+1e-9:
            return f"CSP 位置误差 {err:+.3f} rad 超过 {limits['csp_error']:g}"
        if not (csp or values[3]) or abs(err) < .025-1e-9:
            self.since = None
            return
        direction = 1 if err > 0 else -1
        if self.since is None or direction*(p-self.anchor) >= .002-1e-9:
            self.since, self.anchor = now, p
        elif now-self.since >= limits['stall']:
            return f"无有效位移 ≥ {limits['stall']:g} s，位置误差 {err:+.3f} rad"


def editor(parent, mid, model, cap, *, on_saved=None):
    import tkinter as tk
    from tkinter import ttk, messagebox
    win = tk.Toplevel(parent)
    win.title(f'运动保护 · ID {mid} · {model}')
    win.transient(parent)
    win.resizable(False, False)
    box = ttk.Frame(win, padding=20)
    box.pack(fill='both', expand=True)
    ttk.Label(box, text=f'ID {mid}   /   {model}      速度、保护与到位判定',font=('TkDefaultFont',14,'bold')).grid(row=0,column=0,columnspan=4,sticky='w',pady=(0,12))
    for col, title in enumerate(('参数','下次连接值','单位','允许范围')):
        ttk.Label(box,text=title).grid(row=1,column=col,sticky='w',padx=6)
    entries = {}
    for row,(key,label,unit,low,high,_) in enumerate(fields(cap),2):
        field = ttk.Entry(box,width=11)
        entries[key] = field
        for col, widget in enumerate((ttk.Label(box,text=label),field,ttk.Label(box,text=unit),
                                      ttk.Label(box,text=f'{low:g} – {high:g}'))):
            widget.grid(row=row,column=col,sticky='w',padx=6,pady=4)
    def fill(data):
        for key, entry in entries.items():
            entry.delete(0,'end')
            entry.insert(0,str(data[key]))
    def commit():
        try:
            save(mid,cap,{key:float(entry.get()) for key,entry in entries.items()})
        except (OSError,ValueError) as exc:
            messagebox.showerror('保存失败',str(exc),parent=win)
            return
        win.destroy()
        if on_saved:
            on_saved()
        messagebox.showinfo('保护已保存',f'ID {mid} 下次连接时加载。已运行的 ROS 2 桥需重启。',parent=parent)
    ttk.Separator(box).grid(row=15,column=0,columnspan=4,sticky='ew',pady=(10,6))
    ttk.Label(box,wraplength=490,justify='left',text=(
        'C08 使能时下发并核对速度参数。单位精度 0.001。\n'
        'ROS 2 与 MIT 取较低上限。范围按协议设定，反馈越限将停机。\n'
        '力矩上限用于前馈、估算总力矩和反馈力矩。\n'
        '跟踪误差按控制模式检查。到位容差只判断位置精度。\n'
        '普通调试和 ROS 2 共用此设置，保存后下次连接生效。'
    )).grid(row=16,column=0,columnspan=4,sticky='w',pady=(2,14))
    ttk.Button(box,text='恢复默认值',command=lambda:fill(defaults(cap))).grid(row=17,column=0)
    ttk.Button(box,text='取消',command=win.destroy).grid(row=17,column=2)
    ttk.Button(box,text='保存设置',command=commit).grid(row=17,column=3)
    try:
        fill(load(mid,cap))
    except (OSError,ValueError) as exc:
        messagebox.showerror('配置损坏，请重新设置',str(exc),parent=win)
    return win
