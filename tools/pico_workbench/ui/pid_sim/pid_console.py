#!/usr/bin/python3
"""ROS 2 operator console. Every curve sample comes from board PID2/PID3 telemetry."""
import csv
import json
import math
import os
from pathlib import Path
import queue
import shutil
import signal
import subprocess
import threading
import time
from collections import deque
from datetime import datetime
import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox, filedialog
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import Log
from std_msgs.msg import String, UInt32MultiArray
from pico_interfaces.msg import MitCommand, MitCommands
from serial.tools import list_ports
from sensor_msgs.msg import JointState
from rosidl_runtime_py.convert import message_to_ordereddict

MODE_LABELS={'位置PID':'POSITION','零力矩':'ZERO','阻尼':'DAMPING','完整MIT':'MIT','速度PI':'SPEED'}
TRAVEL_LABELS={'有限行程':'LIMITED','连续旋转':'CONTINUOUS'}
ROOT=Path(__file__).resolve().parent
COLS=('t_ms','applied','slot','target','position','error','velocity','effort','kp','ki','kd',
      'load','p_term','i_term','d_term','integral','control_steps','tx_dropped','crc_errors','header_resyncs','mode','enabled','fault','rejected','last_reject','speed_target','speed_reference','tau_ff','acceleration','speed_travel','at_limit')

class RosLink(Node):
    def __init__(self,events):
        super().__init__('pid_sim_console');self.events=events;self.inspector=False;self.inspect_subs=[]
        self.commands=self.create_publisher(MitCommands,'/mit_commands',qos_profile_sensor_data)
        self.configs=self.create_publisher(String,'/pid_sim/config',10)
        self.controls=self.create_publisher(String,'/pid_sim/control',10)
        self.heartbeats=self.create_publisher(UInt32MultiArray,'/pid_sim/heartbeat',10)
        self.owned_slots=set();self.lease_lock=threading.Lock();self.last_state_time=0;self.ui_alive=time.monotonic()
        self.create_timer(.2,self.beat)
        self.create_subscription(String,'/pid_sim/state',self.state,qos_profile_sensor_data)
        self.create_subscription(Log,'/rosout',self.log,10)
    def state(self,msg):
        try:
            state=json.loads(msg.data);self.last_state_time=time.monotonic();self.events.put_nowait(('state',state))
            self.observe('/pid_sim/state',state)
        except (ValueError,queue.Full):pass
    def own(self,slot,enabled):
        with self.lease_lock:
            if enabled:self.owned_slots.add(slot)
            else:self.owned_slots.discard(slot)
    def beat(self):
        if time.monotonic()-self.last_state_time>.75 or time.monotonic()-self.ui_alive>.75:return
        with self.lease_lock:slots=sorted(self.owned_slots)
        if slots:self.heartbeats.publish(UInt32MultiArray(data=slots))
    def release_all(self):
        with self.lease_lock:slots=list(self.owned_slots);self.owned_slots.clear()
        for slot in slots:self.controls.publish(String(data=json.dumps(dict(slot=slot,action='DISABLE'))))
    def observe(self,topic,payload):
        if not self.inspector:return
        record=dict(time=datetime.now().strftime('%H:%M:%S.%f')[:-3],topic=topic,event='ROS_OBSERVED',message=payload)
        try:self.events.put_nowait(('ros_message',record))
        except queue.Full:pass
    def inspect_message(self,topic,msg):
        if isinstance(msg,String):
            try:payload=json.loads(msg.data)
            except ValueError:payload={'data':msg.data}
        else:payload=message_to_ordereddict(msg)
        self.observe(topic,payload)
    def enable_inspector(self):
        if self.inspector:return
        self.inspector=True
        for topic,kind,qos in [('/mit_commands',MitCommands,qos_profile_sensor_data),('/pid_sim/config',String,10),('/pid_sim/control',String,10),('/pid_sim/heartbeat',UInt32MultiArray,10),('/joint_states',JointState,qos_profile_sensor_data)]:
            self.inspect_subs.append(self.create_subscription(kind,topic,lambda msg,t=topic:self.inspect_message(t,msg),qos))
    def disable_inspector(self):
        self.inspector=False
        for sub in self.inspect_subs:self.destroy_subscription(sub)
        self.inspect_subs.clear()
    def log(self,msg):
        if msg.name=='pid_sim_bridge':
            try:self.events.put_nowait(('roslog',msg.msg))
            except queue.Full:pass

class Plot(tk.Canvas):
    def __init__(self,parent,title,series,unit):
        super().__init__(parent,bg='#101b2d',highlightthickness=0,height=200)
        self.title=title;self.series=series;self.unit=unit
    def draw(self,samples,window):
        self.delete('all');w=self.winfo_width();h=self.winfo_height()
        if w<100:return
        left,right,top,bottom=82,w-20,59,h-28
        self.create_text(15,19,text=self.title+'  '+self.unit,anchor='w',fill='#e4edf8',font=('Sans',12,'bold'))
        for i,(key,label,color) in enumerate(self.series):
            self.create_text(w-14-i*115,42,text=label,anchor='e',fill=color,font=('Sans',10))
        if not samples:
            self.create_text(w/2,h/2,text='等待开发板反馈',fill='#91a6c3',font=('Sans',12));return
        end=samples[-1]['t_ms']/1000;start=max(0,end-window)
        view=[s for s in samples if s['t_ms']/1000>=start]
        values=[s[key] for s in view for key,_,_ in self.series]
        lo=min(values+[0]);hi=max(values+[0]);span=max(hi-lo,0.1)
        lo-=span*.12;hi+=span*.12
        for i in range(5):
            y=top+(bottom-top)*i/4;v=hi-(hi-lo)*i/4
            self.create_line(left,y,right,y,fill='#26364e')
            self.create_text(left-7,y,text=f'{v:.2g}',anchor='e',fill='#9eb1ca')
        for i in range(5):
            x=left+(right-left)*i/4
            self.create_text(x,bottom+17,text=f'{start+window*i/4:.1f}s',fill='#9eb1ca')
        for key,_,color in self.series:
            points=[]
            for s in view:
                x=left+(s['t_ms']/1000-start)/window*(right-left)
                y=bottom-(s[key]-lo)/(hi-lo)*(bottom-top)
                points.extend((x,y))
            if len(points)>=4:self.create_line(*points,fill=color,width=2)

class Console:
    def __init__(self,root):
        self.ros_window=None;self.show_ros=tk.BooleanVar(master=root,value=False)
        self.root=root;root.title('PICO · 板端 PID 模拟电机实验');root.geometry('1320x1020');root.minsize(1100,900)
        self.events=queue.Queue(maxsize=6000);self.node=RosLink(self.events)
        def spin():
            from rclpy.executors import ExternalShutdownException
            try:rclpy.spin(self.node)
            except ExternalShutdownException:pass
        self.thread=threading.Thread(target=spin,daemon=True);self.thread.start()
        self.samples=deque(maxlen=4000);self.last=None;self.last_received=0;self.last_log=0
        self.process=None;self.tool_process=None;self.closing=False;self.stop_deadline=None;self.paused=False
        self.last_rejected=None;self.requested_mode=tk.StringVar(value='位置PID');self.requested_travel=tk.StringVar(value='有限行程');self.plot_profile=None
        self.last_applied=None;self.status=tk.StringVar(value='未连接 · 请先烧录 PID3 固件')
        self.values={k:tk.StringVar(value=v) for k,v in [('slot','0'),('target','0.5'),('kp','6'),('ki','2'),('kd','0.9'),('load','0'),('speed','0.5'),('ff','0'),('acceleration','1')]}
        self.port=tk.StringVar(value='/dev/ttyACM0');self.window=tk.StringVar(value='20')
        session=datetime.now().strftime('%Y%m%d-%H%M%S-%f');log_root=ROOT.parents[1]/'logs/pid_sim';log_root.mkdir(parents=True,exist_ok=True)
        self.csv_path=log_root/f'pid_{session}.csv';self.log_path=log_root/f'pid_{session}.log'
        self.csv_file=self.csv_path.open('w',newline='');self.writer=csv.DictWriter(self.csv_file,fieldnames=COLS);self.writer.writeheader()
        self.log_file=self.log_path.open('w');self.build_ui()
        self.log('本实验反馈来源：开发板上的模拟电机；PID 和动力学均在 G474 执行。')
        self.log('模型 J=0.08 kg·m²，阻尼=0.12 N·m·s/rad，限矩 ±1.5 N·m；不是实物电机参数辨识。')
        self.log('开始前关闭旧 mcu_driver 和串口采集；当前界面使用独立 pid_sim_bridge。')
        self.log(f'完整数据自动保存：{self.csv_path}')
        self.log('PID3：上电默认失能。切换模式 → 使能 → 下发目标；GUI每200ms发送心跳，板端1秒超时失能。')
        self.refresh_ports();self.poll_id=root.after(100,self.poll);root.protocol('WM_DELETE_WINDOW',self.close)
    def build_ui(self):
        if not __package__:
            import sys
            sys.path.insert(0,str(ROOT.parent))
        import lab_style as lab
        lab.header(self.root,'板端模拟电机 · 多模式 PID','模拟反馈  /  ROS 2')
        outer=ttk.Frame(self.root,padding=(14,7));outer.pack(fill='both',expand=True)
        self.subtitle=tk.StringVar(value='Ubuntu 发布目标 / G474 执行 PID 与电机模型 / ROS 2 回传波形与日志')
        ttk.Label(outer,textvariable=self.subtitle,style='Info.Lab.TLabel').pack(fill='x',pady=(0,7))
        bar=ttk.Frame(outer);bar.pack(fill='x')
        ttk.Label(bar,text='开发板串口').pack(side='left')
        self.ports=ttk.Combobox(bar,textvariable=self.port,width=26);self.ports.pack(side='left',padx=6)
        ttk.Button(bar,text='刷新',command=self.refresh_ports).pack(side='left')
        connect_button=ttk.Button(bar,text='连接 / 启动 ROS 2 驱动',command=self.connect)
        connect_button.pack(side='left',padx=6)
        ttk.Button(bar,text='断开驱动',command=self.stop).pack(side='left')
        status_line=ttk.Frame(outer);status_line.pack(fill='x',pady=7)
        ttk.Label(status_line,textvariable=self.status,foreground='#176a8a').pack(side='left')
        ttk.Checkbutton(status_line,text='显示 ROS 2 通信窗口',variable=self.show_ros,command=self.toggle_ros).pack(side='right',padx=8)
        tools=ttk.Frame(outer);tools.pack(fill='x',pady=(0,7))
        ttk.Button(tools,text='编译 PID 固件',command=lambda:self.tool('build.sh')).pack(side='left',padx=(0,6))
        ttk.Button(tools,text='烧录 PID 固件',command=lambda:self.tool('flash.sh')).pack(side='left')
        ttk.Label(tools,text='先编译 → 烧录 → 连接；首次使用必须更换旧 McuSim 固件',foreground='#52647d').pack(side='left',padx=12)
        modes=ttk.Frame(outer);modes.pack(fill='x',pady=(0,6))
        ttk.Label(modes,text='控制模式').pack(side='left')
        ttk.Combobox(modes,textvariable=self.requested_mode,values=tuple(MODE_LABELS),state='readonly',width=12).pack(side='left',padx=6)
        self.control_buttons=[]
        for label,command in [('切换模式',self.change_mode),('使能',self.enable),('失能',self.disable)]:
            button=ttk.Button(modes,text=label,command=command,state='disabled');button.pack(side='left',padx=4);self.control_buttons.append(button)
        ttk.Label(modes,text='心跳超时1秒 → 失能；失能后模型自然滑行',foreground='#52647d').pack(side='left',padx=10)
        travel=ttk.Frame(outer);travel.pack(fill='x',pady=(0,6))
        ttk.Label(travel,text='速度模式行程').pack(side='left')
        self.travel_choice=ttk.Combobox(travel,textvariable=self.requested_travel,values=tuple(TRAVEL_LABELS),state='disabled',width=12)
        self.travel_choice.pack(side='left',padx=6)
        self.travel_button=ttk.Button(travel,text='应用行程类型',command=self.apply_travel,state='disabled');self.travel_button.pack(side='left')
        self.travel_status=tk.StringVar(value='板端确认：等待 PID3；切换须先失能，位置坐标归零，保留速度')
        ttk.Label(travel,textvariable=self.travel_status,foreground='#52647d').pack(side='left',padx=8)
        params=ttk.LabelFrame(outer,text='槽位和控制参数（模拟电机）',padding=5);params.pack(fill='x')
        for col,(key,label,width) in enumerate([('slot','槽位 0–31',5),('target','目标 rad',7),('kp','Kp',6),('ki','Ki',6),('kd','Kd',6),('load','负载 N·m',7)]):
            ttk.Label(params,text=label).grid(row=0,column=col*2,padx=(0,4))
            ttk.Entry(params,textvariable=self.values[key],width=width).grid(row=0,column=col*2+1,padx=(0,12))
        for col,(key,label,width) in enumerate([('speed','目标速度 rad/s',7),('ff','MIT前馈 N·m',7),('acceleration','速度加速度 rad/s²',7)]):
            ttk.Label(params,text=label).grid(row=1,column=col*4,columnspan=2,pady=(6,0),sticky='w')
            ttk.Entry(params,textvariable=self.values[key],width=width).grid(row=1,column=col*4+2,pady=(6,0),sticky='w')
        actions=ttk.Frame(outer);actions.pack(fill='x',pady=6)
        self.send_buttons=[]
        for label,fn in [('应用 PID / 负载',self.configure),('发送当前模式目标',self.send),('＋0.5 rad',lambda:self.preset(.5)),('−0.5 rad',lambda:self.preset(-.5)),('回到 0 rad',lambda:self.preset(0))]:
            b=ttk.Button(actions,text=label,command=fn,state='disabled');b.pack(side='left',padx=(0,6));self.send_buttons.append(b)
        ttk.Label(actions,text='视野 s').pack(side='left',padx=(8,3))
        ttk.Combobox(actions,textvariable=self.window,values=('10','20','60'),state='readonly',width=4).pack(side='left')
        ttk.Button(actions,text='暂停 / 继续绘图',command=self.pause).pack(side='left',padx=6)
        ttk.Button(actions,text='导出 CSV',command=self.export).pack(side='right')
        self.readout=tk.StringVar(value='实际值：等待板端反馈');ttk.Label(outer,textvariable=self.readout,font=('Sans',11,'bold')).pack(anchor='w',pady=(0,7))
        log_area=ttk.Frame(outer);log_area.pack(side='bottom',fill='x',pady=(8,0))
        ttk.Label(log_area,text='运行日志 · 原始 PID 采样自动保存到 CSV',font=('Sans',11,'bold')).pack(anchor='w',pady=(0,3))
        self.text=scrolledtext.ScrolledText(log_area,height=4,wrap='word',font=('Monospace',10),state='disabled');self.text.pack(fill='x')
        lab.finish(outer,lead=(connect_button,),stop=(self.control_buttons[2],),logs=(self.text,))
        grid=ttk.Frame(outer,style='Lab.TFrame');grid.pack(fill='both',expand=True)
        self.plots=[Plot(grid,'位置跟踪',[('target','板端目标','#fbbf24'),('position','模拟位置','#35d8d0')],'rad'),
                    Plot(grid,'控制误差（随模式）',[('error','误差','#fb8e96')],'rad / rad/s'),
                    Plot(grid,'模拟角速度',[('velocity','速度','#7cb5ff'),('speed_target','速度目标','#fbbf24'),('speed_reference','斜坡参考','#b69bff')],'rad/s'),
                    Plot(grid,'控制力矩与 PID 分量',[('effort','输出','#35d8d0'),('p_term','P','#fbbf24'),('i_term','I','#b69bff'),('d_term','D','#fb8e96')],'N·m')]
        for i,p in enumerate(self.plots):p.grid(row=i//2,column=i%2,sticky='nsew',padx=3,pady=3)
        for i in range(2):grid.rowconfigure(i,weight=1);grid.columnconfigure(i,weight=1)
        self.update_plot_profile('POSITION','LIMITED')
    def update_plot_profile(self,mode,travel='LIMITED'):
        profile=(mode,travel)
        if profile==self.plot_profile:return
        self.plot_profile=profile
        def series(*items):return list(items)
        actual=('position','实际位置','#35d8d0');target=('target','目标位置','#fbbf24')
        velocity=('velocity','实际速度','#7cb5ff');speed=('speed_target','目标速度','#fbbf24')
        torque=('effort','实际输出','#35d8d0');load=('load','外部负载','#fb8e96')
        zero=('zero','零参考','#fbbf24');err=('error','控制误差','#fb8e96')
        pt=('p_term','P','#fbbf24');it=('i_term','I','#b69bff');dt=('d_term','D','#fb8e96')
        position_plot=('实际位置',series(actual),'rad')
        if mode=='POSITION':
            specs=[('位置跟踪',series(target,actual),'rad'),('位置误差',series(err),'rad'),
                   ('实际角速度',series(velocity),'rad/s'),('位置 PID 力矩',series(torque,pt,it,dt),'N·m')]
        elif mode=='SPEED':
            angle=('position','累计角度' if travel=='CONTINUOUS' else '实际位置','#35d8d0')
            bounds=[] if travel=='CONTINUOUS' else [('position_min','下限 −12.57','#fb8e96'),('position_max','上限 ＋12.57','#fbbf24')]
            specs=[('速度跟踪',series(speed,('speed_reference','斜坡参考','#b69bff'),velocity),'rad/s'),
                   ('速度误差：斜坡参考 − 实际速度',series(err),'rad/s'),
                   ('连续旋转 · 累计角度' if travel=='CONTINUOUS' else '有限行程 · 位置与边界',series(angle,*bounds),'rad'),
                   ('速度 PI 力矩',series(torque,pt,it),'N·m')]
        elif mode=='MIT':
            specs=[('MIT 位置跟踪',series(target,actual),'rad'),('MIT 速度参考与反馈',series(speed,velocity),'rad/s'),
                   ('MIT 位置误差',series(err),'rad'),('MIT 力矩组成',series(torque,pt,dt,('tau_ff','前馈','#b69bff')),'N·m')]
        elif mode=='DAMPING':
            specs=[('阻尼减速：零目标速度',series(velocity,zero),'rad/s'),('阻尼力矩',series(torque,dt),'N·m'),
                   position_plot,('输出力矩与外部负载',series(torque,load),'N·m')]
        else:
            specs=[('零力矩 · 自然滑行速度',series(velocity),'rad/s'),position_plot,
                   ('零主动输出力矩',series(torque,zero),'N·m'),('外部负载',series(load),'N·m')]
        for plot,(title,curves,unit) in zip(self.plots,specs):plot.title=title;plot.series=curves;plot.unit=unit

    def apply_travel(self):
        try:
            self.check_ready();config,_=self.parameters()
            if not self.last.get('travel_supported'):raise ValueError('行程选择需要 PID3 固件，请先编译并烧录')
            if self.last['slot']!=config['slot'] or self.last['mode']!='SPEED':raise ValueError('请先切换到目标槽位的速度模式并等待反馈')
            if self.last['enabled']:raise ValueError('请先失能再切换行程类型')
            config['speed_travel']=TRAVEL_LABELS[self.requested_travel.get()]
            self.node.configs.publish(String(data=json.dumps(config)))
            self.log('已请求行程类型 '+self.requested_travel.get()+'；类型变化时位置坐标归零、保留实际速度、清除旧目标。等待板端确认。')
        except (ValueError,KeyError,TypeError) as e:self.log('未发送：'+str(e))

    def toggle_ros(self):
        if self.show_ros.get():
            if self.ros_window and not self.ros_window.closed:self.ros_window.root.lift();return
            try:
                from .ros_inspector import RosInspector
            except ImportError:
                from ros_inspector import RosInspector
            self.ros_window=RosInspector(self)
        elif self.ros_window:self.ros_window.close()
    def log(self,message):
        text=f'[{datetime.now():%H:%M:%S}] {message}\n';self.log_file.write(text);self.log_file.flush()
        self.text.configure(state='normal');self.text.insert('end',text)
        if int(self.text.index('end-1c').split('.')[0])>1200:self.text.delete('1.0','200.0')
        self.text.see('end');self.text.configure(state='disabled')
    def refresh_ports(self):
        ports=sorted(p.device for p in list_ports.comports() if p.vid is not None or p.device.startswith(('/dev/ttyACM','/dev/ttyUSB')));self.ports['values']=ports
        if ports and self.port.get() not in ports:self.port.set(ports[0])
    def connect(self):
        if self.process and self.process.poll() is None:
            self.log('当前驱动已运行。');return
        if time.monotonic()-self.last_received<2:
            self.log('已经收到外部驱动的板端数据，可直接操作。');return
        if self.tool_process and self.tool_process.poll() is None:
            self.log('请等待编译或烧录任务完成。');return
        port=self.port.get().strip()
        if not port:self.log('请选择开发板串口。');return
        self.log(f'启动 ROS 2 串口桥接：{port}，115200。')
        self.process=subprocess.Popen(['ros2','run','pico_ros2','pid_sim_bridge','--ros-args','-p',f'port:={port}'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,start_new_session=True,env=os.environ.copy())
        process=self.process
        def output():
            for line in process.stdout:
                self.events.put(('log',line.rstrip()))
            self.events.put(('log',f'ROS 2 驱动退出，code={process.wait()}'))
        threading.Thread(target=output,daemon=True).start()
    def tool(self,script):
        if self.tool_process and self.tool_process.poll() is None:
            self.log('编译或烧录任务正在运行，请等待。');return
        if self.process and self.process.poll() is None:
            self.log('请先点击“断开驱动”，等待退出后再编译或烧录。');return
        if time.monotonic()-self.last_received<2:
            self.log('仍有外部驱动运行，请在其终端 Ctrl+C 释放串口后再试。');return
        self.log('开始任务：'+script)
        process=subprocess.Popen(['/bin/bash',str(ROOT/script)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        self.tool_process=process
        def output():
            for line in process.stdout:self.events.put(('log',line.rstrip()))
            code=process.wait()
            self.events.put(('log',f'{script} 完成，退出码 {code}。'+('成功。' if code==0 else '失败，请查看上方错误。')))
        threading.Thread(target=output,daemon=True).start()
    def stop(self):
        self.node.release_all()
        if self.process and self.process.poll() is None:
            os.killpg(self.process.pid,signal.SIGINT);self.stop_deadline=time.monotonic()+3;self.log('正在断开本界面启动的驱动；已请求失能；若请求未送达，板端心跳超时后失能。')
        else:self.log('本界面没有运行中的驱动；外部终端启动的驱动需在对应终端 Ctrl+C。')
    def parameters(self):
        from scripts.pid_sim_protocol import config_payload
        slot=int(self.values['slot'].get());config=dict(slot=slot,**{k:float(self.values[k].get()) for k in ('kp','ki','kd','load','acceleration')})
        config_payload(config);target=float(self.values['target'].get())
        if not math.isfinite(target) or not -3<=target<=3:raise ValueError('界面位置目标范围为 −3 到 ＋3 rad')
        return config,target
    def check_ready(self):
        if not self.last or time.monotonic()-self.last_received>2:raise ValueError('没有新鲜的板端反馈，请检查连接和固件')
    def control(self,action):
        self.check_ready();slot=int(self.values['slot'].get())
        if not 0<=slot<32:raise ValueError('槽位范围0..31')
        mode=MODE_LABELS[self.requested_mode.get()]
        if action=='ENABLE' and (self.last['slot']!=slot or self.last['mode']!=mode):raise ValueError('请先切换模式，等待板端模式回传后再使能')
        self.node.controls.publish(String(data=json.dumps(dict(slot=slot,action=action,mode=mode))))
        if action=='ENABLE':self.node.own(slot,True)
        if action=='DISABLE':self.node.own(slot,False)
        self.log(f'已发布 {action}：槽位{slot} 模式{mode}，等待板端确认。')
    def change_mode(self):
        try:self.control('MODE')
        except (ValueError,KeyError) as e:self.log('未发送：'+str(e))
    def enable(self):
        try:self.control('ENABLE')
        except (ValueError,KeyError) as e:self.log('未发送：'+str(e))
    def disable(self):
        try:self.control('DISABLE')
        except (ValueError,KeyError) as e:self.log('未发送：'+str(e))
    def configure(self):
        try:
            self.check_ready();config,_=self.parameters()
            self.node.configs.publish(String(data=json.dumps(config)))
            self.log(f'已发布 PID 配置，等待板端 applied 计数与参数回传：{config}')
        except (ValueError,TypeError) as e:self.log(f'未发送：{e}')
    def send(self):
        try:
            self.check_ready();config,target=self.parameters();mode=MODE_LABELS[self.requested_mode.get()]
            if not self.last['enabled']:raise ValueError('板端尚未使能，请先使能')
            if self.last['slot']!=config['slot'] or self.last['mode']!=mode:raise ValueError('请先切换到目标槽位和模式，等待板端确认')
            if mode not in ('POSITION','MIT','SPEED'):raise ValueError('零力矩和阻尼模式无需位置/速度目标，调整Kd或负载请用配置按钮')
            speed=float(self.values['speed'].get());ff=float(self.values['ff'].get())
            if not math.isfinite(speed) or not -3<=speed<=3:raise ValueError('目标速度范围 ±3 rad/s')
            if not math.isfinite(ff) or not -1.5<=ff<=1.5:raise ValueError('前馈力矩范围 ±1.5 N·m')
            c=MitCommand(motor_id=config['slot'],valid=True,k_p=config['kp'],k_d=config['kd'],q_r=target if mode!='SPEED' else 0.,
                dq_r=speed if mode in ('MIT','SPEED') else 0.,tau_ff=ff if mode=='MIT' else 0.)
            self.node.commands.publish(MitCommands(commands=[c]))
            self.log(f"已发布{mode}目标：槽位{config['slot']} q={c.q_r:+.3f} v={c.dq_r:+.3f} ff={c.tau_ff:+.3f}，等待板端应用。")
        except (ValueError,TypeError) as e:self.log(f'未发送：{e}')
    def preset(self,value):
        key='speed' if MODE_LABELS[self.requested_mode.get()]=='SPEED' else 'target'
        self.values[key].set(str(value));self.send()
    def pause(self):
        self.paused=not self.paused;self.log('绘图已暂停，接收与记录继续。' if self.paused else '绘图已恢复。')
    def export(self):
        self.csv_file.flush();path=filedialog.asksaveasfilename(defaultextension='.csv',initialfile=self.csv_path.name)
        if path:
            if Path(path).resolve()!=self.csv_path.resolve():shutil.copy2(self.csv_path,path)
            self.log('CSV 已导出：'+path)
    def accept_state(self,s):
        if s.get('firmware') not in ('PID2','PID3'):return
        s=dict(s);s.update(zero=0.,position_min=-12.57,position_max=12.57)
        if self.last and (s['t_ms']<self.last['t_ms'] or s['slot']!=self.last['slot'] or s['mode']!=self.last['mode'] or s.get('speed_travel')!=self.last.get('speed_travel')):
            self.samples.clear();self.last_applied=None;self.log('开发板复位、槽位、模式或行程类型改变，开始新的波形段。')
        if self.last_rejected!=s['rejected']:
            if s['rejected']:self.log(f"板端拒绝累计{s['rejected']}，原因码{s['last_reject']}（1失能/2模式不匹配/3参数无效）")
            self.last_rejected=s['rejected']
        if s.get('at_limit') and (not self.last or not self.last.get('at_limit')):self.log('板端报告：已触及模拟位置边界，可下发反向速度离开边界。')
        self.update_plot_profile(s['mode'],s.get('speed_travel','LIMITED'))
        self.last=s;self.last_received=time.monotonic();self.samples.append(s)
        self.writer.writerow({k:s.get(k,'') for k in COLS})
        if self.last_applied!=s['applied']:
            self.log(f"板端确认 applied={s['applied']}：槽位{s['slot']} 模式{s['mode']} 使能{s['enabled']}，目标{s['target']:+.3f}，Kp={s['kp']:.3g} Ki={s['ki']:.3g} Kd={s['kd']:.3g}，负载{s['load']:.3g}，行程{s.get('speed_travel','LIMITED')}")
            self.last_applied=s['applied']
        if self.last_received-self.last_log>1:
            self.csv_file.flush();self.last_log=self.last_received
    def poll(self):
        if self.closing:return
        self.node.ui_alive=time.monotonic()
        for _ in range(1000):
            try:kind,data=self.events.get_nowait()
            except queue.Empty:break
            if kind=='state':self.accept_state(data)
            elif kind=='ros_message':
                if self.ros_window:self.ros_window.record(data)
            elif kind=='roslog':
                if self.ros_window:self.ros_window.log(data)
                if not(self.process and self.process.poll() is None):self.log(data)
            else:self.log(data)
        if self.process and self.stop_deadline and self.process.poll() is None and time.monotonic()>self.stop_deadline:
            os.killpg(self.process.pid,signal.SIGTERM);self.stop_deadline=None
        fresh=self.last is not None and time.monotonic()-self.last_received<2
        travel_allowed=fresh and self.last['mode']=='SPEED' and self.last.get('travel_supported',False)
        self.travel_choice.configure(state='readonly' if travel_allowed else 'disabled')
        self.travel_button.configure(state='normal' if travel_allowed and not self.last['enabled'] else 'disabled')
        if fresh:
            travel_name='连续旋转' if self.last.get('speed_travel')=='CONTINUOUS' else '有限行程'
            self.travel_status.set('板端确认：'+travel_name+(' · 已触限' if self.last.get('at_limit') else '') if self.last.get('travel_supported') else '旧 PID2 固件：请烧录 PID3 后使用行程选择')
        else:self.travel_status.set('等待 PID3；切换须先失能，位置坐标归零，保留速度')
        selected=MODE_LABELS[self.requested_mode.get()]
        for button,value in zip(self.send_buttons[2:],('＋0.5','−0.5','回到 0')):button.configure(text=value+(' rad/s' if selected=='SPEED' else ' rad'))
        for b in self.control_buttons:b.configure(state='normal' if fresh else 'disabled')
        for i,b in enumerate(self.send_buttons):
            allowed=fresh and (i==0 or (self.last['enabled'] and self.last['mode'] in ('POSITION','MIT','SPEED')))
            b.configure(state='normal' if allowed else 'disabled')
        if fresh:
            s=self.last;self.status.set(f"已连接 · 板端 {s['firmware']} · 模拟反馈 · {s['mode']} · {'使能' if s['enabled'] else '失能'} · {s['fault']} · 槽位{s['slot']} · MCU时间{s['t_ms']/1000:.2f}s · applied={s['applied']}")
            if s['mode']=='SPEED':
                summary=f"速度目标 {s['speed_target']:+.3f} / 参考 {s['speed_reference']:+.3f} / 实际 {s['velocity']:+.3f} rad/s；误差 {s['error']:+.4f} rad/s；角度 {s['position']:+.3f} rad"
            elif s['mode']=='MIT':
                summary=f"位置 {s['position']:+.3f} / 目标 {s['target']:+.3f} rad；速度 {s['velocity']:+.3f} / 参考 {s['speed_target']:+.3f} rad/s；前馈 {s['tau_ff']:+.3f} N·m"
            elif s['mode']=='POSITION':
                summary=f"位置目标 {s['target']:+.4f} / 实际 {s['position']:+.4f} / 误差 {s['error']:+.4f} rad；速度 {s['velocity']:+.3f} rad/s"
            else:summary=f"位置 {s['position']:+.3f} rad；速度 {s['velocity']:+.3f} rad/s；Kd {s['kd']:.3g}；负载 {s['load']:+.3f} N·m"
            self.readout.set(summary+f"；力矩 {s['effort']:+.3f} N·m；CRC {s.get('crc_errors',0)} / 丢帧 {s['tx_dropped']}")
        else:self.status.set('等待板端反馈 / 数据已过期 · 未验证新 PID 固件时不能发送')
        if not self.paused:
            for p in self.plots:p.draw(list(self.samples),float(self.window.get()))
        self.poll_id=self.root.after(100,self.poll)
    def close(self):
        if self.closing:return True
        if self.tool_process and self.tool_process.poll() is None:
            messagebox.showinfo('任务进行中','请等待编译或烧录结束后再关闭实验窗口。',parent=self.root);return False
        self.closing=True
        self.root.after_cancel(self.poll_id)
        if self.ros_window:self.ros_window.close()
        if self.process and self.process.poll() is None:
            os.killpg(self.process.pid,signal.SIGINT)
            try:self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:os.killpg(self.process.pid,signal.SIGTERM)
        self.node.release_all()
        self.csv_file.close();self.log_file.close();rclpy.shutdown();self.thread.join(timeout=2)
        self.node.destroy_node();self.root.destroy();return True

def main():
    rclpy.init();root=tk.Tk();Console(root);root.mainloop()
if __name__=='__main__':main()
