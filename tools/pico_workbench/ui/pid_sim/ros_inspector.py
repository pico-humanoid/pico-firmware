"""Optional read-only ROS graph/message window. No direct serial connection."""
from collections import defaultdict, deque
from datetime import datetime
import json
from pathlib import Path
import time
import tkinter as tk
from tkinter import ttk, scrolledtext, filedialog

TOPICS={
 '/mit_commands':('pico_interfaces/msg/MitCommands','下行目标'),
 '/pid_sim/config':('std_msgs/msg/String','下行PID参数'),
 '/pid_sim/control':('std_msgs/msg/String','模式/使能指令'),
 '/pid_sim/heartbeat':('std_msgs/msg/UInt32MultiArray','控制心跳'),
 '/pid_sim/state':('std_msgs/msg/String','上行PID反馈'),
 '/joint_states':('sensor_msgs/msg/JointState','上行关节反馈'),
}


# These tables describe the current simulation implementation, not generic motor capabilities.
REFERENCE_TABLES = {
 '概念与节点': (
  ('名称', '含义 / 当前职责', '边界与确认方式'), [
   ('节点 Node', '运行 ROS 2 通信逻辑的参与者，可发布和订阅消息。', '节点名不等于进程名；当前节点请看“节点与话题”的 DDS 实际发现结果。'),
   ('话题 Topic', '有名字的数据通道，例如 /mit_commands。', '发布端发送，订阅端接收；同一话题须使用匹配的消息类型和 QoS。'),
   ('消息类型 Message', '规定每条数据包含哪些字段、字段类型和单位。', 'String 只规定 data 是文本；本实验另外约定文本内为 JSON。'),
   ('/pid_sim_console', '操作界面节点：发布目标、参数、模式和心跳；订阅状态及日志。', '绘图与日志显示在 Ubuntu；不在电脑上计算电机模型。'),
   ('/pid_sim_bridge', '串口桥接节点：ROS 消息 ↔ TinyFrame 字节帧，独占开发板串口。', '只有此节点打开 USB 串口；它不运行 PID 或机械模型。'),
   ('ROS 2 通信观察窗口', '复用 /pid_sim_console，按需增添只读订阅。', '没有单独的 inspector 节点；关闭观察窗口不停止控制实验。'),
   ('G474 开发板', '每 5 ms 执行控制律与模拟机械模型，回传状态。', '当前通过 USB 串口与 bridge 通信；开发板本身不是 ROS 2 节点，也未使用 micro-ROS。'),
   ('/mcu_driver', '原有通用 PICO 串口驱动；本模式实验由 pid_sim_bridge 替代。', '不要与 bridge 同时占用同一串口；ROS CLI 节点可能临时出现在图中。'),
   ('QoS', '发送和接收的数据交付约定，例如可靠性、历史深度。', '本实验目标/遥测用 sensor_data（best_effort）；配置/控制/心跳用 reliable，depth=10。'),
  ]),
 '话题与消息': (
  ('话题 / 消息类型', '发布 → 订阅 / 用途', '主要字段、单位与频率'), [
   ('/mit_commands · pico_interfaces/msg/MitCommands', 'console → bridge；观察窗可只读订阅。发送当前模式目标。', 'commands 最多 32 条 MitCommand；由操作触发。串口 TYPE=0x02。'),
   ('MitCommand（数组内的单条消息）', '一个 motor_id 对应一个模拟关节槽位；valid=true 才下发。', 'motor_id:0..31；k_p、k_d：当前控制增益；q_r:rad；dq_r:rad/s；tau_ff:N·m。增益单位随位置/速度控制改变。'),
   ('/pid_sim/config · std_msgs/msg/String', 'console → bridge → G474；配置增益、负载和加速度。', 'data 内 JSON：slot,kp,ki,kd,load(N·m),acceleration(rad/s²),speed_travel(LIMITED/CONTINUOUS)；操作触发；TYPE=0x31。'),
   ('/pid_sim/control · std_msgs/msg/String', 'console → bridge → G474；切换模式、使能、失能。', 'data 内 JSON：slot,action(MODE/ENABLE/DISABLE),mode(POSITION/ZERO/DAMPING/MIT/SPEED)；TYPE=0x32。'),
   ('/pid_sim/heartbeat · std_msgs/msg/UInt32MultiArray', 'console → bridge → G474；维持已使能槽位的控制租约。', 'data:[0,1,…] 是槽位编号数组；界面正常且状态新鲜时约 5 Hz；超过 1 s 无续约会失能，心跳不会自行重新使能。'),
   ('/pid_sim/state · std_msgs/msg/String', 'bridge → console / 观察窗；当前被观察槽位的详细板端反馈。', 'JSON：firmware,slot,mode,enabled,fault,applied,target,position,velocity,effort,error,p_term/i_term/d_term…；约20 Hz；TYPE=0x30 PID3，新增 speed_travel、at_limit。'),
   ('/joint_states · sensor_msgs/msg/JointState', 'bridge → 其他 ROS 节点 / 观察窗；标准关节反馈。', 'header.stamp：主机接收时刻；name：sim_joint_XX；position:rad（连续旋转为单圈角度），velocity:rad/s，effort:N·m；约20 Hz；累计角度看 /pid_sim/state。'),
   ('/battery_state · sensor_msgs/msg/BatteryState', 'bridge → 需要电池状态的 ROS 节点；附带模拟遥测。', 'header、voltage(V)、current(A)、percentage(0..1) 等；约1 Hz；当前未纳入本窗逐条消息列表。'),
   ('/joy · sensor_msgs/msg/Joy', 'bridge → 需要遥控输入的 ROS 节点；附带模拟遥测。', 'header、axes(浮点轴量)、buttons(整数按键)；约1 Hz；当前未纳入本窗逐条消息列表。'),
   ('/rosout · rcl_interfaces/msg/Log', 'ROS 节点 → console；本窗显示 bridge 的运行日志。', 'stamp,level,name,msg,file,function,line；由日志事件触发；不代表电机采样值。'),
   ('/parameter_events · rcl_interfaces/msg/ParameterEvent', 'ROS 2 参数机制自动使用；不是电机目标命令通道。', 'node、new_parameters、changed_parameters、deleted_parameters；参数变化时产生，当前未纳入本窗逐条消息列表。'),
  ]),
 '模式与PID': (
  ('模式', '当前控制律 / 可调参数', '是否使用 PID / 操作含义'), [
   ('使能 / 失能', '使能是控制开关，和下方五种模式分开设置。失能时主动输出力矩 u=0。', '不单独执行 PID；失能后仍有惯性和负载响应，不会把位置速度直接清零。'),
   ('位置 POSITION', 'e=q_ref−q；u=Kp·e + Ki·∫e·dt − Kd·v。', '完整位置 PID；D 对测量速度，减小目标阶跃的微分冲击。Kp/Ki/Kd 生效。'),
   ('零力矩 ZERO', 'u=0；不使用目标位置、目标速度或 PID 增益。', '保持零主动控制力矩；加入 PID 后就会改变此模式含义。机械摩擦和负载仍然存在。'),
   ('阻尼 DAMPING', 'u=−Kd·v；只调 Kd。', '相当于零目标速度的 P 反馈 / 位置的 D 项；没有位置保持和积分补偿。Kp、Ki 不生效。'),
   ('完整 MIT', 'u=Kp·(q_ref−q) + Kd·(v_ref−v) + tau_ff。', '五参数为 Kp、Kd、q_ref、v_ref、tau_ff；位置 P + 速度 D + 前馈。当前不含 I，Ki 不生效。'),
   ('速度 SPEED', 'e_v=v_ramp−v；u=Kp·e_v + Ki·∫e_v·dt；v_ramp 按 acceleration 接近 v_ref。', '当前为速度 PI；Kp、Ki、速度目标、加速度生效，Kd 不生效。可扩展 PID，但当前未实现速度微分项。'),
   ('速度模式行程选择', 'LIMITED：位置边界 ±12.57 rad；CONTINUOUS：不设位置边界，显示累计角度。', '先失能，再应用行程类型，等待板端确认后使能并发目标。类型变化会重置位置坐标和旧目标，保留速度。'),
   ('所有模式的模型约束', '输出力矩限制 ±1.5 N·m；速度限制 ±6 rad/s；除速度连续旋转外，位置边界 ±12.57 rad。', '连续模式超出边界后切换到其他模式，须先失能；随后位置坐标归零。教学模型未实现真实电流环。'),
  ]),
}

class RosInspector:
    def __init__(self,owner):
        self.owner=owner;self.root=tk.Toplevel(owner.root)
        self.root.title('PICO · ROS 2 通信观察');self.root.geometry('1140x820');self.root.minsize(950,690)
        self.closed=False;self.paused=False;self.counts=defaultdict(int);self.times=defaultdict(lambda:deque(maxlen=150))
        self.records=deque(maxlen=2000);self.pending=deque();self.rows={};self.row_order=deque();self.sequence=0
        self.node_text=tk.StringVar(value='正在读取 DDS 节点图…');self.status=tk.StringVar(value='等待读取 ROS 2 图')
        self.selected=tk.StringVar(value='全部');self.last_graph=0
        stamp=datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        self.path=owner.csv_path.parent/f'ros2_{stamp}.jsonl';self.file=self.path.open('w')
        import lab_style as lab
        lab.header(self.root,'ROS 2 通信观察','只读  /  DDS')
        outer=ttk.Frame(self.root,padding=12);outer.pack(fill='both',expand=True)
        ttk.Label(outer,text=('软件联调：固件C + HAL仿真 + PTY；非实体开发板验收' if getattr(owner,'simulation_test',False) else '只读观察 · 关闭窗口不停止PID实验 · 不额外打开USB串口')).pack(anchor='w',pady=(3,6))
        ttk.Label(outer,textvariable=self.status,foreground='#176a8a').pack(anchor='w')
        tabs=ttk.Notebook(outer);self.tabs=tabs;tabs.pack(fill='both',expand=True,pady=(9,0))
        graph=ttk.Frame(tabs,padding=10);messages=ttk.Frame(tabs,padding=8);logs=ttk.Frame(tabs,padding=8)
        tabs.add(graph,text='节点与话题');tabs.add(messages,text='实时话题消息');tabs.add(logs,text='ROS 2 日志')
        self.build_reference(tabs)
        ttk.Label(graph,text='操作界面  ⇄  ROS 2 话题  ⇄  pid_sim_bridge  ⇄  USB / TinyFrame  ⇄  G474',font=('Sans',12,'bold')).pack(anchor='w',pady=(0,6))
        ttk.Label(graph,text='G474：PID与模拟电机模型；Ubuntu：消息发布、串口桥接和波形显示。').pack(anchor='w')
        ttk.Label(graph,text='当前ROS图中的节点（来自DDS发现）',font=('Sans',11,'bold')).pack(anchor='w',pady=(12,4))
        ttk.Label(graph,textvariable=self.node_text,wraplength=1020).pack(anchor='w')
        self.topics=ttk.Treeview(graph,columns=('topic','kind','pub','sub','count','hz'),show='headings',height=7)
        for name,label,width in [('topic','话题',210),('kind','消息类型',285),('pub','发布端',65),('sub','订阅端',65),('count','本窗观测',85),('hz','观测Hz',80)]:
            self.topics.heading(name,text=label);self.topics.column(name,width=width,stretch=name in ('topic','kind'))
        for topic,(kind,_) in TOPICS.items():self.topics.insert('', 'end',iid=topic,values=(topic,kind,'—','—',0,'—'))
        self.topics.pack(fill='x',pady=(12,7));self.topics.bind('<<TreeviewSelect>>',lambda e:self.endpoint_details())
        ttk.Label(graph,text='选择话题可查看真实发布/订阅节点及QoS；Hz只统计本窗口打开后的实际接收消息。',wraplength=1000).pack(anchor='w')
        self.endpoints=scrolledtext.ScrolledText(graph,height=10,wrap='word',state='disabled',font=('Monospace',10));self.endpoints.pack(fill='both',expand=True,pady=8)
        controls=ttk.Frame(messages);controls.pack(fill='x',pady=(0,7))
        ttk.Label(controls,text='筛选话题').pack(side='left')
        combo=ttk.Combobox(controls,textvariable=self.selected,values=('全部',*TOPICS),state='readonly',width=25);combo.pack(side='left',padx=7);combo.bind('<<ComboboxSelected>>',lambda e:self.rebuild())
        ttk.Button(controls,text='暂停 / 继续显示',command=self.pause).pack(side='left')
        ttk.Button(controls,text='导出全部ROS记录',command=self.export).pack(side='right')
        ttk.Label(messages,text='“ROS已观测”表示消息到达观察订阅者；板端应用需继续核对反馈里的 applied 和目标值。',wraplength=1000).pack(anchor='w',pady=(0,7))
        self.table=ttk.Treeview(messages,columns=('time','flow','topic','summary'),show='headings',height=10)
        for name,label,width in [('time','本机时间',105),('flow','方向',110),('topic','话题',200),('summary','消息摘要',540)]:
            self.table.heading(name,text=label);self.table.column(name,width=width,stretch=name=='summary')
        self.table.pack(fill='both',expand=True);self.table.bind('<<TreeviewSelect>>',self.show_message)
        ttk.Label(messages,text='选中消息查看完整ROS内容',font=('Sans',11,'bold')).pack(anchor='w',pady=(8,4))
        self.detail=scrolledtext.ScrolledText(messages,height=9,wrap='word',state='disabled',font=('Monospace',10));self.detail.pack(fill='both',expand=True)
        self.log_text=scrolledtext.ScrolledText(logs,wrap='word',state='disabled',font=('Monospace',10));self.log_text.pack(fill='both',expand=True)
        ttk.Label(outer,text='完整ROS记录自动保存：'+str(self.path),wraplength=1050).pack(anchor='w',pady=(7,0))
        lab.finish(outer,logs=(self.detail,self.log_text))
        self.root.protocol('WM_DELETE_WINDOW',self.close)
        owner.node.enable_inspector();self.log('观察窗口已开启。此处仅记录ROS话题实际接收事件，不生成电机数据。')
        self.tick_id=self.root.after(100,self.tick)
    def build_reference(self, tabs):
        reference=ttk.Frame(tabs,padding=10);tabs.add(reference,text='通信与模式对照表')
        ttk.Label(reference,text='选择一行查看完整说明；本表对应当前 PID3 模拟实验（兼容旧 PID2）。',font=('Sans',11,'bold')).pack(anchor='w',pady=(0,8))
        groups=ttk.Notebook(reference);groups.pack(fill='both',expand=True)
        self.reference_tables={}
        style=ttk.Style(self.root);style.configure('Reference.Treeview',rowheight=32,font=('Sans',10))
        for title,(headings,rows) in REFERENCE_TABLES.items():
            page=ttk.Frame(groups,padding=6);groups.add(page,text=title)
            area=ttk.Frame(page);area.pack(fill='both',expand=True)
            tree=ttk.Treeview(area,columns=('name','meaning','details'),show='headings',height=10,style='Reference.Treeview')
            for column,label,width in zip(('name','meaning','details'),headings,(290,350,420)):
                tree.heading(column,text=label);tree.column(column,width=width,minwidth=120,stretch=True)
            vertical=ttk.Scrollbar(area,orient='vertical',command=tree.yview)
            horizontal=ttk.Scrollbar(area,orient='horizontal',command=tree.xview)
            tree.configure(yscrollcommand=vertical.set,xscrollcommand=horizontal.set)
            tree.grid(row=0,column=0,sticky='nsew');vertical.grid(row=0,column=1,sticky='ns');horizontal.grid(row=1,column=0,sticky='ew')
            area.rowconfigure(0,weight=1);area.columnconfigure(0,weight=1)
            detail=scrolledtext.ScrolledText(page,height=8,wrap='word',state='disabled',font=('Sans',11))
            detail.pack(fill='x',pady=(8,0))
            for row in rows:tree.insert('','end',values=row)
            def selected(event=None, tree=tree, detail=detail, headings=headings):
                selection=tree.selection()
                if selection:
                    values=tree.item(selection[0],'values')
                    self.replace(detail,'\n\n'.join(f'{label}：{value}' for label,value in zip(headings,values)))
            tree.bind('<<TreeviewSelect>>',selected)
            tree.selection_set(tree.get_children()[0]);selected()
            self.reference_tables[title]=tree

    @staticmethod
    def replace(widget,text):
        widget.configure(state='normal');widget.delete('1.0','end');widget.insert('end',text);widget.configure(state='disabled')
    def record(self,record):
        if self.closed:return
        topic=record['topic'];now=time.monotonic();self.counts[topic]+=1;self.times[topic].append(now)
        self.records.append(record);self.file.write(json.dumps(record,ensure_ascii=False)+'\n')
        if not self.paused:self.pending.append(record)
    def append_row(self,record):
        if self.selected.get() not in ('全部',record['topic']):return
        self.sequence+=1;iid=str(self.sequence);payload=record['message'];topic=record['topic']
        if topic=='/pid_sim/state':
            summary=f"{payload.get('mode')} enabled={payload.get('enabled')} applied={payload.get('applied')}  槽位{payload.get('slot')}  目标={payload.get('target',0):+.3f}  位置={payload.get('position',0):+.3f}  误差={payload.get('error',0):+.3f}"
        elif topic=='/mit_commands':summary=json.dumps(payload,ensure_ascii=False)
        elif topic in ('/pid_sim/config','/pid_sim/control','/pid_sim/heartbeat'):summary=json.dumps(payload,ensure_ascii=False)
        else:summary=f"关节数={len(payload.get('name',[]))}  position[:3]={payload.get('position',[])[:3]}"
        self.rows[iid]=record;self.row_order.append(iid)
        self.table.insert('','end',iid=iid,values=(record['time'],TOPICS[topic][1],topic,summary))
        while len(self.row_order)>500:
            old=self.row_order.popleft();self.rows.pop(old,None);self.table.delete(old)
    def show_message(self,event=None):
        rows=self.table.selection()
        if rows and rows[0] in self.rows:self.replace(self.detail,json.dumps(self.rows[rows[0]],ensure_ascii=False,indent=2))
    def rebuild(self):
        self.table.delete(*self.table.get_children());self.rows.clear();self.row_order.clear();self.pending.clear()
        for record in list(self.records)[-500:]:self.append_row(record)
    def pause(self):
        self.paused=not self.paused
        if not self.paused:self.rebuild()
        self.log('消息显示已暂停，ROS接收和文件记录继续。' if self.paused else '消息显示已恢复。')
    def log(self,text):
        if self.closed:return
        self.log_text.configure(state='normal');self.log_text.insert('end',f'[{datetime.now():%H:%M:%S}] {text}\n')
        if int(self.log_text.index('end-1c').split('.')[0])>1000:self.log_text.delete('1.0','150.0')
        self.log_text.see('end');self.log_text.configure(state='disabled')
    def graph(self):
        node=self.owner.node;names=node.get_node_names_and_namespaces()
        self.node_text.set('  ·  '.join(sorted(namespace.rstrip('/')+'/'+name for name,namespace in names)) or '未发现节点')
        for topic,(kind,_) in TOPICS.items():
            timestamps=self.times[topic];now=time.monotonic()
            recent=[t for t in timestamps if now-t<3]
            hz=(len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 else 0
            self.topics.item(topic,values=(topic,kind,node.count_publishers(topic),node.count_subscribers(topic),self.counts[topic],f'{hz:.1f}'))
        self.endpoint_details()
    def endpoint_details(self):
        selection=self.topics.selection()
        if not selection:return
        topic=selection[0];lines=[topic+'\nROS消息类型：'+TOPICS[topic][0]+'\n']
        for label,items in [('发布',self.owner.node.get_publishers_info_by_topic(topic)),('订阅',self.owner.node.get_subscriptions_info_by_topic(topic))]:
            for endpoint in items:
                qos=endpoint.qos_profile
                lines.append(f'{label}节点：{endpoint.node_namespace.rstrip("/")}/{endpoint.node_name}\n  reliability={qos.reliability.name}  durability={qos.durability.name}  depth={qos.depth}')
        self.replace(self.endpoints,'\n'.join(lines))
    def export(self):
        self.file.flush();dest=filedialog.asksaveasfilename(parent=self.root,defaultextension='.jsonl',initialfile=self.path.name)
        if dest:
            import shutil
            if Path(dest).resolve()!=self.path.resolve():shutil.copy2(self.path,dest)
            self.log('ROS记录已导出：'+dest)
    def tick(self):
        if self.closed:return
        newest=False
        for _ in range(400):
            if not self.pending:break
            self.append_row(self.pending.popleft());newest=True
        if newest and not self.table.selection() and self.row_order:self.table.see(self.row_order[-1])
        now=time.monotonic()
        if now-self.last_graph>=1:
            self.last_graph=now;self.file.flush()
            try:self.graph()
            except Exception as e:self.log('读取ROS图失败：'+str(e))
        fresh=self.owner.last is not None and now-self.owner.last_received<2
        self.status.set('ROS话题正在观测 · '+('板端反馈新鲜' if fresh else '等待新鲜板端反馈')+(' · 已暂停消息显示' if self.paused else ''))
        self.tick_id=self.root.after(100,self.tick)
    def close(self):
        if self.closed:return
        self.closed=True;self.root.after_cancel(self.tick_id);self.owner.node.disable_inspector();self.file.close();self.root.destroy()
        self.owner.ros_window=None;self.owner.show_ros.set(False)
