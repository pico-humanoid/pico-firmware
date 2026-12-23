import argparse
import json
import time
import tkinter as tk
from tkinter import ttk, messagebox
import rclpy
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from std_msgs.msg import String
from bridge import Bridge, serial_port, m
from mock import Mock
from ros_fsm3.launch import start_monitor


class Panel:
    def __init__(self, root, client, prefix, mode, group=3):
        from appearance import apply_theme
        apply_theme(root)
        self.root = root
        ids = m.LEG_GROUPS[f'Robot14-FSM{group}']
        root.title(f'PICO  ·  ROS 2 单腿联调  ·  FSM{group}')
        self.data = {}
        self.last = 0
        self.stream = None
        self.closing = False
        self.suspend = 0
        self.pub = client.create_publisher(String,prefix+'/command',10) if mode!='read' else None
        client.create_subscription(String,prefix+'/status',self.update,1)
        body = ttk.Frame(root,padding=20)
        body.pack(fill='both',expand=True)
        label = dict(sim='协议模拟 · 无真实运动',read='实机只读',control='实机控制')[mode]
        line = ttk.Frame(body)
        line.pack(fill='x')
        ttk.Button(line, text='ROS 2 通信窗口', command=lambda: start_monitor(root, prefix)).pack(side='right')
        ttk.Label(line,text='ROS 2   /   MCU   /   CAN2      '+label,font=('',16,'bold')).pack(anchor='w')
        ttk.Label(body,text=prefix+f"   ·   RS00 × 2   /   RS10P × {group-2}   ·   ID " + '、'.join(map(str,ids))).pack(anchor='w',pady=6)
        self.state = tk.StringVar(value='正在等待 ROS 2 状态')
        ttk.Label(body,textvariable=self.state,font=('',12,'bold')).pack(anchor='w',pady=8)
        cols = ['ID','状态','位置 rad','速度 rad/s','力矩 Nm','温度 °C','板端目标 p / v / τ / Kp / Kd']
        self.tree = ttk.Treeview(body,columns=cols,show='headings',height=group)
        for k,w in zip(cols,[48,114,94,99,87,80,287]):
            self.tree.heading(k,text=k)
            self.tree.column(k,width=w,anchor='center')
        self.tree.pack(fill='x')
        self.note = tk.StringVar()
        ttk.Label(body,textvariable=self.note,wraplength=810).pack(anchor='w',pady=10)
        if self.pub:
            bar = ttk.Frame(body)
            bar.pack(fill='x',pady=6)
            for title,op in [('零力矩待机','standby'),('整组阻尼','damping'),('锁存停机','stop')]:
                ttk.Button(bar,text=title,command=lambda x=op:self.send(x)).pack(side='left',padx=3)
            ttk.Label(bar,text='   整组 Kd').pack(side='left')
            self.kd = ttk.Combobox(bar,values=[f'{i/20:.2f}' for i in range(17)],state='readonly',width=6)
            self.kd.current(12)
            self.kd.pack(side='left',padx=4)
            ttk.Button(bar,text='写入 Kd',command=lambda:self.send('kd',milli=self.kd.current()*50)).pack(side='left')
            ttk.Separator(body).pack(fill='x',pady=12)
            row = ttk.Frame(body)
            row.pack(fill='x')
            self.mid = ttk.Combobox(row,values=ids,state='readonly',width=4)
            self.mid.current(0)
            self.mid.pack(side='left')
            ttk.Button(row,text='单台使能 · 10 秒',command=lambda:self.send('enable',id=int(self.mid.get()))).pack(side='left',padx=4)
            self.fields = []
            for key in ['p','v','τ','Kp','Kd']:
                ttk.Label(row,text=key).pack(side='left',padx=3)
                field = ttk.Entry(row,width=7)
                field.insert(0,'0')
                field.pack(side='left')
                self.fields.append(field)
            ttk.Button(row,text='应用目标',command=self.apply).pack(side='left',padx=5)
            ttk.Label(body,text='先支撑机构并准备独立急停。单台 ACTIVE 后才能应用目标。位置为绝对弧度，修改后需重新应用。\n目标持续发送至待机、停机或使能到期。关闭受控窗口将请求锁存停机。',wraplength=820).pack(anchor='w',pady=10)
        ttk.Button(body,text='关闭连接',command=self.close).pack(anchor='e')
        root.protocol('WM_DELETE_WINDOW',self.close)
        self.pulse()

    def close(self):
        self.closing = True
        self.root.after_cancel(self.pulse_timer)

    def update(self,msg):
        data = json.loads(msg.data)
        if data['session'] != self.data.get('session') or not data['active']:
            self.stream = None
        self.last = time.monotonic()
        self.data = data
        f = data['fsm'] or {}
        can = data['health'].get('can')
        fault = 'CAN2 Bus-Off' if can and can[1][2] else '反馈有效' if data['ready'] else '等待有效反馈'
        self.state.set(f"{f.get('state','等待握手')}   ·   {fault}   ·   ACK {f.get('acks',0):04X}   ·   Kd {data['kd']/1000 if data['kd'] is not None else '—'}   ·   坏帧 {data['bad']}")
        tracking = data.get('position_tracking')
        self.note.set(tracking['label'] if tracking and not data['fault'] else data['note'])
        for n in data['nodes']:
            i = str(n['id'])
            values = [i,n['phase']]
            values += [n[k] if data['ready'] and (k!='t' or n['flags']&4 and n['fb_age']<=100) else '—' for k in ('p','v','t','temp')]
            values.append(' / '.join(str(x/1000) for x in n['target']))
            if self.tree.exists(i):
                self.tree.item(i,values=values)
            else:
                self.tree.insert('', 'end',iid=i,values=values)

    def send(self,op,**kw):
        if not self.data or (op!='stop' and time.monotonic()-self.last>.25):
            return
        if op in ('stop','standby'):
            self.suspend = time.monotonic()+.25
            self.stream = None
        self.pub.publish(String(data=json.dumps(dict(op=op,session=self.data['session'],ns=time.time_ns(),**kw))))

    def apply(self):
        i = int(self.mid.get())
        active = self.data.get('active')
        if active not in (i,['tracking',i]) or not any(n['id']==i and n['phase']=='ACTIVE' for n in self.data['nodes']):
            messagebox.showinfo('目标','请先使能选中的电机并等待 ACTIVE')
            return
        try:
            vals = [float(f.get()) for f in self.fields]
            m.target(vals)
        except ValueError as exc:
            messagebox.showerror('目标',str(exc))
            return
        self.stream = dict(id=i,values=vals)

    def pulse(self):
        if time.monotonic()-self.last>.25:
            self.stream = None
            self.state.set('ROS 2 反馈中断 · 请检查连接')
            self.note.set('')
            self.tree.delete(*self.tree.get_children())
        elif self.pub and self.data.get('active') and time.monotonic() >= self.suspend:
            if self.stream:
                self.send('target',**self.stream)
            else:
                self.send('hold')
        self.pulse_timer = self.root.after(30,self.pulse)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode',choices=['sim','read','control'],default='sim',nargs='?')
    ap.add_argument('--group',type=int,choices=(3,4),default=3)
    ap.add_argument('--port',default='/dev/ttyACM0')
    ap.add_argument('--headless',action='store_true')
    args = ap.parse_args()
    rclpy.init(args=[])
    node = client = root = dev = None
    executor = SingleThreadedExecutor()
    try:
        if not args.headless:
            root = tk.Tk()
            root.withdraw()
        dev = Mock(args.group) if args.mode=='sim' else serial_port(args.port)
        node = Bridge(dev,args.mode,args.group)
        executor.add_node(node)
        if args.headless:
            executor.spin()
        else:
            client = rclpy.create_node(f'fsm{args.group}_panel')
            executor.add_node(client)
            panel = Panel(root,client,node.prefix,args.mode,args.group)
            root.deiconify()
            while not panel.closing and rclpy.ok():
                executor.spin_once(timeout_sec=.002)
                root.update()
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        failure = None
        if node:
            try:
                node.shutdown_link()
            except Exception as exc:
                failure = exc
            node.destroy_node()
        elif dev:
            dev.close()
        if client:
            client.destroy_node()
        if root:
            root.destroy()
        executor.shutdown()
        rclpy.try_shutdown()
        if failure:
            raise failure


if __name__=='__main__':
    main()
