"""Jazzy Robot14 serial owner. Run via start.sh."""
import json
import os
from pathlib import Path
import secrets
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import robot14_model as m
import robot14_faults as diag
import feedback
from joint_control import JointControl

group_ids = m.group_ids

LEASE = .15


def serial_port(path):
    import serial
    dev = serial.Serial(port=None, baudrate=115200, timeout=0, write_timeout=.025, exclusive=True)
    dev.port = path
    dev.dtr = dev.rts = False
    dev.open()
    try:
        # Older console versions do not take a flock.
        for fd in Path('/proc').glob('[0-9]*/fd/*'):
            if fd.parts[2] != str(os.getpid()):
                try:
                    if fd.samefile(path):
                        raise RuntimeError('串口已占用，请先断开其他控制台')
                except OSError:
                    continue
        return dev
    except BaseException:
        dev.close()
        raise


class Bridge(Node):
    def __init__(self, dev, mode, mask=0x3fff):
        super().__init__('robot14_bridge_' + mode)
        self.ids = group_ids(mask)
        self.mask = m.member_mask(self.ids)
        self.dev = dev
        self.desktop = None
        self.speed_readbacks = {}
        self.mode = mode
        self.prefix = m.ROS_REAL if mode != 'sim' else m.ROS_SIM
        self.journal = diag.Journal(Path(__file__).resolve().parents[2]/'logs' if mode!='sim' and not str(getattr(dev,'port','')).startswith('/dev/pts/') else None)
        self.faults = feedback.fault_publisher(self, self.prefix)
        self.status = self.create_publisher(String, self.prefix+'/status', 5)
        self.joints = self.create_publisher(JointState, self.prefix+'/joint_states', 5)
        if mode != 'read':
            self.create_subscription(String, self.prefix+'/command', self.command, 10)
        self.core = m.Controller(time.monotonic(), grouped=len(self.ids)>7)
        for profile in self.core.profiles.values():
            if profile:
                profile['mit_speed'] = min(profile['mit_speed'], profile['ros_speed'])
        self.parser = m.Parser()
        self.session = secrets.token_hex(8)
        self.last_stamp = self.next_status = self.deadline = 0
        self.active = None
        self.health = {}
        self.kd = None
        self.note = '等待 MCU 握手'
        self.last_ids = {}
        self.group = JointControl(self,LEASE)
        self.create_timer(.001 if mode!='read' else .005, self.tick)

    def halt(self, reason):
        self.group.release(reason)
        self.core.stop(reason)
        self.active = None
        self.note = reason
        self.deadline = 0

    def valid(self, now):
        c = self.core
        return bool(c.token and feedback.valid(self.ids, c.fsm, self.health, c.nodes,
                         c.latched, min(c.fsm_rx, c.health_rx), now))

    def command(self, msg):
        now = time.monotonic()
        c = self.core
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict) or data.get('session') != self.session:
                return
            op = data['op']
            if op == 'stop':
                self.halt('ROS 2 锁存停机')
                return
            if self.group.owner and op!='standby':
                self.note = '多关节控制中，单台指令未执行'
                return
            stamp = data['ns']
            age = (time.time_ns()-stamp)/1e9
            if type(stamp) is not int or stamp <= self.last_stamp or not 0 <= age < LEASE:
                raise ValueError('过期或乱序命令')
            self.last_stamp = stamp
            if self.active and now >= self.deadline:
                raise ValueError('已失去续约')
            if op == 'standby' and c.token and not c.latched and c.fsm and c.fsm['members'] == self.mask:
                if not c.mode_request or c.mode_request.mode != m.STANDBY:
                    c.request_mode(m.STANDBY, now)
                self.group.release("待机")
                self.active = None
            elif op == 'hold' and self.active:
                pass
            elif not self.valid(now):
                raise ValueError('等待全部电机有效反馈，检查电机 CAN 总线、状态机和故障')
            elif op == 'kd' and not self.active:
                c.set_kd(data['milli'], now)
            elif op in ('damping', 'enable') and not self.active and not c.owns:
                if c.kd_request or any(c.nodes[i]['phase'] != 'IDLE' or abs(c.nodes[i]['v']) > .1 for i in self.ids):
                    raise ValueError('等待全部电机静止及参数确认')
                if op == 'damping':
                    c.request_mode(m.DAMPING, now)
                    self.active = 'damping'
                else:
                    i = data['id']
                    if type(i) is not int or i not in self.ids:
                        raise ValueError('电机 ID 必须为 ' + '、'.join(map(str,self.ids)))
                    c.enable(i, 10, now)
                    self.active = i
            elif op == 'target' and c.stopping:
                return
            elif op == 'target' and (type(self.active) is int or isinstance(self.active, tuple)):
                i = self.active if type(self.active) is int else self.active[1]
                if type(data['id']) is not int or data['id'] != i:
                    raise ValueError('目标电机不匹配')
                values = data['values']
                if not isinstance(values, list) or any(type(v) not in (int,float) for v in values):
                    raise ValueError('目标格式错误')
                m.ros_target(values,c.nodes[i]['p'],i,c.info['signature'],c.profiles[i]['mit_speed'])
                c.apply(i, values, now)
                self.active = ('tracking', i)
            else:
                raise ValueError('请求与当前控制权不匹配')
            if self.active and (op != 'hold' or not isinstance(self.active, tuple)):
                self.deadline = now + LEASE - age
            if self.desktop and op in ('enable','damping','target','standby'):
                self.desktop.accepted(op,stamp)
            if op not in ('hold','target'):
                self.note = op+' 已提交，等板端反馈'
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            if self.active:
                self.halt(str(exc))
            self.note = str(exc)

    def report(self, fault):
        change = self.journal.change(fault)
        if change:
            if self.desktop:
                self.desktop.events.put(("fault",change))
            self.faults.publish(feedback.json_msg(change))
            if self.journal.error:
                self.get_logger().error(self.journal.error)

    def tick(self):
        try:
            self.exchange()
        except (OSError, ValueError, RuntimeError) as exc:
            if rclpy.ok():
                self.report(dict(summary='串口或协议异常 · '+str(exc),error=type(exc).__name__))
            raise

    def exchange(self):
        now = time.monotonic()
        c = self.core
        raw = self.dev.read(4096)
        for frame in self.parser.feed(raw, now):
            c.receive(frame, now)
        for kind, val in c.events:
            if kind == 'state':
                self.health = val
            elif kind == 'kd':
                self.kd = val
            elif kind in ('message', 'diagnostic'):
                self.note = val
            elif kind == 'speed_readback':
                mid, actual = val
                self.speed_readbacks[mid] = actual
            elif kind == 'info':
                self.note = 'Robot14 已握手'
        events = tuple(c.events)
        c.events.clear()
        if c.fsm and c.fsm['members'] != self.mask:
            raise RuntimeError(f"固件成员不符，收到 0x{c.fsm['members']:04X}，需要 Robot14（0x{self.mask:04X}）")
        self.group.check(now)
        if c.latched:
            self.active = None
        elif self.active:
            # A retired debug lease must not cancel RC damping on the same tick.
            if c.stopping or not c.owns:
                self.active = None
            elif now >= self.deadline:
                self.halt('ROS 2 续约超时')
            elif (not self.health or m.bus_fault(self.health['can'], self.ids) or
                  any(n['faults'] or n['fault_word'] or n['phase']=='FAULT' for n in c.nodes.values())):
                self.halt('电机 CAN 总线 或电机异常')
            elif any(i not in c.nodes or now-c.nodes[i]['received'] > .3 or
                     (c.nodes[i]['phase']=='ACTIVE' and not m.fresh(c.nodes[i],now,True)) for i in self.ids):
                self.halt('成员反馈超时')
            elif isinstance(self.active, tuple) and not m.fresh(c.nodes.get(self.active[1]),now,True):
                self.halt('目标电机反馈超时')
        c.ui_ms = now
        c.step(now,set_period=self.group.period if self.group.owner else .020)
        if c.latched and self.group.owner:
            self.group.release("保护停机")
        if c.stopping or c.latched:
            self.active = None
        for wire in c.outbox:
            if self.mode == 'read' and wire[3] not in (m.HELLO, m.PING):
                raise RuntimeError('只读模式拒绝写控制帧')
            if self.dev.write(wire) != len(wire):
                raise OSError('串口写入不完整')
        if self.desktop:
            self.desktop.feedback(now,raw,tuple(c.outbox),events)
        c.outbox.clear()
        fault = diag.describe(c,self.mask)
        self.report(fault)
        self.group.publish(now)
        if now >= self.next_status:
            self.next_status = now + .05
            ready = self.valid(now)
            rows = [c.nodes[i] for i in self.ids if i in c.nodes]
            state = dict(session=self.session,mode=self.mode,ready=ready,fsm=c.fsm,
                         signature=c.info['signature'] if c.info else None,
                         latched=c.latched,health=self.health,kd=self.kd,nodes=rows,
                         active=self.active,note=fault['summary'] if fault else self.note,
                         fault=fault,bad=self.parser.bad)
            mid = (self.active[1] if ready and not fault and self.mode == 'control'
                   and isinstance(self.active, tuple) else None)
            state['position_tracking'] = (c.nodes[mid].get('position_tracking')
                                          if mid in c.targets and mid in c.nodes else None)
            state['speed_readbacks'] = self.speed_readbacks
            state['mit_limits'] = {i: c.profiles[i]['mit_speed'] for i in self.ids if c.profiles[i]}
            state['torque_limits'] = {i: c.profiles[i]['torque'] for i in self.ids if c.profiles[i]}
            self.status.publish(String(data=json.dumps(state,ensure_ascii=False)))
        if self.valid(now):
            feedback.publish_group(self, [c.nodes[i] for i in self.ids], now)

    def shutdown_link(self):
        try:
            if self.mode != 'read' and (self.active or self.core.owns or self.core.latched):
                self.dev.write(m.packet(m.STOP))
                until = time.monotonic() + .7
                while time.monotonic() < until:
                    frames = self.parser.feed(self.dev.read(4096))
                    for kind, _, token, data in frames:
                        if kind == m.STATE and token == self.core.token and len(data) == m.STATE_DATA.size:
                            _, latched, pending, *_ = m.STATE_DATA.unpack(data)
                            if latched and not pending:
                                print('板端已锁存，待停机掩码归零', flush=True)
                                return
                    time.sleep(.005)
                raise RuntimeError('未收到板端停机确认，请立即检查急停和供电')
        finally:
            self.dev.close()
